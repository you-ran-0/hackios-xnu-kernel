/*
 * AnnibaleGPU C ABI backend for SM8250-AB (c2q) Adreno 650v3.
 *
 * Uses the live Stage 3..6 context (SMMUv500 CB0/CB2, GMU HFI v2, SQE, ZAP, RB0).
 * Non-coherent Stage-1 mappings (MAIR0 index 0 = Normal NC + dc civac) match
 * the verified Stage 6 path. Completely isolated from bsd/dev/adreno8/.
 */
#include "c2q_adreno6_private.h"
#include <kern/clock.h>
#include <kern/locks.h>
#include <kern/sched_prim.h>
#include <kern/thread.h>
#include <pexpert/pexpert.h>
#include <sys/annibale_input.h>
#include <vm/vm_kern.h>

extern kern_return_t gic_v3_spi_attach(uint32_t intid, bool edge,
    void (*handler)(void *context, uint32_t intid), void *context);
extern void gic_v3_spi_mask(uint32_t intid);

#define C2Q_KGSL_INTID                  (32u + 0x12cu) /* DT /soc/qcom,kgsl-3d0@3d00000: <0 0x12c 4> */
#define C2Q_RBBM_INT_CP_CACHE_FLUSH_TS  (1u << 20)     /* Linux a6xx.xml: CP_CACHE_FLUSH_TS */
#define C2Q_GPU_IRQ_FLOOD               20000u

#define C2Q_MAX_FREE_RANGES             8192u
#define C2Q_BIG_VA_THRESHOLD            (4ULL * 1024ULL * 1024ULL)
#define C2Q_UNMAP_RING                  16u
#define C2Q_FENCE_MASK                  0x07ffffffu /* keep AnnibaleGPUWait stallSlot == 0 */
#define C2Q_MAX_SUBMIT_IBS              128u
#define C2Q_PKT_BUF_MAX                 544u

struct c2q_va_range {
	uint64_t start;
	uint64_t end;
};

struct c2q_unmap_rec {
	uint64_t addr;
	uint64_t size;
	uint32_t last;
	uint32_t ret;
};

static LCK_GRP_DECLARE(c2q_a650_lck_grp, "c2q-a650");
static LCK_MTX_DECLARE(c2q_a650_rb_mtx, &c2q_a650_lck_grp);

static struct c2q_a650_ctx *g_c2q;
static bool g_gpu_on;
static bool g_gpu_faulted;
static bool g_fault_logged;
static char g_stop_diag[320];
static uint64_t g_stop_diag_at;
static bool g_gpu_coherent;
static bool g_gpu_wfi;
static uint64_t g_gmem_base;

static struct c2q_va_range g_free[C2Q_MAX_FREE_RANGES];
static uint32_t g_free_cnt;
static uint64_t g_used_bytes;
static uint32_t g_live_bos;
static uint64_t g_lost_bytes;
static uint32_t g_refused;
static unsigned g_max_holes;
static struct c2q_unmap_rec g_unmap_ring[C2Q_UNMAP_RING];
static uint32_t g_unmap_seq;
static uint64_t g_l2_dirty[C2Q_L2_CACHE_SLOTS / 64u];
static vm_offset_t g_guard_va;
static uint64_t g_guard_pte;

static volatile uint32_t *g_fence_va;
static uint64_t g_fence_iova;
static uint32_t g_last_fence;
static uint32_t g_retired_fence;
static uint32_t g_submit_pkt[C2Q_PKT_BUF_MAX];
static uint32_t g_freq_changes;

static uint32_t g_gpu_irqs;
static bool g_gpu_irq_on;
static uint64_t g_gpu_irq_window;
static uint32_t g_gpu_irq_in_window;

static inline bool
c2q_fence_ge(uint32_t a, uint32_t b)
{
	return ((a - b) & C2Q_FENCE_MASK) < (C2Q_FENCE_MASK >> 1);
}

static inline bool
c2q_bo_range_ok(uint64_t addr, uint64_t size)
{
	return size > 0 && !(size & (C2Q_SMMU_GRANULE - 1u)) &&
	    !(addr & (C2Q_SMMU_GRANULE - 1u)) &&
	    addr >= C2Q_GPU_BO_START && addr < C2Q_GPU_BO_END &&
	    size <= (C2Q_GPU_BO_END - addr);
}

static void
c2q_mark_l2_dirty(uint64_t iova)
{
	uint32_t idx = (uint32_t)(iova >> 21);
	if (idx < C2Q_L2_CACHE_SLOTS) {
		g_l2_dirty[idx >> 6] |= (1ULL << (idx & 63u));
	}
}

static void
c2q_flush_dirty_l2(struct c2q_a650_ctx *c)
{
	for (uint32_t w = 0; w < C2Q_L2_CACHE_SLOTS / 64u; w++) {
		uint64_t bits = g_l2_dirty[w];
		if (!bits) {
			continue;
		}
		g_l2_dirty[w] = 0;
		for (uint32_t b = 0; b < 64u; b++) {
			if (!(bits & (1ULL << b))) {
				continue;
			}
			uint32_t l2_idx = (w << 6) | b;
			struct c2q_pt_table *l2 = c->gpu_sp.l2_map[l2_idx];
			if (l2) {
				c2q_a650_clean_range(l2->va, C2Q_SMMU_GRANULE);
			}
		}
	}
}

static void
c2q_latch_stop_diag(const char *msg)
{
	if (!msg || msg[0] == '\0' || g_stop_diag[0] != '\0') {
		return;
	}
	strlcpy(g_stop_diag, msg, sizeof(g_stop_diag));
	g_stop_diag_at = mach_absolute_time();
}

static void
c2q_maybe_repeat_stop_diag(void)
{
	if (g_stop_diag[0] == '\0') {
		return;
	}
	uint64_t now = mach_absolute_time(), ns = 0;
	absolutetime_to_nanoseconds(now - g_stop_diag_at, &ns);
	if (ns >= 5000ULL * NSEC_PER_MSEC) {
		g_stop_diag_at = now;
		c2q_gpu_say("c2q_adreno6: STOP_DIAG %s\n", g_stop_diag);
	}
}

static bool
c2q_check_hw_healthy(struct c2q_a650_ctx *c)
{
	uint32_t cb0_base = (c->smmu_pages + C2Q_GPU_CTX) * c->smmu_page;
	uint32_t cb0_fsr = g_rd(c->smmu, cb0_base + C2Q_SMMU_CB_FSR);
	uint32_t cb2_fsr = g_rd(c->smmu, (c->smmu_pages + C2Q_GMU_CTX) * c->smmu_page + C2Q_SMMU_CB_FSR);
	uint32_t sgfsr = g_rd(c->smmu, C2Q_SMMU_SGFSR);
	if ((cb0_fsr & C2Q_FSR_ALL) || (cb2_fsr & C2Q_FSR_ALL) || sgfsr) {
		if (!__atomic_exchange_n(&g_fault_logged, true, __ATOMIC_RELAXED)) {
			uint64_t cb0_far = (uint64_t)g_rd(c->smmu, cb0_base + C2Q_SMMU_CB_FAR_LO) |
			    ((uint64_t)g_rd(c->smmu, cb0_base + C2Q_SMMU_CB_FAR_HI) << 32);
			uint32_t cb0_fsynr = g_rd(c->smmu, cb0_base + C2Q_SMMU_CB_FSYNR0);
			uint64_t page = cb0_far & ~(uint64_t)(C2Q_SMMU_GRANULE - 1u);
			uint64_t *pp = (page >= C2Q_SMMU_GRANULE) ? c2q_a650_pt_entry(&c->gpu_sp, page - C2Q_SMMU_GRANULE) : NULL;
			uint64_t *pc = c2q_a650_pt_entry(&c->gpu_sp, page);
			uint64_t *pn = c2q_a650_pt_entry(&c->gpu_sp, page + C2Q_SMMU_GRANULE);
			const struct c2q_unmap_rec *hit = NULL;
			for (uint32_t k = 0; k < C2Q_UNMAP_RING; k++) {
				const struct c2q_unmap_rec *r = &g_unmap_ring[(g_unmap_seq - 1u - k) & (C2Q_UNMAP_RING - 1u)];
				if (r->size != 0 && cb0_far >= r->addr && cb0_far < r->addr + r->size + C2Q_SMMU_GRANULE) {
					hit = r;
					break;
				}
			}
			char diag[320];
			if (hit) {
				snprintf(diag, sizeof(diag),
				    "SMMU fault cb0=%#x far=%#llx fsynr=%#x last=%u ret=%u pte=%#llx/%#llx/%#llx u=%#llx+%#llx@%u/%u",
				    cb0_fsr, (unsigned long long)cb0_far, cb0_fsynr,
				    g_last_fence, __atomic_load_n(&g_retired_fence, __ATOMIC_RELAXED),
				    (unsigned long long)(pp ? *pp : 0xdeadULL),
				    (unsigned long long)(pc ? *pc : 0xdeadULL),
				    (unsigned long long)(pn ? *pn : 0xdeadULL),
				    (unsigned long long)hit->addr, (unsigned long long)hit->size,
				    hit->last, hit->ret);
			} else {
				snprintf(diag, sizeof(diag),
				    "SMMU fault cb0=%#x far=%#llx fsynr=%#x cb2=%#x sgfsr=%#x last=%u ret=%u pte=%#llx/%#llx/%#llx holes=%u",
				    cb0_fsr, (unsigned long long)cb0_far, cb0_fsynr, cb2_fsr, sgfsr,
				    g_last_fence, __atomic_load_n(&g_retired_fence, __ATOMIC_RELAXED),
				    (unsigned long long)(pp ? *pp : 0xdeadULL),
				    (unsigned long long)(pc ? *pc : 0xdeadULL),
				    (unsigned long long)(pn ? *pn : 0xdeadULL),
				    g_free_cnt);
			}
			c2q_latch_stop_diag(diag);
			c2q_gpu_say("c2q_adreno6: runtime %s\n", diag);
			c2q_a650_smmu_dump_fault(c, &c->gpu_sp);
			c2q_a650_smmu_dump_fault(c, &c->gmu_sp);
		}
		__atomic_store_n(&g_gpu_faulted, true, __ATOMIC_RELEASE);
		return false;
	}
	return true;
}

static uint32_t
c2q_poll_retired(void)
{
	if (!g_fence_va) {
		return __atomic_load_n(&g_retired_fence, __ATOMIC_RELAXED);
	}
	c2q_a650_inval_range((vm_offset_t)g_fence_va, 64u);
	uint32_t hw = *g_fence_va & C2Q_FENCE_MASK;
	uint32_t cur = __atomic_load_n(&g_retired_fence, __ATOMIC_RELAXED);
	while (hw != cur && c2q_fence_ge(hw, cur)) {
		if (__atomic_compare_exchange_n(&g_retired_fence, &cur, hw, false,
		    __ATOMIC_RELEASE, __ATOMIC_RELAXED)) {
			break;
		}
	}
	return __atomic_load_n(&g_retired_fence, __ATOMIC_RELAXED);
}

static void
c2q_gpu_isr(void *context __unused, uint32_t intid)
{
	struct c2q_a650_ctx *c = g_c2q;
	if (!c || !c->kgsl) {
		gic_v3_spi_mask(intid);
		__atomic_store_n(&g_gpu_irq_on, false, __ATOMIC_RELEASE);
		return;
	}
	uint32_t status = g_rd(c->kgsl, A6_RBBM_INT_0_STATUS);
	if (status != 0u) {
		g_wr(c->kgsl, A6_RBBM_INT_CLEAR_CMD, status);
	}
	uint64_t now = mach_absolute_time(), ns = 0;
	absolutetime_to_nanoseconds(now - g_gpu_irq_window, &ns);
	if (ns >= 100ULL * NSEC_PER_MSEC) {
		g_gpu_irq_window = now;
		g_gpu_irq_in_window = 0;
	}
	if (++g_gpu_irq_in_window > C2Q_GPU_IRQ_FLOOD) {
		g_wr(c->kgsl, A6_RBBM_INT_0_MASK, 0u);
		gic_v3_spi_mask(intid);
		__atomic_store_n(&g_gpu_irq_on, false, __ATOMIC_RELEASE);
	}
	(void)c2q_poll_retired();
	__atomic_fetch_add(&g_gpu_irqs, 1u, __ATOMIC_RELEASE);
	thread_wakeup((event_t)&g_gpu_irqs);
}

bool
c2q_gpu_backend_start(struct c2q_a650_ctx *c)
{
	if (!c || !c->s6_ok || !c->gx_up || !c->smmu_ok || !c->scratch_bo.va) {
		return false;
	}
	g_c2q = c;
	g_fence_va = (volatile uint32_t *)(c->scratch_bo.va + C2Q_GPU_SCRATCH_FENCE_OFF);
	g_fence_iova = C2Q_GPU_SCRATCH_VA + C2Q_GPU_SCRATCH_FENCE_OFF;
	*g_fence_va = 0u;
	c2q_a650_clean_range((vm_offset_t)g_fence_va, 64u);

	g_free[0].start = C2Q_GPU_BO_START;
	g_free[0].end = C2Q_GPU_BO_END;
	g_free_cnt = 1u;
	g_max_holes = 1u;
	g_used_bytes = 0;
	g_live_bos = 0;
	g_lost_bytes = 0;
	g_refused = 0;
	memset(g_unmap_ring, 0, sizeof(g_unmap_ring));
	g_unmap_seq = 0;
	memset(g_l2_dirty, 0, sizeof(g_l2_dirty));

	g_last_fence = 0;
	g_retired_fence = 0;
	g_freq_changes = 1u;
	__atomic_store_n(&g_gpu_irqs, 0u, __ATOMIC_RELAXED);
	__atomic_store_n(&g_gpu_irq_on, false, __ATOMIC_RELEASE);
	g_gpu_irq_window = mach_absolute_time();
	g_gpu_irq_in_window = 0;
	uint32_t coh = 0u, wfi = 0u, gmem_base = 0u, want_irq = 1u;
	(void)PE_parse_boot_argn("gpu_coherent", &coh, sizeof(coh));
	(void)PE_parse_boot_argn("gpu_wfi", &wfi, sizeof(wfi));
	(void)PE_parse_boot_argn("gmem_base", &gmem_base, sizeof(gmem_base));
	(void)PE_parse_boot_argn("gpu_irq", &want_irq, sizeof(want_irq));
	g_gpu_coherent = (coh == 1u);
	g_gpu_wfi = (wfi != 0u);
	g_gmem_base = (uint64_t)gmem_base;
	if (!g_guard_va) {
		vm_offset_t va = 0;
		if (kmem_alloc(kernel_map, &va, C2Q_SMMU_GRANULE, KMA_KOBJECT | KMA_ZERO | KMA_DATA,
		    VM_KERN_MEMORY_IOKIT) == KERN_SUCCESS) {
			g_guard_va = va;
			c2q_a650_clean_range(g_guard_va, C2Q_SMMU_GRANULE);
		}
	}
	if (g_guard_va) {
		uint64_t gattr = C2Q_PTE_RO_USER | (g_gpu_coherent ? (1ULL << 2) : 0ULL) | C2Q_PTE_EXTERNAL;
		uint64_t gpa = kvtophys(g_guard_va);
		g_guard_pte = gpa ? (gpa | gattr) : 0ULL;
		c2q_gpu_say("c2q_adreno6: zeroed RO guard page pa=%#llx pte=%#llx\n",
		    (unsigned long long)gpa, (unsigned long long)g_guard_pte);
	}
	if (want_irq != 0u && c->kgsl) {
		g_wr(c->kgsl, A6_RBBM_INT_0_MASK, 0u);
		g_wr(c->kgsl, A6_RBBM_INT_CLEAR_CMD, 0xffffffffu);
		if (gic_v3_spi_attach(C2Q_KGSL_INTID, false, c2q_gpu_isr, NULL) == KERN_SUCCESS) {
			__atomic_store_n(&g_gpu_irq_on, true, __ATOMIC_RELEASE);
			g_wr(c->kgsl, A6_RBBM_INT_0_MASK, C2Q_RBBM_INT_CP_CACHE_FLUSH_TS);
			c2q_gpu_say("c2q_adreno6: attached KGSL completion IRQ %u (mask=%#x)\n",
			    C2Q_KGSL_INTID, C2Q_RBBM_INT_CP_CACHE_FLUSH_TS);
		} else {
			c2q_gpu_say("c2q_adreno6: KGSL IRQ %u attach failed; falling back to polling\n",
			    C2Q_KGSL_INTID);
		}
	}
	c2q_gpu_say("c2q_adreno6: backend config coherent=%u wfi=%u gmem_base=%#llx irq=%u\n",
	    g_gpu_coherent, g_gpu_wfi, (unsigned long long)g_gmem_base,
	    (unsigned)__atomic_load_n(&g_gpu_irq_on, __ATOMIC_ACQUIRE));
	__atomic_store_n(&g_fault_logged, false, __ATOMIC_RELAXED);
	g_stop_diag[0] = '\0';
	g_stop_diag_at = 0;
	__atomic_store_n(&g_gpu_faulted, false, __ATOMIC_RELEASE);
	__atomic_store_n(&g_gpu_on, true, __ATOMIC_RELEASE);
	return true;
}

bool
c2q_gpu_ready(void)
{
	if (!__atomic_load_n(&g_gpu_on, __ATOMIC_ACQUIRE) ||
	    __atomic_load_n(&g_gpu_faulted, __ATOMIC_ACQUIRE) || !g_c2q) {
		c2q_maybe_repeat_stop_diag();
		return false;
	}
	return c2q_check_hw_healthy(g_c2q);
}

bool
c2q_gpu_accepting(void)
{
	return __atomic_load_n(&g_gpu_on, __ATOMIC_ACQUIRE) &&
	    !__atomic_load_n(&g_gpu_faulted, __ATOMIC_ACQUIRE);
}

bool
c2q_gpu_parameter(uint32_t which, uint64_t *value)
{
	if (!value || !c2q_gpu_ready()) {
		return false;
	}
	switch (which) {
	case 0x01: *value = 650ULL; break;                    /* GPU_ID: FD650 */
	case 0x02: *value = C2Q_A650_GMEM_SIZE; break;        /* GMEM_SIZE: 0x120000 */
	case 0x03: *value = C2Q_A650_CHIP_ID; break;          /* CHIP_ID: 0x06050002 */
	case 0x04: *value = c2q_a650_gpu_hz[7]; break;        /* MAX_FREQ: 670 MHz */
	case 0x06: *value = g_gmem_base; break;               /* GMEM_BASE: 0 on A650 family (Linux adreno_gpu.c) */
	case 0x07: *value = 1ULL; break;                      /* PRIORITIES: RB0 only */
	case 0x08:                                            /* PP_PGTABLE */
	case 0x09:                                            /* FAULTS */
	case 0x0a:                                            /* SUSPENDS */
	case 0x11: *value = 0ULL; break;                      /* RAYTRACING */
	case 0x10: *value = C2Q_A650_HBB; break;              /* HIGHEST_BANK_BIT: 16 */
	case 0x14: *value = C2Q_A650_UCHE_TRAP_BASE; break;   /* UCHE_TRAP_BASE */
	default: return false;
	}
	return true;
}

static uint64_t
c2q_carve_va(uint64_t span)
{
	/* Segregated carving: small (<4 MiB) bottom-up, large (>=4 MiB) top-down
	 * so thousands of small holes never fragment 12-24 MiB display targets. */
	if (span >= C2Q_BIG_VA_THRESHOLD) {
		for (int32_t i = (int32_t)g_free_cnt - 1; i >= 0; i--) {
			if (g_free[i].end - g_free[i].start >= span) {
				return g_free[i].end - span;
			}
		}
		return 0;
	}
	for (uint32_t i = 0; i < g_free_cnt; i++) {
		if (g_free[i].end - g_free[i].start >= span) {
			return g_free[i].start;
		}
	}
	return 0;
}

static void
c2q_remove_va_span(uint64_t addr, uint64_t span)
{
	uint64_t end = addr + span;
	for (uint32_t i = 0; i < g_free_cnt; i++) {
		uint64_t s = g_free[i].start;
		uint64_t e = g_free[i].end;
		if (addr < s || end > e) {
			continue;
		}
		if (addr == s && end == e) {
			memmove(&g_free[i], &g_free[i + 1u], (g_free_cnt - i - 1u) * sizeof(g_free[0]));
			g_free_cnt--;
		} else if (addr == s) {
			g_free[i].start = end;
		} else if (end == e) {
			g_free[i].end = addr;
		} else if (g_free_cnt < C2Q_MAX_FREE_RANGES) {
			memmove(&g_free[i + 2u], &g_free[i + 1u], (g_free_cnt - i - 1u) * sizeof(g_free[0]));
			g_free[i].end = addr;
			g_free[i + 1u].start = end;
			g_free[i + 1u].end = e;
			g_free_cnt++;
			if (g_free_cnt > g_max_holes) {
				g_max_holes = g_free_cnt;
			}
		} else {
			/* Split table full: keep the larger half so we never discard the multi-GiB tail. */
			uint64_t left = addr - s;
			uint64_t right = e - end;
			if (right > left) {
				g_free[i].start = end;
				g_lost_bytes += left;
			} else {
				g_free[i].end = addr;
				g_lost_bytes += right;
			}
		}
		return;
	}
}

uint64_t
c2q_gpu_address(uint64_t size, uint32_t *refusal)
{
	if (!c2q_gpu_ready()) {
		if (refusal) *refusal = C2Q_BO_REFUSE_NOT_READY;
		return 0;
	}
	if (!size || (size & (C2Q_SMMU_GRANULE - 1u)) || size >= (C2Q_GPU_BO_END - C2Q_GPU_BO_START)) {
		g_refused++;
		if (refusal) *refusal = C2Q_BO_REFUSE_NO_RANGE;
		return 0;
	}
	uint64_t span = size + C2Q_SMMU_GRANULE; /* unmapped guard page */
	uint64_t addr = c2q_carve_va(span);
	if (!addr) {
		g_refused++;
		if (refusal) *refusal = C2Q_BO_REFUSE_NO_RANGE;
		return 0;
	}
	/* Ensure one L2 page table per 2 MiB slice BEFORE committing VA removal. */
	for (uint64_t off = 0; off < span; off = ((addr + off) | ((1ULL << 21) - 1u)) + 1ULL - addr) {
		if (!c2q_a650_pt_ensure(&g_c2q->gpu_sp, addr + off)) {
			c2q_gpu_say("c2q_adreno6: no L2 table for iova=%#llx (%llu KB refused)\n",
			    (unsigned long long)(addr + off), (unsigned long long)(size >> 10));
			g_refused++;
			if (refusal) *refusal = C2Q_BO_REFUSE_NO_TABLE;
			return 0;
		}
	}
	c2q_remove_va_span(addr, span);
	for (uint64_t off = 0; off < size; off += C2Q_SMMU_GRANULE) {
		uint64_t *pte = c2q_a650_pt_entry(&g_c2q->gpu_sp, addr + off);
		if (pte) *pte = C2Q_PTE_EXTERNAL;
	}
	uint64_t *guard = c2q_a650_pt_entry(&g_c2q->gpu_sp, addr + size);
	if (guard) *guard = g_guard_pte;
	c2q_mark_l2_dirty(addr + size);
	g_used_bytes += span;
	g_live_bos++;
	return addr;
}

void
c2q_gpu_address_free(uint64_t address, uint64_t size)
{
	if (!g_c2q || !c2q_bo_range_ok(address, size)) {
		return;
	}
	uint64_t span = size + C2Q_SMMU_GRANULE;
	if (address + span > C2Q_GPU_BO_END) {
		return;
	}
	uint64_t *guard = c2q_a650_pt_entry(&g_c2q->gpu_sp, address + size);
	if (guard && g_guard_pte != 0ULL && *guard == g_guard_pte) {
		*guard = 0ULL;
		c2q_mark_l2_dirty(address + size);
		c2q_flush_dirty_l2(g_c2q);
		(void)c2q_a650_smmu_tlb_inval_range(g_c2q, &g_c2q->gpu_sp, address + size, C2Q_SMMU_GRANULE);
	}
	uint64_t end = address + span;
	uint32_t ins = 0;
	while (ins < g_free_cnt && g_free[ins].end < address) {
		ins++;
	}
	bool merge_left = (ins > 0 && g_free[ins - 1u].end == address);
	bool merge_right = (ins < g_free_cnt && g_free[ins].start == end);
	if (merge_left && merge_right) {
		g_free[ins - 1u].end = g_free[ins].end;
		memmove(&g_free[ins], &g_free[ins + 1u], (g_free_cnt - ins - 1u) * sizeof(g_free[0]));
		g_free_cnt--;
	} else if (merge_left) {
		g_free[ins - 1u].end = end;
	} else if (merge_right) {
		g_free[ins].start = address;
	} else if (g_free_cnt < C2Q_MAX_FREE_RANGES) {
		memmove(&g_free[ins + 1u], &g_free[ins], (g_free_cnt - ins) * sizeof(g_free[0]));
		g_free[ins].start = address;
		g_free[ins].end = end;
		g_free_cnt++;
		if (g_free_cnt > g_max_holes) {
			g_max_holes = g_free_cnt;
		}
	} else {
		g_lost_bytes += span;
	}
	if (g_used_bytes >= span) {
		g_used_bytes -= span;
	}
	if (g_live_bos > 0) {
		g_live_bos--;
	}
}

void
c2q_gpu_space(uint64_t *used, uint32_t *live, uint64_t *largest, unsigned *holes,
    unsigned *most, uint64_t *lost, uint32_t *refused)
{
	uint64_t best = 0;
	for (uint32_t i = 0; i < g_free_cnt; i++) {
		uint64_t sz = g_free[i].end - g_free[i].start;
		if (sz > best) best = sz;
	}
	*used = g_used_bytes;
	*live = g_live_bos;
	*largest = best;
	*holes = g_free_cnt;
	*most = g_max_holes;
	*lost = g_lost_bytes;
	*refused = g_refused;
}

bool
c2q_gpu_map(uint64_t address, uint64_t phys, bool read_only)
{
	if (!c2q_gpu_accepting() || !g_c2q || !c2q_bo_range_ok(address, C2Q_SMMU_GRANULE) ||
	    !phys || (phys & (C2Q_SMMU_GRANULE - 1u)) || phys >= C2Q_SMMU_PHYS_LIMIT) {
		return false;
	}
	uint64_t *pte = c2q_a650_pt_entry(&g_c2q->gpu_sp, address);
	if (!pte || *pte != C2Q_PTE_EXTERNAL) {
		return false;
	}
	uint64_t attr = read_only ? C2Q_PTE_RO_USER : C2Q_PTE_RW_USER;
	if (g_gpu_coherent) {
		/* MAIR0 index 1 (0xff = Write-Back Cacheable); SH=3 (Inner-Shareable) already set. */
		attr |= (1ULL << 2);
	}
	*pte = phys | attr | C2Q_PTE_EXTERNAL;
	c2q_mark_l2_dirty(address);
	return true;
}

bool
c2q_gpu_mapped(void)
{
	if (!c2q_gpu_ready()) {
		return false;
	}
	c2q_flush_dirty_l2(g_c2q);
	return c2q_a650_smmu_cb_sync(g_c2q, C2Q_GPU_CTX);
}

bool
c2q_gpu_unmap(uint64_t address, uint64_t size)
{
	if (!c2q_gpu_ready() || !c2q_bo_range_ok(address, size)) {
		return false;
	}
	for (uint64_t off = 0; off < size; off += C2Q_SMMU_GRANULE) {
		uint64_t *pte = c2q_a650_pt_entry(&g_c2q->gpu_sp, address + off);
		if (!pte || (*pte != C2Q_PTE_EXTERNAL && !(*pte & C2Q_PTE_EXTERNAL))) {
			return false;
		}
	}
	for (uint64_t off = 0; off < size; off += C2Q_SMMU_GRANULE) {
		uint64_t *pte = c2q_a650_pt_entry(&g_c2q->gpu_sp, address + off);
		*pte = 0ULL;
		c2q_mark_l2_dirty(address + off);
	}
	c2q_flush_dirty_l2(g_c2q);
	struct c2q_unmap_rec *rec = &g_unmap_ring[g_unmap_seq++ & (C2Q_UNMAP_RING - 1u)];
	rec->addr = address;
	rec->size = size;
	rec->last = __atomic_load_n(&g_last_fence, __ATOMIC_RELAXED);
	rec->ret = __atomic_load_n(&g_retired_fence, __ATOMIC_RELAXED);
	return c2q_a650_smmu_tlb_inval_range(g_c2q, &g_c2q->gpu_sp, address, size);
}

void
c2q_gpu_to_memory(void *start, uint64_t size)
{
	if (!start || size == 0) {
		__builtin_arm_dsb(0xf);
		return;
	}
	c2q_a650_inval_range((vm_offset_t)start, (size_t)size);
}

int32_t
c2q_gpu_context_acquire(uint32_t prio)
{
	return (c2q_gpu_ready() && prio == 0u) ? 0 : -1;
}

void
c2q_gpu_context_release(int32_t slot __unused)
{
}

bool
c2q_gpu_context_healthy(int32_t slot __unused)
{
	return c2q_gpu_ready();
}

uint32_t
c2q_gpu_context_faults(int32_t slot __unused)
{
	return __atomic_load_n(&g_gpu_faulted, __ATOMIC_RELAXED) ? 1u : 0u;
}

uint32_t
c2q_gpu_submit_slot(int32_t slot __unused, const uint64_t *addresses, const uint32_t *words, uint32_t count)
{
	if (!c2q_gpu_ready() || !addresses || !words || count == 0 || count > C2Q_MAX_SUBMIT_IBS) {
		return 0;
	}
	for (uint32_t i = 0; i < count; i++) {
		uint64_t bytes = (uint64_t)words[i] * 4ULL;
		if (words[i] == 0 || words[i] > 0xfffffu ||
		    addresses[i] < C2Q_GPU_BO_START || addresses[i] >= C2Q_GPU_BO_END ||
		    bytes > (C2Q_GPU_BO_END - addresses[i])) {
			return 0;
		}
	}

	lck_mtx_lock(&c2q_a650_rb_mtx);
	uint32_t fence = (g_last_fence + 1u) & C2Q_FENCE_MASK;
	if (fence == 0) {
		fence = 1u;
	}
	uint32_t n = 0;
	/* Invalidate CCU depth/color caches across submits (matches Linux a6xx_submit). */
	g_submit_pkt[n++] = c2q_pm4_pkt7(0x46u, 1u);
	g_submit_pkt[n++] = 24u; /* PC_CCU_INVALIDATE_DEPTH */
	g_submit_pkt[n++] = c2q_pm4_pkt7(0x46u, 1u);
	g_submit_pkt[n++] = 25u; /* PC_CCU_INVALIDATE_COLOR */

	for (uint32_t i = 0; i < count; i++) {
		g_submit_pkt[n++] = c2q_pm4_pkt7(0x3fu, 3u); /* CP_INDIRECT_BUFFER */
		g_submit_pkt[n++] = (uint32_t)addresses[i];
		g_submit_pkt[n++] = (uint32_t)(addresses[i] >> 32);
		g_submit_pkt[n++] = words[i];
	}
	g_submit_pkt[n++] = c2q_pm4_pkt4(0x0885u, 1u); /* CP_SCRATCH_REG(2) */
	g_submit_pkt[n++] = fence;
	if (g_gpu_wfi) {
		g_submit_pkt[n++] = c2q_pm4_pkt7(0x12u, 0u); /* CP_WAIT_MEM_WRITES */
		g_submit_pkt[n++] = c2q_pm4_pkt7(0x26u, 0u); /* CP_WAIT_FOR_IDLE */
	}
	g_submit_pkt[n++] = c2q_pm4_pkt7(0x46u, 4u);   /* CP_EVENT_WRITE(CACHE_FLUSH_TS | IRQ) */
	g_submit_pkt[n++] = 4u | (1u << 31);
	g_submit_pkt[n++] = (uint32_t)g_fence_iova;
	g_submit_pkt[n++] = (uint32_t)(g_fence_iova >> 32);
	g_submit_pkt[n++] = fence;

	bool ok = c2q_a650_rb0_push_locked(g_c2q, g_submit_pkt, n);
	if (ok) {
		__atomic_store_n(&g_last_fence, fence, __ATOMIC_RELEASE);
	}
	lck_mtx_unlock(&c2q_a650_rb_mtx);
	return ok ? fence : 0;
}

bool
c2q_gpu_done(uint32_t fence)
{
	if (fence == 0) {
		return true;
	}
	if (!c2q_gpu_accepting()) {
		return false;
	}
	uint32_t ret = c2q_poll_retired();
	return c2q_fence_ge(ret, fence);
}

uint32_t
c2q_gpu_irqs(void)
{
	return __atomic_load_n(&g_gpu_irqs, __ATOMIC_ACQUIRE);
}

void
c2q_gpu_pause(uint32_t seen, uint32_t poll_us, uint32_t longest_us)
{
	if (!__atomic_load_n(&g_gpu_irq_on, __ATOMIC_ACQUIRE)) {
		delay_for_interval(poll_us, NSEC_PER_USEC);
		return;
	}
	assert_wait_timeout((event_t)&g_gpu_irqs, THREAD_UNINT, longest_us, NSEC_PER_USEC);
	if (__atomic_load_n(&g_gpu_irqs, __ATOMIC_ACQUIRE) != seen) {
		clear_wait(current_thread(), THREAD_AWAKENED);
	} else {
		thread_block(THREAD_CONTINUE_NULL);
	}
}

uint32_t
c2q_gpu_retired(void)
{
	return c2q_poll_retired();
}

uint32_t
c2q_gpu_retired_for(uint32_t fence __unused)
{
	return c2q_poll_retired();
}

bool
c2q_gpu_progress(uint64_t *sig)
{
	if (!sig || !g_c2q) {
		return false;
	}
	*sig = ((uint64_t)g_rd(g_c2q->kgsl, A6_CP_RB_RPTR) << 32) |
	    (uint64_t)g_rd(g_c2q->kgsl, A6_CP_STATUS_1);
	return true;
}

uint32_t
c2q_gpu_last_for(int32_t slot __unused)
{
	return __atomic_load_n(&g_last_fence, __ATOMIC_ACQUIRE);
}

uint32_t
c2q_gpu_depth_target(int32_t slot __unused, uint32_t depth)
{
	if (!depth) {
		return 0;
	}
	uint32_t last = __atomic_load_n(&g_last_fence, __ATOMIC_ACQUIRE);
	return last >= depth ? last - depth + 1u : 0u;
}

void
c2q_gpu_speed(uint32_t *mhz, uint32_t *changes)
{
	if (!g_c2q) {
		*mhz = *changes = 0;
		return;
	}
	uint32_t idx = g_c2q->gpu_freq_idx;
	*mhz = (idx <= 7u) ? (c2q_a650_gpu_hz[idx] / 1000000u) : 0u;
	*changes = g_freq_changes;
}

void
c2q_gpu_busy_total(uint64_t *microseconds)
{
	*microseconds = 0;
}

void
c2q_gpu_speed_idle(void)
{
}

void
c2q_gpu_worked(uint64_t *microseconds, uint32_t *submissions, uint32_t by[7])
{
	*microseconds = 0;
	*submissions = 0;
	for (unsigned i = 0; i < 7u; i++) {
		by[i] = 0;
	}
}

void
c2q_gpu_report(const char *why)
{
	if (!g_c2q) {
		return;
	}
	uint32_t ret = c2q_poll_retired();
	uint32_t rptr_mem = g_c2q->rptr_bo.va ? *(volatile uint32_t *)g_c2q->rptr_bo.va : 0u;
	uint32_t rptr = g_rd(g_c2q->kgsl, A6_CP_RB_RPTR);
	uint32_t rbbm = g_rd(g_c2q->kgsl, A6_RBBM_STATUS);
	uint32_t rbbm3 = g_rd(g_c2q->kgsl, A6_RBBM_STATUS3);
	uint32_t int0 = g_rd(g_c2q->kgsl, A6_RBBM_INT_0_STATUS);
	uint32_t cp_int = g_rd(g_c2q->kgsl, A6_CP_INTERRUPT_STATUS);
	uint32_t hwf = g_rd(g_c2q->kgsl, A6_CP_HW_FAULT);
	uint32_t prot = g_rd(g_c2q->kgsl, A6_CP_PROTECT_STATUS);
	uint32_t uche = g_rd(g_c2q->kgsl, A6_UCHE_CLIENT_PF);
	char diag[320];
	snprintf(diag, sizeof(diag),
	    "report why=%s last=%u ret=%u rptr=%u/%u(shd=%u) rbbm=%#x rbbm3=%#x int0=%#x cp_int=%#x hwf=%#x prot=%#x uche=%#x",
	    why, g_last_fence, ret, rptr, g_c2q->rb0_wptr, rptr_mem,
	    rbbm, rbbm3, int0, cp_int, hwf, prot, uche);
	c2q_latch_stop_diag(diag);
	c2q_gpu_say("c2q_adreno6: AnnibaleGPU %s; last=%u retired=%u rptr=%u/%u(shd=%u) scr2=%#x\n",
	    why, g_last_fence, ret, rptr, g_c2q->rb0_wptr,
	    rptr_mem, g_rd(g_c2q->kgsl, A6_CP_SCRATCH_REG(2)));
	c2q_gpu_say("c2q_adreno6: hang rbbm=%#x rbbm3=%#x int0=%#x cp_int=%#x hwf=%#x prot=%#x uche=%#x\n",
	    rbbm, rbbm3, int0, cp_int, hwf, prot, uche);
	c2q_a650_smmu_dump_fault(g_c2q, &g_c2q->gpu_sp);
	c2q_a650_smmu_dump_fault(g_c2q, &g_c2q->gmu_sp);
}

bool
c2q_gpu_recover(void)
{
	/* Recovery is not yet wired for A650; stop cleanly and preserve logs/state. */
	c2q_gpu_stop();
	return false;
}

void
c2q_gpu_stop(void)
{
	if (__atomic_exchange_n(&g_gpu_irq_on, false, __ATOMIC_ACQ_REL)) {
		if (g_c2q && g_c2q->kgsl) {
			g_wr(g_c2q->kgsl, A6_RBBM_INT_0_MASK, 0u);
			g_wr(g_c2q->kgsl, A6_RBBM_INT_CLEAR_CMD, 0xffffffffu);
		}
		gic_v3_spi_mask(C2Q_KGSL_INTID);
		thread_wakeup((event_t)&g_gpu_irqs);
	}
	if (g_c2q) {
		/* Drop OOB_GPU_SET, halt GBIF, reset GMU CM3, and collapse GX/CX so warm oem stop restarts cleanly. */
		if (g_c2q->kgsl && g_c2q->oob_held &&
		    (!g_c2q->gpucc || (g_rd(g_c2q->gpucc, GPUCC_GX_GDSCR) & GDSC_PWR_ON) != 0u)) {
			/* Match SM8250 core_bus_halt(): drain RBBM + GBIF before resetting GMU CM3. */
			g_wr(g_c2q->kgsl, A6_RBBM_GBIF_HALT, 1u);
			for (unsigned i = 0; i < 200u && (g_rd(g_c2q->kgsl, A6_REG(0x0017)) & 1u) == 0u; i++) {
				c2q_a650_udelay(10);
			}
			g_wr(g_c2q->kgsl, A6_GBIF_HALT, 1u);
			for (unsigned i = 0; i < 200u && (g_rd(g_c2q->kgsl, A6_REG(0x3c46)) & 1u) == 0u; i++) {
				c2q_a650_udelay(10);
			}
			g_wr(g_c2q->kgsl, A6_GBIF_HALT, 2u);
			for (unsigned i = 0; i < 200u && (g_rd(g_c2q->kgsl, A6_REG(0x3c46)) & 2u) == 0u; i++) {
				c2q_a650_udelay(10);
			}
		}
		if (g_c2q->gmu) {
			g_wr(g_c2q->gmu, G_HOST2GMU_INTR_CLR, (1u << 30) | (1u << 16));
			g_wr(g_c2q->gmu, G_HFI_CTRL_INIT, 0u);
			g_wr(g_c2q->gmu, G_CM3_FW_INIT_RESULT, 0u);
			g_wr(g_c2q->gmu, G_PWR_COL_CP_RESP, 0u);
			g_wr(g_c2q->gmu, G_CM3_SYSRESET, 1u);
			c2q_a650_udelay(100);
			g_wr(g_c2q->gmu, G_AO_HOST_INTERRUPT_CLR, 0xffffffffu);
			g_wr(g_c2q->gmu, G_GMU2HOST_INTR_CLR, 0xffffffffu);
		}
		if (g_c2q->gpucc) {
			g_wr(g_c2q->gpucc, GPUCC_GX_GDSCR, g_rd(g_c2q->gpucc, GPUCC_GX_GDSCR) | GDSC_SW_COLLAPSE);
			for (unsigned i = 0; i < 100u && (g_rd(g_c2q->gpucc, GPUCC_GX_GDSCR) & GDSC_PWR_ON) != 0u; i++) {
				c2q_a650_udelay(100);
			}
			g_wr(g_c2q->gpucc, GPUCC_CX_GMU_CBCR, g_rd(g_c2q->gpucc, GPUCC_CX_GMU_CBCR) & ~1u);
			c2q_a650_udelay(50);
			g_wr(g_c2q->gpucc, GPUCC_CX_GDSCR, g_rd(g_c2q->gpucc, GPUCC_CX_GDSCR) | GDSC_SW_COLLAPSE);
			for (unsigned i = 0; i < 100u && (g_rd(g_c2q->gpucc, GPUCC_CX_GDSCR) & GDSC_PWR_ON) != 0u; i++) {
				c2q_a650_udelay(100);
			}
			c2q_gpu_say("c2q_adreno6: stop gx=%#x cx=%#x gmu_cbcr=%#x\n",
			    g_rd(g_c2q->gpucc, GPUCC_GX_GDSCR), g_rd(g_c2q->gpucc, GPUCC_CX_GDSCR),
			    g_rd(g_c2q->gpucc, GPUCC_CX_GMU_CBCR));
		}
		g_c2q->oob_held = false;
		g_c2q->gmu_up = false;
	}
	__atomic_store_n(&g_gpu_on, false, __ATOMIC_RELEASE);
}

void
c2q_adreno6_return_quiesce(void)
{
	struct c2q_a650_ctx *c = g_c2q;

	if (c == NULL) {
		return;
	}
	c2q_gpu_stop();
	if (c->smmu != 0 && c->smmu_page != 0 && c->smmu_pages != 0) {
		for (uint32_t m = 0; m < c->smmu_matches && m < 8u; m++) {
			uint32_t smr = g_rd(c->smmu, C2Q_SMMU_SMR(m));
			if ((smr & C2Q_SMR_VALID) != 0u) {
				uint32_t s2cr = g_rd(c->smmu, C2Q_SMMU_S2CR(m));
				uint32_t cb = s2cr & 0xffu;
				if (cb == C2Q_GPU_CTX || cb == C2Q_GMU_CTX) {
					g_wr(c->smmu, C2Q_SMMU_S2CR(m), C2Q_S2CR_FAULT);
					g_wr(c->smmu, C2Q_SMMU_SMR(m), 0u);
				}
			}
		}
		static const uint32_t cbs[2] = { C2Q_GPU_CTX, C2Q_GMU_CTX };
		for (unsigned i = 0; i < 2u; i++) {
			if (cbs[i] < c->smmu_ctxs) {
				uint32_t base = (c->smmu_pages + cbs[i]) * c->smmu_page;
				if (base + c->smmu_page <= C2Q_SMMU_SIZE) {
					g_wr(c->smmu, base + C2Q_SMMU_CB_SCTLR, 0u);
					g_wr(c->smmu, base + C2Q_SMMU_CB_FSR, C2Q_FSR_ALL);
				}
			}
		}
		g_wr(c->smmu, C2Q_SMMU_TLBIALLNSNH, 0u);
		g_wr(c->smmu, C2Q_SMMU_TLBGSYNC, 0u);
		for (unsigned i = 0; i < 200u && (g_rd(c->smmu, C2Q_SMMU_TLBGSTATUS) & 1u) != 0u; i++) {
			c2q_a650_udelay(10);
		}
	}
}
