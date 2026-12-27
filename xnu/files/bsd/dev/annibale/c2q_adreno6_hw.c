/*
 * SM8250-AB (c2q) Adreno 650v3 hardware bring-up stages 2..7.
 *
 * Strictly isolated from bsd/dev/adreno8/ and gated behind boot-arg adreno6=N on c2q.
 * Implements SMMUv500 39-bit Stage-1 page tables, GMU firmware loading & HFI v2 startup,
 * A650 HWCG / CP_PROTECT / UBWC setup, SQE loading, PAS 13 ZAP authentication, RB0 self-test,
 * and AnnibaleGPU service bring-up.
 */
#include "c2q_adreno6_private.h"
#include <pexpert/pexpert.h>
#include <vm/vm_kern.h>

extern bool AnnibaleGPUStart(void);

const uint32_t c2q_a650_gpu_hz[8] = {
	0, 305000000u, 400000000u, 441600000u, 490000000u, 525000000u, 587000000u, 670000000u
};

#define pm4_pkt7 c2q_pm4_pkt7
#define pm4_pkt4 c2q_pm4_pkt4

static uint32_t
c2q_dcache_line(void)
{
	uint64_t ctr;
	__asm__ volatile("mrs %0, ctr_el0" : "=r"(ctr));
	uint32_t l = 4u << ((ctr >> 16) & 0xfu);
	return l >= 16u ? l : 64u;
}

void
c2q_a650_clean_range(vm_offset_t va, size_t len)
{
	uint32_t line = c2q_dcache_line();
	vm_offset_t p = va & ~(vm_offset_t)(line - 1u);
	vm_offset_t end = va + len;
	__builtin_arm_dsb(0xf);
	for (; p < end; p += line) {
		__asm__ volatile("dc cvac, %0" :: "r"(p) : "memory");
	}
	__builtin_arm_dsb(0xf);
}

void
c2q_a650_inval_range(vm_offset_t va, size_t len)
{
	uint32_t line = c2q_dcache_line();
	vm_offset_t p = va & ~(vm_offset_t)(line - 1u);
	vm_offset_t end = va + len;
	for (; p < end; p += line) {
		__asm__ volatile("dc civac, %0" :: "r"(p) : "memory");
	}
	__builtin_arm_dsb(0xf);
}

void
c2q_a650_udelay(uint32_t us)
{
	uint64_t t0 = mach_absolute_time(), ns = 0;
	uint64_t target = (uint64_t)us * 1000ULL;
	while (ns < target) {
		absolutetime_to_nanoseconds(mach_absolute_time() - t0, &ns);
	}
}

static bool
poll_mask(vm_offset_t base, vm_offset_t off, uint32_t mask, uint32_t want, uint32_t timeout_us, uint32_t *out)
{
	uint64_t t0 = mach_absolute_time(), ns = 0;
	uint64_t limit = (uint64_t)timeout_us * 1000ULL;
	for (;;) {
		uint32_t v = g_rd(base, off);
		if ((v & mask) == want) {
			if (out) *out = v;
			return true;
		}
		absolutetime_to_nanoseconds(mach_absolute_time() - t0, &ns);
		if (ns >= limit) {
			if (out) *out = v;
			return false;
		}
		c2q_a650_udelay(50);
	}
}

/* ---- Stage 2: GCC + GPUCC CX domain & clocks ---- */
static bool
enable_cbcr(vm_offset_t base, vm_offset_t off, const char *name, bool poll_off)
{
	uint32_t v = g_rd(base, off);
	if (!(v & CBCR_ENABLE)) {
		g_wr(base, off, v | CBCR_ENABLE);
	}
	if (!poll_off) {
		c2q_gpu_say("c2q_adreno6: clk %s %#x -> %#x\n", name, v, g_rd(base, off));
		return true;
	}
	uint32_t final_v = 0;
	bool ok = poll_mask(base, off, CBCR_CLK_OFF, 0, 10000, &final_v);
	c2q_gpu_say("c2q_adreno6: clk %s %#x -> %#x (%s)\n", name, v, final_v, ok ? "ON" : "TIMEOUT");
	return ok;
}

bool
c2q_a650_stage2_cx(struct c2q_a650_ctx *c)
{
	c->gmu = ml_io_map(C2Q_GMU_PHYS, C2Q_GMU_SIZE);
	c->rscc = ml_io_map(C2Q_RSCC_PHYS, C2Q_RSCC_SIZE);
	c->smmu = ml_io_map(C2Q_SMMU_PHYS, C2Q_SMMU_SIZE);
	c->kgsl = ml_io_map(C2Q_KGSL_PHYS, C2Q_KGSL_SIZE);
	if (!c->gcc || !c->gpucc || !c->gmu || !c->rscc || !c->smmu || !c->kgsl) {
		c2q_gpu_say("c2q_adreno6: s2 failed to map MMIO blocks\n");
		return false;
	}

	/* 1. GCC GPU interconnect branches (halt reports on AON branches can lag; don't abort blindly) */
	(void)enable_cbcr(c->gcc, GCC_DDRSS_GPU_AXI_CBCR, "gcc_axi", false);
	(void)enable_cbcr(c->gcc, GCC_GPU_MEMNOC_GFX_CBCR, "gcc_memnoc", false);
	(void)enable_cbcr(c->gcc, GCC_GPU_SNOC_DVM_GFX_CBCR, "gcc_snoc_dvm", false);

	/* 2. Enable GPUCC CX GDSC */
	uint32_t cx = g_rd(c->gpucc, GPUCC_CX_GDSCR);
	if (!(cx & GDSC_PWR_ON)) {
		g_wr(c->gpucc, GPUCC_CX_GDSCR, cx & ~GDSC_SW_COLLAPSE);
		if (!poll_mask(c->gpucc, GPUCC_CX_GDSCR, GDSC_PWR_ON, GDSC_PWR_ON, 20000, &cx)) {
			c2q_gpu_say("c2q_adreno6: s2 CX GDSC timeout: %#x\n", cx);
			return false;
		}
	}
	c2q_gpu_say("c2q_adreno6: s2 CX GDSC ON (%#x)\n", cx);

	/* 3. Enable GPUCC AHB/CXO/CX_GMU (GPLL0_OUT_MAIN_DIV is already running -> 200 MHz GMU) */
	if (!enable_cbcr(c->gpucc, GPUCC_AHB_CBCR, "gpu_ahb", false) ||
	    !enable_cbcr(c->gpucc, GPUCC_CRC_AHB_CBCR, "gpu_crc_ahb", false) ||
	    !enable_cbcr(c->gpucc, GPUCC_CXO_CBCR, "gpu_cxo", true)) {
		return false;
	}
	uint32_t rcgr_cmd = g_rd(c->gpucc, GPUCC_GMU_RCGR);
	uint32_t rcgr_cfg = g_rd(c->gpucc, GPUCC_GMU_RCGR + 4u);
	c2q_gpu_say("c2q_adreno6: s2 gmu_rcgr cmd=%#x cfg=%#x gpll0=%#x\n",
	    rcgr_cmd, rcgr_cfg, g_rd(c->gcc, GCC_GPLL0_MODE));
	if ((rcgr_cfg & 0x700u) == 0u) {
		/* gpucc-sm8250.c: P_GPLL0_OUT_MAIN_DIV (src_sel=6) / 1.5 (hid_div=2) = 200 MHz. */
		uint32_t new_cfg = (rcgr_cfg & ~0x71fu) | (6u << 8) | 2u;
		g_wr(c->gpucc, GPUCC_GMU_RCGR + 4u, new_cfg);
		g_wr(c->gpucc, GPUCC_GMU_RCGR, rcgr_cmd | RCG_UPDATE);
		uint32_t cmd_rb = 0;
		bool rcgr_ok = poll_mask(c->gpucc, GPUCC_GMU_RCGR, RCG_UPDATE, 0u, 10000, &cmd_rb);
		c2q_gpu_say("c2q_adreno6: s2 gmu_rcgr 200MHz cfg=%#x->%#x cmd=%#x (%s)\n",
		    rcgr_cfg, g_rd(c->gpucc, GPUCC_GMU_RCGR + 4u), cmd_rb, rcgr_ok ? "OK" : "TIMEOUT");
	}
	if (!enable_cbcr(c->gpucc, GPUCC_CX_GMU_CBCR, "gpu_cx_gmu", true)) {
		return false;
	}
	c2q_a650_udelay(200);

	/* 4. Read back SMMUv500 IDs & stream tables (read-only) */
	uint32_t idr0 = g_rd(c->smmu, C2Q_SMMU_IDR0);
	uint32_t idr1 = g_rd(c->smmu, C2Q_SMMU_IDR1);
	uint32_t idr2 = g_rd(c->smmu, C2Q_SMMU_IDR2);
	uint32_t idr7 = g_rd(c->smmu, C2Q_SMMU_IDR7);
	uint32_t scr0 = g_rd(c->smmu, C2Q_SMMU_SCR0);
	uint32_t sgfsr = g_rd(c->smmu, C2Q_SMMU_SGFSR);
	c->smmu_page = (idr1 >> 31) ? 0x10000u : 0x1000u;
	c->smmu_pages = 2u << ((idr1 >> 28) & 7u);
	c->smmu_ctxs = idr1 & 0xffu;
	c->smmu_matches = idr0 & 0xffu;
	c2q_gpu_say("c2q_adreno6: s2 smmu idr0=%#x idr1=%#x idr2=%#x idr7=%#x scr0=%#x sgfsr=%#x\n",
	    idr0, idr1, idr2, idr7, scr0, sgfsr);
	c2q_gpu_say("c2q_adreno6: s2 smmu layout: page=%#x pages=%u ctxs=%u matches=%u\n",
	    c->smmu_page, c->smmu_pages, c->smmu_ctxs, c->smmu_matches);
	for (uint32_t i = 0; i < c->smmu_matches && i < 8u; i++) {
		uint32_t smr = g_rd(c->smmu, C2Q_SMMU_SMR(i));
		uint32_t s2cr = g_rd(c->smmu, C2Q_SMMU_S2CR(i));
		if (smr & C2Q_SMR_VALID) {
			c2q_gpu_say("c2q_adreno6: s2 smr[%u]=%#x s2cr=%#x\n", i, smr, s2cr);
		}
	}
	for (uint32_t cb = 0; cb < 4u && cb < c->smmu_ctxs; cb++) {
		uint32_t base = (c->smmu_pages + cb) * c->smmu_page;
		if (base + c->smmu_page <= C2Q_SMMU_SIZE) {
			c2q_gpu_say("c2q_adreno6: s2 cb%u cbar=%#x sctlr=%#x fsr=%#x\n",
			    cb, g_rd(c->smmu, c->smmu_page + C2Q_SMMU_CBAR(cb)),
			    g_rd(c->smmu, base + C2Q_SMMU_CB_SCTLR),
			    g_rd(c->smmu, base + C2Q_SMMU_CB_FSR));
		}
	}

	/* 5. Read back GMU & RSCC front registers */
	c2q_gpu_say("c2q_adreno6: s2 gmu reset=%#x boot=%#x fw_res=%#x hfi=%#x ao_int=%#x sptp=%#x rscc_st=%#x rscc_busy=%#x\n",
	    g_rd(c->gmu, G_CM3_SYSRESET), g_rd(c->gmu, G_CM3_BOOT_CONFIG),
	    g_rd(c->gmu, G_CM3_FW_INIT_RESULT), g_rd(c->gmu, G_HFI_CTRL_STATUS),
	    g_rd(c->gmu, G_AO_HOST_INTERRUPT_STATUS), g_rd(c->gmu, G_SPTPRAC_PWR_CLK_STATUS),
	    g_rd(c->rscc, RSCC_RSC_STATUS0_DRV0), g_rd(c->rscc, RSCC_SEQ_BUSY_DRV0));
	c2q_gpu_say("c2q_adreno6: s2 PASS\n");
	return true;
}

/* ---- Stage 3: SMMUv500 39-bit Stage-1 page tables & GMU buffers ---- */
static struct c2q_pt_table *
pt_find(struct c2q_smmu_space *sp, uint32_t level, uint32_t idx)
{
	if (level == 2u && idx < C2Q_L2_CACHE_SLOTS) {
		return sp->l2_map[idx];
	}
	for (uint32_t i = 0; i < sp->table_count; i++) {
		if (sp->tables[i].level == level && sp->tables[i].index == idx) {
			return &sp->tables[i];
		}
	}
	return NULL;
}

static struct c2q_pt_table *
pt_alloc(struct c2q_smmu_space *sp, uint32_t level, uint32_t idx)
{
	struct c2q_pt_table *existing = pt_find(sp, level, idx);
	if (existing) return existing;
	if (sp->table_count >= C2Q_MAX_TABLES) return NULL;
	struct c2q_pt_table *above = NULL;
	if (level > 0) {
		above = pt_alloc(sp, level - 1u, idx >> 9);
		if (!above) return NULL;
	}
	vm_offset_t va = 0;
	if (kmem_alloc(kernel_map, &va, PAGE_SIZE, KMA_KOBJECT | KMA_ZERO | KMA_DATA,
	    VM_KERN_MEMORY_IOKIT) != KERN_SUCCESS) {
		return NULL;
	}
	uint64_t pa = kvtophys(va);
	if (!pa || pa >= C2Q_SMMU_PHYS_LIMIT || (pa & (C2Q_SMMU_GRANULE - 1u))) {
		kmem_free(kernel_map, va, PAGE_SIZE);
		return NULL;
	}
	c2q_a650_clean_range(va, C2Q_SMMU_GRANULE);
	struct c2q_pt_table *t = &sp->tables[sp->table_count++];
	t->va = va;
	t->pa = pa;
	t->level = level;
	t->index = idx;
	if (level == 2u && idx < C2Q_L2_CACHE_SLOTS) {
		sp->l2_map[idx] = t;
	}
	if (above) {
		uint64_t *slot = &((uint64_t *)above->va)[idx & 0x1ffu];
		*slot = pa | C2Q_PTE_TABLE;
		c2q_a650_clean_range((vm_offset_t)slot, sizeof(*slot));
	}
	return t;
}

bool
c2q_a650_pt_ensure(struct c2q_smmu_space *sp, uint64_t iova)
{
	if (iova >= C2Q_SMMU_VA_LIMIT) {
		return false;
	}
	return pt_alloc(sp, 2u, (uint32_t)(iova >> 21)) != NULL;
}

uint64_t *
c2q_a650_pt_entry(struct c2q_smmu_space *sp, uint64_t iova)
{
	if (iova >= C2Q_SMMU_VA_LIMIT) {
		return NULL;
	}
	struct c2q_pt_table *l2 = pt_find(sp, 2u, (uint32_t)(iova >> 21));
	if (!l2) {
		return NULL;
	}
	return &((uint64_t *)l2->va)[(iova >> 12) & 0x1ffu];
}

static bool
sp_map_4k(struct c2q_smmu_space *sp, uint64_t iova, uint64_t pa, uint64_t attr)
{
	if (iova >= C2Q_SMMU_VA_LIMIT || pa >= C2Q_SMMU_PHYS_LIMIT ||
	    ((iova | pa) & (C2Q_SMMU_GRANULE - 1u))) {
		return false;
	}
	struct c2q_pt_table *l2 = pt_alloc(sp, 2u, (uint32_t)(iova >> 21));
	if (!l2) return false;
	((uint64_t *)l2->va)[(iova >> 12) & 0x1ffu] = pa | attr;
	return true;
}

static bool
sp_map_buf(struct c2q_smmu_space *sp, struct c2q_gpu_buf *b, uint64_t iova, size_t size, uint64_t attr)
{
	size = (size + C2Q_SMMU_GRANULE - 1u) & ~(size_t)(C2Q_SMMU_GRANULE - 1u);
	if (!b->va) {
		vm_offset_t va = 0;
		if (kmem_alloc(kernel_map, &va, size, KMA_KOBJECT | KMA_ZERO | KMA_DATA,
		    VM_KERN_MEMORY_IOKIT) != KERN_SUCCESS) {
			c2q_gpu_say("c2q_adreno6: alloc %#zx failed for %s\n", size, sp->name);
			return false;
		}
		b->va = va;
		b->size = size;
	}
	b->iova = iova;
	c2q_a650_clean_range(b->va, size);
	for (size_t off = 0; off < size; off += C2Q_SMMU_GRANULE) {
		uint64_t pa = kvtophys(b->va + off);
		if (!sp_map_4k(sp, iova + off, pa, attr)) {
			c2q_gpu_say("c2q_adreno6: map fail %s iova=%#llx pa=%#llx\n",
			    sp->name, (unsigned long long)(iova + off), (unsigned long long)pa);
			return false;
		}
	}
	return true;
}

bool
c2q_a650_smmu_cb_sync(struct c2q_a650_ctx *c, uint32_t cb)
{
	uint32_t base = (c->smmu_pages + cb) * c->smmu_page;
	g_wr(c->smmu, base + C2Q_SMMU_CB_TLBSYNC, 0);
	uint32_t st = 0;
	return poll_mask(c->smmu, base + C2Q_SMMU_CB_TLBSTATUS, 1u, 0u, 50000, &st);
}

bool
c2q_a650_smmu_tlb_inval_range(struct c2q_a650_ctx *c, struct c2q_smmu_space *sp, uint64_t va, uint64_t size)
{
	if (!c || !sp || !sp->on || size == 0) {
		return true;
	}
	uint32_t cb = (c->smmu_pages + sp->ctx) * c->smmu_page;
	uint64_t start = va & ~(uint64_t)(C2Q_SMMU_GRANULE - 1u);
	uint64_t end = (va + size + C2Q_SMMU_GRANULE - 1u) & ~(uint64_t)(C2Q_SMMU_GRANULE - 1u);
	if ((end - start) / C2Q_SMMU_GRANULE > 64u) {
		g_wr(c->smmu, cb + C2Q_SMMU_CB_TLBASID, sp->ctx);
	} else {
		for (uint64_t addr = start; addr < end; addr += C2Q_SMMU_GRANULE) {
			uint64_t tlbiva = (((uint64_t)sp->ctx & 0xffULL) << 48) | ((addr >> 12) & 0xfffffffffULL);
			g_wr64(c->smmu, cb + C2Q_SMMU_CB_TLBIVA, tlbiva);
		}
	}
	return c2q_a650_smmu_cb_sync(c, sp->ctx);
}

static bool
smmu_cb_sync(struct c2q_a650_ctx *c, uint32_t cb)
{
	return c2q_a650_smmu_cb_sync(c, cb);
}

static bool
smmu_enable_space(struct c2q_a650_ctx *c, struct c2q_smmu_space *sp, uint64_t probe_va)
{
	if (sp->ctx >= c->smmu_ctxs || sp->match >= c->smmu_matches || !sp->table_count) {
		c2q_gpu_say("c2q_adreno6: s3 invalid %s ctx=%u match=%u\n", sp->name, sp->ctx, sp->match);
		return false;
	}
	for (uint32_t i = 0; i < sp->table_count; i++) {
		c2q_a650_clean_range(sp->tables[i].va, C2Q_SMMU_GRANULE);
	}
	uint32_t cb_base = (c->smmu_pages + sp->ctx) * c->smmu_page;
	if (cb_base + c->smmu_page > C2Q_SMMU_SIZE) {
		c2q_gpu_say("c2q_adreno6: s3 cb%u outside mapped SMMU\n", sp->ctx);
		return false;
	}
	uint32_t gpu_coh = 0u;
	if (sp == &c->gpu_sp) {
		(void)PE_parse_boot_argn("gpu_coherent", &gpu_coh, sizeof(gpu_coh));
	}
	uint32_t shcfg = (sp == &c->gpu_sp && gpu_coh == 1u) ? 0u : C2Q_S2CR_SHCFG_NSH;
	uint32_t smr = C2Q_SMR_VALID | ((sp->mask & 0x7fffu) << 16) | (sp->stream & 0x7fffu);
	uint32_t s2cr = shcfg | sp->ctx;
	uint64_t root = sp->tables[0].pa | ((uint64_t)sp->ctx << 48);

	g_wr(c->smmu, C2Q_SMMU_S2CR(sp->match), C2Q_S2CR_FAULT | C2Q_S2CR_SHCFG_NSH);
	g_wr(c->smmu, C2Q_SMMU_SMR(sp->match), smr);
	if (g_rd(c->smmu, C2Q_SMMU_SMR(sp->match)) != smr) {
		c2q_gpu_say("c2q_adreno6: s3 %s SMR write rejected\n", sp->name);
		return false;
	}
	g_wr(c->smmu, cb_base + C2Q_SMMU_CB_SCTLR, 0);
	g_wr(c->smmu, c->smmu_page + C2Q_SMMU_CBA2R(sp->ctx), 1u);
	g_wr(c->smmu, c->smmu_page + C2Q_SMMU_CBAR(sp->ctx), C2Q_STAGE_1);
	g_wr(c->smmu, cb_base + C2Q_SMMU_CB_TCR2, C2Q_TCR2_39_BITS);
	g_wr(c->smmu, cb_base + C2Q_SMMU_CB_TCR, C2Q_TCR_39_BITS);
	g_wr64(c->smmu, cb_base + C2Q_SMMU_CB_TTBR0, root);
	g_wr64(c->smmu, cb_base + C2Q_SMMU_CB_TTBR1, 0);
	g_wr(c->smmu, cb_base + C2Q_SMMU_CB_MAIR0, C2Q_MAIR0_NORMAL);
	g_wr(c->smmu, cb_base + C2Q_SMMU_CB_MAIR1, 0);
	g_wr(c->smmu, cb_base + C2Q_SMMU_CB_FSR, C2Q_FSR_ALL);
	if (!smmu_cb_sync(c, sp->ctx)) {
		c2q_gpu_say("c2q_adreno6: s3 %s TLBSYNC timeout\n", sp->name);
		return false;
	}
	g_wr(c->smmu, cb_base + C2Q_SMMU_CB_SCTLR, C2Q_SCTLR_ON);
	uint32_t sctlr_rb = g_rd(c->smmu, cb_base + C2Q_SMMU_CB_SCTLR);
	if (sctlr_rb != C2Q_SCTLR_ON) {
		c2q_gpu_say("c2q_adreno6: s3 %s SCTLR rb=%#x\n", sp->name, sctlr_rb);
		return false;
	}

	/* Optional ATOS check if supported (IDR0.ATOSNS == 0) */
	uint32_t idr0 = g_rd(c->smmu, C2Q_SMMU_IDR0);
	if (!(idr0 & (1u << 26)) && probe_va != 0) {
		g_wr(c->smmu, cb_base + C2Q_SMMU_CB_ATS1PR, (uint32_t)probe_va);
		uint32_t atsr = 0;
		if (poll_mask(c->smmu, cb_base + C2Q_SMMU_CB_ATSR, 1u, 0u, 10000, &atsr)) {
			uint64_t par = (uint64_t)g_rd(c->smmu, cb_base + C2Q_SMMU_CB_PAR) |
			    ((uint64_t)g_rd(c->smmu, cb_base + C2Q_SMMU_CB_PAR + 4u) << 32);
			c2q_gpu_say("c2q_adreno6: s3 %s ATOS(%#llx) -> par=%#llx\n",
			    sp->name, (unsigned long long)probe_va, (unsigned long long)par);
		}
	}

	g_wr(c->smmu, C2Q_SMMU_S2CR(sp->match), s2cr);
	uint32_t s2cr_rb = g_rd(c->smmu, C2Q_SMMU_S2CR(sp->match));
	uint32_t fsr = g_rd(c->smmu, cb_base + C2Q_SMMU_CB_FSR);
	c2q_gpu_say("c2q_adreno6: s3 %s cb=%u match=%u sid=%#x mask=%#x tables=%u root=%#llx s2cr=%#x fsr=%#x\n",
	    sp->name, sp->ctx, sp->match, sp->stream, sp->mask, sp->table_count,
	    (unsigned long long)sp->tables[0].pa, s2cr_rb, fsr);
	/* Bits [10:9] are read-only FORMAT (2 = AArch64); mask with C2Q_FSR_ALL for fault bits only. */
	sp->on = ((fsr & C2Q_FSR_ALL) == 0u);
	return sp->on;
}

void
c2q_a650_smmu_dump_fault(struct c2q_a650_ctx *c, struct c2q_smmu_space *sp)
{
	uint32_t base = (c->smmu_pages + sp->ctx) * c->smmu_page;
	uint32_t fsr = g_rd(c->smmu, base + C2Q_SMMU_CB_FSR);
	uint64_t far = (uint64_t)g_rd(c->smmu, base + C2Q_SMMU_CB_FAR_LO) |
	    ((uint64_t)g_rd(c->smmu, base + C2Q_SMMU_CB_FAR_HI) << 32);
	uint32_t fsynr = g_rd(c->smmu, base + C2Q_SMMU_CB_FSYNR0);
	if (fsr & C2Q_FSR_ALL) {
		c2q_gpu_say("c2q_adreno6: SMMU FAULT %s cb=%u fsr=%#x far=%#llx fsynr0=%#x sgfsr=%#x\n",
		    sp->name, sp->ctx, fsr, (unsigned long long)far, fsynr, g_rd(c->smmu, C2Q_SMMU_SGFSR));
	}
}

static void
smmu_dump_fault(struct c2q_a650_ctx *c, struct c2q_smmu_space *sp)
{
	c2q_a650_smmu_dump_fault(c, sp);
}

bool
c2q_a650_stage3_smmu(struct c2q_a650_ctx *c)
{
	/* Clear global fault latch before programming contexts */
	uint32_t sgfsr = g_rd(c->smmu, C2Q_SMMU_SGFSR);
	if (sgfsr) {
		c2q_gpu_say("c2q_adreno6: s3 clearing inherited SGFSR=%#x\n", sgfsr);
		g_wr(c->smmu, C2Q_SMMU_SGFSR, sgfsr);
	}

	c->gmu_sp = (struct c2q_smmu_space){
		.name = "gmu", .ctx = C2Q_GMU_CTX, .match = C2Q_GMU_MATCH,
		.stream = C2Q_GMU_STREAM, .mask = C2Q_GMU_STREAM_MASK,
	};
	c->gpu_sp = (struct c2q_smmu_space){
		.name = "gpu", .ctx = C2Q_GPU_CTX, .match = C2Q_GPU_MATCH,
		.stream = C2Q_GPU_STREAM, .mask = C2Q_GPU_STREAM_MASK,
	};

	if (!pt_alloc(&c->gmu_sp, 0, 0) || !pt_alloc(&c->gpu_sp, 0, 0)) {
		c2q_gpu_say("c2q_adreno6: s3 L0 alloc failed\n");
		return false;
	}
	if (!sp_map_buf(&c->gmu_sp, &c->gmu_icache, C2Q_GMU_ICACHE_VA, C2Q_GMU_ICACHE_SIZE, C2Q_PTE_RW_PRIV) ||
	    !sp_map_buf(&c->gmu_sp, &c->gmu_dummy, C2Q_GMU_DUMMY_VA, C2Q_SMMU_GRANULE, C2Q_PTE_RW_USER | C2Q_PTE_XN) ||
	    !sp_map_buf(&c->gmu_sp, &c->gmu_hfi, C2Q_GMU_HFI_VA, C2Q_GMU_HFI_SIZE, C2Q_PTE_RW_USER | C2Q_PTE_XN) ||
	    !sp_map_buf(&c->gmu_sp, &c->gmu_log, C2Q_GMU_LOG_VA, C2Q_GMU_LOG_SIZE, C2Q_PTE_RW_USER | C2Q_PTE_XN)) {
		return false;
	}
	/* Pre-allocate GPU Stage 5/6 buffers in CB0 before enabling CB0 */
	if (!sp_map_buf(&c->gpu_sp, &c->sqe_bo, C2Q_GPU_SQE_VA, 0x10000u, C2Q_PTE_RW_PRIV) ||
	    !sp_map_buf(&c->gpu_sp, &c->rb0_bo, C2Q_GPU_RB0_VA, C2Q_GPU_RB0_SIZE, C2Q_PTE_RW_PRIV | C2Q_PTE_XN) ||
	    !sp_map_buf(&c->gpu_sp, &c->scratch_bo, C2Q_GPU_SCRATCH_VA, C2Q_SMMU_GRANULE, C2Q_PTE_RW_PRIV | C2Q_PTE_XN) ||
	    !sp_map_buf(&c->gpu_sp, &c->rptr_bo, C2Q_GPU_RPTR_VA, C2Q_SMMU_GRANULE, C2Q_PTE_RW_PRIV | C2Q_PTE_XN)) {
		return false;
	}
	/* Map an RW_USER alias of scratch_bo so Stage 6 verifies both RW_PRIV and RW_USER writes. */
	if (!sp_map_4k(&c->gpu_sp, C2Q_GPU_SCRATCH_USER_VA, kvtophys(c->scratch_bo.va), C2Q_PTE_RW_USER | C2Q_PTE_XN)) {
		c2q_gpu_say("c2q_adreno6: s3 scratch RW_USER alias map failed\n");
		return false;
	}

	g_wr(c->smmu, C2Q_SMMU_TLBIALLNSNH, 0xffffffffu);
	g_wr(c->smmu, C2Q_SMMU_TLBGSYNC, 0xffffffffu);
	uint32_t gst = 0;
	if (!poll_mask(c->smmu, C2Q_SMMU_TLBGSTATUS, 1u, 0u, 50000, &gst)) {
		c2q_gpu_say("c2q_adreno6: s3 global TLBSYNC timeout %#x\n", gst);
		return false;
	}

	if (!smmu_enable_space(c, &c->gmu_sp, C2Q_GMU_HFI_VA) ||
	    !smmu_enable_space(c, &c->gpu_sp, C2Q_GPU_RB0_VA)) {
		return false;
	}
	c->smmu_ok = 1u;
	c2q_gpu_say("c2q_adreno6: s3 PASS\n");
	return true;
}

/* ---- Stage 4: GMU firmware load, RSCC wake & HFI v2 start ---- */
struct gmu_blk_hdr {
	uint32_t addr, size, type, value;
	uint32_t data[];
};

static uint32_t
pick_arc_vote(const uint16_t *pri, uint32_t pcnt, const uint16_t *sec, uint32_t scnt, uint32_t lvl)
{
	uint32_t pi = 0, si = 0;
	for (uint32_t j = 0; j < pcnt; j++) {
		if (pri[j] >= lvl) {
			pi = j;
			break;
		} else if (pri[j]) {
			pi = j;
		}
	}
	for (uint32_t j = 0; j < scnt; j++) {
		if (sec[j] >= lvl) {
			si = j;
			break;
		} else if (sec[j]) {
			si = j;
		}
	}
	return ((uint32_t)pri[pi] << 16) | (si << 8) | pi;
}

static void
hfi_init_queues(struct c2q_a650_ctx *c)
{
	uint8_t *base = (uint8_t *)c->gmu_hfi.va;
	memset(base, 0, c->gmu_hfi.size);
	struct c2q_hfi_qtbl_hdr *tbl = (struct c2q_hfi_qtbl_hdr *)base;
	struct c2q_hfi_qhdr *qh = (struct c2q_hfi_qhdr *)(base + sizeof(*tbl));
	tbl->version = 0;
	tbl->size = (uint32_t)(sizeof(*tbl) + 2u * sizeof(*qh));
	tbl->qhdr0_offset = (uint32_t)(sizeof(*tbl) >> 2);
	tbl->qhdr_size = (uint32_t)(sizeof(*qh) >> 2);
	tbl->num_queues = 2u;
	tbl->active_queues = 2u;

	for (uint32_t i = 0; i < 2u; i++) {
		qh[i].status = 1u;
		qh[i].iova = (uint32_t)c->gmu_hfi.iova + 0x1000u * (i + 1u);
		qh[i].type = (10u << 8) | i;
		qh[i].size = 0x1000u >> 2;
		qh[i].rx_watermark = 1u;
		qh[i].tx_watermark = 1u;
		qh[i].rx_request = 1u;
	}
	c2q_a650_clean_range(c->gmu_hfi.va, c->gmu_hfi.size);
}

static bool
hfi_send_msg(struct c2q_a650_ctx *c, uint32_t id, void *data, uint32_t bytes, const char *name)
{
	uint8_t *base = (uint8_t *)c->gmu_hfi.va;
	struct c2q_hfi_qhdr *tx = (struct c2q_hfi_qhdr *)(base + sizeof(struct c2q_hfi_qtbl_hdr));
	struct c2q_hfi_qhdr *rx = tx + 1;
	uint32_t *txd = (uint32_t *)(base + 0x1000u);
	uint32_t *rxd = (uint32_t *)(base + 0x2000u);
	uint32_t dwords = bytes >> 2;
	uint32_t seq = (++c->hfi_seq) % 0xfffu;
	uint32_t *words = (uint32_t *)data;
	words[0] = (seq << 20) | (C2Q_HFI_MSG_CMD << 16) | (dwords << 8) | id;

	c2q_a650_inval_range((vm_offset_t)tx, sizeof(*tx));
	uint32_t wi = tx->write_index;
	for (uint32_t i = 0; i < dwords; i++) {
		txd[wi] = words[i];
		wi = (wi + 1u) % tx->size;
	}
	while (wi % 4u) {
		txd[wi] = 0xfafafafau;
		wi = (wi + 1u) % tx->size;
	}
	c2q_a650_clean_range((vm_offset_t)txd, 0x1000u);
	tx->write_index = wi;
	c2q_a650_clean_range((vm_offset_t)tx, sizeof(*tx));
	g_wr(c->gmu, G_HOST2GMU_INTR_SET, 1u);

	uint32_t info = 0;
	if (!poll_mask(c->gmu, G_GMU2HOST_INTR_INFO, 1u, 1u, 50000, &info)) {
		c2q_gpu_say("c2q_adreno6: HFI %s seq=%u timeout info=%#x hfi_st=%#x ao=%#x fw_res=%#x\n",
		    name, seq, info, g_rd(c->gmu, G_HFI_CTRL_STATUS),
		    g_rd(c->gmu, G_AO_HOST_INTERRUPT_STATUS), g_rd(c->gmu, G_CM3_FW_INIT_RESULT));
		smmu_dump_fault(c, &c->gmu_sp);
		return false;
	}
	g_wr(c->gmu, G_GMU2HOST_INTR_CLR, 1u);

	uint32_t last_hdr = 0, last_ret = 0, last_err = 0, last_ri = 0, last_wi = 0;
	for (int tries = 0; tries < 8; tries++) {
		c2q_a650_inval_range((vm_offset_t)rx, sizeof(*rx));
		c2q_a650_inval_range((vm_offset_t)rxd, 0x1000u);
		last_ri = rx->read_index;
		last_wi = rx->write_index;
		if (last_ri == last_wi) {
			break;
		}
		uint32_t ri = last_ri;
		uint32_t hdr = rxd[ri];
		uint32_t rdw = (hdr >> 8) & 0xffu;
		uint32_t rid = hdr & 0xffu;
		uint32_t rtype = (hdr >> 16) & 0xfu;
		struct c2q_hfi_resp resp = { 0 };
		uint32_t take = rdw < (sizeof(resp) >> 2) ? rdw : (sizeof(resp) >> 2);
		for (uint32_t i = 0; i < rdw; i++) {
			uint32_t w = rxd[ri];
			if (i < take) ((uint32_t *)&resp)[i] = w;
			ri = (ri + 1u) % rx->size;
		}
		ri = ((ri + 3u) & ~3u) % rx->size;
		rx->read_index = ri;
		c2q_a650_clean_range((vm_offset_t)rx, sizeof(*rx));
		last_hdr = hdr;
		last_ret = resp.ret_header;
		last_err = resp.error;

		if (rid == C2Q_HFI_F2H_MSG_ERROR) {
			c2q_gpu_say("c2q_adreno6: HFI FW ERROR code=%#x\n", resp.ret_header);
			continue;
		}
		if ((rid == C2Q_HFI_F2H_MSG_ACK || rtype == 1u) &&
		    ((resp.ret_header >> 20) & 0xfffu) == seq) {
			c2q_gpu_say("c2q_adreno6: HFI %s seq=%u ACK (hdr=%#x) err=%u\n",
			    name, seq, hdr, resp.error);
			return resp.error == 0;
		}
	}
	c2q_gpu_say("c2q_adreno6: HFI %s seq=%u no matching ACK (info=%#x hfi_st=%#x ri=%u wi=%u hdr=%#x ret=%#x err=%u)\n",
	    name, seq, info, g_rd(c->gmu, G_HFI_CTRL_STATUS), last_ri, last_wi, last_hdr, last_ret, last_err);
	return false;
}

bool
c2q_a650_stage4_gmu(struct c2q_a650_ctx *c)
{
	uint64_t fw_size = 0;
	int disk = -1;
	const uint8_t *fw = annibale_image_file("fw", "a650_gmu.bin", &fw_size, &disk);
	if (!fw || fw_size < 0x100u || fw_size > 0x40000u) {
		c2q_gpu_say("c2q_adreno6: s4 missing fw/a650_gmu.bin (size=%llu)\n", (unsigned long long)fw_size);
		return false;
	}
	c2q_gpu_say("c2q_adreno6: s4 loaded fw/a650_gmu.bin %llu B from md%d\n", (unsigned long long)fw_size, disk);

	/* 1. Vote veto for FAL10 & enable TCM retention */
	g_wr(c->gmu, G_FALNEXT_INTF, 1u);
	g_wr(c->gmu, G_FAL_INTF, 1u);
	g_wr(c->gmu, G_GENERAL_7, 1u);

	/* 2. Initialize RSCC + PDC (a6xx_gmu_rpmh_init, pdc_in_aop=true on A650) */
	c->pdc = ml_io_map(C2Q_PDC_PHYS, C2Q_PDC_SIZE);
	if (!c->pdc) {
		c2q_gpu_say("c2q_adreno6: s4 cannot map PDC %#lx\n", C2Q_PDC_PHYS);
		return false;
	}
	g_wr(c->rscc, RSCC_RSC_STATUS0_DRV0, 1u << 24);
	g_wr(c->rscc, RSCC_PDC_SLAVE_ID_DRV0, 1u);
	g_wr(c->rscc, RSCC_HIDDEN_TCS_CMD0_DATA, 0u);
	g_wr(c->rscc, RSCC_HIDDEN_TCS_CMD0_ADDR, 0u);
	g_wr(c->rscc, RSCC_HIDDEN_TCS_CMD0_DATA + 8u, 0u);
	g_wr(c->rscc, RSCC_HIDDEN_TCS_CMD0_ADDR + 8u, 0u);
	g_wr(c->rscc, RSCC_HIDDEN_TCS_CMD0_DATA + 16u, 0x80000000u);
	g_wr(c->rscc, RSCC_HIDDEN_TCS_CMD0_ADDR + 16u, 0u);
	g_wr(c->rscc, RSCC_OVERRIDE_START_ADDR, 0u);
	g_wr(c->rscc, RSCC_PDC_SEQ_START_ADDR, 0x4520u);
	g_wr(c->rscc, RSCC_PDC_MATCH_VALUE_LO, 0x4510u);
	g_wr(c->rscc, RSCC_PDC_MATCH_VALUE_HI, 0x4514u);
	static const uint32_t rscc_ucode[5] = {
		0xeaaae5a0u, 0xe1a1ebabu, 0xa2e0a581u, 0xecac82e2u, 0x0020edadu,
	};
	for (uint32_t i = 0; i < 5u; i++) {
		g_wr(c->rscc, RSCC_SEQ_MEM_0_DRV0 + 4u * i, rscc_ucode[i]);
	}
	g_wr(c->pdc, PDC_GPU_SEQ_START_ADDR, 0u);
	g_wr(c->pdc, PDC_GPU_ENABLE_PDC, 0x80000001u);

	/* a6xx_rpmh_stop() after programming PDC/RSCC, then a6xx_rpmh_start() */
	g_wr(c->gmu, G_RSCC_CONTROL_REQ, 1u);
	uint32_t st0 = 0;
	bool stop_ok = poll_mask(c->rscc, RSCC_RSC_STATUS0_DRV0, 1u << 16, 1u << 16, 10000, &st0);
	g_wr(c->gmu, G_RSCC_CONTROL_REQ, 0u);
	c2q_gpu_say("c2q_adreno6: s4 rpmh_init stop=%s st0=%#x ack=%#x\n",
	    stop_ok ? "OK" : "TIMEOUT", st0, g_rd(c->gmu, G_RSCC_CONTROL_ACK));

	/* 3. Wake GPU RSCC */
	g_wr(c->gmu, G_RSCC_CONTROL_REQ, 2u);
	uint32_t ack = 0, busy = 0;
	if (!poll_mask(c->gmu, G_RSCC_CONTROL_ACK, 2u, 2u, 20000, &ack)) {
		c2q_gpu_say("c2q_adreno6: s4 RSCC ACK timeout ack=%#x st0=%#x busy=%#x\n",
		    ack, g_rd(c->rscc, RSCC_RSC_STATUS0_DRV0), g_rd(c->rscc, RSCC_SEQ_BUSY_DRV0));
		return false;
	}
	if (!poll_mask(c->rscc, RSCC_SEQ_BUSY_DRV0, 0xffffffffu, 0u, 20000, &busy)) {
		c2q_gpu_say("c2q_adreno6: s4 RSCC SEQ_BUSY timeout %#x\n", busy);
		return false;
	}
	g_wr(c->gmu, G_RSCC_CONTROL_REQ, 0u);
	c2q_gpu_say("c2q_adreno6: s4 RSCC awake (status0=%#x)\n", g_rd(c->rscc, RSCC_RSC_STATUS0_DRV0));

	/* 3. Quiesce any live CM3/HFI state left by a warm reboot before loading ITCM/DTCM */
	g_wr(c->gmu, G_HOST2GMU_INTR_CLR, 0xffffffffu);
	g_wr(c->gmu, G_GMU2HOST_INTR_CLR, 0xffffffffu);
	g_wr(c->gmu, G_AO_HOST_INTERRUPT_CLR, 0xffffffffu);
	g_wr(c->gmu, G_HFI_CTRL_INIT, 0u);
	g_wr(c->gmu, G_CM3_FW_INIT_RESULT, 0u);
	g_wr(c->gmu, G_PWR_COL_CP_RESP, 0u);
	g_wr(c->gmu, G_CM3_SYSRESET, 1u);
	c2q_a650_udelay(100);

	/* Load GMU firmware blocks into ITCM, DTCM, or icache DDR region */
	const uint8_t *end = fw + fw_size;
	const uint8_t *cur = fw;
	uint32_t loaded_itcm = 0, loaded_dtcm = 0, loaded_ddr = 0;
	while (cur + sizeof(struct gmu_blk_hdr) <= end) {
		const struct gmu_blk_hdr *b = (const struct gmu_blk_hdr *)cur;
		if (cur + sizeof(*b) + b->size > end) {
			break;
		}
		if (b->size > 0) {
			if (b->addr < 0x4000u && b->addr + b->size <= 0x4000u) {
				uint32_t off = b->addr >> 2;
				for (uint32_t i = 0; i < (b->size >> 2); i++) {
					g_wr(c->gmu, G_CM3_ITCM_START + 4u * (off + i), b->data[i]);
				}
				loaded_itcm += b->size;
			} else if (b->addr >= 0x10004000u && b->addr + b->size <= 0x10008000u) {
				uint32_t off = (b->addr - 0x10004000u) >> 2;
				for (uint32_t i = 0; i < (b->size >> 2); i++) {
					g_wr(c->gmu, G_CM3_DTCM_START + 4u * (off + i), b->data[i]);
				}
				loaded_dtcm += b->size;
			} else if (b->addr >= C2Q_GMU_ICACHE_VA &&
			    b->addr + b->size <= C2Q_GMU_ICACHE_VA + C2Q_GMU_ICACHE_SIZE) {
				vm_offset_t dst = c->gmu_icache.va + (b->addr - C2Q_GMU_ICACHE_VA);
				memcpy((void *)dst, b->data, b->size);
				c2q_a650_clean_range(dst, b->size);
				loaded_ddr += b->size;
			}
		}
		cur += sizeof(*b) + b->size;
	}
	uint32_t fw_ver = g_rd(c->gmu, G_CORE_FW_VERSION);
	c2q_gpu_say("c2q_adreno6: s4 GMU fw loaded itcm=%u dtcm=%u ddr=%u ver=%#x\n",
	    loaded_itcm, loaded_dtcm, loaded_ddr, fw_ver);

	/* 4. Prepare HFI queues & CM3 startup registers */
	hfi_init_queues(c);
	g_wr(c->gmu, G_CM3_FW_INIT_RESULT, 0u);
	g_wr(c->gmu, G_CM3_BOOT_CONFIG, 0x02u);
	g_wr(c->gmu, G_HFI_QTBL_ADDR, (uint32_t)c->gmu_hfi.iova);
	g_wr(c->gmu, G_HFI_QTBL_INFO, 1u);
	g_wr(c->gmu, G_AHB_FENCE_RANGE_0, (1u << 31) | (0xau << 18) | 0xa0u);
	g_wr(c->gmu, G_CM3_CFG, 0x4052u);
	g_wr(c->gmu, G_HFI_SFR_ADDR, C2Q_A650_GMU_CHIP_ID);
	g_wr(c->gmu, G_PWR_COL_CP_MSG, (uint32_t)c->gmu_log.iova | ((C2Q_GMU_LOG_SIZE / 4096u) - 1u));

	/* a6xx_gmu_power_config (active mode, IFPC disabled during bring-up) + RPMH_CTRL */
	g_wr(c->gmu, G_SYS_BUS_CONFIG, 1u);
	g_wr(c->gmu, G_ICACHE_CONFIG, 1u);
	g_wr(c->gmu, G_DCACHE_CONFIG, 1u);
	g_wr(c->gmu, G_PWR_COL_INTER_FRAME_CTRL, 0x9c40400u);
	uint32_t rpmh_en = (1u << 0) | (1u << 4) | (1u << 8) | (1u << 9) | (1u << 10) | (1u << 11);
	g_wr(c->gmu, G_RPMH_CTRL, g_rd(c->gmu, G_RPMH_CTRL) | rpmh_en);

	/* Release CM3 reset & poll init result */
	uint32_t dtcm_ver = g_rd(c->gmu, G_CM3_DTCM_START + 4u * 0xff8u);
	uint32_t mask = (dtcm_ver <= 0x20010004u) ? 0xffffffffu : 0x1ffu;
	uint32_t want = (dtcm_ver <= 0x20010004u) ? 0xbabefaceu : 0x100u;
	g_wr(c->gmu, G_CM3_SYSRESET, 1u);
	g_wr(c->gmu, G_PWR_COL_CP_RESP, 0u);
	g_wr(c->gmu, G_CM3_SYSRESET, 0u);

	uint32_t init_res = 0;
	if (!poll_mask(c->gmu, G_CM3_FW_INIT_RESULT, mask, want, 100000, &init_res)) {
		c2q_gpu_say("c2q_adreno6: s4 GMU FW_INIT timeout res=%#x want=%#x dtcm_ver=%#x ao=%#x\n",
		    init_res, want, dtcm_ver, g_rd(c->gmu, G_AO_HOST_INTERRUPT_STATUS));
		smmu_dump_fault(c, &c->gmu_sp);
		return false;
	}
	c2q_gpu_say("c2q_adreno6: s4 GMU CM3 started! res=%#x dtcm_ver=%#x\n", init_res, dtcm_ver);

	/* Start HFI queues (a6xx_gmu_hfi_start) before sending HFI messages */
	g_wr(c->gmu, G_HFI_CTRL_INIT, 1u);
	uint32_t hfi_st = 0;
	if (!poll_mask(c->gmu, G_HFI_CTRL_STATUS, 1u, 1u, 20000, &hfi_st)) {
		c2q_gpu_say("c2q_adreno6: s4 HFI_CTRL_INIT timeout st=%#x info=%#x ao=%#x\n",
		    hfi_st, g_rd(c->gmu, G_GMU2HOST_INTR_INFO), g_rd(c->gmu, G_AO_HOST_INTERRUPT_STATUS));
		smmu_dump_fault(c, &c->gmu_sp);
		return false;
	}
	c2q_gpu_say("c2q_adreno6: s4 HFI queues started (st=%#x info=%#x)\n",
	    hfi_st, g_rd(c->gmu, G_GMU2HOST_INTR_INFO));

	/* 5. HFI v2 start sequence: PERF_TABLE, BW_TABLE, CORE_FW_START, START */
	if (c->gfx_cnt == 0 || c->cx_cnt == 0 || c->mx_cnt == 0) {
		c2q_gpu_say("c2q_adreno6: s4 missing CMD DB rails (gfx=%u cx=%u mx=%u)\n",
		    c->gfx_cnt, c->cx_cnt, c->mx_cnt);
		return false;
	}
	static const uint32_t gpu_lvl[8] = {
		0, 64u, 128u, 144u, 192u, 224u, 256u, 320u
	};
	struct c2q_hfi_perf_table perf;
	memset(&perf, 0, sizeof(perf));
	perf.num_gpu_levels = 8u;
	perf.num_gmu_levels = 2u;
	for (uint32_t i = 0; i < 8u; i++) {
		perf.gx_votes[i].vote = pick_arc_vote(c->gfx_lvls, c->gfx_cnt, c->mx_lvls, c->mx_cnt, gpu_lvl[i]);
		perf.gx_votes[i].acd = 0xffffffffu;
		perf.gx_votes[i].freq = c2q_a650_gpu_hz[i] / 1000u;
	}
	perf.cx_votes[0].vote = pick_arc_vote(c->cx_lvls, c->cx_cnt, c->mx_lvls, c->mx_cnt, 0u);
	perf.cx_votes[0].freq = 0u;
	perf.cx_votes[1].vote = pick_arc_vote(c->cx_lvls, c->cx_cnt, c->mx_lvls, c->mx_cnt, 48u);
	perf.cx_votes[1].freq = 200000u;
	if (!hfi_send_msg(c, C2Q_HFI_H2F_MSG_PERF_TABLE, &perf, sizeof(perf), "PERF_TABLE")) {
		return false;
	}

	/*
	 * Dynamic CMD DB BCM lookup + LPDDR5 active vote (matching UniXNU-sm8250-common A650Gmu.c).
	 * Note20U live CMD DB resolves CN0 to 0x50074 (not hardcoded 0x500a4).
	 */
	uint32_t gpu_bw = 1u;
	(void)PE_parse_boot_argn("gpu_bw", &gpu_bw, sizeof(gpu_bw));
	uint32_t mc0 = c->bcm_mc0 ? c->bcm_mc0 : 0x50000u;
	uint32_t sh0 = c->bcm_sh0 ? c->bcm_sh0 : 0x50004u;
	uint32_t acv = c->bcm_acv ? c->bcm_acv : 0x5007cu;
	uint32_t cn0 = c->bcm_cn0 ? c->bcm_cn0 : 0x50074u;
	struct c2q_hfi_bw_table bw;
	memset(&bw, 0, sizeof(bw));
	bw.bw_level_num = (gpu_bw != 0u) ? 2u : 1u;
	bw.ddr_cmds_num = 3u;
	bw.ddr_wait_bitmask = 0x01u;
	bw.ddr_cmds_addrs[0] = mc0;
	bw.ddr_cmds_addrs[1] = sh0;
	bw.ddr_cmds_addrs[2] = acv;
	bw.ddr_cmds_data[0][0] = 0x40000000u;
	bw.ddr_cmds_data[0][1] = 0x40000000u;
	bw.ddr_cmds_data[0][2] = 0x40000000u;
	if (gpu_bw != 0u) {
		bw.ddr_cmds_data[1][0] = 0x60000000u | (0x3fffu << 14) | 0x3fffu;
		bw.ddr_cmds_data[1][1] = 0x60000000u | (0x3fffu << 14) | 0x3fffu;
		bw.ddr_cmds_data[1][2] = 0x60000008u;
	}
	bw.cnoc_cmds_num = 1u;
	bw.cnoc_wait_bitmask = 0x01u;
	bw.cnoc_cmds_addrs[0] = cn0;
	bw.cnoc_cmds_data[0][0] = 0x40000000u;
	bw.cnoc_cmds_data[1][0] = 0x60000001u;
	c2q_gpu_say("c2q_adreno6: s4 BW_TABLE lvls=%u mc0=%#x sh0=%#x acv=%#x cn0=%#x\n",
	    bw.bw_level_num, mc0, sh0, acv, cn0);
	if (!hfi_send_msg(c, C2Q_HFI_H2F_MSG_BW_TABLE, &bw, sizeof(bw), "BW_TABLE")) {
		return false;
	}

	uint32_t core_start[2] = { 0, 0 };
	if (!hfi_send_msg(c, C2Q_HFI_H2F_MSG_CORE_FW_START, core_start, sizeof(core_start), "CORE_FW_START")) {
		return false;
	}
	uint32_t start_msg[1] = { 0 };
	if (!hfi_send_msg(c, C2Q_HFI_H2F_MSG_START, start_msg, sizeof(start_msg), "START")) {
		return false;
	}

	/* a6xx_gmu_set_initial_freq(): vote lowest active GPU OPP (index 1 = 305 MHz) before OOB_GPU_SET */
	g_wr(c->gmu, G_AO_HOST_INTERRUPT_CLR, 0xffffffffu);
	g_wr(c->gmu, G_GMU2HOST_INTR_CLR, 0xffffffffu);
	if (!c2q_a650_hfi_set_freq(c, 1u, 0u)) {
		c2q_gpu_say("c2q_adreno6: s4 warning: GX_BW_PERF_VOTE failed, continuing to inspect\n");
	}
	c2q_gpu_say("c2q_adreno6: s4 post-vote gx=%#x sptp=%#x rpmh_ps=%#x ao=%#x raw=%#x\n",
	    g_rd(c->gpucc, GPUCC_GX_GDSCR), g_rd(c->gmu, G_SPTPRAC_PWR_CLK_STATUS),
	    g_rd(c->gmu, G_RPMH_POWER_STATE), g_rd(c->gmu, G_AO_HOST_INTERRUPT_STATUS),
	    g_rd(c->gmu, G_HOST2GMU_INTR_RAW_INFO));

	c->gmu_up = true;
	c2q_gpu_say("c2q_adreno6: s4 PASS (GMU+HFI online)\n");
	return true;
}

bool
c2q_a650_hfi_set_freq(struct c2q_a650_ctx *c, uint32_t freq_idx, uint32_t bw_idx)
{
	if (freq_idx < 1u) {
		freq_idx = 1u;
	} else if (freq_idx > 7u) {
		freq_idx = 7u;
	}
	uint32_t perf_vote[4] = { 0, 1u /* blocking ack */, freq_idx, bw_idx };
	if (!hfi_send_msg(c, C2Q_HFI_H2F_MSG_GX_BW_PERF_VOTE, perf_vote, sizeof(perf_vote), "GX_BW_PERF_VOTE")) {
		return false;
	}
	c->gpu_freq_idx = freq_idx;
	return true;
}

/* ---- Stage 5: GX power-on, A650 HWCG/PROTECT/UBWC, SQE, PAS 13 ZAP ---- */
static const struct { uint32_t dw, val; } a650_hwcg[] = {
	{ 0x00b0, 0x02222222 }, { 0x00b4, 0x02222220 }, { 0x00b8, 0x00000080 }, { 0x00bc, 0x0000f3cf },
	{ 0x00c0, 0x02222222 }, { 0x00c4, 0x22222222 }, { 0x00c8, 0x22222222 }, { 0x00cc, 0x00022222 },
	{ 0x00d0, 0x11111111 }, { 0x00d4, 0x11111111 }, { 0x00d8, 0x11111111 }, { 0x00dc, 0x00011111 },
	{ 0x00e0, 0x77777777 }, { 0x00e4, 0x77777777 }, { 0x00e8, 0x77777777 }, { 0x00ec, 0x00077777 },
	{ 0x00f0, 0x22222222 }, { 0x00f4, 0x01002222 }, { 0x00f8, 0x00002220 }, { 0x0100, 0x00040f00 },
	{ 0x0104, 0x25222022 }, { 0x0105, 0x00005555 }, { 0x0106, 0x00000011 }, { 0x0107, 0x00445044 },
	{ 0x0108, 0x04222222 }, { 0x0111, 0x00002222 }, { 0x0114, 0x00222222 }, { 0x0117, 0x00000002 },
	{ 0x011b, 0x00002222 }, { 0x0109, 0x00004000 }, { 0x0112, 0x00002222 }, { 0x0115, 0x00000200 },
	{ 0x011c, 0x00000000 }, { 0x010a, 0x00000000 }, { 0x0113, 0x00000000 }, { 0x0116, 0x04104004 },
	{ 0x011d, 0x00000000 }, { 0x0120, 0x00000222 }, { 0x0121, 0x00000111 }, { 0x0122, 0x00000777 },
	{ 0x010b, 0x22222222 }, { 0x0110, 0x00000004 }, { 0x010f, 0x00000002 }, { 0x0533, 0x00000182 },
	{ 0x0044, 0x00000000 }, { 0x0042, 0x00000000 }, { 0x0118, 0x00000222 }, { 0x0119, 0x00000111 },
	{ 0x011a, 0x00000555 },
};

#define A6_PROT_RO(r, l)        ((((l) & 0x3fffu) << 18) | ((r) & 0x3ffffu))
#define A6_PROT_NO(r, l)        ((1u << 31) | (((l) & 0x3fffu) << 18) | ((r) & 0x3ffffu))

static const uint32_t a650_protect[] = {
	A6_PROT_RO(0x00000, 0x04ff), A6_PROT_RO(0x00501, 0x0005), A6_PROT_RO(0x0050b, 0x02f4),
	A6_PROT_NO(0x0050e, 0x0000), A6_PROT_NO(0x00510, 0x0000), A6_PROT_NO(0x00534, 0x0000),
	A6_PROT_NO(0x00800, 0x0082), A6_PROT_NO(0x008a0, 0x0008), A6_PROT_NO(0x008ab, 0x0024),
	A6_PROT_RO(0x008de, 0x00ae), A6_PROT_NO(0x00900, 0x004d), A6_PROT_NO(0x0098d, 0x0272),
	A6_PROT_NO(0x00e00, 0x0001), A6_PROT_NO(0x00e03, 0x000c), A6_PROT_NO(0x03c00, 0x00c3),
	A6_PROT_RO(0x03cc4, 0x1fff), A6_PROT_NO(0x08630, 0x01cf), A6_PROT_NO(0x08e00, 0x0000),
	A6_PROT_NO(0x08e08, 0x0000), A6_PROT_NO(0x08e50, 0x001f), A6_PROT_NO(0x08e80, 0x027f),
	A6_PROT_NO(0x09624, 0x01db), A6_PROT_NO(0x09e60, 0x0011), A6_PROT_NO(0x09e78, 0x0187),
	A6_PROT_NO(0x0a630, 0x01cf), A6_PROT_NO(0x0ae02, 0x0000), A6_PROT_NO(0x0ae50, 0x032f),
	A6_PROT_NO(0x0b604, 0x0000), A6_PROT_NO(0x0b608, 0x0007), A6_PROT_NO(0x0be02, 0x0001),
	A6_PROT_NO(0x0be20, 0x17df), A6_PROT_NO(0x0f000, 0x0bff), A6_PROT_RO(0x0fc00, 0x1fff),
	A6_PROT_NO(0x18400, 0x1fff), A6_PROT_NO(0x1a800, 0x1fff), A6_PROT_NO(0x1f400, 0x0443),
	A6_PROT_RO(0x1f844, 0x007b), A6_PROT_NO(0x1f887, 0x001b), A6_PROT_NO(0x1f8c0, 0x0000),
};

static int32_t
c2q_scm_call(uint64_t fn, uint64_t arginfo, uint64_t a0, uint64_t a1, uint64_t a2, uint64_t a3, uint64_t *ans)
{
	uint64_t session = 0;
	bool cont = false;
	for (unsigned i = 0; i < 2000u; i++) {
		register uint64_t x0 __asm__("x0") = cont ? 1ULL : fn;
		register uint64_t x1 __asm__("x1") = arginfo;
		register uint64_t x2 __asm__("x2") = a0;
		register uint64_t x3 __asm__("x3") = a1;
		register uint64_t x4 __asm__("x4") = a2;
		register uint64_t x5 __asm__("x5") = a3;
		register uint64_t x6 __asm__("x6") = session;
		register uint64_t x7 __asm__("x7") = 0;
		__asm__ volatile("smc #0"
		    : "+r"(x0), "+r"(x1), "+r"(x2), "+r"(x3), "+r"(x4), "+r"(x5), "+r"(x6), "+r"(x7)
		    :: "x8", "x9", "x10", "x11", "x12", "x13", "x14", "x15", "x16", "x17", "memory");
		if (x0 == 1ULL) {
			session = x6;
			cont = true;
			continue;
		}
		if (x0 == 2ULL || x0 == 6ULL) {
			session = 0;
			cont = false;
			c2q_a650_udelay(1000);
			continue;
		}
		*ans = x1;
		return (int32_t)x0;
	}
	return -1;
}

static bool
c2q_rb0_wait_idle(struct c2q_a650_ctx *c, uint32_t timeout_us)
{
	uint64_t t0 = mach_absolute_time(), ns = 0;
	uint64_t limit = (uint64_t)timeout_us * 1000ULL;
	for (;;) {
		uint32_t rptr = g_rd(c->kgsl, A6_CP_RB_RPTR);
		uint32_t st = g_rd(c->kgsl, A6_RBBM_STATUS);
		/* A6XX RBBM_STATUS bit 23 = GPU_BUSY_IGN_AHB (bit 31 is reserved/0 on A650). */
		if (rptr == c->rb0_wptr && !(st & (1u << 23))) {
			return true;
		}
		absolutetime_to_nanoseconds(mach_absolute_time() - t0, &ns);
		if (ns >= limit) {
			c2q_gpu_say("c2q_adreno6: RB0 idle timeout rptr=%u wptr=%u rbbm=%#x hw_fault=%#x prot=%#x\n",
			    rptr, c->rb0_wptr, st, g_rd(c->kgsl, A6_CP_HW_FAULT),
			    g_rd(c->kgsl, A6_CP_PROTECT_STATUS));
			smmu_dump_fault(c, &c->gpu_sp);
			return false;
		}
		c2q_a650_udelay(100);
	}
}

bool
c2q_a650_rb0_push_locked(struct c2q_a650_ctx *c, const uint32_t *words, uint32_t n)
{
	uint32_t *rb = (uint32_t *)c->rb0_bo.va;
	uint32_t total = C2Q_GPU_RB0_SIZE >> 2;
	uint32_t mask = total - 1u;
	if (!rb || n == 0 || n + 16u >= total) {
		return false;
	}
	uint64_t t0 = mach_absolute_time(), ns = 0;
	for (;;) {
		uint32_t rptr = g_rd(c->kgsl, A6_CP_RB_RPTR) & mask;
		uint32_t avail = (rptr - c->rb0_wptr - 1u) & mask;
		if (avail >= n + 16u) {
			break;
		}
		absolutetime_to_nanoseconds(mach_absolute_time() - t0, &ns);
		if (ns >= 50ULL * 1000000ULL) {
			return false;
		}
		c2q_a650_udelay(100);
	}
	uint32_t start = c->rb0_wptr;
	for (uint32_t i = 0; i < n; i++) {
		rb[c->rb0_wptr] = words[i];
		c->rb0_wptr = (c->rb0_wptr + 1u) & mask;
	}
	if (start + n <= total) {
		c2q_a650_clean_range((vm_offset_t)(rb + start), (size_t)n * 4u);
	} else {
		uint32_t first = total - start;
		c2q_a650_clean_range((vm_offset_t)(rb + start), (size_t)first * 4u);
		c2q_a650_clean_range((vm_offset_t)rb, (size_t)(n - first) * 4u);
	}
	g_wr(c->kgsl, A6_CP_RB_WPTR, c->rb0_wptr);
	return true;
}

static void
c2q_rb0_push(struct c2q_a650_ctx *c, const uint32_t *words, uint32_t n)
{
	(void)c2q_a650_rb0_push_locked(c, words, n);
}

static bool
c2q_zap_auth(struct c2q_a650_ctx *c __unused)
{
	uint64_t sz = 0;
	int disk = -1;
	const uint8_t *mbn = annibale_image_file("fw", "a650_zap.mbn", &sz, &disk);
	if (!mbn || sz < 0x368cu) {
		c2q_gpu_say("c2q_adreno6: s5 missing/short fw/a650_zap.mbn (%llu)\n", (unsigned long long)sz);
		return false;
	}
	/* Verified ELF layout: PH0 hdr 0x94 @ 0x0, PH1 hash 0x1a38 @ 0x1000, PH2 load 0x68c @ 0x3000 -> 0x5000 */
	vm_offset_t meta = 0;
	if (kmem_alloc(kernel_map, &meta, PAGE_SIZE, KMA_KOBJECT | KMA_ZERO | KMA_DATA,
	    VM_KERN_MEMORY_IOKIT) != KERN_SUCCESS) {
		return false;
	}
	uint64_t meta_pa = kvtophys(meta);
	if (!meta_pa || kvtophys(meta + 0x1acbu) != meta_pa + 0x1acbu) {
		c2q_gpu_say("c2q_adreno6: s5 ZAP metadata not physically contiguous\n");
		return false;
	}
	memcpy((void *)meta, mbn, 0x94u);
	memcpy((void *)(meta + 0x94u), mbn + 0x1000u, 0x1a38u);
	c2q_a650_clean_range(meta, PAGE_SIZE);

	uint64_t ans = ~0ULL;
	int32_t st = c2q_scm_call(0x42000201ULL, 0x82ULL, 13ULL, meta_pa, 0ULL, 0ULL, &ans);
	c2q_gpu_say("c2q_adreno6: s5 ZAP PAS_INIT st=%d ans=%#llx\n", st, (unsigned long long)ans);
	if (st != 0 || ans != 0) return false;

	st = c2q_scm_call(0x42000202ULL, 3ULL, 13ULL, C2Q_ZAP_PHYS, C2Q_ZAP_SIZE, 0ULL, &ans);
	c2q_gpu_say("c2q_adreno6: s5 ZAP MEM_SETUP st=%d ans=%#llx\n", st, (unsigned long long)ans);
	if (st != 0 || ans != 0) return false;

	vm_offset_t zap_va = ml_io_map_wcomb((vm_offset_t)C2Q_ZAP_PHYS, C2Q_ZAP_SIZE);
	if (!zap_va) return false;
	memcpy((void *)zap_va, mbn + 0x3000u, 0x68cu);
	memset((void *)(zap_va + 0x68cu), 0, C2Q_ZAP_SIZE - 0x68cu);
	__builtin_arm_dsb(0xf);

	st = c2q_scm_call(0x42000205ULL, 1ULL, 13ULL, 0ULL, 0ULL, 0ULL, &ans);
	c2q_gpu_say("c2q_adreno6: s5 ZAP AUTH_RESET st=%d ans=%#llx\n", st, (unsigned long long)ans);
	return st == 0 && ans == 0;
}

bool
c2q_a650_stage5_gx_zap(struct c2q_a650_ctx *c)
{
	/* 1. Request OOB_GPU_SET (A650 non-legacy: set=bit30, ack=bit31; clear stale bits first) */
	g_wr(c->gmu, G_GMU2HOST_INTR_CLR, 0xffffffffu);
	g_wr(c->gmu, G_HOST2GMU_INTR_SET, 1u << 30);
	uint32_t info = 0;
	if (!poll_mask(c->gmu, G_GMU2HOST_INTR_INFO, 1u << 31, 1u << 31, 100000, &info)) {
		c2q_gpu_say("c2q_adreno6: s5 OOB_GPU_SET(30->31) timeout info=%#x ao=%#x sptp=%#x gx=%#x rpmh_ps=%#x raw=%#x\n",
		    info, g_rd(c->gmu, G_AO_HOST_INTERRUPT_STATUS), g_rd(c->gmu, G_SPTPRAC_PWR_CLK_STATUS),
		    g_rd(c->gpucc, GPUCC_GX_GDSCR), g_rd(c->gmu, G_RPMH_POWER_STATE),
		    g_rd(c->gmu, G_HOST2GMU_INTR_RAW_INFO));
		/* Fallback check: probe legacy bit pair (16->24) only for diagnosis */
		g_wr(c->gmu, G_HOST2GMU_INTR_CLR, 1u << 30);
		g_wr(c->gmu, G_HOST2GMU_INTR_SET, 1u << 16);
		uint32_t info2 = 0;
		bool leg_ok = poll_mask(c->gmu, G_GMU2HOST_INTR_INFO, 1u << 24, 1u << 24, 50000, &info2);
		c2q_gpu_say("c2q_adreno6: s5 OOB_GPU_SET(16->24) %s info=%#x sptp=%#x gx=%#x\n",
		    leg_ok ? "ACKED" : "timeout", info2, g_rd(c->gmu, G_SPTPRAC_PWR_CLK_STATUS),
		    g_rd(c->gpucc, GPUCC_GX_GDSCR));
		if (!leg_ok) {
			return false;
		}
		g_wr(c->gmu, G_GMU2HOST_INTR_CLR, 1u << 24);
	} else {
		g_wr(c->gmu, G_GMU2HOST_INTR_CLR, 1u << 31);
	}
	c->oob_held = true;
	uint32_t gx = g_rd(c->gpucc, GPUCC_GX_GDSCR);
	c2q_gpu_say("c2q_adreno6: s5 OOB_GPU_SET acked! gx_gdscr=%#x(%s) sptp=%#x\n",
	    gx, (gx & GDSC_PWR_ON) ? "ON" : "OFF", g_rd(c->gmu, G_SPTPRAC_PWR_CLK_STATUS));

	/* 2. Clear GBIF halts & disable SECVID trusted region */
	g_wr(c->kgsl, A6_GBIF_HALT, 0u);
	(void)g_rd(c->kgsl, A6_GBIF_HALT);
	g_wr(c->kgsl, A6_RBBM_GBIF_HALT, 0u);
	(void)g_rd(c->kgsl, A6_RBBM_GBIF_HALT);
	g_wr(c->kgsl, A6_RBBM_SECVID_TSB_CNTL, 0u);
	g_wr64(c->kgsl, A6_RBBM_SECVID_TSB_TRUSTED_BASE, 0ULL);
	g_wr(c->kgsl, A6_RBBM_SECVID_TSB_TRUSTED_SIZE, 0u);

	/* 3. Enable 64-bit addressing across all GPU blocks */
	static const vm_offset_t addr_modes[] = {
		A6_CP_ADDR_MODE_CNTL, A6_VSC_ADDR_MODE_CNTL, A6_GRAS_ADDR_MODE_CNTL,
		A6_RB_ADDR_MODE_CNTL, A6_PC_ADDR_MODE_CNTL, A6_HLSQ_ADDR_MODE_CNTL,
		A6_VFD_ADDR_MODE_CNTL, A6_VPC_ADDR_MODE_CNTL, A6_UCHE_ADDR_MODE_CNTL,
		A6_SP_ADDR_MODE_CNTL, A6_TPL1_ADDR_MODE_CNTL, A6_RBBM_SECVID_TSB_ADDR_MODE,
	};
	for (size_t i = 0; i < sizeof(addr_modes) / sizeof(addr_modes[0]); i++) {
		g_wr(c->kgsl, addr_modes[i], 1u);
	}

	/* 4. A650 HWCG */
	g_wr(c->gmu, G_AO_GMU_CGC_MODE_CNTL, C2Q_A650_GMU_CGC_MODE);
	g_wr(c->gmu, G_AO_GMU_CGC_DELAY_CNTL, 0x10111u);
	g_wr(c->gmu, G_AO_GMU_CGC_HYST_CNTL, 0x5555u);
	if (g_rd(c->kgsl, A6_RBBM_CLOCK_CNTL) != 0x8aa8aa82u) {
		g_wr(c->gmu, G_GX_SPTPRAC_CLOCK_CONTROL, g_rd(c->gmu, G_GX_SPTPRAC_CLOCK_CONTROL) & ~1u);
		for (size_t i = 0; i < sizeof(a650_hwcg) / sizeof(a650_hwcg[0]); i++) {
			g_wr(c->kgsl, A6_REG(a650_hwcg[i].dw), a650_hwcg[i].val);
		}
		g_wr(c->gmu, G_GX_SPTPRAC_CLOCK_CONTROL, g_rd(c->gmu, G_GX_SPTPRAC_CLOCK_CONTROL) | 1u);
		g_wr(c->kgsl, A6_RBBM_CLOCK_CNTL, 0x8aa8aa82u);
	}

	/* 5. GBIF QoS, UCHE, CP thresholds, UBWC (HBB=16), bicubic table, CP_PROTECT, APRIV */
	g_wr(c->kgsl, A6_GBIF_QSB_SIDE0, 0x00071620u);
	g_wr(c->kgsl, A6_GBIF_QSB_SIDE1, 0x00071620u);
	g_wr(c->kgsl, A6_GBIF_QSB_SIDE2, 0x00071620u);
	g_wr(c->kgsl, A6_GBIF_QSB_SIDE3, 0x00071620u);
	g_wr(c->kgsl, A6_RBBM_GBIF_CLIENT_QOS_CNTL, 0x3u);
	g_wr(c->kgsl, A6_RBBM_PERFCTR_GPU_BUSY_MASKED, 0xffffffffu);
	g_wr64(c->kgsl, A6_UCHE_WRITE_RANGE_MAX, C2Q_A650_UCHE_TRAP_BASE + 0xfc0ULL);
	g_wr64(c->kgsl, A6_UCHE_TRAP_BASE, C2Q_A650_UCHE_TRAP_BASE);
	g_wr64(c->kgsl, A6_UCHE_WRITE_THRU_BASE, C2Q_A650_UCHE_TRAP_BASE);
	g_wr(c->kgsl, A6_UCHE_FILTER_CNTL, 0x804u);
	g_wr(c->kgsl, A6_UCHE_CACHE_WAYS, 0x4u);
	g_wr(c->kgsl, A6_CP_ROQ_THRESHOLDS_2, 0x02000140u);
	g_wr(c->kgsl, A6_CP_ROQ_THRESHOLDS_1, 0x8040362cu);
	g_wr(c->kgsl, A6_CP_MEM_POOL_SIZE, 128u);
	g_wr(c->kgsl, A6_PC_DBG_ECO_CNTL, C2Q_A650_PRIM_FIFO_THRESH);
	g_wr(c->kgsl, A6_CP_AHB_CNTL, 1u);
	g_wr(c->kgsl, A6_RBBM_PERFCTR_CNTL, 1u);
	g_wr(c->kgsl, A6_CP_PERFCTR_CP_SEL0, 0u);

	/* UBWC: hbb = 16 - 13 = 3 -> hbb_hi=0, hbb_lo=3; amsbc=1, rgb565=1, uav=2, macrotile=1, swizzle=6 */
	g_wr(c->kgsl, A6_RB_NC_MODE_CNTL, (1u << 11) | (1u << 4) | (3u << 1));
	g_wr(c->kgsl, A6_TPL1_NC_MODE_CNTL, (3u << 1));
	g_wr(c->kgsl, A6_SP_NC_MODE_CNTL, (2u << 4) | (3u << 1));
	g_wr(c->kgsl, A6_UCHE_MODE_CNTL, (3u << 21));
	g_wr(c->kgsl, A6_RBBM_NC_MODE_CNTL, 1u);

	g_wr(c->kgsl, A6_RBBM_INTERFACE_HANG_INT_CNTL, (1u << 30) | 0x1fffffu);
	g_wr(c->kgsl, A6_UCHE_CLIENT_PF, (1u << 7) | 1u);
	g_wr(c->kgsl, A6_TPL1_BICUBIC_TABLE(0), 0u);
	g_wr(c->kgsl, A6_TPL1_BICUBIC_TABLE(1), 0x3fe05ff4u);
	g_wr(c->kgsl, A6_TPL1_BICUBIC_TABLE(2), 0x3fa0ebeeu);
	g_wr(c->kgsl, A6_TPL1_BICUBIC_TABLE(3), 0x3f5193edu);
	g_wr(c->kgsl, A6_TPL1_BICUBIC_TABLE(4), 0x3f0243f0u);

	g_wr(c->gmu, G_AO_GPU_CX_BUSY_MASK, 0xff000000u);
	g_wr(c->gmu, G_POWER_COUNTER_SELECT_0, (g_rd(c->gmu, G_POWER_COUNTER_SELECT_0) & ~0xffu) | (1u << 5));
	g_wr(c->gmu, G_POWER_COUNTER_ENABLE, 1u);

	const size_t nprot = sizeof(a650_protect) / sizeof(a650_protect[0]);
	g_wr(c->kgsl, A6_CP_PROTECT_CNTL, (1u << 3) | (1u << 1) | 1u);
	for (size_t i = 0; i < nprot - 1u; i++) {
		g_wr(c->kgsl, A6_CP_PROTECT((uint32_t)i), a650_protect[i]);
	}
	for (size_t i = nprot - 1u; i < 47u; i++) {
		g_wr(c->kgsl, A6_CP_PROTECT((uint32_t)i), 0u);
	}
	/* Linux a6xx_set_cp_protect(): LAST_SPAN_INF_RANGE targets slot count_max - 1 (47 on A650). */
	g_wr(c->kgsl, A6_CP_PROTECT(47u), a650_protect[nprot - 1u]);
	g_wr(c->kgsl, A6_CP_APRIV_CNTL, (1u << 6) | (1u << 5) | (1u << 3) | (1u << 2) | (1u << 1));
	g_wr(c->kgsl, A6_RB_DBG_ECO_CNTL, 0x04100000u);
	g_wr(c->kgsl, A6_RBBM_INT_0_MASK, 0u);

	/* 6. Configure GPU SMMU aperture (adreno_hw_init) and load a650_sqe.fw (skip 4-byte header!) */
	uint64_t ans = 0;
	int32_t ap = c2q_scm_call(0x42000c1bULL, 4ULL, 0xffff0000ULL, 0xffffffffULL, 0xffffffffULL, 0xffffffffULL, &ans);
	c2q_gpu_say("c2q_adreno6: s5 SMMU aperture SCM st=%d ans=%#llx\n", ap, (unsigned long long)ans);

	uint64_t sqe_sz = 0;
	int disk = -1;
	const uint8_t *sqe = annibale_image_file("fw", "a650_sqe.fw", &sqe_sz, &disk);
	if (!sqe || sqe_sz < 1024u || (sqe_sz - 4u) > c->sqe_bo.size) {
		c2q_gpu_say("c2q_adreno6: s5 missing/bad fw/a650_sqe.fw (%llu)\n", (unsigned long long)sqe_sz);
		return false;
	}
	/* Linux adreno_fw_create_bo() skips the leading 4-byte size/padding word (w0=0). */
	memcpy((void *)c->sqe_bo.va, sqe + 4u, (size_t)(sqe_sz - 4u));
	c2q_a650_clean_range(c->sqe_bo.va, (size_t)(sqe_sz - 4u));
	c2q_gpu_say("c2q_adreno6: s5 SQE loaded %llu B (skipped 4B hdr) w0=%#x from md%d\n",
	    (unsigned long long)(sqe_sz - 4u), ((const uint32_t *)(sqe + 4u))[0], disk);

	c->rb0_wptr = 0;
	g_wr64(c->kgsl, A6_CP_SQE_INSTR_BASE, c->sqe_bo.iova);
	g_wr64(c->kgsl, A6_CP_RB_BASE, c->rb0_bo.iova);
	g_wr(c->kgsl, A6_CP_RB_CNTL, 12u | (2u << 8)); /* 32 KiB RB, 32 B block, APRIV RPTR shadow on */
	g_wr64(c->kgsl, A6_CP_RB_RPTR_ADDR, c->rptr_bo.iova);
	g_wr(c->kgsl, A6_CP_RB_WPTR, 0u);
	g_wr(c->kgsl, A6_CP_SQE_CNTL, 1u);

	/* CP_ME_INIT */
	const uint32_t init_pkt[] = {
		pm4_pkt7(0x48u, 8u), 0x2fu, 0x3u, 0x20000000u, 0u, 0u, 0u, 0u, 0u,
	};
	c2q_rb0_push(c, init_pkt, (uint32_t)(sizeof(init_pkt) / 4u));
	if (!c2q_rb0_wait_idle(c, 50000)) {
		c2q_gpu_say("c2q_adreno6: s5 CP_ME_INIT failed (int0=%#x cp_int=%#x rbbm3=%#x)\n",
		    g_rd(c->kgsl, A6_RBBM_INT_0_STATUS), g_rd(c->kgsl, A6_CP_INTERRUPT_STATUS),
		    g_rd(c->kgsl, A6_RBBM_STATUS3));
		return false;
	}
	c2q_gpu_say("c2q_adreno6: s5 CP_ME_INIT OK! rptr=%u\n", g_rd(c->kgsl, A6_CP_RB_RPTR));

	/* 7. ZAP PAS 13 auth + CP_SET_SECURE_MODE(0) */
	if (!c2q_zap_auth(c)) {
		return false;
	}
	const uint32_t unsec_pkt[] = { pm4_pkt7(0x66u, 1u), 0u };
	c2q_rb0_push(c, unsec_pkt, 2u);
	if (!c2q_rb0_wait_idle(c, 50000)) {
		c2q_gpu_say("c2q_adreno6: s5 CP_SET_SECURE_MODE(0) failed\n");
		return false;
	}
	c2q_gpu_say("c2q_adreno6: s5 trust=%#x\n", g_rd(c->kgsl, A6_RBBM_SECVID_TRUST_CNTL));

	c->gx_up = true;
	c2q_gpu_say("c2q_adreno6: s5 PASS (GX+SQE+ZAP live)\n");
	return true;
}

/* ---- Stage 6: RB0 NOP + PKT4 + CP_MEM_WRITE (PRIV & USER) + CACHE_FLUSH_TS self-test ---- */
bool
c2q_a650_stage6_rb0_test(struct c2q_a650_ctx *c)
{
	volatile uint32_t *scr = (volatile uint32_t *)c->scratch_bo.va;
	scr[0] = 0xdeadbeefu;
	scr[1] = 0x00000000u;
	scr[2] = 0xbad00002u;
	c2q_a650_clean_range(c->scratch_bo.va, 64u);
	g_wr(c->kgsl, A6_CP_SCRATCH_REG(2), 0xaaaaaaaau);
	g_wr(c->kgsl, A6_RBBM_INT_CLEAR_CMD, 0xffffffffu);

	uint64_t s0 = C2Q_GPU_SCRATCH_VA;
	uint64_t s1 = C2Q_GPU_SCRATCH_VA + 4ULL;
	uint64_t su = C2Q_GPU_SCRATCH_USER_VA + 8ULL;
	const uint32_t test_pkt[] = {
		pm4_pkt7(0x10u, 1u), 0u,                                              /* CP_NOP */
		pm4_pkt4(0x0885u, 1u), 0x11223344u,                                   /* CP_SCRATCH_REG(2) */
		pm4_pkt7(0x3du, 3u), (uint32_t)s0, (uint32_t)(s0 >> 32), 0xc2065001u, /* CP_MEM_WRITE (RW_PRIV) */
		pm4_pkt7(0x3du, 3u), (uint32_t)su, (uint32_t)(su >> 32), 0xc2065002u, /* CP_MEM_WRITE (RW_USER) */
		pm4_pkt7(0x12u, 0u),                                                  /* CP_WAIT_MEM_WRITES */
		pm4_pkt7(0x26u, 0u),                                                  /* CP_WAIT_FOR_IDLE */
		pm4_pkt7(0x46u, 4u), 4u | (1u << 31), (uint32_t)s1, (uint32_t)(s1 >> 32), 0x11223344u, /* CACHE_FLUSH_TS | IRQ */
	};
	if (!c2q_a650_rb0_push_locked(c, test_pkt, (uint32_t)(sizeof(test_pkt) / 4u))) {
		c2q_gpu_say("c2q_adreno6: s6 RB0 push failed\n");
		return false;
	}
	bool idle_ok = c2q_rb0_wait_idle(c, 50000);
	uint32_t magic = 0, magic_u = 0, fence = 0;
	uint64_t t0 = mach_absolute_time(), ns = 0;
	for (;;) {
		c2q_a650_inval_range(c->scratch_bo.va, 64u);
		magic = scr[0];
		fence = scr[1];
		magic_u = scr[2];
		if (magic == 0xc2065001u && magic_u == 0xc2065002u && fence == 0x11223344u) {
			break;
		}
		absolutetime_to_nanoseconds(mach_absolute_time() - t0, &ns);
		if (ns >= 50ULL * 1000000ULL) {
			break;
		}
		c2q_a650_udelay(100);
	}
	c2q_a650_inval_range(c->rptr_bo.va, 64u);
	uint32_t cp_scr2 = g_rd(c->kgsl, A6_CP_SCRATCH_REG(2));
	uint32_t rptr_hw = g_rd(c->kgsl, A6_CP_RB_RPTR);
	uint32_t rptr_mem = *(volatile uint32_t *)c->rptr_bo.va;
	uint32_t rbbm = g_rd(c->kgsl, A6_RBBM_STATUS);
	uint32_t rbbm3 = g_rd(c->kgsl, A6_RBBM_STATUS3);
	uint32_t int0 = g_rd(c->kgsl, A6_RBBM_INT_0_STATUS);
	uint32_t cp_int = g_rd(c->kgsl, A6_CP_INTERRUPT_STATUS);
	uint32_t hw_fault = g_rd(c->kgsl, A6_CP_HW_FAULT);
	uint32_t prot = g_rd(c->kgsl, A6_CP_PROTECT_STATUS);
	uint32_t uche_pf = g_rd(c->kgsl, A6_UCHE_CLIENT_PF);
	uint32_t cb0_fsr = g_rd(c->smmu, (c->smmu_pages + C2Q_GPU_CTX) * c->smmu_page + C2Q_SMMU_CB_FSR);
	uint32_t cb2_fsr = g_rd(c->smmu, (c->smmu_pages + C2Q_GMU_CTX) * c->smmu_page + C2Q_SMMU_CB_FSR);
	uint32_t sgfsr = g_rd(c->smmu, C2Q_SMMU_SGFSR);
	uint64_t scr_pa = kvtophys(c->scratch_bo.va);
	bool ok = (idle_ok && magic == 0xc2065001u && magic_u == 0xc2065002u && fence == 0x11223344u &&
	    cp_scr2 == 0x11223344u && rptr_hw == c->rb0_wptr &&
	    (cb0_fsr & C2Q_FSR_ALL) == 0u && (cb2_fsr & C2Q_FSR_ALL) == 0u && sgfsr == 0u);
	c->s6_ok = ok;
	c2q_gpu_say("c2q_adreno6: s6 magic=%#x user=%#x fence=%#x scr2=%#x pa=%#llx rptr=%u/%u(shd=%u) idle=%u\n",
	    magic, magic_u, fence, cp_scr2, (unsigned long long)scr_pa, rptr_hw, c->rb0_wptr, rptr_mem, idle_ok);
	c2q_gpu_say("c2q_adreno6: s6 rbbm=%#x rbbm3=%#x int0=%#x cp_int=%#x hwf=%#x prot=%#x uche=%#x fsr=(cb0=%#x cb2=%#x g=%#x) %s\n",
	    rbbm, rbbm3, int0, cp_int, hw_fault, prot, uche_pf, cb0_fsr, cb2_fsr, sgfsr,
	    ok ? "PASS" : "FAIL");
	if (!ok) {
		smmu_dump_fault(c, &c->gpu_sp);
	}
	return ok;
}

/* ---- Stage 7: Raise GPU clock vote and register AnnibaleGPU service ---- */
bool
c2q_a650_stage7_service(struct c2q_a650_ctx *c)
{
	if (!c->s6_ok || !c->gx_up || !c->smmu_ok) {
		c2q_gpu_say("c2q_adreno6: s7 refused (s6_ok=%u gx_up=%u smmu_ok=%u)\n",
		    c->s6_ok, c->gx_up, c->smmu_ok);
		return false;
	}
	uint32_t hz_idx = 7u; /* 670 MHz stock SM8250-AB peak */
	(void)PE_parse_boot_argn("gpu_hz_idx", &hz_idx, sizeof(hz_idx));
	if (hz_idx < 1u) hz_idx = 1u;
	if (hz_idx > 7u) hz_idx = 7u;
	uint32_t gpu_bw = 1u;
	(void)PE_parse_boot_argn("gpu_bw", &gpu_bw, sizeof(gpu_bw));
	uint32_t bw_idx = (gpu_bw != 0u) ? 1u : 0u;
	if (c2q_a650_hfi_set_freq(c, hz_idx, bw_idx)) {
		c2q_gpu_say("c2q_adreno6: s7 GPU freq voted idx=%u (%u MHz) bw=%u\n",
		    hz_idx, c2q_a650_gpu_hz[hz_idx] / 1000000u, bw_idx);
	} else {
		c2q_gpu_say("c2q_adreno6: s7 warning: freq idx=%u vote failed, keeping %u MHz\n",
		    hz_idx, c2q_a650_gpu_hz[c->gpu_freq_idx] / 1000000u);
	}
	if (!c2q_gpu_backend_start(c)) {
		c2q_gpu_say("c2q_adreno6: s7 backend start failed\n");
		return false;
	}
	if (!AnnibaleGPUStart()) {
		c2q_gpu_say("c2q_adreno6: s7 AnnibaleGPUStart failed\n");
		c2q_gpu_stop();
		return false;
	}
	c2q_gpu_say("c2q_adreno6: s7 PASS (AnnibaleGPU registered on Adreno 650v3 RB0)\n");
	return true;
}
