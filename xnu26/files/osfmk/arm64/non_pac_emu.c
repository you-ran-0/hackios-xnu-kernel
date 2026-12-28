/*
 * non_pac_emu.c - EL0 Non-PAC (ARMv8.2 SM8250) Compatibility Layer for xnu-12377
 *
 * Pure freestanding C (no OS headers required when built for host unit tests).
 * XNU integration wrapper lives behind #ifdef KERNEL (see sleh_non_pac_handle()).
 */
#include "non_pac_emu.h"

#define A64_NOP         0xD503201Fu
#define A64_RET_X30     0xD65F03C0u
#define A64_BR_BASE     0xD61F0000u
#define A64_BLR_BASE    0xD63F0000u
#define A64_LDR_UOFF64  0xF9400000u  /* LDR Xt, [Xn|SP, #uimm12*8] */
#define A64_LDUR_64     0xF8400000u  /* LDUR Xt, [Xn|SP, #simm9] */
#define A64_LDR_PRE_64  0xF8400C00u  /* LDR Xt, [Xn|SP, #simm9]! */

static uint64_t
non_pac_reg_read_xzr(const struct non_pac_regs *regs, uint8_t r)
{
	return (r == 31) ? 0ULL : regs->x[r];
}

static uint64_t
non_pac_reg_read_sp(const struct non_pac_regs *regs, uint8_t r)
{
	return (r == 31) ? regs->sp : regs->x[r];
}

static void
non_pac_reg_write_xzr(struct non_pac_regs *regs, uint8_t r, uint64_t val)
{
	if (r != 31) {
		regs->x[r] = val;
	}
}

static void
non_pac_reg_write_sp(struct non_pac_regs *regs, uint8_t r, uint64_t val)
{
	if (r == 31) {
		regs->sp = val;
	} else {
		regs->x[r] = val;
	}
}

uint64_t
non_pac_strip_ptr(uint64_t val)
{
	/*
	 * For EL0 user addresses (VA[55] == 0), clear PAC bits [54:48] while
	 * preserving TBI bits [63:56] (used by ObjC tagged pointers / malloc).
	 * For kernel/high addresses (VA[55] == 1), set bits [54:48] to 1.
	 */
	if (((val >> 55) & 1ULL) == 0ULL) {
		return val & 0xFF80FFFFFFFFFFFFULL;
	}
	return val | 0x007F000000000000ULL;
}

/*
 * Deterministic 32-bit generic MAC for PACGA Xd, Xn, Xm:
 * writes MAC in bits [63:32] and zeroes [31:0], matching ARMv8.3 semantics
 * for a fixed per-boot key (consistent across repeated calls with equal inputs).
 */
static uint64_t
non_pac_compute_ga(uint64_t data, uint64_t modifier)
{
	uint64_t h = data ^ 0x9E3779B97F4A7C15ULL;
	h ^= (modifier + 0xBF58476D1CE4E5B9ULL + (h << 6) + (h >> 2));
	h = (h ^ (h >> 30)) * 0xBF58476D1CE4E5B9ULL;
	h = (h ^ (h >> 27)) * 0x94D049BB133111EBULL;
	h = h ^ (h >> 31);
	return h << 32;
}

struct non_pac_decoded
non_pac_decode(uint32_t insn)
{
	struct non_pac_decoded d = { 0 };

	/* 1. Hint-space PAC/BTI instructions (already NOP on ARMv8.2 hardware) */
	if (insn == 0xD50320FFu /* XPACLRI */ ||
	    insn == 0xD503211Fu /* PACIA1716 */ || insn == 0xD503215Fu /* PACIB1716 */ ||
	    insn == 0xD503219Fu /* AUTIA1716 */ || insn == 0xD50321DFu /* AUTIB1716 */ ||
	    insn == 0xD503231Fu /* PACIAZ */    || insn == 0xD503233Fu /* PACIASP */ ||
	    insn == 0xD503235Fu /* PACIBZ */    || insn == 0xD503237Fu /* PACIBSP */ ||
	    insn == 0xD503239Fu /* AUTIAZ */    || insn == 0xD50323BFu /* AUTIASP */ ||
	    insn == 0xD50323DFu /* AUTIBZ */    || insn == 0xD50323FFu /* AUTIBSP */ ||
	    (insn & 0xFFFFFF1Fu) == 0xD503241Fu /* BTI */) {
		d.action = NON_PAC_HINT_NOP;
		d.kind = NON_PAC_KIND_HINT;
		return d;
	}

	/* 2. RETAA / RETAB -> RET (x30) */
	if (insn == 0xD65F0BFFu || insn == 0xD65F0FFFu) {
		d.action = NON_PAC_REWRITE;
		d.kind = NON_PAC_KIND_RET;
		d.rn = 30;
		d.key_b = (uint8_t)((insn >> 10) & 1u);
		d.replacement = A64_RET_X30;
		return d;
	}

	/*
	 * 3. BRAAZ / BRABZ / BLRAAZ / BLRABZ (Z=0, op2=11111, op3=00001M, Rm=11111)
	 *    BRAA  / BRAB  / BLRAA  / BLRAB  (Z=1, op2=11111, op3=00001M, Rm=mod)
	 *
	 * Encoding: 1101 011 Z 0 op 11111 00001 M Rn Rm
	 *   op = 00 (BR), 01 (BLR)
	 */
	if ((insn & 0xFE9FF800u) == 0xD61F0800u) {
		uint32_t z = (insn >> 24) & 1u;
		uint32_t is_blr = (insn >> 21) & 1u;
		uint32_t key_b = (insn >> 10) & 1u;
		uint8_t rn = (uint8_t)((insn >> 5) & 31u);
		uint8_t rm = (uint8_t)(insn & 31u);

		/* For Z=0 (BRAAZ/BLRAAZ/etc.), Rm must be 11111 */
		if (!z && rm != 31u) {
			return d;
		}
		d.action = NON_PAC_REWRITE;
		d.kind = is_blr ? NON_PAC_KIND_BLR : NON_PAC_KIND_BR;
		d.rn = rn;
		d.rm = z ? rm : 31u;
		d.key_b = (uint8_t)key_b;
		d.replacement = (is_blr ? A64_BLR_BASE : A64_BR_BASE) | ((uint32_t)rn << 5);
		return d;
	}

	/*
	 * 4. Data-processing (1 source): PACIA/IB/DA/DB, AUTIA/IB/DA/DB,
	 *    PACIZA/IZB/DZA/DZB, AUTIZA/IZB/DZA/DZB, XPACI, XPACD
	 *
	 * Base: 0xDAC10000 (mask 0xFFFF0000):
	 *   bits [15:14] = 00, [13:10] = 0000..1111 (PAC/AUT):
	 *     bit 13 = Z (zero modifier -> Rn must be 31)
	 *     bit 12 = AUT (0=PAC, 1=AUT)
	 *     bit 11 = D (0=I-key, 1=D-key)
	 *     bit 10 = B (0=A-key, 1=B-key)
	 *   bits [15:10] = 010000 (XPACI, Rn=31), 010001 (XPACD, Rn=31)
	 */
	if ((insn & 0xFFFFC000u) == 0xDAC10000u) {
		uint32_t op = (insn >> 10) & 0xFu;
		uint32_t z = (op >> 3) & 1u;
		uint8_t rn = (uint8_t)((insn >> 5) & 31u);
		uint8_t rd = (uint8_t)(insn & 31u);

		if (z && rn != 31u) {
			return d;
		}
		d.action = NON_PAC_REWRITE;
		d.kind = NON_PAC_KIND_PAC_DATA1;
		d.rd = rd;
		d.rn = rn;
		d.is_data = (uint8_t)((op >> 1) & 1u);
		d.key_b = (uint8_t)(op & 1u);
		d.replacement = A64_NOP;
		return d;
	}
	if ((insn & 0xFFFFFBE0u) == 0xDAC143E0u) {
		/* XPACI (0xDAC143E0) / XPACD (0xDAC147E0) */
		d.action = NON_PAC_REWRITE;
		d.kind = NON_PAC_KIND_XPAC;
		d.rd = (uint8_t)(insn & 31u);
		d.is_data = (uint8_t)((insn >> 10) & 1u);
		d.replacement = A64_NOP;
		return d;
	}

	/*
	 * 5. Data-processing (2 source): PACGA Xd, Xn, Xm|SP
	 *    1001 1010 110 Rm[20:16] 001100 Rn[9:5] Rd[4:0]
	 */
	if ((insn & 0xFFE0FC00u) == 0x9AC03000u) {
		d.action = NON_PAC_EMULATE;
		d.kind = NON_PAC_KIND_PACGA;
		d.rm = (uint8_t)((insn >> 16) & 31u);
		d.rn = (uint8_t)((insn >> 5) & 31u);
		d.rd = (uint8_t)(insn & 31u);
		return d;
	}

	/*
	 * 6. Load register (pointer authentication): LDRAA / LDRAB
	 *    1111 1000 M[23] S[22] 1 imm9[20:12] W[11] 1 Rn[9:5] Rt[4:0]
	 *    offset = SignExtend(S:imm9, 10) * 8  (range [-4096, +4088])
	 */
	if ((insn & 0xFF200400u) == 0xF8200400u) {
		uint32_t m = (insn >> 23) & 1u;
		uint32_t s = (insn >> 22) & 1u;
		uint32_t imm9 = (insn >> 12) & 0x1FFu;
		uint32_t w = (insn >> 11) & 1u;
		int32_t simm10 = s ? (int32_t)(imm9 | ~0x1FFu) : (int32_t)imm9;
		int64_t offset = (int64_t)simm10 * 8LL;
		uint8_t rn = (uint8_t)((insn >> 5) & 31u);
		uint8_t rt = (uint8_t)(insn & 31u);

		d.kind = NON_PAC_KIND_LDRA;
		d.key_b = (uint8_t)m;
		d.writeback = (uint8_t)w;
		d.rn = rn;
		d.rd = rt;
		d.offset = offset;

		if (!w && offset >= 0 && offset <= 32760 && (offset & 7) == 0) {
			/* LDR Xt, [Xn|SP, #uimm12*8] */
			d.action = NON_PAC_REWRITE;
			d.replacement = A64_LDR_UOFF64 | (((uint32_t)(offset >> 3)) << 10) |
			    ((uint32_t)rn << 5) | (uint32_t)rt;
		} else if (!w && offset >= -256 && offset <= 255) {
			/* LDUR Xt, [Xn|SP, #simm9] */
			uint32_t enc_imm9 = ((uint32_t)offset) & 0x1FFu;
			d.action = NON_PAC_REWRITE;
			d.replacement = A64_LDUR_64 | (enc_imm9 << 12) |
			    ((uint32_t)rn << 5) | (uint32_t)rt;
		} else if (w && offset >= -256 && offset <= 255 && (rt != rn || rn == 31)) {
			/* LDR Xt, [Xn|SP, #simm9]! (skip unpredictable rt==rn unless rn==SP) */
			uint32_t enc_imm9 = ((uint32_t)offset) & 0x1FFu;
			d.action = NON_PAC_REWRITE;
			d.replacement = A64_LDR_PRE_64 | (enc_imm9 << 12) |
			    ((uint32_t)rn << 5) | (uint32_t)rt;
		} else {
			/* Out-of-range simm10 for standard LDR/LDUR: handle via trap emulation */
			d.action = NON_PAC_EMULATE;
		}
		return d;
	}

	return d;
}

bool
non_pac_try_rewrite_insn(uint32_t insn, uint32_t *out_insn)
{
	struct non_pac_decoded d = non_pac_decode(insn);
	if (d.action == NON_PAC_REWRITE) {
		*out_insn = d.replacement;
		return true;
	}
	return false;
}

int
non_pac_emulate(uint32_t insn, struct non_pac_regs *regs, non_pac_read64_fn read64, void *ctx)
{
	struct non_pac_decoded d;

	if (insn == 0xD69F0BFFu || insn == 0xD69F0FFFu) {
		return -2; /* ERETAA/ERETAB invalid in EL0 */
	}

	d = non_pac_decode(insn);
	switch (d.kind) {
	case NON_PAC_KIND_HINT:
		regs->pc += 4;
		return 0;

	case NON_PAC_KIND_RET:
		regs->pc = non_pac_strip_ptr(regs->x[30]);
		return 0;

	case NON_PAC_KIND_BR:
		regs->pc = non_pac_strip_ptr(non_pac_reg_read_xzr(regs, d.rn));
		return 0;

	case NON_PAC_KIND_BLR: {
		uint64_t target = non_pac_strip_ptr(non_pac_reg_read_xzr(regs, d.rn));
		regs->x[30] = regs->pc + 4;
		regs->pc = target;
		return 0;
	}

	case NON_PAC_KIND_PAC_DATA1:
	case NON_PAC_KIND_XPAC:
		/* Strip any stray PAC bits in [54:48] while keeping TBI bits [63:56] */
		non_pac_reg_write_xzr(regs, d.rd,
		    non_pac_strip_ptr(non_pac_reg_read_xzr(regs, d.rd)));
		regs->pc += 4;
		return 0;

	case NON_PAC_KIND_PACGA: {
		uint64_t data = non_pac_reg_read_xzr(regs, d.rn);
		uint64_t mod = non_pac_reg_read_sp(regs, d.rm);
		non_pac_reg_write_xzr(regs, d.rd, non_pac_compute_ga(data, mod));
		regs->pc += 4;
		return 0;
	}

	case NON_PAC_KIND_LDRA: {
		uint64_t base = non_pac_strip_ptr(non_pac_reg_read_sp(regs, d.rn));
		uint64_t addr = (uint64_t)((int64_t)base + d.offset);
		uint64_t val = 0;

		if (!read64 || read64(addr, &val, ctx) != 0) {
			return -1;
		}
		if (d.writeback) {
			non_pac_reg_write_sp(regs, d.rn, addr);
		}
		non_pac_reg_write_xzr(regs, d.rd, val);
		regs->pc += 4;
		return 0;
	}

	default:
		return 1;
	}
}

#ifdef KERNEL
#include <pexpert/arm64/board_config.h>

#if defined(ANNIBALE_ARM64E_USERLAND) && !defined(HAS_APPLE_PAC)
#include <arm/misc_protos.h>
#include <arm/thread.h>
#include <arm64/proc_reg.h>
#include <kern/debug.h>
#include <kern/misc_protos.h>
#include <kern/startup.h>
#include <kern/task.h>
#include <kern/thread.h>
#include <mach/vm_types.h>
#include <os/atomic_private.h>
#include <pexpert/pexpert.h>
#include <sys/errno.h>
#include <vm/pmap.h>
#include <vm/vm_kern.h>
#include <vm/vm_map.h>
#if __has_include(<vm/vm_map_xnu.h>)
#include <vm/vm_map_xnu.h>
#endif

#ifndef disable_preemption
extern void _disable_preemption(void);
extern void _enable_preemption(void);
#define disable_preemption() _disable_preemption()
#define enable_preemption()  _enable_preemption()
#endif

/*
 * Boot-arg control:
 *   non_pac_emu=0    : disabled
 *   non_pac_emu=1    : emulate + log first 32 sites and power-of-two counts (default)
 *   non_pac_emu=2    : 1-to-1 in-place rewrite on first trap (native speed fast path)
 *   non_pac_rw_pid=N : defer in-place rewrite until pid >= N (default 16, after
 *                      cc_fips_test[13] finishes corecrypto __TEXT HMAC integrity check)
 */
static TUNABLE(uint32_t, g_non_pac_emu_mode, "non_pac_emu", 1);
static TUNABLE(uint32_t, g_non_pac_rw_pid, "non_pac_rw_pid", 16);
/*
 * non_pac_batch=0 : rewrite 1 instruction per trap
 * non_pac_batch=1 : after a safe trap, batch-rewrite RET/BR/BLR PAC insns in that 16 KB page
 * non_pac_batch=2 : also batch-rewrite PACIA/IB/DA/DB (bit 12 == 0, never AUT*)
 */
static TUNABLE(uint32_t, g_non_pac_batch, "non_pac_batch", 2);
static uint32_t g_non_pac_rw_armed = 0;
static uint64_t g_non_pac_emulated_cnt = 0;
static uint32_t g_non_pac_log_cnt = 0;
static uint64_t g_non_pac_rewrite_cnt = 0;
static uint32_t g_non_pac_rewrite_log_cnt = 0;
static uint64_t g_non_pac_batch_cnt = 0;
static uint64_t g_non_pac_batch_pages = 0;
static uint32_t g_non_pac_skip_log_cnt = 0;
static uint64_t g_non_pac_race_cnt = 0;
static uint32_t g_non_pac_race_log_cnt = 0;
static uint64_t g_non_pac_m2_emu_cnt = 0;
static uint64_t g_non_pac_m2_pacga_cnt = 0;
static uint64_t g_non_pac_m2_ldra_cnt = 0;
static uint64_t g_non_pac_m2_tagged_cnt = 0;
static uint64_t g_non_pac_m2_rwfail_cnt = 0;
static uint64_t g_non_pac_m2_other_cnt = 0;
static uint32_t g_non_pac_m2_log_cnt = 0;
static uint32_t g_non_pac_pacga_log_cnt = 0;

int sleh_non_pac_handle(arm_saved_state_t *state, uint32_t insn);
bool non_pac_rw_is_armed(void);
extern char *proc_name_address(void *p);
extern int proc_selfpid(void);

bool
non_pac_rw_is_armed(void)
{
	return g_non_pac_emu_mode >= 2u && os_atomic_load(&g_non_pac_rw_armed, acquire) != 0u;
}

static bool
non_pac_is_rewrite_target(uint32_t insn)
{
	if (insn == A64_NOP || insn == A64_RET_X30) {
		return true;
	}
	if ((insn & 0xFFFFFC1Fu) == A64_BR_BASE ||
	    (insn & 0xFFFFFC1Fu) == A64_BLR_BASE) {
		return true;
	}
	if ((insn & 0xFFC00000u) == A64_LDR_UOFF64 ||
	    (insn & 0xFFE00C00u) == A64_LDUR_64 ||
	    (insn & 0xFFE00C00u) == A64_LDR_PRE_64) {
		return true;
	}
	return false;
}

static void
xnu_non_pac_sync_icache(uint64_t pc_untagged)
{
	vm_map_t map = current_map();

	if (map != NULL) {
		disable_preemption();
		pmap_t pmap = vm_map_pmap(map);
		if (pmap != NULL) {
			ppnum_t ppn = pmap_find_phys(pmap, (addr64_t)pc_untagged);
			if (ppn != 0) {
				uint64_t pa = ((uint64_t)ppn << PAGE_SHIFT) | (pc_untagged & PAGE_MASK);
				vm_map_address_t kva = phystokv((pmap_paddr_t)pa);
				if (kva != 0) {
					__asm__ volatile (
						"dc cvau, %0\n"
						"dsb ish\n"
						"ic ivau, %1\n"
						"dsb ish\n"
						"isb\n"
						:: "r" (kva), "r" (pc_untagged)
						: "memory");
					enable_preemption();
					return;
				}
			}
		}
		enable_preemption();
	}
	__asm__ volatile (
		"dsb ish\n"
		"ic ivau, %0\n"
		"dsb ish\n"
		"isb\n"
		:: "r" (pc_untagged)
		: "memory");
}

static int
xnu_non_pac_read64(uint64_t user_addr, uint64_t *out_val, void *ctx __unused)
{
	return copyin((user_addr_t)user_addr, out_val, sizeof(*out_val));
}

static uint64_t
xnu_non_pac_ss_reg(const arm_saved_state64_t *ss, uint8_t r, bool r31_is_sp)
{
	if (r == 31u) {
		return r31_is_sp ? ss->sp : 0ULL;
	}
	if (r == 29u) {
		return ss->fp;
	}
	if (r == 30u) {
		return ss->lr;
	}
	return ss->x[r];
}

static bool
xnu_non_pac_rewrite_safe(struct non_pac_decoded d, const arm_saved_state64_t *ss)
{
	uint64_t val = 0;

	if (d.action != NON_PAC_REWRITE) {
		return false;
	}
	switch (d.kind) {
	case NON_PAC_KIND_RET:
		val = ss->lr;
		break;
	case NON_PAC_KIND_BR:
	case NON_PAC_KIND_BLR:
		val = xnu_non_pac_ss_reg(ss, d.rn, false);
		break;
	case NON_PAC_KIND_LDRA:
		val = xnu_non_pac_ss_reg(ss, d.rn, true);
		break;
	case NON_PAC_KIND_PAC_DATA1:
	case NON_PAC_KIND_XPAC:
		val = xnu_non_pac_ss_reg(ss, d.rd, false);
		break;
	default:
		return false;
	}
	/* Only rewrite when bits [54:48] are already canonical (no active PAC tag). */
	if (((val >> 55) & 1ULL) == 0ULL) {
		return (val & 0x007F000000000000ULL) == 0ULL;
	}
	return (val & 0x007F000000000000ULL) == 0x007F000000000000ULL;
}

/*
 * Attempt an atomic 1-to-1 instruction rewrite in the faulting user page.
 * Returns:
 *   1 : newly rewritten (caller may return directly to ss->pc)
 *   2 : already rewritten by another CPU (caller may return directly to ss->pc)
 *   0 : not rewritten (fall back to trap emulation)
 */
/*
 * Fused single-pass rewrite of the faulting instruction + optional 16 KB page batch.
 * Eliminates the duplicate pmap lookup, Mach-O header check, and D->I cache broadcast.
 * Returns:
 *   1 : newly rewritten (batch count written to *batch_out if non-NULL)
 *   2 : already rewritten by another CPU
 *   0 : not rewritten (fall back to trap emulation)
 */
static int
xnu_non_pac_try_rewrite_fused(uint64_t pc_untagged, uint32_t orig_insn, uint32_t new_insn,
    uint32_t batch_mode, uint32_t *batch_out)
{
	vm_map_t map = current_map();
	int result = 0;
	uint32_t count = 0;

	if (batch_out != NULL) {
		*batch_out = 0;
	}
	if (map == NULL) {
		return 0;
	}
	uint64_t page_uva = pc_untagged & ~(uint64_t)PAGE_MASK;
	disable_preemption();
	pmap_t pmap = vm_map_pmap(map);
	if (pmap != NULL) {
		ppnum_t ppn = pmap_find_phys(pmap, (addr64_t)page_uva);
		if (ppn != 0) {
			vm_map_address_t page_kva = phystokv((pmap_paddr_t)((uint64_t)ppn << PAGE_SHIFT));
			if (page_kva != 0) {
				vm_map_address_t kva = page_kva + (pc_untagged & PAGE_MASK);
				uint32_t m_page = *(const uint32_t *)page_kva;
				uint32_t m_sub = *(const uint32_t *)(page_kva + (pc_untagged & 0x3000ULL));
				bool page_hdr = (m_page == 0xFEEDFACFu || m_page == 0xBEBAFECAu);
				bool sub_hdr = (m_sub == 0xFEEDFACFu || m_sub == 0xBEBAFECAu);
				if (page_hdr || sub_hdr) {
					/*
					 * Never batch-scan a page containing a Mach-O / fat header,
					 * because header/load-command bytes could match PAC opcodes.
					 * Still rewrite the exact faulting instruction at pc_untagged
					 * (proven executable by EL0 fetch; dyld_shared_cache dylibs like
					 * libobjc.A.dylib place hot code such as objc_msgSend in page 0).
					 */
					if ((page_hdr && (pc_untagged & PAGE_MASK) < 32u) ||
					    (sub_hdr && (pc_untagged & 0xFFFu) < 32u)) {
						enable_preemption();
						return 0;
					}
					batch_mode = 0u;
				}
				volatile uint32_t *slot = (volatile uint32_t *)kva;
				uint32_t cur = __atomic_load_n(slot, __ATOMIC_ACQUIRE);
				if (cur == orig_insn) {
					__atomic_store_n(slot, new_insn, __ATOMIC_RELEASE);
					result = 1;
				} else if (cur == new_insn) {
					__asm__ volatile (
						"ic ivau, %0\n"
						"dsb ish\n"
						"isb\n"
						:: "r" (pc_untagged)
						: "memory");
					enable_preemption();
					return 2;
				} else {
					enable_preemption();
					return 0;
				}
				if (batch_mode == 0u) {
					__asm__ volatile (
						"dc cvau, %0\n"
						"dsb ish\n"
						"ic ivau, %1\n"
						"dsb ish\n"
						"isb\n"
						:: "r" (kva), "r" (pc_untagged)
						: "memory");
					enable_preemption();
					return 1;
				}
				volatile uint32_t *slots = (volatile uint32_t *)page_kva;
				uint32_t words = (uint32_t)(PAGE_SIZE >> 2);
				uint64_t dirty_lines[4] = { 0ULL, 0ULL, 0ULL, 0ULL };
				bool batched = (words <= 4096u);
				if (batched) {
					uint32_t fline = (uint32_t)((pc_untagged & PAGE_MASK) >> 6);
					dirty_lines[fline >> 6] |= (1ULL << (fline & 63u));
				} else {
					__asm__ volatile (
						"dc cvau, %0\n"
						"dsb ish\n"
						"ic ivau, %1\n"
						:: "r" (kva), "r" (pc_untagged)
						: "memory");
				}
				for (uint32_t i = 0; i < words; i++) {
					uint32_t w = __atomic_load_n(&slots[i], __ATOMIC_RELAXED);
					uint32_t top = w & 0xFE000000u;
					if (top != 0xD6000000u && top != 0xDA000000u && top != 0xF8000000u) {
						continue;
					}
					struct non_pac_decoded d2 = non_pac_decode(w);
					if (d2.action != NON_PAC_REWRITE) {
						continue;
					}
					bool allow = (d2.kind == NON_PAC_KIND_RET ||
					    d2.kind == NON_PAC_KIND_BR ||
					    d2.kind == NON_PAC_KIND_BLR);
					if (!allow && batch_mode >= 2u &&
					    ((d2.kind == NON_PAC_KIND_PAC_DATA1 &&
					      (batch_mode >= 3u || ((w >> 12) & 1u) == 0u)) ||
					    d2.kind == NON_PAC_KIND_XPAC ||
					    (batch_mode >= 3u && d2.kind == NON_PAC_KIND_LDRA))) {
						allow = true;
					}
					if (!allow) {
						continue;
					}
					__atomic_store_n(&slots[i], d2.replacement, __ATOMIC_RELEASE);
					uint64_t off = (uint64_t)i << 2;
					if (batched) {
						uint32_t line = i >> 4;
						dirty_lines[line >> 6] |= (1ULL << (line & 63u));
					} else {
						__asm__ volatile (
							"dc cvau, %0\n"
							"dsb ish\n"
							"ic ivau, %1\n"
							:: "r" (page_kva + off), "r" (page_uva + off)
							: "memory");
					}
					count++;
				}
				if (batched) {
					for (uint32_t w = 0; w < 4u; w++) {
						uint64_t bits = dirty_lines[w];
						while (bits != 0ULL) {
							uint32_t b = (uint32_t)__builtin_ctzll(bits);
							bits &= bits - 1ULL;
							uint64_t off = (uint64_t)((w << 6) | b) << 6;
							__asm__ volatile ("dc cvau, %0" :: "r" (page_kva + off) : "memory");
						}
					}
					__asm__ volatile ("dsb ish" ::: "memory");
					for (uint32_t w = 0; w < 4u; w++) {
						uint64_t bits = dirty_lines[w];
						while (bits != 0ULL) {
							uint32_t b = (uint32_t)__builtin_ctzll(bits);
							bits &= bits - 1ULL;
							uint64_t off = (uint64_t)((w << 6) | b) << 6;
							__asm__ volatile ("ic ivau, %0" :: "r" (page_uva + off) : "memory");
						}
					}
				}
				__asm__ volatile ("dsb ish\n\tisb\n" ::: "memory");
			}
		}
	}
	enable_preemption();
	if (batch_out != NULL) {
		*batch_out = count;
	}
	return result;
}

/*
 * Called from osfmk/arm64/sleh.c handle_uncategorized() on EL0 64-bit
 * synchronous ESR_EC=0x00 traps. Returns 0 if handled, non-zero to fall through.
 */
int
sleh_non_pac_handle(arm_saved_state_t *state, uint32_t insn)
{
	arm_saved_state64_t *ss;
	struct non_pac_regs regs;
	struct non_pac_decoded d;
	uint64_t pc_untagged;
	int rc;
	int irqs_on;

	if (g_non_pac_emu_mode == 0 || state == NULL || !is_saved_state64(state)) {
		return 1;
	}
	ss = saved_state64(state);
	if ((ss->pc & 3ULL) != 0) {
		return 1;
	}

	irqs_on = SPSR_INTERRUPTS_ENABLED(get_saved_state_cpsr(state)) ? 1 : 0;
	pc_untagged = ss->pc & 0x00FFFFFFFFFFFFFFULL;

	d = non_pac_decode(insn);
	if (d.action == NON_PAC_UNHANDLED) {
		/*
		 * SMP rewrite race: another core rewrote this PAC instruction in-place
		 * after this core trapped on the old encoding in its I-cache, so copyin()
		 * in sleh.c read the already-rewritten valid ARM64 instruction (NOP, RET,
		 * BR, BLR, or LDR). Sync D->I cache for this core and retry at ss->pc.
		 */
		if (g_non_pac_emu_mode >= 2 &&
		    os_atomic_load(&g_non_pac_rw_armed, acquire) &&
		    non_pac_is_rewrite_target(insn)) {
			xnu_non_pac_sync_icache(pc_untagged);
			uint64_t rn = os_atomic_inc(&g_non_pac_race_cnt, relaxed);
			uint32_t rlog = os_atomic_load(&g_non_pac_race_log_cnt, relaxed);
			if (rlog < 8 || (rn & (rn - 1)) == 0) {
				if (rlog < 8) {
					os_atomic_inc(&g_non_pac_race_log_cnt, relaxed);
				}
				if (irqs_on) {
					printf("non_pac_emu: race-retry #%llu pc=0x%llx insn=0x%08x\n",
					    (unsigned long long)rn, (unsigned long long)pc_untagged, insn);
				} else {
					kprintf("non_pac_emu: race-retry #%llu pc=0x%llx insn=0x%08x\n",
					    (unsigned long long)rn, (unsigned long long)pc_untagged, insn);
				}
			}
			return 0;
		}
		return 1;
	}

	uint32_t m2_reason = 0u; /* 0=non-rw, 1=unarmed, 2=tagged, 3=rw-failed */
	if (g_non_pac_emu_mode >= 2 && d.action == NON_PAC_REWRITE) {
		uint32_t armed = os_atomic_load(&g_non_pac_rw_armed, acquire);
		if (!armed) {
			task_t task = current_task();
			void *bsd = (task != TASK_NULL) ? get_bsdtask_info(task) : NULL;
			int pid = bsd ? proc_selfpid() : 0;
			if (g_non_pac_rw_pid == 0 || pid >= (int)g_non_pac_rw_pid) {
				if (os_atomic_cmpxchg(&g_non_pac_rw_armed, 0u, 1u, acq_rel)) {
					if (irqs_on) {
						printf("non_pac_emu: armed in-place rewrite at %s[%d]\n",
						    bsd ? proc_name_address(bsd) : "?", pid);
					}
				}
				armed = 1u;
			}
		}
		if (!armed) {
			m2_reason = 1u;
		} else {
			if (xnu_non_pac_rewrite_safe(d, ss)) {
				uint32_t want_batch = 0u;
				if (g_non_pac_batch != 0u &&
				    (d.kind == NON_PAC_KIND_RET || d.kind == NON_PAC_KIND_BR ||
				    d.kind == NON_PAC_KIND_BLR ||
				    (g_non_pac_batch >= 2u &&
				    ((d.kind == NON_PAC_KIND_PAC_DATA1 &&
				      (g_non_pac_batch >= 3u || ((insn >> 12) & 1u) == 0u)) ||
				    d.kind == NON_PAC_KIND_XPAC ||
				    (g_non_pac_batch >= 3u && d.kind == NON_PAC_KIND_LDRA))))) {
					want_batch = g_non_pac_batch;
				}
				uint32_t bn = 0u;
				int rw = xnu_non_pac_try_rewrite_fused(pc_untagged, insn, d.replacement, want_batch, &bn);
				if (rw > 0) {
					if (rw == 1) {
						uint64_t n = os_atomic_inc(&g_non_pac_rewrite_cnt, relaxed);
						uint32_t logged = os_atomic_load(&g_non_pac_rewrite_log_cnt, relaxed);
						if (bn > 0u) {
							uint64_t bp = os_atomic_inc(&g_non_pac_batch_pages, relaxed);
							uint64_t bt = os_atomic_add(&g_non_pac_batch_cnt, (uint64_t)bn, relaxed);
							if (irqs_on && (bp <= 8u || (bp & (bp - 1u)) == 0u)) {
								printf("non_pac_emu: page-batch #%llu +%u (total=%llu mode=%u)\n",
								    (unsigned long long)bp, bn, (unsigned long long)bt, g_non_pac_batch);
							}
						}
						if (logged < 32 || (n & (n - 1)) == 0) {
							if (logged < 32) {
								os_atomic_inc(&g_non_pac_rewrite_log_cnt, relaxed);
							}
							if (irqs_on) {
								printf("non_pac_emu: rw #%llu pc=0x%llx 0x%08x->0x%08x kind=%d\n",
								    (unsigned long long)n, (unsigned long long)pc_untagged,
								    insn, d.replacement, (int)d.kind);
							} else {
								kprintf("non_pac_emu: rw #%llu pc=0x%llx 0x%08x->0x%08x kind=%d\n",
								    (unsigned long long)n, (unsigned long long)pc_untagged,
								    insn, d.replacement, (int)d.kind);
							}
						}
					}
					return 0;
				}
				m2_reason = 3u;
			} else {
				m2_reason = 2u;
				if (os_atomic_load(&g_non_pac_skip_log_cnt, relaxed) < 8) {
					os_atomic_inc(&g_non_pac_skip_log_cnt, relaxed);
					if (irqs_on) {
						printf("non_pac_emu: skip rw (tagged) pc=0x%llx insn=0x%08x kind=%d\n",
						    (unsigned long long)pc_untagged, insn, (int)d.kind);
					}
				}
			}
		}
	}

	for (unsigned i = 0; i < 29; i++) {
		regs.x[i] = ss->x[i];
	}
	regs.x[29] = ss->fp;
	regs.x[30] = ss->lr;
	regs.sp = ss->sp;
	regs.pc = ss->pc;

	rc = non_pac_emulate(insn, &regs, xnu_non_pac_read64, NULL);
	if (rc == 0) {
		if (g_non_pac_emu_mode == 1) {
			uint64_t n = os_atomic_inc(&g_non_pac_emulated_cnt, relaxed);
			uint32_t logged = os_atomic_load(&g_non_pac_log_cnt, relaxed);
			if (logged < 32 || (n & (n - 1)) == 0) {
				if (logged < 32) {
					os_atomic_inc(&g_non_pac_log_cnt, relaxed);
				}
				if (irqs_on) {
					printf("non_pac_emu: #%llu pc=0x%llx insn=0x%08x kind=%d -> next=0x%llx\n",
					    (unsigned long long)n, (unsigned long long)ss->pc,
					    insn, (int)d.kind, (unsigned long long)regs.pc);
				} else {
					kprintf("non_pac_emu: #%llu pc=0x%llx insn=0x%08x kind=%d -> next=0x%llx\n",
					    (unsigned long long)n, (unsigned long long)ss->pc,
					    insn, (int)d.kind, (unsigned long long)regs.pc);
				}
			}
		} else if (g_non_pac_emu_mode >= 2) {
			uint64_t n = os_atomic_inc(&g_non_pac_m2_emu_cnt, relaxed);
			if (d.kind == NON_PAC_KIND_PACGA) {
				uint64_t pg = os_atomic_inc(&g_non_pac_m2_pacga_cnt, relaxed);
				if (irqs_on && os_atomic_load(&g_non_pac_pacga_log_cnt, relaxed) < 16u) {
					os_atomic_inc(&g_non_pac_pacga_log_cnt, relaxed);
					printf("non_pac_emu: pacga #%llu pc=0x%llx insn=0x%08x rd=%u rn=%u rm=%u\n",
					    (unsigned long long)pg, (unsigned long long)pc_untagged,
					    insn, (unsigned)d.rd, (unsigned)d.rn, (unsigned)d.rm);
				}
			} else if (d.kind == NON_PAC_KIND_LDRA) {
				os_atomic_inc(&g_non_pac_m2_ldra_cnt, relaxed);
			} else if (m2_reason == 2u) {
				os_atomic_inc(&g_non_pac_m2_tagged_cnt, relaxed);
			} else if (m2_reason == 3u) {
				os_atomic_inc(&g_non_pac_m2_rwfail_cnt, relaxed);
			} else {
				os_atomic_inc(&g_non_pac_m2_other_cnt, relaxed);
			}
			uint32_t mlog = os_atomic_load(&g_non_pac_m2_log_cnt, relaxed);
			if (mlog < 16u || (n & (n - 1ULL)) == 0ULL) {
				if (mlog < 16u) {
					os_atomic_inc(&g_non_pac_m2_log_cnt, relaxed);
				}
				uint64_t c_pg = os_atomic_load(&g_non_pac_m2_pacga_cnt, relaxed);
				uint64_t c_ld = os_atomic_load(&g_non_pac_m2_ldra_cnt, relaxed);
				uint64_t c_tg = os_atomic_load(&g_non_pac_m2_tagged_cnt, relaxed);
				uint64_t c_rf = os_atomic_load(&g_non_pac_m2_rwfail_cnt, relaxed);
				uint64_t c_ot = os_atomic_load(&g_non_pac_m2_other_cnt, relaxed);
				if (irqs_on) {
					printf("non_pac_emu: m2-emu #%llu pc=0x%llx insn=0x%08x kind=%d reason=%u (pacga=%llu ldra=%llu tagged=%llu rwfail=%llu other=%llu)\n",
					    (unsigned long long)n, (unsigned long long)pc_untagged,
					    insn, (int)d.kind, m2_reason,
					    (unsigned long long)c_pg, (unsigned long long)c_ld,
					    (unsigned long long)c_tg, (unsigned long long)c_rf,
					    (unsigned long long)c_ot);
				} else {
					kprintf("non_pac_emu: m2-emu #%llu pc=0x%llx insn=0x%08x kind=%d reason=%u (pacga=%llu ldra=%llu tagged=%llu rwfail=%llu other=%llu)\n",
					    (unsigned long long)n, (unsigned long long)pc_untagged,
					    insn, (int)d.kind, m2_reason,
					    (unsigned long long)c_pg, (unsigned long long)c_ld,
					    (unsigned long long)c_tg, (unsigned long long)c_rf,
					    (unsigned long long)c_ot);
				}
			}
		}
		for (unsigned i = 0; i < 29; i++) {
			ss->x[i] = regs.x[i];
		}
		ss->fp = regs.x[29];
		ss->lr = regs.x[30];
		ss->sp = regs.sp;
		ss->pc = regs.pc;
		return 0;
	}

	if (irqs_on) {
		printf("non_pac_emu: unhandled rc=%d pc=0x%llx insn=0x%08x\n",
		    rc, (unsigned long long)ss->pc, insn);
	} else {
		kprintf("non_pac_emu: unhandled rc=%d pc=0x%llx insn=0x%08x\n",
		    rc, (unsigned long long)ss->pc, insn);
	}
	return 1;
}
#endif /* defined(ANNIBALE_ARM64E_USERLAND) && !defined(HAS_APPLE_PAC) */
#endif /* KERNEL */
