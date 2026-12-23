/*
 * non_pac_emu.h - EL0 Non-PAC (ARMv8.2 SM8250) Compatibility Layer for xnu-12377
 *
 * Allows an arm64 XNU 12377 kernel (with ANNIBALE_ARM64E_USERLAND=1 and PAC keys
 * disabled) to execute iOS 26.6.2 (23G90) arm64e userland on Cortex-A77/A55 cores
 * lacking FEAT_PAuth.
 *
 * Two-tier strategy:
 *   1. Fast path: 1-to-1 same-width ARM64 instruction lowering (zero trap cost
 *      after first rewrite on page-in or first ESR_EC=0x00 fault).
 *   2. Slow path: ESR_EC=0x00 EL0 trap emulation for instructions that cannot be
 *      rewritten 1-to-1 (out-of-range LDRAA/LDRAB, PACGA).
 */
#ifndef _ARM64_NON_PAC_EMU_H_
#define _ARM64_NON_PAC_EMU_H_

#ifdef KERNEL
#include <mach/mach_types.h>
#else
#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#endif

enum non_pac_action {
	NON_PAC_UNHANDLED = 0,   /* Not a FEAT_PAuth instruction */
	NON_PAC_REWRITE   = 1,   /* 1-to-1 replacement available in *replacement */
	NON_PAC_EMULATE   = 2,   /* Must emulate in trap handler (cannot rewrite 1-to-1) */
	NON_PAC_HINT_NOP  = 3,   /* Already a hardware NOP on ARMv8.2 */
};

enum non_pac_kind {
	NON_PAC_KIND_NONE = 0,
	NON_PAC_KIND_RET,
	NON_PAC_KIND_BR,
	NON_PAC_KIND_BLR,
	NON_PAC_KIND_PAC_DATA1,
	NON_PAC_KIND_XPAC,
	NON_PAC_KIND_PACGA,
	NON_PAC_KIND_LDRA,
	NON_PAC_KIND_HINT,
};

struct non_pac_decoded {
	enum non_pac_action action;
	enum non_pac_kind   kind;
	uint32_t            replacement;
	uint8_t             rd;
	uint8_t             rn;
	uint8_t             rm;
	uint8_t             key_b;       /* 0 = A-key, 1 = B-key */
	uint8_t             writeback;   /* LDRAA/LDRAB pre-index (W=1) */
	uint8_t             is_data;     /* 1 for D-key ops, 0 for I-key ops */
	int64_t             offset;      /* Byte offset for LDRAA/LDRAB */
};

struct non_pac_regs {
	uint64_t x[31];  /* x0..x30 (x30 = lr) */
	uint64_t sp;
	uint64_t pc;
};

/*
 * Abstracted safe memory read callback (in XNU: copyin wrapper; in host test: memcpy).
 * Returns 0 on success, non-zero (e.g. EFAULT) on fault.
 */
typedef int (*non_pac_read64_fn)(uint64_t user_addr, uint64_t *out_val, void *ctx);

/*
 * Decode a single 32-bit AArch64 instruction word.
 * Safe for both page-in scanning and ESR_EC=0x00 trap handling.
 */
struct non_pac_decoded non_pac_decode(uint32_t insn);

/*
 * Attempt to rewrite a single instruction word in place (returns true if rewritten).
 * Leaves hint-space NOPs and non-PAC instructions untouched.
 */
bool non_pac_try_rewrite_insn(uint32_t insn, uint32_t *out_insn);

/*
 * Strip PAC signature bits [54:48] while preserving TBI bits [63:56] and VA bit 55.
 * Matches ARMv8.3 Strip() for 48-bit user virtual addresses (VA[55] == 0).
 */
uint64_t non_pac_strip_ptr(uint64_t val);

/*
 * Emulate a decoded non-PAC instruction against user register state.
 * Returns:
 *    0 : emulated cleanly, caller should resume EL0 at regs->pc
 *    1 : not a handled PAC instruction (fall through to EXC_BAD_INSTRUCTION)
 *   -1 : user memory access fault on LDRAA/LDRAB (caller should raise EXC_BAD_ACCESS)
 *   -2 : invalid privileged/unsupported variant (e.g. ERETAA/ERETAB in EL0)
 */
int non_pac_emulate(uint32_t insn, struct non_pac_regs *regs, non_pac_read64_fn read64, void *ctx);

#endif /* _ARM64_NON_PAC_EMU_H_ */
