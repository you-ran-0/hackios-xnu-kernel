/*
 * The phone's UFS host controller, driven from this kernel -- read only, next to UEFI's driver.
 *
 * Reading the storage through the loader (annibale_ufs.c) is one request at a time: Qualcomm's
 * UFSDxe reads synchronously on core 0, and its transfer request list has room for one request
 * only (UTRLBA points at a single descriptor, with UFSDxe's command descriptor right behind it,
 * where slots 8.. would be). The controller takes 32 at once. So for the length of a run this
 * kernel puts a list of its own into the controller: with nothing in flight, the list is stopped
 * (UTRLRSR 0), UTRLBA/UTRLBAU are pointed at the new one, the list is started again; at the end
 * (annibale_ufs_quiesce, from loader_return), what is in flight is waited for, the list stopped,
 * UEFI's address written back, the list started. The list and its command descriptors are in
 * memory the loader owns (it offers it in its page, with UEFI's address); the loader checks the
 * address on every way back from a run and puts UEFI's back itself if the kernel did not
 * (xnuloader/loader.c, hc_take_back), and neither reads nor writes for the kernel or for its log
 * while another list is in. While this kernel's list is in, it asks the loader for nothing.
 *
 * Nothing else of the controller is changed: no reset, no link startup, no UIC command, no
 * interrupt enable, aggregation, clock or power setting; the task management list is not
 * touched; IS and UTRLCNR are only read. UTRLCLR is written only to clear this kernel's own
 * slots when they do not finish at the end.
 *
 * Read only by construction: a command is made in a buffer of its own, and only one that passes
 * ufshc_permitted() is ever written into a slot; what the slot then holds is read back and must
 * be the same and pass again before the doorbell is rung. The whitelist checks three things of
 * every command: the SCSI operation (READ(10)/READ(16), TEST UNIT READY, REQUEST SENSE, INQUIRY,
 * READ CAPACITY(10/16), nothing else -- no query, no task management, no NOP), the data
 * direction in the request descriptor (from the device or none, never to it), and the command
 * UPIU's flags (never W); and the logical unit: never a well-known one (REPORT LUNS, BOOT, RPMB,
 * the device), and only those reads are allowed to go to now (ufshc_set_luns: LUN 0, where the
 * iOS volume is, unless a comparison with the loader's reads asks for more). A read's length in
 * the CDB must be what the UPIU expects. It is tried at the probe on made-up commands that must
 * pass or be refused. This file builds READ(10) and TEST UNIT READY only.
 *
 * Every slot of this list holds a whitelisted command at all times: TEST UNIT READY until it is
 * used for a read. Slot 0 is kept for the proof that the controller does read this list: after
 * every switch, before any read, slot 0's TEST UNIT READY is rung and must come back in this
 * list (its status written here). Were the controller still reading UEFI's list, the doorbell
 * would run UEFI's slot 0 instead -- so first UEFI's slot 0 must hold a read too (it does: the
 * loader's last use of the storage before a run is reading back the log it wrote), and the
 * proof costs nothing either way. Reads go in slots 1..31.
 *
 * The doorbell is rung only with interrupts off, after looking that this kernel's list is the
 * one in the controller and running, that the slot is free, and that the loader is not taking
 * the controller back (it says so in its page, then waits before it does).
 *
 * The list and the command descriptors are mapped here without caching (nothing of them is ever
 * in a cache line of this kernel's to be written back over what the controller writes); the data
 * buffers are this kernel's memory, cleaned and invalidated around every read.
 */
#include <kern/clock.h>
#include <kern/locks.h>
#include <kern/sched_prim.h>
#include <kern/thread.h>
#include <kern/thread_call.h>
#include <os/atomic_private.h>
#include <libkern/libkern.h>
#include <stdarg.h>
#include <mach/mach_types.h>
#include <mach/vm_param.h>
#include <pexpert/pexpert.h>
#include <sys/errno.h>
#include <sys/param.h>
#include <sys/proc.h>
#include <sys/systm.h>
#include <sys/sysctl.h>
#include <vm/vm_kern.h>
#include <vm/memory_types.h>
#include <sys/annibale_rpmh.h>
#include "annibale_ufshc.h"

extern vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
extern vm_offset_t ml_io_map_unmappable(vm_offset_t phys_addr, vm_size_t size, unsigned int flags);
extern uint64_t kvtophys(vm_offset_t va);       /* pmap_paddr_t */
extern vm_offset_t phystokv(uint64_t pa);
extern boolean_t pmap_valid_address(uint64_t addr);
extern void CleanPoC_DcacheRegion(vm_offset_t va, size_t length);
extern void FlushPoC_DcacheRegion(vm_offset_t va, size_t length);
extern void IOSleep(unsigned int milliseconds);
extern boolean_t ml_set_interrupts_enabled(boolean_t enable);
extern bool annibale_platform_is_c2q(void);

#define UFSHC_PHYS          0x1d84000ULL        /* ufshc@1d84000, "ufs_mem", in the phone's Android device tree */
#define UFSHC_SIZE          0x3000

/* UFSHCI registers (JESD223). 0x38..0x48, the UIC error codes, clear when read: never read here. */
#define UFSHC_CAP           0x00
#define UFSHC_VER           0x08
#define UFSHC_HCDDID        0x10
#define UFSHC_HCPMID        0x14
#define UFSHC_AHIT          0x18
#define UFSHC_IS            0x20
#define UFSHC_IE            0x24
#define UFSHC_HCS           0x30
#define UFSHC_HCE           0x34
#define UFSHC_UTRIACR       0x4c
#define UFSHC_UTRLBA        0x50
#define UFSHC_UTRLBAU       0x54
#define UFSHC_UTRLDBR       0x58
#define UFSHC_UTRLCLR       0x5c
#define UFSHC_UTRLRSR       0x60
#define UFSHC_UTRLCNR       0x64
#define UFSHC_UTMRLBA       0x70
#define UFSHC_UTMRLBAU      0x74
#define UFSHC_UTMRLDBR      0x78
#define UFSHC_UTMRLRSR      0x80
#define UFSHC_UICCMD        0x90
#define UFSHC_UICCMDARG1    0x94
#define UFSHC_UICCMDARG2    0x98
#define UFSHC_UICCMDARG3    0x9c

/* Qualcomm UFS host registers (Linux drivers/ufs/host/ufs-qcom.h). */
#define UFSHC_QCOM_HW_VERSION  0xe4
#define UFSHC_QCOM_AH8_CFG     0xfc
#define UFSHC_QCOM_HW_H8_ENTER 0x2700
#define UFSHC_QCOM_SW_H8_ENTER 0x2704
#define UFSHC_QCOM_HW_H8_EXIT  0x270c
#define UFSHC_QCOM_SW_H8_EXIT  0x2710

#define CAP_NUTRS(c)        (((c) & 0x1f) + 1)
#define CAP_AH8             (1u << 23)
#define CAP_64AS            (1u << 24)
#define HCS_DP              (1u << 0)
#define HCS_UTRLRDY         (1u << 1)
#define HCS_UCRDY           (1u << 3)
#define HCS_UPMCRS(hcs)    (((hcs) >> 8) & 7u)
#define UIC_PWR_LOCAL       1u
#define IS_FATAL            ((1u << 2) | (1u << 11) | (1u << 12) | (1u << 16) | (1u << 17))  /* UE, DFES, UTPES, HCFES, SBFES */
#define UIC_DME_GET         0x01u
#define UIC_HIBERN8_ENTER   0x17u
#define UIC_HIBERN8_EXIT    0x18u
#define MPHY_TX_FSM_STATE   0x41u
#define MPHY_TX_FSM_HIBERN8 1u
#define MPHY_TX_FSM_ACTIVE  5u
#define AHIT_MS(ms)         ((3u << 10) | (ms))
#define AHIT_5_MS           AHIT_MS(5u)
#define AHIT_PROBE_US       25000u
#define UIC_TIMEOUT_US      500000u
#define H8_HAND_BACK_US     50000u

/* the request descriptor's first word: command type, data direction */
#define UTRD_CT_MASK        0xf0000000u
#define UTRD_CT_UFS         (1u << 28)
#define UTRD_DD_MASK        (3u << 25)
#define UTRD_DD_NONE        (0u << 25)
#define UTRD_DD_OUT         (1u << 25)          /* host to device: never */
#define UTRD_DD_IN          (2u << 25)
#define UTRD_INT            (1u << 24)
#define OCS_SUCCESS         0x0
#define OCS_INVALID         0xf

#define UPIU_COMMAND        0x01
#define UPIU_RESPONSE       0x21
#define UPIU_FLAG_READ      0x40
#define UPIU_FLAG_WRITE     0x20
#define LUN_WELL_KNOWN      0x80

#define SLOTS               32                  /* this kernel's list */
#define SLOT_PROOF          0
#define UCD_RESPONSE        512
#define UCD_PRDT            1024
#define PRD_MAX             (256u << 10)        /* the most one table entry describes */
#define SLOT_BUFFER_DEFAULT (256u << 10)
#define BLOCK               4096u               /* the logical block size of every unit here */

#define TIMEOUT_MS          10000

struct hc_cmd {
	uint8_t upiu[32];
	uint32_t dw0;
};

struct hc_slot {
	uint32_t number;                        /* in this kernel's list */
	volatile uint32_t *utrd;                /* its descriptor (the loader's memory, not cached here) */
	volatile uint32_t *ucd;                 /* its command descriptor (likewise) */
	uint64_t ucd_pa;
	uint8_t *data;                          /* this kernel's memory, cached */
	uint64_t data_pa;
	/* Asynchronous strategy fields */
	buf_t bp;
	uint8_t lun;
	uint64_t lun_offset;
	uint32_t blocks;
	uint64_t start_time;
	bool is_write;
	bool is_async;
	volatile bool done;
	int error;
};

static vm_offset_t hc;                          /* the registers */
static struct ufshc_loader hc_loader;
static uint32_t hc_list_lo, hc_list_hi;         /* this kernel's list's address */
static volatile uint32_t *hc_uefi_list;         /* UEFI's list, not cached here, only read */
static uint64_t hc_uefi_map_pa, hc_uefi_map_size;
static vm_offset_t hc_uefi_map_va;
static struct hc_slot hc_slots[SLOTS];
static uint32_t hc_nslots;                      /* slots 1..hc_nslots carry reads */
static uint32_t hc_free;                        /* bit i: hc_slots[i] free */
static uint32_t hc_polled;                      /* the slot after them: ufshc_write_polled's, never in hc_free */
static volatile uint32_t hc_active_slots;
static volatile uint32_t hc_pending_slots;
static uint32_t hc_slot_buffer = SLOT_BUFFER_DEFAULT;
static uint32_t hc_lun_mask = 1;                /* the logical units reads may go to: LUN 0 */
static bool hc_usable;
static bool hc_dma_coherent = true;
static uint32_t hc_spin_us = 250;
static uint32_t hc_leave;                       /* ufs_native_leave=1 (a test): the list left in at the end, for the loader */
static uint32_t hc_link_probe;
static uint32_t hc_runtime_ahit = AHIT_5_MS;
static volatile bool hc_link_held;              /* UIC in progress or the link still unverified */
static bool hc_auto_h8_active;                  /* The runtime probe owns AHIT until hand-back. */
static volatile bool hc_in, hc_closed, hc_dead;
static uint32_t hc_is_in, hc_cnr_in;            /* IS and UTRLCNR when this kernel's list went in */
static uint64_t hc_requests, hc_errors, hc_bytes, hc_wait_us, hc_refused, hc_most_in_flight, hc_proofs;
static uint64_t hc_write_requests, hc_write_errors, hc_write_bytes;
static uint64_t hc_switch_in_count, hc_switch_out_count;
static uint32_t hc_in_flight;
static uint64_t hc_interrupts;
static uint64_t hc_async_completions;
static uint64_t hc_sleeps;
/* where the time goes: doorbell reads while waiting, waits for a free slot, taking hc_lock, how many in flight */
static uint64_t hc_polls, hc_slot_waits, hc_slot_wait_ticks, hc_lock_ticks, hc_flight_hist[6];

static LCK_GRP_DECLARE(hc_lck_grp, "annibale-ufshc");
static LCK_MTX_DECLARE(hc_lock, &hc_lck_grp);

SYSCTL_DECL(_kern_annibale);
SYSCTL_QUAD(_kern_annibale, OID_AUTO, ufs_native_requests, CTLFLAG_RD | CTLFLAG_LOCKED, &hc_requests,
    "reads this kernel's own UFS driver has had answered");
SYSCTL_QUAD(_kern_annibale, OID_AUTO, ufs_native_errors, CTLFLAG_RD | CTLFLAG_LOCKED, &hc_errors,
    "reads of this kernel's own UFS driver that failed");
SYSCTL_QUAD(_kern_annibale, OID_AUTO, ufs_native_bytes, CTLFLAG_RD | CTLFLAG_LOCKED, &hc_bytes,
    "bytes this kernel's own UFS driver has read");
SYSCTL_QUAD(_kern_annibale, OID_AUTO, ufs_native_wait_us, CTLFLAG_RD | CTLFLAG_LOCKED, &hc_wait_us,
    "microseconds spent waiting for the controller, summed over the reads");
SYSCTL_QUAD(_kern_annibale, OID_AUTO, ufs_native_refused, CTLFLAG_RD | CTLFLAG_LOCKED, &hc_refused,
    "commands the whitelist refused (there should never be one)");
SYSCTL_QUAD(_kern_annibale, OID_AUTO, ufs_native_most_in_flight, CTLFLAG_RD | CTLFLAG_LOCKED, &hc_most_in_flight,
    "the most reads this kernel's own UFS driver has had in flight at once");
SYSCTL_QUAD(_kern_annibale, OID_AUTO, ufs_native_writes, CTLFLAG_RD | CTLFLAG_LOCKED, &hc_write_requests,
    "writes this kernel's own UFS driver has had answered");
SYSCTL_QUAD(_kern_annibale, OID_AUTO, ufs_native_write_errors, CTLFLAG_RD | CTLFLAG_LOCKED, &hc_write_errors,
    "writes of this kernel's own UFS driver that failed");
SYSCTL_QUAD(_kern_annibale, OID_AUTO, ufs_native_write_bytes, CTLFLAG_RD | CTLFLAG_LOCKED, &hc_write_bytes,
    "bytes this kernel's own UFS driver has written");
SYSCTL_QUAD(_kern_annibale, OID_AUTO, ufs_native_interrupts, CTLFLAG_RD | CTLFLAG_LOCKED, &hc_interrupts,
    "hardware interrupts handled by UFS driver");
SYSCTL_QUAD(_kern_annibale, OID_AUTO, ufs_native_async_completions, CTLFLAG_RD | CTLFLAG_LOCKED, &hc_async_completions,
    "asynchronous requests completed by UFS driver");
SYSCTL_QUAD(_kern_annibale, OID_AUTO, ufs_native_sleeps, CTLFLAG_RD | CTLFLAG_LOCKED, &hc_sleeps,
    "times threads slept waiting for synchronous UFS completion");
SYSCTL_INT(_kern_annibale, OID_AUTO, ufs_native_spin, CTLFLAG_RW | CTLFLAG_LOCKED, &hc_spin_us, 0,
    "spin time in microseconds before sleeping");

/*
 * What this file says goes to the kernel's log, and the last lines are kept: the start of a long
 * run's log does not come back to the loader (the buffer wraps), so they are said again at the
 * end, into the loader's log directly (annibale_ufs_quiesce; printf is not for that moment).
 */
extern void loader_log_putc(char c);
extern void loader_log_line(const char *line);
#define KEPT_LINES          64
static char hc_kept[KEPT_LINES][208];
static uint32_t hc_kept_count;

static void
hc_say(const char *format, ...) __printflike(1, 2);
static void
hc_say(const char *format, ...)
{
	char line[208];
	va_list list;

	va_start(list, format);
	vsnprintf(line, sizeof(line), format, list);
	va_end(list);
	printf("%s", line);
	strlcpy(hc_kept[hc_kept_count++ % KEPT_LINES], line, sizeof(hc_kept[0]));
}

/* the same, at the end: into the loader's log only */
static void
hc_say_late(const char *format, ...) __printflike(1, 2);
static void
hc_say_late(const char *format, ...)
{
	char line[208];
	va_list list;

	va_start(list, format);
	vsnprintf(line, sizeof(line), format, list);
	va_end(list);
	loader_log_line(line);
}

static inline uint32_t
hc_read(uint32_t reg)
{
	return *(volatile uint32_t *)(hc + reg);
}

static inline void
hc_write(uint32_t reg, uint32_t value)
{
	__asm__ volatile ("dsb sy" ::: "memory");
	*(volatile uint32_t *)(hc + reg) = value;
	__asm__ volatile ("dsb sy" ::: "memory");
}

static uint64_t
hc_us_since(uint64_t start)
{
	uint64_t ns;

	absolutetime_to_nanoseconds(mach_absolute_time() - start, &ns);
	return ns / 1000;
}

/* Nothing more is sent from here on; whoever waits for a slot is told. */
static void
hc_off(void)
{
	hc_dead = true;
	lck_mtx_lock(&hc_lock);
	wakeup(&hc_free);
	lck_mtx_unlock(&hc_lock);
}

static inline void
ufshc_dcache_sg_poc(uint64_t pa, uint32_t len, bool clean_only)
{
	if (len == 0 || !pmap_valid_address(pa)) {
		return;
	}
	uint64_t cur_pa = pa;
	uint32_t remaining = len;
	while (remaining > 0) {
		uint32_t page_offset = (uint32_t)(cur_pa & PAGE_MASK);
		uint32_t cur_len = PAGE_SIZE - page_offset;
		if (cur_len > remaining) {
			cur_len = remaining;
		}
		if (pmap_valid_address(cur_pa)) {
			vm_offset_t kva = phystokv(cur_pa);
			if (clean_only) {
				CleanPoC_DcacheRegion(kva, (size_t)cur_len);
			} else {
				FlushPoC_DcacheRegion(kva, (size_t)cur_len);
			}
		}
		cur_pa += cur_len;
		remaining -= cur_len;
	}
}

#include "annibale_ufshc_power.inc"

static struct hc_slot *
hc_take(bool wait)
{
	struct hc_slot *s = NULL;
	uint64_t t0 = mach_absolute_time();

	lck_mtx_lock(&hc_lock);
	hc_lock_ticks += mach_absolute_time() - t0;
	while (os_atomic_load(&hc_free, acquire) == 0 && wait && !hc_dead && hc_in) {
		uint64_t w0 = mach_absolute_time();

		hc_slot_waits++;
		msleep(&hc_free, &hc_lock, PRIBIO, "ufshc", NULL);
		hc_slot_wait_ticks += mach_absolute_time() - w0;
	}
	uint32_t cur = os_atomic_load(&hc_free, acquire);
	if (cur != 0 && hc_in && !hc_dead) {
		uint32_t i = (uint32_t)__builtin_ctz(cur);

		os_atomic_andnot(&hc_free, (1u << i), relaxed);
		s = &hc_slots[i];
		s->done = false;
		s->is_async = false;
		s->bp = NULL;
		uint32_t f = os_atomic_inc_orig(&hc_in_flight, relaxed) + 1;
		if (f > hc_most_in_flight) {
			hc_most_in_flight = f;
		}
		hc_flight_hist[f <= 1 ? 0 : f <= 2 ? 1 : f <= 4 ? 2 : f <= 8 ? 3 : f <= 16 ? 4 : 5]++;
	}
	lck_mtx_unlock(&hc_lock);
	if (s != NULL) {
		ufshc_power_busy();
	}
	return s;
}

/* The caller holds hc_lock, as does the callout when it checks the idle deadline. */
static void
hc_give(struct hc_slot *s)
{
	uint32_t slot = (uint32_t)(s - hc_slots);
	os_atomic_or(&hc_free, (1u << slot), release);
	if (os_atomic_dec_orig(&hc_in_flight, relaxed) == 1) {
		clock_interval_to_deadline(UFS_GATING_DELAY_MS, NSEC_PER_MSEC, &ufs_bw_idle_deadline);
		if (ufs_bw_idle_call != NULL) {
			thread_call_enter_delayed(ufs_bw_idle_call, ufs_bw_idle_deadline);
		}
	}
	wakeup(&hc_free);
}

#include "annibale_ufshc_rw.inc"
#include "annibale_ufshc_rpmb.inc"
#include "annibale_ufshc_intr.inc"
#include "annibale_ufshc_uic.inc"

static int
hc_probe_auto_hibern8(uint8_t lun, uint8_t *readback, bool wake_by_read)
{
	uint32_t entered = hc_read(UFSHC_QCOM_HW_H8_ENTER), exited = hc_read(UFSHC_QCOM_HW_H8_EXIT);
	uint32_t transitions = UFSHC_IS_UHES | UFSHC_IS_UHXS;

	if (!hc_owns_list() || hc_read(UFSHC_UTRLDBR) != 0 || hc_read(UFSHC_UTMRLDBR) != 0 ||
	    (hc_read(UFSHC_IS) & IS_FATAL)) {
		return EBUSY;
	}
	hc_write(UFSHC_IS, transitions);
	if (hc_read(UFSHC_IS) & transitions) {
		return EIO;
	}
	hc_write(UFSHC_AHIT, AHIT_5_MS);
	bool configured = hc_read(UFSHC_AHIT) == AHIT_5_MS;
	uint64_t started = mach_absolute_time();
	while (configured && hc_read(UFSHC_QCOM_HW_H8_ENTER) == entered &&
	    !(hc_read(UFSHC_IS) & (IS_FATAL | transitions)) && hc_us_since(started) < AHIT_PROBE_US) {
		IOSleep(1);
	}
	int read_error = 0;
	if (wake_by_read) {
		bool asleep = configured && hc_read(UFSHC_QCOM_HW_H8_ENTER) - entered == 1 &&
		    hc_read(UFSHC_QCOM_HW_H8_EXIT) == exited && !(hc_read(UFSHC_IS) & (IS_FATAL | transitions));
		if (asleep) {
			/* Keep ordinary I/O and hand-back blocked while this single read waits. */
			lck_mtx_unlock(&hc_lock);
			read_error = hc_read_blocks(lun, BLOCK, readback, BLOCK, true);
			lck_mtx_lock(&hc_lock);
		} else {
			read_error = EIO;
		}
		hc_say("ufs: native: Auto-Hibern8 read: attempted=%u error=%d\n", asleep, read_error);
	}
	hc_write(UFSHC_AHIT, 0);
	uint32_t ahit = hc_read(UFSHC_AHIT), status = hc_read(UFSHC_IS);
	uint32_t enter_delta = hc_read(UFSHC_QCOM_HW_H8_ENTER) - entered;
	uint32_t exit_delta = hc_read(UFSHC_QCOM_HW_H8_EXIT) - exited;
	hc_say("ufs: native: Auto-Hibern8: configured=%u ahit=%#x is=%#x hw_enter_delta=%u hw_exit_delta=%u\n",
	    configured, ahit, status, enter_delta, exit_delta);
	bool counts_ok = wake_by_read ? exit_delta == 1 && (enter_delta == 1 || enter_delta == 2) :
	    enter_delta == 1 && exit_delta <= 1;
	return configured && ahit == 0 && !(status & (IS_FATAL | transitions)) && counts_ok ? read_error : EIO;
}

/* During initial LUN discovery, after TEST UNIT READY and before GPT verification. */
bool
ufshc_check_link(uint8_t lun, const uint8_t *expected, uint8_t *readback)
{
	if (hc_link_probe == 0 || hc_link_probe > 5) {
		return true;
	}
	lck_mtx_lock(&hc_lock);
	if (!hc_can_ring(0) || !(hc_read(UFSHC_CAP) & CAP_AH8) ||
	    (hc_read(UFSHC_QCOM_HW_VERSION) >> 28) != 6 || hc_read(UFSHC_AHIT) != 0) {
		lck_mtx_unlock(&hc_lock);
		hc_say("ufs: native: link probe preconditions unmet\n");
		return !hc_link_held;
	}
	uint32_t result = UINT32_MAX, state = UINT32_MAX;
	int error = hc_uic_command(UIC_DME_GET, &result, &state, false);
	hc_say("ufs: native: DME_GET MPHY_TX_FSM_STATE lane 0: error=%d result=%#x state=%#x\n",
	    error, result, state);
	if (error == 0 && hc_link_probe == 1 && state != MPHY_TX_FSM_HIBERN8) {
		hc_link_held = false;
	}
	if (error != 0 || hc_link_probe == 1 || state == MPHY_TX_FSM_HIBERN8) {
		lck_mtx_unlock(&hc_lock);
		return !hc_link_held;
	}
	uint32_t entered = hc_read(UFSHC_QCOM_SW_H8_ENTER), exited = hc_read(UFSHC_QCOM_SW_H8_EXIT);
	uint32_t before = state;
	bool wake_by_read = hc_link_probe >= 4;
	if (hc_link_probe == 2) {
		error = hc_uic_command(UIC_HIBERN8_ENTER, &result, &state, false);
		hc_say("ufs: native: Hibern8 enter: error=%d result=%#x upmcrs=%#x\n", error, result, state);
	} else {
		error = hc_probe_auto_hibern8(lun, readback, wake_by_read);
		if (error == 0) {
			error = hc_uic_command(UIC_DME_GET, &result, &state, false);
			hc_say("ufs: native: Auto-Hibern8 after disabling AHIT: error=%d result=%#x state=%#x\n",
			    error, result, state);
		}
	}
	if (error == 0 && (hc_link_probe == 2 || state == MPHY_TX_FSM_HIBERN8)) {
		error = hc_uic_command(UIC_HIBERN8_EXIT, &result, &state, false);
		hc_say("ufs: native: Hibern8 exit: error=%d result=%#x upmcrs=%#x\n", error, result, state);
	}
	if (error == 0) {
		error = hc_uic_command(UIC_DME_GET, &result, &state, false);
		hc_say("ufs: native: Hibern8 final link: error=%d result=%#x state=%#x sw_enter_delta=%u sw_exit_delta=%u\n",
		    error, result, state, hc_read(UFSHC_QCOM_SW_H8_ENTER) - entered, hc_read(UFSHC_QCOM_SW_H8_EXIT) - exited);
		if (error == 0 && state == before && !wake_by_read) {
			hc_link_held = false;
		}
	}
	if (wake_by_read) {
		bool match = error == 0 && state == before && memcmp(expected, readback, BLOCK) == 0;
		hc_say("ufs: native: Hibern8 GPT read-back: LUN %u error=%d match=%u\n", lun, error, match);
		if (match && hc_link_probe == 5 && state == MPHY_TX_FSM_ACTIVE && !hc_leave &&
		    hc_uic_list_ready(false)) {
			hc_auto_h8_active = true;
			hc_write(UFSHC_AHIT, hc_runtime_ahit);
			match = hc_read(UFSHC_AHIT) == hc_runtime_ahit;
			hc_say("ufs: native: Auto-Hibern8 runtime: enabled=%u\n", match);
		}
		hc_link_held = !match;
	}
	lck_mtx_unlock(&hc_lock);
	if (hc_link_held || wake_by_read) {
		return !hc_link_held;
	}
	error = ufshc_read(lun, BLOCK, readback, BLOCK);
	bool match = error == 0 && memcmp(expected, readback, BLOCK) == 0;
	hc_link_held = !match;
	hc_say("ufs: native: Hibern8 GPT read-back: LUN %u error=%d match=%u\n", lun, error, match);
	return match;
}

static int
ufshc_bandwidth_sysctl(__unused struct sysctl_oid *oidp, __unused void *arg1,
    __unused int arg2, struct sysctl_req *req)
{
	char text[128];
	int length = ufshc_power_report(text, sizeof(text));

	return SYSCTL_OUT(req, text, MIN((size_t)length + 1, sizeof(text)));
}

SYSCTL_PROC(_kern_annibale, OID_AUTO, ufs_native_bandwidth, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED,
    NULL, 0, ufshc_bandwidth_sysctl, "A", "Native UFS peak bandwidth request state and elapsed time");

static int
ufshc_hibern8_sysctl(__unused struct sysctl_oid *oidp, __unused void *arg1,
    __unused int arg2, struct sysctl_req *req)
{
	uint32_t cap, version, ahit, cfg, hw_enter, hw_exit, sw_enter, sw_exit;
	uint32_t axi = UINT32_MAX, unipro = UINT32_MAX, ice = UINT32_MAX, aux = UINT32_MAX;
	char text[256];

	lck_mtx_lock(&hc_lock);
	if (!hc_usable || !hc_in || hc_dead || hc_closed || *hc_loader.take_back != 0) {
		lck_mtx_unlock(&hc_lock);
		return ENXIO;
	}
	cap = hc_read(UFSHC_CAP);
	version = hc_read(UFSHC_QCOM_HW_VERSION);
	if (!(cap & CAP_AH8) || (version >> 28) != 6) {
		lck_mtx_unlock(&hc_lock);
		return ENOTSUP;
	}
	ahit = hc_read(UFSHC_AHIT);
	cfg = hc_read(UFSHC_QCOM_AH8_CFG);
	hw_enter = hc_read(UFSHC_QCOM_HW_H8_ENTER);
	hw_exit = hc_read(UFSHC_QCOM_HW_H8_EXIT);
	sw_enter = hc_read(UFSHC_QCOM_SW_H8_ENTER);
	sw_exit = hc_read(UFSHC_QCOM_SW_H8_EXIT);
	if (ufs_gcc_page != 0) {
		axi = *ufs_gcc_register(ufs_gcc_page, UFS_CBCR_AXI);
		unipro = *ufs_gcc_register(ufs_gcc_page, UFS_CBCR_UNIPRO);
		ice = *ufs_gcc_register(ufs_gcc_page, UFS_CBCR_ICE);
		aux = *ufs_gcc_register(ufs_gcc_page, UFS_CBCR_AUX);
	}
	lck_mtx_unlock(&hc_lock);
	int length = snprintf(text, sizeof(text),
	    "hw_version=%#x ahit=%#x ah8_cfg=%#x hw_enter=%u hw_exit=%u sw_enter=%u sw_exit=%u axi=%#x unipro=%#x ice=%#x aux=%#x",
	    version, ahit, cfg, hw_enter, hw_exit, sw_enter, sw_exit, axi, unipro, ice, aux);
	return SYSCTL_OUT(req, text, MIN((size_t)length + 1, sizeof(text)));
}

SYSCTL_PROC(_kern_annibale, OID_AUTO, ufs_native_hibern8, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED,
    NULL, 0, ufshc_hibern8_sysctl, "A", "Native Qualcomm UFS Hibern8 controls and transition counts");

/* ---- the proof, and the switches ---- */

/* UEFI's slot 0 holds a read (what the controller would run were it to take no notice of this list) */
static const char *
hc_uefi_slot0(uint8_t *upiu, uint32_t *dw0)
{
	uint64_t ucd = (uint64_t)hc_uefi_list[5] << 32 | hc_uefi_list[4];
	volatile const uint8_t *u;

	*dw0 = hc_uefi_list[0];
	if (ucd < hc_uefi_map_pa || ucd + 32 > hc_uefi_map_pa + hc_uefi_map_size) {
		return "UEFI's command descriptor is not where it was";
	}
	u = (volatile const uint8_t *)(hc_uefi_map_va + (ucd - hc_uefi_map_pa));
	for (int i = 0; i < 32; i++) {
		upiu[i] = u[i];
	}
	return hc_refusal(upiu, *dw0, 0xff, true) == NULL ? NULL : "UEFI's slot 0 does not hold a read";
}

/* This kernel's slot 0: TEST UNIT READY rung, and its status must come back in this list */
static int
hc_prove(void)
{
	struct hc_slot *s = &hc_slots[SLOT_PROOF];
	struct hc_cmd c;
	uint32_t ocs;
	int e;

	hc_make_tur(&c, (uint8_t)__builtin_ctz(hc_lun_mask), SLOT_PROOF);
	e = hc_place(s, &c, 0);
	if (e == 0) {
		e = hc_ring(s);
	}
	if (e == 0) {
		e = hc_complete(s, "the proof's TEST UNIT READY", true);
	}
	ocs = s->utrd[2] & 0xff;
	hc_proofs++;
	if (e != 0 || ocs != OCS_SUCCESS) {
		hc_say("ufs: native: proof FAILED (%d): this list's slot 0 has OCS %x after its doorbell -- the controller "
		    "did not run it from this list\n", e, ocs);
		return e != 0 ? e : EIO;
	}
	hc_say("ufs: native: proof: TEST UNIT READY in this list's slot 0 came back here (OCS 0, response %02x, status %02x)\n",
	    ((volatile const uint8_t *)s->ucd)[UCD_RESPONSE + 6], ((volatile const uint8_t *)s->ucd)[UCD_RESPONSE + 7]);
	return 0;
}

struct hc_put_back_result {
	uint32_t db_before, db_after_clear, lo, hi, rsr, db, tm_db, is, cnr, cnr_ours;
	bool cleared, ok, h8_restored;
};

/*
 * UEFI's list back into the controller: what is in flight waited for (1 s), cleared if it does
 * not finish (every slot of this list is this kernel's), the list stopped, UEFI's address
 * written, the list started, read back. Interrupts off, no locks, no printing (the quiesce).
 */
static void
hc_put_back(struct hc_put_back_result *r)
{
	uint64_t t;
	uint32_t lo = hc_read(UFSHC_UTRLBA), hi = hc_read(UFSHC_UTRLBAU);
	bool ours = lo == hc_list_lo && hi == hc_list_hi;
	bool restarted = false;

	bzero(r, sizeof(*r));
	if (hc_link_held || (!ours && (lo != hc_loader.uefi_lo || hi != hc_loader.uefi_hi))) {
		goto snapshot;
	}
	for (t = mach_absolute_time(); (r->db_before = hc_read(UFSHC_UTRLDBR)) != 0 && hc_us_since(t) < 1000000;) {
		__builtin_arm_yield();
	}
	if (r->db_before != 0 && !hc_auto_h8_active && ours &&
	    hc_read(UFSHC_UTRLBA) == lo && hc_read(UFSHC_UTRLBAU) == hi) {
		r->cleared = true;
		hc_write(UFSHC_UTRLCLR, 0);
		for (t = mach_absolute_time(); (r->db_after_clear = hc_read(UFSHC_UTRLDBR)) != 0 && hc_us_since(t) < 1000000;) {
			__builtin_arm_yield();
		}
	}
	if (hc_read(UFSHC_UTRLBA) != lo || hc_read(UFSHC_UTRLBAU) != hi ||
	    hc_read(UFSHC_UTRLDBR) != 0 || hc_read(UFSHC_UTMRLDBR) != 0) {
		goto snapshot;
	}
	if (hc_auto_h8_active) {
		if (!ours || !hc_end_auto_hibern8()) {
			hc_link_held = true;
			goto snapshot;
		}
		r->h8_restored = true;
	}
	hc_write(UFSHC_UTRLRSR, 0);
	for (t = mach_absolute_time(); (hc_read(UFSHC_UTRLRSR) & 1) && hc_us_since(t) < 5000;) {
		__builtin_arm_yield();
	}
	if ((hc_read(UFSHC_UTRLRSR) & 1) ||
	    hc_read(UFSHC_UTRLBA) != lo || hc_read(UFSHC_UTRLBAU) != hi ||
	    hc_read(UFSHC_UTRLDBR) != 0 || hc_read(UFSHC_UTMRLDBR) != 0) {
		goto snapshot;
	}
	if (ours) {
		r->cnr_ours = hc_read(UFSHC_UTRLCNR) & ~hc_cnr_in;
		if (r->cnr_ours != 0) {
			hc_write(UFSHC_UTRLCNR, r->cnr_ours);
		}
		if (hc_read(UFSHC_UTRLCNR) & ~hc_cnr_in) {
			goto snapshot;
		}
		hc_write(UFSHC_UTRLBA, hc_loader.uefi_lo);
		hc_write(UFSHC_UTRLBAU, hc_loader.uefi_hi);
	}
	/* Hand controller back to UEFI in its original polled state (IE=0, SPI masked). */
	ufshc_intr_disarm();
	hc_write(UFSHC_UTRLRSR, 1);
	restarted = true;
snapshot:
	r->lo = hc_read(UFSHC_UTRLBA);
	r->hi = hc_read(UFSHC_UTRLBAU);
	r->rsr = hc_read(UFSHC_UTRLRSR);
	r->db = hc_read(UFSHC_UTRLDBR);
	r->tm_db = hc_read(UFSHC_UTMRLDBR);
	r->is = hc_read(UFSHC_IS);
	r->cnr = hc_read(UFSHC_UTRLCNR);
	r->ok = restarted && r->lo == hc_loader.uefi_lo && r->hi == hc_loader.uefi_hi &&
	    (r->rsr & 1) && r->db == 0 && r->tm_db == 0;
	if (r->ok) {
		*hc_loader.list_in = 0;
		(*hc_loader.switched_out)++;
		hc_switch_out_count++;
	}
}

static void
hc_put_back_print(const char *why, const struct hc_put_back_result *r, bool late)
{
	void (*say)(const char *, ...) = late ? hc_say_late : hc_say;

	if (r->cleared) {
		say("ufs: native: %s: doorbell %08x did not clear in 1 s: this kernel's slots cleared (UTRLCLR), doorbell "
		    "then %08x\n", why, r->db_before, r->db_after_clear);
	}
	if (r->h8_restored) {
		say("ufs: native: %s: Auto-Hibern8 disabled; TX lane 0 active\n", why);
	} else if (hc_auto_h8_active) {
		say("ufs: native: %s: Auto-Hibern8 hand-back not verified; storage held until reset\n", why);
	}
	say("ufs: native: %s: transfer list %s UEFI's %08x:%08x (run %u, doorbell %08x, task doorbell %08x; IS %08x, at the switch %08x; "
	    "completion %08x after clearing this kernel's %08x, at the switch %08x%s)\n", why, r->ok ? "back to" :
	    "NOT BACK TO", r->hi, r->lo, r->rsr, r->db, r->tm_db, r->is, hc_is_in, r->cnr, r->cnr_ours, hc_cnr_in,
	    r->cnr == hc_cnr_in ? ", as it was" : ", NOT AS IT WAS");
}

/*
 * This kernel's list into the controller (the caller holds the loader's mailbox: nothing is asked
 * of UEFI meanwhile). prove: then slot 0's TEST UNIT READY, before anything is read.
 */
int
ufshc_switch_in(bool prove)
{
	uint32_t lo, hi, db, rsr, hcs, uefi_dw0 = 0;
	uint8_t uefi_upiu[32] = { 0 };
	const char *no = NULL;
	struct hc_put_back_result undo;
	boolean_t istate;
	bool undone = false;

	if (!hc_usable || hc_dead || hc_closed) {
		return ENXIO;
	}
	lck_mtx_lock(&hc_lock);
	if (hc_in) {
		lck_mtx_unlock(&hc_lock);
		return 0;
	}
	istate = ml_set_interrupts_enabled(FALSE);
	if (*hc_loader.take_back != 0) {
		no = "the loader has taken the controller back";
	} else {
		no = hc_uefi_slot0(uefi_upiu, &uefi_dw0);
	}
	lo = hc_read(UFSHC_UTRLBA);
	hi = hc_read(UFSHC_UTRLBAU);
	db = hc_read(UFSHC_UTRLDBR);
	rsr = hc_read(UFSHC_UTRLRSR);
	hcs = hc_read(UFSHC_HCS);
	if (no == NULL) {
		if (lo != hc_loader.uefi_lo || hi != hc_loader.uefi_hi) {
			no = "the controller's list is not UEFI's";
		} else if (db != 0) {
			no = "a request in flight";
		} else if (hc_read(UFSHC_UTMRLDBR) != 0) {
			no = "a task management request in flight";
		} else if ((rsr & 1) == 0 || (hcs & HCS_UTRLRDY) == 0) {
			no = "the list is not running, or not ready";
		}
	}
	if (no == NULL) {
		uint64_t t;

		hc_is_in = hc_read(UFSHC_IS);
		hc_cnr_in = hc_read(UFSHC_UTRLCNR);
		hc_write(UFSHC_UTRLRSR, 0);
		for (t = mach_absolute_time(); (hc_read(UFSHC_UTRLRSR) & 1) && hc_us_since(t) < 5000;) {
			__builtin_arm_yield();
		}
		if (hc_read(UFSHC_UTRLRSR) & 1) {
			no = "the list did not stop";
			hc_write(UFSHC_UTRLRSR, 1);     /* (UEFI's list, running, as it was) */
		} else {
			hc_write(UFSHC_UTRLBA, hc_list_lo);
			hc_write(UFSHC_UTRLBAU, hc_list_hi);
			hc_write(UFSHC_UTRLRSR, 1);
			lo = hc_read(UFSHC_UTRLBA);
			hi = hc_read(UFSHC_UTRLBAU);
			rsr = hc_read(UFSHC_UTRLRSR);
			if (lo != hc_list_lo || hi != hc_list_hi || (rsr & 1) == 0) {
				no = "the controller did not take this list";
				hc_put_back(&undo);
				undone = true;
			} else {
				hc_in = true;
				*hc_loader.cnr_at_switch = hc_cnr_in;
				*hc_loader.list_in = 1;
				(*hc_loader.switched_in)++;
				hc_switch_in_count++;
				ufshc_intr_arm();
			}
		}
	}
	ml_set_interrupts_enabled(istate);
	lck_mtx_unlock(&hc_lock);
	if (undone) {
		hc_put_back_print("undoing", &undo, false);
	}
	if (no != NULL) {
		hc_say("ufs: native: this kernel's list not put in: %s (list %08x:%08x, doorbell %08x, run %08x, HCS %08x; UEFI's "
		    "slot 0 %08x, CDB %02x)\n", no, hi, lo, db, rsr, hcs, uefi_dw0, uefi_upiu[16]);
		return EIO;
	}
	hc_say("ufs: native: transfer list switched from UEFI's %08x:%08x to this kernel's %08x:%08x (doorbell 0, run %u; "
	    "IS %08x, completion %08x; UEFI's slot 0 holds a read: %08x, CDB %02x)\n", hc_loader.uefi_hi,
	    hc_loader.uefi_lo, hi, lo, rsr, hc_is_in, hc_cnr_in, uefi_dw0, uefi_upiu[16]);
	if (prove) {
		int e = hc_prove();

		if (e != 0) {
			ufshc_switch_out("after the failed proof");
			hc_off();
			return e;
		}
	}
	return 0;
}

/* UEFI's list back (the caller holds the loader's mailbox) */
int
ufshc_switch_out(const char *why)
{
	struct hc_put_back_result r;
	uint64_t started;
	boolean_t istate;

	lck_mtx_lock(&hc_lock);
	if (hc_link_held) {
		lck_mtx_unlock(&hc_lock);
		return EBUSY;
	}
	if (!hc_in) {
		lck_mtx_unlock(&hc_lock);
		return 0;
	}
	hc_in = false;                          /* nothing more is rung */
	wakeup(&hc_free);
	lck_mtx_unlock(&hc_lock);
	/* what is in flight finishes (whoever waits for it sees it done) */
	for (started = mach_absolute_time(); hc_read(UFSHC_UTRLDBR) != 0 && hc_us_since(started) < 2000000;) {
		IOSleep(1);
	}
	lck_mtx_lock(&hc_lock);
	istate = ml_set_interrupts_enabled(FALSE);
	hc_put_back(&r);
	ml_set_interrupts_enabled(istate);
	lck_mtx_unlock(&hc_lock);
	hc_put_back_print(why, &r, false);
	if (!r.ok) {
		hc_off();
		return EIO;
	}
	return 0;
}

bool
ufshc_list_in(void)
{
	return hc_in;
}

bool
ufshc_available(void)
{
	return hc_usable && !hc_dead && !hc_closed;
}

void
ufshc_set_luns(uint32_t mask)
{
	hc_lun_mask = mask & 0xff;
}

static void
hc_report(const char *when, bool late)
{
	(late ? hc_say_late : hc_say)("ufs: native: %s: %llu reads, %llu errors, %llu bytes, %llu ms waiting (summed over reads), at most %llu "
	    "in flight, %llu refused, list in %llu times and out %llu times, %llu proofs%s\n", when, hc_requests, hc_errors,
	    hc_bytes, hc_wait_us / 1000, hc_most_in_flight, hc_refused, hc_switch_in_count, hc_switch_out_count, hc_proofs,
	    hc_dead ? "; THE PATH IS OFF" : "");
	{
		uint64_t wait_ns, lock_ns;

		absolutetime_to_nanoseconds(hc_slot_wait_ticks, &wait_ns);
		absolutetime_to_nanoseconds(hc_lock_ticks, &lock_ns);
		(late ? hc_say_late : hc_say)("ufs: native: %s: %llu doorbell reads while waiting (%llu a read), %llu waits for a "
		    "free slot (%llu ms), %llu ms taking the slots' lock; reads put in with 1 in flight %llu, 2 %llu, 3-4 %llu, "
		    "5-8 %llu, 9-16 %llu, more %llu\n", when, hc_polls, hc_requests ? hc_polls / hc_requests : 0, hc_slot_waits,
		    wait_ns / 1000000, lock_ns / 1000000, hc_flight_hist[0], hc_flight_hist[1], hc_flight_hist[2],
		    hc_flight_hist[3], hc_flight_hist[4], hc_flight_hist[5]);
		(late ? hc_say_late : hc_say)("ufs: native: %s: waiters spin %u us, then sleep: %llu slept; interrupts %llu, "
		    "async completions %llu\n", when, hc_spin_us, hc_sleeps, hc_interrupts, hc_async_completions);
	}
}

void
ufshc_report(const char *when)
{
	if (hc_usable) {
		hc_report(when, false);
	}
}

/* ---- the probe ---- */

/*
 * What the controller looks like as UEFI left it, and whether this kernel may put a list of its
 * own in (only == true: say so and do not use it).
 */
bool
ufshc_probe(const struct ufshc_loader *loader, bool only)
{
	uint32_t cap, ver, hcs, hce, is, ie, iacr, ahit, base, baseu, db, rsr, cnr, tm_base, tm_baseu, tm_db, tm_rsr;
	uint32_t uefi_dw0 = 0, slots = 31, idle_timer = 0;
	uint8_t uefi_upiu[32] = { 0 };
	uint64_t uefi_pa;
	const char *no = NULL;
	vm_offset_t area;

	if (!hc_whitelist_selftest()) {
		return false;
	}
	hc_loader = *loader;
	PE_parse_boot_argn("ufs_native_buffer", &hc_slot_buffer, sizeof(hc_slot_buffer));
	if (hc_slot_buffer < BLOCK || hc_slot_buffer > (4u << 20) || hc_slot_buffer % BLOCK) {
		hc_slot_buffer = SLOT_BUFFER_DEFAULT;
	}
	PE_parse_boot_argn("ufs_native_slots", &slots, sizeof(slots));
	if (slots < 1 || slots > SLOTS - 2) {
		slots = SLOTS - 2;              /* and slot slots + 1 for ufshc_write_polled */
	}
	PE_parse_boot_argn("ufs_native_leave", &hc_leave, sizeof(hc_leave));
	PE_parse_boot_argn("ufs_native_hang", &hc_hang_after, sizeof(hc_hang_after));
	PE_parse_boot_argn("ufs_native_link_probe", &hc_link_probe, sizeof(hc_link_probe));
	uint32_t auto_hibern8 = 0;
	if (hc_link_probe == 0 && hc_leave == 0 &&
	    PE_parse_boot_argn("ufs_native_auto_hibern8", &auto_hibern8, sizeof(auto_hibern8)) &&
	    (auto_hibern8 == 1 || auto_hibern8 == 2)) {
		hc_runtime_ahit = auto_hibern8 == 2 ? AHIT_MS(50u) : AHIT_5_MS;
		hc_link_probe = 5; /* Reuse the boot read and link recovery checks before enabling AHIT. */
	}
	if (loader->hc_pa != UFSHC_PHYS || loader->area_pa == 0 || loader->slots != SLOTS || (loader->area_pa & 0x3ff) ||
	    loader->ucd_size < 2048 || loader->ucd_size < UCD_PRDT + 16 * (hc_slot_buffer / PRD_MAX + 1) || (loader->ucd_offset & 0x7f) ||
	    (loader->ucd_size & 0x7f) || loader->ucd_offset < SLOTS * 32 ||
	    loader->area_size < loader->ucd_offset + SLOTS * loader->ucd_size) {
		hc_say("ufs: native: not used: the loader offers no area for a list (or not one as expected: controller %llx, "
		    "area %llx of %u, command descriptors at %u of %u)\n", loader->hc_pa, loader->area_pa, loader->area_size,
		    loader->ucd_offset, loader->ucd_size);
		return false;
	}
	if (pmap_valid_address(loader->area_pa) || pmap_valid_address(loader->area_pa + loader->area_size - 1)) {
		hc_say("ufs: native: not used: the loader's area %llx is memory this kernel manages\n", loader->area_pa);
		return false;
	}
	hc = ml_io_map(UFSHC_PHYS, UFSHC_SIZE);
	cap = hc_read(UFSHC_CAP);
	ver = hc_read(UFSHC_VER);
	hcs = hc_read(UFSHC_HCS);
	hce = hc_read(UFSHC_HCE);
	is = hc_read(UFSHC_IS);
	ie = hc_read(UFSHC_IE);
	iacr = hc_read(UFSHC_UTRIACR);
	ahit = hc_read(UFSHC_AHIT);
	base = hc_read(UFSHC_UTRLBA);
	baseu = hc_read(UFSHC_UTRLBAU);
	db = hc_read(UFSHC_UTRLDBR);
	rsr = hc_read(UFSHC_UTRLRSR);
	cnr = hc_read(UFSHC_UTRLCNR);
	tm_base = hc_read(UFSHC_UTMRLBA);
	tm_baseu = hc_read(UFSHC_UTMRLBAU);
	tm_db = hc_read(UFSHC_UTMRLDBR);
	tm_rsr = hc_read(UFSHC_UTMRLRSR);
	hc_say("ufs: native: controller at %llx: CAP %08x (%u slots, 64-bit %s), VER %08x, HCDDID %08x, HCPMID %08x\n",
	    UFSHC_PHYS, cap, CAP_NUTRS(cap), (cap & CAP_64AS) ? "yes" : "no", ver, hc_read(UFSHC_HCDDID),
	    hc_read(UFSHC_HCPMID));
	hc_say("ufs: native: HCE %08x, HCS %08x, IS %08x, IE %08x, UTRIACR %08x, AHIT %08x\n", hce, hcs, is, ie, iacr, ahit);
	hc_say("ufs: native: transfer list %08x:%08x (the loader's note of UEFI's: %08x:%08x), doorbell %08x, run %08x, "
	    "completion %08x; task management list %08x:%08x, doorbell %08x, run %08x\n", baseu, base, loader->uefi_hi,
	    loader->uefi_lo, db, rsr, cnr, tm_baseu, tm_base, tm_db, tm_rsr);
	uefi_pa = (uint64_t)baseu << 32 | base;

	if ((hce & 1) == 0) {
		no = "the controller is not enabled";
	} else if ((hcs & (HCS_DP | HCS_UTRLRDY)) != (HCS_DP | HCS_UTRLRDY)) {
		no = "no device present or the transfer list not ready";
	} else if ((rsr & 1) == 0) {
		no = "the transfer list is not running";
	} else if (ver < 0x200 || ver >= 0x500) {
		no = "a controller version other than 2.x, 3.x or 4.x";
	} else if (CAP_NUTRS(cap) < SLOTS) {
		no = "fewer than 32 slots";
	} else if ((cap & CAP_64AS) == 0) {
		no = "no 64-bit addressing";
	} else if (is & IS_FATAL) {
		no = "an error status";
	} else if (base != loader->uefi_lo || baseu != loader->uefi_hi) {
		no = "the transfer list is not the one the loader noted as UEFI's";
	} else if (db != 0) {
		no = "a request in flight";
	} else if (pmap_valid_address(uefi_pa)) {
		no = "UEFI's transfer list is in memory this kernel manages";
	}
	if (no == NULL) {
		/* UEFI's list and command descriptor (the page they are in), not cached here, only read */
		hc_uefi_map_pa = uefi_pa & ~(uint64_t)PAGE_MASK;
		hc_uefi_map_size = PAGE_SIZE;
		hc_uefi_map_va = ml_io_map_unmappable((vm_offset_t)hc_uefi_map_pa, PAGE_SIZE, VM_WIMG_WCOMB);
		hc_uefi_list = (volatile uint32_t *)(hc_uefi_map_va + (uefi_pa - hc_uefi_map_pa));
		hc_say("ufs: native: UEFI's slot 0: %08x %08x %08x %08x %08x %08x %08x %08x\n", hc_uefi_list[0], hc_uefi_list[1],
		    hc_uefi_list[2], hc_uefi_list[3], hc_uefi_list[4], hc_uefi_list[5], hc_uefi_list[6], hc_uefi_list[7]);
		no = hc_uefi_slot0(uefi_upiu, &uefi_dw0);
		hc_say("ufs: native: UEFI's last command: UPIU %02x %02x %02x %02x, CDB %02x %02x %02x %02x %02x %02x %02x %02x "
		    "%02x %02x\n", uefi_upiu[0], uefi_upiu[1], uefi_upiu[2], uefi_upiu[3], uefi_upiu[16], uefi_upiu[17],
		    uefi_upiu[18], uefi_upiu[19], uefi_upiu[20], uefi_upiu[21], uefi_upiu[22], uefi_upiu[23], uefi_upiu[24],
		    uefi_upiu[25]);
	}
	if (no != NULL) {
		hc_say("ufs: native: not used: %s; the storage is read through the loader\n", no);
		return false;
	}
	if (only) {
		hc_say("ufs: native: as expected; ufs_native=2 asks for no more than this look\n");
		return false;
	}

	/* this kernel's list and command descriptors, in the loader's area; every slot TEST UNIT READY to begin with */
	area = ml_io_map_unmappable((vm_offset_t)(loader->area_pa & ~(uint64_t)PAGE_MASK),
	    (vm_size_t)round_page((loader->area_pa & PAGE_MASK) + loader->area_size), VM_WIMG_WCOMB) +
	    (vm_offset_t)(loader->area_pa & PAGE_MASK);
	hc_list_lo = (uint32_t)loader->area_pa;
	hc_list_hi = (uint32_t)(loader->area_pa >> 32);
	for (uint32_t i = 0; i < SLOTS; i++) {
		struct hc_slot *s = &hc_slots[i];
		struct hc_cmd c;

		s->number = i;
		s->utrd = (volatile uint32_t *)(area + 32 * i);
		s->ucd = (volatile uint32_t *)(area + loader->ucd_offset + i * loader->ucd_size);
		s->ucd_pa = loader->area_pa + loader->ucd_offset + i * loader->ucd_size;
		if (i >= 1 && i <= slots + 1) {
			vm_offset_t data = 0;

			if (kmem_alloc_contig(kernel_map, &data, round_page(hc_slot_buffer), PAGE_MASK, 0, 0,
			    KMA_KOBJECT | KMA_ZERO | KMA_DATA, VM_KERN_MEMORY_IOKIT) != KERN_SUCCESS) {
				hc_say("ufs: native: not used: no memory for the slots' buffers\n");
				return false;
			}
			s->data = (uint8_t *)data;
			s->data_pa = kvtophys(data);
			FlushPoC_DcacheRegion(data, hc_slot_buffer);
		}
		hc_make_tur(&c, 0, (uint8_t)i);
		if (hc_place(s, &c, 0) != 0) {
			hc_say("ufs: native: not used: slot %u would not take its TEST UNIT READY\n", i);
			return false;
		}
	}
	PE_parse_boot_argn("ufs_native_spin", &hc_spin_us, sizeof(hc_spin_us));
	if (hc_spin_us > 5000) {
		hc_spin_us = 5000;
	}
	/* SM8250 ufshc@1d84000 is non-coherent (no dma-coherent in c2q DT); allow ufs_coherent= override. */
	if (annibale_platform_is_c2q()) {
		hc_dma_coherent = false;
	}
	PE_parse_boot_argn("ufs_coherent", &hc_dma_coherent, sizeof(hc_dma_coherent));
	if (PE_parse_boot_argn("ufs_bw_idle_timer", &idle_timer, sizeof(idle_timer)) && idle_timer == 1) {
		ufs_bw_idle_call = thread_call_allocate_with_options(ufshc_power_idle, NULL,
		    THREAD_CALL_PRIORITY_LOW, THREAD_CALL_OPTIONS_ONCE);
	}
	if (!ufshc_intr_init()) {
		hc_say("ufs: native: warning: GICv3 interrupt attachment failed, continuing\n");
	}
	{
		thread_t th;

		if (kernel_thread_start(hc_watchdog, NULL, &th) != KERN_SUCCESS) {
			hc_say("ufs: native: not used: no watchdog thread\n");
			return false;
		}
		thread_deallocate(th);
	}
	hc_nslots = slots;
	hc_free = (uint32_t)(((1ULL << (slots + 1)) - 1) & ~1ULL);       /* slots 1..n */
	hc_polled = slots + 1;
	hc_usable = true;
	ufshc_power_resident();
	hc_say("ufs: native: usable: a list of %u slots at %llx (the loader's), reads in %u of them, %u KB each (the logical units reads may go to are set by annibale_ufs.c)%s\n",
	    SLOTS, loader->area_pa, slots, hc_slot_buffer >> 10, hc_leave ? "; ufs_native_leave=1: the list is left in "
	    "at the end, for the loader to take back" : "");
	return true;
}

/*
 * Before the kernel gives the phone back to the loader (loader_return, the other processors
 * already stopped): nothing more is sent, what is in flight is waited for, UEFI's list put back.
 * No locks (a stopped processor may hold one).
 */
bool
annibale_ufs_quiesce(void)
{
	struct hc_put_back_result r;

	if (hc_kept_count != 0) {
		hc_say_late("ufs: native: what happened in this run, again:\n");
		for (uint32_t i = hc_kept_count > KEPT_LINES ? hc_kept_count - KEPT_LINES : 0; i < hc_kept_count; i++) {
			const char *line = hc_kept[i % KEPT_LINES];

			hc_say_late("> %s%s", line, line[0] != 0 && line[strlen(line) - 1] == '\n' ? "" : "...\n");
		}
	}
	if (!hc_usable) {
		return true;
	}
	hc_closed = true;
	ufshc_intr_quiesce();
	__asm__ volatile ("dsb sy" ::: "memory");
	if (hc_link_held) {
		hc_say_late("ufs: native: UIC command or link unverified; storage held until reset\n");
		return false;
	}
	hc_say_late("ufs: native: at the end: entered with doorbell %08x, %u reads of this kernel's in flight, its list %s\n",
	    hc_read(UFSHC_UTRLDBR), hc_in_flight, hc_in ? "in" : "out");
	if (!hc_auto_h8_active && !hc_in && hc_read(UFSHC_UTRLBA) == hc_loader.uefi_lo &&
	    hc_read(UFSHC_UTRLBAU) == hc_loader.uefi_hi &&
	    (hc_read(UFSHC_UTRLRSR) & 1)) {
		hc_say_late("ufs: native: at the end: UEFI's list is in (doorbell %08x)\n", hc_read(UFSHC_UTRLDBR));
		hc_report("at the end", true);
		return hc_read(UFSHC_UTRLDBR) == 0 && hc_read(UFSHC_UTMRLDBR) == 0;
	}
	hc_in = false;
	if (hc_leave && !hc_auto_h8_active) {
		hc_say_late("ufs: native: at the end: this kernel's list LEFT IN for the loader to take back "
		    "(ufs_native_leave=1; doorbell %08x)\n", hc_read(UFSHC_UTRLDBR));
		hc_report("at the end", true);
		return true;
	}
	hc_put_back(&r);
	hc_put_back_print("at the end", &r, true);
	hc_report("at the end", true);
	return r.ok;
}
