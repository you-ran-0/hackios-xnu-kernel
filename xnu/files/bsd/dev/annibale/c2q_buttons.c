/*
 * Hardware buttons for Samsung Galaxy Note 20 Ultra 5G (SM-N9860 / c2q, SM8250-AB):
 * Power (side button), Volume Up, and Volume Down via SM8250 SPMI PMIC Arbiter v5.
 *
 * Strictly read-only on all PMIC peripherals (only writes arbiter read-command words):
 *   - Arbiter v5 windows (verified from live.dtb /soc/qcom,spmi@c440000 & spmi-pmic-arb.c):
 *       core   = 0x0c440000 (VERSION=0x000, FEATURES=0x004, APID_MAP(n)=0x900 + 4*n, max 512)
 *       cnfg   = 0x0c40a000 (APID_OWNER(n)=0x700 + 4*n)
 *       obsrvr = 0x0e600000 (OBSRV_CH(ee, apid)=0x10000*ee + 0x80*apid, ee=0)
 *   - Power & Volume Down: PM8150@0 power-on@800 (ppid 0x008, Gen2 Primary PON):
 *       REG_RT_STATUS (0x10): bit 0 = KPDPWR_N (Power -> ANNIBALE_BUTTON_LOCK),
 *                             bit 1 = RESIN_N  (Vol Down -> ANNIBALE_BUTTON_VOLUME_DOWN)
 *   - Volume Up: PM8150L@4 pinctrl@c000 GPIO3 (0xc000 + 2*0x100 = 0xc200 -> ppid 0x4c2):
 *       REG_RT_STATUS (0x10): bit 0 active low -> ANNIBALE_BUTTON_VOLUME_UP
 *
 * Activated only when annibale_platform_is_c2q() and boot-arg buttons=1.
 * Shares annibale_spmi_lock() with other SPMI readers.
 */
#include <kern/clock.h>
#include <kern/thread.h>
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <machine/machine_routines.h>
#include <pexpert/pexpert.h>
#include <sys/annibale_input.h>
#include <sys/systm.h>

extern vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
extern kern_return_t thread_terminate(thread_t thread);
extern void loader_log_line(const char *line);
extern void loader_log_line_sync(const char *line);
extern void hv_wdt_pet_NOW(void);
extern void annibale_spmi_lock(void);
extern void annibale_spmi_unlock(void);
extern bool disable_serial_output;
extern bool disable_kprintf_output;

static void c2q_btn_say(const char *format, ...) __printflike(1, 2);

static void
c2q_btn_say(const char *format, ...)
{
	char line[360];
	va_list list;

	va_start(list, format);
	vsnprintf(line, sizeof(line), format, list);
	va_end(list);
	if (disable_serial_output || disable_kprintf_output) {
		loader_log_line(line);
	} else {
		printf("%s", line);
	}
}

static inline uint32_t
c2q_rd(vm_offset_t address)
{
	return *(volatile uint32_t *)address;
}

static inline void
c2q_wr(vm_offset_t address, uint32_t value)
{
	*(volatile uint32_t *)address = value;
}

/* SM8250 SPMI PMIC Arbiter v5 */
#define C2Q_ARB_CORE_PHYS       0x0c440000UL
#define C2Q_ARB_CORE_SIZE       0x00002000UL
#define C2Q_ARB_CNFG_PHYS       0x0c40a000UL
#define C2Q_ARB_CNFG_SIZE       0x00026000UL
#define C2Q_ARB_CHNLS_PHYS      0x0c600000UL
#define C2Q_ARB_CHNL_STRIDE     0x00010000UL
#define C2Q_ARB_CHNL_PAGE       0x00001000UL
#define C2Q_ARB_OBSRV_PHYS      0x0e600000UL
#define C2Q_ARB_OBSRV_SIZE      0x00100000UL

#define C2Q_ARB_VERSION         0x000UL
#define C2Q_ARB_FEATURES        0x004UL
#define C2Q_ARB_VERSION_V5_MIN  0x50000000u
#define C2Q_ARB_VERSION_V7_MIN  0x70000000u
#define C2Q_ARB_EE              0UL
#define C2Q_ARB_MAX_CHANNELS    512u
#define C2Q_APID_MAP(n)         (0x900UL + 4UL * (n))
#define C2Q_APID_OWNER(n)       (0x700UL + 4UL * (n))
#define C2Q_OBSRV_CH(ee, apid)  (0x10000UL * (ee) + 0x80UL * (apid))

#define C2Q_CH_CMD              0x00UL
#define C2Q_CH_STATUS           0x08UL
#define C2Q_CH_WDATA0           0x10UL
#define C2Q_CH_RDATA0           0x18UL
#define C2Q_CH_RDATA1           0x1cUL
#define C2Q_STATUS_DONE         0x1u
#define C2Q_STATUS_FAILURE      0x2u
#define C2Q_STATUS_DENIED       0x4u
#define C2Q_STATUS_DROPPED      0x8u
#define C2Q_CMD_OPC(opc)        ((uint32_t)(opc) << 27)
#define C2Q_CMD_REG(reg)        (((uint32_t)(reg) & 0xffu) << 4)
#define C2Q_OPC_EXT_WRITEL      0u
#define C2Q_OPC_EXT_READL       1u
#define C2Q_OPC_EXT_READ        13u
#define C2Q_READ_TIMEOUT_US     2000u

/* SM8250 shutdown / restart reason registers (verified from live.dtb & qcom-pon.c) */
#define C2Q_IMEM_RR_PHYS        0x146bf000UL
#define C2Q_IMEM_RR_OFF         0x65cu
#define C2Q_PSHOLD_PHYS         0x0c264000UL
#define C2Q_PON_PS_HOLD_CTL     0x5au
#define C2Q_PON_PS_HOLD_CTL2    0x5bu
#define C2Q_PON_RESET_SHUTDOWN  0x04u
#define C2Q_PON_S2_RESET_EN     0x80u
#define C2Q_PSCI_SYSTEM_OFF     0x84000008ULL

/* PMIC peripheral registers */
#define C2Q_REG_TYPE            0x04u
#define C2Q_REG_SUBTYPE         0x05u
#define C2Q_REG_RT_STATUS       0x10u

/* PM8150 Gen2 Primary PON (ppid 0x008) */
#define C2Q_PON_TYPE            0x01u
#define C2Q_PON_SUBTYPE_MIN     0x01u
#define C2Q_PON_SUBTYPE_MAX     0x05u
#define C2Q_PON_KPDPWR          0x01u   /* bit 0: Power (pm8941-pwrkey.c PON_KPDPWR_N_SET) */
#define C2Q_PON_RESIN           0x02u   /* bit 1: Vol Down (pm8941-pwrkey.c PON_RESIN_N_SET) */

/* PM8150L GPIO3 (ppid 0x4c2) */
#define C2Q_GPIO_TYPE           0x10u
#define C2Q_GPIO_SUBTYPE_MIN    0x10u
#define C2Q_GPIO_SUBTYPE_MAX    0x13u
#define C2Q_GPIO_LEVEL          0x01u
#define C2Q_GPIO_REG_MODE       0x40u
#define C2Q_GPIO_REG_SUPPLY     0x41u
#define C2Q_GPIO_REG_PULL       0x42u
#define C2Q_GPIO_REG_ENABLE     0x46u

#define C2Q_POLL_MS             16u
#define C2Q_MINUTE_TICKS        (60u * 1000u / C2Q_POLL_MS)

static vm_offset_t c2q_arb_core, c2q_arb_cnfg, c2q_arb_obsrvr;
static vm_offset_t c2q_imem_rr, c2q_pshold, c2q_pon_wr_ch;
static uint32_t c2q_real_poweroff = 1u;
static uint8_t c2q_pon_ctl2_saved;

struct c2q_spmi_periph {
	const char *name;
	uint16_t ppid;
	uint8_t function;
	uint16_t channel;
	bool found, exact;
	unsigned owner;
};

static struct c2q_spmi_periph c2q_pon = { .name = "PM8150 PON", .ppid = 0x008u, .function = 0x08u };
static struct c2q_spmi_periph c2q_pon_b = { .name = "PM8150B PON", .ppid = 0x208u, .function = 0x08u };
static struct c2q_spmi_periph c2q_vol_pin = { .name = "PM8150L GPIO3", .ppid = 0x4c2u, .function = 0xc2u };

static struct {
	uint64_t reads, failed, total_ns, longest_ns, last_ns;
} c2q_bus;

static struct c2q_button {
	const char *name;
	uint32_t record;
	bool usable;
	bool live;
	bool last;
	bool down;
	uint64_t since;
	uint32_t presses;
} c2q_pwr = { .name = "power", .record = ANNIBALE_BUTTON_LOCK },
    c2q_vup = { .name = "volume up", .record = ANNIBALE_BUTTON_VOLUME_UP },
    c2q_vdn = { .name = "volume down", .record = ANNIBALE_BUTTON_VOLUME_DOWN };

static const char *
c2q_spmi_read(const struct c2q_spmi_periph *p, uint8_t reg, uint8_t *bytes, uint32_t count)
{
	vm_offset_t ch = c2q_arb_obsrvr + C2Q_OBSRV_CH(C2Q_ARB_EE, p->channel);
	uint64_t start = mach_absolute_time(), now, interval, taken;
	uint32_t status = 0, data[2] = { 0, 0 };
	const char *problem = NULL;

	nanoseconds_to_absolutetime((uint64_t)C2Q_READ_TIMEOUT_US * NSEC_PER_USEC, &interval);
	annibale_spmi_lock();
	c2q_wr(ch + C2Q_CH_CMD, C2Q_CMD_OPC(count > 4u ? C2Q_OPC_EXT_READL : C2Q_OPC_EXT_READ) |
	    C2Q_CMD_REG(reg) | (count - 1u));
	do {
		status = c2q_rd(ch + C2Q_CH_STATUS);
		now = mach_absolute_time();
	} while (!(status & C2Q_STATUS_DONE) && now - start < interval);
	if (status & C2Q_STATUS_DONE) {
		data[0] = c2q_rd(ch + C2Q_CH_RDATA0);
		data[1] = count > 4u ? c2q_rd(ch + C2Q_CH_RDATA1) : 0u;
	}
	annibale_spmi_unlock();

	if (!(status & C2Q_STATUS_DONE)) {
		problem = "timeout";
	} else if (status & C2Q_STATUS_DENIED) {
		problem = "denied";
	} else if (status & C2Q_STATUS_FAILURE) {
		problem = "transfer failed";
	} else if (status & C2Q_STATUS_DROPPED) {
		problem = "dropped";
	} else {
		for (uint32_t i = 0; i < count; i++) {
			bytes[i] = (uint8_t)(data[i / 4u] >> (8u * (i % 4u)));
		}
	}
	absolutetime_to_nanoseconds(now - start, &taken);
	c2q_bus.reads++;
	c2q_bus.total_ns += taken;
	c2q_bus.last_ns = taken;
	if (taken > c2q_bus.longest_ns) {
		c2q_bus.longest_ns = taken;
	}
	if (problem != NULL) {
		c2q_bus.failed++;
	}
	return problem;
}

static void
c2q_find_channel(struct c2q_spmi_periph *p, uint32_t channels)
{
	for (uint32_t n = 0; n < channels; n++) {
		uint32_t map = c2q_rd(c2q_arb_core + C2Q_APID_MAP(n));
		uint32_t ppid = (map >> 8) & 0xfffu;

		if (map == 0u || (ppid & 0xffu) != p->function) {
			continue;
		}
		bool exact = (ppid == p->ppid);
		unsigned owner = c2q_rd(c2q_arb_cnfg + C2Q_APID_OWNER(n)) & 7u;
		if (exact || !p->found) {
			c2q_btn_say("c2q_buttons: spmi ch %u -> ppid %#x (%s%s), owner=%u\n",
			    n, ppid, p->name, exact ? "" : " candidate", owner);
		}
		if (!p->found || (exact && !p->exact) ||
		    (exact == p->exact && owner == C2Q_ARB_EE && p->owner != C2Q_ARB_EE)) {
			p->found = true;
			p->exact = exact;
			p->owner = owner;
			p->channel = (uint16_t)n;
		}
	}
	if (!p->found) {
		c2q_btn_say("c2q_buttons: no SPMI channel found for %s (ppid %#x)\n", p->name, p->ppid);
	}
}

static bool
c2q_identify(const struct c2q_spmi_periph *p, uint8_t type, uint8_t sub_min, uint8_t sub_max)
{
	uint8_t is[2] = { 0, 0 };
	const char *problem;

	if (!p->found) {
		return false;
	}
	problem = c2q_spmi_read(p, C2Q_REG_TYPE, is, 2u);
	if (problem != NULL) {
		c2q_btn_say("c2q_buttons: %s identify failed: %s\n", p->name, problem);
		return false;
	}
	c2q_btn_say("c2q_buttons: %s ch=%u ppid=%#x type=%#x subtype=%#x (%llu us)\n",
	    p->name, p->channel, p->ppid, is[0], is[1], c2q_bus.last_ns / 1000ULL);
	if (is[0] != type || is[1] < sub_min || is[1] > sub_max) {
		c2q_btn_say("c2q_buttons: %s unexpected type/subtype (expected %#x, %#x..%#x); skipped\n",
		    p->name, type, sub_min, sub_max);
		return false;
	}
	return true;
}

static void
c2q_delay_us_poll(uint32_t us)
{
	uint64_t freq = 0, start = 0, now = 0, ticks;

	__asm__ volatile ("mrs %0, cntfrq_el0" : "=r" (freq));
	if (freq == 0u) {
		freq = 19200000ULL;
	}
	ticks = (freq * (uint64_t)us) / 1000000ULL;
	__asm__ volatile ("mrs %0, cntpct_el0" : "=r" (start));
	do {
		__asm__ volatile ("mrs %0, cntpct_el0" : "=r" (now));
	} while (now - start < ticks);
}

static uint32_t
c2q_spmi_write_byte_poll(vm_offset_t wr_ch, uint8_t reg, uint8_t value)
{
	uint64_t freq = 0, start = 0, now = 0, limit;
	uint32_t status = 0;

	__asm__ volatile ("mrs %0, cntfrq_el0" : "=r" (freq));
	if (freq == 0u) {
		freq = 19200000ULL;
	}
	limit = (freq * C2Q_READ_TIMEOUT_US) / 1000000ULL;
	c2q_wr(wr_ch + C2Q_CH_WDATA0, value);
	c2q_wr(wr_ch + C2Q_CH_CMD, C2Q_CMD_OPC(C2Q_OPC_EXT_WRITEL) | C2Q_CMD_REG(reg));
	__asm__ volatile ("mrs %0, cntpct_el0" : "=r" (start));
	do {
		status = c2q_rd(wr_ch + C2Q_CH_STATUS);
		__asm__ volatile ("mrs %0, cntpct_el0" : "=r" (now));
	} while (!(status & C2Q_STATUS_DONE) && now - start < limit);
	return status;
}

static void
c2q_poweroff_prepare(void)
{
	uint8_t ctl = 0, ctl2 = 0, b_sts = 0, b_ctl = 0, b_ctl2 = 0;
	uint32_t rr = 0;

	c2q_imem_rr = ml_io_map(C2Q_IMEM_RR_PHYS, 0x1000UL);
	c2q_pshold = ml_io_map(C2Q_PSHOLD_PHYS, 0x1000UL);
	if (c2q_imem_rr != 0) {
		rr = c2q_rd(c2q_imem_rr + C2Q_IMEM_RR_OFF);
	}
	if (c2q_pon.found) {
		(void)c2q_spmi_read(&c2q_pon, C2Q_PON_PS_HOLD_CTL, &ctl, 1u);
		if (c2q_spmi_read(&c2q_pon, C2Q_PON_PS_HOLD_CTL2, &ctl2, 1u) == NULL) {
			c2q_pon_ctl2_saved = ctl2;
		}
		if (c2q_pon.owner == C2Q_ARB_EE) {
			c2q_pon_wr_ch = ml_io_map(C2Q_ARB_CHNLS_PHYS + C2Q_ARB_CHNL_STRIDE * c2q_pon.channel,
			    C2Q_ARB_CHNL_PAGE);
		}
	}
	if (c2q_pon_b.found && c2q_pon_b.exact) {
		(void)c2q_spmi_read(&c2q_pon_b, 0x08u, &b_sts, 1u);
		(void)c2q_spmi_read(&c2q_pon_b, C2Q_PON_PS_HOLD_CTL, &b_ctl, 1u);
		(void)c2q_spmi_read(&c2q_pon_b, C2Q_PON_PS_HOLD_CTL2, &b_ctl2, 1u);
	}
	c2q_btn_say("c2q_poweroff: armed=%u imem_rr=%#x pshold_map=%u pon_ch=%u owner=%u wr_map=%u ctl=%#x ctl2=%#x pm8150b=%u(0x8=%#x ctl=%#x ctl2=%#x)\n",
	    c2q_real_poweroff != 0u ? 1u : 0u, rr, c2q_pshold != 0 ? 1u : 0u,
	    c2q_pon.channel, c2q_pon.owner, c2q_pon_wr_ch != 0 ? 1u : 0u, ctl, ctl2,
	    c2q_pon_b.exact ? 1u : 0u, b_sts, b_ctl, b_ctl2);
}

bool c2q_poweroff_armed(void);
void c2q_poweroff_hw(void);

bool
c2q_poweroff_armed(void)
{
	return annibale_platform_is_c2q() && c2q_real_poweroff != 0u;
}

void
c2q_poweroff_hw(void)
{
	char line[192];
	uint32_t old_rr = 0, s0 = 0, s1 = 0, s2 = 0;
	uint8_t base_ctl2 = (uint8_t)(c2q_pon_ctl2_saved & ~C2Q_PON_S2_RESET_EN);

	if (c2q_imem_rr != 0) {
		old_rr = c2q_rd(c2q_imem_rr + C2Q_IMEM_RR_OFF);
		c2q_wr(c2q_imem_rr + C2Q_IMEM_RR_OFF, 0u);
		__builtin_arm_dsb(0xf);
	}
	if (c2q_pon_wr_ch != 0) {
		s0 = c2q_spmi_write_byte_poll(c2q_pon_wr_ch, C2Q_PON_PS_HOLD_CTL2, base_ctl2);
		c2q_delay_us_poll(1000u);
		s1 = c2q_spmi_write_byte_poll(c2q_pon_wr_ch, C2Q_PON_PS_HOLD_CTL, C2Q_PON_RESET_SHUTDOWN);
		c2q_delay_us_poll(1000u);
		s2 = c2q_spmi_write_byte_poll(c2q_pon_wr_ch, C2Q_PON_PS_HOLD_CTL2,
		    (uint8_t)(base_ctl2 | C2Q_PON_S2_RESET_EN));
		c2q_delay_us_poll(1000u);
	}
	snprintf(line, sizeof(line),
	    "c2q_poweroff: rr %#x->0 pon_wr=%u st=%#x/%#x/%#x calling PSCI_SYSTEM_OFF\n",
	    old_rr, c2q_pon_wr_ch != 0 ? 1u : 0u, s0, s1, s2);
	loader_log_line_sync(line);
	hv_wdt_pet_NOW();

	register uint64_t x0 __asm__("x0") = C2Q_PSCI_SYSTEM_OFF;
	register uint64_t x1 __asm__("x1") = 0;
	register uint64_t x2 __asm__("x2") = 0;
	register uint64_t x3 __asm__("x3") = 0;
	__asm__ volatile ("smc #0" : "+r" (x0), "+r" (x1), "+r" (x2), "+r" (x3) : :
	    "x4", "x5", "x6", "x7", "x8", "x9", "x10", "x11",
	    "x12", "x13", "x14", "x15", "x16", "x17", "memory");

	snprintf(line, sizeof(line),
	    "c2q_poweroff: PSCI_SYSTEM_OFF returned %lld; pulling PS_HOLD low and halting\n",
	    (long long)(int64_t)x0);
	loader_log_line_sync(line);
	if (c2q_pshold != 0) {
		c2q_wr(c2q_pshold, 0u);
		__builtin_arm_dsb(0xf);
		c2q_delay_us_poll(100000u);
	}
	for (;;) {
		__asm__ volatile ("wfe");
	}
}

static void
c2q_pon_setup(void)
{
	uint8_t st = 0;
	const char *problem = c2q_spmi_read(&c2q_pon, C2Q_REG_RT_STATUS, &st, 1u);

	if (problem != NULL) {
		c2q_btn_say("c2q_buttons: %s status read failed: %s\n", c2q_pon.name, problem);
		return;
	}
	c2q_btn_say("c2q_buttons: %s RT_STS=%#x (power=%s, vol_down=%s)\n",
	    c2q_pon.name, st,
	    (st & C2Q_PON_KPDPWR) ? "HELD" : "released",
	    (st & C2Q_PON_RESIN) ? "HELD" : "released");
	c2q_pwr.usable = c2q_vdn.usable = true;
	c2q_pwr.last = (st & C2Q_PON_KPDPWR) != 0;
	c2q_vdn.last = (st & C2Q_PON_RESIN) != 0;
}

static void
c2q_pin_setup(void)
{
	uint8_t c[8] = { 0 }, st = 0;
	const char *problem = c2q_spmi_read(&c2q_vol_pin, C2Q_GPIO_REG_MODE, c, 8u);

	if (problem == NULL) {
		problem = c2q_spmi_read(&c2q_vol_pin, C2Q_REG_RT_STATUS, &st, 1u);
	}
	if (problem != NULL) {
		c2q_btn_say("c2q_buttons: %s setup read failed: %s\n", c2q_vol_pin.name, problem);
		return;
	}
	unsigned mode = c[0] & 3u;
	unsigned pull = c[C2Q_GPIO_REG_PULL - C2Q_GPIO_REG_MODE] & 7u;
	bool enabled = (c[C2Q_GPIO_REG_ENABLE - C2Q_GPIO_REG_MODE] & 0x80u) != 0;
	c2q_btn_say("c2q_buttons: %s mode=%u supply=%u pull=%u %s RT_STS=%#x (%s)\n",
	    c2q_vol_pin.name, mode, c[C2Q_GPIO_REG_SUPPLY - C2Q_GPIO_REG_MODE] & 7u,
	    pull, enabled ? "enabled" : "DISABLED", st,
	    (st & C2Q_GPIO_LEVEL) ? "high/released" : "LOW/held");
	if (mode != 0u || !enabled) {
		c2q_btn_say("c2q_buttons: %s is not an enabled input; leaving volume up disabled\n", c2q_vol_pin.name);
		return;
	}
	c2q_vup.usable = true;
	c2q_vup.last = (st & C2Q_GPIO_LEVEL) == 0;
}

static void
c2q_button_look(struct c2q_button *b, bool pressed)
{
	uint64_t now = mach_absolute_time();
	bool steady = (pressed == b->last);

	b->last = pressed;
	if (!b->usable || !steady) {
		return;
	}
	if (!b->live) {
		if (!pressed) {
			b->live = true;
			c2q_btn_say("c2q_buttons: %s released -> armed\n", b->name);
		}
		return;
	}
	if (pressed == b->down) {
		return;
	}
	b->down = pressed;
	if (pressed) {
		b->since = now;
		b->presses++;
		c2q_btn_say("c2q_buttons: %s PRESSED\n", b->name);
	} else {
		uint64_t held_ns = 0;
		absolutetime_to_nanoseconds(now - b->since, &held_ns);
		c2q_btn_say("c2q_buttons: %s released after %llu ms\n", b->name, held_ns / NSEC_PER_MSEC);
	}
	annibale_touch_post(pressed ? ANNIBALE_BUTTON_DOWN : ANNIBALE_BUTTON_UP, b->record, 0u, 0u);
}

static void
c2q_buttons_poll(void)
{
	static unsigned errs;
	const char *problem;
	uint8_t st = 0;

	if (c2q_pwr.usable || c2q_vdn.usable) {
		problem = c2q_spmi_read(&c2q_pon, C2Q_REG_RT_STATUS, &st, 1u);
		if (problem == NULL) {
			c2q_button_look(&c2q_pwr, (st & C2Q_PON_KPDPWR) != 0);
			c2q_button_look(&c2q_vdn, (st & C2Q_PON_RESIN) != 0);
		} else if (errs < 8u) {
			errs++;
			c2q_btn_say("c2q_buttons: PON read error: %s\n", problem);
		}
	}
	if (c2q_vup.usable) {
		problem = c2q_spmi_read(&c2q_vol_pin, C2Q_REG_RT_STATUS, &st, 1u);
		if (problem == NULL) {
			c2q_button_look(&c2q_vup, (st & C2Q_GPIO_LEVEL) == 0);
		} else if (errs < 8u) {
			errs++;
			c2q_btn_say("c2q_buttons: GPIO3 read error: %s\n", problem);
		}
	}
}

static void
c2q_buttons_thread(void *parameter, wait_result_t result __unused)
{
	uint32_t steps = (uint32_t)(uintptr_t)parameter;
	uint32_t version, channels;
	bool pon_ok, pin_ok;

	c2q_arb_core = ml_io_map(C2Q_ARB_CORE_PHYS, C2Q_ARB_CORE_SIZE);
	c2q_arb_cnfg = ml_io_map(C2Q_ARB_CNFG_PHYS, C2Q_ARB_CNFG_SIZE);
	c2q_arb_obsrvr = ml_io_map(C2Q_ARB_OBSRV_PHYS, C2Q_ARB_OBSRV_SIZE);
	if (c2q_arb_core == 0 || c2q_arb_cnfg == 0 || c2q_arb_obsrvr == 0) {
		c2q_btn_say("c2q_buttons: cannot map SPMI v5 windows\n");
		thread_terminate(current_thread());
		return;
	}

	version = c2q_rd(c2q_arb_core + C2Q_ARB_VERSION);
	channels = c2q_rd(c2q_arb_core + C2Q_ARB_FEATURES) & 0x7ffu;
	c2q_btn_say("c2q_buttons: SPMI arbiter version=%#x channels=%u\n", version, channels);
	if (version < C2Q_ARB_VERSION_V5_MIN || version >= C2Q_ARB_VERSION_V7_MIN) {
		c2q_btn_say("c2q_buttons: expected arbiter v5 (0x5xxxxxxx); giving up\n");
		thread_terminate(current_thread());
		return;
	}
	if (channels == 0u || channels > C2Q_ARB_MAX_CHANNELS) {
		channels = C2Q_ARB_MAX_CHANNELS;
	}
	if (steps < 2u) {
		thread_terminate(current_thread());
		return;
	}

	c2q_find_channel(&c2q_pon, channels);
	c2q_find_channel(&c2q_pon_b, channels);
	c2q_find_channel(&c2q_vol_pin, channels);
	if (steps < 3u) {
		thread_terminate(current_thread());
		return;
	}

	pon_ok = c2q_identify(&c2q_pon, C2Q_PON_TYPE, C2Q_PON_SUBTYPE_MIN, C2Q_PON_SUBTYPE_MAX);
	pin_ok = c2q_identify(&c2q_vol_pin, C2Q_GPIO_TYPE, C2Q_GPIO_SUBTYPE_MIN, C2Q_GPIO_SUBTYPE_MAX);
	c2q_poweroff_prepare();
	if (steps < 4u) {
		thread_terminate(current_thread());
		return;
	}

	if (pon_ok) {
		c2q_pon_setup();
	}
	if (pin_ok) {
		c2q_pin_setup();
	}
	if (!c2q_pwr.usable && !c2q_vup.usable && !c2q_vdn.usable) {
		c2q_btn_say("c2q_buttons: no usable keys found\n");
		thread_terminate(current_thread());
		return;
	}

	c2q_pwr.live = c2q_pwr.usable && !c2q_pwr.last;
	c2q_vdn.live = c2q_vdn.usable && !c2q_vdn.last;
	c2q_vup.live = c2q_vup.usable && !c2q_vup.last;
	if (steps < 5u) {
		thread_terminate(current_thread());
		return;
	}

	c2q_btn_say("c2q_buttons: watching%s%s%s every %u ms\n",
	    c2q_pwr.usable ? " power" : "",
	    c2q_vup.usable ? " vol-up" : "",
	    c2q_vdn.usable ? " vol-down" : "", C2Q_POLL_MS);

	for (uint32_t tick = 1u;; tick++) {
		c2q_buttons_poll();
		if (tick % C2Q_MINUTE_TICKS == 0u || tick == (10u * 1000u / C2Q_POLL_MS)) {
			c2q_btn_say("c2q_buttons: presses pwr=%u vup=%u vdn=%u; %llu reads (%llu us avg, %llu fail)\n",
			    c2q_pwr.presses, c2q_vup.presses, c2q_vdn.presses,
			    c2q_bus.reads, c2q_bus.reads ? c2q_bus.total_ns / c2q_bus.reads / 1000ULL : 0ULL,
			    c2q_bus.failed);
		}
		if (c2q_bus.failed >= 1000ULL && c2q_bus.failed * 2ULL > c2q_bus.reads) {
			c2q_btn_say("c2q_buttons: >50%% reads failed; stopping\n");
			break;
		}
		delay_for_interval(C2Q_POLL_MS, NSEC_PER_MSEC);
	}
	thread_terminate(current_thread());
}

void
c2q_buttons_init(void)
{
	uint32_t enabled = 0, steps = 5;
	thread_t thread;

	if (!annibale_platform_is_c2q()) {
		return;
	}
	(void)PE_parse_boot_argn("c2q_real_poweroff", &c2q_real_poweroff, sizeof(c2q_real_poweroff));
	if (!PE_parse_boot_argn("buttons", &enabled, sizeof(enabled)) || enabled == 0u) {
		return;
	}
	(void)PE_parse_boot_argn("buttons_hv_steps", &steps, sizeof(steps));
	if (steps == 0u) {
		return;
	}
	if (steps > 5u) {
		steps = 5u;
	}
	if (kernel_thread_start(c2q_buttons_thread, (void *)(uintptr_t)steps, &thread) == KERN_SUCCESS) {
		thread_deallocate(thread);
	}
}
