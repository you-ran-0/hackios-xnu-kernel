/*
 * Battery fuel gauge & charger status driver for Samsung Galaxy Note 20 Ultra 5G (SM-N9860 / c2q):
 * Maxim MAX77705 Fuel Gauge (I2C 0x36, 16-bit LE) + Charger status (I2C 0x69, 8-bit),
 * feeding annibale_battery_report() -> AnnibaleBattery (IOPMPowerSource).
 *
 * Strictly READ-ONLY on all I2C slaves (never writes fuel gauge or charger config registers).
 *
 * Hardware parameters verified from live.dtb & pinctrl-sm8250.c:
 *   - Bus:   /soc/i2c@980000 (QUPv3 SE0), SM8250 TLMM NORTH tile (0x0f900000):
 *              SDA = gpio28, SCL = gpio29 (saved & restored around each read burst)
 *   - FG:    7-bit address 0x36 (ModelGauge m5, 16-bit little-endian):
 *              0x00 STATUS, 0x05 REP_CAP, 0x06 REP_SOC (1/256 %), 0x08 TEMP (1/256 C),
 *              0x09 VCELL (625/8 uV), 0x0A CURRENT (15625/20 uA at fg_resistor=2 mOhm),
 *              0x10 FULL_CAP_REP, 0x17 CYCLES (1/100 cycle), 0x18 DESIGN_CAP, 0x21 DEV_NAME
 *   - CHG:   7-bit address 0x69 (8-bit registers):
 *              0xB3 CHG_DETAILS_00 ([6:5] CHGIN_DTLS: 3 = valid external VBUS),
 *              0xB4 CHG_DETAILS_01 ([3:0] CHG_DTLS: 0..3 charging, 4 done/full)
 *
 * Activated only when annibale_platform_is_c2q() and boot-arg battery=1.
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
extern bool AnnibaleBatteryStart(void);
extern void loader_log_line(const char *line);
extern bool disable_serial_output;
extern bool disable_kprintf_output;

#define C2Q_TLMM_NORTH_PHYS             0x0f900000UL
#define C2Q_TLMM_TILE_SIZE              0x00100000UL
#define C2Q_BAT_SDA_GPIO                28u
#define C2Q_BAT_SCL_GPIO                29u

#define MAX77705_PMIC_ADDR              0x66u
#define MAX77705_CHG_ADDR               0x69u
#define MAX77705_FG_ADDR                0x36u

/* MAX77705 Fuel Gauge (16-bit LE registers at 0x36) */
#define FG_REG_STATUS                   0x00u
#define FG_REG_REP_CAP                  0x05u
#define FG_REG_REP_SOC                  0x06u
#define FG_REG_TEMP                     0x08u
#define FG_REG_VCELL                    0x09u
#define FG_REG_CURRENT                  0x0au
#define FG_REG_FULL_CAP_REP             0x10u
#define FG_REG_CYCLES                   0x17u
#define FG_REG_DESIGN_CAP               0x18u
#define FG_REG_DEV_NAME                 0x21u

/* MAX77705 Charger (8-bit registers at 0x69) */
#define CHG_REG_DETAILS_00              0xb3u
#define CHG_REG_DETAILS_01              0xb4u

/* live.dtb: fuelgauge,fg_resistor = 2 (2 mOhm), Note 20 Ultra rated 4500 mAh */
#define C2Q_FG_RESISTOR_MOHM            2
#define C2Q_DESIGN_UAH_FALLBACK         4500000

#define C2Q_BAT_FAST_POLLS              3u
#define C2Q_BAT_FAST_MS                 2000u
#define C2Q_BAT_POLL_MS                 5000u
#define C2Q_BAT_REPORT_EVERY            12u     /* log ~1/min */

static vm_offset_t tlmm_north;

static void c2q_bat_say(const char *format, ...) __printflike(1, 2);

static void
c2q_bat_say(const char *format, ...)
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
bat_rd(vm_offset_t base, uint32_t off)
{
	return *(volatile uint32_t *)(base + off);
}

static inline void
bat_wr(vm_offset_t base, uint32_t off, uint32_t val)
{
	*(volatile uint32_t *)(base + off) = val;
	__builtin_arm_dsb(0xf);
}

static void
bat_udelay(uint32_t us)
{
	uint64_t t0 = mach_absolute_time(), ns = 0;
	uint64_t limit = (uint64_t)us * 1000ULL;

	while (ns < limit) {
		absolutetime_to_nanoseconds(mach_absolute_time() - t0, &ns);
	}
}

static void
bat_tlmm_cfg(uint32_t pin, bool oe_low)
{
	uint32_t cfg = (3u & 3u) | ((1u & 7u) << 6) | (oe_low ? (1u << 9) : 0u);
	if (oe_low) {
		bat_wr(tlmm_north, pin * 0x1000u + 0x04u, 0u);
	}
	bat_wr(tlmm_north, pin * 0x1000u, cfg);
}

static inline bool
bat_tlmm_in(uint32_t pin)
{
	return (bat_rd(tlmm_north, pin * 0x1000u + 0x04u) & 1u) != 0;
}

static inline void
bat_sda(bool high)
{
	bat_tlmm_cfg(C2Q_BAT_SDA_GPIO, !high);
}

static bool
bat_scl_high(void)
{
	bat_tlmm_cfg(C2Q_BAT_SCL_GPIO, false);
	for (uint32_t i = 0; i < 500u; i++) {
		if (bat_tlmm_in(C2Q_BAT_SCL_GPIO)) {
			bat_udelay(3u);
			return true;
		}
		bat_udelay(1u);
	}
	return bat_tlmm_in(C2Q_BAT_SCL_GPIO);
}

static void
bat_scl_low(void)
{
	bat_tlmm_cfg(C2Q_BAT_SCL_GPIO, true);
	bat_udelay(3u);
}

static void
bat_i2c_stop(void)
{
	bat_sda(false);
	bat_udelay(3u);
	(void)bat_scl_high();
	bat_sda(true);
	bat_udelay(3u);
}

static bool
bat_i2c_start(bool repeated)
{
	bat_sda(true);
	if (repeated) {
		bat_udelay(3u);
	}
	if (!bat_scl_high() || !bat_tlmm_in(C2Q_BAT_SDA_GPIO)) {
		return false;
	}
	bat_sda(false);
	bat_udelay(3u);
	bat_scl_low();
	return true;
}

static bool
bat_i2c_tx(uint8_t b)
{
	for (int bit = 7; bit >= 0; bit--) {
		bat_sda(((b >> bit) & 1u) != 0);
		bat_udelay(2u);
		if (!bat_scl_high()) {
			bat_scl_low();
			return false;
		}
		bat_scl_low();
	}
	bat_sda(true);
	bat_udelay(2u);
	if (!bat_scl_high()) {
		bat_scl_low();
		return false;
	}
	bool ack = !bat_tlmm_in(C2Q_BAT_SDA_GPIO);
	bat_scl_low();
	return ack;
}

static bool
bat_i2c_rx(bool send_ack, uint8_t *out)
{
	uint8_t val = 0;

	bat_sda(true);
	for (int bit = 7; bit >= 0; bit--) {
		bat_udelay(2u);
		if (!bat_scl_high()) {
			bat_scl_low();
			bat_sda(true);
			return false;
		}
		if (bat_tlmm_in(C2Q_BAT_SDA_GPIO)) {
			val |= (uint8_t)(1u << bit);
		}
		bat_scl_low();
	}
	bat_sda(!send_ack);
	bat_udelay(2u);
	bool ok = bat_scl_high();
	bat_scl_low();
	bat_sda(true);
	if (!ok) {
		return false;
	}
	*out = val;
	return true;
}

static bool
bat_i2c_read_regs(uint8_t addr7, uint8_t reg, uint8_t *buf, uint32_t len)
{
	if (!bat_i2c_start(false)) {
		return false;
	}
	if (!bat_i2c_tx((uint8_t)(addr7 << 1)) || !bat_i2c_tx(reg)) {
		bat_i2c_stop();
		return false;
	}
	if (!bat_i2c_start(true)) {
		bat_i2c_stop();
		return false;
	}
	if (!bat_i2c_tx((uint8_t)((addr7 << 1) | 1u))) {
		bat_i2c_stop();
		return false;
	}
	for (uint32_t i = 0; i < len; i++) {
		if (!bat_i2c_rx(i + 1u < len, &buf[i])) {
			bat_i2c_stop();
			return false;
		}
	}
	bat_i2c_stop();
	return true;
}

static bool
fg_read16(uint8_t reg, uint16_t *out)
{
	uint8_t b[2] = { 0, 0 };
	if (!bat_i2c_read_regs(MAX77705_FG_ADDR, reg, b, 2u)) {
		return false;
	}
	*out = (uint16_t)b[0] | ((uint16_t)b[1] << 8);
	return true;
}

static bool
chg_read8(uint8_t reg, uint8_t *out)
{
	return bat_i2c_read_regs(MAX77705_CHG_ADDR, reg, out, 1u);
}

static bool
c2q_battery_sample(struct annibale_battery_state *st, bool verbose_raw)
{
	uint32_t saved_sda_cfg = bat_rd(tlmm_north, C2Q_BAT_SDA_GPIO * 0x1000u);
	uint32_t saved_scl_cfg = bat_rd(tlmm_north, C2Q_BAT_SCL_GPIO * 0x1000u);

	bat_tlmm_cfg(C2Q_BAT_SDA_GPIO, false);
	bat_tlmm_cfg(C2Q_BAT_SCL_GPIO, false);
	bat_udelay(5u);

	bool bus_idle = bat_tlmm_in(C2Q_BAT_SDA_GPIO) && bat_tlmm_in(C2Q_BAT_SCL_GPIO);
	if (!bus_idle) {
		bat_wr(tlmm_north, C2Q_BAT_SDA_GPIO * 0x1000u, saved_sda_cfg);
		bat_wr(tlmm_north, C2Q_BAT_SCL_GPIO * 0x1000u, saved_scl_cfg);
		if (verbose_raw) {
			c2q_bat_say("c2q_battery: I2C bus busy/low (sda=%u scl=%u)\n",
			    (unsigned)bat_tlmm_in(C2Q_BAT_SDA_GPIO),
			    (unsigned)bat_tlmm_in(C2Q_BAT_SCL_GPIO));
		}
		return false;
	}

	uint16_t soc_raw = 0, vcell_raw = 0, curr_raw = 0, temp_raw = 0;
	uint16_t rep_cap = 0, full_cap = 0, design_cap = 0, cycles_raw = 0;
	uint16_t fg_status = 0, fg_dev = 0;
	uint8_t d00 = 0, d01 = 0;

	bool ok = fg_read16(FG_REG_REP_SOC, &soc_raw) &&
	    fg_read16(FG_REG_VCELL, &vcell_raw) &&
	    fg_read16(FG_REG_CURRENT, &curr_raw) &&
	    fg_read16(FG_REG_TEMP, &temp_raw);

	bool cap_ok = false, chg_ok = false;
	if (ok) {
		cap_ok = fg_read16(FG_REG_REP_CAP, &rep_cap) &&
		    fg_read16(FG_REG_FULL_CAP_REP, &full_cap) &&
		    fg_read16(FG_REG_DESIGN_CAP, &design_cap) &&
		    fg_read16(FG_REG_CYCLES, &cycles_raw);
		chg_ok = chg_read8(CHG_REG_DETAILS_00, &d00) &&
		    chg_read8(CHG_REG_DETAILS_01, &d01);
		if (verbose_raw) {
			(void)fg_read16(FG_REG_STATUS, &fg_status);
			(void)fg_read16(FG_REG_DEV_NAME, &fg_dev);
		}
	} else if (verbose_raw) {
		uint8_t pmic_id = 0;
		bool pmic_ok = bat_i2c_read_regs(MAX77705_PMIC_ADDR, 0x00u, &pmic_id, 1u);
		c2q_bat_say("c2q_battery: FG@0x36 NACK (PMIC@0x66 id=%#x ok=%u saved_cfg=%#x/%#x)\n",
		    pmic_id, (unsigned)pmic_ok, saved_sda_cfg, saved_scl_cfg);
	}

	bat_wr(tlmm_north, C2Q_BAT_SDA_GPIO * 0x1000u, saved_sda_cfg);
	bat_wr(tlmm_north, C2Q_BAT_SCL_GPIO * 0x1000u, saved_scl_cfg);

	if (!ok) {
		return false;
	}

	int32_t pct100 = (int32_t)(((uint32_t)soc_raw * 100u) / 256u);
	if (pct100 < 0) pct100 = 0;
	if (pct100 > 10000) pct100 = 10000;

	int32_t voltage_uv = (int32_t)(((uint64_t)vcell_raw * 625ULL) >> 3);
	int32_t current_ua = (int32_t)(((int64_t)(int16_t)curr_raw * 15625LL) / (10LL * C2Q_FG_RESISTOR_MOHM));
	int32_t temp100 = ((int32_t)(int16_t)temp_raw * 100) / 256;
	if (temp100 < -4000 || temp100 > 8500) {
		temp100 = 2500;
	}

	int32_t external = 0;
	int32_t status = 2; /* POWER_SUPPLY_STATUS_DISCHARGING */
	if (chg_ok) {
		uint32_t chgin = (d00 >> 5) & 3u;
		uint32_t chg_dtls = d01 & 0x0fu;
		external = (chgin == 3u) ? 1 : 0;
		if (external) {
			if (chg_dtls == 4u || (pct100 >= 9950 && current_ua <= 50000)) {
				status = 4; /* FULL */
			} else if (chg_dtls <= 3u || current_ua > 20000) {
				status = 1; /* CHARGING */
			} else {
				status = 3; /* NOT_CHARGING */
			}
		}
	} else {
		external = (current_ua > 50000) ? 1 : 0;
		status = external ? (pct100 >= 9950 ? 4 : 1) : 2;
	}

	/* Note 20 Ultra live.dtb: DESIGN_CAP=0xfdc (4060) corresponds to 4500 mAh typical (fg_resistor=2). */
	int32_t charge_uah = cap_ok
	    ? (int32_t)(((uint64_t)rep_cap * 4500000ULL) / 0xfdcULL) : 0;
	int32_t full_uah = (cap_ok && full_cap > 500u && full_cap < 12000u)
	    ? (int32_t)(((uint64_t)full_cap * 4500000ULL) / 0xfdcULL) : C2Q_DESIGN_UAH_FALLBACK;
	int32_t design_uah = (cap_ok && design_cap > 500u && design_cap < 12000u)
	    ? (int32_t)(((uint64_t)design_cap * 4500000ULL) / 0xfdcULL) : C2Q_DESIGN_UAH_FALLBACK;
	int32_t cycles = cap_ok ? (int32_t)cycles_raw : 0;

	memset(st, 0, sizeof(*st));
	st->size = sizeof(*st);
	st->percent_hundredths = pct100;
	st->voltage_uv = voltage_uv;
	st->current_ua = current_ua;
	st->temperature_hundredths = temp100;
	st->present = 1;
	st->external = external;
	st->status = status;
	st->charge_uah = charge_uah;
	st->full_uah = full_uah;
	st->design_uah = design_uah;
	st->cycles = cycles;
	st->usb_type = external ? 1 : 0;
	st->usb_voltage_uv = external ? 5000000 : 0;
	st->usb_current_ua = (external && current_ua > 0) ? current_ua : 0;

	if (verbose_raw) {
		c2q_bat_say("c2q_battery: MAX77705 raw dev=%#x st=%#x soc=%#x vcell=%#x curr=%#x temp=%#x "
		    "cap=%#x/%#x/%#x cyc=%#x chg=%u(%#x/%#x)\n",
		    fg_dev, fg_status, soc_raw, vcell_raw, curr_raw, temp_raw,
		    rep_cap, full_cap, design_cap, cycles_raw, (unsigned)chg_ok, d00, d01);
	}
	return true;
}

static void
c2q_battery_thread(void *arg __unused, wait_result_t wr __unused)
{
	tlmm_north = ml_io_map(C2Q_TLMM_NORTH_PHYS, C2Q_TLMM_TILE_SIZE);
	if (tlmm_north == 0) {
		c2q_bat_say("c2q_battery: cannot map TLMM NORTH\n");
		thread_terminate(current_thread());
		return;
	}

	if (!AnnibaleBatteryStart()) {
		c2q_bat_say("c2q_battery: AnnibaleBatteryStart failed\n");
	}

	struct annibale_battery_state st;
	uint32_t fails = 0, ok_count = 0;

	for (uint32_t iter = 0;; iter++) {
		bool first = (ok_count == 0u);
		if (c2q_battery_sample(&st, first)) {
			fails = 0;
			ok_count++;
			annibale_battery_report(&st);
			if (ok_count == 1u || (ok_count % C2Q_BAT_REPORT_EVERY) == 0u) {
				c2q_bat_say("c2q_battery: %d.%02d%% %d mV %d mA %d.%d C ext=%d st=%d full=%d mAh cyc=%d\n",
				    st.percent_hundredths / 100, st.percent_hundredths % 100,
				    st.voltage_uv / 1000, st.current_ua / 1000,
				    st.temperature_hundredths / 100,
				    (st.temperature_hundredths < 0 ? -st.temperature_hundredths : st.temperature_hundredths) % 100 / 10,
				    st.external, st.status, st.full_uah / 1000, st.cycles);
			}
		} else {
			fails++;
			if (fails >= 5u && ok_count == 0u) {
				c2q_bat_say("c2q_battery: MAX77705 unreachable after %u tries; stopping\n", fails);
				break;
			}
		}
		uint32_t wait_ms = (ok_count < C2Q_BAT_FAST_POLLS) ? C2Q_BAT_FAST_MS : C2Q_BAT_POLL_MS;
		delay_for_interval(wait_ms, NSEC_PER_MSEC);
	}
	thread_terminate(current_thread());
}

void
c2q_battery_init(void)
{
	uint32_t enabled = 0;
	thread_t thread;

	if (!annibale_platform_is_c2q()) {
		return;
	}
	if (!PE_parse_boot_argn("battery", &enabled, sizeof(enabled)) || enabled == 0u) {
		return;
	}
	if (kernel_thread_start(c2q_battery_thread, NULL, &thread) == KERN_SUCCESS) {
		thread_deallocate(thread);
	}
}
