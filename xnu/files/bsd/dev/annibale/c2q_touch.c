/*
 * Touchscreen driver for Samsung Galaxy Note 20 Ultra 5G (SM-N9860 / c2q, SM8250-AB):
 * Samsung S6SY79A (sec_ts) at I2C 0x48, feeding /dev/annibale-touch (sys/annibale_input.h).
 *
 * Activated only when annibale_platform_is_c2q() and boot-arg touchscreen=1 (or 2).
 *
 * Hardware parameters verified from live.dtb, pinctrl-sm8250.c, y79a/sec_ts.h, s2dos05.h,
 * and on-device last_kmsg:
 *   - Touch IC:   Samsung S6SY79A (SE791, ID 53 45 37 91 00), 7-bit I2C address 0x48
 *   - Bus:        QUPv3 SE5 pins on SM8250 TLMM NORTH tile (0x0f900000):
 *                   SDA = gpio12, SCL = gpio13, ATTN IRQ = gpio15 (active low)
 *                 Driven via open-drain GPIO bitbang I2C (zero QUPv3/GENI clock dependency).
 *   - Supplies:   s2dos05-ldo2 (1.8V DVDD) and s2dos05-ldo3 (3.0V AVDD) on s2dos05@60
 *                 (SM8250 TLMM SOUTH tile 0x0f500000: SDA = gpio62, SCL = gpio63).
 *                 Probed read-only first; s2dos05 LDO2/LDO3 are enabled ONLY if 0x48 NACKs,
 *                 never touching display rails (LDO1/LDO4/BUCK1) or voltage registers.
 *   - Events:     16-byte packets (SEC_TS_EVENT_BUFF_SIZE = 16), 5-bit left_event (e[7] & 0x1f),
 *                 coordinate range 0..4095 mapped linearly to annibale_touch 0..65535.
 */
#include <kern/clock.h>
#include <kern/sched_prim.h>
#include <kern/thread.h>
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <machine/machine_routines.h>
#include <pexpert/pexpert.h>
#include <sys/annibale_input.h>
#include <sys/systm.h>

extern vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
extern kern_return_t thread_terminate(thread_t thread);
extern kern_return_t kernel_thread_start_priority(thread_continue_t continuation,
    void *parameter, integer_t priority, thread_t *new_thread);
extern void loader_log_line(const char *line);
extern void annibale_tl(const char *format, ...) __printflike(1, 2);
extern bool disable_serial_output;
extern bool disable_kprintf_output;

/* SM8250 TLMM tiles (sm8250.dtsi / pinctrl-sm8250.c) */
#define C2Q_TLMM_SOUTH_PHYS             0x0f500000UL
#define C2Q_TLMM_NORTH_PHYS             0x0f900000UL
#define C2Q_TLMM_TILE_SIZE              0x00100000UL

/* Touch I2C + ATTN IRQ on NORTH tile */
#define C2Q_TSP_SDA_GPIO                12u
#define C2Q_TSP_SCL_GPIO                13u
#define C2Q_TSP_IRQ_GPIO                15u
#define C2Q_TSP_ADDR                    0x48u

/* S2DOS05 companion PMIC on SOUTH tile (fallback only if 0x48 NACKs) */
#define C2Q_S2DOS_SDA_GPIO              62u
#define C2Q_S2DOS_SCL_GPIO              63u
#define C2Q_S2DOS_ADDR                  0x60u
#define S2DOS05_REG_DEV_ID              0x00u
#define S2DOS05_REG_EN                  0x03u
#define S2DOS05_REG_LDO2_CFG            0x05u
#define S2DOS05_REG_LDO3_CFG            0x06u
#define S2DOS05_EN_LDO2                 (1u << 1)
#define S2DOS05_EN_LDO3                 (1u << 2)

/* Samsung S6SY79A (sec_ts y79a) commands & protocol */
#define SEC_TS_CMD_SENSE_ON             0x10u
#define SEC_TS_CMD_SENSE_OFF            0x11u
#define SEC_TS_READ_TOUCH_FUNC          0x30u
#define SEC_TS_READ_DEVICE_ID           0x52u
#define SEC_TS_READ_BOOT_STATUS         0x55u
#define SEC_TS_READ_ONE_EVENT           0x60u
#define SEC_TS_READ_ALL_EVENT           0x61u
#define SEC_TS_CMD_CLEAR_EVENT_STACK    0x62u

#define SEC_TS_BS_APPLICATION           0x20u
#define SEC_TS_EID_COORDINATE           0x00u
#define SEC_TS_EID_STATUS               0x01u
#define SEC_TS_EID_INVALID              0x03u
#define SEC_TS_ACTION_PRESS             0x01u
#define SEC_TS_ACTION_MOVE              0x02u
#define SEC_TS_ACTION_RELEASE           0x03u

#define SEC_TS_EVENT_SIZE               16u
#define SEC_TS_MAX_LEFT                 31u
#define SEC_TS_MAX_FINGERS              10u
#define SEC_TS_MAX_COORD                4095u

#define C2Q_TOUCH_DEFAULT_POLL_US       2000u   /* 500 Hz after recent touch */
#define C2Q_TOUCH_IDLE_POLL_US          8000u   /* 125 Hz after >1 s idle to save CPU wakeups */
#define C2Q_TOUCH_IDLE_AFTER_US         1000000ULL
#define C2Q_TOUCH_ACTIVE_POLL_US        1000u   /* 1000 Hz while touching or within 100 ms */
#define C2Q_TOUCH_FALLBACK_US           20000u  /* 50 Hz fallback if IRQ stays high */
#define C2Q_TOUCH_PANEL_OFF_MS          30u

static vm_offset_t tlmm_north;
static vm_offset_t tlmm_south;
static bool c2q_panel_off;
static uint32_t c2q_touch_flip;         /* bit 0: mirror X, bit 1: mirror Y */
static uint32_t c2q_touch_lat;
static uint64_t c2q_ticks_per_us;

static inline void
c2q_udelay(uint32_t us)
{
	if (c2q_ticks_per_us == 0ULL) {
		nanoseconds_to_absolutetime(1000ULL, &c2q_ticks_per_us);
		if (c2q_ticks_per_us == 0ULL) {
			c2q_ticks_per_us = 19ULL; /* SM8250 19.2 MHz fallback */
		}
	}
	uint64_t start = mach_absolute_time();
	uint64_t delta = (uint64_t)us * c2q_ticks_per_us;
	while ((mach_absolute_time() - start) < delta) {
		__asm__ volatile ("yield");
	}
}

static void c2q_touch_say(const char *format, ...) __printflike(1, 2);

static void
c2q_touch_say(const char *format, ...)
{
	char line[320];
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

static uint64_t
c2q_micros_now(void)
{
	uint64_t ns;

	absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
	return ns / 1000ULL;
}

static inline uint32_t
c2q_reg_rd(vm_offset_t base, uint32_t offset)
{
	uint32_t v = *(volatile uint32_t *)(base + offset);
	__builtin_arm_dsb(0xf);
	return v;
}

static inline void
c2q_reg_wr(vm_offset_t base, uint32_t offset, uint32_t val)
{
	__builtin_arm_dsb(0xf);
	*(volatile uint32_t *)(base + offset) = val;
	__builtin_arm_dsb(0xf);
}

/* SM8250 TLMM pin config: [1:0]=pull, [5:2]=func, [8:6]=drv, [9]=oe; IN_OUT at +0x04. */
static void
c2q_tlmm_config_pin(vm_offset_t base, uint32_t pin, uint32_t func, uint32_t pull,
    uint32_t drv, bool out_en, bool out_high)
{
	if (base == 0 || pin >= 181u) {
		return;
	}
	uint32_t cfg_off = pin * 0x1000u;
	uint32_t io_off = cfg_off + 0x04u;
	uint32_t cur = c2q_reg_rd(base, cfg_off);
	uint32_t val = (cur & ~0x3ffu) | (pull & 0x3u) | ((func & 0xfu) << 2) |
	    ((drv & 0x7u) << 6) | (out_en ? (1u << 9) : 0u);

	if (out_en && func == 0u) {
		c2q_reg_wr(base, io_off, out_high ? 0x2u : 0x0u);
	}
	c2q_reg_wr(base, cfg_off, val);
}

static bool
c2q_tlmm_get_in(vm_offset_t base, uint32_t pin)
{
	if (base == 0 || pin >= 181u) {
		return false;
	}
	return (c2q_reg_rd(base, pin * 0x1000u + 0x04u) & 1u) != 0;
}

/* ---- Open-drain GPIO bitbang I2C (~350 kHz Fast Mode, clock-stretching safe) ---- */
/* Precomputed SM8250 TLMM config words (func=0, pull=3 PU, drv=1 4mA; OE bit 9).
 * Pin IN_OUT (+0x04) is cleared to 0 once in bus_recover so OE=1 always drives low
 * without read-modify-write + double DSB on every single bit transition. */
#define C2Q_TLMM_OD_IN          (3u | (1u << 6))
#define C2Q_TLMM_OD_LOW         (3u | (1u << 6) | (1u << 9))

static inline void
c2q_tlmm_set_od(vm_offset_t base, uint32_t pin, bool high)
{
	*(volatile uint32_t *)(base + pin * 0x1000u) = high ? C2Q_TLMM_OD_IN : C2Q_TLMM_OD_LOW;
	__builtin_arm_dsb(0xf);
}

static void
c2q_i2c_sda(vm_offset_t base, uint32_t sda_pin, bool high)
{
	c2q_tlmm_set_od(base, sda_pin, high);
}

static bool
c2q_i2c_scl_high(vm_offset_t base, uint32_t scl_pin)
{
	c2q_tlmm_set_od(base, scl_pin, true);
	for (uint32_t i = 0; i < 500u; i++) {
		if (c2q_tlmm_get_in(base, scl_pin)) {
			c2q_udelay(1u);
			return true;
		}
		c2q_udelay(1u);
	}
	return c2q_tlmm_get_in(base, scl_pin);
}

static void
c2q_i2c_scl_low(vm_offset_t base, uint32_t scl_pin)
{
	c2q_tlmm_set_od(base, scl_pin, false);
	c2q_udelay(1u);
}

static void
c2q_i2c_stop(vm_offset_t base, uint32_t sda_pin, uint32_t scl_pin)
{
	c2q_i2c_sda(base, sda_pin, false);
	c2q_udelay(1u);
	(void)c2q_i2c_scl_high(base, scl_pin);
	c2q_i2c_sda(base, sda_pin, true);
	c2q_udelay(1u);
}

static void
c2q_i2c_bus_recover(vm_offset_t base, uint32_t sda_pin, uint32_t scl_pin)
{
	/* Pre-clear output latches once so open-drain OE=1 always pulls low. */
	c2q_reg_wr(base, sda_pin * 0x1000u + 0x04u, 0u);
	c2q_reg_wr(base, scl_pin * 0x1000u + 0x04u, 0u);
	c2q_i2c_sda(base, sda_pin, true);
	(void)c2q_i2c_scl_high(base, scl_pin);
	if (c2q_tlmm_get_in(base, sda_pin)) {
		return;
	}
	for (uint32_t i = 0; i < 9u; i++) {
		c2q_i2c_scl_low(base, scl_pin);
		c2q_udelay(3u);
		(void)c2q_i2c_scl_high(base, scl_pin);
		if (c2q_tlmm_get_in(base, sda_pin)) {
			break;
		}
	}
	c2q_i2c_stop(base, sda_pin, scl_pin);
}

static bool
c2q_i2c_start(vm_offset_t base, uint32_t sda_pin, uint32_t scl_pin)
{
	c2q_i2c_sda(base, sda_pin, true);
	if (!c2q_i2c_scl_high(base, scl_pin) || !c2q_tlmm_get_in(base, sda_pin)) {
		return false;
	}
	c2q_i2c_sda(base, sda_pin, false);
	c2q_udelay(1u);
	c2q_i2c_scl_low(base, scl_pin);
	return true;
}

static bool
c2q_i2c_tx_byte(vm_offset_t base, uint32_t sda_pin, uint32_t scl_pin, uint8_t b)
{
	for (int bit = 7; bit >= 0; bit--) {
		c2q_i2c_sda(base, sda_pin, ((b >> bit) & 1u) != 0);
		c2q_udelay(1u);
		if (!c2q_i2c_scl_high(base, scl_pin)) {
			c2q_i2c_scl_low(base, scl_pin);
			return false;
		}
		c2q_i2c_scl_low(base, scl_pin);
	}
	c2q_i2c_sda(base, sda_pin, true);
	c2q_udelay(1u);
	if (!c2q_i2c_scl_high(base, scl_pin)) {
		c2q_i2c_scl_low(base, scl_pin);
		return false;
	}
	bool ack = !c2q_tlmm_get_in(base, sda_pin);
	c2q_i2c_scl_low(base, scl_pin);
	return ack;
}

static bool
c2q_i2c_rx_byte(vm_offset_t base, uint32_t sda_pin, uint32_t scl_pin, bool send_ack, uint8_t *out_val)
{
	uint8_t val = 0;

	c2q_i2c_sda(base, sda_pin, true);
	for (int bit = 7; bit >= 0; bit--) {
		c2q_udelay(1u);
		if (!c2q_i2c_scl_high(base, scl_pin)) {
			c2q_i2c_scl_low(base, scl_pin);
			c2q_i2c_sda(base, sda_pin, true);
			return false;
		}
		if (c2q_tlmm_get_in(base, sda_pin)) {
			val |= (uint8_t)(1u << bit);
		}
		c2q_i2c_scl_low(base, scl_pin);
	}
	c2q_i2c_sda(base, sda_pin, !send_ack);
	c2q_udelay(1u);
	bool ok = c2q_i2c_scl_high(base, scl_pin);
	c2q_i2c_scl_low(base, scl_pin);
	c2q_i2c_sda(base, sda_pin, true);
	if (!ok) {
		return false;
	}
	*out_val = val;
	return true;
}

static bool
c2q_i2c_ack_probe(vm_offset_t base, uint32_t sda_pin, uint32_t scl_pin, uint8_t slave7)
{
	if (!c2q_i2c_start(base, sda_pin, scl_pin)) {
		return false;
	}
	bool ack = c2q_i2c_tx_byte(base, sda_pin, scl_pin, (uint8_t)((slave7 << 1) | 0u));
	c2q_i2c_stop(base, sda_pin, scl_pin);
	return ack;
}

static bool
c2q_i2c_write(vm_offset_t base, uint32_t sda_pin, uint32_t scl_pin, uint8_t slave7,
    const uint8_t *bytes, uint32_t len)
{
	if (len == 0 || !c2q_i2c_start(base, sda_pin, scl_pin)) {
		return false;
	}
	bool ok = c2q_i2c_tx_byte(base, sda_pin, scl_pin, (uint8_t)((slave7 << 1) | 0u));
	for (uint32_t i = 0; ok && i < len; i++) {
		ok = c2q_i2c_tx_byte(base, sda_pin, scl_pin, bytes[i]);
	}
	c2q_i2c_stop(base, sda_pin, scl_pin);
	return ok;
}

static bool
c2q_i2c_read_reg(vm_offset_t base, uint32_t sda_pin, uint32_t scl_pin, uint8_t slave7,
    uint8_t reg, uint8_t *out, uint32_t out_len)
{
	if (out_len == 0 || !c2q_i2c_start(base, sda_pin, scl_pin)) {
		return false;
	}
	bool ok = c2q_i2c_tx_byte(base, sda_pin, scl_pin, (uint8_t)((slave7 << 1) | 0u)) &&
	    c2q_i2c_tx_byte(base, sda_pin, scl_pin, reg);
	if (!ok || !c2q_i2c_start(base, sda_pin, scl_pin) ||
	    !c2q_i2c_tx_byte(base, sda_pin, scl_pin, (uint8_t)((slave7 << 1) | 1u))) {
		c2q_i2c_stop(base, sda_pin, scl_pin);
		return false;
	}
	for (uint32_t i = 0; i < out_len; i++) {
		if (!c2q_i2c_rx_byte(base, sda_pin, scl_pin, i + 1u < out_len, &out[i])) {
			c2q_i2c_stop(base, sda_pin, scl_pin);
			return false;
		}
	}
	c2q_i2c_stop(base, sda_pin, scl_pin);
	return true;
}

/* ---- S2DOS05 fallback power check (ONLY called if 0x48 NACKs) ---- */

static bool
c2q_try_enable_s2dos05_touch_rails(void)
{
	uint8_t dev_id = 0, en = 0, ldo2 = 0, ldo3 = 0;

	tlmm_south = ml_io_map(C2Q_TLMM_SOUTH_PHYS, C2Q_TLMM_TILE_SIZE);
	if (tlmm_south == 0) {
		c2q_touch_say("c2q_touch: cannot map TLMM SOUTH for s2dos05\n");
		return false;
	}
	c2q_i2c_bus_recover(tlmm_south, C2Q_S2DOS_SDA_GPIO, C2Q_S2DOS_SCL_GPIO);
	if (!c2q_i2c_read_reg(tlmm_south, C2Q_S2DOS_SDA_GPIO, C2Q_S2DOS_SCL_GPIO,
	    C2Q_S2DOS_ADDR, S2DOS05_REG_DEV_ID, &dev_id, 1u) ||
	    !c2q_i2c_read_reg(tlmm_south, C2Q_S2DOS_SDA_GPIO, C2Q_S2DOS_SCL_GPIO,
	    C2Q_S2DOS_ADDR, S2DOS05_REG_EN, &en, 1u)) {
		c2q_touch_say("c2q_touch: s2dos05@0x60 read failed (gpio62=%u gpio63=%u)\n",
		    (unsigned)c2q_tlmm_get_in(tlmm_south, C2Q_S2DOS_SDA_GPIO),
		    (unsigned)c2q_tlmm_get_in(tlmm_south, C2Q_S2DOS_SCL_GPIO));
		return false;
	}
	(void)c2q_i2c_read_reg(tlmm_south, C2Q_S2DOS_SDA_GPIO, C2Q_S2DOS_SCL_GPIO,
	    C2Q_S2DOS_ADDR, S2DOS05_REG_LDO2_CFG, &ldo2, 1u);
	(void)c2q_i2c_read_reg(tlmm_south, C2Q_S2DOS_SDA_GPIO, C2Q_S2DOS_SCL_GPIO,
	    C2Q_S2DOS_ADDR, S2DOS05_REG_LDO3_CFG, &ldo3, 1u);
	c2q_touch_say("c2q_touch: s2dos05@0x60 dev_id=%#x en=%#x ldo2_cfg=%#x ldo3_cfg=%#x\n",
	    dev_id, en, ldo2, ldo3);

	if ((en & (S2DOS05_EN_LDO2 | S2DOS05_EN_LDO3)) == (S2DOS05_EN_LDO2 | S2DOS05_EN_LDO3)) {
		return true;
	}
	/* Enable DVDD (LDO2) first, 2 ms later AVDD (LDO3), preserving all OLED rails. */
	uint8_t step1[2] = { S2DOS05_REG_EN, (uint8_t)(en | S2DOS05_EN_LDO2) };
	uint8_t step2[2] = { S2DOS05_REG_EN, (uint8_t)(en | S2DOS05_EN_LDO2 | S2DOS05_EN_LDO3) };

	if (!c2q_i2c_write(tlmm_south, C2Q_S2DOS_SDA_GPIO, C2Q_S2DOS_SCL_GPIO, C2Q_S2DOS_ADDR, step1, 2u)) {
		c2q_touch_say("c2q_touch: s2dos05 LDO2 enable failed\n");
		return false;
	}
	delay_for_interval(2u, NSEC_PER_MSEC);
	if (!c2q_i2c_write(tlmm_south, C2Q_S2DOS_SDA_GPIO, C2Q_S2DOS_SCL_GPIO, C2Q_S2DOS_ADDR, step2, 2u)) {
		c2q_touch_say("c2q_touch: s2dos05 LDO3 enable failed\n");
		return false;
	}
	c2q_touch_say("c2q_touch: s2dos05 enabled LDO2+LDO3 (en %#x -> %#x), waiting 40 ms\n", en, step2[1]);
	delay_for_interval(40u, NSEC_PER_MSEC);
	return true;
}

/* ---- S6SY79A event state & decoding ---- */

static struct {
	bool down[SEC_TS_MAX_FINGERS];
	uint32_t last_x[SEC_TS_MAX_FINGERS];
	uint32_t last_y[SEC_TS_MAX_FINGERS];
	uint32_t polls;
	uint32_t events;
	uint32_t coords;
	uint32_t bad;
	uint32_t logged;
	uint32_t last_rx, last_ry;
} c2q_ts;

static bool
tsp_cmd(uint8_t cmd)
{
	return c2q_i2c_write(tlmm_north, C2Q_TSP_SDA_GPIO, C2Q_TSP_SCL_GPIO, C2Q_TSP_ADDR, &cmd, 1u);
}

static bool
tsp_read(uint8_t reg, uint8_t *out, uint32_t len)
{
	return c2q_i2c_read_reg(tlmm_north, C2Q_TSP_SDA_GPIO, C2Q_TSP_SCL_GPIO, C2Q_TSP_ADDR, reg, out, len);
}

static void
c2q_handle_event(const uint8_t *e)
{
	uint8_t eid;

	if (e[0] == 0u) {
		return;
	}
	c2q_ts.events++;
	eid = e[0] & 0x03u;
	if (eid == SEC_TS_EID_INVALID) {
		c2q_ts.bad++;
		(void)tsp_cmd(SEC_TS_CMD_CLEAR_EVENT_STACK);
		return;
	}
	if (eid != SEC_TS_EID_COORDINATE) {
		return;
	}

	uint32_t tid_raw = (uint32_t)((e[0] >> 2) & 0x0fu);
	uint32_t action = (uint32_t)((e[0] >> 6) & 0x03u);

	if (tid_raw == 0u || tid_raw > SEC_TS_MAX_FINGERS) {
		return;
	}
	uint32_t tid = tid_raw - 1u;
	uint32_t rx = ((uint32_t)e[1] << 4) | ((uint32_t)(e[3] >> 4) & 0x0fu);
	uint32_t ry = ((uint32_t)e[2] << 4) | ((uint32_t)e[3] & 0x0fu);

	if (rx > SEC_TS_MAX_COORD) {
		rx = SEC_TS_MAX_COORD;
	}
	if (ry > SEC_TS_MAX_COORD) {
		ry = SEC_TS_MAX_COORD;
	}
	if (c2q_touch_flip & 1u) {
		rx = SEC_TS_MAX_COORD - rx;
	}
	if (c2q_touch_flip & 2u) {
		ry = SEC_TS_MAX_COORD - ry;
	}
	uint32_t nx = (rx * 65535u) / SEC_TS_MAX_COORD;
	uint32_t ny = (ry * 65535u) / SEC_TS_MAX_COORD;

	c2q_ts.coords++;
	c2q_ts.last_rx = rx;
	c2q_ts.last_ry = ry;

	if (action == SEC_TS_ACTION_PRESS) {
		uint32_t type = c2q_ts.down[tid] ? ANNIBALE_TOUCH_MOVE : ANNIBALE_TOUCH_DOWN;
		c2q_ts.down[tid] = true;
		c2q_ts.last_x[tid] = nx;
		c2q_ts.last_y[tid] = ny;
		if (type == ANNIBALE_TOUCH_DOWN && c2q_ts.logged < 12u) {
			c2q_ts.logged++;
			c2q_touch_say("c2q_touch: DOWN f=%u raw=(%u,%u) norm=(%u,%u)\n", tid, rx, ry, nx, ny);
		}
		c2q_cpufreq_touch();
		annibale_touch_post(type, tid, nx, ny);
	} else if (action == SEC_TS_ACTION_MOVE) {
		uint32_t type = c2q_ts.down[tid] ? ANNIBALE_TOUCH_MOVE : ANNIBALE_TOUCH_DOWN;
		c2q_ts.down[tid] = true;
		c2q_ts.last_x[tid] = nx;
		c2q_ts.last_y[tid] = ny;
		c2q_cpufreq_touch();
		annibale_touch_post(type, tid, nx, ny);
	} else if (action == SEC_TS_ACTION_RELEASE) {
		if (c2q_ts.down[tid]) {
			c2q_ts.down[tid] = false;
			if (c2q_ts.logged < 12u) {
				c2q_ts.logged++;
				c2q_touch_say("c2q_touch: UP   f=%u raw=(%u,%u) norm=(%u,%u)\n", tid, rx, ry, nx, ny);
			}
			annibale_touch_post(ANNIBALE_TOUCH_UP, tid, nx, ny);
		}
	}
}

static bool
c2q_any_finger_down(void)
{
	for (uint32_t i = 0; i < SEC_TS_MAX_FINGERS; i++) {
		if (c2q_ts.down[i]) {
			return true;
		}
	}
	return false;
}

static void
c2q_poll_events(void)
{
	static uint8_t batch[SEC_TS_MAX_LEFT * SEC_TS_EVENT_SIZE];
	uint8_t first[SEC_TS_EVENT_SIZE];

	c2q_ts.polls++;
	if (!tsp_read(SEC_TS_READ_ONE_EVENT, first, SEC_TS_EVENT_SIZE)) {
		c2q_ts.bad++;
		return;
	}
	if (first[0] == 0u) {
		return;
	}
	if ((first[0] & 0x03u) == SEC_TS_EID_INVALID) {
		c2q_ts.bad++;
		(void)tsp_cmd(SEC_TS_CMD_CLEAR_EVENT_STACK);
		return;
	}

	uint32_t left = (uint32_t)(first[7] & 0x1fu);
	c2q_handle_event(first);
	if (left == 0u) {
		return;
	}
	if (left > SEC_TS_MAX_LEFT) {
		left = SEC_TS_MAX_LEFT;
	}
	if (!tsp_read(SEC_TS_READ_ALL_EVENT, batch, left * SEC_TS_EVENT_SIZE)) {
		c2q_ts.bad++;
		(void)tsp_cmd(SEC_TS_CMD_CLEAR_EVENT_STACK);
		return;
	}
	for (uint32_t i = 0; i < left; i++) {
		c2q_handle_event(&batch[i * SEC_TS_EVENT_SIZE]);
	}
}

void
c2q_touch_display_power(bool on)
{
	__atomic_store_n(&c2q_panel_off, !on, __ATOMIC_RELEASE);
	if (on) {
		thread_wakeup((event_t)&c2q_panel_off);
	}
}

static void
c2q_touch_thread(void *parameter __unused, wait_result_t result __unused)
{
	uint32_t poll_us = C2Q_TOUCH_DEFAULT_POLL_US;
	uint8_t dev_id[5] = { 0 }, boot_st = 0, func[2] = { 0 };
	bool ack = false, ever_irq = false;
	uint64_t last_poll_us, last_status_us, last_active_us = 0, reads = 0, read_us_total = 0;
	nanoseconds_to_absolutetime(1000ULL, &c2q_ticks_per_us);

	(void)PE_parse_boot_argn("touch_poll_us", &poll_us, sizeof(poll_us));
	if (poll_us < 1000u) {
		poll_us = 1000u;
	} else if (poll_us > 20000u) {
		poll_us = 20000u;
	}
	(void)PE_parse_boot_argn("touch_flip", &c2q_touch_flip, sizeof(c2q_touch_flip));
	(void)PE_parse_boot_argn("touch_lat", &c2q_touch_lat, sizeof(c2q_touch_lat));

	tlmm_north = ml_io_map(C2Q_TLMM_NORTH_PHYS, C2Q_TLMM_TILE_SIZE);
	if (tlmm_north == 0) {
		c2q_touch_say("c2q_touch: cannot map TLMM NORTH %#lx\n", C2Q_TLMM_NORTH_PHYS);
		thread_terminate(current_thread());
		return;
	}

	/* Configure ATTN IRQ as input (no pull, external 1.8V pull-up per live.dtb) and release I2C pins. */
	c2q_tlmm_config_pin(tlmm_north, C2Q_TSP_IRQ_GPIO, 0u, 0u, 0u, false, false);
	c2q_i2c_bus_recover(tlmm_north, C2Q_TSP_SDA_GPIO, C2Q_TSP_SCL_GPIO);
	c2q_touch_say("c2q_touch: TLMM NORTH=%#lx lines sda(g12)=%u scl(g13)=%u irq(g15)=%u\n",
	    C2Q_TLMM_NORTH_PHYS,
	    (unsigned)c2q_tlmm_get_in(tlmm_north, C2Q_TSP_SDA_GPIO),
	    (unsigned)c2q_tlmm_get_in(tlmm_north, C2Q_TSP_SCL_GPIO),
	    (unsigned)c2q_tlmm_get_in(tlmm_north, C2Q_TSP_IRQ_GPIO));

	ack = c2q_i2c_ack_probe(tlmm_north, C2Q_TSP_SDA_GPIO, C2Q_TSP_SCL_GPIO, C2Q_TSP_ADDR);
	if (!ack) {
		c2q_touch_say("c2q_touch: 0x48 NACK on initial probe; checking s2dos05 touch rails\n");
		if (c2q_try_enable_s2dos05_touch_rails()) {
			c2q_i2c_bus_recover(tlmm_north, C2Q_TSP_SDA_GPIO, C2Q_TSP_SCL_GPIO);
			ack = c2q_i2c_ack_probe(tlmm_north, C2Q_TSP_SDA_GPIO, C2Q_TSP_SCL_GPIO, C2Q_TSP_ADDR);
		}
	}
	if (!ack) {
		c2q_touch_say("c2q_touch: S6SY79A@0x48 still NACK (sda=%u scl=%u irq=%u); giving up\n",
		    (unsigned)c2q_tlmm_get_in(tlmm_north, C2Q_TSP_SDA_GPIO),
		    (unsigned)c2q_tlmm_get_in(tlmm_north, C2Q_TSP_SCL_GPIO),
		    (unsigned)c2q_tlmm_get_in(tlmm_north, C2Q_TSP_IRQ_GPIO));
		thread_terminate(current_thread());
		return;
	}

	if (!tsp_read(SEC_TS_READ_DEVICE_ID, dev_id, sizeof(dev_id))) {
		c2q_touch_say("c2q_touch: DEVICE_ID read failed\n");
		thread_terminate(current_thread());
		return;
	}
	for (uint32_t tries = 0; tries < 10u; tries++) {
		if (tsp_read(SEC_TS_READ_BOOT_STATUS, &boot_st, 1u) && boot_st == SEC_TS_BS_APPLICATION) {
			break;
		}
		delay_for_interval(10u, NSEC_PER_MSEC);
	}
	(void)tsp_read(SEC_TS_READ_TOUCH_FUNC, func, sizeof(func));
	c2q_touch_say("c2q_touch: S6SY79A probe OK id=%02x %02x %02x %02x %02x boot_status=%#x func=%02x %02x irq=%u\n",
	    dev_id[0], dev_id[1], dev_id[2], dev_id[3], dev_id[4], boot_st, func[0], func[1],
	    (unsigned)c2q_tlmm_get_in(tlmm_north, C2Q_TSP_IRQ_GPIO));

	if (boot_st != SEC_TS_BS_APPLICATION) {
		c2q_touch_say("c2q_touch: chip not in application mode (boot_status=%#x); giving up\n", boot_st);
		thread_terminate(current_thread());
		return;
	}

	(void)tsp_cmd(SEC_TS_CMD_CLEAR_EVENT_STACK);
	delay_for_interval(2u, NSEC_PER_MSEC);
	bool sense_ok = tsp_cmd(SEC_TS_CMD_SENSE_ON);
	delay_for_interval(5u, NSEC_PER_MSEC);
	c2q_touch_say("c2q_touch: SENSE_ON %s; polling every %u us (flip=%u)\n",
	    sense_ok ? "OK" : "NACK", poll_us, c2q_touch_flip);

	last_poll_us = last_status_us = c2q_micros_now();
	for (;;) {
		uint64_t looked = c2q_micros_now();
		bool irq_low = !c2q_tlmm_get_in(tlmm_north, C2Q_TSP_IRQ_GPIO);
		bool do_poll = irq_low;

		if (irq_low) {
			ever_irq = true;
		} else if (!__atomic_load_n(&c2q_panel_off, __ATOMIC_ACQUIRE) &&
		    looked - last_poll_us >= (ever_irq ? 50000ULL : (uint64_t)C2Q_TOUCH_FALLBACK_US)) {
			do_poll = true;
		}

		if (do_poll) {
			c2q_poll_events();
			uint64_t done = c2q_micros_now();
			last_poll_us = done;
			if (irq_low || c2q_any_finger_down()) {
				last_active_us = done;
			}
			reads++;
			read_us_total += (done - looked);
			if (c2q_touch_lat != 0u && irq_low) {
				annibale_tl("tl: c seen %llu read %llu\n", looked, done);
			}
			looked = done;
		}

		if (looked - last_status_us >= 60000000ULL) {
			last_status_us = looked;
			c2q_touch_say("c2q_touch: %u polls, %u events, %u coords (%u bad), last=(%u,%u), irq=%s, avg=%llu us\n",
			    c2q_ts.polls, c2q_ts.events, c2q_ts.coords, c2q_ts.bad,
			    c2q_ts.last_rx, c2q_ts.last_ry,
			    c2q_tlmm_get_in(tlmm_north, C2Q_TSP_IRQ_GPIO) ? "high" : "low",
			    reads ? read_us_total / reads : 0ULL);
		}

		if (__atomic_load_n(&c2q_panel_off, __ATOMIC_ACQUIRE) && !c2q_any_finger_down()) {
			assert_wait_timeout((event_t)&c2q_panel_off, THREAD_UNINT, C2Q_TOUCH_PANEL_OFF_MS, NSEC_PER_MSEC);
			if (!__atomic_load_n(&c2q_panel_off, __ATOMIC_ACQUIRE)) {
				thread_wakeup((event_t)&c2q_panel_off);
			}
			thread_block(THREAD_CONTINUE_NULL);
		} else {
			uint32_t sleep_us;
			if (c2q_any_finger_down() || (last_active_us != 0ULL && looked - last_active_us < 100000ULL)) {
				sleep_us = C2Q_TOUCH_ACTIVE_POLL_US;
			} else if (looked - last_active_us >= C2Q_TOUCH_IDLE_AFTER_US) {
				sleep_us = C2Q_TOUCH_IDLE_POLL_US;
			} else {
				sleep_us = poll_us;
			}
			delay_for_interval(sleep_us, NSEC_PER_USEC);
		}
	}
}

void
c2q_touch_init(void)
{
	uint32_t enabled = 0;
	thread_t thread;

	if (!annibale_platform_is_c2q()) {
		return;
	}
	if (!PE_parse_boot_argn("touchscreen", &enabled, sizeof(enabled)) || enabled == 0u) {
		return;
	}
	if (kernel_thread_start_priority(c2q_touch_thread, NULL, 92, &thread) == KERN_SUCCESS) {
		thread_deallocate(thread);
	}
}
