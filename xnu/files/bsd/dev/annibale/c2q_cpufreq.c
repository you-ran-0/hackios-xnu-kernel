/*
 * Hardware CPU frequency scaling & thermal guard for Samsung Galaxy Note 20 Ultra 5G
 * (SM-N9860 / c2q, Snapdragon 865+ / SM8250-AB): qcom,cpufreq-hw-epss + TSENS v2.4.
 *
 * Verified from live.dtb (/soc/qcom,cpufreq-hw, /soc/tsens@c222000, /soc/thermal-zones)
 * and mainline Linux drivers/cpufreq/qcom-cpufreq-hw.c:
 *   - EPSS Domain 0 (Silver, phys_id 0x000..0x300, A55, <= 1.80 GHz): 0x18591000
 *   - EPSS Domain 1 (Gold,   phys_id 0x400..0x600, A77, <= 2.42 GHz): 0x18592000
 *   - EPSS Domain 2 (Prime,  phys_id 0x700,        A77, <= 3.09 GHz): 0x18593000
 *   - EPSS registers: ENABLE=0x00 (skip-enable-check per DT), DOMAIN_STATE=0x20,
 *                     FREQ_LUT=0x100 (row stride 4, LVAL=data&0xff, khz=LVAL*19200),
 *                     PERF_STATE=0x320 (LUT index 0..N-1).
 *   - TSENS v2.4 TM:  tsens0=0x0c263000 (Silver 1..4, CPUSS 5..6, Gold+Prime 7..14, GPU0 15),
 *                     tsens1=0x0c265000 (DDR 3, GPU1 8).
 *
 * Boot-args (active only when annibale_platform_is_c2q()):
 *   cpufreq=2 : read-only diagnostics (dumps LUTs, active freq, chain_mhz(), TSENS every 30s)
 *   cpufreq=1 : dynamic governor (50 ms tick, 80% busy target, 200 ms down-hysteresis,
 *               300 ms touch boost, TSENS thermal guard HOT=85C / REL=78C / CUT=92C)
 *   cpufreq=3 : ceiling mode under the same TSENS thermal guard
 *   cpufreq_mhz=N : optional global MHz ceiling cap
 */
#include <kern/clock.h>
#include <kern/sched_prim.h>
#include <kern/thread.h>
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <machine/machine_routines.h>
#include <os/atomic_private.h>
#include <pexpert/pexpert.h>
#include <sys/annibale_input.h>
#include <sys/systm.h>

#define C2Q_RPMH_IMPL
#include "c2q_rpmh.inc"

extern vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
extern void loader_log_line(const char *line);
extern bool disable_serial_output;
extern bool disable_kprintf_output;
extern bool ml_cpu_idle_time(int cpu_id, uint64_t *idle);

#define C2Q_DOMAINS             3u
#define C2Q_MAX_LEVELS          40u
#define C2Q_MAX_CORES           8u

#define EPSS_SIZE               0x1000UL
#define EPSS_REG_ENABLE         0x000UL
#define EPSS_REG_DOMAIN_STATE   0x020UL
#define EPSS_REG_FREQ_LUT       0x100UL
#define EPSS_REG_PERF_STATE     0x320UL
#define EPSS_LUT_STRIDE         4UL
#define EPSS_XO_KHZ             19200u

#define C2Q_TSENS0_TM_PHYS      0x0c263000UL
#define C2Q_TSENS1_TM_PHYS      0x0c265000UL
#define C2Q_TSENS_TM_SIZE       0x200UL
#define C2Q_TSENS_STATUS(s)     (0xa0UL + 4UL * (s))
#define C2Q_TSENS_VALID         (1u << 21)
#define C2Q_TSENS_STALE_MS      200ULL
#define C2Q_TSENS_MAX_SENSORS   16u
#define C2Q_NO_READING          (-10000)

#define C2Q_TICK_MS             50u
#define C2Q_DOWN_MS             300u
#define C2Q_BOOST_MS            1500u
#define C2Q_BOOT_BOOST_MS       15000u
#define C2Q_BUSY_TARGET         650u
#define C2Q_REPORT_MS           30000u

/* Stay strictly below SM8250 hardware LMh (~85 C cliff that slashes Gold to 1056 MHz). */
#define C2Q_HOT_TENTHS          790     /* 79.0 C: step down 1 level every HOT_TICKS */
#define C2Q_RELEASE_TENTHS      740     /* 74.0 C: step up 1 level every RISE_TICKS */
#define C2Q_CUT_TENTHS          880     /* 88.0 C (or no valid reading): immediate floor */
#define C2Q_HOT_TICKS           2u      /* 100 ms per gentle step down */
#define C2Q_RISE_TICKS          4u      /* 200 ms per step up */

static const struct {
	const char *name;
	vm_offset_t epss_phys;
	uint32_t tsens_first;
	uint32_t tsens_last;
	uint32_t default_ceil_mhz;
	uint32_t boost_mhz;
} c2q_dom_cfg[C2Q_DOMAINS] = {
	/* Silver capped cool (1344 MHz) to save die thermal budget for big/Prime UI encode. */
	{ "Silver", 0x18591000UL, 1u,  4u, 1344u, 1171u },
	{ "Gold",   0x18592000UL, 7u, 14u, 2150u, 2054u },
	{ "Prime",  0x18593000UL, 7u, 14u, 3091u, 2841u },
};

static struct {
	bool ours;
	bool known;
	vm_offset_t base;
	uint32_t count;
	uint32_t key[C2Q_MAX_LEVELS];   /* raw LUT index written to REG_PERF_STATE */
	uint32_t khz[C2Q_MAX_LEVELS];
	uint32_t boot;
	uint32_t ceiling;
	uint32_t boost;
	uint32_t now;
	uint32_t limit;
	uint32_t hot_step_ticks;
	uint32_t cool_ticks;
	uint64_t low_since;
	uint32_t changes;
	uint32_t hot_ticks;
	uint32_t peak_busy;
	uint64_t busy_sum;
	uint32_t busy_ticks;
	int32_t last_temp;
	int32_t peak_temp;
} c2q_dom[C2Q_DOMAINS];

static int32_t c2q_hot_tenths = C2Q_HOT_TENTHS;

static vm_offset_t c2q_tsens0_base;
static vm_offset_t c2q_tsens1_base;
static uint64_t c2q_tsens_seen[2][C2Q_TSENS_MAX_SENSORS];
static uint64_t c2q_touch_at;
static uint64_t c2q_boot_until;
static uint32_t c2q_cf_mode;
static bool c2q_governing;

static void c2q_cf_say(const char *format, ...) __printflike(1, 2);

static void
c2q_cf_say(const char *format, ...)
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

static inline uint32_t
epss_rd(vm_offset_t base, vm_offset_t off)
{
	return *(volatile uint32_t *)(base + off);
}

static inline void
epss_wr(vm_offset_t base, vm_offset_t off, uint32_t val)
{
	__builtin_arm_dsb(0xf);
	*(volatile uint32_t *)(base + off) = val;
	__builtin_arm_dsb(0xf);
}

static uint32_t
c2q_chain_mhz(void)
{
	uint64_t x = 0, start, nanos;
	boolean_t enabled = ml_set_interrupts_enabled(FALSE);

	start = mach_absolute_time();
	for (uint32_t i = 0; i < 10000u; i++) {
		__asm__ volatile (".rept 1000\n\tadd %0, %0, #1\n\t.endr" : "+r"(x));
	}
	absolutetime_to_nanoseconds(mach_absolute_time() - start, &nanos);
	ml_set_interrupts_enabled(enabled);
	return nanos ? (uint32_t)(10000000ULL * 1000ULL / nanos) : 0u;
}

static uint32_t
c2q_phys_id_to_domain(uint64_t phys_id)
{
	uint32_t core = (uint32_t)((phys_id >> 8) & 0xffULL);

	if (core <= 3u) {
		return 0u;      /* Silver: cpu0..3 */
	}
	if (core <= 6u) {
		return 1u;      /* Gold: cpu4..6 */
	}
	return 2u;              /* Prime: cpu7 */
}

static bool
c2q_tsens_range_max(uint32_t bank, uint32_t first, uint32_t last, int32_t *tenths)
{
	vm_offset_t base = (bank == 0u) ? c2q_tsens0_base : c2q_tsens1_base;
	uint64_t ns, now_ms;
	bool any = false;

	if (base == 0 || last >= C2Q_TSENS_MAX_SENSORS) {
		return false;
	}
	absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
	now_ms = (ns / NSEC_PER_MSEC) & 0xffffffffffffULL;

	for (uint32_t s = first; s <= last; s++) {
		uint32_t status = *(volatile uint32_t *)(base + C2Q_TSENS_STATUS(s));
		uint64_t seen = os_atomic_load(&c2q_tsens_seen[bank][s], relaxed);
		int32_t t = (int32_t)(status << 20) >> 20;

		if (status & C2Q_TSENS_VALID) {
			os_atomic_store(&c2q_tsens_seen[bank][s], (now_ms << 16) | (uint16_t)(int16_t)t, relaxed);
		} else if (seen == 0ULL || now_ms - (seen >> 16) > C2Q_TSENS_STALE_MS) {
			continue;
		} else {
			t = (int16_t)(uint16_t)seen;
		}
		if (!any || t > *tenths) {
			*tenths = t;
			any = true;
		}
	}
	return any;
}

static uint32_t
c2q_epss_current_khz(uint32_t d)
{
	if (c2q_dom[d].base == 0) {
		return 0u;
	}
	uint32_t st = epss_rd(c2q_dom[d].base, EPSS_REG_DOMAIN_STATE);
	return (st & 0xffu) * EPSS_XO_KHZ;
}

static void
c2q_epss_probe_domain(uint32_t d, uint32_t cap_mhz)
{
	__typeof__(c2q_dom[0]) *pd = &c2q_dom[d];
	char list[220];
	int at = 0;
	uint32_t prev_lval = 0, en_reg, perf_idx, cur_khz;

	pd->base = ml_io_map(c2q_dom_cfg[d].epss_phys, EPSS_SIZE);
	if (pd->base == 0) {
		c2q_cf_say("c2q_cpufreq: cannot map EPSS domain %u (%s) at %#lx\n",
		    d, c2q_dom_cfg[d].name, c2q_dom_cfg[d].epss_phys);
		return;
	}
	en_reg = epss_rd(pd->base, EPSS_REG_ENABLE);
	perf_idx = epss_rd(pd->base, EPSS_REG_PERF_STATE) & 0xffu;
	cur_khz = c2q_epss_current_khz(d);

	pd->count = 0;
	for (uint32_t i = 0; i < C2Q_MAX_LEVELS; i++) {
		uint32_t data = epss_rd(pd->base, EPSS_REG_FREQ_LUT + i * EPSS_LUT_STRIDE);
		uint32_t lval = data & 0xffu;

		if (lval == 0u || (i > 0u && lval == prev_lval)) {
			break;
		}
		prev_lval = lval;
		uint32_t khz = lval * EPSS_XO_KHZ;
		uint32_t j = pd->count++;
		for (; j > 0u && pd->khz[j - 1u] > khz; j--) {
			pd->khz[j] = pd->khz[j - 1u];
			pd->key[j] = pd->key[j - 1u];
		}
		pd->khz[j] = khz;
		pd->key[j] = i;
	}

	if (pd->count == 0u) {
		c2q_cf_say("c2q_cpufreq: domain %u (%s) en=%#x empty LUT\n", d, c2q_dom_cfg[d].name, en_reg);
		return;
	}

	list[0] = '\0';
	for (uint32_t i = 0; i < pd->count && at < (int)sizeof(list) - 16; i++) {
		int n = snprintf(list + at, sizeof(list) - (size_t)at, " %u/%u", pd->khz[i] / 1000u, pd->key[i]);
		if (n > 0) {
			at += MIN(n, (int)sizeof(list) - 1 - at);
		}
	}

	uint32_t eff_cap_mhz = c2q_dom_cfg[d].default_ceil_mhz;
	if (cap_mhz != 0u && (eff_cap_mhz == 0u || cap_mhz < eff_cap_mhz)) {
		eff_cap_mhz = cap_mhz;
	}
	pd->ceiling = pd->count - 1u;
	if (eff_cap_mhz != 0u) {
		pd->ceiling = 0u;
		for (uint32_t i = 0; i < pd->count; i++) {
			if (pd->khz[i] / 1000u <= eff_cap_mhz) {
				pd->ceiling = i;
			}
		}
	}
	pd->boost = 0u;
	for (uint32_t i = 0; i <= pd->ceiling; i++) {
		if (pd->khz[i] / 1000u <= c2q_dom_cfg[d].boost_mhz) {
			pd->boost = i;
		}
	}

	pd->boot = 0u;
	for (uint32_t i = 0; i < pd->count; i++) {
		if (pd->key[i] == perf_idx) {
			pd->boot = i;
			break;
		}
		if (cur_khz != 0u && pd->khz[i] <= cur_khz) {
			pd->boot = i;
		}
	}
	pd->now = pd->boot;
	pd->limit = pd->ceiling;
	pd->last_temp = C2Q_NO_READING;
	pd->peak_temp = C2Q_NO_READING;
	pd->known = true;

	c2q_cf_say("c2q_cpufreq: dom%u %s (%s): en=%#x cur=%u MHz (idx=%u) %u lvls:%s\n",
	    d, c2q_dom_cfg[d].name, pd->ours ? "active" : "idle",
	    en_reg, cur_khz / 1000u, perf_idx, pd->count, list);
	c2q_cf_say("c2q_cpufreq: dom%u %s: ceil=%u MHz boost=%u MHz\n",
	    d, c2q_dom_cfg[d].name, pd->khz[pd->ceiling] / 1000u, pd->khz[pd->boost] / 1000u);
}

static void
c2q_epss_set(uint32_t d, uint32_t idx)
{
	__typeof__(c2q_dom[0]) *pd = &c2q_dom[d];

	if (!pd->known || idx >= pd->count || idx == pd->now) {
		return;
	}
	epss_wr(pd->base, EPSS_REG_PERF_STATE, pd->key[idx]);
	pd->now = idx;
	pd->changes++;
}

static uint32_t
c2q_perf_want(uint32_t d, uint32_t busy, uint64_t now, uint64_t boost_abs, bool valid, int32_t t)
{
	__typeof__(c2q_dom[0]) *pd = &c2q_dom[d];
	uint64_t touched = os_atomic_load(&c2q_touch_at, relaxed);

	if (!valid || t >= C2Q_CUT_TENTHS) {
		pd->limit = 0u;
		pd->hot_step_ticks = 0u;
		pd->cool_ticks = 0u;
		pd->hot_ticks++;
	} else if (t >= c2q_hot_tenths) {
		pd->cool_ticks = 0u;
		pd->hot_ticks++;
		if (++pd->hot_step_ticks >= C2Q_HOT_TICKS) {
			if (pd->limit > 0u) {
				pd->limit--;
			}
			pd->hot_step_ticks = 0u;
		}
	} else if (t < C2Q_RELEASE_TENTHS && pd->limit < pd->ceiling) {
		pd->hot_step_ticks = 0u;
		if (++pd->cool_ticks >= C2Q_RISE_TICKS) {
			pd->limit++;
			pd->cool_ticks = 0u;
		}
	} else {
		pd->hot_step_ticks = 0u;
	}

	if (c2q_cf_mode == 3u || (c2q_boot_until != 0ULL && now < c2q_boot_until)) {
		return pd->limit;
	}

	uint32_t khz = (uint32_t)((uint64_t)pd->khz[pd->now] * busy / C2Q_BUSY_TARGET);
	uint32_t want = 0u;

	while (want < pd->ceiling && pd->khz[want] < khz) {
		want++;
	}
	if (touched != 0ULL && now - touched < boost_abs && want < pd->boost) {
		want = pd->boost;
	}
	return MIN(want, pd->limit);
}

static void
c2q_report_window(void)
{
	int32_t gpu_t = C2Q_NO_READING, ddr_t = C2Q_NO_READING;
	bool has_gpu = c2q_tsens_range_max(0u, 15u, 15u, &gpu_t);
	bool has_ddr = c2q_tsens_range_max(1u, 3u, 3u, &ddr_t);

	for (uint32_t d = 0; d < C2Q_DOMAINS; d++) {
		__typeof__(c2q_dom[0]) *pd = &c2q_dom[d];

		if (!pd->ours || !pd->known) {
			continue;
		}
		uint32_t hw_mhz = c2q_epss_current_khz(d) / 1000u;
		uint32_t avg_busy = pd->busy_ticks ? (uint32_t)(pd->busy_sum / pd->busy_ticks) : 0u;
		int32_t pk = pd->peak_temp;
		if (pk == C2Q_NO_READING) {
			c2q_cf_say("c2q_cpufreq: dom%u %s hw=%u MHz tgt=%u MHz chg=%u hot=%u avg=%u%% peak_busy=%u%% temp=none\n",
			    d, c2q_dom_cfg[d].name, hw_mhz, pd->khz[pd->now] / 1000u, pd->changes, pd->hot_ticks,
			    avg_busy / 10u, pd->peak_busy / 10u);
		} else {
			c2q_cf_say("c2q_cpufreq: dom%u %s hw=%u MHz tgt=%u MHz chg=%u hot=%u avg=%u%% peak_busy=%u%% peak=%d.%d C lim=%u MHz\n",
			    d, c2q_dom_cfg[d].name, hw_mhz, pd->khz[pd->now] / 1000u, pd->changes, pd->hot_ticks,
			    avg_busy / 10u, pd->peak_busy / 10u, pk / 10, (pk < 0 ? -pk : pk) % 10, pd->khz[pd->limit] / 1000u);
		}
		pd->changes = 0u;
		pd->hot_ticks = 0u;
		pd->peak_busy = 0u;
		pd->busy_sum = 0ULL;
		pd->busy_ticks = 0u;
		pd->peak_temp = C2Q_NO_READING;
	}
	c2q_cf_say("c2q_cpufreq: aux temps gpu0=%s%d.%d C ddr=%s%d.%d C\n",
	    has_gpu ? "" : "?", has_gpu ? gpu_t / 10 : 0, has_gpu ? ((gpu_t < 0 ? -gpu_t : gpu_t) % 10) : 0,
	    has_ddr ? "" : "?", has_ddr ? ddr_t / 10 : 0, has_ddr ? ((ddr_t < 0 ? -ddr_t : ddr_t) % 10) : 0);
}

static void
c2q_governor_thread(void *arg __unused, wait_result_t wr __unused)
{
	const ml_topology_info_t *topology = ml_get_topology_info();
	uint64_t idle_before[C2Q_MAX_CORES] = { 0 };
	uint64_t then = mach_absolute_time(), boost_abs, down_abs, report_ns = 0;

	uint32_t hot_arg = 0u;
	if (PE_parse_boot_argn("cpufreq_hot", &hot_arg, sizeof(hot_arg)) && hot_arg >= 700u && hot_arg <= 840u) {
		c2q_hot_tenths = (int32_t)hot_arg;
	} else {
		c2q_hot_tenths = 810;
	}
	nanoseconds_to_absolutetime((uint64_t)C2Q_BOOST_MS * NSEC_PER_MSEC, &boost_abs);
	nanoseconds_to_absolutetime((uint64_t)C2Q_DOWN_MS * NSEC_PER_MSEC, &down_abs);

	for (unsigned int i = 0; i < topology->num_cpus && i < C2Q_MAX_CORES; i++) {
		(void)ml_cpu_idle_time((int)i, &idle_before[i]);
	}

	for (;;) {
		uint32_t busy[C2Q_DOMAINS] = { 0 };
		uint64_t now, span, ns;

		assert_wait_timeout((event_t)&c2q_touch_at, THREAD_UNINT, C2Q_TICK_MS, NSEC_PER_MSEC);
		thread_block(THREAD_CONTINUE_NULL);
		annibale_freeze_check(annibale_touch_last());

		now = mach_absolute_time();
		span = now - then;
		then = now;
		if (span == 0ULL) {
			continue;
		}
		for (unsigned int i = 0; i < topology->num_cpus && i < C2Q_MAX_CORES; i++) {
			uint32_t d = c2q_phys_id_to_domain(topology->cpus[i].phys_id);
			uint64_t idle = 0, idle_span;

			if (d >= C2Q_DOMAINS || !ml_cpu_idle_time((int)i, &idle)) {
				continue;
			}
			idle_span = MIN(idle - idle_before[i], span);
			idle_before[i] = idle;
			uint32_t b = (uint32_t)((span - idle_span) * 1000ULL / span);
			if (b > busy[d]) {
				busy[d] = b;
			}
		}

		for (uint32_t d = 0; d < C2Q_DOMAINS; d++) {
			__typeof__(c2q_dom[0]) *pd = &c2q_dom[d];
			int32_t t = C2Q_NO_READING;

			if (!pd->ours || !pd->known) {
				continue;
			}
			pd->busy_sum += busy[d];
			pd->busy_ticks++;
			if (busy[d] > pd->peak_busy) {
				pd->peak_busy = busy[d];
			}
			bool valid = c2q_tsens_range_max(0u, c2q_dom_cfg[d].tsens_first, c2q_dom_cfg[d].tsens_last, &t);
			if (valid) {
				pd->last_temp = t;
				if (pd->peak_temp == C2Q_NO_READING || t > pd->peak_temp) {
					pd->peak_temp = t;
				}
			}
			if (!c2q_governing) {
				continue;
			}
			uint32_t want = c2q_perf_want(d, busy[d], now, boost_abs, valid, t);
			if (want >= pd->now) {
				pd->low_since = 0ULL;
				c2q_epss_set(d, want);
			} else if (want > pd->limit || pd->now > pd->limit) {
				/* Thermal drop applies immediately */
				pd->low_since = 0ULL;
				c2q_epss_set(d, MIN(want, pd->limit));
			} else {
				if (pd->low_since == 0ULL) {
					pd->low_since = now;
				} else if (now - pd->low_since >= down_abs) {
					pd->low_since = 0ULL;
					c2q_epss_set(d, want);
				}
			}
		}

		absolutetime_to_nanoseconds(span, &ns);
		report_ns += ns;
		if (report_ns >= (uint64_t)C2Q_REPORT_MS * NSEC_PER_MSEC) {
			report_ns = 0ULL;
			c2q_report_window();
		}
	}
}

void
c2q_cpufreq_touch(void)
{
	uint64_t now = mach_absolute_time();
	uint64_t last = os_atomic_xchg(&c2q_touch_at, now, relaxed);
	uint64_t boost_abs;

	if (!c2q_governing) {
		return;
	}
	nanoseconds_to_absolutetime((uint64_t)C2Q_BOOST_MS * NSEC_PER_MSEC, &boost_abs);
	if (last == 0ULL || now - last >= boost_abs) {
		thread_wakeup((event_t)&c2q_touch_at);
	}
}

void
c2q_cpufreq_stats(uint32_t mhz[2], int32_t tenths[2])
{
	/* Slot 0: Gold (or Silver if Gold inactive); Slot 1: Prime */
	uint32_t d0 = c2q_dom[1].ours ? 1u : 0u;
	uint32_t d1 = 2u;

	mhz[0] = (c2q_dom[d0].ours && c2q_dom[d0].known) ? (c2q_dom[d0].khz[c2q_dom[d0].now] + 500u) / 1000u : 0u;
	tenths[0] = (c2q_dom[d0].ours && c2q_dom[d0].known) ? c2q_dom[d0].last_temp : C2Q_NO_READING;
	mhz[1] = (c2q_dom[d1].ours && c2q_dom[d1].known) ? (c2q_dom[d1].khz[c2q_dom[d1].now] + 500u) / 1000u : 0u;
	tenths[1] = (c2q_dom[d1].ours && c2q_dom[d1].known) ? c2q_dom[d1].last_temp : C2Q_NO_READING;
}

void
c2q_cpufreq_init(void)
{
	const ml_topology_info_t *topology = ml_get_topology_info();
	uint32_t cap_mhz = 0;
	int32_t t_sil = C2Q_NO_READING, t_big = C2Q_NO_READING;
	thread_t thread;

	if (!annibale_platform_is_c2q()) {
		return;
	}
	if (!PE_parse_boot_argn("cpufreq", &c2q_cf_mode, sizeof(c2q_cf_mode)) ||
	    c2q_cf_mode < 1u || c2q_cf_mode > 3u) {
		return;
	}
	(void)PE_parse_boot_argn("cpufreq_mhz", &cap_mhz, sizeof(cap_mhz));

	c2q_tsens0_base = ml_io_map(C2Q_TSENS0_TM_PHYS, C2Q_TSENS_TM_SIZE);
	c2q_tsens1_base = ml_io_map(C2Q_TSENS1_TM_PHYS, C2Q_TSENS_TM_SIZE);

	for (unsigned int i = 0; i < topology->num_cpus && i < C2Q_MAX_CORES; i++) {
		uint32_t d = c2q_phys_id_to_domain(topology->cpus[i].phys_id);
		if (d < C2Q_DOMAINS) {
			c2q_dom[d].ours = true;
		}
	}

	bool has_sil = c2q_tsens_range_max(0u, 1u, 4u, &t_sil);
	bool has_big = c2q_tsens_range_max(0u, 7u, 14u, &t_big);
	c2q_cf_say("c2q_cpufreq: mode=%u cap=%u MHz cpus=%u chain=%u MHz on core %#llx; tsens sil=%s%d.%d C big=%s%d.%d C\n",
	    c2q_cf_mode, cap_mhz, topology->num_cpus, c2q_chain_mhz(),
	    __builtin_arm_rsr64("MPIDR_EL1") & 0xffffffULL,
	    has_sil ? "" : "?", has_sil ? t_sil / 10 : 0, has_sil ? ((t_sil < 0 ? -t_sil : t_sil) % 10) : 0,
	    has_big ? "" : "?", has_big ? t_big / 10 : 0, has_big ? ((t_big < 0 ? -t_big : t_big) % 10) : 0);

	for (uint32_t d = 0; d < C2Q_DOMAINS; d++) {
		c2q_epss_probe_domain(d, cap_mhz);
	}
	c2q_ddr_raise();

	c2q_governing = (c2q_cf_mode == 1u || c2q_cf_mode == 3u);
	if (c2q_governing) {
		uint64_t boot_abs = 0ULL;
		nanoseconds_to_absolutetime((uint64_t)C2Q_BOOT_BOOST_MS * NSEC_PER_MSEC, &boot_abs);
		c2q_boot_until = mach_absolute_time() + boot_abs;
		for (uint32_t d = 0; d < C2Q_DOMAINS; d++) {
			int32_t t = C2Q_NO_READING;
			if (c2q_dom[d].ours && c2q_dom[d].known &&
			    c2q_tsens_range_max(0u, c2q_dom_cfg[d].tsens_first, c2q_dom_cfg[d].tsens_last, &t) &&
			    t < c2q_hot_tenths) {
				c2q_epss_set(d, c2q_dom[d].ceiling);
			}
		}
	}
	if (kernel_thread_start(c2q_governor_thread, NULL, &thread) == KERN_SUCCESS) {
		thread_deallocate(thread);
	}
}
