#ifndef _ANNIBALE_UFSHC_POWER_INC_
#define _ANNIBALE_UFSHC_POWER_INC_

/*
 * The UFS host's own RPMh votes, as the phone's Android makes them (MiCode annibale-w-oss), in the UFS client of
 * annibale_rpmh.c:
 *   - CX and MX: gcc-sun.c votes both rails (vdd_cx, vdd_mx) at the corner its UFS clock sources run at
 *     (gcc_ufs_phy_axi, unipro_core and ice_core: up to 100 MHz LOW_SVS, 201.5 MHz SVS, 403 MHz NOM; vdd-level.h), while
 *     the clocks are prepared. This kernel leaves UEFI's clock setup alone, so the rate is read from the RCGs once and
 *     the vote held.
 *   - bandwidth: ufs-qcom.c ufs_qcom_icc_set_bw() asks the peak of ufs_qcom_bw_table on "ufs-ddr" (MASTER_UFS_MEM ->
 *     SLAVE_EBI1) and "cpu-ufs" (MASTER_APPSS_PROC -> SLAVE_UFS_MEM_CFG) while the clocks run and 0 once they gate,
 *     UFS_QCOM_CLK_GATING_DELAY_MS_PERF after the last request. The gear is not read here (no UIC command), so the
 *     peak is the MODE_MAX row, the one ufs-qcom.c asks before its first power mode change. Here the vote goes in
 *     with the first request after an idle spell and out once all slots have been idle for the gating delay.
 * Each BCM's vote is icc-rpmh bcm_aggregate()'s for the path's node in that BCM (drivers/interconnect/qcom/sun.c).
 *
 * Included by bsd/dev/annibale/annibale_ufshc.c.
 */

#define UFS_GCC_PHYS            0x100000ULL     /* gcc: clock-controller@100000 */
#define UFS_GCC_PAGE_PHYS       0x174000ULL     /* the page with the UFS PHY RCGs */
#define UFS_GCC_PAGE_SIZE       0x4000u
#define UFS_CBCR_AXI            0x77018u        /* gcc_ufs_phy_axi_clk */
#define UFS_CBCR_UNIPRO         0x7706cu        /* gcc_ufs_phy_unipro_core_clk */
#define UFS_CBCR_ICE            0x7707cu        /* gcc_ufs_phy_ice_core_clk */
#define UFS_CBCR_AUX            0x770bcu        /* gcc_ufs_phy_phy_aux_clk */
#define UFS_RCG_AXI             0x77034u        /* gcc_ufs_phy_axi_clk_src.cmd_rcgr */
#define UFS_RCG_ICE             0x7708cu        /* gcc_ufs_phy_ice_core_clk_src.cmd_rcgr */
#define UFS_RCG_UNIPRO          0x770a4u        /* gcc_ufs_phy_unipro_core_clk_src.cmd_rcgr */
#define RCG_CMD_ROOT_OFF        (1u << 31)
#define RCG_CFG_OFFSET          4u
#define UFS_MEM_PEAK_KBPS       7643136u        /* ufs_qcom_bw_table[MODE_MAX][0][0].mem_bw */
#define UFS_GATING_DELAY_MS     50u             /* UFS_QCOM_CLK_GATING_DELAY_MS_PERF */
#define UFS_MHZ                 1000000u

/* gcc_parent_map_3 sources and dividers of ftbl_gcc_ufs_phy_axi_clk_src and ftbl_gcc_ufs_phy_ice_core_clk_src. */
static const struct {
	uint32_t src, div2;                     /* CFG_RCGR SRC_SEL [10:8]; SRC_DIV [4:0] is 2 * divider - 1 */
	uint32_t hz;
} ufs_rcg_rates[] = {
	{ 0, 1,  19200000 },                    /* bi_tcxo */
	{ 6, 23, 25000000 },                    /* gpll0_out_even / 12 */
	{ 6, 5,  100000000 },                   /* gpll0_out_even / 3 */
	{ 5, 7,  201500000 },                   /* gpll4 / 4 */
	{ 5, 3,  403000000 },                   /* gpll4 / 2 */
};

/* The UFS PHY RCGs' rate_max[] in gcc-sun.c, with vdd_corner[] of vdd-level.h. */
static const struct {
	uint32_t hz, level;
} ufs_rcg_corners[] = {
	{ 100000000, ANNIBALE_RPMPD_LEVEL_LOW_SVS },   /* VDD_LOWER */
	{ 201500000, ANNIBALE_RPMPD_LEVEL_SVS },       /* VDD_LOW */
	{ 403000000, ANNIBALE_RPMPD_LEVEL_NOM },       /* VDD_NOMINAL */
};

/* The path's nodes, per BCM: (BCM, node buswidth, keepalive). CN0 and SH1 take their enable mask. */
static const struct {
	const char *bcm;
	uint32_t    buswidth;                   /* 0: the BCM's enable mask (0x1) when anything is asked */
	bool        keepalive;
} ufs_paths[] = {
	{ "SN2", 16, false },                   /* qnm_aggre1_noc */
	{ "SN0", 16, true },                    /* qns_gemnoc_sf */
	{ "SH0", 16, true },                    /* qns_llcc */
	{ "MC0", 4,  true },                    /* ebi */
	{ "SH1", 0,  false },                   /* chm_apps, qns_gem_noc_cnoc */
	{ "CN0", 0,  true },                    /* qnm_gemnoc_cnoc, qsm_cfg, qhs_ufs_mem_cfg */
};
#define UFS_PATH_BCMS           (sizeof(ufs_paths) / sizeof(ufs_paths[0]))

static LCK_MTX_DECLARE(ufs_power_lock, &hc_lck_grp);
static bool ufs_bw_on;
static uint64_t ufs_bw_ons;
static uint64_t ufs_bw_on_since, ufs_bw_on_ticks, ufs_bw_vote_errors;
static thread_call_t ufs_bw_idle_call;
static uint64_t ufs_bw_idle_deadline;   /* protected by hc_lock */
static vm_offset_t ufs_gcc_page;

static int
ufshc_power_report(char *text, size_t size)
{
	uint64_t ns;

	lck_mtx_lock(&ufs_power_lock);
	bool on = os_atomic_load(&ufs_bw_on, relaxed);
	uint64_t ons = ufs_bw_ons;
	uint64_t errors = ufs_bw_vote_errors;
	uint64_t ticks = ufs_bw_on_ticks + (on ? mach_absolute_time() - ufs_bw_on_since : 0);
	lck_mtx_unlock(&ufs_power_lock);
	absolutetime_to_nanoseconds(ticks, &ns);
	return snprintf(text, size, "peak_requested=%u rises=%llu requested_us=%llu vote_errors=%llu",
	           on, (unsigned long long)ons, (unsigned long long)(ns / 1000), (unsigned long long)errors);
}

static inline volatile const uint32_t *
ufs_gcc_register(vm_offset_t page, uint32_t offset)
{
	return (volatile const uint32_t *)(page + UFS_GCC_PHYS + offset - UFS_GCC_PAGE_PHYS);
}

/* The rate an RCG runs at, 0 when its root is off, UINT32_MAX when it is none of the table's. */
static uint32_t
ufs_rcg_hz(vm_offset_t page, uint32_t rcg)
{
	uint32_t cmd = *ufs_gcc_register(page, rcg), cfg = *ufs_gcc_register(page, rcg + RCG_CFG_OFFSET);

	if ((cmd & RCG_CMD_ROOT_OFF) != 0) {
		return 0;
	}
	for (unsigned i = 0; i < sizeof(ufs_rcg_rates) / sizeof(ufs_rcg_rates[0]); i++) {
		if (((cfg >> 8) & 7u) == ufs_rcg_rates[i].src && (cfg & 0x1fu) == ufs_rcg_rates[i].div2) {
			return ufs_rcg_rates[i].hz;
		}
	}
	return UINT32_MAX;
}

static uint32_t
ufs_corner_of(uint32_t hz)
{
	if (hz == 0) {
		return 0;
	}
	for (unsigned i = 0; i < sizeof(ufs_rcg_corners) / sizeof(ufs_rcg_corners[0]); i++) {
		if (hz <= ufs_rcg_corners[i].hz) {
			return ufs_rcg_corners[i].level;
		}
	}
	/* a rate the table does not have: the highest corner it gives */
	return ufs_rcg_corners[sizeof(ufs_rcg_corners) / sizeof(ufs_rcg_corners[0]) - 1].level;
}

extern bool annibale_platform_is_c2q(void);

/* At the probe, before anything else of this kernel votes CX or MX. */
static void
ufshc_power_resident(void)
{
	if (annibale_platform_is_c2q()) {
		hc_say("ufs: native: c2q skips SM8750 RPMh/GCC-Sun votes (UEFI clocks active)\n");
		return;
	}
	vm_offset_t page = ml_io_map(UFS_GCC_PAGE_PHYS, UFS_GCC_PAGE_SIZE);
	uint32_t hz[3] = { UINT32_MAX, UINT32_MAX, UINT32_MAX }, level = 0;
	bool cx = false, mx = false;

	if (page != 0) {
		hz[0] = ufs_rcg_hz(page, UFS_RCG_AXI);
		hz[1] = ufs_rcg_hz(page, UFS_RCG_UNIPRO);
		hz[2] = ufs_rcg_hz(page, UFS_RCG_ICE);
		/* ml_io_map() mappings are permanent kernel map entries: unmapping one panics in vm_map_delete() */
		ufs_gcc_page = page;
	}
	for (unsigned i = 0; i < 3u; i++) {
		uint32_t c = ufs_corner_of(hz[i]);
		level = c > level ? c : level;
	}
	if (level != 0) {
		cx = annibale_rpmh_arc_request(ANNIBALE_RPMH_CLIENT_UFS, "cx.lvl", level);
		mx = annibale_rpmh_arc_request(ANNIBALE_RPMH_CLIENT_UFS, "mx.lvl", level);
	}
	hc_say("ufs: native: own votes: cx.lvl=%d mx.lvl=%d at level %u (axi %d, unipro %d, ice %d MHz; -1: not in the table)\n",
	    cx ? 1 : 0, mx ? 1 : 0, level, hz[0] == UINT32_MAX ? -1 : (int)(hz[0] / UFS_MHZ),
	    hz[1] == UINT32_MAX ? -1 : (int)(hz[1] / UFS_MHZ), hz[2] == UINT32_MAX ? -1 : (int)(hz[2] / UFS_MHZ));
}

static bool
ufshc_power_bandwidth(bool on)
{
	if (annibale_platform_is_c2q()) {
		(void)on;
		return true;
	}
	bool ok = true;

	for (unsigned i = 0; i < UFS_PATH_BCMS; i++) {
		uint32_t y = !on ? 0u : ufs_paths[i].buswidth == 0 ? 1u :
		    annibale_rpmh_bcm_kbps(ufs_paths[i].bcm, UFS_MEM_PEAK_KBPS, ufs_paths[i].buswidth);

		ok = annibale_rpmh_bcm_request(ANNIBALE_RPMH_CLIENT_UFS, ufs_paths[i].bcm, 0, y, ufs_paths[i].keepalive) && ok;
	}
	return ok;
}

/* A request reserves a slot before asking for bandwidth and cannot ring until this returns. */
static void
ufshc_power_busy(void)
{
	if (os_atomic_load(&ufs_bw_on, acquire)) {
		return;
	}
	lck_mtx_lock(&ufs_power_lock);
	if (!os_atomic_load(&ufs_bw_on, relaxed)) {
		bool ok = ufshc_power_bandwidth(true);

		ufs_bw_on_since = mach_absolute_time();
		ufs_bw_vote_errors += !ok;
		os_atomic_store(&ufs_bw_on, true, release);
		if (ufs_bw_ons++ == 0) {
			hc_say("ufs: native: bandwidth asked (MODE_MAX peak %u KB/s on ufs-ddr, cpu-ufs enabled): %s\n",
			    UFS_MEM_PEAK_KBPS, ok ? "ok" : "a request failed");
		}
	}
	lck_mtx_unlock(&ufs_power_lock);
}

static void
ufshc_power_idle(__unused thread_call_param_t p0, __unused thread_call_param_t p1)
{
	lck_mtx_lock(&ufs_power_lock);
	lck_mtx_lock(&hc_lock);
	/* An older invocation may already be runnable when the last slot moves the deadline. */
	bool drop = os_atomic_load(&ufs_bw_on, relaxed) && !hc_dead && !hc_closed && hc_in_flight == 0 &&
	    mach_absolute_time() >= ufs_bw_idle_deadline;
	if (drop) {
		/* A new slot must wait for ufs_power_lock once withdrawal starts. */
		os_atomic_store(&ufs_bw_on, false, release);
	}
	lck_mtx_unlock(&hc_lock);
	if (drop) {
		bool ok = ufshc_power_bandwidth(false);

		ufs_bw_on_ticks += mach_absolute_time() - ufs_bw_on_since;
		ufs_bw_vote_errors += !ok;
		if (ufs_bw_ons == 1) {
			hc_say("ufs: native: bandwidth given back after %u ms idle: %s\n", UFS_GATING_DELAY_MS,
			    ok ? "ok" : "a request failed");
		}
	}
	lck_mtx_unlock(&ufs_power_lock);
}

#endif /* _ANNIBALE_UFSHC_POWER_INC_ */
