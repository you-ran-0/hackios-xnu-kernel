/*
 * SM-N9860 (c2q / SM8250-AB) Broadcom BCM4375 (14e4:4475) Phase 2A FullMAC bring-up.
 *
 * Activated strictly when boot-arg c2q_wifi=4 (leaves c2q_wifi=1..3 untouched as known-good baseline).
 * Verified against Note20U Android last_kmsg_full.bin (bcmdhd_101_16) and upstream Linux brcmfmac:
 *   - rambase = 0x170000, ramsize = 0x190000 (0x170000..0x2fffff), bar1_switch_enab = 0, bar2 = 4 MiB
 *   - BAR0_WINDOW = 0x80, BAR0_WRAPPERBASE = 0x70
 *   - ChipCommon 0x18000000 (CHIPID +0x00, EROMPTR +0xfc)
 *   - Cores: CHIPCOMMON 0x800, 80211 0x812, PCIE2 0x83c, ARM_CR4 0x83e, ARM_CA7 0x847, INTMEM 0x80e
 *   - Firmware files in /fw/ (plain): bcmdhd_sta.bin_b1, nvram.txt_CS01_semco_b1 (or 1rh_es43_b1), bcmdhd_clm.blob
 *
 * Phase 2A steps:
 *   1. Disable EP ASPM, map BAR0 (64 KB) + BAR2 (4 MB), read ChipCommon CHIPID (0x4375)
 *   2. Parse EROM dynamically and print all Broadcom core IDs, revisions, bases, and wrappers
 *   3. Mask PCIe2 mailbox interrupts, halt ARM core (and D11 cores)
 *   4. Download bcmdhd_sta.bin_b1 to BAR2 + 0x170000 and stripped NVRAM + token to top of RAM (0x2fffff)
 *   5. Release ARM core reset, poll BAR2 + 0x2ffffc for pciedev_shared_t pointer, dump protocol/mailbox/console
 *
 * Included by c2q_wifi.c after c2q_wifi_pcie.inc.
 */

extern const uint8_t *annibale_image_file(const char *dir, const char *name, uint64_t *size, int *disk_out);

#define C2Q_BRCM_BAR0_WINDOW        0x80u
#define C2Q_BRCM_BAR0_WRAPPER       0x70u
#define C2Q_BRCM_PCIE_INTMASK       0x94u
#define C2Q_BRCM_CC_BASE            0x18000000u
#define C2Q_BRCM_CC_CHIPID          0x000u
#define C2Q_BRCM_CC_EROMPTR         0x0fcu

#define C2Q_BCMA_CORE_CHIPCOMMON    0x800u
#define C2Q_BCMA_CORE_INTERNAL_MEM  0x80eu
#define C2Q_BCMA_CORE_80211         0x812u
#define C2Q_BCMA_CORE_PCIE2         0x83cu
#define C2Q_BCMA_CORE_ARM_CR4       0x83eu
#define C2Q_BCMA_CORE_ARM_CA7       0x847u

#define C2Q_BCMA_IOCTL              0x408u
#define C2Q_BCMA_RESET_CTL          0x800u
#define C2Q_BCMA_IOCTL_CLK          0x0001u
#define C2Q_BCMA_IOCTL_FGC          0x0002u
#define C2Q_BCMA_RESET_CTL_RESET    0x0001u
#define C2Q_ARMCR4_IOCTL_CPUHALT    0x0020u
#define C2Q_D11_IOCTL_PHYCLOCKEN    0x0004u
#define C2Q_D11_IOCTL_PHYRESET      0x0008u

/* Note20U BCM4375B1 verified RAM layout (bar1_switch_enab=0) */
#define C2Q_BCM4375_RAMBASE         0x00170000u
#define C2Q_BCM4375_RAMSIZE         0x00190000u
/* Samsung bcmdhd_101_16 dhdpcie_wrt_rnd() / include/bcmrand.h + include/bcmutils.h */
#define C2Q_BCM_NVRAM_RNG_SIGNATURE 0xFEEDC0DEu
#define C2Q_BCM_ENTROPY_HOST_NBYTES 128u

/* pciedev_shared_t offsets (brcmfmac pcie.c, proto v5..v7) */
#define C2Q_SH_FLAGS                0u
#define C2Q_SH_CONSOLE_ADDR         20u
#define C2Q_SH_MAX_RXBUFPOST        34u
#define C2Q_SH_RX_DATAOFFSET        36u
#define C2Q_SH_HTOD_MB_DATA_ADDR    40u
#define C2Q_SH_DTOH_MB_DATA_ADDR    44u
#define C2Q_SH_RING_INFO_ADDR       48u

#define C2Q_PCIE2_INTMASK           0x024u
#define C2Q_PCIE2_MAILBOXINT        0x048u
#define C2Q_PCIE2_MAILBOXMASK       0x04cu
#define C2Q_PCIE2_64_INTMASK        0xc14u
#define C2Q_PCIE2_64_MAILBOXINT     0xc30u
#define C2Q_PCIE2_64_MAILBOXMASK    0xc34u

#define C2Q_BRCM_MAX_CORES          16u

struct c2q_brcm_core {
	uint16_t id;
	uint8_t rev;
	uint32_t base;
	uint32_t wrap;
};

static struct c2q_brcm_core g_brcm_cores[C2Q_BRCM_MAX_CORES];
static unsigned g_brcm_ncores;

static inline uint32_t
c2q_b_bar0_rd(uint32_t off)
{
	return c2q_w_rd(g_c2q_wifi.bar0 + off);
}

static inline void
c2q_b_bar0_wr(uint32_t off, uint32_t v)
{
	c2q_w_wr(g_c2q_wifi.bar0 + off, v);
}

static inline uint32_t
c2q_b_win_rd(uint32_t addr)
{
	c2q_w_wr(g_c2q_wifi.conf + C2Q_BRCM_BAR0_WINDOW, addr & ~0xfffu);
	(void)c2q_w_rd(g_c2q_wifi.conf + C2Q_BRCM_BAR0_WINDOW);
	return c2q_b_bar0_rd(addr & 0xfffu);
}

static inline void
c2q_b_win_wr(uint32_t addr, uint32_t val)
{
	c2q_w_wr(g_c2q_wifi.conf + C2Q_BRCM_BAR0_WINDOW, addr & ~0xfffu);
	(void)c2q_w_rd(g_c2q_wifi.conf + C2Q_BRCM_BAR0_WINDOW);
	c2q_b_bar0_wr(addr & 0xfffu, val);
}

static inline uint32_t
c2q_b_tcm_rd32(uint32_t off)
{
	return c2q_w_rd(g_c2q_wifi.bar2 + off);
}

static inline uint16_t
c2q_b_tcm_rd16(uint32_t off)
{
	uint32_t v = c2q_b_tcm_rd32(off & ~3u);
	return (uint16_t)((off & 2u) ? (v >> 16) : (v & 0xffffu));
}

static inline void
c2q_b_tcm_wr32(uint32_t off, uint32_t val)
{
	c2q_w_wr(g_c2q_wifi.bar2 + off, val);
}

static void
c2q_b_tcm_copy_to(uint32_t off, const uint8_t *src, uint32_t len)
{
	uint32_t i = 0u;
	while (i + 4u <= len) {
		uint32_t w;
		memcpy(&w, src + i, 4u);
		*(volatile uint32_t *)(g_c2q_wifi.bar2 + off + i) = w;
		i += 4u;
		if ((i & 0xfffu) == 0u) {
			__builtin_arm_dsb(0xf);
		}
	}
	if (i < len) {
		uint32_t w = 0u;
		memcpy(&w, src + i, len - i);
		*(volatile uint32_t *)(g_c2q_wifi.bar2 + off + i) = w;
	}
	__builtin_arm_dsb(0xf);
}

static const struct c2q_brcm_core *
c2q_b_find_core(uint16_t id, unsigned nth)
{
	unsigned seen = 0u;
	for (unsigned i = 0u; i < g_brcm_ncores; i++) {
		if (g_brcm_cores[i].id == id) {
			if (seen == nth) {
				return &g_brcm_cores[i];
			}
			seen++;
		}
	}
	return NULL;
}

static void
c2q_b_coredisable(const struct c2q_brcm_core *c, uint32_t prereset, uint32_t reset)
{
	if (!c || !c->wrap) {
		return;
	}
	uint32_t rctl = c2q_b_win_rd(c->wrap + C2Q_BCMA_RESET_CTL);
	if ((rctl & C2Q_BCMA_RESET_CTL_RESET) == 0u) {
		c2q_b_win_wr(c->wrap + C2Q_BCMA_IOCTL, prereset | C2Q_BCMA_IOCTL_FGC | C2Q_BCMA_IOCTL_CLK);
		(void)c2q_b_win_rd(c->wrap + C2Q_BCMA_IOCTL);
		c2q_b_win_wr(c->wrap + C2Q_BCMA_RESET_CTL, C2Q_BCMA_RESET_CTL_RESET);
		delay_for_interval(20, NSEC_PER_USEC);
		for (unsigned i = 0u; i < 30u && (c2q_b_win_rd(c->wrap + C2Q_BCMA_RESET_CTL) & C2Q_BCMA_RESET_CTL_RESET) == 0u; i++) {
			delay_for_interval(10, NSEC_PER_USEC);
		}
	}
	c2q_b_win_wr(c->wrap + C2Q_BCMA_IOCTL, reset | C2Q_BCMA_IOCTL_FGC | C2Q_BCMA_IOCTL_CLK);
	(void)c2q_b_win_rd(c->wrap + C2Q_BCMA_IOCTL);
}

static void
c2q_b_resetcore(const struct c2q_brcm_core *c, uint32_t prereset, uint32_t reset, uint32_t postreset)
{
	if (!c || !c->wrap) {
		return;
	}
	c2q_b_coredisable(c, prereset, reset);
	for (unsigned i = 0u; i < 50u && (c2q_b_win_rd(c->wrap + C2Q_BCMA_RESET_CTL) & C2Q_BCMA_RESET_CTL_RESET) != 0u; i++) {
		c2q_b_win_wr(c->wrap + C2Q_BCMA_RESET_CTL, 0u);
		delay_for_interval(50, NSEC_PER_USEC);
	}
	c2q_b_win_wr(c->wrap + C2Q_BCMA_IOCTL, postreset | C2Q_BCMA_IOCTL_CLK);
	(void)c2q_b_win_rd(c->wrap + C2Q_BCMA_IOCTL);
}

/* Scan ARM AMBA DMP EROM to discover Broadcom cores dynamically. */
static void
c2q_b_scan_erom(uint32_t erom_ptr)
{
	uint32_t cur = erom_ptr;
	g_brcm_ncores = 0u;
	for (unsigned guard = 0u; guard < 256u; guard++) {
		uint32_t ent = c2q_b_win_rd(cur);
		cur += 4u;
		if ((ent & 1u) == 0u) {
			continue;
		}
		uint32_t type = ent & 0x0fu;
		if (type == 0x0fu) {
			break; /* END */
		}
		if (type != 0x01u) {
			continue; /* wait for COMPONENT descriptor */
		}
		uint32_t id = (ent >> 8) & 0xfffu;
		uint32_t rev_ent = c2q_b_win_rd(cur);
		cur += 4u;
		uint8_t rev = (uint8_t)((rev_ent >> 24) & 0xffu);
		uint32_t base = 0u, wrap = 0u;
		for (unsigned j = 0u; j < 24u; j++) {
			uint32_t d = c2q_b_win_rd(cur);
			if ((d & 0x0fu) == 0x01u || (d & 0x0fu) == 0x0fu) {
				break;
			}
			cur += 4u;
			if ((d & 0x0fu) != 0x05u) {
				continue; /* ADDRESS descriptor */
			}
			uint32_t stype = (d >> 6) & 3u;
			uint32_t sztype = (d >> 4) & 3u;
			uint32_t addr = d & 0xfffff000u;
			if (sztype == 3u) {
				cur += 4u; /* skip extended size */
			}
			if ((d & 0x08u) != 0u) {
				cur += 4u; /* skip upper 32-bit addr */
			}
			if (stype == 0u && base == 0u) {
				base = addr;
			} else if ((stype == 2u || stype == 3u) && wrap == 0u) {
				wrap = addr;
			}
		}
		if (id == C2Q_BCMA_CORE_CHIPCOMMON || id == C2Q_BCMA_CORE_INTERNAL_MEM ||
		    id == C2Q_BCMA_CORE_80211 || id == C2Q_BCMA_CORE_PCIE2 ||
		    id == C2Q_BCMA_CORE_ARM_CR4 || id == C2Q_BCMA_CORE_ARM_CA7) {
			if (g_brcm_ncores < C2Q_BRCM_MAX_CORES) {
				g_brcm_cores[g_brcm_ncores].id = (uint16_t)id;
				g_brcm_cores[g_brcm_ncores].rev = rev;
				g_brcm_cores[g_brcm_ncores].base = base;
				g_brcm_cores[g_brcm_ncores].wrap = wrap;
				g_brcm_ncores++;
			}
			printf("c2q_wifi: core id=%#x rev=%u base=%#x wrap=%#x\n", id, rev, base, wrap);
		}
	}
}

/* Strip Broadcom nvram.txt into NUL-separated key=val pairs + trailing NUL + 4-byte length token. */
static uint32_t
c2q_b_nvram_strip(const uint8_t *raw, uint32_t raw_len, uint8_t *out, uint32_t out_cap)
{
	uint32_t i = 0u, o = 0u;
	while (i < raw_len) {
		while (i < raw_len && (raw[i] == ' ' || raw[i] == '\t' || raw[i] == '\r' || raw[i] == '\n')) {
			i++;
		}
		if (i >= raw_len) {
			break;
		}
		if (raw[i] == '#') {
			while (i < raw_len && raw[i] != '\n') {
				i++;
			}
			continue;
		}
		uint32_t line_start = i;
		while (i < raw_len && raw[i] != '\r' && raw[i] != '\n') {
			i++;
		}
		uint32_t line_end = i;
		while (line_end > line_start && (raw[line_end - 1u] == ' ' || raw[line_end - 1u] == '\t')) {
			line_end--;
		}
		uint32_t ll = line_end - line_start;
		if (ll == 0u) {
			continue;
		}
		if (o + ll + 8u > out_cap) {
			return 0u;
		}
		memcpy(out + o, raw + line_start, ll);
		o += ll;
		out[o++] = 0u;
	}
	if (o == 0u || o + 8u > out_cap) {
		return 0u;
	}
	out[o++] = 0u;
	while ((o & 3u) != 0u) {
		out[o++] = 0u;
	}
	uint32_t dw = o >> 2;
	uint32_t token = ((~dw & 0xffffu) << 16) | (dw & 0xffffu);
	memcpy(out + o, &token, 4u);
	o += 4u;
	return o;
}

static uint32_t
c2q_b_tcm_ramsize(const struct c2q_brcm_core *arm)
{
	uint32_t corecap = c2q_b_win_rd(arm->base + 0x04u);
	uint32_t nab = corecap & 0x0fu;
	uint32_t nbb = (corecap >> 4) & 0x0fu;
	uint32_t totb = nab + nbb;
	uint32_t memsize = 0u;

	for (uint32_t idx = 0u; idx < totb; idx++) {
		c2q_b_win_wr(arm->base + 0x40u, idx);
		uint32_t bxinfo = c2q_b_win_rd(arm->base + 0x44u);
		uint32_t pda = c2q_b_win_rd(arm->base + 0x4cu);
		if (pda != 0u) {
			c2q_b_win_wr(arm->base + 0x4cu, 0u);
		}
		uint32_t blksize = (bxinfo & 0x200u) ? 1024u : 8192u;
		uint32_t bsz = ((bxinfo & 0x7fu) + 1u) * blksize;
		memsize += bsz;
		printf("c2q_wifi: p2a bank%u info=%#x pda=%#x sz=%#x\n", idx, bxinfo, pda, bsz);
	}
	printf("c2q_wifi: p2a tcm_ramsize cap=%#x banks=%u+%u total=%#x\n", corecap, nab, nbb, memsize);
	return memsize;
}

static bool
c2q_w_bcmdhd_phase2a(void)
{
	if (!g_c2q_wifi.bar0 || !g_c2q_wifi.bar2 || !g_c2q_wifi.smmu_on) {
		printf("c2q_wifi: p2a missing BAR0/BAR2/SMMU (bar0=%#lx bar2=%#lx smmu=%u)\n",
		    (unsigned long)g_c2q_wifi.bar0, (unsigned long)g_c2q_wifi.bar2,
		    g_c2q_wifi.smmu_on ? 1u : 0u);
		return false;
	}
	uint32_t p2step = 6u;
	uint32_t ramsize = C2Q_BCM4375_RAMSIZE;
	uint32_t wd_reset = 0u;
	bool ramsize_forced = false;
	(void)PE_parse_boot_argn("c2q_wifi_p2step", &p2step, sizeof(p2step));
	if (PE_parse_boot_argn("c2q_wifi_ramsize", &ramsize, sizeof(ramsize)) && ramsize != 0u) {
		ramsize_forced = true;
	}
	(void)PE_parse_boot_argn("c2q_wifi_wd", &wd_reset, sizeof(wd_reset));
	if (ramsize < 0x100000u || ramsize > 0x380000u) {
		ramsize = C2Q_BCM4375_RAMSIZE;
		ramsize_forced = false;
	}
	/* Disable ASPM L0s/L1 on EP link control (0xbc) for clean FW boot. */
	c2q_w_mark("[P0]");
	uint32_t lsc = c2q_w_rd(g_c2q_wifi.conf + 0xbcu);
	c2q_w_wr(g_c2q_wifi.conf + 0xbcu, lsc & ~3u);
	if (p2step < 1u) {
		printf("c2q_wifi: p2a stopped at p2step=%u after ASPM\n", p2step);
		return false;
	}

	c2q_w_mark("[P1]");
	if (wd_reset != 0u) {
		c2q_b_win_wr(C2Q_BRCM_CC_BASE + 0x80u, 4u);
		IOSleep(100);
		printf("c2q_wifi: p2a ChipCommon watchdog reset done\n");
	}
	uint32_t chipid_reg = c2q_b_win_rd(C2Q_BRCM_CC_BASE + C2Q_BRCM_CC_CHIPID);
	uint32_t chipid = chipid_reg & 0xffffu;
	uint32_t chiprev = (chipid_reg >> 16) & 0x0fu;
	uint32_t erom_ptr = c2q_b_win_rd(C2Q_BRCM_CC_BASE + C2Q_BRCM_CC_EROMPTR);
	printf("c2q_wifi: p2a chip=%#x rev=%u erom=%#x (raw=%#x)\n",
	    chipid, chiprev, erom_ptr, chipid_reg);
	if (chipid != 0x4375u) {
		printf("c2q_wifi: p2a unexpected chipid %#x\n", chipid);
		return false;
	}
	if (p2step < 2u) {
		printf("c2q_wifi: p2a stopped at p2step=%u after CHIPID\n", p2step);
		return false;
	}
	c2q_w_mark("[P2]");
	c2q_b_scan_erom(erom_ptr);

	const struct c2q_brcm_core *arm = c2q_b_find_core(C2Q_BCMA_CORE_ARM_CR4, 0u);
	bool is_ca7 = false;
	if (!arm) {
		arm = c2q_b_find_core(C2Q_BCMA_CORE_ARM_CA7, 0u);
		is_ca7 = (arm != NULL);
	}
	const struct c2q_brcm_core *pcie2 = c2q_b_find_core(C2Q_BCMA_CORE_PCIE2, 0u);
	if (!arm || !pcie2) {
		printf("c2q_wifi: p2a missing ARM or PCIE2 core\n");
		return false;
	}
	if (p2step < 3u) {
		printf("c2q_wifi: p2a stopped at p2step=%u after EROM\n", p2step);
		return false;
	}
	c2q_w_mark("[P3]");

	/* Mask PCIe2 mailbox interrupts and clear pending bits before halting ARM. */
	if (pcie2->rev >= 64u) {
		c2q_b_win_wr(pcie2->base + C2Q_PCIE2_64_MAILBOXMASK, 0u);
		c2q_b_win_wr(pcie2->base + C2Q_PCIE2_64_MAILBOXINT, 0xffffffffu);
	} else {
		c2q_b_win_wr(pcie2->base + C2Q_PCIE2_MAILBOXMASK, 0u);
		c2q_b_win_wr(pcie2->base + C2Q_PCIE2_MAILBOXINT, 0xffffffffu);
	}
	c2q_w_wr(g_c2q_wifi.conf + C2Q_BRCM_PCIE_INTMASK, 0u);

	/* Put ARM & D11 cores into passive/halt state before loading firmware.
	 * On Broadcom ARM_CR4, coredisable leaves RESET_CTL=1 which gates off TCM and
	 * can abort BAR2 accesses; brcmf_chip_cr4_set_passive keeps CLK=1 and RESET_CTL=0
	 * with CPUHALT asserted via resetcore(). */
	uint32_t arm_io0 = c2q_b_win_rd(arm->wrap + C2Q_BCMA_IOCTL);
	uint32_t arm_rc0 = c2q_b_win_rd(arm->wrap + C2Q_BCMA_RESET_CTL);
	uint32_t arm_cap = c2q_b_win_rd(arm->base + 0x04u);
	if (is_ca7) {
		c2q_b_coredisable(arm, 0u, 0u);
	} else {
		c2q_b_resetcore(arm, C2Q_ARMCR4_IOCTL_CPUHALT,
		    C2Q_ARMCR4_IOCTL_CPUHALT, C2Q_ARMCR4_IOCTL_CPUHALT);
	}
	printf("c2q_wifi: p2a arm(%s) cap=%#x ioctl=%#x->%#x rctl=%#x->%#x\n",
	    is_ca7 ? "ca7" : "cr4", arm_cap, arm_io0,
	    c2q_b_win_rd(arm->wrap + C2Q_BCMA_IOCTL), arm_rc0,
	    c2q_b_win_rd(arm->wrap + C2Q_BCMA_RESET_CTL));
	if (!is_ca7) {
		uint32_t hw_ramsize = c2q_b_tcm_ramsize(arm);
		if (!ramsize_forced && hw_ramsize >= 0x100000u && hw_ramsize <= 0x380000u) {
			ramsize = hw_ramsize;
		}
		printf("c2q_wifi: p2a hw_ramsize=%#x effective_ramsize=%#x (forced=%u)\n",
		    hw_ramsize, ramsize, ramsize_forced ? 1u : 0u);
	}
	for (unsigned i = 0u; i < 2u; i++) {
		const struct c2q_brcm_core *d11 = c2q_b_find_core(C2Q_BCMA_CORE_80211, i);
		if (d11) {
			c2q_b_coredisable(d11, C2Q_D11_IOCTL_PHYRESET | C2Q_D11_IOCTL_PHYCLOCKEN,
			    C2Q_D11_IOCTL_PHYCLOCKEN);
		}
	}

	uint64_t fw_sz = 0u, nv_sz = 0u;
	int fw_disk = -1, nv_disk = -1;
	const uint8_t *fw = annibale_image_file("fw", "bcmdhd_sta.bin_b1", &fw_sz, &fw_disk);
	if (!fw || fw_sz < 64u || fw_sz > ramsize - 0x4000u) {
		printf("c2q_wifi: p2a missing/bad fw/bcmdhd_sta.bin_b1 (sz=%llu)\n",
		    (unsigned long long)fw_sz);
		return false;
	}
	char nv_sel[24] = "semco";
	(void)PE_parse_boot_arg_str("c2q_wifi_nv", nv_sel, sizeof(nv_sel));
	const char *nv_name = (strcmp(nv_sel, "murata") == 0)
	    ? "nvram.txt_1rh_es43_b1" : "nvram.txt_CS01_semco_b1";
	const uint8_t *nv_raw = annibale_image_file("fw", nv_name, &nv_sz, &nv_disk);
	if (!nv_raw || nv_sz == 0u || nv_sz > 32768u) {
		printf("c2q_wifi: p2a missing/bad fw/%s (sz=%llu)\n",
		    nv_name, (unsigned long long)nv_sz);
		return false;
	}

	uint8_t *nv_buf = NULL;
	vm_offset_t nv_va = 0u;
	if (kmem_alloc(kernel_map, &nv_va, round_page(32768u),
	    KMA_KOBJECT | KMA_ZERO | KMA_DATA, VM_KERN_MEMORY_IOKIT) != KERN_SUCCESS) {
		printf("c2q_wifi: p2a nvram buffer alloc failed\n");
		return false;
	}
	nv_buf = (uint8_t *)nv_va;
	uint32_t nv_len = c2q_b_nvram_strip(nv_raw, (uint32_t)nv_sz, nv_buf, 32768u);
	if (nv_len == 0u || fw_sz + nv_len + 16u > ramsize) {
		kmem_free(kernel_map, nv_va, round_page(32768u));
		printf("c2q_wifi: p2a nvram strip failed (len=%u)\n", nv_len);
		return false;
	}

	uint32_t resetvec = 0u;
	memcpy(&resetvec, fw, 4u);
	if (p2step < 4u) {
		kmem_free(kernel_map, nv_va, round_page(32768u));
		printf("c2q_wifi: p2a stopped at p2step=%u before BAR2 FW write\n", p2step);
		return false;
	}
	c2q_w_mark("[P4a]");
	uint32_t top_slot = C2Q_BCM4375_RAMBASE + ramsize - 4u;
	uint32_t tcm0 = c2q_b_tcm_rd32(C2Q_BCM4375_RAMBASE);
	c2q_b_tcm_wr32(C2Q_BCM4375_RAMBASE, 0x5aa51234u);
	uint32_t tcm_chk = c2q_b_tcm_rd32(C2Q_BCM4375_RAMBASE);
	c2q_b_tcm_wr32(C2Q_BCM4375_RAMBASE, tcm0);
	uint32_t top0 = c2q_b_tcm_rd32(top_slot);
	printf("c2q_wifi: p2a BAR2 probe rambase=%#x ramsize=%#x old=%#x chk=%#x top=%#x\n",
	    C2Q_BCM4375_RAMBASE, ramsize, tcm0, tcm_chk, top0);
	if (p2step < 5u) {
		kmem_free(kernel_map, nv_va, round_page(32768u));
		printf("c2q_wifi: p2a stopped at p2step=%u after BAR2 probe\n", p2step);
		return false;
	}
	c2q_w_mark("[P4b]");
	printf("c2q_wifi: p2a loading fw (%llu B md%d, rstvec=%#x) + %s (%u B stripped) into BAR2+%#x\n",
	    (unsigned long long)fw_sz, fw_disk, resetvec, nv_name, nv_len, C2Q_BCM4375_RAMBASE);
	c2q_b_tcm_copy_to(C2Q_BCM4375_RAMBASE, fw, (uint32_t)fw_sz);
	c2q_b_tcm_wr32(top_slot, 0u);
	uint32_t nv_at = C2Q_BCM4375_RAMBASE + ramsize - nv_len;
	c2q_b_tcm_copy_to(nv_at, nv_buf, nv_len);
	kmem_free(kernel_map, nv_va, round_page(32768u));
	/* Samsung bcmdhd_101_16 dhdpcie_wrt_rnd(): write 128 B host entropy + {count, 0xFEEDC0DE}
	 * metadata immediately below NVRAM so BCM_RNG_HOST_ENTROPY firmware boots cleanly. */
	if (nv_at > C2Q_BCM4375_RAMBASE + (uint32_t)fw_sz + C2Q_BCM_ENTROPY_HOST_NBYTES + 16u) {
		uint32_t rnd_meta_at = nv_at - 8u;
		uint32_t rnd_data_at = rnd_meta_at - C2Q_BCM_ENTROPY_HOST_NBYTES;
		uint8_t rnd_buf[C2Q_BCM_ENTROPY_HOST_NBYTES];
		uint64_t seed = mach_absolute_time() ^ 0x9e3779b97f4a7c15ULL;
		for (uint32_t k = 0u; k < C2Q_BCM_ENTROPY_HOST_NBYTES; k += 8u) {
			seed += 0x9e3779b97f4a7c15ULL;
			uint64_t z = seed;
			z = (z ^ (z >> 30)) * 0xbf58476d1ce4e5b9ULL;
			z = (z ^ (z >> 27)) * 0x94d049bb133111ebULL;
			z ^= (z >> 31);
			if (z == 0ULL) {
				z = 0x5a5aa5a512345678ULL;
			}
			memcpy(rnd_buf + k, &z, 8u);
		}
		c2q_b_tcm_copy_to(rnd_data_at, rnd_buf, C2Q_BCM_ENTROPY_HOST_NBYTES);
		c2q_b_tcm_wr32(rnd_meta_at, C2Q_BCM_ENTROPY_HOST_NBYTES);
		c2q_b_tcm_wr32(rnd_meta_at + 4u, C2Q_BCM_NVRAM_RNG_SIGNATURE);
		__builtin_arm_dsb(0xf);
		printf("c2q_wifi: p2a wrt_rnd data=%#x meta=%#x rb=(%u,%#x) nv_at=%#x\n",
		    rnd_data_at, rnd_meta_at,
		    c2q_b_tcm_rd32(rnd_meta_at), c2q_b_tcm_rd32(rnd_meta_at + 4u), nv_at);
	}
	__builtin_arm_dsb(0xf);
	uint32_t nv0_pre = c2q_b_tcm_rd32(nv_at);
	uint32_t nv_end_pre = c2q_b_tcm_rd32(top_slot);
	c2q_w_mark("[P4c]");
	if (p2step < 6u) {
		printf("c2q_wifi: p2a stopped at p2step=%u after BAR2 FW write (fw0=%#x nv0=%#x nv_end=%#x)\n",
		    p2step, c2q_b_tcm_rd32(C2Q_BCM4375_RAMBASE), nv0_pre, nv_end_pre);
		return false;
	}
	c2q_w_mark("[P5]");

	/* Release ARM core reset (brcmf_pcie_buscore_activate writes rstvec to TCM offset 0). */
	uint32_t tcm0_pre = c2q_b_tcm_rd32(0u);
	if (tcm0_pre == 0xffffffffu) {
		printf("c2q_wifi: p2a WARNING TCM+0=0xffffffff (FLOPS vector may be secured)\n");
	}
	if (is_ca7) {
		c2q_b_resetcore(arm, 0u, 0u, 0u);
	} else {
		c2q_b_tcm_wr32(0u, resetvec);
		__builtin_arm_dsb(0xf);
		uint32_t tcm0_chk = c2q_b_tcm_rd32(0u);
		if (tcm0_chk != resetvec) {
			printf("c2q_wifi: p2a WARNING TCM+0 write mismatch want=%#x got=%#x\n", resetvec, tcm0_chk);
		}
		c2q_b_resetcore(arm, C2Q_ARMCR4_IOCTL_CPUHALT, 0u, 0u);
	}
	uint32_t tcm0_post = c2q_b_tcm_rd32(0u);

	uint32_t shared_addr = 0u;
	for (unsigned ms = 0u; ms < 3000u; ms += 10u) {
		IOSleep(10);
		uint32_t v = c2q_b_tcm_rd32(top_slot);
		if (v != 0u && v != 0xffffffffu &&
		    v >= C2Q_BCM4375_RAMBASE && v < C2Q_BCM4375_RAMBASE + ramsize) {
			shared_addr = v;
			break;
		}
	}
	if (shared_addr == 0u) {
		uint32_t pcie_is = (pcie2->rev >= 64u) ? c2q_b_win_rd(pcie2->base + 0xc10u) : c2q_b_win_rd(pcie2->base + 0x020u);
		uint32_t pcie_mb = (pcie2->rev >= 64u) ? c2q_b_win_rd(pcie2->base + C2Q_PCIE2_64_MAILBOXINT) : c2q_b_win_rd(pcie2->base + C2Q_PCIE2_MAILBOXINT);
		printf("c2q_wifi: p2a shared_addr timeout (top=%#x fw0=%#x nv0=%#x->%#x nv_end=%#x->%#x tcm0=%#x->%#x/%#x/%#x/%#x arm=%#x/%#x pcie=%#x/%#x)\n",
		    c2q_b_tcm_rd32(top_slot), c2q_b_tcm_rd32(C2Q_BCM4375_RAMBASE),
		    nv0_pre, c2q_b_tcm_rd32(nv_at), nv_end_pre, c2q_b_tcm_rd32(nv_at + nv_len - 4u),
		    tcm0_pre, tcm0_post, c2q_b_tcm_rd32(4u), c2q_b_tcm_rd32(8u), c2q_b_tcm_rd32(12u),
		    c2q_b_win_rd(arm->wrap + C2Q_BCMA_IOCTL), c2q_b_win_rd(arm->wrap + C2Q_BCMA_RESET_CTL),
		    pcie_is, pcie_mb);
		static const uint32_t probe_szs[] = { 0x140000u, 0x160000u, 0x180000u, 0x190000u, 0x1a0000u, 0x1c0000u, 0x200000u, 0x240000u, 0x280000u };
		for (unsigned k = 0u; k < sizeof(probe_szs) / sizeof(probe_szs[0]); k++) {
			uint32_t slot = C2Q_BCM4375_RAMBASE + probe_szs[k] - 4u;
			uint32_t val = c2q_b_tcm_rd32(slot);
			if (val != 0u && val != 0xffffffffu) {
				printf("c2q_wifi: p2a probe sz=%#x slot=%#x val=%#x\n", probe_szs[k], slot, val);
			}
		}
		printf("c2q_wifi: p2a arm_regs 00=%#x 04=%#x 08=%#x 0c=%#x 40=%#x 44=%#x 48=%#x\n",
		    c2q_b_win_rd(arm->base + 0x00u), c2q_b_win_rd(arm->base + 0x04u),
		    c2q_b_win_rd(arm->base + 0x08u), c2q_b_win_rd(arm->base + 0x0cu),
		    c2q_b_win_rd(arm->base + 0x40u), c2q_b_win_rd(arm->base + 0x44u),
		    c2q_b_win_rd(arm->base + 0x48u));
		return false;
	}
	uint32_t flags = c2q_b_tcm_rd32(shared_addr + C2Q_SH_FLAGS);
	uint32_t con_ptr = c2q_b_tcm_rd32(shared_addr + C2Q_SH_CONSOLE_ADDR);
	uint16_t max_rx = c2q_b_tcm_rd16(shared_addr + C2Q_SH_MAX_RXBUFPOST);
	uint32_t rx_off = c2q_b_tcm_rd32(shared_addr + C2Q_SH_RX_DATAOFFSET);
	uint32_t h2d_mb = c2q_b_tcm_rd32(shared_addr + C2Q_SH_HTOD_MB_DATA_ADDR);
	uint32_t d2h_mb = c2q_b_tcm_rd32(shared_addr + C2Q_SH_DTOH_MB_DATA_ADDR);
	uint32_t ring_info = c2q_b_tcm_rd32(shared_addr + C2Q_SH_RING_INFO_ADDR);
	printf("c2q_wifi: p2a FW ALIVE! shared=%#x proto=v%u flags=%#x rxpost=%u rxoff=%u "
	    "h2d_mb=%#x d2h_mb=%#x rings=%#x con=%#x\n",
	    shared_addr, flags & 0xffu, flags, max_rx, rx_off,
	    h2d_mb, d2h_mb, ring_info, con_ptr);
	/* Dump firmware boot console (hnd_cons_t: +8=buf, +12=buf_size, +16=idx) if valid. */
	if (con_ptr >= C2Q_BCM4375_RAMBASE && con_ptr < C2Q_BCM4375_RAMBASE + ramsize - 24u) {
		uint32_t c_buf = c2q_b_tcm_rd32(con_ptr + 8u);
		uint32_t c_sz = c2q_b_tcm_rd32(con_ptr + 12u);
		uint32_t c_idx = c2q_b_tcm_rd32(con_ptr + 16u);
		if (c_buf >= C2Q_BCM4375_RAMBASE && c_sz >= 64u && c_sz <= 0x10000u &&
		    c_buf + c_sz <= C2Q_BCM4375_RAMBASE + ramsize && c_idx <= c_sz) {
			char con_out[513];
			uint32_t take = c_idx < 512u ? c_idx : 512u;
			uint32_t start = c_idx > take ? (c_idx - take) : 0u;
			for (uint32_t i = 0u; i < take; i++) {
				uint32_t pos = start + i;
				uint32_t w = c2q_b_tcm_rd32(c_buf + (pos & ~3u));
				uint8_t ch = (uint8_t)((w >> ((pos & 3u) * 8u)) & 0xffu);
				con_out[i] = (ch >= 0x20u && ch < 0x7fu) ? (char)ch : (ch == '\n' ? '|' : ' ');
			}
			con_out[take] = '\0';
			printf("c2q_wifi: p2a fw_con(buf=%#x sz=%u idx=%u): %s\n",
			    c_buf, c_sz, c_idx, con_out);
		}
	}
	return true;
}
