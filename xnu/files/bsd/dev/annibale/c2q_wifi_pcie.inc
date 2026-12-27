/*
 * SM-N9860 (c2q / SM8250-AB) PCIe0 Root Complex + APPS SMMU CB (SID 0x1c01 mask 0) + MSI probe
 * for Broadcom BCM4375 Wi-Fi (14e4:4475).
 *
 * Adapted from hackios-op8pro/instantnoodle_wifi.c + hk_wifi.c:3624-3998.
 * All 99 qcom,phy-sequence entries verified byte-for-byte identical against backup/live.dtb.
 * Note20U live.dtb differences applied:
 *   - qcom,target-link-speed = 1 (2.5 GT/s default; override via c2q_wifi_gen=2)
 *   - qcom,ep-latency = 10 ms
 *   - GPIOs: wl_reg_on=90 (SOUTH 0x0f500000), perst=79, clkreq=80 (NORTH 0x0f900000),
 *            wl_host_wake=143 (WEST 0x0f100000)
 *
 * Included by c2q_wifi.c (no build-file list edits required).
 */

#include <kern/clock.h>
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <mach/vm_param.h>
#include <pexpert/pexpert.h>
#include <sys/systm.h>
#include <vm/vm_kern.h>
#include "c2q_rpmh.inc"

extern void IOSleep(unsigned int milliseconds);
extern vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
extern uint64_t kvtophys(vm_offset_t va);
extern void loader_log_putc(char c);

static void
c2q_w_mark(const char *tag)
{
	while (*tag != '\0') {
		loader_log_putc(*tag++);
	}
}

#define C2Q_W_TLMM_WEST         0x0f100000UL
#define C2Q_W_TLMM_SOUTH        0x0f500000UL
#define C2Q_W_TLMM_NORTH        0x0f900000UL
#define C2Q_W_TLMM_SIZE         0x00100000UL
#define C2Q_WL_REG_ON_GPIO      90u
#define C2Q_WL_HOST_WAKE_GPIO   143u
#define C2Q_PCIE0_PERST_GPIO    79u
#define C2Q_PCIE0_CLKREQ_GPIO   80u
#define C2Q_FUNC_PCIE0          1u

#define C2Q_W_GCC_PHYS          0x00100000UL
#define C2Q_W_GCC_VOTE          0x52008u
#define C2Q_W_PCIE0_BCR         0x6b000u
#define C2Q_W_PCIE0_GDSCR       0x6b004u
#define C2Q_W_PCIE0_SLV_Q2A     0x6b010u
#define C2Q_W_PCIE0_SLV_AXI     0x6b014u
#define C2Q_W_PCIE0_MSTR_AXI    0x6b01cu
#define C2Q_W_PCIE0_CFG_AHB     0x6b024u
#define C2Q_W_PCIE0_AUX_CBCR    0x6b028u
#define C2Q_W_PCIE0_PIPE_CBCR   0x6b02cu
#define C2Q_W_PCIE0_AUX_RCG     0x6b038u
#define C2Q_W_PCIE0_PHY_BCR     0x6c01cu
#define C2Q_W_REFGEN_RCG        0x6f014u
#define C2Q_W_REFGEN_CBCR       0x6f02cu
#define C2Q_W_WIFI_CLKREF       0x8c004u
#define C2Q_W_DDRSS_TBU         0x8d058u
#define C2Q_W_AGGRE_TBU         0x9000cu
#define C2Q_W_CBCR_OFF          (1u << 31)
#define C2Q_W_GDSC_COLLAPSE     (1u << 0)
#define C2Q_W_GDSC_ON           (1u << 31)
#define C2Q_W_RCG_UPDATE        (1u << 0)

#define C2Q_PCIE0_PARF_PHYS     0x01c00000UL
#define C2Q_PCIE0_PHY_PHYS      0x01c06000UL
#define C2Q_PCIE0_DBI_PHYS      0x60000000UL
#define C2Q_PCIE0_IATU_PHYS     0x60001000UL
#define C2Q_PCIE0_CONF_PHYS     0x60100000UL
#define C2Q_PCIE0_BAR_PHYS      0x60800000UL
#define C2Q_PCIE0_BAR2_PHYS     0x60400000UL
#define C2Q_PCIE0_MEM_BASE      0x60400000UL
#define C2Q_PCIE0_BAR_WINDOW    0x03c00000UL

#define C2Q_PARF_SYS_CTRL       0x000u
#define C2Q_PARF_PM_CTRL        0x020u
#define C2Q_PARF_PHY_CTRL       0x040u
#define C2Q_PARF_MHI_CLK_RST    0x174u
#define C2Q_PARF_AXI_WR_HALT    0x1a8u
#define C2Q_PARF_LTSSM          0x1b0u
#define C2Q_PARF_INT_ALL_MASK   0x22cu
#define C2Q_PARF_DBI_BASE       0x350u
#define C2Q_PARF_SLV_SIZE       0x358u
#define C2Q_PARF_DEV_TYPE       0x1000u
#define C2Q_PARF_BDF_TO_SID     0x2000u
#define C2Q_ELBI_SYS_STTS       0xf28u
#define C2Q_XMLH_LINK_UP        0x400u
#define C2Q_DBI_DEV_CTRL        0x078u
#define C2Q_DBI_LINK_STATUS     0x080u
#define C2Q_DBI_LINK_CTRL2      0x0a0u
#define C2Q_DBI_SPCIE_CAP       0x154u
#define C2Q_DBI_ASPM_CTRL       0x70cu
#define C2Q_DBI_GEN2_CTRL       0x80cu
#define C2Q_DBI_GEN3_REL        0x890u
#define C2Q_DBI_MISC_CTRL       0x8bcu
#define C2Q_DBI_AUX_CLK_FREQ    0xb40u
#define C2Q_IATU_CTRL1          0x00u
#define C2Q_IATU_CTRL2          0x04u
#define C2Q_IATU_LBAR           0x08u
#define C2Q_IATU_UBAR           0x0cu
#define C2Q_IATU_LAR            0x10u
#define C2Q_IATU_LTAR           0x14u
#define C2Q_IATU_UTAR           0x18u
#define C2Q_PHY_STATUS          0x814u
#define C2Q_PHY_POWER_DOWN      0x840u
#define C2Q_EP_BDF              0x0100u
#define C2Q_EP_SID              0x1c01u

/* APPS SMMUv500 (0x15000000) + GIC MSI register (SPI 768..799) */
#define C2Q_APPS_SMMU_PHYS      0x15000000UL
#define C2Q_APPS_SMMU_SIZE      0x00100000UL
#define C2Q_SMMU_SCR0           0x000u
#define C2Q_SMMU_IDR0           0x020u
#define C2Q_SMMU_IDR1           0x024u
#define C2Q_SMMU_SGFSR          0x048u
#define C2Q_SMMU_SMR(n)         (0x800u + 4u * (n))
#define C2Q_SMMU_S2CR(n)        (0xc00u + 4u * (n))
#define C2Q_SMMU_CBAR(n)        (4u * (n))
#define C2Q_SMMU_CBA2R(n)       (0x800u + 4u * (n))
#define C2Q_SMMU_CB_SCTLR       0x000u
#define C2Q_SMMU_CB_TCR2        0x010u
#define C2Q_SMMU_CB_TTBR0       0x020u
#define C2Q_SMMU_CB_TTBR1       0x028u
#define C2Q_SMMU_CB_TCR         0x030u
#define C2Q_SMMU_CB_MAIR0       0x038u
#define C2Q_SMMU_CB_MAIR1       0x03cu
#define C2Q_SMMU_CB_FSR         0x058u
#define C2Q_SMMU_CB_TLBIASID    0x610u
#define C2Q_SMMU_CB_TLBSYNC     0x7f0u
#define C2Q_SMMU_CB_TLBSTATUS   0x7f4u
#define C2Q_WIFI_IOVA_BASE      0xa0000000ULL
#define C2Q_WIFI_MSI_ADDR       0x17a10040ULL
#define C2Q_WIFI_MSI_FIRST_SPI  768u

/* Verified identical to Note20U backup/live.dtb /soc/qcom,pcie@1c00000 qcom,phy-sequence (99 entries). */
static const uint16_t c2q_pcie_phy_seq[99][2] = {
	{ 0x840, 0x03 }, { 0x094, 0x08 }, { 0x154, 0x34 }, { 0x16c, 0x08 }, { 0x058, 0x0f }, { 0x0a4, 0x42 }, { 0x110, 0x24 },
	{ 0x11c, 0x03 }, { 0x118, 0xb4 }, { 0x10c, 0x02 }, { 0x1bc, 0x11 }, { 0x0bc, 0x82 }, { 0x0d4, 0x03 }, { 0x0d0, 0x55 },
	{ 0x0cc, 0x55 }, { 0x0b0, 0x1a }, { 0x0ac, 0x0a }, { 0x0c4, 0x68 }, { 0x0e0, 0x02 }, { 0x0dc, 0xaa }, { 0x0d8, 0xab },
	{ 0x0b8, 0x34 }, { 0x0b4, 0x14 }, { 0x158, 0x01 }, { 0x074, 0x06 }, { 0x07c, 0x16 }, { 0x084, 0x36 }, { 0x078, 0x06 },
	{ 0x080, 0x16 }, { 0x088, 0x36 }, { 0x1b0, 0x1e }, { 0x1ac, 0xca }, { 0x1b8, 0x18 }, { 0x1b4, 0xa2 }, { 0x050, 0x07 },
	{ 0x010, 0x01 }, { 0x01c, 0x31 }, { 0x020, 0x01 }, { 0x024, 0xde }, { 0x028, 0x07 }, { 0x030, 0x4c }, { 0x034, 0x06 },
	{ 0x29c, 0x12 }, { 0x284, 0x35 }, { 0x23c, 0x11 }, { 0x51c, 0x03 }, { 0x518, 0x1c }, { 0x524, 0x1e }, { 0x4e8, 0x00 },
	{ 0x4ec, 0x0e }, { 0x4f0, 0x4a }, { 0x4f4, 0x0f }, { 0x5b4, 0x04 }, { 0x434, 0x7f }, { 0x444, 0x70 }, { 0x510, 0x17 },
	{ 0x4d4, 0x04 }, { 0x4d8, 0x07 }, { 0x598, 0xd4 }, { 0x59c, 0x54 }, { 0x5a0, 0xdb }, { 0x5a4, 0x3b }, { 0x5a8, 0x31 },
	{ 0x584, 0x24 }, { 0x588, 0xe4 }, { 0x58c, 0xec }, { 0x590, 0x3b }, { 0x594, 0x36 }, { 0x570, 0x3f }, { 0x574, 0x3f },
	{ 0x578, 0xff }, { 0x57c, 0x7f }, { 0x580, 0x14 }, { 0x4fc, 0x00 }, { 0x4f8, 0xc0 }, { 0x460, 0x30 }, { 0x464, 0x00 },
	{ 0x5bc, 0x0c }, { 0x4dc, 0x1b }, { 0x408, 0x0c }, { 0x414, 0x03 }, { 0x5b8, 0x30 }, { 0x9a4, 0x01 }, { 0xc90, 0x00 },
	{ 0xc40, 0x01 }, { 0xc48, 0x01 }, { 0xc50, 0x00 }, { 0xcb4, 0x33 }, { 0xcbc, 0x00 }, { 0xce0, 0x58 }, { 0xca4, 0x0f },
	{ 0x048, 0x90 }, { 0xc1c, 0xc1 }, { 0x988, 0x77 }, { 0x998, 0x0b }, { 0x8dc, 0x0d }, { 0x9ec, 0x12 }, { 0x800, 0x00 },
	{ 0x844, 0x03 },
};

static struct {
	vm_offset_t west, south, north;
	vm_offset_t gcc52, gcc6b, gcc6c, gcc6f, gcc8c, gcc8d, gcc90;
	vm_offset_t parf, phy, dbi, iatu, conf, smmu, bar0, bar2;
	bool link_up;
	uint32_t dev_id;
	uint64_t bar0_size, bar2_size;
	uint32_t smmu_match, smmu_ctx;
	bool smmu_on;
	vm_offset_t pt_va;
	vm_offset_t l3_vas[128];
	uint64_t dma_next_iova;
} g_c2q_wifi;

static inline uint32_t
c2q_w_rd(vm_offset_t addr)
{
	uint32_t v = *(volatile uint32_t *)addr;
	__builtin_arm_dsb(0xf);
	return v;
}

static inline void
c2q_w_wr(vm_offset_t addr, uint32_t val)
{
	*(volatile uint32_t *)addr = val;
	__builtin_arm_dsb(0xf);
}

static void
c2q_w_set(vm_offset_t addr, uint32_t clr, uint32_t set)
{
	c2q_w_wr(addr, (c2q_w_rd(addr) & ~clr) | set);
	(void)c2q_w_rd(addr);
}

static void
c2q_w_gpio(vm_offset_t tile, uint32_t pin, uint32_t func, uint32_t pull, uint32_t ma, bool out, bool high)
{
	uint32_t off = 0x1000u * pin;
	uint32_t drv = (ma >= 2u ? (ma / 2u - 1u) : 0u) & 7u;
	uint32_t cfg = (pull & 3u) | ((func & 0xfu) << 2) | (drv << 6) | (out ? (1u << 9) : 0u);
	if (out) {
		c2q_w_wr(tile + off + 4u, high ? 2u : 0u);
	}
	c2q_w_wr(tile + off, cfg);
}

static vm_offset_t
c2q_w_gcc(uint32_t off)
{
	vm_offset_t pg = (off & ~0xfffu) == 0x52000u ? g_c2q_wifi.gcc52 :
	    (off & ~0xfffu) == 0x6b000u ? g_c2q_wifi.gcc6b :
	    (off & ~0xfffu) == 0x6c000u ? g_c2q_wifi.gcc6c :
	    (off & ~0xfffu) == 0x6f000u ? g_c2q_wifi.gcc6f :
	    (off & ~0xfffu) == 0x8c000u ? g_c2q_wifi.gcc8c :
	    (off & ~0xfffu) == 0x8d000u ? g_c2q_wifi.gcc8d : g_c2q_wifi.gcc90;
	return pg + (off & 0xfffu);
}

static bool
c2q_w_branch(const char *name, uint32_t en_off, uint32_t bit, uint32_t cbcr_off)
{
	c2q_w_set(c2q_w_gcc(en_off), 0u, bit);
	for (unsigned i = 0u; cbcr_off != 0u && (c2q_w_rd(c2q_w_gcc(cbcr_off)) & C2Q_W_CBCR_OFF) != 0u; i++) {
		if (i > 50u) {
			printf("c2q_wifi: clock %s timeout (cbcr=%#x)\n", name, c2q_w_rd(c2q_w_gcc(cbcr_off)));
			return false;
		}
		IOSleep(1);
	}
	return true;
}

static bool
c2q_w_rcg(uint32_t rcg, uint32_t src, uint32_t hdiv)
{
	uint32_t cfg = c2q_w_rd(c2q_w_gcc(rcg + 4u));
	if ((cfg & 0x71fu) == ((src << 8) | hdiv)) {
		return true;
	}
	c2q_w_wr(c2q_w_gcc(rcg + 4u), (cfg & ~0x371fu) | (src << 8) | hdiv);
	c2q_w_set(c2q_w_gcc(rcg), 0u, C2Q_W_RCG_UPDATE);
	for (unsigned i = 0u; (c2q_w_rd(c2q_w_gcc(rcg)) & C2Q_W_RCG_UPDATE) != 0u; i++) {
		if (i > 50u) {
			printf("c2q_wifi: RCG %#x update timeout\n", rcg);
			return false;
		}
		IOSleep(1);
	}
	return true;
}

static uint8_t
c2q_w_bdf_hash(uint16_t bdf)
{
	uint8_t bytes[2] = { (uint8_t)(bdf >> 8), (uint8_t)bdf }, crc = 0u;
	for (unsigned b = 0u; b < 2u; b++) {
		crc ^= bytes[b];
		for (unsigned i = 0u; i < 8u; i++) {
			crc = (uint8_t)((crc & 0x80u) ? ((crc << 1) ^ 0x07u) : (crc << 1));
		}
	}
	return crc;
}

static bool
c2q_w_map_pcie(void)
{
	g_c2q_wifi.gcc52 = ml_io_map(C2Q_W_GCC_PHYS + 0x52000UL, 0x1000UL);
	g_c2q_wifi.gcc6b = ml_io_map(C2Q_W_GCC_PHYS + 0x6b000UL, 0x1000UL);
	g_c2q_wifi.gcc6c = ml_io_map(C2Q_W_GCC_PHYS + 0x6c000UL, 0x1000UL);
	g_c2q_wifi.gcc6f = ml_io_map(C2Q_W_GCC_PHYS + 0x6f000UL, 0x1000UL);
	g_c2q_wifi.gcc8c = ml_io_map(C2Q_W_GCC_PHYS + 0x8c000UL, 0x1000UL);
	g_c2q_wifi.gcc8d = ml_io_map(C2Q_W_GCC_PHYS + 0x8d000UL, 0x1000UL);
	g_c2q_wifi.gcc90 = ml_io_map(C2Q_W_GCC_PHYS + 0x90000UL, 0x1000UL);
	g_c2q_wifi.parf = ml_io_map(C2Q_PCIE0_PARF_PHYS, 0x3000UL);
	g_c2q_wifi.phy = ml_io_map(C2Q_PCIE0_PHY_PHYS, 0x1000UL);
	g_c2q_wifi.dbi = ml_io_map(C2Q_PCIE0_DBI_PHYS, 0x1000UL);
	g_c2q_wifi.iatu = ml_io_map(C2Q_PCIE0_IATU_PHYS, 0x1000UL);
	g_c2q_wifi.conf = ml_io_map(C2Q_PCIE0_CONF_PHYS, 0x1000UL);
	return g_c2q_wifi.gcc52 && g_c2q_wifi.gcc6b && g_c2q_wifi.gcc6c &&
	       g_c2q_wifi.gcc6f && g_c2q_wifi.gcc8c && g_c2q_wifi.gcc8d &&
	       g_c2q_wifi.gcc90 && g_c2q_wifi.parf && g_c2q_wifi.phy &&
	       g_c2q_wifi.dbi && g_c2q_wifi.iatu && g_c2q_wifi.conf;
}

static bool
c2q_w_pcie_bringup(void)
{
	uint32_t step_cap = 9u;
	(void)PE_parse_boot_argn("c2q_wifi_step", &step_cap, sizeof(step_cap));
	c2q_w_mark("[W0]");
	if (!c2q_w_map_pcie()) {
		printf("c2q_wifi: PCIe0 MMIO map failed\n");
		return false;
	}
	if (step_cap < 1u) {
		return false;
	}
	/* Power SM8250 PCIe0 rails & NoC BCM verified from Note20U live.dtb (/soc/qcom,pcie@1c00000). */
	c2q_w_mark("[W1]");
	(void)c2q_rpmh_rail_level("cx.lvl", 0x100u);
	(void)c2q_rpmh_supply("ldoa9", 1200u, true);
	(void)c2q_rpmh_supply("ldoa5", 880u, true);
	if (!c2q_rpmh_bcm_vote("SN12", 1u, 1u)) {
		printf("c2q_wifi: SN12 BCM vote failed; aborting before PCIe0 MMIO\n");
		return false;
	}
	IOSleep(2);
	if (step_cap < 2u) {
		return false;
	}
	/* Power BCM4375 via wl_reg_on (GPIO90 SOUTH), hold PERST (GPIO79 NORTH) low, enable CLKREQ (GPIO80 NORTH). */
	c2q_w_mark("[W2]");
	c2q_w_gpio(g_c2q_wifi.north, C2Q_PCIE0_PERST_GPIO, 0u, 1u, 2u, true, false);
	c2q_w_gpio(g_c2q_wifi.north, C2Q_PCIE0_CLKREQ_GPIO, C2Q_FUNC_PCIE0, 3u, 2u, false, false);
	c2q_w_gpio(g_c2q_wifi.south, C2Q_WL_REG_ON_GPIO, 0u, 3u, 16u, true, true);
	IOSleep(10);
	if (step_cap < 3u) {
		printf("c2q_wifi: stopped at step_cap=%u after GPIO power-on\n", step_cap);
		return false;
	}

	/* Enable PCIe0 GDSC + clocks + BCR resets */
	c2q_w_mark("[W3]");
	c2q_w_set(c2q_w_gcc(C2Q_W_PCIE0_GDSCR), C2Q_W_GDSC_COLLAPSE, 0u);
	bool gdsc_ok = false;
	for (unsigned i = 0u; i < 50u; i++) {
		if ((c2q_w_rd(c2q_w_gcc(C2Q_W_PCIE0_GDSCR)) & C2Q_W_GDSC_ON) != 0u) {
			gdsc_ok = true;
			break;
		}
		IOSleep(1);
	}
	if (!gdsc_ok) {
		printf("c2q_wifi: PCIe0 GDSC timeout (%#x)\n", c2q_w_rd(c2q_w_gcc(C2Q_W_PCIE0_GDSCR)));
		return false;
	}
	if (!c2q_w_rcg(C2Q_W_PCIE0_AUX_RCG, 0u, 1u) || !c2q_w_rcg(C2Q_W_REFGEN_RCG, 1u, 11u)) {
		return false;
	}
	if (!c2q_w_branch("aggre_tbu", C2Q_W_AGGRE_TBU, 1u, C2Q_W_AGGRE_TBU) ||
	    !c2q_w_branch("ddrss_tbu", C2Q_W_DDRSS_TBU, 1u, C2Q_W_DDRSS_TBU) ||
	    !c2q_w_branch("wifi_clkref", C2Q_W_WIFI_CLKREF, 1u, C2Q_W_WIFI_CLKREF) ||
	    !c2q_w_branch("refgen", C2Q_W_REFGEN_CBCR, 1u, C2Q_W_REFGEN_CBCR) ||
	    !c2q_w_branch("aux", C2Q_W_GCC_VOTE, 1u << 3, C2Q_W_PCIE0_AUX_CBCR) ||
	    !c2q_w_branch("cfg_ahb", C2Q_W_GCC_VOTE, 1u << 2, C2Q_W_PCIE0_CFG_AHB) ||
	    !c2q_w_branch("mstr_axi", C2Q_W_GCC_VOTE, 1u << 1, C2Q_W_PCIE0_MSTR_AXI) ||
	    !c2q_w_branch("slv_axi", C2Q_W_GCC_VOTE, 1u << 0, C2Q_W_PCIE0_SLV_AXI) ||
	    !c2q_w_branch("slv_q2a", C2Q_W_GCC_VOTE, 1u << 5, C2Q_W_PCIE0_SLV_Q2A)) {
		return false;
	}
	c2q_w_wr(c2q_w_gcc(C2Q_W_PCIE0_BCR), 1u); IOSleep(1); c2q_w_wr(c2q_w_gcc(C2Q_W_PCIE0_BCR), 0u); IOSleep(1);
	c2q_w_wr(c2q_w_gcc(C2Q_W_PCIE0_PHY_BCR), 1u); IOSleep(1); c2q_w_wr(c2q_w_gcc(C2Q_W_PCIE0_PHY_BCR), 0u); IOSleep(1);

	/* PARF root complex + Note20U 99-entry PHY init */
	if (step_cap < 4u) {
		return false;
	}
	c2q_w_mark("[W4]");
	c2q_w_wr(g_c2q_wifi.parf + C2Q_PARF_DEV_TYPE, 0x4u);
	c2q_w_set(g_c2q_wifi.parf + C2Q_PARF_PM_CTRL, 1u << 5, 0u);
	c2q_w_set(g_c2q_wifi.parf + C2Q_PARF_PHY_CTRL, 1u, 0u);
	c2q_w_wr(g_c2q_wifi.parf + C2Q_PARF_DBI_BASE, 0u);
	c2q_w_wr(g_c2q_wifi.parf + C2Q_PARF_SYS_CTRL, 0x365eu);
	c2q_w_set(g_c2q_wifi.parf + C2Q_PARF_MHI_CLK_RST, 0u, 1u << 4);
	c2q_w_wr(g_c2q_wifi.parf + C2Q_PARF_INT_ALL_MASK, 0u);
	c2q_w_wr(g_c2q_wifi.parf + C2Q_PARF_SLV_SIZE, 0x04000000u);
	c2q_w_set(g_c2q_wifi.parf + C2Q_PARF_AXI_WR_HALT, 0u, 1u << 31);

	for (unsigned i = 0u; i < 99u; i++) {
		c2q_w_wr(g_c2q_wifi.phy + c2q_pcie_phy_seq[i][0], c2q_pcie_phy_seq[i][1]);
		(void)c2q_w_rd(g_c2q_wifi.phy + c2q_pcie_phy_seq[i][0]);
	}
	IOSleep(1);
	(void)c2q_w_branch("pipe", C2Q_W_GCC_VOTE, 1u << 4, 0u);
	uint32_t phy_st = 0u;
	for (unsigned i = 0u; i < 20u && ((phy_st = c2q_w_rd(g_c2q_wifi.phy + C2Q_PHY_STATUS)) & (1u << 6)) != 0u; i++) {
		IOSleep(1);
	}
	if ((phy_st & (1u << 6)) != 0u) {
		printf("c2q_wifi: PHY not ready (status=%#x; check vreg rails)\n", phy_st);
		return false;
	}
	c2q_w_mark("[W5]");
	printf("c2q_wifi: PCIe0 PHY ready (status=%#x)\n", phy_st);
	IOSleep(10); /* live.dtb qcom,ep-latency = 10 ms */
	c2q_w_gpio(g_c2q_wifi.north, C2Q_PCIE0_PERST_GPIO, 0u, 1u, 2u, true, true);
	IOSleep(2);

	uint32_t gen = 1u; /* Note20U live.dtb qcom,target-link-speed = 1 */
	(void)PE_parse_boot_argn("c2q_wifi_gen", &gen, sizeof(gen));
	if (gen < 1u || gen > 2u) {
		gen = 1u;
	}
	c2q_w_set(g_c2q_wifi.dbi + C2Q_DBI_GEN2_CTRL, 0x1f00u, 1u << 8);
	c2q_w_set(g_c2q_wifi.dbi + C2Q_DBI_GEN3_REL, 1u, 0u);
	c2q_w_set(g_c2q_wifi.dbi + C2Q_DBI_MISC_CTRL, 0u, 1u);
	c2q_w_wr(g_c2q_wifi.dbi + C2Q_DBI_SPCIE_CAP, 0x55555555u);
	c2q_w_set(g_c2q_wifi.dbi + C2Q_DBI_MISC_CTRL, 1u, 0u);
	c2q_w_set(g_c2q_wifi.dbi + C2Q_DBI_LINK_CTRL2, 0xfu, gen);
	c2q_w_set(g_c2q_wifi.dbi + C2Q_DBI_DEV_CTRL, 0x7000u, 5u << 12);
	c2q_w_set(g_c2q_wifi.parf + C2Q_PARF_LTSSM, 0u, 1u << 8);

	uint32_t st = 0u, link = 0u;
	for (unsigned i = 0u; i < 30u; i++) {
		IOSleep(5);
		st = c2q_w_rd(g_c2q_wifi.dbi + C2Q_ELBI_SYS_STTS);
		link = c2q_w_rd(g_c2q_wifi.dbi + C2Q_DBI_LINK_STATUS);
		if ((st & C2Q_XMLH_LINK_UP) != 0u && (link & (1u << 29)) != 0u && c2q_w_rd(g_c2q_wifi.dbi) != 0xffffffffu) {
			g_c2q_wifi.link_up = true;
			printf("c2q_wifi: PCIe0 LINK UP after %u ms Gen%u x%u (LTSSM=%#x)\n",
			    5u * (i + 1u), (link >> 16) & 0xfu, (link >> 20) & 0x3fu, (st >> 12) & 0x3fu);
			break;
		}
	}
	if (!g_c2q_wifi.link_up) {
		printf("c2q_wifi: PCIe0 link timeout (elbi=%#x ltssm=%#x link=%#x)\n",
		    st, (st >> 12) & 0x3fu, link);
		return false;
	}

	/* BDF -> SID table (0x0000->0, 0x0100->1 matching iommu-map 0x1c00/0x1c01) */
	for (unsigned i = 0u; i < 256u; i++) {
		c2q_w_wr(g_c2q_wifi.parf + C2Q_PARF_BDF_TO_SID + 4u * i, 0u);
	}
	static const uint16_t bdfs[2] = { 0x0000u, C2Q_EP_BDF };
	for (unsigned i = 0u; i < 2u; i++) {
		uint8_t h = c2q_w_bdf_hash(bdfs[i]);
		while (c2q_w_rd(g_c2q_wifi.parf + C2Q_PARF_BDF_TO_SID + 4u * h) != 0u) {
			uint32_t ent = c2q_w_rd(g_c2q_wifi.parf + C2Q_PARF_BDF_TO_SID + 4u * h);
			uint8_t nxt = (uint8_t)(h + 1u);
			if ((ent & 0xffu) == 0u) {
				c2q_w_wr(g_c2q_wifi.parf + C2Q_PARF_BDF_TO_SID + 4u * h, ent | nxt);
			}
			h = nxt;
		}
		c2q_w_wr(g_c2q_wifi.parf + C2Q_PARF_BDF_TO_SID + 4u * h, ((uint32_t)bdfs[i] << 16) | (i << 8));
	}

	/* iATU type-0 config window + enumerate endpoint BAR0 */
	c2q_w_wr(g_c2q_wifi.iatu + C2Q_IATU_CTRL2, 0u);
	c2q_w_wr(g_c2q_wifi.iatu + C2Q_IATU_CTRL1, 0x4u);
	c2q_w_wr(g_c2q_wifi.iatu + C2Q_IATU_LBAR, (uint32_t)C2Q_PCIE0_CONF_PHYS);
	c2q_w_wr(g_c2q_wifi.iatu + C2Q_IATU_UBAR, 0u);
	c2q_w_wr(g_c2q_wifi.iatu + C2Q_IATU_LAR, (uint32_t)C2Q_PCIE0_CONF_PHYS + 0xfffu);
	c2q_w_wr(g_c2q_wifi.iatu + C2Q_IATU_LTAR, (uint32_t)C2Q_EP_BDF << 16);
	c2q_w_wr(g_c2q_wifi.iatu + C2Q_IATU_UTAR, 0u);
	c2q_w_wr(g_c2q_wifi.iatu + C2Q_IATU_CTRL2, 1u << 31);
	/* Outbound iATU region 1 (MEM, cpu == pci) covering PCI Bus 01 (0x60400000..0x63ffffff, leaving 0x60300000 to RC). */
	c2q_w_wr(g_c2q_wifi.iatu + 0x200u + C2Q_IATU_CTRL2, 0u);
	c2q_w_wr(g_c2q_wifi.iatu + 0x200u + C2Q_IATU_CTRL1, 0x0u);
	c2q_w_wr(g_c2q_wifi.iatu + 0x200u + C2Q_IATU_LBAR, (uint32_t)C2Q_PCIE0_MEM_BASE);
	c2q_w_wr(g_c2q_wifi.iatu + 0x200u + C2Q_IATU_UBAR, 0u);
	c2q_w_wr(g_c2q_wifi.iatu + 0x200u + C2Q_IATU_LAR, (uint32_t)(C2Q_PCIE0_MEM_BASE + C2Q_PCIE0_BAR_WINDOW - 1u));
	c2q_w_wr(g_c2q_wifi.iatu + 0x200u + C2Q_IATU_LTAR, (uint32_t)C2Q_PCIE0_MEM_BASE);
	c2q_w_wr(g_c2q_wifi.iatu + 0x200u + C2Q_IATU_UTAR, 0u);
	c2q_w_wr(g_c2q_wifi.iatu + 0x200u + C2Q_IATU_CTRL2, 1u << 31);
	uint32_t iatu1_c2 = c2q_w_rd(g_c2q_wifi.iatu + 0x200u + C2Q_IATU_CTRL2);
	c2q_w_set(g_c2q_wifi.dbi + C2Q_DBI_ASPM_CTRL, 0u, 1u << 15);
	c2q_w_wr(g_c2q_wifi.dbi + C2Q_DBI_AUX_CLK_FREQ, 0x14u);

	uint32_t ids = 0xffffffffu;
	for (unsigned i = 0u; i < 200u && (ids = c2q_w_rd(g_c2q_wifi.conf)) == 0xffffffffu; i++) {
		IOSleep(1);
	}
	if (ids == 0xffffffffu) {
		printf("c2q_wifi: endpoint config space did not answer\n");
		return false;
	}
	g_c2q_wifi.dev_id = ids;
	c2q_w_wr(g_c2q_wifi.dbi + 0x18u, 0x00010100u);
	c2q_w_wr(g_c2q_wifi.dbi + 0x1cu, 0x000000f0u);
	/* Non-prefetchable 0x60400000..0x609fffff (matches Note20U Android iomem.txt); prefetchable 0x60a00000..0x61ffffff. */
	c2q_w_wr(g_c2q_wifi.dbi + 0x20u, 0x60906040u);
	c2q_w_wr(g_c2q_wifi.dbi + 0x24u, 0x61f060a0u);
	c2q_w_set(g_c2q_wifi.dbi + 0x04u, 0u, 0x6u);

	uint32_t bar = c2q_w_rd(g_c2q_wifi.conf + 0x10u);
	bool wide = (bar & 0x6u) == 0x4u;
	c2q_w_wr(g_c2q_wifi.conf + 0x10u, 0xffffffffu);
	uint32_t mask = c2q_w_rd(g_c2q_wifi.conf + 0x10u) & ~0xfu;
	g_c2q_wifi.bar0_size = mask ? ((uint64_t)(~mask) + 1u) : 0u;
	if (g_c2q_wifi.bar0_size != 0u && g_c2q_wifi.bar0_size <= 0x00200000u) {
		c2q_w_wr(g_c2q_wifi.conf + 0x10u, (uint32_t)C2Q_PCIE0_BAR_PHYS | (bar & 0xfu));
		if (wide) {
			c2q_w_wr(g_c2q_wifi.conf + 0x14u, 0u);
		}
	}
	uint32_t bar2 = c2q_w_rd(g_c2q_wifi.conf + 0x18u);
	bool wide2 = (bar2 & 0x6u) == 0x4u;
	c2q_w_wr(g_c2q_wifi.conf + 0x18u, 0xffffffffu);
	uint32_t mask2 = c2q_w_rd(g_c2q_wifi.conf + 0x18u) & ~0xfu;
	g_c2q_wifi.bar2_size = mask2 ? ((uint64_t)(~mask2) + 1u) : 0u;
	if (g_c2q_wifi.bar2_size != 0u && g_c2q_wifi.bar2_size <= 0x00800000u) {
		c2q_w_wr(g_c2q_wifi.conf + 0x18u, (uint32_t)C2Q_PCIE0_BAR2_PHYS | (bar2 & 0xfu));
		if (wide2) {
			c2q_w_wr(g_c2q_wifi.conf + 0x1cu, 0u);
		}
	}
	/* Enable endpoint Memory Space + Bus Master (conf+0x04 |= 0x6) so BAR0/BAR2/DMA/MSI respond. */
	c2q_w_set(g_c2q_wifi.conf + 0x04u, 0u, 0x6u);
	if (g_c2q_wifi.bar0_size != 0u) {
		g_c2q_wifi.bar0 = ml_io_map(C2Q_PCIE0_BAR_PHYS, (vm_size_t)g_c2q_wifi.bar0_size);
	}
	if (g_c2q_wifi.bar2_size != 0u) {
		g_c2q_wifi.bar2 = ml_io_map(C2Q_PCIE0_BAR2_PHYS, (vm_size_t)g_c2q_wifi.bar2_size);
	}
	printf("c2q_wifi: ENUM %04x:%04x BAR0(%s raw=%#x)=%#lx size=%llu KB BAR2(%s raw=%#x)=%#lx size=%llu KB cmd=%#x iatu1=%#x dbi20=%#x\n",
	    ids & 0xffffu, ids >> 16, wide ? "64b" : "32b", bar,
	    C2Q_PCIE0_BAR_PHYS, (unsigned long long)(g_c2q_wifi.bar0_size >> 10),
	    wide2 ? "64b" : "32b", bar2,
	    C2Q_PCIE0_BAR2_PHYS, (unsigned long long)(g_c2q_wifi.bar2_size >> 10),
	    c2q_w_rd(g_c2q_wifi.conf + 0x04u) & 0xffffu, iatu1_c2,
	    c2q_w_rd(g_c2q_wifi.dbi + 0x20u));
	return true;
}

static bool
c2q_w_smmu_probe(void)
{
	c2q_w_mark("[W6]");
	g_c2q_wifi.smmu = ml_io_map(C2Q_APPS_SMMU_PHYS, C2Q_APPS_SMMU_SIZE);
	if (!g_c2q_wifi.smmu) {
		printf("c2q_wifi: APPS SMMU map failed\n");
		return false;
	}
	uint32_t scr0 = c2q_w_rd(g_c2q_wifi.smmu + C2Q_SMMU_SCR0);
	uint32_t idr0 = c2q_w_rd(g_c2q_wifi.smmu + C2Q_SMMU_IDR0);
	uint32_t idr1 = c2q_w_rd(g_c2q_wifi.smmu + C2Q_SMMU_IDR1);
	uint32_t matches = idr0 & 0xffu;
	uint32_t ctxs = idr1 & 0xffu;
	uint32_t pg_sz = (idr1 >> 31) ? 0x10000u : 0x1000u;
	uint32_t pages = 2u << ((idr1 >> 28) & 7u);
	if ((scr0 & (1u << 3)) != 0u || 2u * pages * pg_sz != C2Q_APPS_SMMU_SIZE) {
		printf("c2q_wifi: SMMU unexpected layout scr0=%#x idr1=%#x\n", scr0, idr1);
		return false;
	}
	bool used[256] = { false };
	uint32_t free_m = ~0u;
	for (uint32_t n = 0u; n < matches && C2Q_SMMU_SMR(n) < 0xc00u; n++) {
		uint32_t smr = c2q_w_rd(g_c2q_wifi.smmu + C2Q_SMMU_SMR(n));
		uint32_t s2cr = c2q_w_rd(g_c2q_wifi.smmu + C2Q_SMMU_S2CR(n));
		if ((smr >> 31) != 0u) {
			used[s2cr & 0xffu] = true;
		} else if (free_m == ~0u) {
			free_m = n;
		}
	}
	uint32_t free_c = 0u;
	while (free_c < ctxs && used[free_c]) {
		free_c++;
	}
	if (free_m == ~0u || free_c >= ctxs) {
		printf("c2q_wifi: SMMU no free match/ctx (matches=%u ctxs=%u)\n", matches, ctxs);
		return false;
	}
	vm_offset_t second = g_c2q_wifi.smmu + pg_sz;
	vm_offset_t cb = g_c2q_wifi.smmu + (pages + free_c) * pg_sz;
	if ((c2q_w_rd(cb + C2Q_SMMU_CB_SCTLR) & 1u) != 0u) {
		printf("c2q_wifi: SMMU ctx %u already enabled\n", free_c);
		return false;
	}
	/* Allocate 4 x 4K page tables (L1, L2, L3 for 2 MiB DMA + L3 for MSI page) and test mapping. */
	if (kmem_alloc(kernel_map, &g_c2q_wifi.pt_va, round_page(4u * 4096u),
	    KMA_KOBJECT | KMA_ZERO | KMA_DATA, VM_KERN_MEMORY_IOKIT) != KERN_SUCCESS) {
		printf("c2q_wifi: SMMU page-table alloc failed\n");
		return false;
	}
	uint64_t *l1 = (uint64_t *)(g_c2q_wifi.pt_va + 0x0000u);
	uint64_t *l2 = (uint64_t *)(g_c2q_wifi.pt_va + 0x1000u);
	uint64_t *l3_msi = (uint64_t *)(g_c2q_wifi.pt_va + 0x2000u);
	uint64_t l2_pa = kvtophys((vm_offset_t)l2);
	uint64_t l3_pa = kvtophys((vm_offset_t)l3_msi);
	l1[(C2Q_WIFI_IOVA_BASE >> 30) & 0x1ffu] = l2_pa | 3ULL;
	l2[(C2Q_WIFI_IOVA_BASE >> 21) & 0x1ffu] = l3_pa | 3ULL;
	/* Map GIC MSI doorbell page read/write device memory at IOVA 0xa0000000. */
	l3_msi[0] = (C2Q_WIFI_MSI_ADDR & ~0xfffULL) | 3ULL | (1ULL << 6) | (2ULL << 8) |
	    (1ULL << 10) | (1ULL << 11) | (2ULL << 2) | (1ULL << 53) | (1ULL << 54);
	for (vm_offset_t p = g_c2q_wifi.pt_va; p < g_c2q_wifi.pt_va + 4u * 4096u; p += 64u) {
		__asm__ volatile ("dc civac, %0" :: "r"(p) : "memory");
	}
	__builtin_arm_dsb(0xf);

	uint64_t root = kvtophys(g_c2q_wifi.pt_va) | ((uint64_t)free_c << 48);
	c2q_w_wr(cb + C2Q_SMMU_CB_SCTLR, 0u);
	c2q_w_wr(second + C2Q_SMMU_CBA2R(free_c), 1u);
	c2q_w_wr(second + C2Q_SMMU_CBAR(free_c), (1u << 16) | (3u << 8) | (0xfu << 12));
	c2q_w_wr(cb + C2Q_SMMU_CB_TCR2, 1u | (1u << 4) | (7u << 15));
	c2q_w_wr(cb + C2Q_SMMU_CB_TCR, 25u | (1u << 8) | (1u << 10) | (3u << 12) | (1u << 23));
	c2q_w_wr(cb + C2Q_SMMU_CB_TTBR0, (uint32_t)root);
	c2q_w_wr(cb + C2Q_SMMU_CB_TTBR0 + 4u, (uint32_t)(root >> 32));
	c2q_w_wr(cb + C2Q_SMMU_CB_TTBR1, 0u);
	c2q_w_wr(cb + C2Q_SMMU_CB_TTBR1 + 4u, 0u);
	c2q_w_wr(cb + C2Q_SMMU_CB_MAIR0, 0xf404ff44u);
	c2q_w_wr(cb + C2Q_SMMU_CB_MAIR1, 0u);
	c2q_w_wr(cb + C2Q_SMMU_CB_FSR, 0xc00001feu);
	c2q_w_wr(cb + C2Q_SMMU_CB_TLBIASID, free_c);
	c2q_w_wr(cb + C2Q_SMMU_CB_TLBSYNC, 1u);
	for (unsigned i = 0u; i < 100u && (c2q_w_rd(cb + C2Q_SMMU_CB_TLBSTATUS) & 1u) != 0u; i++) {
		IOSleep(1);
	}
	c2q_w_wr(cb + C2Q_SMMU_CB_SCTLR, (1u << 0) | (1u << 1) | (1u << 2) | (1u << 5) | (1u << 8) | (1u << 12));
	c2q_w_wr(g_c2q_wifi.smmu + C2Q_SMMU_S2CR(free_m), free_c);
	/* SM8250 hypervisor rejects mask!=0; match endpoint SID 0x1c01 with mask=0. */
	uint32_t want_smr = (1u << 31) | C2Q_EP_SID;
	c2q_w_wr(g_c2q_wifi.smmu + C2Q_SMMU_SMR(free_m), want_smr);
	uint32_t got_smr = c2q_w_rd(g_c2q_wifi.smmu + C2Q_SMMU_SMR(free_m));
	uint32_t got_s2cr = c2q_w_rd(g_c2q_wifi.smmu + C2Q_SMMU_S2CR(free_m));
	g_c2q_wifi.smmu_match = free_m;
	g_c2q_wifi.smmu_ctx = free_c;
	g_c2q_wifi.dma_next_iova = C2Q_WIFI_IOVA_BASE + 0x00200000ULL;
	g_c2q_wifi.smmu_on = (got_smr == want_smr && (got_s2cr & 0x300ffu) == free_c);
	printf("c2q_wifi: SMMU SID=%#x mask=0 -> match=%u ctx=%u smr=%#x s2cr=%#x sgfsr=%#x msi_iova=%#llx(spi=%u+) %s\n",
	    C2Q_EP_SID, free_m, free_c, got_smr, got_s2cr,
	    c2q_w_rd(g_c2q_wifi.smmu + C2Q_SMMU_SGFSR),
	    (unsigned long long)(C2Q_WIFI_IOVA_BASE + 0x40ULL), C2Q_WIFI_MSI_FIRST_SPI,
	    g_c2q_wifi.smmu_on ? "OK" : "REJECTED");
	return g_c2q_wifi.smmu_on;
}

/* Allocate page-aligned coherent DMA RAM mapped WB/SH=3 in the endpoint SMMU CB (IOVA 0xa0200000+). */
__attribute__((unused)) static bool
c2q_w_dma_alloc(size_t size, vm_offset_t *va_out, uint64_t *iova_out)
{
	if (!g_c2q_wifi.smmu_on || !g_c2q_wifi.pt_va || size == 0u) {
		return false;
	}
	size_t bytes = round_page(size);
	uint64_t iova = g_c2q_wifi.dma_next_iova;
	if (((iova & 0x1fffffu) + bytes) > 0x200000u) {
		iova = (iova + 0x1fffffu) & ~0x1fffffu;
	}
	if (iova + bytes > C2Q_WIFI_IOVA_BASE + 0x10000000ULL) {
		return false;
	}
	vm_offset_t va = 0u, l3_va = 0u;
	if (kmem_alloc(kernel_map, &va, bytes, KMA_KOBJECT | KMA_ZERO | KMA_DATA,
	    VM_KERN_MEMORY_IOKIT) != KERN_SUCCESS) {
		return false;
	}
	uint64_t *l2 = (uint64_t *)(g_c2q_wifi.pt_va + 0x1000u);
	uint32_t l2_idx = (uint32_t)((iova >> 21) & 0x1ffu);
	uint32_t l3_slot = (uint32_t)((iova - C2Q_WIFI_IOVA_BASE) >> 21);
	if (l3_slot >= 128u) {
		kmem_free(kernel_map, va, bytes);
		return false;
	}
	if (l2[l2_idx] == 0u) {
		if (kmem_alloc(kernel_map, &l3_va, 4096u, KMA_KOBJECT | KMA_ZERO | KMA_DATA,
		    VM_KERN_MEMORY_IOKIT) != KERN_SUCCESS) {
			kmem_free(kernel_map, va, bytes);
			return false;
		}
		g_c2q_wifi.l3_vas[l3_slot] = l3_va;
		l2[l2_idx] = kvtophys(l3_va) | 3ULL;
		for (vm_offset_t p = (vm_offset_t)l2; p < (vm_offset_t)l2 + 4096u; p += 64u) {
			__asm__ volatile ("dc civac, %0" :: "r"(p) : "memory");
		}
	} else {
		l3_va = g_c2q_wifi.l3_vas[l3_slot];
		if (!l3_va) {
			kmem_free(kernel_map, va, bytes);
			return false;
		}
	}
	uint64_t *l3 = (uint64_t *)l3_va;
	uint64_t attr = 3ULL | (1ULL << 2) | (1ULL << 6) | (3ULL << 8) |
	    (1ULL << 10) | (1ULL << 11) | (1ULL << 53) | (1ULL << 54);
	for (size_t off = 0u; off < bytes; off += 4096u) {
		uint32_t l3_idx = (uint32_t)(((iova + off) >> 12) & 0x1ffu);
		l3[l3_idx] = (kvtophys(va + off) & ~0xfffULL) | attr;
	}
	for (vm_offset_t p = l3_va; p < l3_va + 4096u; p += 64u) {
		__asm__ volatile ("dc civac, %0" :: "r"(p) : "memory");
	}
	__builtin_arm_dsb(0xf);
	vm_offset_t cb = g_c2q_wifi.smmu + (2u << ((c2q_w_rd(g_c2q_wifi.smmu + C2Q_SMMU_IDR1) >> 28) & 7u)) *
	    ((c2q_w_rd(g_c2q_wifi.smmu + C2Q_SMMU_IDR1) >> 31) ? 0x10000u : 0x1000u) +
	    g_c2q_wifi.smmu_ctx * ((c2q_w_rd(g_c2q_wifi.smmu + C2Q_SMMU_IDR1) >> 31) ? 0x10000u : 0x1000u);
	c2q_w_wr(cb + C2Q_SMMU_CB_TLBIASID, g_c2q_wifi.smmu_ctx);
	c2q_w_wr(cb + C2Q_SMMU_CB_TLBSYNC, 1u);
	for (unsigned i = 0u; i < 100u && (c2q_w_rd(cb + C2Q_SMMU_CB_TLBSTATUS) & 1u) != 0u; i++) {
		IOSleep(1);
	}
	g_c2q_wifi.dma_next_iova = iova + bytes;
	*va_out = va;
	*iova_out = iova;
	return true;
}
