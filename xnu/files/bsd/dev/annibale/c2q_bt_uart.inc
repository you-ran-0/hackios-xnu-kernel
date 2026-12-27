/*
 * SM-N9860 (c2q / SM8250-AB) QUPv3 wrap0 SE6 GENI UART + Broadcom BCM4375 .hcd PatchRAM loader.
 *
 * GCC offsets & 16x oversampling verified on SM8250 by hackios-op8pro/instantnoodle_bt.c.
 * Note20U live.dtb verified:
 *   - UART: qup_uart@998000 (size 0x4000), SPI 0x25f (607 -> GIC INTID 639)
 *   - Pins: GPIO16..19 (NORTH, func 1 qup6), bt-reset=GPIO76 (SOUTH), bt-wake=GPIO124 (NORTH),
 *           bt-host-wake=GPIO142 (WEST)
 *   - Firmware (.hcd): pure back-to-back HCI commands [opcode_lo, opcode_hi, plen, params...]
 *     containing 0xfc4c (Write_RAM) and 0xfc4e (Launch_RAM).
 *
 * Included by c2q_bt.c (no build-file list edits required).
 */

#include <kern/clock.h>
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <pexpert/pexpert.h>
#include <sys/systm.h>

extern void IOSleep(unsigned int milliseconds);
extern vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
extern kern_return_t gic_v3_spi_attach(uint32_t intid, bool edge,
    void (*handler)(void *context, uint32_t intid), void *context);
extern void gic_v3_spi_unmask(uint32_t intid);
extern const uint8_t *annibale_image_file(const char *dir, const char *name, uint64_t *size, int *disk_out);
extern void loader_log_putc(char c);

static void
c2q_bt_mark(const char *tag)
{
	while (*tag != '\0') {
		loader_log_putc(*tag++);
	}
}

#define C2Q_GCC_PHYS            0x00100000UL
#define C2Q_BT_GCC_VOTE         0x52008u
#define C2Q_BT_VOTE_M_AHB       (1u << 6)
#define C2Q_BT_VOTE_S_AHB       (1u << 7)
#define C2Q_BT_VOTE_S6          (1u << 16)
#define C2Q_BT_HALT_M_AHB       0x17004u
#define C2Q_BT_HALT_S_AHB       0x17008u
#define C2Q_BT_HALT_S6          0x1772cu
#define C2Q_BT_RCG_S6           0x17730u
#define C2Q_BT_RCG_CFG          (C2Q_BT_RCG_S6 + 0x04u)
#define C2Q_BT_RCG_M            (C2Q_BT_RCG_S6 + 0x08u)
#define C2Q_BT_RCG_N            (C2Q_BT_RCG_S6 + 0x0cu)
#define C2Q_BT_RCG_D            (C2Q_BT_RCG_S6 + 0x10u)
#define C2Q_BT_RCG_DFSR         (C2Q_BT_RCG_S6 + 0x14u)
#define C2Q_BT_GPLL0_MODE       0x00000u
#define C2Q_BT_GPLL0_USER_CTL   0x0000cu
#define C2Q_BT_CBCR_OFF         (1u << 31)

#define C2Q_TLMM_WEST_PHYS      0x0f100000UL
#define C2Q_TLMM_SOUTH_PHYS     0x0f500000UL
#define C2Q_TLMM_NORTH_PHYS     0x0f900000UL
#define C2Q_TLMM_SIZE           0x00100000UL
#define C2Q_BT_PIN_CTS          16u
#define C2Q_BT_PIN_RFR          17u
#define C2Q_BT_PIN_TX           18u
#define C2Q_BT_PIN_RX           19u
#define C2Q_BT_RST_GPIO         76u
#define C2Q_BT_WAKE_GPIO        124u
#define C2Q_BT_HOST_WAKE_GPIO   142u
#define C2Q_BT_FUNC_QUP6        1u

#define C2Q_BT_UART_PHYS        0x00998000UL
#define C2Q_BT_UART_SIZE        0x4000UL
#define C2Q_BT_UART_INTID       (32u + 0x25fu)

#define C2Q_GENI_FORCE_DEFAULT  0x020u
#define C2Q_GENI_OUTPUT_CTRL    0x024u
#define C2Q_GENI_CGC_CTRL       0x028u
#define C2Q_GENI_STATUS         0x040u
#define C2Q_GENI_M_CLK_CFG      0x048u
#define C2Q_GENI_S_CLK_CFG      0x04cu
#define C2Q_GENI_IF_DISABLE_RO  0x064u
#define C2Q_GENI_FW_REV_RO      0x068u
#define C2Q_GENI_DMA_MODE_EN    0x258u
#define C2Q_GENI_TX_PACK0       0x260u
#define C2Q_GENI_TX_PACK1       0x264u
#define C2Q_GENI_RX_PACK0       0x284u
#define C2Q_GENI_RX_PACK1       0x288u
#define C2Q_UART_LOOPBACK_CFG   0x22cu
#define C2Q_UART_TX_TRANS_CFG   0x25cu
#define C2Q_UART_TX_WORD_LEN    0x268u
#define C2Q_UART_TX_STOP_BITS   0x26cu
#define C2Q_UART_TX_TRANS_LEN   0x270u
#define C2Q_UART_RX_TRANS_CFG   0x280u
#define C2Q_UART_RX_WORD_LEN    0x28cu
#define C2Q_UART_RX_STALE_CNT   0x294u
#define C2Q_UART_TX_PARITY_CFG  0x2a4u
#define C2Q_UART_RX_PARITY_CFG  0x2a8u
#define C2Q_UART_MANUAL_RFR     0x2acu
#define C2Q_GENI_M_CMD0         0x600u
#define C2Q_GENI_M_CMD_CTRL     0x604u
#define C2Q_GENI_M_IRQ_STATUS   0x610u
#define C2Q_GENI_M_IRQ_CLEAR    0x618u
#define C2Q_GENI_S_CMD0         0x630u
#define C2Q_GENI_S_CMD_CTRL     0x634u
#define C2Q_GENI_S_IRQ_STATUS   0x640u
#define C2Q_GENI_S_IRQ_EN       0x644u
#define C2Q_GENI_S_IRQ_CLEAR    0x648u
#define C2Q_GENI_TX_FIFO        0x700u
#define C2Q_GENI_RX_FIFO        0x780u
#define C2Q_GENI_TX_FIFO_ST     0x800u
#define C2Q_GENI_RX_FIFO_ST     0x804u
#define C2Q_GENI_RX_WATERMARK   0x810u
#define C2Q_GENI_RX_RFR_WM      0x814u
#define C2Q_GENI_DMA_TX_IRQ_CLR 0xc44u
#define C2Q_GENI_DMA_RX_IRQ_CLR 0xd44u
#define C2Q_GENI_GSI_EVENT_EN   0xe18u
#define C2Q_GENI_IRQ_EN         0xe1cu
#define C2Q_GENI_DMA_GEN_CFG    0xe30u

#define C2Q_M_ACTIVE            (1u << 0)
#define C2Q_S_ACTIVE            (1u << 12)
#define C2Q_M_CMD_DONE          (1u << 0)
#define C2Q_S_RX_IRQ_BITS       ((1u << 0) | (1u << 26) | (1u << 27))
#define C2Q_OPCODE_SHIFT        27u
#define C2Q_UART_START_TX       1u
#define C2Q_UART_START_READ     1u
#define C2Q_UART_RFR_OPEN       (1u << 7)
#define C2Q_UART_CTS_IGNORE     (1u << 1)
#define C2Q_SER_CLK_EN          (1u << 0)
#define C2Q_CLK_DIV_SHIFT       4u
#define C2Q_BT_RX_BUF_CAP       4096u

static struct {
	vm_offset_t gcc0, gcc17, gcc52, west, south, north, se;
	uint32_t baud;
	uint32_t rx_head, rx_len;
	uint8_t rx_buf[C2Q_BT_RX_BUF_CAP];
	bool irq_attached;
	bool ready;
	bool last_tx_ok;
} g_c2q_bt;

static inline uint32_t
c2q_bt_rd(vm_offset_t base, uint32_t off)
{
	uint32_t v = *(volatile uint32_t *)(base + off);
	__builtin_arm_dsb(0xf);
	return v;
}

static inline void
c2q_bt_wr(vm_offset_t base, uint32_t off, uint32_t val)
{
	*(volatile uint32_t *)(base + off) = val;
	__builtin_arm_dsb(0xf);
}

static void
c2q_bt_gpio_cfg(vm_offset_t tile, uint32_t pin, uint32_t func, uint32_t pull, uint32_t ma, bool out, bool high)
{
	uint32_t off = 0x1000u * pin;
	uint32_t drv = (ma >= 2u ? (ma / 2u - 1u) : 0u) & 7u;
	uint32_t cfg = (pull & 3u) | ((func & 0xfu) << 2) | (drv << 6) | (out ? (1u << 9) : 0u);
	if (out) {
		c2q_bt_wr(tile, off + 4u, high ? 2u : 0u);
	}
	c2q_bt_wr(tile, off, cfg);
}

static bool
c2q_bt_clocks_running(void)
{
	uint32_t m = c2q_bt_rd(g_c2q_bt.gcc17, C2Q_BT_HALT_M_AHB & 0xfffu);
	uint32_t s = c2q_bt_rd(g_c2q_bt.gcc17, C2Q_BT_HALT_S_AHB & 0xfffu);
	uint32_t e = c2q_bt_rd(g_c2q_bt.gcc17, C2Q_BT_HALT_S6 & 0xfffu);
	uint32_t vote = c2q_bt_rd(g_c2q_bt.gcc52, C2Q_BT_GCC_VOTE & 0xfffu);
	bool s_ok = !(s & C2Q_BT_CBCR_OFF) || ((s & 2u) != 0u && (vote & C2Q_BT_VOTE_S_AHB) != 0u);
	return !(m & C2Q_BT_CBCR_OFF) && s_ok && !(e & C2Q_BT_CBCR_OFF);
}

static bool
c2q_bt_clocks_enable(void)
{
	c2q_bt_mark("[B2]");
	uint32_t vote = c2q_bt_rd(g_c2q_bt.gcc52, C2Q_BT_GCC_VOTE & 0xfffu);
	uint32_t want = C2Q_BT_VOTE_M_AHB | C2Q_BT_VOTE_S_AHB | C2Q_BT_VOTE_S6;
	if ((vote & want) != want) {
		c2q_bt_wr(g_c2q_bt.gcc52, C2Q_BT_GCC_VOTE & 0xfffu, vote | want);
	}
	c2q_bt_mark("[B3]");
	for (unsigned i = 0; i < 50u; i++) {
		if (c2q_bt_clocks_running()) {
			return true;
		}
		IOSleep(1);
	}
	printf("c2q_bt: SE6 clocks stuck m=%#x s=%#x s6=%#x vote=%#x\n",
	    c2q_bt_rd(g_c2q_bt.gcc17, C2Q_BT_HALT_M_AHB & 0xfffu),
	    c2q_bt_rd(g_c2q_bt.gcc17, C2Q_BT_HALT_S_AHB & 0xfffu),
	    c2q_bt_rd(g_c2q_bt.gcc17, C2Q_BT_HALT_S6 & 0xfffu),
	    c2q_bt_rd(g_c2q_bt.gcc52, C2Q_BT_GCC_VOTE & 0xfffu));
	return false;
}

static bool
c2q_bt_set_baud(uint32_t baud)
{
	uint32_t m, n, div;

	/* SM8250 SE6 GENI UART samples at 16x (verified by instantnoodle_bt.c). */
	if (baud == 115200u) {
		/* 300 MHz * 384 / 15625 = 7.3728 MHz; /4 /16 = 115200 Hz exact */
		m = 384u; n = 15625u; div = 4u;
	} else if (baud == 3000000u) {
		/* 300 MHz * 4 / 25 = 48 MHz; /1 /16 = 3000000 Hz exact */
		m = 4u; n = 25u; div = 1u;
	} else {
		return false;
	}
	if ((c2q_bt_rd(g_c2q_bt.gcc17, C2Q_BT_RCG_DFSR & 0xfffu) & 1u) != 0u) {
		printf("c2q_bt: SE6 RCG is in DFS mode; cannot program baud %u\n", baud);
		return false;
	}
	uint32_t mode = c2q_bt_rd(g_c2q_bt.gcc0, C2Q_BT_GPLL0_MODE);
	uint32_t user = c2q_bt_rd(g_c2q_bt.gcc0, C2Q_BT_GPLL0_USER_CTL);
	if ((mode & (1u << 31)) == 0u || (user & 2u) == 0u || ((user >> 8) & 0xfu) != 1u) {
		printf("c2q_bt: GPLL0_EVEN not ready (mode=%#x user=%#x)\n", mode, user);
		return false;
	}
	uint32_t cfg = c2q_bt_rd(g_c2q_bt.gcc17, C2Q_BT_RCG_CFG & 0xfffu);
	c2q_bt_wr(g_c2q_bt.gcc17, C2Q_BT_RCG_M & 0xfffu, m);
	c2q_bt_wr(g_c2q_bt.gcc17, C2Q_BT_RCG_N & 0xfffu, ~(n - m) & 0xffffu);
	c2q_bt_wr(g_c2q_bt.gcc17, C2Q_BT_RCG_D & 0xfffu, ~n & 0xffffu);
	c2q_bt_wr(g_c2q_bt.gcc17, C2Q_BT_RCG_CFG & 0xfffu, (cfg & ~0x771fu) | (6u << 8) | (2u << 12) | 1u);
	c2q_bt_wr(g_c2q_bt.gcc17, C2Q_BT_RCG_S6 & 0xfffu, c2q_bt_rd(g_c2q_bt.gcc17, C2Q_BT_RCG_S6 & 0xfffu) | 1u);
	bool updated = false;
	for (unsigned i = 0; i < 100u; i++) {
		if ((c2q_bt_rd(g_c2q_bt.gcc17, C2Q_BT_RCG_S6 & 0xfffu) & 1u) == 0u) {
			updated = true;
			break;
		}
		IOSleep(1);
	}
	if (!updated) {
		printf("c2q_bt: SE6 RCG update timed out for %u baud\n", baud);
		return false;
	}
	uint32_t clk_cfg = C2Q_SER_CLK_EN | (div << C2Q_CLK_DIV_SHIFT);
	c2q_bt_wr(g_c2q_bt.se, C2Q_GENI_M_CLK_CFG, clk_cfg);
	c2q_bt_wr(g_c2q_bt.se, C2Q_GENI_S_CLK_CFG, clk_cfg);
	g_c2q_bt.baud = baud;
	return true;
}

static uint32_t
c2q_bt_get_baud(void)
{
	return g_c2q_bt.baud;
}

static void
c2q_bt_flow_control(bool enabled)
{
	/* MANUAL_RFR: 0 = automatic hardware RFR, 1 = deassert RFR while changing baud. */
	c2q_bt_wr(g_c2q_bt.se, C2Q_UART_MANUAL_RFR, enabled ? 0u : 1u);
}

static uint32_t
c2q_bt_poll(void)
{
	uint32_t got = 0u;

	if (!g_c2q_bt.se) {
		return 0u;
	}
	if (g_c2q_bt.rx_head != 0u && g_c2q_bt.rx_len == 0u) {
		g_c2q_bt.rx_head = 0u;
	} else if (g_c2q_bt.rx_head > C2Q_BT_RX_BUF_CAP / 2u) {
		memmove(g_c2q_bt.rx_buf, g_c2q_bt.rx_buf + g_c2q_bt.rx_head, g_c2q_bt.rx_len);
		g_c2q_bt.rx_head = 0u;
	}
	for (;;) {
		uint32_t st = c2q_bt_rd(g_c2q_bt.se, C2Q_GENI_RX_FIFO_ST);
		uint32_t wc = st & 0x1ffffffu;
		if (wc == 0u || g_c2q_bt.rx_head + g_c2q_bt.rx_len >= C2Q_BT_RX_BUF_CAP) {
			break;
		}
		uint32_t word = c2q_bt_rd(g_c2q_bt.se, C2Q_GENI_RX_FIFO);
		g_c2q_bt.rx_buf[g_c2q_bt.rx_head + g_c2q_bt.rx_len++] = (uint8_t)(word & 0xffu);
		got++;
	}
	uint32_t sirq = c2q_bt_rd(g_c2q_bt.se, C2Q_GENI_S_IRQ_STATUS);
	if (sirq != 0u) {
		c2q_bt_wr(g_c2q_bt.se, C2Q_GENI_S_IRQ_CLEAR, sirq);
		if ((sirq & 1u) != 0u && (c2q_bt_rd(g_c2q_bt.se, C2Q_GENI_STATUS) & C2Q_S_ACTIVE) == 0u) {
			c2q_bt_wr(g_c2q_bt.se, C2Q_GENI_S_CMD0, (C2Q_UART_START_READ << C2Q_OPCODE_SHIFT) | C2Q_UART_RFR_OPEN);
		}
	}
	return got;
}

static const uint8_t *
c2q_bt_rx(uint32_t *length)
{
	*length = g_c2q_bt.rx_len;
	return g_c2q_bt.rx_buf + g_c2q_bt.rx_head;
}

static void
c2q_bt_take(uint32_t length)
{
	if (length >= g_c2q_bt.rx_len) {
		g_c2q_bt.rx_head = 0u;
		g_c2q_bt.rx_len = 0u;
	} else {
		g_c2q_bt.rx_head += length;
		g_c2q_bt.rx_len -= length;
	}
}

static bool
c2q_bt_write(const uint8_t *data, uint32_t length)
{
	if (!g_c2q_bt.se || length == 0u) {
		return false;
	}
	c2q_bt_wr(g_c2q_bt.se, C2Q_GENI_M_IRQ_CLEAR, 0xffffffffu);
	c2q_bt_wr(g_c2q_bt.se, C2Q_UART_TX_TRANS_LEN, length);
	c2q_bt_wr(g_c2q_bt.se, C2Q_GENI_M_CMD0, C2Q_UART_START_TX << C2Q_OPCODE_SHIFT);
	for (uint32_t i = 0; i < length; i++) {
		unsigned t;
		for (t = 0; t < 200u && (c2q_bt_rd(g_c2q_bt.se, C2Q_GENI_TX_FIFO_ST) & 0xfffffffu) >= 14u; t++) {
			(void)c2q_bt_poll();
			IOSleep(1);
		}
		if (t == 200u) {
			return false;
		}
		c2q_bt_wr(g_c2q_bt.se, C2Q_GENI_TX_FIFO, data[i]);
	}
	for (unsigned t = 0; t < 340u; t++) {
		(void)c2q_bt_poll();
		if ((c2q_bt_rd(g_c2q_bt.se, C2Q_GENI_M_IRQ_STATUS) & C2Q_M_CMD_DONE) != 0u) {
			c2q_bt_wr(g_c2q_bt.se, C2Q_GENI_M_IRQ_CLEAR, C2Q_M_CMD_DONE);
			return true;
		}
		if (t < 40u) {
			delay_for_interval(50, NSEC_PER_USEC);
		} else {
			IOSleep(1);
		}
	}
	c2q_bt_wr(g_c2q_bt.se, C2Q_GENI_M_CMD_CTRL, 4u);
	IOSleep(10);
	c2q_bt_wr(g_c2q_bt.se, C2Q_GENI_M_IRQ_CLEAR, 0xffffffffu);
	return false;
}

static void
c2q_bt_enable_irq(void)
{
	if (!g_c2q_bt.se || g_c2q_bt.irq_attached) {
		return;
	}
	c2q_bt_wr(g_c2q_bt.se, C2Q_GENI_S_IRQ_EN, C2Q_S_RX_IRQ_BITS);
	c2q_bt_wr(g_c2q_bt.se, C2Q_GENI_IRQ_EN, 0x3u);
	if (gic_v3_spi_attach(C2Q_BT_UART_INTID, false, annibale_bt_uart_isr, NULL) == KERN_SUCCESS) {
		g_c2q_bt.irq_attached = true;
	}
}

static void
c2q_bt_unmask_irq(void)
{
	if (g_c2q_bt.irq_attached) {
		gic_v3_spi_unmask(C2Q_BT_UART_INTID);
	}
}

static const struct annibale_bt_uart_ops c2q_bt_uart_ops = {
	.poll = c2q_bt_poll,
	.rx = c2q_bt_rx,
	.take = c2q_bt_take,
	.write = c2q_bt_write,
	.get_baud = c2q_bt_get_baud,
	.set_baud = c2q_bt_set_baud,
	.flow_control = c2q_bt_flow_control,
	.enable_irq = c2q_bt_enable_irq,
	.unmask_irq = c2q_bt_unmask_irq,
};

static bool
c2q_bt_uart_hw_init(bool honor_cts)
{
	c2q_bt_mark("[B7]");
	uint32_t cgc = c2q_bt_rd(g_c2q_bt.se, C2Q_GENI_CGC_CTRL);
	c2q_bt_wr(g_c2q_bt.se, C2Q_GENI_CGC_CTRL, cgc | 0x7fu);
	if ((c2q_bt_rd(g_c2q_bt.se, C2Q_GENI_CGC_CTRL) & 0x7fu) != 0x7fu) {
		return false;
	}
	c2q_bt_mark("[B8]");
	if (!c2q_bt_set_baud(115200u)) {
		return false;
	}
	c2q_bt_mark("[B9]");
	for (unsigned tries = 0; tries < 2u && (c2q_bt_rd(g_c2q_bt.se, C2Q_GENI_STATUS) & (C2Q_M_ACTIVE | C2Q_S_ACTIVE)) != 0u; tries++) {
		c2q_bt_wr(g_c2q_bt.se, C2Q_GENI_M_CMD_CTRL, tries == 0u ? 4u : 2u);
		c2q_bt_wr(g_c2q_bt.se, C2Q_GENI_S_CMD_CTRL, tries == 0u ? 4u : 2u);
		IOSleep(20);
		c2q_bt_wr(g_c2q_bt.se, C2Q_GENI_M_IRQ_CLEAR, 0xffffffffu);
		c2q_bt_wr(g_c2q_bt.se, C2Q_GENI_S_IRQ_CLEAR, 0xffffffffu);
	}
	if ((c2q_bt_rd(g_c2q_bt.se, C2Q_GENI_STATUS) & (C2Q_M_ACTIVE | C2Q_S_ACTIVE)) != 0u) {
		return false;
	}
	c2q_bt_wr(g_c2q_bt.se, C2Q_GENI_DMA_GEN_CFG, c2q_bt_rd(g_c2q_bt.se, C2Q_GENI_DMA_GEN_CFG) | 0xfu);
	c2q_bt_wr(g_c2q_bt.se, C2Q_GENI_OUTPUT_CTRL, 0x7fu);
	c2q_bt_wr(g_c2q_bt.se, C2Q_GENI_FORCE_DEFAULT, 1u);
	c2q_bt_wr(g_c2q_bt.se, C2Q_GENI_DMA_MODE_EN, c2q_bt_rd(g_c2q_bt.se, C2Q_GENI_DMA_MODE_EN) & ~1u);
	c2q_bt_wr(g_c2q_bt.se, C2Q_GENI_GSI_EVENT_EN, 0u);
	c2q_bt_wr(g_c2q_bt.se, C2Q_GENI_RX_WATERMARK, 8u);
	c2q_bt_wr(g_c2q_bt.se, C2Q_GENI_RX_RFR_WM, 14u);
	c2q_bt_wr(g_c2q_bt.se, C2Q_GENI_M_IRQ_CLEAR, 0xffffffffu);
	c2q_bt_wr(g_c2q_bt.se, C2Q_GENI_S_IRQ_CLEAR, 0xffffffffu);
	c2q_bt_wr(g_c2q_bt.se, C2Q_GENI_DMA_TX_IRQ_CLR, 0xffffffffu);
	c2q_bt_wr(g_c2q_bt.se, C2Q_GENI_DMA_RX_IRQ_CLR, 0xffffffffu);
	c2q_bt_wr(g_c2q_bt.se, C2Q_GENI_TX_PACK0, 0xfu);
	c2q_bt_wr(g_c2q_bt.se, C2Q_GENI_TX_PACK1, 0u);
	c2q_bt_wr(g_c2q_bt.se, C2Q_GENI_RX_PACK0, 0xfu);
	c2q_bt_wr(g_c2q_bt.se, C2Q_GENI_RX_PACK1, 0u);
	c2q_bt_wr(g_c2q_bt.se, C2Q_UART_LOOPBACK_CFG, 0u);
	c2q_bt_wr(g_c2q_bt.se, C2Q_UART_TX_TRANS_CFG, honor_cts ? 0u : C2Q_UART_CTS_IGNORE);
	c2q_bt_wr(g_c2q_bt.se, C2Q_UART_TX_PARITY_CFG, 0u);
	c2q_bt_wr(g_c2q_bt.se, C2Q_UART_RX_TRANS_CFG, 0u);
	c2q_bt_wr(g_c2q_bt.se, C2Q_UART_RX_PARITY_CFG, 0u);
	c2q_bt_wr(g_c2q_bt.se, C2Q_UART_TX_WORD_LEN, 8u);
	c2q_bt_wr(g_c2q_bt.se, C2Q_UART_RX_WORD_LEN, 8u);
	c2q_bt_wr(g_c2q_bt.se, C2Q_UART_TX_STOP_BITS, 0u);
	c2q_bt_wr(g_c2q_bt.se, C2Q_UART_RX_STALE_CNT, 0x18u);
	c2q_bt_wr(g_c2q_bt.se, C2Q_UART_MANUAL_RFR, 0u);
	c2q_bt_wr(g_c2q_bt.se, C2Q_GENI_S_CMD0, (C2Q_UART_START_READ << C2Q_OPCODE_SHIFT) | C2Q_UART_RFR_OPEN);
	g_c2q_bt.rx_head = 0u;
	g_c2q_bt.rx_len = 0u;
	return true;
}

static uint32_t
c2q_bt_drain_rx(void)
{
	uint32_t dropped = g_c2q_bt.rx_len;

	if (g_c2q_bt.se) {
		for (unsigned i = 0u; i < 8192u; i++) {
			uint32_t wc = c2q_bt_rd(g_c2q_bt.se, C2Q_GENI_RX_FIFO_ST) & 0x1ffffffu;
			if (wc == 0u) {
				break;
			}
			(void)c2q_bt_rd(g_c2q_bt.se, C2Q_GENI_RX_FIFO);
			dropped++;
		}
		uint32_t sirq = c2q_bt_rd(g_c2q_bt.se, C2Q_GENI_S_IRQ_STATUS);
		if (sirq != 0u) {
			c2q_bt_wr(g_c2q_bt.se, C2Q_GENI_S_IRQ_CLEAR, sirq);
			if ((sirq & 1u) != 0u && (c2q_bt_rd(g_c2q_bt.se, C2Q_GENI_STATUS) & C2Q_S_ACTIVE) == 0u) {
				c2q_bt_wr(g_c2q_bt.se, C2Q_GENI_S_CMD0, (C2Q_UART_START_READ << C2Q_OPCODE_SHIFT) | C2Q_UART_RFR_OPEN);
			}
		}
	}
	g_c2q_bt.rx_head = 0u;
	g_c2q_bt.rx_len = 0u;
	return dropped;
}

/* Send one HCI command (without H4 type byte) and wait for its Command Complete event (0x04 0x0e). */
static bool
c2q_bt_hci_cmd(const uint8_t *cmd, uint32_t cmd_len, uint8_t *ev_out, uint32_t ev_cap, uint32_t *ev_len_out, uint32_t timeout_ms)
{
	uint8_t pkt[260];
	uint16_t want_op;
	unsigned disc_logged = 0u;

	if (cmd_len < 3u || cmd_len > 258u || cmd_len != 3u + cmd[2]) {
		return false;
	}
	want_op = (uint16_t)(cmd[0] | ((uint16_t)cmd[1] << 8));
	pkt[0] = 0x01u;
	memcpy(pkt + 1, cmd, cmd_len);
	(void)c2q_bt_drain_rx();
	g_c2q_bt.last_tx_ok = c2q_bt_write(pkt, cmd_len + 1u);
	if (!g_c2q_bt.last_tx_ok) {
		return false;
	}
	uint32_t polls = timeout_ms + 40u;
	for (uint32_t p = 0u; p < polls; p++) {
		(void)c2q_bt_poll();
		for (;;) {
			uint32_t have = 0u;
			const uint8_t *rx = c2q_bt_rx(&have);
			if (have == 0u) {
				break;
			}
			uint8_t h4 = rx[0];
			if (h4 != 0x04u && h4 != 0x02u && h4 != 0x03u) {
				c2q_bt_take(1u);
				continue;
			}
			if (h4 == 0x02u) {
				if (have < 5u) {
					break;
				}
				uint32_t whole = 5u + (uint32_t)(rx[3] | ((uint32_t)rx[4] << 8));
				if (whole > C2Q_BT_RX_BUF_CAP) {
					c2q_bt_take(1u);
					continue;
				}
				if (have < whole) {
					break;
				}
				c2q_bt_take(whole);
				continue;
			}
			if (h4 == 0x03u) {
				if (have < 4u) {
					break;
				}
				uint32_t whole = 4u + rx[3];
				if (have < whole) {
					break;
				}
				c2q_bt_take(whole);
				continue;
			}
			if (have < 3u) {
				break;
			}
			uint32_t plen = rx[2];
			uint32_t total = 3u + plen;
			if (have < total) {
				break;
			}
			if (rx[1] == 0x0eu && plen >= 3u) {
				uint16_t got_op = (uint16_t)(rx[4] | ((uint16_t)rx[5] << 8));
				if (got_op == want_op) {
					uint32_t cp = total < ev_cap ? total : ev_cap;
					if (ev_out != NULL) {
						memcpy(ev_out, rx, cp);
					}
					if (ev_len_out != NULL) {
						*ev_len_out = cp;
					}
					c2q_bt_take(total);
					return plen >= 4u && rx[6] == 0x00u;
				}
			}
			if (disc_logged < 4u) {
				printf("c2q_bt: drop ev=%#x len=%u p0=%#x while waiting op=%#x\n",
				    rx[1], plen, plen > 0u ? rx[3] : 0u, want_op);
				disc_logged++;
			}
			c2q_bt_take(total);
		}
		if (p < 40u) {
			delay_for_interval(50, NSEC_PER_USEC);
		} else {
			IOSleep(1);
		}
	}
	return false;
}

static void
c2q_bt_hci_diag(const char *tag)
{
	uint32_t have = 0u;
	const uint8_t *rx = c2q_bt_rx(&have);
	char hex[40];
	unsigned pos = 0u;
	for (uint32_t i = 0u; i < have && i < 12u && pos + 3u < sizeof(hex); i++) {
		int n = snprintf(hex + pos, sizeof(hex) - pos, "%02x ", rx[i]);
		if (n > 0) {
			pos += (unsigned)n;
		}
	}
	hex[pos] = '\0';
	printf("c2q_bt: %s fail tx_ok=%u rx_len=%u [%s] m_irq=%#x s_irq=%#x ios=%#x hwake142=%#x\n",
	    tag, g_c2q_bt.last_tx_ok ? 1u : 0u, have, hex,
	    c2q_bt_rd(g_c2q_bt.se, C2Q_GENI_M_IRQ_STATUS),
	    c2q_bt_rd(g_c2q_bt.se, C2Q_GENI_S_IRQ_STATUS),
	    c2q_bt_rd(g_c2q_bt.se, 0x908u),
	    c2q_bt_rd(g_c2q_bt.west, 0x1000u * C2Q_BT_HOST_WAKE_GPIO));
}

static bool
c2q_bt_load_hcd(const char *fw_name)
{
	uint64_t sz = 0;
	int disk = -1;
	const uint8_t *fw = annibale_image_file("fw", fw_name, &sz, &disk);
	if (fw == NULL || sz < 3u) {
		printf("c2q_bt: missing fw/%s (size=%llu)\n", fw_name, (unsigned long long)sz);
		return false;
	}
	printf("c2q_bt: loading fw/%s (%llu B from md%d)\n", fw_name, (unsigned long long)sz, disk);
	static const uint8_t mini_drv[3] = { 0x2eu, 0xfcu, 0x00u };
	uint8_t ev[32];
	uint32_t ev_len = 0u;
	if (!c2q_bt_hci_cmd(mini_drv, sizeof(mini_drv), ev, sizeof(ev), &ev_len, 500u)) {
		printf("c2q_bt: Download_MiniDriver (0xfc2e) failed\n");
		return false;
	}
	IOSleep(50);
	uint64_t off = 0;
	uint32_t recs = 0u;
	while (off < sz) {
		if (off + 3u > sz) {
			printf("c2q_bt: truncated .hcd header at %llu\n", (unsigned long long)off);
			return false;
		}
		uint32_t rlen = 3u + fw[off + 2u];
		if (off + rlen > sz) {
			printf("c2q_bt: truncated .hcd record #%u at %llu\n", recs, (unsigned long long)off);
			return false;
		}
		if (!c2q_bt_hci_cmd(fw + off, rlen, ev, sizeof(ev), &ev_len, 1000u)) {
			printf("c2q_bt: .hcd record #%u (op=%02x%02x len=%u) failed\n",
			    recs, fw[off + 1u], fw[off], fw[off + 2u]);
			return false;
		}
		off += rlen;
		recs++;
	}
	printf("c2q_bt: .hcd uploaded OK (%u records); syncing UART for Launch_RAM\n", recs);
	if (c2q_bt_get_baud() != 115200u) {
		c2q_bt_flow_control(false);
		IOSleep(5);
		(void)c2q_bt_set_baud(115200u);
		c2q_bt_flow_control(true);
	}
	IOSleep(250);
	return true;
}
