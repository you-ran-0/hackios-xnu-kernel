/*
 * SM-N9860 (c2q / SM8250-AB) S6E3HAC_AMB687VX01_WQHD register probe & native fhd120hs switch.
 *
 * Verified live baseline (2fe36d1-b1/b2/b4/b17) and dtbo.img entry[7]:
 *   - dispcc@af00000: pclk0=0x2004, mdp=0x200c, vsync=0x2024, byte0=0x2028, esc0=0x2038, ahb=0x2080, ng=0x4004
 *   - ctl0=0x2000 (top=0x00020000, merge_3d=1, dsc_active=3, intf_active=2)
 *   - intf1=0x6b800 (ar=0x80000001, te=0x00180067, df=6/100ms at wqhd60ns)
 *   - dsc0/dsc1=0x80000/0x80400 (wqhd60ns: 1440x3088, 2x720x193, 8bpc/8bpp, block_pred=1)
 *   - pp0/pp1=0x71000/0x71800 (sde-pp-size=0xd4 on DPU 6.0; do NOT read +0x1c0!)
 *   - DSI0=0x0ae94000 (HW_VERSION=0x20040000, ctrl=0x1f5, dma=0x14000000, off=0x9b079000, trig=4)
 *   - wqhd60ns and fhd120hs share identical PLL clockrate (1,160,000,000 Hz) & PHY timings.
 *
 * Boot-arg fb_fhd120 bitmask (default 0 = disabled):
 *   1   read-only dispcc clock dump
 *   2   read-only ctl0 + intf1 dump (+100 ms frame delta)
 *   4   read-only dsc0/dsc1 dump
 *   8   read-only pp0/pp1 dump (within 0xd4)
 *   16  read-only DSI0 dump (requires bit 0 + live dispcc clocks)
 *   32  read-only DSI0 v2.4 TPG FIFO read probe (DCS 0x0A, 0x52)
 *   64  switch panel + DPU to native fhd120hs geometry 1080x2316 (60 Hz unless bit 7 set)
 *   128 also transmit samsung,vrr_tx_cmds_revA (120 Hz HS)
 *   256 transmit packets >= 16 B (DSC PPS, long VRR cmds) via DMA_CMD_OFFSET instead of TPG FIFO
 *   512 skip vrr[3] (1-byte 0x00 NOP marker)
 *   1024 read-only dump of DSI0 stream/compression regs (0x50..0x64, 0xb0..0xc4, 0x2a0..0x2bc),
 *        merge3d0, dsc0 (0x30..0x54), and intf1 (0x280..0x29c)
 *   2048 update matching wqhd60ns DSI0 stream/compression dimensions (1440/720/3088 -> 1080/540/2316)
 *        before re-enabling autorefresh and firing CTL_START
 *   4096 diagnostic only: send timing-switch + PPS + readback probe without altering DSI0/DPU geometry
 *   8192 send mode-switch/PPS/VRR/on packets in LP mode (DSI_DMA_CTRL bit 26 = 1, matching dtbo on-command-state)
 *   16384 replay full fhd120hs on-command (c2q_fhd120hs_on, skipping 0x11/0x2c/0x51)
 *   32768 also transmit Samsung 0x9e <pps[0..88]> (dt=0x29, 90 B, from gct_enter_tx_cmds_revA)
 *   65536 wrap switch in display-off (0x28, 20 ms) ... display-on (0x29) to force DDIC latch
 *   131072 per-packet ack/to error log, DSC0/DSC1 before/after dump, and DCS 0x0a/0x0c/0xba/0x60/0xa2 reads
 *   262144 minimal Samsung latch wrapper (0x9f a5 a5, 0x07 0x01, 0xf7 0x0f, 0x9f 5a 5a) around sw[]
 *
 * Included by MiniFramebufferFlip.inc.
 */

#define C2Q_DSI0_PHYS           0x0ae94000UL
#define C2Q_DSI0_SIZE           0x1000UL
#define C2Q_DSI_HW_VERSION      0x000u
#define C2Q_DSI_CTRL            0x004u
#define C2Q_DSI_STATUS          0x008u
#define C2Q_DSI_FIFO_STATUS     0x00cu
#define C2Q_DSI_DMA_CTRL        0x03cu
#define C2Q_DSI_DMA_CMD_OFFSET  0x048u
#define C2Q_DSI_DMA_CMD_LENGTH  0x04cu
#define C2Q_DSI_ACK_ERR_STATUS  0x068u
#define C2Q_DSI_RDBK_DATA0      0x06cu
#define C2Q_DSI_RDBK_DATA1      0x070u
#define C2Q_DSI_TRIG_CTRL       0x084u
#define C2Q_DSI_DMA_SW_TRIGGER  0x090u
#define C2Q_DSI_TIMEOUT_STATUS  0x0c0u
#define C2Q_DSI_INT_CTRL        0x110u
#define C2Q_DSI_SOFT_RESET      0x118u
#define C2Q_DSI_CLK_CTRL        0x11cu
#define C2Q_DSI_CLK_FORCE_ON    0x00200b3fu
#define C2Q_DSI_TPG_CTRL        0x15cu
#define C2Q_DSI_TPG_FIFO        0x17cu
#define C2Q_DSI_MDP_CTRL2       0x1b8u
#define C2Q_DSI_TIMING_DB_MODE  0x1e8u
#define C2Q_DSI_TPG_FIFO_RESET  0x1ecu
#define C2Q_DSI_REG_390         0x390u
#define C2Q_DSI_FIFO_ERR_CLEAR  0x88880480u

#define C2Q_DSI_CTRL_ON         0x5u
#define C2Q_DSI_TRIG_BLK_FRAME  (1u << 12)
#define C2Q_DSI_DMA_BUSY        0x2u
#define C2Q_DSI_INT_DMA_DONE    0x1u
#define C2Q_DSI_INT_ENABLES     0xa222aa02u
#define C2Q_DSI_DMA_EMBEDDED    (1u << 28)
#define C2Q_DSI_DMA_LP          (1u << 26)
#define C2Q_DSI_DMA_CLEAR       0xc4000000u
#define C2Q_DSI_TPG_CMD_FIFO    0x30006u
#define C2Q_DSI_390_FIFO_CLEAR  0x2u

#define C2Q_CTL_MERGE_3D_FLUSH  0x100u
#define C2Q_CTL_DSC_FLUSH       0x104u
#define C2Q_CTL_INTF_FLUSH      0x110u
#define C2Q_CTL_FLUSH_DSC_IDX   (1u << 22)
#define C2Q_CTL_FLUSH_M3D_IDX   (1u << 23)
#define C2Q_CTL_FLUSH_INTF_IDX  (1u << 31)
#define C2Q_SSPP_SRC_IMG_SIZE   0x04u
#define C2Q_FHD_W               1080u
#define C2Q_FHD_H               2316u
#define C2Q_FHD_STRIDE          (C2Q_FHD_W * 4u)
#define C2Q_FHD_BYTES           (C2Q_FHD_STRIDE * C2Q_FHD_H)
#define C2Q_FHD_HALF_W          540u
#define C2Q_DMA_SCRATCH_OFF     0x02201000UL

static struct {
	bool saved;
	bool vrr120_active;
	bool panel_revd;
	vm_offset_t dsi;
	uint32_t dsi_stream[4];
	uint32_t dsi_comp[4];
	uint32_t intf_288;
	uint32_t intf_294;
	uint32_t ar;
	uint32_t dsc[2][10];
	uint32_t lm_out[2];
	uint32_t src_img_size[2];
	struct dpu_pipe_saved pipe[2];
} gC2qWqhdSaved;

static vm_offset_t gC2qFhdDmaVa;
static uint64_t gC2qFhdDmaPa;

static void
c2q_fhd_clean_range(const void *va, uint32_t len)
{
#if defined(__arm64__) || defined(__aarch64__)
	uintptr_t p = (uintptr_t)va & ~(uintptr_t)63u;
	uintptr_t end = (uintptr_t)va + len;
	__builtin_arm_dsb(0xf);
	for (; p < end; p += 64u) {
		__asm__ volatile("dc cvac, %0" :: "r"(p) : "memory");
	}
	__builtin_arm_dsb(0xf);
#else
	(void)va;
	(void)len;
#endif
}

static inline uint32_t
c2q_dsi_rd(vm_offset_t dsi, uint32_t off)
{
	return *(volatile uint32_t *)(dsi + off);
}

static inline void
c2q_dsi_wr(vm_offset_t dsi, uint32_t off, uint32_t v)
{
	*(volatile uint32_t *)(dsi + off) = v;
	__builtin_arm_dsb(0xf);
}

static bool
c2q_dsi_wait_idle(vm_offset_t dsi)
{
	for (unsigned i = 0; i < 200u; i++) {
		if ((c2q_dsi_rd(dsi, C2Q_DSI_STATUS) & C2Q_DSI_DMA_BUSY) == 0) {
			return true;
		}
		IODelay(100);
	}
	return false;
}

static bool
c2q_dsi_wait_done(vm_offset_t dsi)
{
	for (unsigned i = 0; i < 90u; i++) {
		if ((c2q_dsi_rd(dsi, C2Q_DSI_INT_CTRL) & C2Q_DSI_INT_DMA_DONE) != 0) {
			return true;
		}
		if (i < 40u) {
			IODelay(50);
		} else {
			IOSleep(1);
		}
	}
	return false;
}

/*
 * Send one DSI packet (dt = 0x05/0x06/0x15/0x29/0x37/0x39/0x0a) via TPG command FIFO, or via
 * DMA_CMD_OFFSET inside splash slot A (+0xf00000) when use_dma is true.
 */
static const char *
c2q_dsi_send_pkt(vm_offset_t dsi, uint8_t dt, bool bta, const uint8_t *pay, uint32_t len, bool use_dma)
{
	bool is_long = (dt == 0x29u || dt == 0x39u || dt == 0x0au);
	uint32_t hdr = 0x80000000u | (bta ? 0x20000000u : 0u) | (is_long ? 0x40000000u : 0u) |
	    ((uint32_t)dt << 16);
	uint8_t raw[140];
	uint32_t total = 0;

	if (len > 128u || (!is_long && len > 2u)) {
		return "packet length invalid";
	}
	if ((c2q_dsi_rd(dsi, C2Q_DSI_CTRL) & C2Q_DSI_CTRL_ON) != C2Q_DSI_CTRL_ON) {
		return "DSI_EN or CMD_MODE_EN clear";
	}
	if (c2q_dsi_rd(dsi, C2Q_DSI_TPG_CTRL) != 0) {
		return "TPG already active";
	}
	if (!c2q_dsi_wait_idle(dsi)) {
		return "command DMA busy before send";
	}
	if (is_long) {
		hdr |= len;
		raw[0] = (uint8_t)(len & 0xffu);
		raw[1] = (uint8_t)((len >> 8) & 0xffu);
		raw[2] = dt;
		raw[3] = (uint8_t)(hdr >> 24);
		for (uint32_t i = 0; i < len; i++) {
			raw[4u + i] = pay[i];
		}
		total = 4u + len;
	} else {
		uint8_t d0 = len >= 1u ? pay[0] : 0u;
		uint8_t d1 = len >= 2u ? pay[1] : 0u;
		hdr |= ((uint32_t)d1 << 8) | d0;
		raw[0] = d0;
		raw[1] = d1;
		raw[2] = dt;
		raw[3] = (uint8_t)(hdr >> 24);
		total = 4u;
	}

	uint32_t dma = c2q_dsi_rd(dsi, C2Q_DSI_DMA_CTRL);
	uint32_t reg390 = c2q_dsi_rd(dsi, C2Q_DSI_REG_390);
	uint32_t saved_off = c2q_dsi_rd(dsi, C2Q_DSI_DMA_CMD_OFFSET);
	uint32_t saved_len = c2q_dsi_rd(dsi, C2Q_DSI_DMA_CMD_LENGTH);
	uint32_t saved_trig = c2q_dsi_rd(dsi, C2Q_DSI_TRIG_CTRL);
	bool blk = (saved_trig & C2Q_DSI_TRIG_BLK_FRAME) == 0u;
	uint32_t enables = c2q_dsi_rd(dsi, C2Q_DSI_INT_CTRL) & C2Q_DSI_INT_ENABLES;

	if (blk) {
		c2q_dsi_wr(dsi, C2Q_DSI_TRIG_CTRL, saved_trig | C2Q_DSI_TRIG_BLK_FRAME);
	}
	c2q_dsi_wr(dsi, C2Q_DSI_INT_CTRL, enables | C2Q_DSI_INT_DMA_DONE);
	uint32_t dma_flags = ((gFhd120 & 8192u) != 0u) ? (C2Q_DSI_DMA_EMBEDDED | C2Q_DSI_DMA_LP) : C2Q_DSI_DMA_EMBEDDED;
	uint32_t pad = (total + 3u) & ~3u;
	if (use_dma) {
		if (gC2qFhdDmaVa == 0u) {
			uint64_t spa = FLIP_SPLASH_PHYS + C2Q_DMA_SCRATCH_OFF;
			if (spa + 0x1000UL > FLIP_SPLASH_PHYS + FLIP_SPLASH_SIZE) {
				if (blk) {
					c2q_dsi_wr(dsi, C2Q_DSI_TRIG_CTRL, saved_trig);
				}
				return "DMA scratch page outside splash carveout";
			}
			vm_offset_t sva = ml_io_map_wcomb((vm_offset_t)spa, 0x1000u);
			if (sva == 0u) {
				if (blk) {
					c2q_dsi_wr(dsi, C2Q_DSI_TRIG_CTRL, saved_trig);
				}
				return "DMA scratch page map failed";
			}
			gC2qFhdDmaVa = sva;
			gC2qFhdDmaPa = spa;
		}
		uint8_t *dst = (uint8_t *)gC2qFhdDmaVa;
		for (uint32_t i = 0; i < total; i++) {
			dst[i] = raw[i];
		}
		for (uint32_t i = total; i < pad; i++) {
			dst[i] = 0xffu;
		}
		c2q_fhd_clean_range(dst, pad);
		c2q_dsi_wr(dsi, C2Q_DSI_DMA_CTRL, (dma & ~C2Q_DSI_DMA_CLEAR) | dma_flags);
		c2q_dsi_wr(dsi, C2Q_DSI_DMA_CMD_OFFSET, (uint32_t)gC2qFhdDmaPa);
		c2q_dsi_wr(dsi, C2Q_DSI_DMA_CMD_LENGTH, pad);
	} else {
		uint32_t words = pad / 4u;
		c2q_dsi_wr(dsi, C2Q_DSI_TPG_CTRL, C2Q_DSI_TPG_CMD_FIFO);
		for (uint32_t w = 0; w < words; w++) {
			uint32_t v = 0u;
			for (uint32_t b = 0; b < 4u; b++) {
				uint32_t idx = w * 4u + b;
				uint8_t byte = idx < total ? raw[idx] : 0xffu;
				v |= (uint32_t)byte << (b * 8u);
			}
			/* Header word uses big-endian field layout in TPG FIFO (matches MiniFramebufferDCS.inc). */
			c2q_dsi_wr(dsi, C2Q_DSI_TPG_FIFO, w == 0u ? hdr : v);
		}
		if ((words & 1u) != 0u) {
			c2q_dsi_wr(dsi, C2Q_DSI_TPG_FIFO, 0u);
		}
		c2q_dsi_wr(dsi, C2Q_DSI_DMA_CTRL, (dma & ~C2Q_DSI_DMA_CLEAR) | dma_flags);
		c2q_dsi_wr(dsi, C2Q_DSI_REG_390, reg390 & ~C2Q_DSI_390_FIFO_CLEAR);
		c2q_dsi_wr(dsi, C2Q_DSI_DMA_CMD_LENGTH, pad);
	}
	c2q_dsi_wr(dsi, C2Q_DSI_DMA_SW_TRIGGER, 1u);
	bool ok = c2q_dsi_wait_done(dsi);
	c2q_dsi_wr(dsi, C2Q_DSI_INT_CTRL, enables | C2Q_DSI_INT_DMA_DONE);
	if (!use_dma) {
		c2q_dsi_wr(dsi, C2Q_DSI_TPG_CTRL, 0u);
		c2q_dsi_wr(dsi, C2Q_DSI_TPG_FIFO_RESET, 1u);
		IODelay(1);
		c2q_dsi_wr(dsi, C2Q_DSI_TPG_FIFO_RESET, 0u);
		c2q_dsi_wr(dsi, C2Q_DSI_REG_390, reg390);
	} else {
		c2q_dsi_wr(dsi, C2Q_DSI_DMA_CMD_OFFSET, saved_off);
	}
	c2q_dsi_wr(dsi, C2Q_DSI_DMA_CTRL, dma);
	c2q_dsi_wr(dsi, C2Q_DSI_DMA_CMD_LENGTH, saved_len);
	if (blk) {
		c2q_dsi_wr(dsi, C2Q_DSI_TRIG_CTRL, saved_trig);
	}
	return ok ? NULL : "no DMA_DONE in 50 ms";
}

/* SM8250 dsi_ctrl_hw_cmn_soft_reset sequence: recover a wedged controller before writing regs. */
static void
c2q_dsi_soft_reset(vm_offset_t dsi)
{
	uint32_t saved_ctrl = c2q_dsi_rd(dsi, C2Q_DSI_CTRL);
	uint32_t saved_clk = c2q_dsi_rd(dsi, C2Q_DSI_CLK_CTRL);

	c2q_dsi_wr(dsi, C2Q_DSI_CTRL, saved_ctrl & ~0x7u);
	c2q_dsi_wr(dsi, C2Q_DSI_CLK_CTRL, saved_clk | C2Q_DSI_CLK_FORCE_ON);
	c2q_dsi_wr(dsi, C2Q_DSI_SOFT_RESET, 1u);
	IODelay(10);
	c2q_dsi_wr(dsi, C2Q_DSI_SOFT_RESET, 0u);
	c2q_dsi_wr(dsi, C2Q_DSI_CLK_CTRL, saved_clk);
	c2q_dsi_wr(dsi, C2Q_DSI_CTRL, saved_ctrl);
}

/* SM8250 dsi_ctrl_timing_setup / dsi_ctrl_hw_cmn_setup_cmd_stream:
 * Toggle CMD_MODE_EN (bit 2) off, ensure TIMING_DB_MODE=0 so writes latch immediately,
 * update compression + MDP stream0/stream1 geometry, clear sticky FIFO underflow bits,
 * and re-enable CMD_MODE_EN. Do NOT pulse DSI_SOFT_RESET afterward. */
static void
c2q_dsi_update_cmd_geom(vm_offset_t dsi, uint32_t r058, uint32_t r05c, uint32_t r2ac)
{
	uint32_t saved_ctrl = c2q_dsi_rd(dsi, C2Q_DSI_CTRL);

	c2q_dsi_wr(dsi, C2Q_DSI_CTRL, saved_ctrl & ~0x4u);
	IODelay(10);
	c2q_dsi_wr(dsi, C2Q_DSI_TIMING_DB_MODE, 0u);
	c2q_dsi_wr(dsi, 0x2a8u, 0x00003901u);
	c2q_dsi_wr(dsi, 0x2acu, r2ac);
	c2q_dsi_wr(dsi, 0x058u, r058);
	c2q_dsi_wr(dsi, 0x060u, r058);
	c2q_dsi_wr(dsi, 0x05cu, r05c);
	c2q_dsi_wr(dsi, 0x064u, r05c);
	c2q_dsi_wr(dsi, C2Q_DSI_FIFO_STATUS, C2Q_DSI_FIFO_ERR_CLEAR);
	c2q_dsi_wr(dsi, C2Q_DSI_CTRL, saved_ctrl);
}

/* Exact VESA DSC 1.1 PPS (128 B) for S6E3HAC fhd120hs (1080x2316, 2x540x193, 8 bpc, 8 bpp, bp=1). */
static void
c2q_build_fhd_pps(uint8_t pps[128])
{
	static const uint8_t rc_thresh[14] = {
		14, 28, 42, 56, 70, 84, 98, 105, 112, 119, 121, 123, 125, 126
	};
	static const uint16_t rc_range[15] = {
		0x0102u, 0x0100u, 0x0940u, 0x09beu, 0x19fcu, 0x19fau, 0x19f8u, 0x1a38u,
		0x1a78u, 0x1ab6u, 0x2af6u, 0x2b34u, 0x2b74u, 0x3b74u, 0x6bf4u
	};
	for (unsigned i = 0; i < 128u; i++) {
		pps[i] = 0u;
	}
	pps[0] = 0x11u;                 /* DSC 1.1 */
	pps[3] = 0x89u;                 /* 8 bpc, linebuf_depth=9 */
	pps[4] = 0x30u;                 /* block_pred(bit5)=1, convert_rgb(bit4)=1 */
	pps[5] = 0x80u;                 /* bits_per_pixel = 8.0 (0x0080 in Q4) */
	pps[6] = (uint8_t)(C2Q_FHD_H >> 8);
	pps[7] = (uint8_t)(C2Q_FHD_H & 0xffu);
	pps[8] = (uint8_t)(C2Q_FHD_W >> 8);
	pps[9] = (uint8_t)(C2Q_FHD_W & 0xffu);
	pps[10] = 0x00u; pps[11] = 0xc1u; /* slice_height = 193 */
	pps[12] = 0x02u; pps[13] = 0x1cu; /* slice_width = 540 */
	pps[14] = 0x02u; pps[15] = 0x1cu; /* chunk_size = 540 */
	pps[16] = 0x02u; pps[17] = 0x00u; /* initial_xmit_delay = 512 */
	pps[18] = 0x02u; pps[19] = 0x0eu; /* initial_dec_delay = 526 (verified) */
	pps[21] = 0x20u;                  /* initial_scale_value = 32 */
	pps[22] = 0x12u; pps[23] = 0xd7u; /* scale_increment_interval = 4823 (verified) */
	pps[24] = 0x00u; pps[25] = 0x07u; /* scale_decrement_interval = 7 (verified) */
	pps[27] = 0x0cu;                  /* first_line_bpg_offset = 12 */
	pps[28] = 0x00u; pps[29] = 0x80u; /* nfl_bpg_offset = 128 */
	pps[30] = 0x00u; pps[31] = 0x87u; /* slice_bpg_offset = 135 (verified) */
	pps[32] = 0x18u; pps[33] = 0x00u; /* initial_offset = 6144 */
	pps[34] = 0x10u; pps[35] = 0xf0u; /* final_offset = 4336 */
	pps[36] = 0x03u;                  /* flatness_min_qp = 3 */
	pps[37] = 0x0cu;                  /* flatness_max_qp = 12 */
	pps[38] = 0x20u; pps[39] = 0x00u; /* rc_model_size = 8192 */
	pps[40] = 0x06u;                  /* rc_edge_factor = 6 */
	pps[41] = 0x0bu;                  /* rc_quant_incr_limit0 = 11 */
	pps[42] = 0x0bu;                  /* rc_quant_incr_limit1 = 11 */
	pps[43] = 0x33u;                  /* rc_tgt_offset_hi=3, lo=3 */
	for (unsigned i = 0; i < 14u; i++) {
		pps[44u + i] = rc_thresh[i];
	}
	for (unsigned i = 0; i < 15u; i++) {
		pps[58u + i * 2u] = (uint8_t)(rc_range[i] >> 8);
		pps[59u + i * 2u] = (uint8_t)(rc_range[i] & 0xffu);
	}
}

/* Exact VESA DSC 1.1 PPS (128 B) for S6E3HAC wqhd60ns (1440x3088, 2x720x193, matching live dsc0). */
static void
c2q_build_wqhd_pps(uint8_t pps[128])
{
	c2q_build_fhd_pps(pps);
	pps[6] = 0x0cu; pps[7] = 0x10u;   /* pic_height = 3088 */
	pps[8] = 0x05u; pps[9] = 0xa0u;   /* pic_width = 1440 */
	pps[10] = 0x00u; pps[11] = 0xc1u; /* slice_height = 193 */
	pps[12] = 0x02u; pps[13] = 0xd0u; /* slice_width = 720 */
	pps[14] = 0x02u; pps[15] = 0xd0u; /* chunk_size = 720 */
	pps[16] = 0x02u; pps[17] = 0x00u; /* initial_xmit_delay = 512 */
	pps[18] = 0x02u; pps[19] = 0x68u; /* initial_dec_delay = 616 */
	pps[21] = 0x20u;                  /* initial_scale_value = 32 */
	pps[22] = 0x15u; pps[23] = 0x8bu; /* scale_increment_interval = 5515 */
	pps[24] = 0x00u; pps[25] = 0x0au; /* scale_decrement_interval = 10 */
	pps[27] = 0x0cu;                  /* first_line_bpg_offset = 12 */
	pps[28] = 0x00u; pps[29] = 0x80u; /* nfl_bpg_offset = 128 */
	pps[30] = 0x00u; pps[31] = 0x66u; /* slice_bpg_offset = 102 */
	pps[32] = 0x18u; pps[33] = 0x00u; /* initial_offset = 6144 */
	pps[34] = 0x10u; pps[35] = 0xf0u; /* final_offset = 4336 */
}

static bool
c2q_dsi_read_probe(vm_offset_t dsi)
{
	uint8_t maxret[2] = { 2u, 0u };
	uint8_t cmd0a[2] = { 0x0au, 0u };
	uint8_t cmd52[2] = { 0x52u, 0u };
	uint32_t old0 = c2q_dsi_rd(dsi, C2Q_DSI_RDBK_DATA0);
	const char *why = c2q_dsi_send_pkt(dsi, 0x37u, false, maxret, 2u, false);
	if (why == NULL) {
		why = c2q_dsi_send_pkt(dsi, 0x06u, true, cmd0a, 2u, false);
	}
	IODelay(200);
	uint32_t d0a = c2q_dsi_rd(dsi, C2Q_DSI_RDBK_DATA0);
	uint32_t ack = c2q_dsi_rd(dsi, C2Q_DSI_ACK_ERR_STATUS);
	uint32_t to = c2q_dsi_rd(dsi, C2Q_DSI_TIMEOUT_STATUS);
	if (why == NULL) {
		why = c2q_dsi_send_pkt(dsi, 0x06u, true, cmd52, 2u, false);
	}
	IODelay(200);
	uint32_t d52 = c2q_dsi_rd(dsi, C2Q_DSI_RDBK_DATA0);
	uint32_t i1 = FLIP_INTF(flip.intf);
	uint32_t f0 = flip_rd(i1 + FLIP_INTF_FRAME_COUNT);
	IOSleep(100);
	uint32_t df = flip_rd(i1 + FLIP_INTF_FRAME_COUNT) - f0;
	IOLog("MiniIOMobileFramebuffer: c2q_fhd120: TPG read probe %s old=%08x r0a=%08x r52=%08x ack=%08x to=%08x df=%u/100ms\n",
	    why ? why : "OK", old0, d0a, d52, ack, to, df);
	return why == NULL && df > 0u;
}

static uint32_t
c2q_dsi_read_reg_off(vm_offset_t dsi, uint8_t reg, uint8_t off, uint8_t ret_len, bool unlock_f0)
{
	static const uint8_t f0_un[] = { 0xf0u, 0x5au, 0x5au };
	static const uint8_t f0_lk[] = { 0xf0u, 0xa5u, 0xa5u };
	uint8_t gpara[3] = { 0xb0u, off, reg };
	uint8_t maxret[2] = { ret_len, 0u };
	uint8_t cmd[2] = { reg, 0u };
	uint32_t val = 0xffffffffu;

	if (unlock_f0 && c2q_dsi_send_pkt(dsi, 0x29u, false, f0_un, sizeof(f0_un), false) != NULL) {
		return 0xffffffffu;
	}
	if (off != 0u && c2q_dsi_send_pkt(dsi, 0x29u, false, gpara, sizeof(gpara), false) != NULL) {
		goto out;
	}
	if (c2q_dsi_send_pkt(dsi, 0x37u, false, maxret, 2u, false) != NULL) {
		goto out;
	}
	if (c2q_dsi_send_pkt(dsi, 0x06u, true, cmd, 2u, false) != NULL) {
		goto out;
	}
	IODelay(200);
	val = c2q_dsi_rd(dsi, C2Q_DSI_RDBK_DATA0);
out:
	if (unlock_f0) {
		(void)c2q_dsi_send_pkt(dsi, 0x29u, false, f0_lk, sizeof(f0_lk), false);
	}
	return val;
}

static void
c2q_fhd120_log_regs(vm_offset_t dsi, const char *tag)
{
	uint32_t rda = c2q_dsi_read_reg_off(dsi, 0xdau, 0u, 2u, false);
	uint32_t rdb = c2q_dsi_read_reg_off(dsi, 0xdbu, 0u, 2u, false);
	uint32_t rdc = c2q_dsi_read_reg_off(dsi, 0xdcu, 0u, 2u, false);
	uint32_t r0a = c2q_dsi_read_reg_off(dsi, 0x0au, 0u, 2u, false);
	uint32_t rba = c2q_dsi_read_reg_off(dsi, 0xbau, 0u, 2u, true);
	uint32_t r60 = c2q_dsi_read_reg_off(dsi, 0x60u, 0u, 2u, true);
	uint32_t ra2_06 = c2q_dsi_read_reg_off(dsi, 0xa2u, 0x06u, 2u, true);
	uint32_t ra2_08 = c2q_dsi_read_reg_off(dsi, 0xa2u, 0x08u, 2u, true);
	uint32_t ra2_0c = c2q_dsi_read_reg_off(dsi, 0xa2u, 0x0cu, 2u, true);
	IOLog("MiniIOMobileFramebuffer: c2q_fhd120: regs[%s] id=%02x/%02x/%02x 0a=%08x ba=%08x 60=%08x "
	    "a2_h=%08x a2_w=%08x a2_sw=%08x ack=%08x to=%08x\n",
	    tag,
	    rda != 0xffffffffu ? ((rda >> 16) & 0xffu) : 0xffu,
	    rdb != 0xffffffffu ? ((rdb >> 16) & 0xffu) : 0xffu,
	    rdc != 0xffffffffu ? ((rdc >> 16) & 0xffu) : 0xffu,
	    r0a, rba, r60, ra2_06, ra2_08, ra2_0c,
	    c2q_dsi_rd(dsi, C2Q_DSI_ACK_ERR_STATUS), c2q_dsi_rd(dsi, C2Q_DSI_TIMEOUT_STATUS));
}

static const char *
c2q_fhd120_send_checked(vm_offset_t dsi, uint8_t dt, const uint8_t *pay, uint32_t len, bool use_dma,
    const char *grp, unsigned idx, bool diag)
{
	uint32_t ack0 = diag ? c2q_dsi_rd(dsi, C2Q_DSI_ACK_ERR_STATUS) : 0u;
	uint32_t to0 = diag ? c2q_dsi_rd(dsi, C2Q_DSI_TIMEOUT_STATUS) : 0u;
	const char *why = c2q_dsi_send_pkt(dsi, dt, false, pay, len, use_dma);
	if (diag) {
		uint32_t ack1 = c2q_dsi_rd(dsi, C2Q_DSI_ACK_ERR_STATUS);
		uint32_t to1 = c2q_dsi_rd(dsi, C2Q_DSI_TIMEOUT_STATUS);
		if (why != NULL || ack1 != ack0 || to1 != to0) {
			IOLog("MiniIOMobileFramebuffer: c2q_fhd120: pkt %s[%u] dt=%02x op=%02x len=%u dma=%u ack=%08x->%08x to=%08x->%08x %s\n",
			    grp, idx, dt, len ? pay[0] : 0u, len, use_dma ? 1u : 0u,
			    ack0, ack1, to0, to1, why ? why : "OK");
		}
	}
	return why;
}

static const char *
c2q_fhd120_send_vrr(vm_offset_t dsi, bool to_120hs, bool revd, bool use_dma_long, bool diag_rw)
{
	static const uint8_t sw0[] = { 0xf0, 0x5a, 0x5a };
	static const uint8_t sw4[] = { 0xf0, 0xa5, 0xa5 };
	static const uint8_t g_lfd_set[] = { 0xb0, 0x06, 0xbd };
	static const uint8_t lfd_120hs[] = { 0xbd, 0x00, 0x00, 0x10, 0x00, 0x01, 0x00, 0x00, 0x00, 0x01 };
	static const uint8_t lfd_60ns[]  = { 0xbd, 0x00, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00 };
	static const uint8_t g_lfd_on[]  = { 0xb0, 0x13, 0xbd };
	static const uint8_t lfd_on[]    = { 0xbd, 0x41 };
	static const uint8_t osc1_120hs_a[] = { 0xf2, 0xc1, 0xb4, 0x04, 0x00, 0x01, 0x1c, 0x00, 0x14, 0x10, 0x00, 0x14, 0xbc, 0x1c, 0x00, 0x14, 0x10, 0x00 };
	static const uint8_t osc1_120hs_d[] = { 0xf2, 0xc1, 0xb4, 0x04, 0x00, 0x01, 0x20, 0x00, 0x10, 0x10, 0x00, 0x14, 0xbc, 0x20, 0x00, 0x10, 0x10, 0x00 };
	static const uint8_t osc1_60ns_a[]  = { 0xf2, 0xc3, 0xb4, 0x04, 0x14, 0x01, 0x1c, 0x00, 0x14, 0x10, 0x00, 0x14, 0xbc, 0x1c, 0x00, 0x34, 0x0f, 0xe0 };
	static const uint8_t osc1_60ns_d[]  = { 0xf2, 0xc3, 0xb4, 0x04, 0x14, 0x01, 0x20, 0x00, 0x10, 0x10, 0x00, 0x14, 0xbc, 0x20, 0x00, 0x30, 0x0f, 0xe0 };
	static const uint8_t g_osc2[]    = { 0xb0, 0x12, 0x6a };
	static const uint8_t osc2_hs[]   = { 0x6a, 0x21, 0x0f };
	static const uint8_t osc2_ns[]   = { 0x6a, 0x00, 0x0f };
	static const uint8_t freq_hs[]   = { 0x60, 0x08, 0x00 };
	static const uint8_t freq_ns[]   = { 0x60, 0x00, 0x00 };
	static const uint8_t g_vtot_hs[] = { 0xb0, 0x43, 0xb1 };
	static const uint8_t g_vtot_ns[] = { 0xb0, 0x2b, 0xb1 };
	static const uint8_t vtot_hs_a[] = { 0xb1, 0x0c, 0x30 };
	static const uint8_t vtot_hs_d[] = { 0xb1, 0x0c, 0x40 };
	static const uint8_t vtot_ns_a[] = { 0xb1, 0x0c, 0x30 };
	static const uint8_t vtot_ns_d[] = { 0xb1, 0x0c, 0x60 };
	static const uint8_t g_otp_hs[]  = { 0xb0, 0x55, 0xb1 };
	static const uint8_t g_otp_ns[]  = { 0xb0, 0x3d, 0xb1 };
	static const uint8_t otp_hs_a[]  = { 0xb1, 0x0c, 0x30, 0x0b, 0xf2 };
	static const uint8_t otp_hs_d[]  = { 0xb1, 0x0c, 0x40, 0x0c, 0x02 };
	static const uint8_t otp_ns_a[]  = { 0xb1, 0x0c, 0x30, 0x0b, 0xf2 };
	static const uint8_t otp_ns_d[]  = { 0xb1, 0x0c, 0x60, 0x0c, 0x22 };
	static const uint8_t te_mod[]    = { 0xb9, 0x08 };
	static const uint8_t g_aor_hs[]  = { 0xb0, 0x59, 0xb1 };
	static const uint8_t g_aor_ns[]  = { 0xb0, 0x41, 0xb1 };
	static const uint8_t aor_hs_a[]  = { 0xb1, 0x01, 0xf0 };
	static const uint8_t aor_hs_d[]  = { 0xb1, 0x01, 0xf8 };
	static const uint8_t aor_ns_a[]  = { 0xb1, 0x01, 0xf0 };
	static const uint8_t aor_ns_d[]  = { 0xb1, 0x02, 0x00 };
	static const uint8_t f7_0f[]     = { 0xf7, 0x0f };

	const struct { const uint8_t *p; uint32_t n; } seq[] = {
		{ sw0, sizeof(sw0) },
		{ g_lfd_set, sizeof(g_lfd_set) },
		{ to_120hs ? lfd_120hs : lfd_60ns, 10u },
		{ g_lfd_on, sizeof(g_lfd_on) },
		{ lfd_on, sizeof(lfd_on) },
		{ to_120hs ? (revd ? osc1_120hs_d : osc1_120hs_a) : (revd ? osc1_60ns_d : osc1_60ns_a), 18u },
		{ g_osc2, sizeof(g_osc2) },
		{ to_120hs ? osc2_hs : osc2_ns, 3u },
		{ to_120hs ? freq_hs : freq_ns, 3u },
		/* Skip b0 29 f4 / 22-zero f4 to preserve panel MTP VBIAS/VAINT. */
		{ to_120hs ? g_vtot_hs : g_vtot_ns, 3u },
		{ to_120hs ? (revd ? vtot_hs_d : vtot_hs_a) : (revd ? vtot_ns_d : vtot_ns_a), 3u },
		{ to_120hs ? g_otp_hs : g_otp_ns, 3u },
		{ to_120hs ? (revd ? otp_hs_d : otp_hs_a) : (revd ? otp_ns_d : otp_ns_a), 5u },
		{ te_mod, sizeof(te_mod) },
		{ to_120hs ? g_aor_hs : g_aor_ns, 3u },
		{ to_120hs ? (revd ? aor_hs_d : aor_hs_a) : (revd ? aor_ns_d : aor_ns_a), 3u },
		{ f7_0f, sizeof(f7_0f) },
		{ sw4, sizeof(sw4) },
	};
	const char *why = NULL;

	for (unsigned i = 0; i < sizeof(seq) / sizeof(seq[0]) && why == NULL; i++) {
		bool dma_it = use_dma_long && seq[i].n >= 16u;
		why = c2q_fhd120_send_checked(dsi, 0x29u, seq[i].p, seq[i].n, dma_it,
		    to_120hs ? "vrr120" : "vrr60", i, diag_rw);
	}
	return why;
}

static bool
c2q_fhd120_switch(vm_offset_t dsi, bool want_vrr120, bool use_dma_long)
{
	/* dtbo.img entry[7] fhd120hs / wqhd60ns timing-switch-command */
	static const uint8_t p_9f_un[] = { 0x9f, 0xa5, 0xa5 };
	static const uint8_t p_9f_lk[] = { 0x9f, 0x5a, 0x5a };
	static const uint8_t p_28[] = { 0x28 };
	static const uint8_t p_29[] = { 0x29 };
	static const uint8_t p_07_01[] = { 0x01 };
	static const uint8_t p_f7_0f[] = { 0xf7, 0x0f };
	static const uint8_t p_7a_off[] = { 0x7a, 0x00 };
	static const uint8_t sw0[] = { 0xf0, 0x5a, 0x5a };
	static const uint8_t sw1[] = { 0x2a, 0x00, 0x00, 0x04, 0x37 };
	static const uint8_t sw2[] = { 0x2b, 0x00, 0x00, 0x09, 0x0b };
	static const uint8_t sw3[] = { 0xba, 0x02 };
	static const uint8_t sw4[] = { 0xf0, 0xa5, 0xa5 };
	static const uint8_t wq1[] = { 0x2a, 0x00, 0x00, 0x05, 0x9f };
	static const uint8_t wq2[] = { 0x2b, 0x00, 0x00, 0x0c, 0x7f };
	static const uint8_t wq3[] = { 0xba, 0x01 };
	static const struct { const uint8_t *p; uint32_t n; } sw[] = {
		{ sw0, sizeof(sw0) }, { sw1, sizeof(sw1) }, { sw2, sizeof(sw2) }, { sw3, sizeof(sw3) }, { sw4, sizeof(sw4) },
	};
	static const struct { const uint8_t *p; uint32_t n; } wq[] = {
		{ sw0, sizeof(sw0) }, { wq1, sizeof(wq1) }, { wq2, sizeof(wq2) }, { wq3, sizeof(wq3) }, { sw4, sizeof(sw4) },
	};

	uint32_t i1 = FLIP_INTF(flip.intf);
	uint32_t saved_ar = flip_rd(i1 + FLIP_INTF_AUTOREFRESH);
	bool lp_mode = (gFhd120 & 8192u) != 0u;
	bool full_on = (gFhd120 & 16384u) != 0u;
	bool send_9e = (gFhd120 & 32768u) != 0u;
	bool off_on = (gFhd120 & 65536u) != 0u;
	bool diag_rw = (gFhd120 & 131072u) != 0u;
	bool latch_min = (gFhd120 & 262144u) != 0u;

	flip_wr(i1 + FLIP_INTF_AUTOREFRESH, saved_ar & ~FLIP_AUTOREFRESH_ENABLE);
	for (unsigned i = 0; i < 40u && (c2q_dsi_rd(dsi, C2Q_DSI_STATUS) & 0x7u) != 0u; i++) {
		IOSleep(1);
	}
	if ((c2q_dsi_rd(dsi, C2Q_DSI_STATUS) & 0x7u) != 0u || c2q_dsi_rd(dsi, C2Q_DSI_TPG_CTRL) != 0u) {
		uint32_t s0 = c2q_dsi_rd(dsi, C2Q_DSI_STATUS);
		uint32_t f0 = c2q_dsi_rd(dsi, C2Q_DSI_FIFO_STATUS);
		uint32_t t0 = c2q_dsi_rd(dsi, C2Q_DSI_TPG_CTRL);
		c2q_dsi_wr(dsi, C2Q_DSI_TPG_CTRL, 0u);
		c2q_dsi_wr(dsi, C2Q_DSI_TPG_FIFO_RESET, 1u);
		IODelay(5);
		c2q_dsi_wr(dsi, C2Q_DSI_TPG_FIFO_RESET, 0u);
		c2q_dsi_soft_reset(dsi);
		IOLog("MiniIOMobileFramebuffer: c2q_fhd120: auto-recovered stuck DSI0 (sts=%08x->%08x fifo=%08x->%08x tpg=%08x)\n",
		    s0, c2q_dsi_rd(dsi, C2Q_DSI_STATUS), f0, c2q_dsi_rd(dsi, C2Q_DSI_FIFO_STATUS), t0);
	}
	IOSleep(10);
	uint32_t r_dc = c2q_dsi_read_reg_off(dsi, 0xdcu, 0u, 2u, false);
	uint32_t id3 = (r_dc != 0xffffffffu) ? ((r_dc >> 16) & 0xffu) : 0u;
	bool revd = (id3 >= 0x52u && id3 != 0xffu);
	IOLog("MiniIOMobileFramebuffer: c2q_fhd120: panel id3=0x%02x (%s)\n", id3, revd ? "revD" : "revA-C");
	if (diag_rw) {
		c2q_fhd120_log_regs(dsi, "pre");
	}

	uint8_t pps[128];
	c2q_build_fhd_pps(pps);
	const char *why = NULL;
	if (off_on) {
		why = c2q_fhd120_send_checked(dsi, 0x29u, p_9f_un, sizeof(p_9f_un), false, "off", 0, diag_rw);
		if (why == NULL) {
			why = c2q_fhd120_send_checked(dsi, 0x05u, p_28, sizeof(p_28), false, "off", 1, diag_rw);
			if (why == NULL) {
				IOSleep(20);
			}
		}
	}
	if (why == NULL && full_on) {
		unsigned cnt = (unsigned)(sizeof(c2q_fhd120hs_on) / sizeof(c2q_fhd120hs_on[0]));
		for (unsigned i = 0; i < cnt && why == NULL; i++) {
			const uint8_t *pay = c2q_fhd120hs_blob + c2q_fhd120hs_on[i].off;
			uint8_t dt = c2q_fhd120hs_on[i].dt;
			uint32_t len = c2q_fhd120hs_on[i].len;
			if ((dt == 0x05u && len == 1u && pay[0] == 0x11u) ||
			    (dt == 0x29u && len >= 1u && (pay[0] == 0x2cu || pay[0] == 0x51u))) {
				continue;
			}
			bool dma_it = use_dma_long && len >= 16u;
			why = c2q_fhd120_send_checked(dsi, dt, pay, len, dma_it, "on", i, diag_rw);
			if (why == NULL && c2q_fhd120hs_on[i].wait_ms != 0u) {
				IOSleep(c2q_fhd120hs_on[i].wait_ms);
			}
		}
	} else if (why == NULL) {
		if (latch_min) {
			why = c2q_fhd120_send_checked(dsi, 0x29u, p_9f_un, sizeof(p_9f_un), false, "lm", 0, diag_rw);
		}
		for (unsigned i = 0; i < sizeof(sw) / sizeof(sw[0]) && why == NULL; i++) {
			why = c2q_fhd120_send_checked(dsi, 0x29u, sw[i].p, sw[i].n, false, "sw", i, diag_rw);
		}
		if (why == NULL && latch_min) {
			why = c2q_fhd120_send_checked(dsi, 0x07u, p_07_01, sizeof(p_07_01), false, "lm", 1, diag_rw);
			if (why == NULL) {
				why = c2q_fhd120_send_checked(dsi, 0x29u, sw0, sizeof(sw0), false, "lm", 2, diag_rw);
			}
			if (why == NULL) {
				why = c2q_fhd120_send_checked(dsi, 0x29u, p_f7_0f, sizeof(p_f7_0f), false, "lm", 3, diag_rw);
			}
			if (why == NULL) {
				why = c2q_fhd120_send_checked(dsi, 0x29u, sw4, sizeof(sw4), false, "lm", 4, diag_rw);
			}
			if (why == NULL) {
				why = c2q_fhd120_send_checked(dsi, 0x29u, p_9f_lk, sizeof(p_9f_lk), false, "lm", 5, diag_rw);
			}
		}
	}
	if (why != NULL) {
		IOLog("MiniIOMobileFramebuffer: c2q_fhd120: timing-switch failed: %s\n", why);
		flip_wr(i1 + FLIP_INTF_AUTOREFRESH, saved_ar);
		return false;
	}
	/* Samsung dsi_panel_update_pps() wraps 0x0a PPS in Level-0 key (9f a5 a5 ... 9f 5a 5a). */
	why = c2q_fhd120_send_checked(dsi, 0x29u, p_9f_un, sizeof(p_9f_un), false, "pps0a", 0, diag_rw);
	if (why == NULL) {
		why = c2q_fhd120_send_checked(dsi, 0x0au, pps, sizeof(pps), use_dma_long, "pps0a", 1, diag_rw);
	}
	if (why == NULL) {
		why = c2q_fhd120_send_checked(dsi, 0x29u, p_9f_lk, sizeof(p_9f_lk), false, "pps0a", 2, diag_rw);
	}
	if (why != NULL) {
		IOLog("MiniIOMobileFramebuffer: c2q_fhd120: PPS (%s) failed: %s\n",
		    use_dma_long ? "DMA" : "TPG", why);
		flip_wr(i1 + FLIP_INTF_AUTOREFRESH, saved_ar);
		return false;
	}
	if (send_9e) {
		uint8_t pps9e[90];
		pps9e[0] = 0x9eu;
		for (unsigned i = 0; i < 89u; i++) {
			pps9e[1u + i] = pps[i];
		}
		why = c2q_fhd120_send_checked(dsi, 0x29u, p_9f_un, sizeof(p_9f_un), false, "pps9e", 0, diag_rw);
		if (why == NULL) {
			why = c2q_fhd120_send_checked(dsi, 0x29u, sw0, sizeof(sw0), false, "pps9e", 1, diag_rw);
		}
		if (why == NULL) {
			why = c2q_fhd120_send_checked(dsi, 0x29u, pps9e, sizeof(pps9e), use_dma_long, "pps9e", 2, diag_rw);
		}
		if (why == NULL) {
			why = c2q_fhd120_send_checked(dsi, 0x29u, p_f7_0f, sizeof(p_f7_0f), false, "pps9e", 3, diag_rw);
		}
		if (why == NULL) {
			why = c2q_fhd120_send_checked(dsi, 0x29u, sw4, sizeof(sw4), false, "pps9e", 4, diag_rw);
		}
		if (why == NULL) {
			why = c2q_fhd120_send_checked(dsi, 0x29u, p_9f_lk, sizeof(p_9f_lk), false, "pps9e", 5, diag_rw);
		}
		if (why != NULL) {
			IOLog("MiniIOMobileFramebuffer: c2q_fhd120: PPS 0x9e failed: %s\n", why);
			flip_wr(i1 + FLIP_INTF_AUTOREFRESH, saved_ar);
			return false;
		}
	}
	/* Ensure S6E3HAC hardware Self-Mask overlay is disabled. */
	if (c2q_fhd120_send_checked(dsi, 0x29u, sw0, sizeof(sw0), false, "sm", 0, diag_rw) == NULL &&
	    c2q_fhd120_send_checked(dsi, 0x29u, p_7a_off, sizeof(p_7a_off), false, "sm", 1, diag_rw) == NULL) {
		(void)c2q_fhd120_send_checked(dsi, 0x29u, sw4, sizeof(sw4), false, "sm", 2, diag_rw);
	}
	IOLog("MiniIOMobileFramebuffer: c2q_fhd120: PPS (%s lp=%u full=%u p9e=%u oo=%u lm=%u pa=%08x) sent ack=%08x fifo=%08x to=%08x sts=%08x\n",
	    use_dma_long ? "DMA" : "TPG", lp_mode, full_on, send_9e, off_on, latch_min,
	    (uint32_t)(gC2qFhdDmaPa),
	    c2q_dsi_rd(dsi, C2Q_DSI_ACK_ERR_STATUS), c2q_dsi_rd(dsi, C2Q_DSI_FIFO_STATUS),
	    c2q_dsi_rd(dsi, C2Q_DSI_TIMEOUT_STATUS), c2q_dsi_rd(dsi, C2Q_DSI_STATUS));
	if ((gFhd120 & 4096u) != 0u) {
		if (diag_rw) {
			c2q_fhd120_log_regs(dsi, "post_diag");
		}
		/* Restore panel to WQHD60NS so diag-only never leaves DDIC cropped to 1080x2316. */
		uint8_t wpps[128];
		c2q_build_wqhd_pps(wpps);
		for (unsigned i = 0; i < sizeof(wq) / sizeof(wq[0]); i++) {
			(void)c2q_dsi_send_pkt(dsi, 0x29u, false, wq[i].p, wq[i].n, false);
		}
		if (c2q_dsi_send_pkt(dsi, 0x29u, false, p_9f_un, sizeof(p_9f_un), false) == NULL) {
			(void)c2q_dsi_send_pkt(dsi, 0x0au, false, wpps, sizeof(wpps), use_dma_long);
			(void)c2q_dsi_send_pkt(dsi, 0x29u, false, p_9f_lk, sizeof(p_9f_lk), false);
		}
		flip_wr(i1 + FLIP_INTF_AUTOREFRESH, saved_ar);
		(void)c2q_dsi_read_probe(dsi);
		IOLog("MiniIOMobileFramebuffer: c2q_fhd120: diag-only (bit 12), panel restored to wqhd60ns\n");
		return true;
	}
	if (diag_rw) {
		c2q_fhd120_log_regs(dsi, "post_pps");
	}
	if (off_on) {
		why = c2q_fhd120_send_checked(dsi, 0x29u, p_9f_un, sizeof(p_9f_un), false, "on29", 0, diag_rw);
		if (why == NULL) {
			why = c2q_fhd120_send_checked(dsi, 0x05u, p_29, sizeof(p_29), false, "on29", 1, diag_rw);
		}
		if (why == NULL) {
			why = c2q_fhd120_send_checked(dsi, 0x29u, p_9f_lk, sizeof(p_9f_lk), false, "on29", 2, diag_rw);
		}
		if (why != NULL) {
			IOLog("MiniIOMobileFramebuffer: c2q_fhd120: display-on failed: %s\n", why);
			flip_wr(i1 + FLIP_INTF_AUTOREFRESH, saved_ar);
			return false;
		}
	}

	uint32_t pre_sts = c2q_dsi_rd(dsi, C2Q_DSI_STATUS);
	uint32_t pre_fifo = c2q_dsi_rd(dsi, C2Q_DSI_FIFO_STATUS);
	/* Snapshot exact wqhd60ns state so oem stop / quiesce can cleanly restore it. */
	gC2qWqhdSaved.saved = true;
	gC2qWqhdSaved.vrr120_active = false;
	gC2qWqhdSaved.panel_revd = revd;
	gC2qWqhdSaved.dsi = dsi;
	gC2qWqhdSaved.ar = saved_ar;
	gC2qWqhdSaved.intf_288 = flip_rd(i1 + 0x288u);
	gC2qWqhdSaved.intf_294 = flip_rd(i1 + 0x294u);
	for (unsigned i = 0; i < 4u; i++) {
		gC2qWqhdSaved.dsi_stream[i] = c2q_dsi_rd(dsi, 0x054u + i * 4u);
		gC2qWqhdSaved.dsi_comp[i] = c2q_dsi_rd(dsi, 0x2a4u + i * 4u);
	}
	for (unsigned p = 0; p < 2u; p++) {
		uint32_t b = FLIP_MDP + flipPipe[p].base;
		dpu_pipe_save(p, &gC2qWqhdSaved.pipe[p]);
		gC2qWqhdSaved.src_img_size[p] = flip_rd(b + C2Q_SSPP_SRC_IMG_SIZE);
		gC2qWqhdSaved.lm_out[p] = flip_rd(FLIP_LM(p) + 4u);
	}
	if (diag_rw) {
		uint32_t ctl0 = FLIP_CTL(flip.ctl);
		uint32_t dsc0 = FLIP_MDP + 0x80000u;
		IOLog("MiniIOMobileFramebuffer: c2q_fhd120: ctl%u active m3d=%08x dsc=%08x intf=%08x dsc0[00/04]=%08x/%08x dsi[1b8/1e8]=%08x/%08x lm_out=%08x/%08x\n",
		    flip.ctl, flip_rd(ctl0 + 0xe4u), flip_rd(ctl0 + 0xe8u), flip_rd(ctl0 + 0xf4u),
		    flip_rd(dsc0 + 0x00u), flip_rd(dsc0 + 0x04u),
		    c2q_dsi_rd(dsi, C2Q_DSI_MDP_CTRL2), c2q_dsi_rd(dsi, C2Q_DSI_TIMING_DB_MODE),
		    gC2qWqhdSaved.lm_out[0], gC2qWqhdSaved.lm_out[1]);
	}
	for (unsigned d = 0; d < 2u; d++) {
		uint32_t db = FLIP_MDP + 0x80000u + 0x400u * d;
		for (unsigned r = 0; r < 10u; r++) {
			gC2qWqhdSaved.dsc[d][r] = flip_rd(db + 0x08u + r * 4u);
		}
		if (diag_rw) {
			IOLog("MiniIOMobileFramebuffer: c2q_fhd120: saved dsc%u[08..2c]=%08x %08x %08x %08x %08x %08x %08x %08x %08x %08x\n",
			    d, gC2qWqhdSaved.dsc[d][0], gC2qWqhdSaved.dsc[d][1], gC2qWqhdSaved.dsc[d][2],
			    gC2qWqhdSaved.dsc[d][3], gC2qWqhdSaved.dsc[d][4], gC2qWqhdSaved.dsc[d][5],
			    gC2qWqhdSaved.dsc[d][6], gC2qWqhdSaved.dsc[d][7], gC2qWqhdSaved.dsc[d][8],
			    gC2qWqhdSaved.dsc[d][9]);
		}
	}
	if ((gFhd120 & 2048u) != 0u) {
		uint32_t old_058 = gC2qWqhdSaved.dsi_stream[1];
		uint32_t old_05c = gC2qWqhdSaved.dsi_stream[2];
		uint32_t old_2ac = gC2qWqhdSaved.dsi_comp[2];
		uint32_t new_058 = (old_058 == 0x05a10039u) ? 0x04390039u : old_058;
		uint32_t new_05c = (old_05c == 0x0c1001e0u) ? 0x090c0168u : old_05c;
		uint32_t new_2ac = (old_2ac == 0x000002d0u) ? 0x0000021cu : old_2ac;
		c2q_dsi_update_cmd_geom(dsi, new_058, new_05c, new_2ac);
		IOLog("MiniIOMobileFramebuffer: c2q_fhd120: DSI0 cmd geom 058:%08x->%08x 05c:%08x->%08x 2ac:%08x->%08x (rb ctrl=%08x 058=%08x 05c=%08x 2a8=%08x 2ac=%08x)\n",
		    old_058, new_058, old_05c, new_05c, old_2ac, new_2ac,
		    c2q_dsi_rd(dsi, C2Q_DSI_CTRL), c2q_dsi_rd(dsi, 0x058u), c2q_dsi_rd(dsi, 0x05cu),
		    c2q_dsi_rd(dsi, 0x2a8u), c2q_dsi_rd(dsi, 0x2acu));
		/* 60 Hz tear-check at 2316 lines: 19.2M / (138 * 2316) = 60.08 Hz. */
		flip_wr(i1 + 0x288u, 0x0018008au);
		if (gC2qWqhdSaved.intf_294 == 3088u) {
			flip_wr(i1 + 0x294u, C2Q_FHD_H);
			IOLog("MiniIOMobileFramebuffer: c2q_fhd120: intf%u[288]=%08x->0018008a [294]=%08x->%08x\n",
			    flip.intf, gC2qWqhdSaved.intf_288, gC2qWqhdSaved.intf_294, C2Q_FHD_H);
		}
	}

	/* Clear both 1080x2316 buffers before latching the new pipe geometry. */
	if (flip.va[0] != NULL) {
		bzero(flip.va[0], C2Q_FHD_BYTES);
	}
	if (flip.va[1] != NULL) {
		bzero(flip.va[1], C2Q_FHD_BYTES);
	}
	__builtin_arm_dsb(0xf);

	/* Program dual-pipe VIG0+VIG1 -> LM0+LM1 -> DSC0+DSC1 for native 1080x2316 (540+540x2316).
	 * On SM8250 both VIG pipes use SRC0_ADDR=fb_pa (offset 0) and select halves via SRC_XY. */
	uint32_t sz_half = (C2Q_FHD_H << 16) | C2Q_FHD_HALF_W;
	for (unsigned p = 0; p < 2u; p++) {
		uint32_t b = FLIP_MDP + flipPipe[p].base;
		uint32_t xoff = p == 0u ? 0u : C2Q_FHD_HALF_W;
		flip_wr(b + FLIP_SSPP_SRC_SIZE, sz_half);
		flip_wr(b + FLIP_SSPP_SRC_XY, xoff);
		flip_wr(b + FLIP_SSPP_OUT_SIZE, sz_half);
		flip_wr(b + FLIP_SSPP_OUT_XY, xoff);
		flip_wr(b + FLIP_SSPP_YSTRIDE0, C2Q_FHD_STRIDE);
		flip_wr(b + FLIP_SSPP_SRC0_ADDR, (uint32_t)flip.pa[0]);
		flip_wr(b + FLIP_SSPP_SW_PIX_EXT_C0_LR, 0u);
		flip_wr(b + FLIP_SSPP_SW_PIX_EXT_C0_TB, 0u);
		flip_wr(b + FLIP_SSPP_SW_PIX_EXT_C0_REQ, sz_half);
		flip_wr(b + FLIP_SSPP_SW_PIX_EXT_C1C2_LR, 0u);
		flip_wr(b + FLIP_SSPP_SW_PIX_EXT_C1C2_TB, 0u);
		flip_wr(b + FLIP_SSPP_SW_PIX_EXT_C1C2_REQ, sz_half);
		flip_wr(b + FLIP_SSPP_SW_PIX_EXT_C3_LR, 0u);
		flip_wr(b + FLIP_SSPP_SW_PIX_EXT_C3_TB, 0u);
		flip_wr(b + FLIP_SSPP_SW_PIX_EXT_C3_REQ, sz_half);
		flip_wr(b + FLIP_QSEED3_OFFSET + FLIP_QSEED3_OP_MODE, 0u);
		flip.offset[p] = 0u;
		uint32_t lm = FLIP_LM(p);
		flip_wr(lm + 4u, sz_half);
	}
	for (unsigned d = 0; d < 2u; d++) {
		uint32_t db = FLIP_MDP + 0x80000u + 0x400u * d;
		flip_wr(db + 0x08u, (C2Q_FHD_W << 16) | C2Q_FHD_H);
		flip_wr(db + 0x0cu, (C2Q_FHD_HALF_W << 16) | 0xc1u);
		flip_wr(db + 0x10u, C2Q_FHD_HALF_W << 16);
		flip_wr(db + 0x14u, 0x020e0200u);
		flip_wr(db + 0x18u, 0x00000020u);
		flip_wr(db + 0x1cu, 0x00000007u);
		flip_wr(db + 0x20u, 0x000012d7u);
		flip_wr(db + 0x24u, 0x0000000cu);
		flip_wr(db + 0x28u, 0x00800087u);
		flip_wr(db + 0x2cu, 0x180010f0u);
	}

	flip.bytes = C2Q_FHD_BYTES;
	flip.rows = C2Q_FHD_H;
	dpuScale.capable = false;
	dpuScale.active = false;

	uint32_t ctl = FLIP_CTL(flip.ctl);
	uint32_t flush_mask = flip.flush | (1u << 6) | (1u << 7) | C2Q_CTL_FLUSH_DSC_IDX | C2Q_CTL_FLUSH_INTF_IDX;
	flip_wr(ctl + C2Q_CTL_DSC_FLUSH, 0x3u);
	/* SM8250 sde_hw_ctl.c: CTL_INTF_ACTIVE & CTL_INTF_FLUSH both use BIT(intf_idx - INTF_0) = BIT(flip.intf) = 0x2 for INTF_1. */
	flip_wr(ctl + C2Q_CTL_INTF_FLUSH, 1u << flip.intf);
	if (flip_rd(ctl + 0xe4u) != 0u) {
		flip_wr(ctl + C2Q_CTL_MERGE_3D_FLUSH, flip_rd(ctl + 0xe4u));
		flush_mask |= C2Q_CTL_FLUSH_M3D_IDX;
	}
	flip_wr(ctl + FLIP_CTL_FLUSH, flush_mask);
	flip_wr(i1 + FLIP_INTF_AUTOREFRESH, saved_ar | FLIP_AUTOREFRESH_ENABLE | 1u);
	flip_wr(ctl + FLIP_CTL_START, 1u);

	for (unsigned i = 0; i < 50u && (flip_rd(ctl + FLIP_CTL_FLUSH) & flush_mask) != 0u; i++) {
		IOSleep(1);
	}
	uint32_t f_s1 = flip_rd(i1 + FLIP_INTF_FRAME_COUNT);
	IOSleep(40);
	uint32_t df_s1 = flip_rd(i1 + FLIP_INTF_FRAME_COUNT) - f_s1;
	IOLog("MiniIOMobileFramebuffer: c2q_fhd120: stage1(60Hz) df=%u/40ms flush=%08x ack=%08x fifo=%08x to=%08x sts=%08x\n",
	    df_s1, flip_rd(ctl + FLIP_CTL_FLUSH),
	    c2q_dsi_rd(dsi, C2Q_DSI_ACK_ERR_STATUS), c2q_dsi_rd(dsi, C2Q_DSI_FIFO_STATUS),
	    c2q_dsi_rd(dsi, C2Q_DSI_TIMEOUT_STATUS), c2q_dsi_rd(dsi, C2Q_DSI_STATUS));
	if (diag_rw) {
		for (unsigned d = 0; d < 2u; d++) {
			uint32_t db = FLIP_MDP + 0x80000u + 0x400u * d;
			IOLog("MiniIOMobileFramebuffer: c2q_fhd120: new dsc%u[08..2c]=%08x %08x %08x %08x %08x %08x %08x %08x %08x %08x\n",
			    d, flip_rd(db + 0x08u), flip_rd(db + 0x0cu), flip_rd(db + 0x10u), flip_rd(db + 0x14u),
			    flip_rd(db + 0x18u), flip_rd(db + 0x1cu), flip_rd(db + 0x20u), flip_rd(db + 0x24u),
			    flip_rd(db + 0x28u), flip_rd(db + 0x2cu));
		}
	}
	/* Samsung HS_NM_MULTI_RES_FIRST: send VRR_120HS after at least one clean 1080x2316 frame. */
	if (want_vrr120) {
		flip_wr(i1 + FLIP_INTF_AUTOREFRESH, saved_ar & ~FLIP_AUTOREFRESH_ENABLE);
		for (unsigned i = 0; i < 40u && (c2q_dsi_rd(dsi, C2Q_DSI_STATUS) & 0x7u) != 0u; i++) {
			IOSleep(1);
		}
		IOSleep(2);
		why = c2q_fhd120_send_vrr(dsi, true, revd, use_dma_long, diag_rw);
		if (why == NULL) {
			/* 120 Hz tear-check at 2316 lines: 19.2M / (69 * 2316) = 120.15 Hz. */
			flip_wr(i1 + 0x288u, 0x00180045u);
			gC2qWqhdSaved.vrr120_active = true;
		} else {
			IOLog("MiniIOMobileFramebuffer: c2q_fhd120: VRR_120HS failed: %s\n", why);
		}
		flip_wr(i1 + FLIP_INTF_AUTOREFRESH, saved_ar | FLIP_AUTOREFRESH_ENABLE | 1u);
	}
	if (diag_rw) {
		c2q_fhd120_log_regs(dsi, "post_sw");
	}
	uint32_t f0 = flip_rd(i1 + FLIP_INTF_FRAME_COUNT);
	IOSleep(200);
	uint32_t df = flip_rd(i1 + FLIP_INTF_FRAME_COUNT) - f0;
	IOLog("MiniIOMobileFramebuffer: c2q_fhd120: SWITCHED 1080x2316 (vrr120=%u revd=%u dma=%u) df=%u/200ms ar=%08x "
	    "flush=%08x pre=%08x/%08x dsi_sts=%08x ack=%08x fifo=%08x to=%08x\n",
	    gC2qWqhdSaved.vrr120_active, revd, use_dma_long, df, flip_rd(i1 + FLIP_INTF_AUTOREFRESH),
	    flip_rd(ctl + FLIP_CTL_FLUSH), pre_sts, pre_fifo, c2q_dsi_rd(dsi, C2Q_DSI_STATUS),
	    c2q_dsi_rd(dsi, C2Q_DSI_ACK_ERR_STATUS), c2q_dsi_rd(dsi, C2Q_DSI_FIFO_STATUS),
	    c2q_dsi_rd(dsi, C2Q_DSI_TIMEOUT_STATUS));
	gC2qFhd120Active = true;
	if (gDpuScale != 0) {
		dpu_scale_init();
	}
	return true;
}

static void
c2q_fhd120_restore_wqhd(void)
{
	static const uint8_t p_9f_un[] = { 0x9f, 0xa5, 0xa5 };
	static const uint8_t p_9f_lk[] = { 0x9f, 0x5a, 0x5a };
	static const uint8_t wq0[] = { 0xf0, 0x5a, 0x5a };
	static const uint8_t wq1[] = { 0x2a, 0x00, 0x00, 0x05, 0x9f };
	static const uint8_t wq2[] = { 0x2b, 0x00, 0x00, 0x0c, 0x7f };
	static const uint8_t wq3[] = { 0xba, 0x01 };
	static const uint8_t wq4[] = { 0xf0, 0xa5, 0xa5 };
	static const struct { const uint8_t *p; uint32_t n; } wq[] = {
		{ wq0, sizeof(wq0) }, { wq1, sizeof(wq1) }, { wq2, sizeof(wq2) },
		{ wq3, sizeof(wq3) }, { wq4, sizeof(wq4) },
	};

	if (!gC2qFhd120Active || !gC2qWqhdSaved.saved || gC2qWqhdSaved.dsi == 0) {
		return;
	}
	vm_offset_t dsi = gC2qWqhdSaved.dsi;
	uint32_t i1 = FLIP_INTF(flip.intf ? flip.intf : 1u);
	uint32_t ctl = FLIP_CTL(flip.ctl);
	flip_wr(i1 + FLIP_INTF_AUTOREFRESH, gC2qWqhdSaved.ar & ~FLIP_AUTOREFRESH_ENABLE);
	for (unsigned i = 0; i < 40u && (c2q_dsi_rd(dsi, C2Q_DSI_STATUS) & 0x7u) != 0u; i++) {
		IOSleep(1);
	}
	if ((c2q_dsi_rd(dsi, C2Q_DSI_STATUS) & 0x7u) != 0u || c2q_dsi_rd(dsi, C2Q_DSI_TPG_CTRL) != 0u) {
		c2q_dsi_wr(dsi, C2Q_DSI_TPG_CTRL, 0u);
		c2q_dsi_wr(dsi, C2Q_DSI_TPG_FIFO_RESET, 1u);
		IODelay(5);
		c2q_dsi_wr(dsi, C2Q_DSI_TPG_FIFO_RESET, 0u);
		c2q_dsi_soft_reset(dsi);
		c2q_dsi_wr(dsi, C2Q_DSI_FIFO_STATUS, C2Q_DSI_FIFO_ERR_CLEAR);
	}
	IOSleep(10);
	/* Samsung HS_NM_VRR_FIRST: return to 60NS before WQHD multi-res + PPS. */
	if (gC2qWqhdSaved.vrr120_active) {
		(void)c2q_fhd120_send_vrr(dsi, false, gC2qWqhdSaved.panel_revd, false, false);
		IOSleep(20);
	}
	for (unsigned i = 0; i < sizeof(wq) / sizeof(wq[0]); i++) {
		(void)c2q_dsi_send_pkt(dsi, 0x29u, false, wq[i].p, wq[i].n, false);
	}
	uint8_t wpps[128];
	c2q_build_wqhd_pps(wpps);
	if (c2q_dsi_send_pkt(dsi, 0x29u, false, p_9f_un, sizeof(p_9f_un), false) == NULL) {
		(void)c2q_dsi_send_pkt(dsi, 0x0au, false, wpps, sizeof(wpps), (gFhd120 & 256u) != 0u);
		(void)c2q_dsi_send_pkt(dsi, 0x29u, false, p_9f_lk, sizeof(p_9f_lk), false);
	}
	c2q_dsi_update_cmd_geom(dsi, gC2qWqhdSaved.dsi_stream[1],
	    gC2qWqhdSaved.dsi_stream[2], gC2qWqhdSaved.dsi_comp[2]);
	flip_wr(i1 + 0x288u, gC2qWqhdSaved.intf_288);
	flip_wr(i1 + 0x294u, gC2qWqhdSaved.intf_294);
	for (unsigned p = 0; p < 2u; p++) {
		uint32_t b = FLIP_MDP + flipPipe[p].base;
		dpu_pipe_restore(p, &gC2qWqhdSaved.pipe[p]);
		flip_wr(b + C2Q_SSPP_SRC_IMG_SIZE, gC2qWqhdSaved.src_img_size[p]);
		flip_wr(FLIP_LM(p) + 4u, gC2qWqhdSaved.lm_out[p]);
	}
	for (unsigned d = 0; d < 2u; d++) {
		uint32_t db = FLIP_MDP + 0x80000u + 0x400u * d;
		for (unsigned r = 0; r < 10u; r++) {
			flip_wr(db + 0x08u + r * 4u, gC2qWqhdSaved.dsc[d][r]);
		}
	}
	uint32_t flush_mask = flip.flush | (1u << 6) | (1u << 7) | C2Q_CTL_FLUSH_DSC_IDX | C2Q_CTL_FLUSH_INTF_IDX;
	flip_wr(ctl + C2Q_CTL_DSC_FLUSH, 0x3u);
	flip_wr(ctl + C2Q_CTL_INTF_FLUSH, 1u << flip.intf);
	if (flip_rd(ctl + 0xe4u) != 0u) {
		flip_wr(ctl + C2Q_CTL_MERGE_3D_FLUSH, flip_rd(ctl + 0xe4u));
		flush_mask |= C2Q_CTL_FLUSH_M3D_IDX;
	}
	flip_wr(ctl + FLIP_CTL_FLUSH, flush_mask);
	flip_wr(i1 + FLIP_INTF_AUTOREFRESH, gC2qWqhdSaved.ar | FLIP_AUTOREFRESH_ENABLE);
	flip_wr(ctl + FLIP_CTL_START, 1u);
	for (unsigned i = 0; i < 50u && (flip_rd(ctl + FLIP_CTL_FLUSH) & flush_mask) != 0u; i++) {
		IOSleep(1);
	}
	gC2qFhd120Active = false;
	gC2qWqhdSaved.saved = false;
	gC2qWqhdSaved.vrr120_active = false;
	IOLog("MiniIOMobileFramebuffer: c2q_fhd120: restored wqhd60ns geometry\n");
}

static void
c2q_fhd120_apply_dims(uint32_t *panel_w, uint32_t *panel_h, uint32_t *row_bytes)
{
	if (gC2qFhd120Active && panel_w && panel_h && row_bytes) {
		*panel_w = C2Q_FHD_W;
		*panel_h = C2Q_FHD_H;
		*row_bytes = C2Q_FHD_STRIDE;
	}
}

static void
c2q_fhd120_probe(void)
{
	uint32_t ctl = FLIP_CTL(flip.ctl);
	uint32_t i1 = FLIP_INTF(flip.intf);
	uint32_t pclk0 = 0, mdp = 0, vsync = 0, byte0 = 0, esc0 = 0, ahb = 0, ng_ahb = 0;

	if ((gFhd120 & (1u | 16u | 32u | 64u | 1024u)) != 0 && flip.dispcc != 0) {
		pclk0 = *(volatile uint32_t *)(flip.dispcc + 0x2004u);
		mdp = *(volatile uint32_t *)(flip.dispcc + 0x200cu);
		vsync = *(volatile uint32_t *)(flip.dispcc + 0x2024u);
		byte0 = *(volatile uint32_t *)(flip.dispcc + 0x2028u);
		esc0 = *(volatile uint32_t *)(flip.dispcc + 0x2038u);
		ahb = *(volatile uint32_t *)(flip.dispcc + 0x2080u);
		ng_ahb = *(volatile uint32_t *)(flip.dispcc + 0x4004u);
		if ((gFhd120 & 1u) != 0) {
			IOLog("MiniIOMobileFramebuffer: c2q_fhd120: dispcc pclk0=%08x mdp=%08x vsync=%08x byte0=%08x esc0=%08x ahb=%08x ng=%08x\n",
			    pclk0, mdp, vsync, byte0, esc0, ahb, ng_ahb);
		}
	}
	if ((gFhd120 & 2u) != 0) {
		uint32_t f0 = flip_rd(i1 + FLIP_INTF_FRAME_COUNT);
		IOSleep(100);
		uint32_t df = flip_rd(i1 + FLIP_INTF_FRAME_COUNT) - f0;
		IOLog("MiniIOMobileFramebuffer: c2q_fhd120: ctl%u top=%08x flush=%08x e0..fc=%08x %08x %08x %08x %08x %08x %08x %08x\n",
		    flip.ctl, flip_rd(ctl + FLIP_CTL_TOP), flip_rd(ctl + FLIP_CTL_FLUSH),
		    flip_rd(ctl + 0xe0), flip_rd(ctl + 0xe4), flip_rd(ctl + 0xe8), flip_rd(ctl + 0xec),
		    flip_rd(ctl + 0xf0), flip_rd(ctl + 0xf4), flip_rd(ctl + 0xf8), flip_rd(ctl + 0xfc));
		IOLog("MiniIOMobileFramebuffer: c2q_fhd120: intf%u en=%08x cfg=%08x hs=%08x vp=%08x vpw=%08x vs=%08x ve=%08x "
		    "hctl=%08x ar=%08x te=%08x df=%u/100ms\n",
		    flip.intf, flip_rd(i1 + 0x000), flip_rd(i1 + 0x004), flip_rd(i1 + 0x008),
		    flip_rd(i1 + 0x00c), flip_rd(i1 + 0x014), flip_rd(i1 + 0x01c), flip_rd(i1 + 0x024),
		    flip_rd(i1 + 0x03c), flip_rd(i1 + FLIP_INTF_AUTOREFRESH), flip_rd(i1 + FLIP_INTF_TEAR_VSYNC), df);
	}
	if ((gFhd120 & 4u) != 0) {
		for (unsigned d = 0; d < 2u; d++) {
			uint32_t db = FLIP_MDP + 0x80000u + 0x400u * d;
			IOLog("MiniIOMobileFramebuffer: c2q_fhd120: dsc%u cm=%08x enc=%08x pic=%08x sl=%08x ch=%08x dly=%08x "
			    "si=%08x dec=%08x inc=%08x fl=%08x bpg=%08x off=%08x\n",
			    d, flip_rd(db + 0x00), flip_rd(db + 0x04), flip_rd(db + 0x08), flip_rd(db + 0x0c),
			    flip_rd(db + 0x10), flip_rd(db + 0x14), flip_rd(db + 0x18), flip_rd(db + 0x1c),
			    flip_rd(db + 0x20), flip_rd(db + 0x24), flip_rd(db + 0x28), flip_rd(db + 0x2c));
		}
	}
	if ((gFhd120 & 8u) != 0) {
		for (unsigned p = 0; p < 2u; p++) {
			uint32_t pb = FLIP_MDP + 0x70000u + 0x800u * p;
			IOLog("MiniIOMobileFramebuffer: c2q_fhd120: pp%u r0=%08x r4=%08x r8=%08x r10=%08x r1c=%08x r30=%08x\n",
			    p, flip_rd(pb + 0x00), flip_rd(pb + 0x04), flip_rd(pb + 0x08),
			    flip_rd(pb + 0x10), flip_rd(pb + 0x1c), flip_rd(pb + 0x30));
		}
	}
	if ((gFhd120 & (16u | 32u | 64u | 1024u)) == 0) {
		return;
	}
	if (flip.dispcc == 0 || ((ahb | esc0 | byte0 | pclk0) >> 31) != 0) {
		IOLog("MiniIOMobileFramebuffer: c2q_fhd120: DSI0 skipped (dispcc clocks halted)\n");
		return;
	}
	vm_offset_t dsi = ml_io_map(C2Q_DSI0_PHYS, C2Q_DSI0_SIZE);
	if (dsi == 0) {
		return;
	}
	if ((gFhd120 & 1024u) != 0) {
		volatile uint32_t *r = (volatile uint32_t *)dsi;
		uint32_t m3d = FLIP_MDP + 0x83000u;
		uint32_t dsc0 = FLIP_MDP + 0x80000u;
		IOLog("MiniIOMobileFramebuffer: c2q_fhd120: DSI0 50..64=%08x %08x %08x %08x %08x %08x b0..c0=%08x %08x %08x %08x %08x\n",
		    r[0x050 / 4], r[0x054 / 4], r[0x058 / 4], r[0x05c / 4], r[0x060 / 4], r[0x064 / 4],
		    r[0x0b0 / 4], r[0x0b4 / 4], r[0x0b8 / 4], r[0x0bc / 4], r[0x0c0 / 4]);
		IOLog("MiniIOMobileFramebuffer: c2q_fhd120: DSI0 2a0..2bc=%08x %08x %08x %08x %08x %08x %08x %08x\n",
		    r[0x2a0 / 4], r[0x2a4 / 4], r[0x2a8 / 4], r[0x2ac / 4],
		    r[0x2b0 / 4], r[0x2b4 / 4], r[0x2b8 / 4], r[0x2bc / 4]);
		IOLog("MiniIOMobileFramebuffer: c2q_fhd120: m3d=%08x %08x %08x dsc0_30..48=%08x %08x %08x %08x %08x %08x %08x\n",
		    flip_rd(m3d + 0x00), flip_rd(m3d + 0x04), flip_rd(m3d + 0x08),
		    flip_rd(dsc0 + 0x30), flip_rd(dsc0 + 0x34), flip_rd(dsc0 + 0x38), flip_rd(dsc0 + 0x3c),
		    flip_rd(dsc0 + 0x40), flip_rd(dsc0 + 0x44), flip_rd(dsc0 + 0x48));
		IOLog("MiniIOMobileFramebuffer: c2q_fhd120: intf%u_280..29c=%08x %08x %08x %08x %08x %08x %08x %08x\n",
		    flip.intf, flip_rd(i1 + 0x280), flip_rd(i1 + 0x284), flip_rd(i1 + 0x288), flip_rd(i1 + 0x28c),
		    flip_rd(i1 + 0x290), flip_rd(i1 + 0x294), flip_rd(i1 + 0x298), flip_rd(i1 + 0x29c));
	}
	if ((gFhd120 & 16u) != 0) {
		volatile uint32_t *r = (volatile uint32_t *)dsi;
		IOLog("MiniIOMobileFramebuffer: c2q_fhd120: DSI0 ver=%08x ctrl=%08x sts=%08x fifo=%08x dma=%08x "
		    "off=%08x len=%08x ack=%08x trig=%08x int=%08x clk=%08x tpg=%08x\n",
		    r[0x000 / 4], r[0x004 / 4], r[0x008 / 4], r[0x00c / 4], r[0x03c / 4],
		    r[0x048 / 4], r[0x04c / 4], r[0x068 / 4], r[0x084 / 4], r[0x110 / 4],
		    r[0x118 / 4], r[0x15c / 4]);
	}
	if ((gFhd120 & 32u) != 0) {
		(void)c2q_dsi_read_probe(dsi);
	}
	if ((gFhd120 & 64u) != 0) {
		if ((c2q_dsi_rd(dsi, C2Q_DSI_HW_VERSION) >> 16) != 0x2004u) {
			IOLog("MiniIOMobileFramebuffer: c2q_fhd120: unexpected DSI0 version %08x\n",
			    c2q_dsi_rd(dsi, C2Q_DSI_HW_VERSION));
			return;
		}
		(void)c2q_fhd120_switch(dsi, (gFhd120 & 128u) != 0, (gFhd120 & 256u) != 0);
	}
}
