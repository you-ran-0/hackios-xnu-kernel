/*
 * SM-N9860 (c2q / SM8250-AB) audio hardware probe skeleton (boot-arg c2q_audio=1, default 0).
 *
 * Verified live.dtb topology:
 *   - Smart amps: dual cirrus,cs35l41 (35a40 Rev A0) on i2c@a8c000 (qupv3_1 SE11, gpio60/61)
 *       0x40 (bot, RST GPIO69), 0x41 (rcv, RST GPIO75), shared IRQ GPIO84
 *   - ADSP PIL: lpass@17300000, pil_adsp_region 0x8a700000 + 0x2c00000 (44 MiB), no adsp_dtb
 *   - Legacy APR (apr_audio_svc) with pri_tdm (gpio138..141)
 *
 * Firmware files required from One UI 9 (/vendor) before enabling playback sink:
 *   adsp.mdt + adsp.b00..bXX, cs35l41/cs35l40 *.wmfw/*.bin, mixer_paths*.xml.
 */
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <pexpert/pexpert.h>
#include <sys/annibale_audio.h>
#include <sys/annibale_input.h>
#include <sys/systm.h>

extern vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);

#define C2Q_QUP1_SE11_I2C_PHYS  0x00a8c000UL
#define C2Q_QUP1_SE11_I2C_SIZE  0x4000UL
#define C2Q_GENI_FW_REVISION_RO 0x068u
#define C2Q_TLMM_SOUTH_PHYS     0x0f500000UL
#define C2Q_TLMM_NORTH_PHYS     0x0f900000UL
#define C2Q_TLMM_SIZE           0x00100000UL
#define C2Q_AMP_RST_BOT_GPIO    69u
#define C2Q_AMP_RST_RCV_GPIO    75u
#define C2Q_AMP_IRQ_GPIO        84u

static inline uint32_t
c2q_rd32(vm_offset_t base, uint32_t off)
{
	return *(volatile uint32_t *)(base + off);
}

void
c2q_audio_init(void)
{
	uint32_t enable = 0;

	PE_parse_boot_argn("c2q_audio", &enable, sizeof(enable));
	if (enable == 0) {
		return;
	}
	vm_offset_t south = ml_io_map(C2Q_TLMM_SOUTH_PHYS, C2Q_TLMM_SIZE);
	vm_offset_t north = ml_io_map(C2Q_TLMM_NORTH_PHYS, C2Q_TLMM_SIZE);
	if (south == 0 || north == 0) {
		printf("c2q_audio: TLMM map failed\n");
		return;
	}
	uint32_t rst_bot = c2q_rd32(south, 0x1000u * C2Q_AMP_RST_BOT_GPIO);
	uint32_t rst_rcv = c2q_rd32(south, 0x1000u * C2Q_AMP_RST_RCV_GPIO);
	uint32_t irq_cfg = c2q_rd32(north, 0x1000u * C2Q_AMP_IRQ_GPIO);
	uint32_t rev = 0;
	if (enable >= 2) {
		vm_offset_t i2c = ml_io_map(C2Q_QUP1_SE11_I2C_PHYS, C2Q_QUP1_SE11_I2C_SIZE);
		if (i2c != 0) {
			rev = c2q_rd32(i2c, C2Q_GENI_FW_REVISION_RO);
		}
	}
	printf("c2q_audio: probe se11_i2c=%#x fw_rev=%#x rst69=%#x rst75=%#x irq84=%#x (awaiting adsp/cs35l41 fw)\n",
	    (uint32_t)C2Q_QUP1_SE11_I2C_PHYS, rev, rst_bot, rst_rcv, irq_cfg);
}
