/*
 * SM-N9860 (c2q / SM8250-AB) Broadcom BCM4375 Bluetooth probe skeleton (boot-arg c2q_bt=1, default 0).
 *
 * Verified live.dtb topology:
 *   - UART: qup_uart@998000 (qupv3_0 SE6, FIFO mode, SPI 607, gpio16..19 qup6)
 *   - Control GPIOs: bt-reset=GPIO76, bt-wake=GPIO124, bt-host-wake=GPIO142
 *   - Integrates with annibale_bt_ios.c (/dev/uart.bluetooth + Skywalk nexus) once .hcd fw is available.
 *
 * Firmware files required from One UI 9 (/vendor/firmware/): BCM4375*.hcd.
 */
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <pexpert/pexpert.h>
#include <sys/annibale_input.h>
#include <sys/systm.h>

extern vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
extern void annibale_bt_ios_early(void);
extern void annibale_bt_ios_ended(void);

#define C2Q_BT_UART_PHYS        0x00998000UL
#define C2Q_BT_UART_SIZE        0x4000UL
#define C2Q_GENI_FW_REVISION_RO 0x068u
#define C2Q_TLMM_PHYS           0x0f100000UL
#define C2Q_TLMM_SIZE           0x00100000UL
#define C2Q_BT_RST_GPIO         76u
#define C2Q_BT_WAKE_GPIO        124u
#define C2Q_BT_HOST_WAKE_GPIO   142u

static inline uint32_t
c2q_bt_rd32(vm_offset_t base, uint32_t off)
{
	return *(volatile uint32_t *)(base + off);
}

void
c2q_bt_init(void)
{
	uint32_t enable = 0;

	PE_parse_boot_argn("c2q_bt", &enable, sizeof(enable));
	if (enable == 0) {
		return;
	}
	vm_offset_t tlmm = ml_io_map(C2Q_TLMM_PHYS, C2Q_TLMM_SIZE);
	if (tlmm == 0) {
		printf("c2q_bt: TLMM map failed\n");
		return;
	}
	uint32_t rst = c2q_bt_rd32(tlmm, 0x1000u * C2Q_BT_RST_GPIO);
	uint32_t wake = c2q_bt_rd32(tlmm, 0x1000u * C2Q_BT_WAKE_GPIO);
	uint32_t hwake = c2q_bt_rd32(tlmm, 0x1000u * C2Q_BT_HOST_WAKE_GPIO);
	uint32_t rev = 0;
	if (enable >= 2) {
		vm_offset_t uart = ml_io_map(C2Q_BT_UART_PHYS, C2Q_BT_UART_SIZE);
		if (uart != 0) {
			rev = c2q_bt_rd32(uart, C2Q_GENI_FW_REVISION_RO);
		}
	}
	printf("c2q_bt: BCM4375 probe se6=%#x fw_rev=%#x rst76=%#x wake124=%#x hwake142=%#x (awaiting .hcd fw)\n",
	    (uint32_t)C2Q_BT_UART_PHYS, rev, rst, wake, hwake);
	if (enable >= 3) {
		/* Register BT character/Skywalk endpoints and end immediately with ENXIO (no fw yet). */
		annibale_bt_ios_early();
		annibale_bt_ios_ended();
	}
}
