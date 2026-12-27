/*
 * SM-N9860 (c2q / SM8250-AB) Broadcom BCM4375 Wi-Fi (14e4:4475) probe skeleton (boot-arg c2q_wifi=1, default 0).
 *
 * Verified live.dtb topology:
 *   - PCIe0 RC0: parf=0x01c00000, phy=0x01c06000, dm_core=0x60000000, MSI=0x17a10040 (SPI 768..799)
 *   - SMMU TBU: 0x151a1000 (sid-base 0x1c00, iova 0xa0000000 + 0x10000000)
 *   - Control GPIOs: wl_reg_on=GPIO90, wl_host_wake=GPIO143, perst=GPIO79, clkreq=GPIO80
 *   - Integrates with annibale_net_attach() + annibale_sta_attach() once PCIe0 link + bcmdhd fw are up.
 *
 * Firmware files required from One UI 9 (/vendor/etc/wifi/): bcmdhd_sta.bin*, clm*.blob, nvram*.txt*.
 */
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <pexpert/pexpert.h>
#include <sys/annibale_input.h>
#include <sys/systm.h>

extern vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);

#define C2Q_PCIE0_PARF_PHYS     0x01c00000UL
#define C2Q_PCIE0_PARF_SIZE     0x3000UL
#define C2Q_TLMM_PHYS           0x0f100000UL
#define C2Q_TLMM_SIZE           0x00100000UL
#define C2Q_WL_REG_ON_GPIO      90u
#define C2Q_WL_HOST_WAKE_GPIO   143u
#define C2Q_PCIE0_PERST_GPIO    79u
#define C2Q_PCIE0_CLKREQ_GPIO   80u

static inline uint32_t
c2q_wifi_rd32(vm_offset_t base, uint32_t off)
{
	return *(volatile uint32_t *)(base + off);
}

void
c2q_wifi_init(void)
{
	uint32_t enable = 0;

	PE_parse_boot_argn("c2q_wifi", &enable, sizeof(enable));
	if (enable == 0) {
		return;
	}
	vm_offset_t tlmm = ml_io_map(C2Q_TLMM_PHYS, C2Q_TLMM_SIZE);
	if (tlmm == 0) {
		printf("c2q_wifi: TLMM map failed\n");
		return;
	}
	/* Read-only GPIO state probe; PARF/DBI reads require PCIe0 GDSC + GCC clocks first. */
	uint32_t reg_on = c2q_wifi_rd32(tlmm, 0x1000u * C2Q_WL_REG_ON_GPIO);
	uint32_t hwake = c2q_wifi_rd32(tlmm, 0x1000u * C2Q_WL_HOST_WAKE_GPIO);
	uint32_t perst = c2q_wifi_rd32(tlmm, 0x1000u * C2Q_PCIE0_PERST_GPIO);
	uint32_t clkreq = c2q_wifi_rd32(tlmm, 0x1000u * C2Q_PCIE0_CLKREQ_GPIO);
	printf("c2q_wifi: BCM4375 probe pcie0=%#x wl90=%#x hw143=%#x perst79=%#x clkreq80=%#x (awaiting bcmdhd fw)\n",
	    (uint32_t)C2Q_PCIE0_PARF_PHYS, reg_on, hwake, perst, clkreq);
}
