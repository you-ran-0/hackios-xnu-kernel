/*
 * SM-N9860 (c2q / SM8250-AB) Broadcom BCM4375 Wi-Fi (14e4:4475) bring-up (boot-arg c2q_wifi=0..3).
 *
 *   c2q_wifi=1: read-only TLMM (WEST/SOUTH/NORTH tiles) probe
 *   c2q_wifi=2: bring up SM8250 PCIe0 RC + 99-entry Note20U PHY + LTSSM + enumerate 14e4:4475 + BAR0
 *   c2q_wifi=3: also configure APPS SMMU CB (SID 0x1c01 mask 0) + MSI doorbell mapping (SPI 768..799)
 *
 * Next milestone: Broadcom PCIe FullMAC (bcmdhd msgbuf/DHD fw loader + rings + scan/join) hooked
 * into annibale_net_attach() + annibale_sta_attach().
 */
#include <kern/clock.h>
#include <kern/thread.h>
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <pexpert/pexpert.h>
#include <sys/annibale_input.h>
#include <sys/systm.h>

#include "c2q_wifi_pcie.inc"
#include "c2q_wifi_bcmdhd.inc"

extern kern_return_t thread_terminate(thread_t thread);

static void
c2q_wifi_worker(void *arg, wait_result_t wr __unused)
{
	uint32_t enable = (uint32_t)(uintptr_t)arg;

	if (c2q_w_pcie_bringup() && enable >= 3u) {
		if (c2q_w_smmu_probe() && enable >= 4u) {
			(void)c2q_w_bcmdhd_phase2a();
		}
	}
	thread_terminate(current_thread());
}

void
c2q_wifi_init(void)
{
	uint32_t enable = 0;
	thread_t th;

	PE_parse_boot_argn("c2q_wifi", &enable, sizeof(enable));
	if (enable == 0) {
		return;
	}
	g_c2q_wifi.west = ml_io_map(C2Q_W_TLMM_WEST, C2Q_W_TLMM_SIZE);
	g_c2q_wifi.south = ml_io_map(C2Q_W_TLMM_SOUTH, C2Q_W_TLMM_SIZE);
	g_c2q_wifi.north = ml_io_map(C2Q_W_TLMM_NORTH, C2Q_W_TLMM_SIZE);
	if (!g_c2q_wifi.west || !g_c2q_wifi.south || !g_c2q_wifi.north) {
		printf("c2q_wifi: TLMM map failed\n");
		return;
	}
	uint32_t reg_on = c2q_w_rd(g_c2q_wifi.south + 0x1000u * C2Q_WL_REG_ON_GPIO);
	uint32_t hwake = c2q_w_rd(g_c2q_wifi.west + 0x1000u * C2Q_WL_HOST_WAKE_GPIO);
	uint32_t perst = c2q_w_rd(g_c2q_wifi.north + 0x1000u * C2Q_PCIE0_PERST_GPIO);
	uint32_t clkreq = c2q_w_rd(g_c2q_wifi.north + 0x1000u * C2Q_PCIE0_CLKREQ_GPIO);
	printf("c2q_wifi: BCM4375 probe pcie0=%#x wl90=%#x hw143=%#x perst79=%#x clkreq80=%#x\n",
	    (uint32_t)C2Q_PCIE0_PARF_PHYS, reg_on, hwake, perst, clkreq);
	if (enable < 2u) {
		return;
	}
	if (kernel_thread_start(c2q_wifi_worker, (void *)(uintptr_t)enable, &th) == KERN_SUCCESS) {
		thread_set_thread_name(th, "c2q-wifi-pcie");
		thread_deallocate(th);
	}
}
