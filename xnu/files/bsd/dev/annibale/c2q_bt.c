/*
 * SM-N9860 (c2q / SM8250-AB) Broadcom BCM4375 Bluetooth bring-up (boot-arg c2q_bt=0..3).
 *
 *   c2q_bt=1: read-only TLMM (WEST/SOUTH/NORTH tiles) + safe SE6 clock/fw_rev probe
 *   c2q_bt=2: enable SE6 clocks, pulse GPIO76 bt-reset, UART 115200 16x, HCI_Reset + Read_Local_Version
 *   c2q_bt=3: load fw/bcm4375B1_*.hcd (c2q_bt_fw=murata|semco|semco_sem, default semco),
 *             optional 3 Mbaud (c2q_bt_baud=3000000), serve /dev/uart.bluetooth + Skywalk for bluetoothd
 */
#include <kern/thread.h>
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <pexpert/pexpert.h>
#include <sys/annibale_input.h>
#include <sys/systm.h>

#include "annibale_bt_private.h"
#include "c2q_bt_uart.inc"

extern kern_return_t thread_terminate(thread_t thread);

static void
c2q_bt_worker(void *arg, wait_result_t wr __unused)
{
	uint32_t enable = (uint32_t)(uintptr_t)arg;
	uint32_t step_cap = 9u;
	(void)PE_parse_boot_argn("c2q_bt_step", &step_cap, sizeof(step_cap));

	c2q_bt_mark("[B1]");
	if (enable >= 3u) {
		annibale_bt_ios_set_uart_ops(&c2q_bt_uart_ops);
		annibale_bt_ios_early();
	}
	if (step_cap < 2u || !c2q_bt_clocks_enable()) {
		if (enable >= 3u) {
			annibale_bt_ios_ended();
		}
		thread_terminate(current_thread());
		return;
	}
	if (step_cap < 4u) {
		printf("c2q_bt: stopped at step_cap=%u after clocks_enable\n", step_cap);
		thread_terminate(current_thread());
		return;
	}
	c2q_bt_mark("[B4]");
	uint32_t rev = c2q_bt_rd(g_c2q_bt.se, C2Q_GENI_FW_REV_RO);
	uint32_t proto = (rev >> 8) & 0xffu;
	uint32_t if_dis = c2q_bt_rd(g_c2q_bt.se, C2Q_GENI_IF_DISABLE_RO);
	printf("c2q_bt: SE6 fw_rev=%#x proto=%u if_dis=%#x\n", rev, proto, if_dis);
	if (proto != 2u || (if_dis & 1u) != 0u) {
		printf("c2q_bt: SE6 is not FIFO UART\n");
		if (enable >= 3u) {
			annibale_bt_ios_ended();
		}
		thread_terminate(current_thread());
		return;
	}
	if (step_cap < 5u) {
		printf("c2q_bt: stopped at step_cap=%u after fw_rev\n", step_cap);
		thread_terminate(current_thread());
		return;
	}
	c2q_bt_mark("[B5]");
	/* Configure qup6 UART pins (GPIO16..19 NORTH) and pulse BCM4375 reset (GPIO76) + wake (GPIO124). */
	c2q_bt_gpio_cfg(g_c2q_bt.north, C2Q_BT_PIN_CTS, C2Q_BT_FUNC_QUP6, 1u, 2u, false, false);
	c2q_bt_gpio_cfg(g_c2q_bt.north, C2Q_BT_PIN_RFR, C2Q_BT_FUNC_QUP6, 0u, 2u, true, false);
	c2q_bt_gpio_cfg(g_c2q_bt.north, C2Q_BT_PIN_TX,  C2Q_BT_FUNC_QUP6, 0u, 2u, true, true);
	c2q_bt_gpio_cfg(g_c2q_bt.north, C2Q_BT_PIN_RX,  C2Q_BT_FUNC_QUP6, 3u, 2u, false, false);
	c2q_bt_gpio_cfg(g_c2q_bt.north, C2Q_BT_WAKE_GPIO, 0u, 0u, 2u, true, true);
	c2q_bt_gpio_cfg(g_c2q_bt.south, C2Q_BT_RST_GPIO,  0u, 0u, 2u, true, false);
	IOSleep(50);
	c2q_bt_gpio_cfg(g_c2q_bt.south, C2Q_BT_RST_GPIO,  0u, 0u, 2u, true, true);
	IOSleep(250);
	if (step_cap < 6u) {
		printf("c2q_bt: stopped at step_cap=%u after GPIO reset\n", step_cap);
		thread_terminate(current_thread());
		return;
	}
	c2q_bt_mark("[B6]");

	uint32_t cts = 0u;
	(void)PE_parse_boot_argn("c2q_bt_cts", &cts, sizeof(cts));
	if (!c2q_bt_uart_hw_init(cts != 0u)) {
		printf("c2q_bt: SE6 UART init failed\n");
		if (enable >= 3u) {
			annibale_bt_ios_ended();
		}
		thread_terminate(current_thread());
		return;
	}
	static const uint8_t cmd_reset[3] = { 0x03u, 0x0cu, 0x00u };
	static const uint8_t cmd_ver[3] = { 0x01u, 0x10u, 0x00u };
	static const uint8_t cmd_bda[3] = { 0x09u, 0x10u, 0x00u };
	uint8_t ev[32];
	uint32_t ev_len = 0u;
	bool rst_ok = false;
	for (unsigned attempt = 0u; attempt < 5u; attempt++) {
		if (c2q_bt_hci_cmd(cmd_reset, sizeof(cmd_reset), ev, sizeof(ev), &ev_len, 600u)) {
			rst_ok = true;
			break;
		}
		IOSleep(100);
	}
	if (!rst_ok) {
		c2q_bt_hci_diag("HCI_Reset");
		printf("c2q_bt: HCI_Reset did not answer at 115200 (cts=%u)\n", cts);
		if (enable >= 3u) {
			annibale_bt_ios_ended();
		}
		thread_terminate(current_thread());
		return;
	}
	if (c2q_bt_hci_cmd(cmd_ver, sizeof(cmd_ver), ev, sizeof(ev), &ev_len, 500u) && ev_len >= 15u) {
		uint16_t mfg = (uint16_t)(ev[11] | ((uint16_t)ev[12] << 8));
		uint16_t sub = (uint16_t)(ev[13] | ((uint16_t)ev[14] << 8));
		printf("c2q_bt: HCI OK hci_ver=%u mfg=%#x sub=%#x\n", ev[7], mfg, sub);
	}
	if (enable < 3u) {
		thread_terminate(current_thread());
		return;
	}
	uint32_t want_baud = 3000000u;
	(void)PE_parse_boot_argn("c2q_bt_baud", &want_baud, sizeof(want_baud));
	if (want_baud != 115200u && want_baud != 3000000u) {
		want_baud = 115200u;
	}
	if (want_baud == 3000000u) {
		uint8_t cmd_baud[9] = { 0x18u, 0xfcu, 0x06u, 0x00u, 0x00u,
			(uint8_t)(want_baud), (uint8_t)(want_baud >> 8),
			(uint8_t)(want_baud >> 16), (uint8_t)(want_baud >> 24) };
		if (c2q_bt_hci_cmd(cmd_baud, sizeof(cmd_baud), ev, sizeof(ev), &ev_len, 500u)) {
			c2q_bt_flow_control(false);
			IOSleep(5);
			bool ok = c2q_bt_set_baud(want_baud);
			c2q_bt_flow_control(true);
			IOSleep(5);
			printf("c2q_bt: pre-HCD switch to %u baud: %s\n", want_baud, ok ? "OK" : "FAIL");
		}
	}
	char fw_sel[32] = "semco";
	(void)PE_parse_boot_arg_str("c2q_bt_fw", fw_sel, sizeof(fw_sel));
	const char *fw_file = "bcm4375B1_semco.hcd";
	if (strcmp(fw_sel, "murata") == 0) {
		fw_file = "bcm4375B1_murata.hcd";
	} else if (strcmp(fw_sel, "semco_sem") == 0) {
		fw_file = "bcm4375B1_semco_sem.hcd";
	}
	uint64_t hcd_t0 = mach_absolute_time(), hcd_ns = 0;
	if (!c2q_bt_load_hcd(fw_file)) {
		c2q_bt_hci_diag("HCD");
		annibale_bt_ios_ended();
		thread_terminate(current_thread());
		return;
	}
	absolutetime_to_nanoseconds(mach_absolute_time() - hcd_t0, &hcd_ns);
	uint32_t post_hcd_drop = c2q_bt_drain_rx();
	printf("c2q_bt: HCD elapsed %llu ms at %u baud (drained %u B)\n",
	    (unsigned long long)(hcd_ns / 1000000ULL), c2q_bt_get_baud(), post_hcd_drop);
	if (!c2q_bt_hci_cmd(cmd_reset, sizeof(cmd_reset), ev, sizeof(ev), &ev_len, 1000u)) {
		c2q_bt_hci_diag(c2q_bt_get_baud() == 3000000u ? "post-HCD HCI_Reset@3M" : "post-HCD HCI_Reset@115k");
		/* Some BCM4375 builds revert UART baud to 115200 after Launch_RAM; re-sync cleanly. */
		if (c2q_bt_get_baud() != 115200u) {
			c2q_bt_flow_control(false);
			IOSleep(5);
			(void)c2q_bt_drain_rx();
			bool ok115 = c2q_bt_set_baud(115200u);
			c2q_bt_flow_control(true);
			IOSleep(10);
			printf("c2q_bt: fallback UART to 115200 baud: %s\n", ok115 ? "OK" : "FAIL");
		}
		if (!c2q_bt_hci_cmd(cmd_reset, sizeof(cmd_reset), ev, sizeof(ev), &ev_len, 1000u)) {
			c2q_bt_hci_diag("post-HCD HCI_Reset");
			printf("c2q_bt: post-patch HCI_Reset failed\n");
			annibale_bt_ios_ended();
			thread_terminate(current_thread());
			return;
		}
		if (want_baud == 3000000u) {
			uint8_t cmd_baud[9] = { 0x18u, 0xfcu, 0x06u, 0x00u, 0x00u,
				(uint8_t)(want_baud), (uint8_t)(want_baud >> 8),
				(uint8_t)(want_baud >> 16), (uint8_t)(want_baud >> 24) };
			if (c2q_bt_hci_cmd(cmd_baud, sizeof(cmd_baud), ev, sizeof(ev), &ev_len, 500u)) {
				c2q_bt_flow_control(false);
				IOSleep(5);
				(void)c2q_bt_drain_rx();
				bool ok = c2q_bt_set_baud(want_baud);
				c2q_bt_flow_control(true);
				IOSleep(5);
				printf("c2q_bt: post-HCD switch to %u baud: %s\n", want_baud, ok ? "OK" : "FAIL");
				if (!ok) {
					c2q_bt_flow_control(false);
					(void)c2q_bt_set_baud(115200u);
					c2q_bt_flow_control(true);
					IOSleep(5);
				}
			} else {
				printf("c2q_bt: post-HCD 0xfc18 rejected; staying at 115200 baud\n");
			}
		}
	}
	uint8_t bd_addr[6] = { 0 };
	if (c2q_bt_hci_cmd(cmd_bda, sizeof(cmd_bda), ev, sizeof(ev), &ev_len, 500u) && ev_len >= 13u) {
		/* HCI returns BD_ADDR LSB-first; store MSB-first for AnnibaleBTSetAddress(). */
		for (unsigned i = 0; i < 6u; i++) {
			bd_addr[i] = ev[12u - i];
		}
		printf("c2q_bt: BD_ADDR %02x:%02x:%02x:%02x:%02x:%02x\n",
		    bd_addr[0], bd_addr[1], bd_addr[2], bd_addr[3], bd_addr[4], bd_addr[5]);
	}
	g_c2q_bt.ready = true;
	annibale_bt_ios_serve(bd_addr);
	thread_terminate(current_thread());
}

void
c2q_bt_init(void)
{
	uint32_t enable = 0;
	thread_t th;

	PE_parse_boot_argn("c2q_bt", &enable, sizeof(enable));
	if (enable == 0) {
		return;
	}
	g_c2q_bt.gcc0 = ml_io_map(C2Q_GCC_PHYS, 0x1000UL);
	g_c2q_bt.gcc17 = ml_io_map(C2Q_GCC_PHYS + 0x17000UL, 0x1000UL);
	g_c2q_bt.gcc52 = ml_io_map(C2Q_GCC_PHYS + 0x52000UL, 0x1000UL);
	g_c2q_bt.west = ml_io_map(C2Q_TLMM_WEST_PHYS, C2Q_TLMM_SIZE);
	g_c2q_bt.south = ml_io_map(C2Q_TLMM_SOUTH_PHYS, C2Q_TLMM_SIZE);
	g_c2q_bt.north = ml_io_map(C2Q_TLMM_NORTH_PHYS, C2Q_TLMM_SIZE);
	g_c2q_bt.se = ml_io_map(C2Q_BT_UART_PHYS, C2Q_BT_UART_SIZE);
	if (!g_c2q_bt.gcc0 || !g_c2q_bt.gcc17 || !g_c2q_bt.gcc52 ||
	    !g_c2q_bt.west || !g_c2q_bt.south || !g_c2q_bt.north || !g_c2q_bt.se) {
		printf("c2q_bt: MMIO map failed\n");
		return;
	}
	uint32_t rst = c2q_bt_rd(g_c2q_bt.south, 0x1000u * C2Q_BT_RST_GPIO);
	uint32_t wake = c2q_bt_rd(g_c2q_bt.north, 0x1000u * C2Q_BT_WAKE_GPIO);
	uint32_t hwake = c2q_bt_rd(g_c2q_bt.west, 0x1000u * C2Q_BT_HOST_WAKE_GPIO);
	bool clks = c2q_bt_clocks_running();
	uint32_t rev = clks ? c2q_bt_rd(g_c2q_bt.se, C2Q_GENI_FW_REV_RO) : 0u;
	printf("c2q_bt: BCM4375 probe se6=%#x clks=%u fw_rev=%#x rst76=%#x wake124=%#x hwake142=%#x\n",
	    (uint32_t)C2Q_BT_UART_PHYS, clks ? 1u : 0u, rev, rst, wake, hwake);
	if (enable < 2u) {
		return;
	}
	if (kernel_thread_start(c2q_bt_worker, (void *)(uintptr_t)enable, &th) == KERN_SUCCESS) {
		thread_set_thread_name(th, "c2q-bt-init");
		thread_deallocate(th);
	}
}
