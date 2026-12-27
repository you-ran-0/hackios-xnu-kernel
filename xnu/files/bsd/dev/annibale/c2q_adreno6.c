/*
 * Adreno 650 (SM8250-AB / kona, c2q) staged bring-up coordinator.
 *
 * Activated ONLY when annibale_platform_is_c2q() and boot-arg adreno6=N (N=1..7):
 *   1: strictly read-only hardware & CMD DB survey (gfx.lvl, cx.lvl, mx.lvl, ebi.lvl, BCMs)
 *   2: enable GCC GPU branches + GPUCC CX GDSC & clocks; inspect SMMUv500/GMU/RSCC IDs
 *   3: configure SMMUv500 CB2 (GMU SID 5) and CB0 (GPU SID 0) 39-bit Stage-1 page tables
 *   4: load fw/a650_gmu.bin, wake RSCC, boot GMU CM3, start HFI v2 (PERF/BW/CORE_FW_START/START)
 *   5: OOB_GPU_SET (GX on), HWCG/UBWC/CP_PROTECT, load fw/a650_sqe.fw, CP_ME_INIT, ZAP PAS 13
 *   6: submit RB0 NOP + PKT4 + CP_MEM_WRITE + CACHE_FLUSH_TS self-test & verify zero SMMU faults
 *   7: raise GPU clock vote and register AnnibaleGPU service backed by c2q_adreno6_gpu.c
 */
#include "c2q_adreno6_private.h"
#include <kern/thread.h>
#include <pexpert/pexpert.h>
#include <sys/annibale_input.h>

extern kern_return_t thread_terminate(thread_t thread);

struct c2q_cmd_db_slave {
	uint16_t id, header_offset, data_offset, count, version, reserved[3];
};

struct c2q_cmd_db_header {
	uint32_t version;
	uint8_t magic[4];
	struct c2q_cmd_db_slave slave[8];
	uint32_t checksum, reserved;
	uint8_t data[];
};

struct c2q_cmd_db_entry {
	char id[8];
	uint32_t priority[2];
	uint32_t address;
	uint16_t length, offset;
};

struct c2q_bcm_db {
	uint32_t unit;
	uint16_t width;
	uint8_t vcd;
	uint8_t reserved;
};

static struct c2q_a650_ctx g_ctx;

void
c2q_gpu_say(const char *format, ...)
{
	char line[360];
	va_list list;

	va_start(list, format);
	vsnprintf(line, sizeof(line), format, list);
	va_end(list);
	if (disable_serial_output || disable_kprintf_output) {
		loader_log_line(line);
	} else {
		printf("%s", line);
	}
}

static void
c2q_probe_cmd_db(struct c2q_a650_ctx *c)
{
	const struct c2q_cmd_db_header *db =
	    (const struct c2q_cmd_db_header *)ml_io_map_wcomb(C2Q_CMD_DB_PHYS, C2Q_CMD_DB_SIZE);

	if (db == NULL) {
		c2q_gpu_say("c2q_adreno6: cannot map cmd_db %#lx\n", C2Q_CMD_DB_PHYS);
		return;
	}
	if (db->magic[0] != 0xdb || db->magic[1] != 0x30 ||
	    db->magic[2] != 0x03 || db->magic[3] != 0x0c) {
		c2q_gpu_say("c2q_adreno6: cmd_db@%#lx bad magic %02x %02x %02x %02x\n",
		    C2Q_CMD_DB_PHYS, db->magic[0], db->magic[1], db->magic[2], db->magic[3]);
		return;
	}
	c2q_gpu_say("c2q_adreno6: cmd_db@%#lx OK version=%#x\n", C2Q_CMD_DB_PHYS, db->version);

	static const char *const wanted_lvls[] = { "gfx.lvl", "cx.lvl", "mx.lvl", "gmxc.lvl", "ebi.lvl" };
	static const char *const wanted_bcms[] = { "SH0", "MC0", "ACV", "MM0", "CN0" };

	for (unsigned s = 0; s < 8u; s++) {
		const struct c2q_cmd_db_slave *sl = &db->slave[s];
		if (sl->id == 0u || sl->count == 0u || sl->count > 512u) {
			continue;
		}
		if ((uint32_t)sl->header_offset + (uint32_t)sl->count * sizeof(struct c2q_cmd_db_entry) >
		    C2Q_CMD_DB_SIZE - 0x100u) {
			continue;
		}
		const struct c2q_cmd_db_entry *ents =
		    (const struct c2q_cmd_db_entry *)(db->data + sl->header_offset);
		for (unsigned i = 0; i < sl->count; i++) {
			char name[9] = { 0 };
			memcpy(name, ents[i].id, 8);
			const uint8_t *at = db->data + sl->data_offset + ents[i].offset;

			for (unsigned w = 0; w < sizeof(wanted_lvls) / sizeof(wanted_lvls[0]); w++) {
				if (strcmp(name, wanted_lvls[w]) != 0) {
					continue;
				}
				char buf[220];
				int pos = 0;
				unsigned cnt = ents[i].length / 2u;
				if ((uint32_t)sl->data_offset + ents[i].offset + ents[i].length > C2Q_CMD_DB_SIZE - 0x100u) {
					cnt = 0;
				}
				buf[0] = '\0';
				unsigned kept = 0;
				for (unsigned l = 0; l < cnt && l < C2Q_MAX_LEVELS && pos < (int)sizeof(buf) - 10; l++) {
					uint16_t lv = (uint16_t)(at[2u * l] | (at[2u * l + 1u] << 8));
					if (l > 0u && lv == 0u) {
						break;
					}
					if (strcmp(name, "gfx.lvl") == 0) {
						c->gfx_lvls[kept] = lv;
					} else if (strcmp(name, "cx.lvl") == 0) {
						c->cx_lvls[kept] = lv;
					} else if (strcmp(name, "mx.lvl") == 0) {
						c->mx_lvls[kept] = lv;
					}
					kept++;
					int n = snprintf(buf + pos, sizeof(buf) - (size_t)pos, " %#x", lv);
					if (n > 0) {
						pos += MIN(n, (int)sizeof(buf) - 1 - pos);
					}
				}
				if (strcmp(name, "gfx.lvl") == 0) {
					c->gfx_cnt = kept;
				} else if (strcmp(name, "cx.lvl") == 0) {
					c->cx_cnt = kept;
				} else if (strcmp(name, "mx.lvl") == 0) {
					c->mx_cnt = kept;
				}
				c2q_gpu_say("c2q_adreno6: cmd_db '%s' addr=%#x len=%u:%s\n",
				    name, ents[i].address, ents[i].length, buf);
			}
			for (unsigned w = 0; w < sizeof(wanted_bcms) / sizeof(wanted_bcms[0]); w++) {
				if (strcmp(name, wanted_bcms[w]) != 0) {
					continue;
				}
				if (ents[i].length >= sizeof(struct c2q_bcm_db) &&
				    (uint32_t)sl->data_offset + ents[i].offset + sizeof(struct c2q_bcm_db) <= C2Q_CMD_DB_SIZE - 0x100u) {
					struct c2q_bcm_db bcm;
					memcpy(&bcm, at, sizeof(bcm));
					if (strcmp(name, "MC0") == 0) {
						c->bcm_mc0 = ents[i].address;
					} else if (strcmp(name, "SH0") == 0) {
						c->bcm_sh0 = ents[i].address;
					} else if (strcmp(name, "ACV") == 0) {
						c->bcm_acv = ents[i].address;
					} else if (strcmp(name, "CN0") == 0) {
						c->bcm_cn0 = ents[i].address;
					}
					c2q_gpu_say("c2q_adreno6: bcm '%s' addr=%#x unit=%u width=%u vcd=%u\n",
					    name, ents[i].address, bcm.unit, bcm.width, bcm.vcd);
				}
			}
		}
	}
}

static void
c2q_adreno6_thread(void *parameter __unused, wait_result_t result __unused)
{
	uint32_t target = 1u;
	(void)PE_parse_boot_argn("adreno6", &target, sizeof(target));
	c2q_gpu_say("c2q_adreno6: bring-up start (target stage=%u)\n", target);

	/* Stage 1: read-only survey */
	c2q_probe_cmd_db(&g_ctx);
	vm_offset_t qf = ml_io_map(C2Q_QFPROM_PHYS, C2Q_QFPROM_SIZE);
	if (qf != 0) {
		uint32_t w4198 = g_rd(qf, 0x4198UL);
		uint32_t lm = g_rd(qf, 0x45c8UL);
		uint32_t speed_bin = ((w4198 >> 24) >> 5) & 0x7u;
		c2q_gpu_say("c2q_adreno6: qfprom +0x4198=%#x speed_bin=%u lm_efuse=%#x\n",
		    w4198, speed_bin, lm);
	}
	g_ctx.gcc = ml_io_map(C2Q_GCC_PHYS, C2Q_GCC_SIZE);
	g_ctx.gpucc = ml_io_map(C2Q_GPUCC_PHYS, C2Q_GPUCC_SIZE);
	g_ctx.rsc_drv2 = ml_io_map(C2Q_RSC_DRV2_PHYS, C2Q_RSC_DRV2_SIZE);
	if (g_ctx.gcc != 0) {
		c2q_gpu_say("c2q_adreno6: gcc axi=%#x memnoc=%#x snoc_dvm=%#x gpll0_en=%#x\n",
		    g_rd(g_ctx.gcc, GCC_DDRSS_GPU_AXI_CBCR), g_rd(g_ctx.gcc, GCC_GPU_MEMNOC_GFX_CBCR),
		    g_rd(g_ctx.gcc, GCC_GPU_SNOC_DVM_GFX_CBCR), g_rd(g_ctx.gcc, GCC_GPLL0_MODE));
	}
	if (g_ctx.gpucc == 0) {
		c2q_gpu_say("c2q_adreno6: cannot map GPUCC\n");
		thread_terminate(current_thread());
		return;
	}
	uint32_t gx = g_rd(g_ctx.gpucc, GPUCC_GX_GDSCR);
	uint32_t cx = g_rd(g_ctx.gpucc, GPUCC_CX_GDSCR);
	c2q_gpu_say("c2q_adreno6: gpucc gx=%#x(%s) cx=%#x(%s) ahb=%#x cx_gmu=%#x cxo=%#x gmu_rcgr=%#x\n",
	    gx, (gx & GDSC_PWR_ON) ? "ON" : "OFF", cx, (cx & GDSC_PWR_ON) ? "ON" : "OFF",
	    g_rd(g_ctx.gpucc, GPUCC_AHB_CBCR), g_rd(g_ctx.gpucc, GPUCC_CX_GMU_CBCR),
	    g_rd(g_ctx.gpucc, GPUCC_CXO_CBCR), g_rd(g_ctx.gpucc, GPUCC_GMU_RCGR));
	c2q_gpu_say("c2q_adreno6: s1 DONE (gfx=%u cx=%u mx=%u)\n",
	    g_ctx.gfx_cnt, g_ctx.cx_cnt, g_ctx.mx_cnt);

	if (target >= 2u && !c2q_a650_stage2_cx(&g_ctx)) {
		goto out;
	}
	if (target >= 3u && !c2q_a650_stage3_smmu(&g_ctx)) {
		goto out;
	}
	if (target >= 4u && !c2q_a650_stage4_gmu(&g_ctx)) {
		goto out;
	}
	if (target >= 5u && !c2q_a650_stage5_gx_zap(&g_ctx)) {
		goto out;
	}
	if (target >= 6u && !c2q_a650_stage6_rb0_test(&g_ctx)) {
		goto out;
	}
	if (target >= 7u && !c2q_a650_stage7_service(&g_ctx)) {
		goto out;
	}
	c2q_gpu_say("c2q_adreno6: ALL requested stages (1..%u) COMPLETED\n", target);
out:
	thread_terminate(current_thread());
}

void
c2q_adreno6_init(void)
{
	uint32_t enabled = 0;
	thread_t thread;

	if (!annibale_platform_is_c2q()) {
		return;
	}
	if (!PE_parse_boot_argn("adreno6", &enabled, sizeof(enabled)) || enabled == 0u) {
		return;
	}
	if (kernel_thread_start(c2q_adreno6_thread, NULL, &thread) == KERN_SUCCESS) {
		thread_deallocate(thread);
	}
}
