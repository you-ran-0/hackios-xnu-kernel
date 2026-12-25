/*
 * Adreno 650 (SM8250-AB / kona, c2q) Stage 1 read-only hardware probe.
 *
 * Activated ONLY when annibale_platform_is_c2q() and boot-arg adreno6=1.
 * Strictly read-only: performs ZERO writes to GPU, GMU, GPUCC, GCC, SMMU, or RPMh registers.
 * Power-gated blocks (GMU, RSCC, SMMUv500, KGSL-3D0) are read ONLY if their parent GDSC
 * reports PWR_ON (bit 31 == 1) and register clock is un-halted, preventing SError hangs.
 *
 * All physical addresses verified from backup/live.dtb, backup/iomem.txt, and mainline Linux
 * (sm8250.dtsi, gcc-sm8250.c, gpucc-sm8250.c, a6xx_catalog.c):
 *   - CMD DB:     0x80860000 (0x20000)
 *   - QFPROM:     0x00780000 (0x5000); gpu_speed_bin @ +0x419b [7:5], gpu_lm_efuse @ +0x45c8
 *   - GCC:        0x00100000 (0x80000); DDRSS_GPU_AXI=0x71154, MEMNOC_GFX=0x7100c,
 *                                       SNOC_DVM_GFX=0x71018, GPLL0=0x52000
 *   - GPUCC:      0x03d90000 (0x9000);  GX_GDSCR=0x100c, CX_GDSCR=0x106c, AHB=0x1078,
 *                                       CRC_AHB=0x107c, CX_GMU=0x1098, CXO=0x109c,
 *                                       GX_GMU=0x1064, GMU_RCGR=0x1120
 *   - APPS RSC:   0x18220000 (drv-2, 0x10000, tcs-offset=0xd00)
 *   - GMU:        0x03d6a000 (0x30000), RSCC: 0x03de0000 (0x10000)
 *   - SMMUv500:   0x03da0000 (0x10000)
 *   - KGSL-3D0:   0x03d00000 (0x40000)
 */
#include <kern/clock.h>
#include <kern/thread.h>
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <machine/machine_routines.h>
#include <pexpert/pexpert.h>
#include <sys/annibale_input.h>
#include <sys/systm.h>

extern vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
extern vm_offset_t ml_io_map_wcomb(vm_offset_t phys_addr, vm_size_t size);
extern kern_return_t thread_terminate(thread_t thread);
extern void loader_log_line(const char *line);
extern bool disable_serial_output;
extern bool disable_kprintf_output;

#define C2Q_CMD_DB_PHYS         0x80860000UL
#define C2Q_CMD_DB_SIZE         0x00020000UL
#define C2Q_QFPROM_PHYS         0x00780000UL
#define C2Q_QFPROM_SIZE         0x00005000UL
#define C2Q_GCC_PHYS            0x00100000UL
#define C2Q_GCC_SIZE            0x00080000UL
#define C2Q_GPUCC_PHYS          0x03d90000UL
#define C2Q_GPUCC_SIZE          0x00009000UL
#define C2Q_RSC_DRV2_PHYS       0x18220000UL
#define C2Q_RSC_DRV2_SIZE       0x00010000UL
#define C2Q_SMMU_PHYS           0x03da0000UL
#define C2Q_SMMU_SIZE           0x00010000UL
#define C2Q_RSCC_PHYS           0x03de0000UL
#define C2Q_RSCC_SIZE           0x00010000UL
#define C2Q_KGSL_PHYS           0x03d00000UL
#define C2Q_KGSL_SIZE           0x00004000UL

#define GDSC_PWR_ON             (1u << 31)
#define CBCR_CLK_OFF            (1u << 31)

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

static void c2q_gpu_say(const char *format, ...) __printflike(1, 2);

static void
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

static inline uint32_t
g_rd(vm_offset_t base, vm_offset_t off)
{
	uint32_t v = *(volatile uint32_t *)(base + off);
	__builtin_arm_dsb(0xf);
	return v;
}

static void
c2q_probe_cmd_db(void)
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

	static const char *const wanted_lvls[] = { "gx.lvl", "cx.lvl", "mx.lvl", "gmxc.lvl", "ebi.lvl" };
	static const char *const wanted_bcms[] = { "SH0", "MC0", "ACV", "MM0" };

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
				for (unsigned l = 0; l < cnt && l < 32u && pos < (int)sizeof(buf) - 10; l++) {
					uint16_t lv = (uint16_t)(at[2u * l] | (at[2u * l + 1u] << 8));
					if (l > 0u && lv == 0u) {
						break;
					}
					int n = snprintf(buf + pos, sizeof(buf) - (size_t)pos, " %#x", lv);
					if (n > 0) {
						pos += MIN(n, (int)sizeof(buf) - 1 - pos);
					}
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
					c2q_gpu_say("c2q_adreno6: bcm '%s' addr=%#x unit=%u width=%u vcd=%u\n",
					    name, ents[i].address, bcm.unit, bcm.width, bcm.vcd);
				}
			}
		}
	}
}

static void
c2q_adreno6_probe_thread(void *parameter __unused, wait_result_t result __unused)
{
	uint32_t steps = 1u;
	(void)PE_parse_boot_argn("adreno6", &steps, sizeof(steps));
	c2q_gpu_say("c2q_adreno6: stage 1 read-only survey start (adreno6=%u)\n", steps);

	/* 1. CMD DB */
	c2q_probe_cmd_db();

	/* 2. QFPROM speed_bin (32-bit aligned reads only) */
	vm_offset_t qf = ml_io_map(C2Q_QFPROM_PHYS, C2Q_QFPROM_SIZE);
	if (qf != 0) {
		uint32_t w4198 = g_rd(qf, 0x4198UL);
		uint32_t lm = g_rd(qf, 0x45c8UL);
		uint32_t bin_byte = (w4198 >> 24) & 0xffu; /* +0x419b */
		uint32_t speed_bin = (bin_byte >> 5) & 0x7u;
		c2q_gpu_say("c2q_adreno6: qfprom +0x4198=%#x speed_bin=%u lm_efuse=%#x\n",
		    w4198, speed_bin, lm);
	}

	/* 3. GCC GPU branches */
	vm_offset_t gcc = ml_io_map(C2Q_GCC_PHYS, C2Q_GCC_SIZE);
	if (gcc != 0) {
		c2q_gpu_say("c2q_adreno6: gcc axi=%#x memnoc=%#x snoc_dvm=%#x gpll0_en=%#x\n",
		    g_rd(gcc, 0x71154UL), g_rd(gcc, 0x7100cUL),
		    g_rd(gcc, 0x71018UL), g_rd(gcc, 0x52000UL));
	}

	/* 4. GPUCC power domains & clocks */
	vm_offset_t gpucc = ml_io_map(C2Q_GPUCC_PHYS, C2Q_GPUCC_SIZE);
	if (gpucc == 0) {
		c2q_gpu_say("c2q_adreno6: cannot map GPUCC %#lx\n", C2Q_GPUCC_PHYS);
		thread_terminate(current_thread());
		return;
	}
	uint32_t gx_gdscr = g_rd(gpucc, 0x100cUL);
	uint32_t cx_gdscr = g_rd(gpucc, 0x106cUL);
	uint32_t ahb = g_rd(gpucc, 0x1078UL);
	uint32_t crc_ahb = g_rd(gpucc, 0x107cUL);
	uint32_t cx_gmu = g_rd(gpucc, 0x1098UL);
	uint32_t cxo = g_rd(gpucc, 0x109cUL);
	uint32_t gx_gmu = g_rd(gpucc, 0x1064UL);
	uint32_t gmu_rcgr = g_rd(gpucc, 0x1120UL);
	c2q_gpu_say("c2q_adreno6: gpucc gx_gdscr=%#x(%s) cx_gdscr=%#x(%s) ahb=%#x crc=%#x cx_gmu=%#x cxo=%#x gx_gmu=%#x gmu_rcgr=%#x\n",
	    gx_gdscr, (gx_gdscr & GDSC_PWR_ON) ? "ON" : "OFF",
	    cx_gdscr, (cx_gdscr & GDSC_PWR_ON) ? "ON" : "OFF",
	    ahb, crc_ahb, cx_gmu, cxo, gx_gmu, gmu_rcgr);

	/* 5. APPS RSC drv-2 (always-on domain) */
	vm_offset_t rsc = ml_io_map(C2Q_RSC_DRV2_PHYS, C2Q_RSC_DRV2_SIZE);
	if (rsc != 0) {
		c2q_gpu_say("c2q_adreno6: apps_rsc drv2 r0=%#x r4=%#x r8=%#x rc=%#x tcs0=%#x tcs1=%#x\n",
		    g_rd(rsc, 0x00UL), g_rd(rsc, 0x04UL), g_rd(rsc, 0x08UL), g_rd(rsc, 0x0cUL),
		    g_rd(rsc, 0xd00UL), g_rd(rsc, 0xd04UL));
	}

	/* 6. Power-gated blocks: read ONLY when parent domain is ON and AHB is un-halted */
	if ((cx_gdscr & GDSC_PWR_ON) && !(ahb & CBCR_CLK_OFF)) {
		vm_offset_t smmu = ml_io_map(C2Q_SMMU_PHYS, C2Q_SMMU_SIZE);
		if (smmu != 0) {
			c2q_gpu_say("c2q_adreno6: smmu cr0=%#x idr0=%#x idr1=%#x idr2=%#x\n",
			    g_rd(smmu, 0x00UL), g_rd(smmu, 0x20UL), g_rd(smmu, 0x24UL), g_rd(smmu, 0x28UL));
		}
		vm_offset_t rscc = ml_io_map(C2Q_RSCC_PHYS, C2Q_RSCC_SIZE);
		if (rscc != 0) {
			c2q_gpu_say("c2q_adreno6: rscc r0=%#x r10=%#x\n", g_rd(rscc, 0x00UL), g_rd(rscc, 0x10UL));
		}
	} else {
		c2q_gpu_say("c2q_adreno6: skipping SMMU/RSCC/GMU reads (CX=%s AHB=%s)\n",
		    (cx_gdscr & GDSC_PWR_ON) ? "ON" : "OFF",
		    (ahb & CBCR_CLK_OFF) ? "OFF" : "ON");
	}

	if ((cx_gdscr & GDSC_PWR_ON) && (gx_gdscr & GDSC_PWR_ON) && !(ahb & CBCR_CLK_OFF)) {
		vm_offset_t kgsl = ml_io_map(C2Q_KGSL_PHYS, C2Q_KGSL_SIZE);
		if (kgsl != 0) {
			c2q_gpu_say("c2q_adreno6: kgsl w0=%#x\n", g_rd(kgsl, 0x00UL));
		}
	} else {
		c2q_gpu_say("c2q_adreno6: skipping KGSL-3D0 read (GX=%s)\n",
		    (gx_gdscr & GDSC_PWR_ON) ? "ON" : "OFF");
	}

	c2q_gpu_say("c2q_adreno6: stage 1 read-only survey done\n");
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
	if (kernel_thread_start(c2q_adreno6_probe_thread, NULL, &thread) == KERN_SUCCESS) {
		thread_deallocate(thread);
	}
}
