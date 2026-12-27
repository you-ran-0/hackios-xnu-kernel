/*
 * Shared SM-N9860 (c2q / SM8250-AB) RPMh APPS DRV-2 helper (RSC 0x18220000 + CMD_DB 0x80860000).
 *
 * Verified against Note20U backup/live.dtb (/soc/rsc@18200000 drv-id=2, tcs-offset=0xd00)
 * and hackios-op8pro (hk_cpufreq.c, instantnoodle_touch.c).
 *
 * Define C2Q_RPMH_IMPL in exactly one translation unit (c2q_cpufreq.c); other drivers
 * include this file without the macro for the extern declarations (no build-list edits).
 */
#ifndef C2Q_RPMH_INC
#define C2Q_RPMH_INC

#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <stdint.h>

extern bool c2q_rpmh_supply(const char *name, uint32_t mv, bool on);
extern bool c2q_rpmh_rail_level(const char *name, uint32_t level);
extern bool c2q_rpmh_bcm_vote(const char *name, uint32_t x, uint32_t y);
extern void c2q_ddr_raise(void);
extern void c2q_ddr_quiesce(void);

#ifdef C2Q_RPMH_IMPL

#include <kern/clock.h>
#include <kern/locks.h>
#include <pexpert/pexpert.h>
#include <sys/systm.h>

extern vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
extern vm_offset_t ml_io_map_wcomb(vm_offset_t phys_addr, vm_size_t size);

#define C2Q_RPMH_CMD_DB_PHYS            0x80860000UL
#define C2Q_RPMH_CMD_DB_SIZE            0x20000UL
#define C2Q_RPMH_RSC_PHYS               0x18220000UL
#define C2Q_RPMH_RSC_SIZE               0x10000UL
#define C2Q_RPMH_TCS(reg)               (g_c2q_rsc + 0xd00u + (reg))
#define C2Q_RPMH_TCS_IRQ_EN             0x00u
#define C2Q_RPMH_TCS_IRQ_ST             0x04u
#define C2Q_RPMH_TCS_IRQ_CLR            0x08u
#define C2Q_RPMH_TCS_WAIT               0x10u
#define C2Q_RPMH_TCS_CTRL               0x14u
#define C2Q_RPMH_TCS_CTRL_EN            (1u << 16)
#define C2Q_RPMH_TCS_CTRL_TRIG          (1u << 24)
#define C2Q_RPMH_TCS_STATUS             0x18u
#define C2Q_RPMH_TCS_CMD_EN             0x1cu
#define C2Q_RPMH_TCS_MSGID(n)           (0x30u + 20u * (n))
#define C2Q_RPMH_TCS_ADDR(n)            (0x34u + 20u * (n))
#define C2Q_RPMH_TCS_DATA(n)            (0x38u + 20u * (n))
#define C2Q_RPMH_MSG_WR4_RESP           (0x10008u | 0x100u)
#define C2Q_RPMH_VRM_VOLT               0u
#define C2Q_RPMH_VRM_EN                 4u
#define C2Q_RPMH_VRM_MODE               8u
#define C2Q_RPMH_VRM_MODE_LDO_HPM       7u
#define C2Q_RPMH_BCM_COMMIT             0x40000000u
#define C2Q_RPMH_BCM_VALID              0x20000000u
#define C2Q_RPMH_BCM_ACV_APPS           8u
#define C2Q_RPMH_DDR_REST               1024u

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

static LCK_GRP_DECLARE(c2q_rpmh_lck_grp, "c2q-rpmh");
static LCK_MTX_DECLARE(c2q_rpmh_lock, &c2q_rpmh_lck_grp);
static vm_offset_t g_c2q_rsc;
static vm_offset_t g_c2q_cmd_db;
static uint32_t g_c2q_ddr_mc0, g_c2q_ddr_sh0, g_c2q_ddr_acv;
static bool g_c2q_ddr_voted;

static inline uint32_t
c2q_rpmh_rd(vm_offset_t addr)
{
	return *(volatile uint32_t *)addr;
}

static inline void
c2q_rpmh_wr(vm_offset_t addr, uint32_t val)
{
	*(volatile uint32_t *)addr = val;
	__builtin_arm_dsb(0xf);
}

static bool
c2q_rpmh_map_locked(void)
{
	if (g_c2q_rsc == 0) {
		g_c2q_rsc = ml_io_map(C2Q_RPMH_RSC_PHYS, C2Q_RPMH_RSC_SIZE);
	}
	if (g_c2q_cmd_db == 0) {
		g_c2q_cmd_db = ml_io_map_wcomb(C2Q_RPMH_CMD_DB_PHYS, C2Q_RPMH_CMD_DB_SIZE);
	}
	return g_c2q_rsc != 0 && g_c2q_cmd_db != 0;
}

static uint32_t
c2q_rpmh_entry_locked(const char *name, const uint8_t **aux, unsigned *aux_len)
{
	if (!c2q_rpmh_map_locked()) {
		return 0u;
	}
	const struct c2q_cmd_db_header *db = (const struct c2q_cmd_db_header *)g_c2q_cmd_db;
	if (db->magic[0] != 0xdb || db->magic[1] != 0x30 || db->magic[2] != 0x03 || db->magic[3] != 0x0c) {
		return 0u;
	}
	char id[8] = { 0 };
	strncpy(id, name, sizeof(id));
	for (unsigned s = 0; s < 8u; s++) {
		const struct c2q_cmd_db_slave *sl = &db->slave[s];
		if (sl->count == 0u || sl->count > 512u ||
		    (uint32_t)sl->header_offset + (uint32_t)sl->count * (uint32_t)sizeof(struct c2q_cmd_db_entry) >
		    C2Q_RPMH_CMD_DB_SIZE - 0x1000u) {
			continue;
		}
		const struct c2q_cmd_db_entry *ent = (const struct c2q_cmd_db_entry *)(db->data + sl->header_offset);
		for (unsigned i = 0; i < sl->count; i++) {
			if (memcmp(ent[i].id, id, sizeof(id)) == 0) {
				if (aux != NULL && aux_len != NULL) {
					uint32_t at = (uint32_t)sl->data_offset + ent[i].offset;
					if (at + ent[i].length < C2Q_RPMH_CMD_DB_SIZE - 0x40u) {
						*aux = db->data + at;
						*aux_len = ent[i].length;
					} else {
						*aux = NULL;
						*aux_len = 0u;
					}
				}
				return ent[i].address;
			}
		}
	}
	return 0u;
}

static bool
c2q_rpmh_send_locked(const char *what, const uint32_t *addr, const uint32_t *data, unsigned count)
{
	if (!g_c2q_rsc || count == 0u || count > 3u) {
		return false;
	}
	uint32_t irq_en = c2q_rpmh_rd(C2Q_RPMH_TCS(C2Q_RPMH_TCS_IRQ_EN));
	bool done = false;
	for (int i = 0; c2q_rpmh_rd(C2Q_RPMH_TCS(C2Q_RPMH_TCS_STATUS)) == 0u; i++) {
		if (i > 2000) {
			printf("c2q_rpmh: %s: TCS0 busy timeout\n", what);
			return false;
		}
		delay_for_interval(100, NSEC_PER_USEC);
	}
	c2q_rpmh_wr(C2Q_RPMH_TCS(C2Q_RPMH_TCS_CTRL), c2q_rpmh_rd(C2Q_RPMH_TCS(C2Q_RPMH_TCS_CTRL)) & ~C2Q_RPMH_TCS_CTRL_TRIG);
	c2q_rpmh_wr(C2Q_RPMH_TCS(C2Q_RPMH_TCS_CTRL), c2q_rpmh_rd(C2Q_RPMH_TCS(C2Q_RPMH_TCS_CTRL)) & ~C2Q_RPMH_TCS_CTRL_EN);
	c2q_rpmh_wr(C2Q_RPMH_TCS(C2Q_RPMH_TCS_IRQ_CLR), 1u);
	for (unsigned i = 0; i < count; i++) {
		c2q_rpmh_wr(C2Q_RPMH_TCS(C2Q_RPMH_TCS_MSGID(i)), C2Q_RPMH_MSG_WR4_RESP);
		c2q_rpmh_wr(C2Q_RPMH_TCS(C2Q_RPMH_TCS_ADDR(i)), addr[i]);
		c2q_rpmh_wr(C2Q_RPMH_TCS(C2Q_RPMH_TCS_DATA(i)), data[i]);
	}
	uint32_t mask = (1u << count) - 1u;
	c2q_rpmh_wr(C2Q_RPMH_TCS(C2Q_RPMH_TCS_WAIT), mask);
	c2q_rpmh_wr(C2Q_RPMH_TCS(C2Q_RPMH_TCS_CMD_EN), mask);
	c2q_rpmh_wr(C2Q_RPMH_TCS(C2Q_RPMH_TCS_IRQ_EN), irq_en | 1u);
	c2q_rpmh_wr(C2Q_RPMH_TCS(C2Q_RPMH_TCS_CTRL), C2Q_RPMH_TCS_CTRL_EN);
	c2q_rpmh_wr(C2Q_RPMH_TCS(C2Q_RPMH_TCS_CTRL), C2Q_RPMH_TCS_CTRL_EN | C2Q_RPMH_TCS_CTRL_TRIG);
	for (int i = 0; i < 2000 && !done; i++) {
		done = (c2q_rpmh_rd(C2Q_RPMH_TCS(C2Q_RPMH_TCS_IRQ_ST)) & 1u) != 0u;
		if (!done) {
			delay_for_interval(100, NSEC_PER_USEC);
		}
	}
	c2q_rpmh_wr(C2Q_RPMH_TCS(C2Q_RPMH_TCS_CTRL), c2q_rpmh_rd(C2Q_RPMH_TCS(C2Q_RPMH_TCS_CTRL)) & ~C2Q_RPMH_TCS_CTRL_TRIG);
	c2q_rpmh_wr(C2Q_RPMH_TCS(C2Q_RPMH_TCS_CTRL), c2q_rpmh_rd(C2Q_RPMH_TCS(C2Q_RPMH_TCS_CTRL)) & ~C2Q_RPMH_TCS_CTRL_EN);
	c2q_rpmh_wr(C2Q_RPMH_TCS(C2Q_RPMH_TCS_CMD_EN), 0u);
	c2q_rpmh_wr(C2Q_RPMH_TCS(C2Q_RPMH_TCS_WAIT), 0u);
	c2q_rpmh_wr(C2Q_RPMH_TCS(C2Q_RPMH_TCS_IRQ_CLR), 1u);
	c2q_rpmh_wr(C2Q_RPMH_TCS(C2Q_RPMH_TCS_IRQ_EN), irq_en);
	if (!done) {
		printf("c2q_rpmh: %s: no TCS0 ack\n", what);
	}
	return done;
}

bool
c2q_rpmh_supply(const char *name, uint32_t mv, bool on)
{
	bool ldo = (strncmp(name, "ldo", 3) == 0);
	lck_mtx_lock(&c2q_rpmh_lock);
	uint32_t base = c2q_rpmh_entry_locked(name, NULL, NULL);
	if (base == 0u || ((base >> 16) & 0xfu) != 4u) {
		lck_mtx_unlock(&c2q_rpmh_lock);
		printf("c2q_rpmh: no VRM '%s' (addr=%#x)\n", name, base);
		return false;
	}
	bool ok;
	if (!on) {
		uint32_t a = base + C2Q_RPMH_VRM_EN, d = 0u;
		ok = c2q_rpmh_send_locked(name, &a, &d, 1u);
	} else if (ldo) {
		uint32_t a[3] = { base + C2Q_RPMH_VRM_VOLT, base + C2Q_RPMH_VRM_MODE, base + C2Q_RPMH_VRM_EN };
		uint32_t d[3] = { mv, C2Q_RPMH_VRM_MODE_LDO_HPM, 1u };
		ok = c2q_rpmh_send_locked(name, a, d, 3u);
	} else {
		uint32_t a[2] = { base + C2Q_RPMH_VRM_VOLT, base + C2Q_RPMH_VRM_EN };
		uint32_t d[2] = { mv, 1u };
		ok = c2q_rpmh_send_locked(name, a, d, 2u);
	}
	lck_mtx_unlock(&c2q_rpmh_lock);
	if (ok) {
		printf("c2q_rpmh: %s addr=%#x %s %u mV OK\n", name, base, on ? "ON" : "OFF", mv);
	}
	return ok;
}

bool
c2q_rpmh_rail_level(const char *name, uint32_t level)
{
	const uint8_t *aux = NULL;
	unsigned len = 0u, pos = 0u;
	lck_mtx_lock(&c2q_rpmh_lock);
	uint32_t base = c2q_rpmh_entry_locked(name, &aux, &len);
	if (base == 0u || ((base >> 16) & 0xfu) != 3u || aux == NULL) {
		lck_mtx_unlock(&c2q_rpmh_lock);
		printf("c2q_rpmh: no ARC rail '%s' (addr=%#x)\n", name, base);
		return false;
	}
	if (level != 0u) {
		for (pos = 0u; pos < len / 2u; pos++) {
			uint16_t at = (uint16_t)(aux[2u * pos] | ((uint16_t)aux[2u * pos + 1u] << 8));
			if (at >= level) {
				break;
			}
		}
		if (pos >= len / 2u) {
			lck_mtx_unlock(&c2q_rpmh_lock);
			printf("c2q_rpmh: rail '%s' has no level %u\n", name, level);
			return false;
		}
	}
	bool ok = c2q_rpmh_send_locked(name, &base, &pos, 1u);
	lck_mtx_unlock(&c2q_rpmh_lock);
	if (ok) {
		printf("c2q_rpmh: %s addr=%#x level=%#x (idx=%u) OK\n", name, base, level, pos);
	}
	return ok;
}

bool
c2q_rpmh_bcm_vote(const char *name, uint32_t x, uint32_t y)
{
	uint32_t data = ((x | y) == 0u) ? C2Q_RPMH_BCM_COMMIT :
	    (C2Q_RPMH_BCM_COMMIT | C2Q_RPMH_BCM_VALID | ((x & 0x3fffu) << 14) | (y & 0x3fffu));
	lck_mtx_lock(&c2q_rpmh_lock);
	uint32_t base = c2q_rpmh_entry_locked(name, NULL, NULL);
	if (base == 0u || ((base >> 16) & 0xfu) != 5u) {
		lck_mtx_unlock(&c2q_rpmh_lock);
		printf("c2q_rpmh: no BCM '%s' (addr=%#x)\n", name, base);
		return false;
	}
	bool ok = c2q_rpmh_send_locked(name, &base, &data, 1u);
	lck_mtx_unlock(&c2q_rpmh_lock);
	if (ok) {
		printf("c2q_rpmh: BCM %s addr=%#x (%u,%u) OK\n", name, base, x, y);
	}
	return ok;
}

void
c2q_ddr_raise(void)
{
	uint32_t ddr_en = 1u, vote = 0x3fffu;
	(void)PE_parse_boot_argn("ddr", &ddr_en, sizeof(ddr_en));
	(void)PE_parse_boot_argn("ddr_vote", &vote, sizeof(vote));
	if (ddr_en == 0u || vote == 0u || vote > 0x3fffu) {
		return;
	}
	lck_mtx_lock(&c2q_rpmh_lock);
	g_c2q_ddr_mc0 = c2q_rpmh_entry_locked("MC0", NULL, NULL);
	g_c2q_ddr_sh0 = c2q_rpmh_entry_locked("SH0", NULL, NULL);
	g_c2q_ddr_acv = c2q_rpmh_entry_locked("ACV", NULL, NULL);
	if (g_c2q_ddr_mc0 == 0u || g_c2q_ddr_sh0 == 0u || g_c2q_ddr_acv == 0u) {
		lck_mtx_unlock(&c2q_rpmh_lock);
		printf("c2q_cpufreq: ddr: missing BCMs (mc0=%#x sh0=%#x acv=%#x)\n",
		    g_c2q_ddr_mc0, g_c2q_ddr_sh0, g_c2q_ddr_acv);
		return;
	}
	uint32_t a[3] = { g_c2q_ddr_mc0, g_c2q_ddr_sh0, g_c2q_ddr_acv };
	uint32_t d[3] = {
		C2Q_RPMH_BCM_COMMIT | C2Q_RPMH_BCM_VALID | (vote << 14) | vote,
		C2Q_RPMH_BCM_COMMIT | C2Q_RPMH_BCM_VALID | (vote << 14) | vote,
		C2Q_RPMH_BCM_COMMIT | C2Q_RPMH_BCM_VALID | C2Q_RPMH_BCM_ACV_APPS,
	};
	bool ok = c2q_rpmh_send_locked("ddr_raise", a, d, 3u);
	g_c2q_ddr_voted = ok;
	lck_mtx_unlock(&c2q_rpmh_lock);
	printf("c2q_cpufreq: ddr: vote=%u mc0=%#x sh0=%#x acv=%#x %s\n",
	    vote, g_c2q_ddr_mc0, g_c2q_ddr_sh0, g_c2q_ddr_acv, ok ? "OK" : "FAILED");
}

void
c2q_ddr_quiesce(void)
{
	if (!g_c2q_ddr_voted || !g_c2q_rsc) {
		return;
	}
	g_c2q_ddr_voted = false;
	uint32_t rest = C2Q_RPMH_DDR_REST;
	(void)PE_parse_boot_argn("ddr_rest", &rest, sizeof(rest));
	if (rest > 0x3fffu) {
		rest = 0x3fffu;
	}
	uint32_t val = rest ? (C2Q_RPMH_BCM_COMMIT | C2Q_RPMH_BCM_VALID | (rest << 14) | rest) : C2Q_RPMH_BCM_COMMIT;
	uint32_t a[2] = { g_c2q_ddr_mc0, g_c2q_ddr_sh0 };
	uint32_t d[2] = { val, val };
	(void)c2q_rpmh_send_locked("ddr_quiesce", a, d, 2u);
}

#endif /* C2Q_RPMH_IMPL */
#endif /* C2Q_RPMH_INC */
