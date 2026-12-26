/*
 * annibale_ufshc_intr.inc - GICv3 SPI interrupt handling, aggregation, and asynchronous queue completion.
 * Included by annibale_ufshc.c to keep translation units strictly under 1200 lines.
 */

#ifndef _ANNIBALE_UFSHC_INTR_INC_
#define _ANNIBALE_UFSHC_INTR_INC_


#define UFSHC_SPI_INTID     297u       /* DT <0 0x109 4>: 32 + 265 = 297 */

/* UFSHC_IS & UFSHC_IE bit masks (JESD223) */
#define UFSHC_IS_UTRCS      (1u << 0)  /* UTP Transfer Request Completion Status */
#define UFSHC_IS_UDEPRI     (1u << 1)
#define UFSHC_IS_UE         (1u << 2)  /* UIC Error */
#define UFSHC_IS_UTMS       (1u << 3)
#define UFSHC_IS_UPMS       (1u << 4)  /* UIC Power Mode Status */
#define UFSHC_IS_UHXS       (1u << 5)
#define UFSHC_IS_UHES       (1u << 6)
#define UFSHC_IS_ULLS       (1u << 7)
#define UFSHC_IS_ULSS       (1u << 8)
#define UFSHC_IS_UTMRCS     (1u << 9)
#define UFSHC_IS_UCCS       (1u << 10)
#define UFSHC_IS_DFES       (1u << 11)
#define UFSHC_IS_UTPES      (1u << 12)
#define UFSHC_IS_HCFES      (1u << 16)
#define UFSHC_IS_SBFES      (1u << 17)

#define UFSHC_IE_UTRCE      (1u << 0)  /* UTP Transfer Request Completion Enable */
#define UFSHC_IE_UE         (1u << 2)  /* UIC Error Enable */
#define UFSHC_IE_UTPMS      (1u << 4)  /* UIC Power Mode Status Enable */

/* UFSHC_UTRIACR bit masks */
#define UTRIACR_IAEN        (1u << 31) /* Interrupt Aggregation Enable */
#define UTRIACR_IAPWEN      (1u << 24) /* Parameter Write Enable */
#define UTRIACR_CTR         (1u << 16) /* Counter and Timer Reset */
#define UTRIACR_IACTH(c)    (((c) & 0x1fu) << 8)  /* Counter threshold (4) */
#define UTRIACR_IATOVAL(t)  ((t) & 0xffu)          /* Timeout value (80 us, 2 ticks of 40 us) */

static uint32_t hc_completion_event;
static uint32_t hc_watchdog_event;
static thread_t hc_completion_thread_ref = THREAD_NULL;
static bool hc_intr_attached;
#define HC_ASYNC_ERR_LOG_CAP 16u
static uint32_t hc_async_err_logs;

extern kern_return_t gic_v3_spi_attach(uint32_t intid, bool edge, void (*handler)(void *context, uint32_t intid), void *context);
extern void gic_v3_spi_mask(uint32_t intid);
extern void gic_v3_spi_unmask(uint32_t intid);
extern bool gic_v3_spi_state(uint32_t intid, unsigned *enabled, unsigned *pending);
extern int gic_v3_spi_route_report(uint32_t intid, const char *label, char *text, unsigned size);
extern void thread_set_thread_name(thread_t thread, const char *name);

static int
ufshc_irq_route_sysctl(__unused struct sysctl_oid *oidp, __unused void *arg1, __unused int arg2,
    struct sysctl_req *req)
{
	unsigned enabled, pending;
	char route[208], text[288];
	if (!gic_v3_spi_state(UFSHC_SPI_INTID, &enabled, &pending) ||
	    gic_v3_spi_route_report(UFSHC_SPI_INTID, "ufs", route, sizeof(route)) < 0) {
		return ENXIO;
	}
	int length = snprintf(text, sizeof(text), "ufs_enable=%u ufs_pending=%u ufs_interrupts=%llu %s",
	    enabled, pending, os_atomic_load(&hc_interrupts, relaxed), route);
	return SYSCTL_OUT(req, text, MIN((size_t)length + 1, sizeof(text)));
}

SYSCTL_PROC(_kern_annibale, OID_AUTO, ufs_native_irq_route, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED,
    NULL, 0, ufshc_irq_route_sysctl, "A", "UFS controller GIC route and interrupt count");

#ifndef _UFSHC_DCACHE_CLEAN_INVAL_DEFINED
#define _UFSHC_DCACHE_CLEAN_INVAL_DEFINED
static inline void
ufshc_dcache_clean_inval(vm_offset_t va, size_t length)
{
	FlushPoC_DcacheRegion(va, length);
}
#endif

static void
ufshc_process_completions(void)
{
	uint32_t pending = os_atomic_xchg(&hc_pending_slots, 0, acquire);
	uint32_t active = os_atomic_load(&hc_active_slots, acquire);
	uint32_t dbr = hc_read(UFSHC_UTRLDBR);
	uint32_t done = pending | (active & ~dbr);

	if (done == 0) {
		return;
	}

	for (uint32_t i = 0; i < SLOTS; i++) {
		if ((done & (1u << i)) == 0) {
			continue;
		}

		/*
		 * hc_ring() marks the slot active and then rings its doorbell, both under hc_lock.
		 * Unlocked, a slot marked but not yet rung reads as done: it would complete with
		 * OCS_INVALID and be given back while the controller still runs it (its DMA then
		 * lands in freed pages).  Under hc_lock the slot is either rung or not marked.
		 */
		lck_mtx_lock(&hc_lock);
		bool finished = (hc_read(UFSHC_UTRLDBR) & (1u << i)) == 0 &&
		    (os_atomic_and_orig(&hc_active_slots, ~(1u << i), acq_rel) & (1u << i)) != 0;
		lck_mtx_unlock(&hc_lock);
		if (!finished) {
			continue;
		}

		struct hc_slot *s = &hc_slots[i];
		__asm__ volatile ("dsb sy" ::: "memory");

		uint32_t ocs = s->utrd[2] & 0xff;

		if (s->is_async && s->bp != NULL) {
			buf_t bp = s->bp;
			s->bp = NULL;
			bool is_write = s->is_write;
			uint32_t count = (uint32_t)s->blocks * BLOCK;
			bool ok = hc_answer_ok(s, false);

			if (ok) {
				buf_setresid(bp, 0);
				if (is_write) {
					os_atomic_inc(&hc_write_requests, relaxed);
					os_atomic_add(&hc_write_bytes, (uint64_t)count, relaxed);
				} else {
					os_atomic_inc(&hc_requests, relaxed);
					os_atomic_add(&hc_bytes, (uint64_t)count, relaxed);
				}
			} else {
				volatile const uint8_t *r = (volatile const uint8_t *)s->ucd + UCD_RESPONSE;
				uint64_t start = s->lun_offset;
				uint64_t end = count > 0 ? start + count - 1 : start;
				uint32_t logged = os_atomic_inc_orig(&hc_async_err_logs, relaxed);

				/* Match synchronous hc_answer_ok() checks and keep async error logging bounded. */
				if (logged < HC_ASYNC_ERR_LOG_CAP) {
					hc_say("ufs: native: slot %u (async %s, LUN %u, bytes %llu..%llu): OCS %x, response %02x tag %02x, "
					    "response %02x status %02x, sense key %x asc %02x ascq %02x\n", s->number,
					    is_write ? "write" : "read", s->lun, start, end, ocs, r[0], r[3], r[6], r[7],
					    r[34 + 2] & 0x0f, r[34 + 12], r[34 + 13]);
				} else if (logged == HC_ASYNC_ERR_LOG_CAP) {
					hc_say("ufs: native: further async error logs suppressed (limit %u)\n", HC_ASYNC_ERR_LOG_CAP);
				}
				buf_setresid(bp, count);
				buf_seterror(bp, EIO);
				if (is_write) {
					os_atomic_inc(&hc_write_errors, relaxed);
				} else {
					os_atomic_inc(&hc_errors, relaxed);
				}
			}

			/*
			 * Non-coherent DMA async read completion:
			 * Flush CPU cache lines for PRDT physical segments before buf_biodone.
			 */
			if (ok && !is_write && !hc_dma_coherent) {
				uint32_t nsegs = s->utrd[7] & 0xffff;
				if (nsegs > UCD_PRDT_ENTRIES) {
					nsegs = UCD_PRDT_ENTRIES;
				}
				for (uint32_t k = 0; k < nsegs; k++) {
					volatile uint32_t *prd = s->ucd + (UCD_PRDT + 16 * k) / 4;
					uint64_t pa = (uint64_t)prd[0] | ((uint64_t)prd[1] << 32);
					uint32_t len = prd[3] + 1;
					ufshc_dcache_sg_poc(pa, len, false);
				}
			}

			os_atomic_inc(&hc_async_completions, relaxed);
			/* Executed in kernel thread context outside lock; buf_biodone is strictly forbidden in ISR */
			buf_biodone(bp);

			/* Slot return and wakeup strictly under hc_lock to eliminate lost-wakeup race with hc_take */
			lck_mtx_lock(&hc_lock);
			hc_give(s);
			lck_mtx_unlock(&hc_lock);
		}
	}
}

/*
 * Hardware interrupt top-half handler (GICv3 SPI 297).
 * STRICT INTEGRITY RULE: buf_biodone(bp) MUST NEVER BE CALLED FROM THIS ISR!
 * Top-half ONLY clears interrupt status (W1C), records completed slot bits into
 * hc_pending_slots, and wakes up hc_completion_thread via thread_wakeup().
 */
static void
ufshc_intr(__unused void *context, __unused uint32_t intid)
{
	/* Never touch UFSHC_IS while UEFI's transfer list owns the controller (e.g. SM8250 polled UFSDxe). */
	if (!hc_in) {
		return;
	}
	uint32_t is = hc_read(UFSHC_IS);
	if (hc_link_probe >= 2 && hc_link_probe <= 5) {
		is &= ~(UFSHC_IS_UHES | UFSHC_IS_UHXS);
	}
	if (hc_link_probe != 0) {
		/* UIC and Hibern8 completion bits are polled, with their interrupts disabled. */
		is &= ~UFSHC_IS_UCCS;
	}
	if (is == 0) {
		return;
	}

	/* Clear handled interrupt status bits (W1C) */
	hc_write(UFSHC_IS, is);
	os_atomic_inc(&hc_interrupts, relaxed);

	uint32_t active = os_atomic_load(&hc_active_slots, acquire);
	if (active != 0) {
		uint32_t done = active & ~hc_read(UFSHC_UTRLDBR);
		if (done != 0) {
			os_atomic_or(&hc_pending_slots, done, release);
			thread_wakeup((event_t)&hc_completion_event);
		}
	}

	if (os_atomic_load(&hc_sync_waiters, acquire) != 0) {
		thread_wakeup((event_t)&hc_sync_event);
	}
}

/*
 * High-priority dedicated kernel thread for asynchronous UFS buffer completion.
 * Executes in normal thread context so buf_biodone(bp) can acquire mutexes safely.
 */
static void
hc_completion_thread(__unused void *parm, __unused wait_result_t wr)
{
	thread_set_thread_name(current_thread(), "ufs-completion");

	for (;;) {
		assert_wait((event_t)&hc_completion_event, THREAD_UNINT);
		if (hc_dead || hc_closed) {
			clear_wait(current_thread(), THREAD_AWAKENED);
			break;
		}
		if (os_atomic_load(&hc_pending_slots, acquire) != 0) {
			clear_wait(current_thread(), THREAD_AWAKENED);
		} else {
			thread_block(THREAD_CONTINUE_NULL);
		}

		if (hc_dead || hc_closed) {
			break;
		}

		ufshc_process_completions();
	}
}

static void
ufshc_intr_arm(void)
{
	if (!hc_intr_attached) {
		return;
	}
	/* Configure UTRIACR: threshold 4 completions, 80 us timeout (2 * 40 us ticks) */
	uint32_t iacr = UTRIACR_IAEN | UTRIACR_IAPWEN | UTRIACR_CTR | UTRIACR_IACTH(4) | UTRIACR_IATOVAL(2);
	hc_write(UFSHC_UTRIACR, iacr);

	/* Enable interrupts: UTRCE | UE | UTPMS */
	uint32_t ie = UFSHC_IE_UTRCE | UFSHC_IE_UE | UFSHC_IE_UTPMS;
	hc_write(UFSHC_IE, ie);
	gic_v3_spi_unmask(UFSHC_SPI_INTID);
}

static void
ufshc_intr_disarm(void)
{
	hc_write(UFSHC_IE, 0);
	hc_write(UFSHC_UTRIACR, UTRIACR_IAPWEN | UTRIACR_CTR);
	if (hc_intr_attached) {
		gic_v3_spi_mask(UFSHC_SPI_INTID);
	}
}

static bool
ufshc_intr_init(void)
{
	/* Start dedicated high-priority completion thread */
	if (kernel_thread_start(hc_completion_thread, NULL, &hc_completion_thread_ref) != KERN_SUCCESS) {
		hc_say("ufs: native: warning: failed to start UFS completion thread\n");
		return false;
	}
	thread_deallocate(hc_completion_thread_ref);

	/*
	 * Attach GICv3 SPI interrupt (level-sensitive) but keep it masked and leave UFSHC_IE/UTRIACR
	 * untouched until ufshc_switch_in() hands the controller to this kernel's transfer list.
	 * SM8250 UEFI UFSDxe runs polled with IE=0 and waits on UFSHC_IS during ufs_native_map()'s
	 * GPT mailbox read; arming IE/ISR early steals IS.UTRCS and stalls UEFI for 20 s.
	 */
	if (gic_v3_spi_attach(UFSHC_SPI_INTID, false, ufshc_intr, NULL) != KERN_SUCCESS) {
		hc_say("ufs: native: warning: failed to attach GICv3 SPI %u\n", UFSHC_SPI_INTID);
		return false;
	}
	gic_v3_spi_mask(UFSHC_SPI_INTID);
	hc_intr_attached = true;

	hc_say("ufs: native: attached GICv3 SPI %u (armed on transfer list switch-in; 4 completions / 80 us)\n",
	    UFSHC_SPI_INTID);
	return true;
}

static void
ufshc_intr_quiesce(void)
{
	ufshc_intr_disarm();
	thread_wakeup((event_t)&hc_completion_event);
	thread_wakeup((event_t)&hc_sync_event);
}

static void
hc_watchdog(__unused void *parm, __unused wait_result_t wr)
{
	for (;;) {
		assert_wait_timeout((event_t)&hc_watchdog_event, THREAD_UNINT, 500, NSEC_PER_MSEC);
		thread_block(THREAD_CONTINUE_NULL);

		if (hc_dead || hc_closed) {
			break;
		}
		if (ufs_bw_idle_call == NULL) {
			ufshc_power_idle(NULL, NULL);
		}
		uint32_t active = os_atomic_load(&hc_active_slots, acquire);
		if (active == 0) {
			continue;
		}

		uint32_t cnr = hc_read(UFSHC_UTRLCNR);
		uint32_t db = hc_read(UFSHC_UTRLDBR);
		uint32_t unwoken = active & (cnr | ~db);
		if (unwoken != 0) {
			os_atomic_or(&hc_pending_slots, unwoken, release);
			thread_wakeup((event_t)&hc_completion_event);
		}

		if ((active & db) != 0) {
			for (uint32_t i = 1; i <= hc_nslots; i++) {
				if ((active & db & (1u << i)) && hc_slots[i].start_time != 0) {
					if (hc_us_since(hc_slots[i].start_time) > TIMEOUT_MS * 1000ULL) {
						/* Re-check hardware registers before declaring fatal timeout */
						cnr = hc_read(UFSHC_UTRLCNR);
						db = hc_read(UFSHC_UTRLDBR);
						if ((db & (1u << i)) == 0 || (cnr & (1u << i)) != 0) {
							os_atomic_or(&hc_pending_slots, (1u << i), release);
							thread_wakeup((event_t)&hc_completion_event);
							continue;
						}
						hc_say("ufs: native: watchdog: slot %u hung past %u s (DBR %08x, CNR %08x, IS %08x, HCS %08x)\n",
						    i, TIMEOUT_MS / 1000, db, cnr, hc_read(UFSHC_IS), hc_read(UFSHC_HCS));
						hc_off();
						break;
					}
				}
			}
		}
	}
}

#endif /* _ANNIBALE_UFSHC_INTR_INC_ */
