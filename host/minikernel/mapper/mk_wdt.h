/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * A udi_x_wdt client for drop-in groups: wdtmap_mk.c. The lines
 *	meta wdt
 *	mapper wdt "-I$T/meta/wdt"
 * in a group's build.sh bind it to every watchdog driver. Operations, flags
 * and capabilities are those of udi_x_wdt.h.
 */
#ifndef MK_WDT_H
#define MK_WDT_H

#define MK_WDT_UNITS	4	/* watchdogs bound at the same time */
#define MK_WDT_SLOTS	12	/* requests in flight on each */

struct mk_wdt_info {		/* from bind_ack */
	unsigned max_req, caps, flags, boot_status;
	unsigned min_ms, max_ms, step_ms, timeout_ms;
};

struct mk_wdt_result {		/* from ctrl_ack */
	unsigned status;	/* the UDI status, or one of these */
#define MK_WDT_FAILED	0xFFFFFFFFU	/* not accepted */
#define MK_WDT_TIMEOUT	0xFFFFFFFEU	/* no answer in time */
	unsigned flags, boot_status, timeout_ms, left_ms;
};

int	mk_wdt_units(void);		/* bound now; units are 0, 1, ... */
/* What the driver said at bind. 0: no such unit. Stays valid after unbind. */
int	mk_wdt_info(int unit, struct mk_wdt_info *info);

/* Send a UDI_X_WDT_* request. -1: no such unit, or the slot is in use. */
int	mk_wdt_start(int unit, int slot, unsigned op, unsigned ms);
/* 1 and the result once the slot's request was answered. Frees the slot. */
int	mk_wdt_done(int unit, int slot, struct mk_wdt_result *result);
/* One request in slot 0, start to end. Waits up to 5 s. Returns the status.
 * After a timeout the slot stays in use until mk_wdt_done() takes it. */
unsigned mk_wdt(int unit, unsigned op, unsigned ms, struct mk_wdt_result *result);

/*
 * At unbind the client sends STOP first, where the driver has CAP_STOP, and
 * reports a failure of it. With keep set it leaves the watchdog as it is, and
 * unanswered requests are the driver's to terminate.
 */
void	mk_wdt_keep(int unit, int keep);

/* Have the management agent suspend (0) or resume (1) the unit's driver.
 * Returns the driver's status. A suspended driver answers no requests. An
 * unbind while suspended sends no STOP. */
unsigned mk_wdt_power(int unit, int resume);

#endif
