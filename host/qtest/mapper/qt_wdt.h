/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */
#ifndef QT_WDT_H
#define QT_WDT_H

/* Test client for one watchdog, "client wdt". One request at a time. */
struct qt_wdt_state {
	unsigned status;		/* the UDI status of the request */
	unsigned running;
	unsigned timeout_ms;
	int left_ms;			/* -1: the hardware does not tell */
	unsigned boot_status;		/* UDI_X_WDT_BOOT_* */
};
struct qt_wdt_info {
	unsigned caps, min_ms, max_ms, step_ms, running, boot_status;
};

/* What the driver said at bind, or NULL while no client is bound. */
const struct qt_wdt_info *qt_wdt_info(void);

/* op is UDI_X_WDT_*. 0 if queued, else -1. */
int qt_wdt_start(unsigned op, unsigned timeout_ms);
/* 1 and the answer once the request has completed, else 0. */
int qt_wdt_done(struct qt_wdt_state *state);

#endif
