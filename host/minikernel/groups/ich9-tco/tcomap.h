/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */
#ifndef TCOMAP_H
#define TCOMAP_H

/* The group's udi_x_wdt client, for one watchdog. The driver's max_req is 8. */
#define TCO_SLOTS	10

struct tco_info {		/* the driver's bind ack */
	unsigned max_req, caps, flags, boot_status;
	unsigned min_ms, max_ms, step_ms, timeout_ms;
};
struct tco_result {
	unsigned status;	/* the UDI status */
	unsigned flags, boot_status, timeout_ms, left_ms;
};

/* 0 if no client is bound. */
int tco_info(struct tco_info *info);
/* Send request op (UDI_X_WDT_*) in a free slot. 0 if sent, else -1. */
int tco_start(int slot, unsigned op, unsigned ms);
/* 1 and the result once the driver has answered, else 0. */
int tco_done(int slot, struct tco_result *result);
/* Have the management agent suspend or resume the driver. Returns its status. */
unsigned tco_power(int resume);
/* Unload the driver, load it again and bind it. Returns the bind status. */
unsigned tco_reload(void);

#endif
