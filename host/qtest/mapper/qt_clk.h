/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */
#ifndef QT_CLK_H
#define QT_CLK_H

/* Test client for the consumer slots of one clock and reset controller,
 * "client clk". Each slot is a consumer of its own, with one call at a time.
 * The slot is the provider's attribute x_res_slot. */
#define QT_RES_SLOTS	4
enum qt_res_kind { QT_CLK, QT_RESET };

/* One entry of a grant: the consumer's index for the provider's number. */
struct qt_res_spec {
	unsigned index, cells, number;
};
struct qt_res_answer {
	unsigned status;		/* the UDI status */
	unsigned state;
	unsigned rate;			/* clocks only */
};

/* Whether a consumer is bound to the slot. */
int qt_res_bound(enum qt_res_kind kind, unsigned slot);

/* 0 if queued, else -1. The operations are UDI_X_CLK_OP_* or
 * UDI_X_RESET_OP_*. A detach may follow a request that is still out. */
int qt_res_attach(enum qt_res_kind kind, unsigned slot, const struct qt_res_spec *spec, unsigned count);
int qt_res_detach(enum qt_res_kind kind, unsigned slot);
int qt_res_start(enum qt_res_kind kind, unsigned slot, unsigned op, unsigned index, unsigned rate);
/* 1 and the answer once all calls of the slot have completed, else 0. The
 * answer is that of the last request or attach. */
int qt_res_done(enum qt_res_kind kind, unsigned slot, struct qt_res_answer *answer);

#endif
