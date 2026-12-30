/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */
#ifndef MK_INPUT_H
#define MK_INPUT_H

/* Single-threaded input queue. A device gets a fresh ID on each bind. */
enum mk_input_type { MK_ATTACH, MK_REPORT, MK_REMOVE };
struct mk_input {
	enum mk_input_type type;
	unsigned id, keyboard;
	unsigned page, usage;
	int value;
	unsigned flags;		/* of a report: MK_INPUT_REL, MK_INPUT_ABS */
};

/* The values of UDI_X_INPUT_REL and UDI_X_INPUT_ABS. */
#define MK_INPUT_REL 1
#define MK_INPUT_ABS 2

/* 1 for an event, 0 if empty, -1 if the stream lost events. */
int mk_input_read(struct mk_input *event);

#endif
