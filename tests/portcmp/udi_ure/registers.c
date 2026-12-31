/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* How requests to an RTL8152/8153 name registers, from ure_read_*, ure_write_*
 * and ure_ocp_reg_* of OpenBSD's if_ure.c. */
#include "usb.h"

int pc_usb_decode(const uint8_t setup[8], const uint8_t *data, struct pc_usb_register *r)
{
	unsigned value = setup[2] | setup[3] << 8, size = setup[6] | setup[7] << 8, i;
	unsigned first = setup[4] & 15, last = setup[4] >> 4;
	static uint32_t window;			/* PLA_OCP_GPHY_BASE */
	static int fresh;			/* nothing else since it was written */
	uint64_t run;

	if (setup[1] != 5 || (setup[0] != 0x40 && setup[0] != 0xc0) || setup[5] > 1 || (value & 3) ||
	    (size & 3) || !size || size > 64)
		return 0;
	if (setup[0] == 0xc0 ? setup[4] != 0 : !first || !last || (size == 4 && first != last))
		return 0;
	r->space = pc_space(setup[5] ? "PLA" : "USB");
	r->address = value;
	/* The byte enables count for the first and the last four bytes. */
	r->enabled = size == 64 ? ~0ull : (1ull << size) - 1;
	for (i = 0; i < 4 && setup[0] == 0x40; i++) {
		if (!(first >> i & 1))
			r->enabled &= ~(1ull << i);
		if (!(last >> i & 1))
			r->enabled &= ~(1ull << (size - 4 + i));
	}
	for (run = r->enabled; run && !(run & 1); run >>= 1)
		;
	if (!run || run & (run + 1))
		return 0;
	if (setup[5] && value == 0xe86c && setup[0] == 0x40 && size == 4) {
		if (first != 3)
			return 0;
		window = (uint32_t)(data[0] | data[1] << 8);
		fresh = 1;
		r->quiet = 1;			/* part of the PHY access that follows */
	} else if (setup[5] && value >= 0xb000 && value < 0xc000) {
		r->space = pc_space("PHY");
		r->address = (window & 0xf000) | (value & 0xfff);
		/* The original writes the window before each access. The port does
		 * so once for a row of accesses to one register, but never relies
		 * on what an earlier step has left there. */
		if (!fresh)
			pc_log("! a PHY access through a window from before");
	} else {
		fresh = 0;
	}
	return 1;
}
