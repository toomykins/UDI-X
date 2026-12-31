/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* What this adapter adds to udikit.h: the keys of a keyboard. */
#ifndef KIT_KEYS_H
#define KIT_KEYS_H

struct kit_key {
	unsigned usage;			/* the place of the key: 4 is A, 40 is Enter. HID page 7 */
	int down;			/* 1: pressed, 0: released. There is no repeat */
	char text;			/* the character, for a US keyboard, or 0 if it has none */
};
/* The next key that was pressed or released since the last call. It does not wait.
 * 1: there was one, 0: there was none, KIT_NONE: there is no keyboard. */
int kit_key_read(struct kit_key *key);

#endif
