/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* What the example has of its own: text on the first serial port, and an end. */
#include "pc.h"

#define COM1	0x3F8

void
print(const char *text)
{
	while (*text) {
		while (!(in8(COM1 + 5) & 0x20))		/* room for one more */
			;
		out8(COM1, (uint8_t)*text++);
	}
}

void
end(int failed)
{
	out8(0xF4, (uint8_t)failed);	/* QEMU's isa-debug-exit. On a PC nothing is there. */
	for (;;)
		__asm__ __volatile__("cli; hlt");
}
