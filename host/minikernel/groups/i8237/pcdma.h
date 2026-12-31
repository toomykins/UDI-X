/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * Two devices that use ISA DMA, a floppy controller and a Sound Blaster 16,
 * worked by their ports, for tests of the DMA controller's driver. The file
 * that includes this defines before:
 *	static void pc_out(unsigned port, unsigned value);
 *	static unsigned pc_in(unsigned port);
 *	static void pc_pause(void);		about a millisecond
 * Every function that can fail returns 0 then.
 */
#ifndef PCDMA_H
#define PCDMA_H

#define PC_TRIES	2000

static int
pc_until(unsigned port, unsigned mask, unsigned value)
{
	int i;

	for (i = 0; i < PC_TRIES; i++) {
		if ((pc_in(port) & mask) == value)
			return 1;
		pc_pause();
	}
	return 0;
}

/* ---- floppy controller, drive 0, a 1.44 MB disk of 18 sectors ---- */

#define FD_CYLINDER	18432u		/* bytes on both heads */

static int
fd_put(unsigned value)
{
	if (!pc_until(0x3F4, 0xC0, 0x80))
		return 0;
	pc_out(0x3F5, value);
	return 1;
}

static int
fd_get(unsigned char *p, int n)
{
	for (; n > 0; n--) {
		if (!pc_until(0x3F4, 0xC0, 0xC0))
			return 0;
		*p++ = (unsigned char)pc_in(0x3F5);
	}
	return 1;
}

/* Reset, motor on, DMA mode, and go to cylinder 0. */
static int
fd_start(void)
{
	unsigned char st[2];
	int i;

	pc_out(0x3F2, 0);
	pc_pause();
	pc_out(0x3F2, 0x1C);
	pc_pause();
	pc_out(0x3F7, 0);
	for (i = 0; i < 4; i++)
		if (!fd_put(8) || !fd_get(st, 2))
			return 0;
	if (!fd_put(3) || !fd_put(0xAF) || !fd_put(2) || !fd_put(7) || !fd_put(0))
		return 0;
	pc_pause();
	return fd_put(8) && fd_get(st, 2) && (st[0] & 0xE0) == 0x20 && st[1] == 0;
}

/* Begin at the first sector of the first cylinder. Goes on to head 1 after
 * sector last of head 0, until the DMA controller says that it is enough. */
static int
fd_command(int write, unsigned last)
{
	return fd_put(write ? 0xC5 : 0xE6) && fd_put(0) && fd_put(0) && fd_put(0) &&
	       fd_put(1) && fd_put(2) && fd_put(last) && fd_put(27) && fd_put(0xFF);
}

/* The interrupt code of the command: 0 is success. -1: no result */
static int
fd_result(void)
{
	unsigned char st[7];

	return fd_get(st, 7) ? st[0] >> 6 : -1;
}

/* ---- Sound Blaster 16 at base ---- */

static int
sb_put(unsigned base, unsigned value)
{
	if (!pc_until(base + 0xC, 0x80, 0))
		return 0;
	pc_out(base + 0xC, value);
	return 1;
}

static int
sb_reset(unsigned base)
{
	pc_out(base + 6, 1);
	pc_pause();
	pc_out(base + 6, 0);
	return pc_until(base + 0xE, 0x80, 0x80) && (pc_in(base + 0xA) & 0xFF) == 0xAA;
}

/* Play mono samples at 44100 Hz, one block or again and again. */
static int
sb_play(unsigned base, int wide, int again, unsigned bytes)
{
	unsigned count = (bytes >> wide) - 1;

	return sb_put(base, 0xD1) && sb_put(base, 0x41) && sb_put(base, 44100 >> 8) &&
	       sb_put(base, 44100 & 0xFF) &&
	       sb_put(base, (wide ? 0xB0u : 0xC0u) | (again ? 4u : 0)) &&
	       sb_put(base, wide ? 0x10 : 0) && sb_put(base, count & 0xFF) &&
	       sb_put(base, count >> 8);
}

/* Has the block ended? Clears that. */
static int
sb_ended(unsigned base, int wide)
{
	pc_out(base + 4, 0x82);
	if ((pc_in(base + 5) >> wide & 1) == 0)
		return 0;
	(void)pc_in(base + 0xE + (wide != 0));
	return 1;
}

#endif
