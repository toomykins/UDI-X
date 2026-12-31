/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* What udi_bochs_display has to do on every device: for this group and
 * groups/vga-isa. */
#ifndef CHECKS_H
#define CHECKS_H
#include "scene.h"

#define QUEUE	8			/* the driver's max_req */

/* The EDID, read behind the driver's back, and the mode it prefers. */
static int
modes(scene_t *s, unsigned w, unsigned h)
{
	const volatile mk_u32 *regs;
	mk_u8 edid[128];
	screen_cb_t cb;
	unsigned i, st, n;

	memset(edid, 0, sizeof edid);
	if (!connector(s, 0, &cb, edid, sizeof edid))
		return 0;
	n = cb.conn.n_modes;
	if (w != 0) {
		regs = mk_mmio_map(s->pci->bar[2].base, 4096);
		for (i = 0; i < 128; i++)
			if (edid[i] != (mk_u8)(regs[i / 4] >> i % 4 * 8))
				return mk_fail("%s: EDID byte %u is %02x", s->id, i, edid[i]);
	}
	if ((cb.conn.edid_buf != 0) != (w != 0))
		return mk_fail("%s: an EDID where none should be, or none", s->id);
	memset(&cb, 0, sizeof cb);
	st = screen_request(s->unit, UDI_X_DISPLAY_MODES_CB_NUM, &cb, 0, 0);
	if (st != UDI_OK || cb.modes.total != n || cb.modes.count == 0)
		return mk_fail("%s: modes: status %x, %u of %u", s->id, st, cb.modes.count, n);
	if (w == 0)
		w = 1024, h = 768;		/* the default without an EDID */
	if (cb.modes.mode[0].hdisplay != w || cb.modes.mode[0].vdisplay != h ||
	    !(cb.modes.mode[0].flags & UDI_X_DISPLAY_MODE_PREFERRED))
		return mk_fail("%s: first mode %ux%u, flags %x", s->id, cb.modes.mode[0].hdisplay,
			       cb.modes.mode[0].vdisplay, cb.modes.mode[0].flags);
	return mk_pass("%s: %u modes, %ux%u first", s->id, n, w, h);
}

static int
still_dark(scene_t *s)
{
	udi_x_display_rect_t r = { 0, 0, 1, 1 };

	if (scene_flush(s, 1, &r, 4) != UDI_STAT_INVALID_STATE ||
	    flip(s, 0) != UDI_STAT_INVALID_STATE ||
	    control(s, UDI_X_DISPLAY_CTRL_DPMS, 0) != UDI_STAT_INVALID_STATE)
		return mk_fail("%s: a flush, flip or DPMS without a mode was not refused", s->id);
	return mk_pass("%s: flush, flip and DPMS refused without a mode", s->id);
}

/* Requests that the driver must refuse, with the picture as it was. */
static int
refusals(scene_t *s)
{
	const unsigned long vram = s->info->fb_size;
	const struct {
		unsigned w, h, fmt;
		unsigned long offset, pitch;
		unsigned st;
	} bad[] = {
		{ 640, 480, 0, 0, 0, UDI_STAT_NOT_SUPPORTED },
		{ 640, 480, 7, 0, 0, UDI_STAT_NOT_SUPPORTED },
		{ 0, 480, XRGB, 0, 0, UDI_STAT_NOT_SUPPORTED },
		{ 640, 0, XRGB, 0, 0, UDI_STAT_NOT_SUPPORTED },
		{ 644, 480, XRGB, 0, 0, UDI_STAT_NOT_SUPPORTED },
		{ s->info->max_width + 8U, 480, R565, 0, 0, UDI_STAT_NOT_SUPPORTED },
		{ 640, 480, XRGB, 0, 640 * 2, UDI_STAT_INVALID_STATE },
		{ 640, 480, XRGB, 0, 640 * 4 + 4, UDI_STAT_INVALID_STATE },
		{ 640, 480, XRGB, 2, 0, UDI_STAT_INVALID_STATE },
		{ 640, 480, XRGB, 4, 0, UDI_STAT_INVALID_STATE },
		{ 640, 480, XRGB, vram, 0, UDI_STAT_INVALID_STATE },
		{ 640, 480, XRGB, vram - 640 * 479 * 4, 0, UDI_STAT_INVALID_STATE },
		{ 640, 480, XRGB, 0, 0x3FFC0, UDI_STAT_INVALID_STATE }
	};
	screen_cb_t cb;
	unsigned i, st;

	for (i = 0; i < sizeof bad / sizeof bad[0]; i++) {
		if (bad[i].pitch == 0x3FFC0 && 0x3FFC0UL * 480 <= vram)
			continue;	/* it fits: flip_limits() has another */
		st = try_mode(s, bad[i].w, bad[i].h, bad[i].fmt, bad[i].offset, bad[i].pitch);
		if (st != bad[i].st)
			return mk_fail("%s: bad mode %u: status %x, not %x", s->id, i, st, bad[i].st);
	}
	if (!bad_flushes(s, UDI_OK))		/* no data: drawn in place */
		return 0;
	memset(&cb, 0, sizeof cb);
	cb.conn.connector = 1;
	st = screen_request(s->unit, UDI_X_DISPLAY_CONN_CB_NUM, &cb, 0, 0);
	if (st != UDI_STAT_NOT_UNDERSTOOD ||
	    control(s, UDI_X_DISPLAY_CTRL_DPMS, 4) != UDI_STAT_NOT_UNDERSTOOD ||
	    control(s, UDI_X_DISPLAY_CTRL_SET_BACKLIGHT, 1) != UDI_STAT_NOT_SUPPORTED ||
	    control(s, UDI_X_DISPLAY_CTRL_VBLANK_ON, 0) != UDI_STAT_NOT_SUPPORTED)
		return mk_fail("%s: a bad connector or control request was not refused", s->id);
	return connector(s, 1, 0, 0, 0) && screen_is(s, "shows") &&
	       mk_pass("%s: bad modes, flushes and control requests refused", s->id);
}

/* Draw in the mapped framebuffer, as a client with its own mapping does. */
static void
draw(scene_t *s, mk_u8 *fb, unsigned long offset, unsigned seed)
{
	unsigned x, y;
	mk_u32 v, at = 0;
	int k;

	for (y = 0; y < s->h; y++)
		for (x = 0; x < s->w; x++, at += 4) {
			for (v = 0, k = 3; k >= 0; k--)
				v = v << 8 | mk_pattern(seed, at + (mk_u32)k);
			*(volatile mk_u32 *)(fb + offset + y * s->pitch + x * 4) = v;
		}
	s->seed = seed;
}

/* Two buffers with padded lines. The second one starts within a line. */
static int
buffers(scene_t *s)
{
	const unsigned long pitch = 640 * 4 + 256, back = 480 * pitch + 32 * 4;
	mk_u8 *fb = mk_mmio_map(s->pci->bar[0].base, s->info->fb_size);
	unsigned st;

	if (!mode(s, 640, 480, XRGB, 0, pitch))
		return 0;
	draw(s, fb, 0, 20);
	draw(s, fb, back, 21);
	mk_printf("DRAW: %s rect 0 0 640 480 20\n", s->id);
	if (!screen_is(s, "shows"))
		return 0;
	st = flip(s, back);
	if (st != UDI_OK)
		return mk_fail("%s: flip: status %x", s->id, st);
	mk_printf("DRAW: %s rect 0 0 640 480 21\n", s->id);
	/* and flushed pixels follow the flip */
	return screen_is(s, "shows") && rectangles(s, 22) &&
	       mk_pass("%s: drawn in two mapped buffers of %lu-byte lines", s->id, pitch);
}

/* The device moves offsets that it does not like, without a word. */
static int
flip_limits(scene_t *s)
{
	const unsigned long lines = s->info->fb_size / s->pitch;
	const unsigned long last = (lines - s->h) * s->pitch;
	unsigned st;

	if ((st = flip(s, last + s->pitch)) != UDI_STAT_INVALID_STATE ||
	    (st = flip(s, 65 * 4)) != UDI_STAT_INVALID_STATE ||
	    (st = flip(s, 2)) != UDI_STAT_INVALID_STATE ||
	    (st = flip(s, 0xFFFFFF00UL)) != UDI_STAT_INVALID_STATE)
		return mk_fail("%s: flip out of bounds: status %x", s->id, st);
	if (lines - s->h > 12000) {
		/* 64 MiB have room for these, but the VGA stops at line 12000
		 * and at lines of 16000 pixels. */
		st = flip(s, 12001 * s->pitch);
		if (st != UDI_STAT_NOT_SUPPORTED)
			return mk_fail("%s: flip to line 12001: status %x", s->id, st);
		st = try_mode(s, 640, 480, XRGB, 0, 16016 * 4);
		if (st != UDI_STAT_NOT_SUPPORTED)
			return mk_fail("%s: lines of 16016 pixels: status %x", s->id, st);
	}
	return connector(s, 1, 0, 0, 0) && screen_is(s, "shows") &&
	       mk_pass("%s: flips out of bounds refused, the picture stays", s->id);
}

static int
power(scene_t *s)
{
	unsigned st = control(s, UDI_X_DISPLAY_CTRL_DPMS, 3);

	if (st != UDI_OK)
		return mk_fail("%s: DPMS off: status %x", s->id, st);
	if (!connector(s, 0, 0, 0, 0) || !screen_is(s, "blank"))
		return 0;
	st = control(s, UDI_X_DISPLAY_CTRL_DPMS, 0);
	if (st != UDI_OK)
		return mk_fail("%s: DPMS on: status %x", s->id, st);
	return connector(s, 1, 0, 0, 0) && screen_is(s, "shows") &&
	       mk_pass("%s: DPMS off is black, on is the same picture", s->id);
}

/* Columns of single pixels: each row is a register script entry of its own, so
 * a flush takes more of the driver's steps than UDI runs without a break. Then
 * the driver sees the requests behind it, which screen_hold() has collected. */
#define COLUMNS	4
static const udi_x_display_rect_t columns[COLUMNS] = {
	{ 8, 0, 1, 768 }, { 10, 0, 1, 768 }, { 500, 0, 1, 768 }, { 1023, 0, 1, 768 }
};

/* The queue takes max_req requests in order. More are turned away. */
static int
queue(scene_t *s)
{
	unsigned ok, busy;

	if (!picture(s, 1024, 768, XRGB, 39))
		return 0;
	if (!screen_hold(s->unit) || !burst(s, QUEUE + 3, COLUMNS, columns, 40))
		return mk_fail("%s: queue: not sent", s->id);
	mk_udi_run(20);
	screen_release();
	if (!collect(s, QUEUE + 3, UDI_STAT_BUSY, &ok, &busy))
		return 0;
	if (ok != QUEUE)
		return mk_fail("%s: queue: %u requests done, %u turned away", s->id, ok, busy);
	burst_shows(s, QUEUE - 1, COLUMNS, columns, 40);
	return screen_is(s, "shows") &&
	       mk_pass("%s: %u flushes at once in order, %u turned away", s->id, ok, busy);
}

static int
off(scene_t *s)
{
	unsigned st = dark(s);

	if (st != UDI_OK || flip(s, 0) != UDI_STAT_INVALID_STATE)
		return mk_fail("%s: mode off: status %x, or a flip afterwards", s->id, st);
	return connector(s, 0, 0, 0, 0) && screen_is(s, "blank") &&
	       mk_pass("%s: the screen is off", s->id);
}

/* Unbind with a full queue. The flush in progress ends, the others are
 * terminated. The picture stays, for the next console. */
static int
unbind(scene_t *s, unsigned seed)
{
	unsigned long heap = mk_udi_heap_used();
	unsigned ok, stopped;
	int before = mk_bound("bochsfb");

	if (!picture(s, 1024, 768, XRGB, seed))
		return 0;
	if (!screen_hold(s->unit) || !burst(s, QUEUE, COLUMNS, columns, seed))
		return mk_fail("%s: unbind: not sent", s->id);
	mk_udi_run(20);
	if (!mk_unbind_start("bochsfb"))
		return mk_fail("%s: unbind did not start", s->id);
	mk_udi_run(20);
	screen_release();
	if (!mk_wait(mk_unbind_done, 5000) || mk_bound("bochsfb") != before - 1)
		return mk_fail("%s: unbind did not finish", s->id);
	if (!collect(s, QUEUE, UDI_STAT_TERMINATED, &ok, &stopped))
		return 0;
	if (ok != 1)
		return mk_fail("%s: unbind: %u flushes done, %u terminated", s->id, ok, stopped);
	if (mk_udi_heap_used() + 16384 > heap)
		return mk_fail("%s: unbind: heap %lu -> %lu", s->id, heap,
			       mk_udi_heap_used());
	burst_shows(s, 0, COLUMNS, columns, seed);
	return screen_is(s, "shows") &&
	       mk_pass("%s unbound: %u flush done, %u terminated, the picture stays", s->id, ok,
		       stopped);
}

#endif
