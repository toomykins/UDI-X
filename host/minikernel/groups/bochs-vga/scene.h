/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* Drawing for the display tests. Whatever goes to a screen is also announced
 * on the console ("DRAW: ..."). scene.py draws the same into its own copy of
 * the picture, and compares that with a screendump when the guest asks. */
#ifndef SCENE_H
#define SCENE_H

#define UDI_VERSION	0x101
#include <udi.h>
#include "group.h"
#include "mk_udi.h"
#include "screen.h"

#define XRGB	UDI_X_DISPLAY_FMT_XRGB8888
#define R565	UDI_X_DISPLAY_FMT_RGB565
#define BANDS	(1U << 18)		/* bytes per flush */

typedef struct {
	const char *id;			/* QEMU's -device id */
	int	unit;
	const mk_pci_dev_t *pci;
	const udi_x_display_bind_cb_t *info;
	unsigned w, h, fmt, bpp;	/* the mode, bytes per pixel */
	unsigned long pitch;
	unsigned seed;			/* of the last paint() */
} scene_t;

static mk_u8 scene_buf[BANDS];

static int
is(const char *a, const char *b)
{
	unsigned long n = strlen(a);

	return n == strlen(b) && memcmp(a, b, n) == 0;
}

static void
scene_fill(mk_u8 *p, unsigned seed, unsigned long at, unsigned long n)
{
	unsigned long i;

	for (i = 0; i < n; i++)
		p[i] = mk_pattern(seed, (mk_u32)(at + i));
}

/* Flush n rectangles with size bytes from scene_buf. The UDI status. */
static unsigned
scene_flush(scene_t *s, unsigned n, const udi_x_display_rect_t *rect, unsigned long size)
{
	screen_cb_t cb;
	unsigned i;

	memset(&cb, 0, sizeof cb);
	cb.flush.n_rects = (udi_ubit8_t)n;
	for (i = 0; i < n && i < UDI_X_DISPLAY_MAX_RECTS; i++)
		cb.flush.rect[i] = rect[i];
	return screen_request(s->unit, UDI_X_DISPLAY_FLUSH_CB_NUM, &cb, scene_buf, size);
}

/* Send a rectangle of the pattern, a band of rows at a time. */
static int
paint(scene_t *s, unsigned x, unsigned y, unsigned w, unsigned h, unsigned seed)
{
	unsigned long row = (unsigned long)w * s->bpp;
	udi_x_display_rect_t r;
	unsigned at, n, st;

	mk_printf("DRAW: %s rect %u %u %u %u %u\n", s->id, x, y, w, h, seed);
	for (at = 0; at < h; at += n) {
		n = BANDS / row < h - at ? (unsigned)(BANDS / row) : h - at;
		scene_fill(scene_buf, seed, at * row, n * row);
		r.x = (udi_ubit16_t)x;
		r.y = (udi_ubit16_t)(y + at);
		r.w = (udi_ubit16_t)w;
		r.h = (udi_ubit16_t)n;
		st = scene_flush(s, 1, &r, n * row);
		if (st != UDI_OK)
			return mk_fail("%s: flush of %ux%u at %u,%u: status %x", s->id, w, n,
				       x, y + at, st);
	}
	s->seed = seed;
	return 1;
}

/* A modeset as the caller wants it. Only a success changes s. */
static unsigned
try_mode(scene_t *s, unsigned w, unsigned h, unsigned fmt, unsigned long offset,
	 unsigned long pitch)
{
	screen_cb_t cb;
	unsigned st;

	memset(&cb, 0, sizeof cb);
	cb.modeset.mode.hdisplay = cb.modeset.width = (udi_ubit16_t)w;
	cb.modeset.mode.vdisplay = cb.modeset.height = (udi_ubit16_t)h;
	cb.modeset.format = (udi_ubit8_t)fmt;
	cb.modeset.fb_offset = (udi_ubit32_t)offset;
	cb.modeset.pitch = (udi_ubit32_t)pitch;
	st = screen_request(s->unit, UDI_X_DISPLAY_MODESET_CB_NUM, &cb, 0, 0);
	if (st != UDI_OK)
		return st;
	s->w = w;
	s->h = h;
	s->fmt = fmt;
	s->bpp = fmt == XRGB ? 4 : 2;
	s->pitch = cb.modeset.pitch;
	mk_printf("DRAW: %s mode %u %u %u\n", s->id, w, h, s->bpp);
	return st;
}

static int
mode(scene_t *s, unsigned w, unsigned h, unsigned fmt, unsigned long offset,
     unsigned long pitch)
{
	unsigned st = try_mode(s, w, h, fmt, offset, pitch);

	if (st != UDI_OK)
		return mk_fail("%s: mode %ux%u: status %x", s->id, w, h, st);
	if (s->pitch < (unsigned long)w * s->bpp || (pitch != 0 && s->pitch != pitch))
		return mk_fail("%s: mode %ux%u: pitch %lu", s->id, w, h, s->pitch);
	return 1;
}

static unsigned
dark(scene_t *s)
{
	screen_cb_t cb;

	memset(&cb, 0, sizeof cb);
	cb.modeset.flags = UDI_X_DISPLAY_MODESET_OFF;
	return screen_request(s->unit, UDI_X_DISPLAY_MODESET_CB_NUM, &cb, 0, 0);
}

static unsigned
flip(scene_t *s, unsigned long offset)
{
	screen_cb_t cb;

	memset(&cb, 0, sizeof cb);
	cb.flip.fb_offset = (udi_ubit32_t)offset;
	return screen_request(s->unit, UDI_X_DISPLAY_FLIP_CB_NUM, &cb, 0, 0);
}

static unsigned
control(scene_t *s, unsigned op, unsigned value)
{
	screen_cb_t cb;

	memset(&cb, 0, sizeof cb);
	cb.ctrl.op = (udi_ubit8_t)op;
	cb.ctrl.value = value;
	return screen_request(s->unit, UDI_X_DISPLAY_CTRL_CB_NUM, &cb, 0, 0);
}

/* Is the connector there, and lit or dark as expected? */
static int
connector(scene_t *s, int active, screen_cb_t *cb, mk_u8 *edid, unsigned long size)
{
	screen_cb_t own;
	unsigned st;

	if (cb == 0)
		cb = &own;
	memset(cb, 0, sizeof *cb);
	st = screen_request(s->unit, UDI_X_DISPLAY_CONN_CB_NUM, cb, edid, size);
	if (st != UDI_OK || cb->conn.status != UDI_X_DISPLAY_CONNECTED ||
	    !(cb->conn.flags & UDI_X_DISPLAY_CONN_ACTIVE) != !active)
		return mk_fail("%s: connector: status %x, %u, flags %x, should be %s", s->id, st,
			       cb->conn.status, cb->conn.flags, active ? "lit" : "dark");
	return 1;
}

/* Ask scene.py about the screen: "shows", "blank" or another of its words. */
static int
screen_is(scene_t *s, const char *what)
{
	char text[64];
	unsigned n = 0, i;
	const char *p[3];

	p[0] = s->id; p[1] = " "; p[2] = what;
	for (i = 0; i < 3; i++)
		while (*p[i] && n < sizeof text - 1)
			text[n++] = *p[i]++;
	text[n] = 0;
	return mk_host(text, 0, 0);
}

/* A mode, filled with a pattern. */
static int
picture(scene_t *s, unsigned w, unsigned h, unsigned fmt, unsigned seed)
{
	return mode(s, w, h, fmt, 0, 0) && connector(s, 1, 0, 0, 0) &&
	       paint(s, 0, 0, w, h, seed) && screen_is(s, "shows");
}

/* One pixel with a wrong bit, which the host has to find. Then its repair. */
static int
one_pixel(scene_t *s, unsigned x, unsigned y)
{
	unsigned long at = ((unsigned long)y * s->w + x) * s->bpp;
	udi_x_display_rect_t r;
	unsigned st;

	r.x = (udi_ubit16_t)x;
	r.y = (udi_ubit16_t)y;
	r.w = r.h = 1;
	scene_fill(scene_buf, s->seed, at, s->bpp);
	scene_buf[1] ^= 0x08;			/* a bit of green in both formats */
	st = scene_flush(s, 1, &r, s->bpp);
	mk_printf("DRAW: %s wrong %u %u\n", s->id, x, y);
	if (st != UDI_OK || !screen_is(s, "differs"))
		return st == UDI_OK ? 0 : mk_fail("%s: one pixel: status %x", s->id, st);
	scene_buf[1] ^= 0x08;
	st = scene_flush(s, 1, &r, s->bpp);
	return st == UDI_OK ? screen_is(s, "shows") :
	       mk_fail("%s: one pixel: status %x", s->id, st);
}

/* Four rectangles in one request. scene_buf has their pixels in this order. */
static int
rectangles(scene_t *s, unsigned seed)
{
	static const udi_x_display_rect_t r[4] = {
		{ 0, 0, 33, 7 }, { 101, 50, 1, 60 }, { 200, 8, 97, 21 }, { 13, 200, 301, 3 }
	};
	unsigned long size = 0, n;
	unsigned i, st;

	for (i = 0; i < 4; i++) {
		n = (unsigned long)r[i].w * r[i].h * s->bpp;
		scene_fill(scene_buf + size, seed + i, 0, n);
		size += n;
		mk_printf("DRAW: %s rect %u %u %u %u %u\n", s->id, r[i].x, r[i].y, r[i].w,
			  r[i].h, seed + i);
	}
	st = scene_flush(s, 4, r, size);
	return st == UDI_OK ? screen_is(s, "shows") :
	       mk_fail("%s: four rectangles: status %x", s->id, st);
}

/* n flushes at once of the same rectangles, from slot 0 on. scene_buf has the
 * pixels of all, each rectangle of each flush with the next seed. */
static int
burst(scene_t *s, unsigned n, unsigned n_rects, const udi_x_display_rect_t *rect,
      unsigned seed)
{
	unsigned long at = 0, size, one;
	screen_cb_t cb;
	unsigned i, k;

	memset(&cb, 0, sizeof cb);
	cb.flush.n_rects = (udi_ubit8_t)n_rects;
	for (k = 0; k < n; k++, at += size) {
		for (i = 0, size = 0; i < n_rects; i++, size += one) {
			cb.flush.rect[i] = rect[i];
			one = (unsigned long)rect[i].w * rect[i].h * s->bpp;
			if (at + size + one > BANDS)
				return 0;
			scene_fill(scene_buf + at + size, seed++, 0, one);
		}
		if (screen_start(s->unit, (int)k, UDI_X_DISPLAY_FLUSH_CB_NUM, &cb,
				 scene_buf + at, size) != 0)
			return 0;
	}
	return 1;
}

/* Number k of a burst is the last one that was done. */
static void
burst_shows(scene_t *s, unsigned k, unsigned n_rects, const udi_x_display_rect_t *rect,
	    unsigned seed)
{
	unsigned i;

	for (i = 0; i < n_rects; i++)
		mk_printf("DRAW: %s rect %u %u %u %u %u\n", s->id, rect[i].x, rect[i].y,
			  rect[i].w, rect[i].h, seed + k * n_rects + i);
}

/* All slots of a burst: how many ended with UDI_OK, and how many with st. */
static int
collect(scene_t *s, unsigned n, unsigned other, unsigned *ok, unsigned *with)
{
	mk_u64 end = mk_ticks + 20000;
	unsigned st;
	int k;

	*ok = *with = 0;
	for (k = 0; k < (int)n; k++) {
		while (!screen_done(s->unit, k, &st, 0, 0)) {
			if (mk_ticks > end)
				return mk_fail("%s: no answer to request %d", s->id, k);
			(void)mk_udi_run(1);
		}
		*ok += st == UDI_OK;
		*with += st == other;
	}
	return *ok + *with == n ? 1 : mk_fail("%s: %u of %u requests ended with %x or OK", s->id,
					      *ok + *with, n, other);
}

/* Flushes that must be refused. scene_buf has pixels that would show. */
static int
bad_flushes(scene_t *s, int nodata)
{
	const unsigned w = s->w, h = s->h, row = s->w * s->bpp;
	const struct { unsigned n; udi_x_display_rect_t r; unsigned long size; unsigned st; } bad[] = {
		{ 0, { 0, 0, 1, 1 }, 4, UDI_STAT_NOT_UNDERSTOOD },
		{ 5, { 0, 0, 1, 1 }, 64, UDI_STAT_NOT_UNDERSTOOD },
		{ 1, { 1, 0, (udi_ubit16_t)w, 1 }, row, UDI_STAT_NOT_UNDERSTOOD },
		{ 1, { 0, (udi_ubit16_t)(h - 1), (udi_ubit16_t)w, 2 }, 2UL * row, UDI_STAT_NOT_UNDERSTOOD },
		{ 1, { 65535, 0, 2, 1 }, 8, UDI_STAT_NOT_UNDERSTOOD },
		{ 1, { 0, 0, (udi_ubit16_t)w, 2 }, row, UDI_STAT_NOT_UNDERSTOOD },
		{ 1, { 0, 0, 0, 1 }, 4, UDI_STAT_NOT_UNDERSTOOD },
		{ 1, { 0, 0, 1, 0 }, 4, UDI_STAT_NOT_UNDERSTOOD },
		{ 1, { 0, 0, 1, 1 }, 0, (unsigned)nodata }
	};
	udi_x_display_rect_t r[5];
	unsigned i, k, st;

	scene_fill(scene_buf, 99, 0, 2UL * row);
	for (i = 0; i < sizeof bad / sizeof bad[0]; i++) {
		for (k = 0; k < 5; k++)
			r[k] = bad[i].r;
		st = scene_flush(s, bad[i].n, r, bad[i].size);
		if (st != bad[i].st)
			return mk_fail("%s: bad flush %u: status %x, not %x", s->id, i, st, bad[i].st);
	}
	return 1;
}

#endif
