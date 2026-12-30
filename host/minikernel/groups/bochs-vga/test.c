/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* The standard VGA in its variants through udi_bochs_display. scene.h draws,
 * and scene.py compares every pixel with a screendump. */
#include "scene.h"

#define QUEUE	8			/* the driver's max_req */

static const char *const ids[] = { "vga", "secondary", "bochs" };	/* slots 16 to 18 */

/* The display in this slot, bound to the client. */
static int
open_display(scene_t *s, unsigned slot)
{
	const udi_x_display_bind_cb_t *i;

	memset(s, 0, sizeof *s);
	s->id = ids[slot - 16];
	s->pci = mk_pci_find(slot << 3);
	if (!s->pci || !(i = s->info = screen_find(slot << 3, &s->unit)))
		return mk_fail("%s: no driver is bound to slot %u", s->id, slot);
	if (s->pci->vendor != 0x1234 || s->pci->device != 0x1111 || s->pci->cls != 3 ||
	    s->pci->sub != (slot == 16 ? 0 : 0x80) || i->vendor_id != 0x1234 ||
	    i->device_id != 0x1111 || i->fb_regset != 0 || i->fb_offset != 0 ||
	    i->fb_size != s->pci->bar[0].size || i->n_connectors != 1 || i->max_req != QUEUE ||
	    i->caps != (UDI_X_DISPLAY_CAP_FB_MAPPABLE | UDI_X_DISPLAY_CAP_FLUSH_DATA |
			UDI_X_DISPLAY_CAP_FLIP) ||
	    i->formats != (UDI_X_DISPLAY_FMT_MASK(XRGB) | UDI_X_DISPLAY_FMT_MASK(R565)))
		return mk_fail("%s: class %x %x, caps %x, formats %x, %u bytes of %lu", s->id,
			       s->pci->cls, s->pci->sub, i->caps, i->formats, i->fb_size,
			       s->pci->bar[0].size);
	return mk_pass("%s bound: class 03%02x, %u KiB, max %ux%u", s->id, s->pci->sub,
		       i->fb_size >> 10, i->max_width, i->max_height);
}

/* The EDID, read behind the driver's back, and the mode it prefers. */
static int
modes(scene_t *s, unsigned w, unsigned h)
{
	const volatile mk_u32 *regs = mk_mmio_map(s->pci->bar[2].base, 4096);
	mk_u8 edid[128];
	screen_cb_t cb;
	unsigned i, st, n;

	memset(edid, 0, sizeof edid);
	if (!connector(s, 0, &cb, edid, sizeof edid))
		return 0;
	n = cb.conn.n_modes;
	if (w != 0)
		for (i = 0; i < 128; i++)
			if (edid[i] != (mk_u8)(regs[i / 4] >> i % 4 * 8))
				return mk_fail("%s: EDID byte %u is %02x", s->id, i, edid[i]);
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

/* 3840 pixels are more than the driver copies at a time. Parts of the picture
 * will do: the rest of the video memory is still black. */
static int
wide(scene_t *s)
{
	return mode(s, 3840, 2160, XRGB, 0, 0) && paint(s, 0, 0, 3840, 5, 1) &&
	       paint(s, 3, 1000, 3801, 40, 2) && paint(s, 0, 2158, 3840, 2, 3) &&
	       screen_is(s, "shows") && mk_pass("%s: rows of 3840 pixels", s->id);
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

/* The queue takes max_req requests in order. More are turned away. */
static int
queue(scene_t *s)
{
	unsigned ok, busy;

	if (!burst(s, QUEUE, 200, 40, 40))
		return mk_fail("%s: queue: not sent", s->id);
	if (!collect(s, QUEUE, UDI_STAT_BUSY, &ok, &busy))
		return 0;
	if (ok != QUEUE)
		return mk_fail("%s: %u of %u queued requests turned away", s->id, busy, QUEUE);
	mk_printf("DRAW: %s rect 8 9 200 40 %u\n", s->id, 40 + QUEUE - 1);
	return screen_is(s, "shows") && mk_pass("%s: %u flushes at once, in order", s->id, QUEUE);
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

/* Unbind right after a burst. Register access is synchronous in this host, so
 * the driver has normally done every flush before the unbind reaches it. What
 * counts is that each request is answered, once. The picture stays, for the
 * next console. */
static int
unbind(scene_t *s, unsigned seed)
{
	unsigned long heap = mk_udi_heap_used();
	unsigned ok, stopped;
	int before = mk_bound("bochsfb");

	if (!picture(s, 640, 480, XRGB, seed))
		return 0;
	if (!burst(s, 6, 100, 100, seed) || !mk_unbind_start("bochsfb"))
		return mk_fail("%s: unbind did not start", s->id);
	if (!mk_wait(mk_unbind_done, 5000) || mk_bound("bochsfb") != before - 1)
		return mk_fail("%s: unbind did not finish", s->id);
	if (!collect(s, 6, UDI_STAT_TERMINATED, &ok, &stopped))
		return 0;
	if (mk_udi_heap_used() + 16384 > heap)
		return mk_fail("%s: unbind: heap %lu -> %lu", s->id, heap,
			       mk_udi_heap_used());
	/* What was drawn before the unbind is there, so repeat it. */
	if (ok != 0)
		mk_printf("DRAW: %s rect 8 9 100 100 %u\n", s->id, seed + ok - 1);
	return screen_is(s, "shows") &&
	       mk_pass("%s unbound: %u flushes done, %u terminated, the picture stays", s->id, ok,
		       stopped);
}

/* Three devices and three modes at the same time. */
static void
three(void)
{
	static scene_t s[3];
	int k;

	for (k = 0; k < 3; k++)
		if (!open_display(&s[k], 16 + (unsigned)k))
			return;
	if (!picture(&s[0], 800, 600, XRGB, 1) || !picture(&s[1], 640, 480, R565, 2) ||
	    !picture(&s[2], 1024, 768, XRGB, 3))
		return;
	for (k = 0; k < 3; k++)
		if (!rectangles(&s[k], 10 * (unsigned)k + 10))
			return;
	for (k = 0; k < 3; k++)
		if (!screen_is(&s[k], "shows"))
			return;
	mk_pass("three displays with their own modes");
	/* One goes. The others keep their pictures and still draw. */
	if (!unbind(&s[0], 50))
		return;
	(void)(rectangles(&s[1], 60) && rectangles(&s[2], 70) && screen_is(&s[0], "shows") &&
	       mk_pass("the other two still draw") && queue(&s[2]));
}

static void
test(void)
{
	const char *v = mk_variant();
	int second = is(v, "secondary"), bare = is(v, "bare");
	static scene_t s;
	unsigned w = 1152, h = 864;

	mk_udi_report();
	if (is(v, "nommio")) {
		if (mk_bound("screenmap") != 0)
			mk_fail("a display without registers was bound");
		else
			mk_pass("a VGA without its register BAR is left alone");
		return;
	}
	if (is(v, "three")) {
		three();
		return;
	}
	if (second)
		w = 3840, h = 2160;
	if (bare)
		w = h = 0;
	if (!open_display(&s, second ? 17 : 16) || !modes(&s, w, h))
		return;
#ifdef __x86_64__
	/* SeaBIOS has run the VGA BIOS: the driver starts from text mode. */
	if (!second && !bare && !screen_is(&s, "text"))
		return;
#endif
	if (!still_dark(&s) || (second && !wide(&s)))
		return;
	if (second || bare)
		w = 1024, h = 768;
	(void)(picture(&s, w, h, XRGB, 4) && mk_pass("%s: %ux%u in 32 bits", s.id, w, h) &&
	       one_pixel(&s, 321, 123) && rectangles(&s, 5) &&
	       mk_pass("%s: single pixels and four rectangles at once", s.id) && refusals(&s) &&
	       picture(&s, 800, 600, R565, 9) && one_pixel(&s, 799, 599) && rectangles(&s, 10) &&
	       mk_pass("%s: 800x600 in 16 bits", s.id) && buffers(&s) && flip_limits(&s) &&
	       power(&s) && queue(&s) && off(&s) && unbind(&s, 30));
}

MK_GROUP = { .name = "bochs-vga", .test = test, .use = "bochsfb", .skip = "displaymap" };
