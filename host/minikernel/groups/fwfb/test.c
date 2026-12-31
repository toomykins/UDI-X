/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* A framebuffer that is set up already, through udi_fwfb. scene.h draws, and
 * scene.py compares every pixel with a screendump. The plain boot has framebuffers
 * that this kernel makes itself, with guard areas around them. In the variants uefi
 * and bios the firmware made it. */
#include "scene.h"
#include "agent.h"
#include "fwfb.h"
#include "fwfb_desc.h"

#define DRIVER		"udi_fwfb"
#define NATIVE		"bochsfb"		/* the driver of the same device */
#define QUEUE		8			/* max_req of udi_fwfb */
#define NONE		0xFFFFFFFFU

static scene_t s = { .id = "fb" };
static mk_fb_t now;				/* what the bus describes */
static bochs_t bochs;

/* ---- the bus ------------------------------------------------------------------------ */

/* Describe a framebuffer and have the bus look again. 1 if the driver is bound. */
int
bind_fb(const mk_fb_t *fb, const void *tree)
{
	unsigned st;

	agent_unload("plat_map");
	mk_plat_fb(fb, tree);
	st = mk_load("plat_map");
	if (st != UDI_OK)
		return mk_fail("%s: the bus: status %x", s.id, st);
	return mk_bound(DRIVER) == 1;
}

static int
open_display(void)
{
	const mk_plat_dev_t *d = mk_plat_by_compatible("simple-framebuffer", 0);
	const udi_x_display_bind_cb_t *i;
	int native = now.bpp == 16 || (now.bpp == 32 && now.blue == 0xFF);
	unsigned long pitch, used;
	screen_cb_t cb;
	unsigned st;

	s.info = i = d ? screen_find(d->bdf, &s.unit) : 0;
	if (!i)
		return mk_fail("%s: no driver is bound", s.id);
	s.fmt = now.bpp == 16 ? R565 : XRGB;
	s.bpp = now.bpp == 16 ? 2 : 4;
	pitch = native ? now.stride : now.width * 4;
	used = (unsigned long)now.stride * (now.height - 1) + now.width * (now.bpp / 8);
	if (i->caps != (UDI_X_DISPLAY_CAP_FLUSH_DATA |
			(native ? UDI_X_DISPLAY_CAP_FB_MAPPABLE : 0)) ||
	    i->formats != UDI_X_DISPLAY_FMT_MASK(s.fmt) || i->fb_size != used ||
	    i->fb_offset != 0 || i->fb_regset != (native ? 0 : UDI_X_DISPLAY_NO_REGSET) ||
	    i->max_req != QUEUE || i->max_width != now.width ||
	    i->max_height != now.height || i->pitch_align != pitch || i->n_connectors != 1)
		return mk_fail("%s: caps %x, formats %x, %u bytes, %ux%u, pitch %u", s.id, i->caps,
			       i->formats, i->fb_size, i->max_width, i->max_height, i->pitch_align);
	if (!connector(&s, 1, &cb, 0, 0))
		return 0;
	if (cb.conn.n_modes != 1 || cb.conn.edid_buf)
		return mk_fail("%s: %u modes, or an EDID", s.id, cb.conn.n_modes);
	memset(&cb, 0, sizeof cb);
	st = screen_request(s.unit, UDI_X_DISPLAY_MODES_CB_NUM, &cb, 0, 0);
	if (st != UDI_OK || cb.modes.count != 1 || cb.modes.total != 1 ||
	    cb.modes.mode[0].hdisplay != now.width || cb.modes.mode[0].vdisplay != now.height ||
	    !(cb.modes.mode[0].flags & UDI_X_DISPLAY_MODE_PREFERRED))
		return mk_fail("%s: modes: status %x, %u of %u", s.id, st, cb.modes.count,
			       cb.modes.total);
	memset(&cb, 0, sizeof cb);
	cb.modes.start = 1;
	st = screen_request(s.unit, UDI_X_DISPLAY_MODES_CB_NUM, &cb, 0, 0);
	if (st != UDI_OK || cb.modes.count != 0 || cb.modes.total != 1)
		return mk_fail("%s: modes from 1: status %x, %u", s.id, st, cb.modes.count);
	return mode(&s, now.width, now.height, s.fmt, 0, 0) &&
	       (s.pitch == pitch ? 1 : mk_fail("%s: pitch %lu", s.id, s.pitch));
}

/* ---- the memory, without the driver ----------------------------------------------------- */

/* All of it, with the picture somewhere inside */
static volatile mk_u32 *area;
static unsigned long words;

static int
in_picture(unsigned long word)
{
	unsigned long at = (mk_uptr)&area[word];

	return at >= now.base && (at - now.base) / now.stride < now.height &&
	       (at - now.base) % now.stride < now.width * (now.bpp / 8);
}

static mk_u32
guard_word(unsigned long i)
{
	return ((mk_u32)i * 2654435761U) ^ 0x5AA5C33CU;
}

/* A pattern everywhere but in the picture: in front of it, behind it and at the end
 * of each line */
static void
guard_fill(void)
{
	unsigned long i;

	for (i = 0; i < words; i++)
		if (!in_picture(i))
			area[i] = guard_word(i);
}

static int
guard_holds(const char *when)
{
	unsigned long i, bad = 0, first = 0, n = 0;

	for (i = 0; i < words; i++) {
		if (in_picture(i))
			continue;
		n++;
		if (area[i] != guard_word(i) && bad++ == 0)
			first = i;
	}
	return bad ? mk_fail("%s: %s: %lu words outside the picture have changed, first %lx",
			     s.id, when, bad, 4 * first) :
	       n == 0 ? mk_fail("%s: %s: no guard area", s.id, when) : 1;
}

static mk_u64
sum(void)
{
	mk_u64 v = 0;
	unsigned long i;

	for (i = 0; i < words; i++)
		v = (v ^ area[i]) * 0x100000001B3UL;
	return v;
}

/* scene.h's pattern, written by the kernel as firmware or a mapping client would */
static void
draw(unsigned seed)
{
	mk_u32 v, at = 0;
	unsigned x, y;
	int k;

	for (y = 0; y < now.height; y++)
		for (x = 0; x < now.width; x++, at += 4) {
			for (v = 0, k = 3; k >= 0; k--)
				v = v << 8 | mk_pattern(seed, at + (mk_u32)k);
			*(volatile mk_u32 *)(mk_uptr)(now.base + y * now.stride + x * 4) = v;
		}
	s.seed = seed;
}

/* ---- checks ------------------------------------------------------------------------------- */

static int
drawing(unsigned seed)
{
	unsigned w = now.width, h = now.height;

	return picture(&s, w, h, s.fmt, seed) && one_pixel(&s, 321, 123) &&
	       one_pixel(&s, 0, 0) && one_pixel(&s, w - 1, h - 1) && rectangles(&s, seed + 1) &&
	       mk_pass("%s: %ux%u, %u bits: a picture, single pixels and four rectangles at once",
		       s.id, w, h, now.bpp);
}

/* Flushes with a good first rectangle and something wrong behind it, or on a
 * connector that does not exist */
static int
bad_seconds(void)
{
	const udi_ubit16_t w = (udi_ubit16_t)now.width, h = (udi_ubit16_t)now.height;
	const unsigned pixel = s.bpp;
	const struct { udi_x_display_rect_t r; unsigned size, connector; } bad[] = {
		{ { w, 0, 1, 1 }, 2 * pixel, 0 },
		{ { 1, 0, w, 1 }, (w + 1U) * pixel, 0 },
		{ { 0, h, 1, 1 }, 2 * pixel, 0 },
		{ { 0, (udi_ubit16_t)(h - 1), 1, 2 }, 3 * pixel, 0 },
		{ { 0, 65535, 1, 65535 }, 2 * pixel, 0 },
		{ { 1, 0, 0, 1 }, 2 * pixel, 0 },
		{ { 1, 0, 1, 1 }, pixel, 0 },		/* pixels for one of the two */
		{ { 1, 0, 2, 1 }, 3 * pixel - 1, 0 },
		{ { 1, 0, 1, 1 }, 2 * pixel, 1 }
	};
	screen_cb_t cb;
	unsigned i, st;

	scene_fill(scene_buf, 98, 0, (w + 1UL) * pixel);
	for (i = 0; i < sizeof bad / sizeof bad[0]; i++) {
		memset(&cb, 0, sizeof cb);
		cb.flush.connector = (udi_ubit8_t)bad[i].connector;
		cb.flush.n_rects = 2;
		cb.flush.rect[0].w = cb.flush.rect[0].h = 1;
		cb.flush.rect[1] = bad[i].r;
		st = screen_request(s.unit, UDI_X_DISPLAY_FLUSH_CB_NUM, &cb, scene_buf, bad[i].size);
		if (st != UDI_STAT_NOT_UNDERSTOOD)
			return mk_fail("%s: bad second rectangle %u: status %x", s.id, i, st);
	}
	return 1;
}

/* What this hardware cannot do, and what is wrong */
static int
refusals(void)
{
	const unsigned w = now.width, h = now.height;
	const int native = s.pitch == now.stride && s.info->fb_regset == 0;
	const struct {
		unsigned w, h, fmt;
		unsigned long offset, pitch;
		unsigned st;
	} bad[] = {
		{ w, h, 0, 0, 0, UDI_STAT_NOT_SUPPORTED },
		{ w, h, s.fmt == XRGB ? R565 : XRGB, 0, 0, UDI_STAT_NOT_SUPPORTED },
		{ w, h, 200, 0, 0, UDI_STAT_NOT_SUPPORTED },
		{ 0, 0, s.fmt, 0, 0, UDI_STAT_NOT_SUPPORTED },
		{ 640, 480, s.fmt, 0, 0, UDI_STAT_NOT_SUPPORTED },
		{ w - 1, h, s.fmt, 0, 0, UDI_STAT_NOT_SUPPORTED },
		{ w, h + 1, s.fmt, 0, 0, UDI_STAT_NOT_SUPPORTED },
		{ w, h, s.fmt, 0, s.pitch + 4, UDI_STAT_NOT_SUPPORTED },
		{ w, h, s.fmt, 0, s.pitch - 4, UDI_STAT_NOT_SUPPORTED },
		{ w, h, s.fmt, 4, 0, UDI_STAT_INVALID_STATE },
		{ w, h, s.fmt, 0xFFFFFFFCUL, s.pitch, UDI_STAT_INVALID_STATE }
	};
	screen_cb_t cb;
	unsigned i, st;

	for (i = 0; i < sizeof bad / sizeof bad[0]; i++) {
		st = try_mode(&s, bad[i].w, bad[i].h, bad[i].fmt, bad[i].offset, bad[i].pitch);
		if (st != bad[i].st)
			return mk_fail("%s: bad mode %u: status %x, not %x", s.id, i, st, bad[i].st);
	}
	if (!bad_flushes(&s, native ? UDI_OK : UDI_STAT_NOT_SUPPORTED) || !bad_seconds())
		return 0;
	memset(&cb, 0, sizeof cb);
	cb.conn.connector = 1;
	if (dark(&s) != UDI_STAT_NOT_SUPPORTED || flip(&s, 0) != UDI_STAT_NOT_SUPPORTED ||
	    flip(&s, 0xFFFFFFFCUL) != UDI_STAT_NOT_SUPPORTED ||
	    control(&s, UDI_X_DISPLAY_CTRL_DPMS, 3) != UDI_STAT_NOT_SUPPORTED ||
	    control(&s, UDI_X_DISPLAY_CTRL_DPMS, 4) != UDI_STAT_NOT_UNDERSTOOD ||
	    control(&s, UDI_X_DISPLAY_CTRL_SET_BACKLIGHT, 1) != UDI_STAT_NOT_SUPPORTED ||
	    control(&s, UDI_X_DISPLAY_CTRL_VBLANK_ON, 0) != UDI_STAT_NOT_SUPPORTED ||
	    control(&s, 99, 0) != UDI_STAT_NOT_SUPPORTED ||
	    screen_request(s.unit, UDI_X_DISPLAY_CONN_CB_NUM, &cb, 0, 0) !=
	    UDI_STAT_NOT_UNDERSTOOD)
		return mk_fail("%s: mode off, a flip, DPMS or another request got a wrong status", s.id);
	return connector(&s, 1, 0, 0, 0) && screen_is(&s, "shows") &&
	       mk_pass("%s: other modes, mode off, flips, DPMS and bad requests refused", s.id);
}

static const udi_x_display_rect_t one[1] = { { 100, 100, 50, 50 } };

/* Requests wait while the driver is suspended. Then the client hears that the picture may
 * be gone (run.sh looks for that), sets the mode and paints again. */
static int
sleep(unsigned seed)
{
	unsigned st = agent_power(DRIVER, 0), ok, other;

	if (st != UDI_OK)
		return mk_fail("%s: suspend: status %x", s.id, st);
	if (!burst(&s, 1, 1, one, seed))
		return mk_fail("%s: suspend: not sent", s.id);
	mk_udi_run(100);
	if (screen_done(s.unit, 0, &st, 0, 0))
		return mk_fail("%s: a flush was answered during suspend: status %x", s.id, st);
	if (!screen_is(&s, "shows"))		/* it has not been drawn either */
		return 0;
	st = agent_power(DRIVER, 1);
	if (st != UDI_OK)
		return mk_fail("%s: resume: status %x", s.id, st);
	if (!collect(&s, 1, UDI_STAT_TERMINATED, &ok, &other) || ok != 1)
		return 0;
	burst_shows(&s, 0, 1, one, seed);
	return screen_is(&s, "shows") && picture(&s, now.width, now.height, s.fmt, seed + 1) &&
	       mk_pass("%s: suspend and resume", s.id);
}

/* A long flush, which takes more steps than UDI runs without a break, and n - 1 of one line
 * behind it, all sent while the driver does not run. Number k has seed + k. */
static int
pile_up(unsigned n, unsigned seed)
{
	const unsigned long row = now.width * s.bpp;
	unsigned long at = 0, size;
	screen_cb_t cb;
	unsigned k;

	memset(&cb, 0, sizeof cb);
	cb.flush.n_rects = 1;
	cb.flush.rect[0].w = (udi_ubit16_t)now.width;
	if (!screen_hold(s.unit))
		return 0;
	for (k = 0; k < n; k++, at += size) {
		cb.flush.rect[0].h = (udi_ubit16_t)(k == 0 ? BANDS / 2 / row : 1);
		size = cb.flush.rect[0].h * row;
		scene_fill(scene_buf + at, seed + k, 0, size);
		if (screen_start(s.unit, (int)k, UDI_X_DISPLAY_FLUSH_CB_NUM, &cb,
				 scene_buf + at, size) != 0) {
			screen_release();
			return 0;
		}
	}
	mk_udi_run(20);
	return 1;
}

/* The queue takes max_req requests in order. More are turned away. */
static int
queue(unsigned seed)
{
	unsigned ok, busy;

	if (!pile_up(QUEUE + 3, seed))
		return mk_fail("%s: queue: not sent", s.id);
	screen_release();
	if (!collect(&s, QUEUE + 3, UDI_STAT_BUSY, &ok, &busy))
		return 0;
	if (ok != QUEUE)
		return mk_fail("%s: queue: %u flushes done, %u turned away", s.id, ok, busy);
	mk_printf("DRAW: %s rect 0 0 %u %lu %u\n", s.id, now.width,
		  BANDS / 2 / ((unsigned long)now.width * s.bpp), seed);
	mk_printf("DRAW: %s rect 0 0 %u 1 %u\n", s.id, now.width, seed + QUEUE - 1);
	return screen_is(&s, "shows") &&
	       mk_pass("%s: %u flushes at once in order, %u turned away", s.id, ok, busy);
}

/* Unload the driver and load it again, twice. The picture stays on the screen, and the
 * driver does not clear it either. */
static int
rebind(unsigned seed)
{
	unsigned long heap[2];
	unsigned k, st;

	if (!paint(&s, 0, 0, now.width, now.height, seed + 2))
		return 0;
	for (k = 0; k < 2; k++) {
		agent_unload(DRIVER);
		if (mk_bound(DRIVER) || !screen_is(&s, "shows"))
			return mk_fail("%s: unloaded, but still bound or without the picture", s.id);
		st = agent_load(DRIVER);
		if (st != UDI_OK || mk_bound(DRIVER) != 1)
			return mk_fail("%s: bound again: status %x", s.id, st);
		if (!open_display())
			return 0;
		mk_printf("DRAW: %s rect 0 0 %u %u %u\n", s.id, now.width, now.height, s.seed);
		if (!screen_is(&s, "shows") || !paint(&s, 0, 0, now.width, now.height, seed + k))
			return 0;
		heap[k] = mk_udi_heap_used();
	}
	return heap[0] == heap[1] ?
	       mk_pass("%s: bound again twice, with the same picture and heap", s.id) :
	       mk_fail("%s: bound again: heap %lu -> %lu", s.id, heap[0], heap[1]);
}

/* ---- handover to the native driver ---------------------------------------------------------- */

static int
native_draws(unsigned w, unsigned h, unsigned seed)
{
	s.info = screen_find(bochs.pci->bdf, &s.unit);
	if (!s.info)
		return mk_fail("%s: the native driver is not bound", s.id);
	return picture(&s, w, h, XRGB, seed) && one_pixel(&s, w - 1, h - 1);
}

/* What a host does when it has a driver for the GPU: unbind this one, take the node away,
 * then bind the other. */
static int
handover(unsigned seed)
{
	unsigned long heap = mk_udi_heap_used();
	unsigned ok, stopped, st;
	mk_u64 before;

	if (!pile_up(QUEUE, seed))
		return mk_fail("%s: handover: not sent", s.id);
	if (!mk_unbind_start(DRIVER))
		return mk_fail("%s: handover: unbind did not start", s.id);
	mk_udi_run(20);
	screen_release();
	if (!mk_wait(mk_unbind_done, 5000) || mk_bound(DRIVER))
		return mk_fail("%s: handover: unbind did not finish", s.id);
	/* from here on the memory belongs to somebody else */
	before = sum();
	if (!collect(&s, QUEUE, UDI_STAT_TERMINATED, &ok, &stopped))
		return 0;
	if (stopped < QUEUE - 1)
		return mk_fail("%s: handover: %u flushes done, %u terminated", s.id, ok, stopped);
	mk_plat_fb(0, 0);
	agent_unload("plat_map");
	if (mk_udi_heap_used() >= heap)
		return mk_fail("%s: handover: heap %lu -> %lu", s.id, heap, mk_udi_heap_used());
	mk_udi_work(100);
	if (sum() != before)
		return mk_fail("%s: handover: the memory has changed after the unbind", s.id);
	if (!bochs.pci)			/* a display without a driver in this group */
		return mk_pass("%s: unbound with %u flushes outstanding", s.id, stopped);
	st = mk_load(NATIVE);
	if (st != UDI_OK)
		return mk_fail("%s: handover: %s: status %x", s.id, NATIVE, st);
	if (!native_draws(640, 480, seed + 1))
		return 0;
	before = sum();
	mk_udi_work(100);
	return sum() != before ? mk_fail("%s: handover: somebody else draws", s.id) :
	       screen_is(&s, "shows") &&
	       mk_pass("%s: unbound with %u flushes outstanding, then the native driver", s.id,
		       stopped);
}

/* ---- damaged descriptions --------------------------------------------------------------------- */

typedef struct {
	const char *what, *report;
	mk_fb_t fb;			/* 0: as in the good one. NIL: really 0 */
	mk_u32 bits;
} damage_t;
#define NIL	0xDEADBEEFU

static mk_u32
other(mk_u32 bad, mk_u32 good)
{
	return bad == NIL ? 0 : bad ? bad : good;
}

/* The good one is 800x600 pixels in lines of 848, with 32 bits. */
static int
damaged(void)
{
	static const char zero[] = "a colour mask is 0", overlap[] = "the colour masks overlap",
			  gap[] = "a colour mask has a gap", layout[] = "an unknown pixel layout",
			  outside[] = "a colour mask is outside the pixel",
			  bits[] = "not 16, 24 or 32 bits per pixel",
			  shorter[] = "the stride is shorter than a line",
			  larger[] = "the picture is larger than the memory",
			  overflow[] = "stride * height overflows",
			  sides[] = "too many pixels in a line, or lines",
			  part[] = "the description is incomplete",
			  align[] = "the address is not aligned to a pixel";
	static const damage_t bad[] = {
		{ "no memory", "no memory", { .size = NIL }, 0 },
		{ "width 0", "no pixels", { .width = NIL }, 0 },
		{ "height 0", "no pixels", { .height = NIL }, 0 },
		{ "stride 0", "the stride is 0", { .stride = NIL }, 0 },
		{ "0 bits", bits, { .bpp = NIL }, 0 },
		{ "8 bits", bits, { .bpp = 8 }, 0 },
		{ "15 bits", bits, { .bpp = 15 }, 0 },
		{ "64 bits", bits, { .bpp = 64 }, 0 },
		{ "red mask 0", zero, { .red = NIL }, 0 },
		{ "green mask 0", zero, { .green = NIL }, 0 },
		{ "blue mask 0", zero, { .blue = NIL }, 0 },
		{ "red like green", overlap, { .red = 0xFF00 }, 0 },
		{ "blue into green", overlap, { .blue = 0x1FF }, 0 },
		{ "all masks full", overlap, { .red = ~0U, .green = ~0U, .blue = ~0U }, 0 },
		{ "24 bits, red above", outside,
		  { .bpp = 24, .red = 0xFF000000U, .green = 0xFF00, .blue = 0xFF }, 0 },
		{ "red in two parts", gap, { .red = 0xF70000 }, 0 },
		{ "10 bits for each colour", layout,
		  { .red = 0x3FF00000, .green = 0xFFC00, .blue = 0x3FF }, 0 },
		{ "green first", layout, { .red = 0xFF00, .green = 0xFF0000 }, 0 },
		{ "5:5:5 in 16 bits", layout,
		  { .bpp = 16, .red = 0x7C00, .green = 0x3E0, .blue = 0x1F }, 0 },
		{ "a line of 65536 pixels", sides, { .width = 65536, .stride = 262144 }, 0 },
		{ "4294967295 lines", sides, { .height = ~0U }, 0 },
		{ "a width that overflows", sides, { .width = 0x40000001 }, 0 },
		{ "stride one pixel short", shorter, { .stride = 799 * 4 }, 0 },
		{ "stride 1", shorter, { .stride = 1 }, 0 },
		{ "stride with half a pixel", "the stride is not a whole number of pixels",
		  { .stride = 3394 }, 0 },
		{ "stride * height past 32 bits", overflow, { .stride = 0xFFFFFFFCU }, 0 },
		{ "stride * height of 100 mod 2^32", overflow,
		  { .height = 257, .stride = 0x1000000 }, 0 },
		{ "one line too many", larger, { .height = 601 }, 0 },
		{ "memory one byte short", larger, { .size = 3392 * 599 + 3199 }, 0 },
		{ "memory of one line", larger, { .size = 3392 }, 0 },
		{ "address + 1", align, { .base = 1 }, 0 },
		{ "address + 2", align, { .base = 2 }, 0 },
		{ "no width", part, { .leave_out = 1 << 0 }, 0 },
		{ "no height", part, { .leave_out = 1 << 1 }, 0 },
		{ "no stride", part, { .leave_out = 1 << 2 }, 0 },
		{ "no depth", part, { .leave_out = 1 << 3 }, 0 },
		{ "no red mask", part, { .leave_out = 1 << 4 }, 0 },
		{ "no green mask", part, { .leave_out = 1 << 5 }, 0 },
		{ "no blue mask", part, { .leave_out = 1 << 6 }, 0 }
	};
	/* the same through a device tree, where the format is a string */
	static const struct { const char *format, *report; } tree[] = {
		{ "", bits }, { "x8r8g8", zero }, { "r8g8b8", shorter }, { "x2r10g10b10", layout },
		{ "a1r5g5b5", layout }, { "x9r8g8b8", bits }, { "x8r8r8b8", zero },
		{ "888", bits }, { "x8r8g8b", bits }, { "r99999999999g8b8", bits }
	};
	const mk_fb_t good = now;
	const mk_u64 before = sum();
	unsigned long heap = 0;
	unsigned i, n = sizeof bad / sizeof bad[0], all = n + sizeof tree / sizeof tree[0];
	mk_fb_t fb;

	for (i = 0; i < all; i++) {
		fb = good;
		if (i < n) {
			fb.base = good.base + bad[i].fb.base;
			fb.size = other((mk_u32)bad[i].fb.size, (mk_u32)good.size);
			fb.width = other(bad[i].fb.width, good.width);
			fb.height = other(bad[i].fb.height, good.height);
			fb.stride = other(bad[i].fb.stride, good.stride);
			fb.bpp = other(bad[i].fb.bpp, good.bpp);
			fb.red = other(bad[i].fb.red, good.red);
			fb.green = other(bad[i].fb.green, good.green);
			fb.blue = other(bad[i].fb.blue, good.blue);
			fb.leave_out = bad[i].fb.leave_out;
			/* run.sh wants this report from the driver next */
			mk_printf("DAMAGED: %s: %s\n", bad[i].what, bad[i].report);
		} else {
			if (tree[i - n].report == shorter)
				fb.stride = 2396;
			mk_printf("DAMAGED: format \"%s\": %s\n", tree[i - n].format,
				  tree[i - n].report);
		}
		if (bind_fb(i < n ? &fb : 0, i < n ? 0 : tree_with(&fb, tree[i - n].format)))
			return mk_fail("%s: bound to a damaged description", s.id);
		if (mk_bound("screenmap"))
			return mk_fail("%s: a display without a driver", s.id);
		if (sum() != before)
			return mk_fail("%s: a damaged description: the memory has changed", s.id);
		if (i == 0)
			heap = mk_udi_heap_used();
	}
	/* The attributes of a node differ in length, so this is no exact number. */
	if (mk_udi_heap_used() > heap + 4096)
		return mk_fail("%s: damaged: heap %lu -> %lu", s.id, heap, mk_udi_heap_used());
	return mk_pass("%s: %u damaged descriptions refused, the memory untouched", s.id, all);
}

/* fwfb_check() alone, with values near every limit and an oracle with 64 bits */
static int
limits(void)
{
	static const mk_u32 edge[] = {
		0, 1, 2, 3, 4, 5, 15, 16, 17, 24, 32, 599, 600, 800, 3200, 3392, 0x7FFE, 0x7FFF, 0x8000,
		0xFFFF, 0x10000, 0x1FFFC, 0x20000, 0x1D4C00, 0x7FFFFFFF, 0x80000000U, 0xFFFFFFFCU,
		0xFFFFFFFEU, 0xFFFFFFFFU
	};
	static const struct { mk_u32 bpp, r, g, b; } form[] = {
		{ 32, 0xFF0000, 0xFF00, 0xFF }, { 32, 0xFF, 0xFF00, 0xFF0000 },
		{ 24, 0xFF0000, 0xFF00, 0xFF }, { 24, 0xFF, 0xFF00, 0xFF0000 },
		{ 16, 0xF800, 0x7E0, 0x1F }
	};
	const unsigned n = sizeof edge / sizeof edge[0];
	unsigned long i, accepted = 0, refused = 0;
	mk_u32 r = 1, v[6];
	fwfb_shape_t shape = { 0 };
	fwfb_desc_t d;
	mk_u64 bytes, line, used;
	unsigned k, good;

	for (i = 0; i < 400000; i++) {
		for (k = 0; k < 6; k++) {
			r = r * 1103515245U + 12345;
			v[k] = r >> 28 & 3 ? edge[(r >> 8) % n] : (r >> 8) * 641;
			if (r >> 30 == 0)
				v[k] += (r >> 20 & 3) - 1;
		}
		k = (r >> 12) % 5;
		d.size = v[0]; d.width = v[1]; d.height = v[2]; d.stride = v[3];
		if (r >> 20 & 1)	/* or this would seldom fit */
			d.stride = d.width * (form[k].bpp / 8) + (v[3] & 12);
		d.base_lo = v[4]; d.base_hi = v[5]; d.have_base = (udi_boolean_t)(r >> 21 & 1);
		d.bpp = form[k].bpp; d.red = form[k].r; d.green = form[k].g; d.blue = form[k].b;
		bytes = d.bpp / 8;
		line = d.width * bytes;
		used = d.stride * ((mk_u64)d.height - 1) + line;
		/* the last pixel around the last address, which chance would hardly hit */
		if (d.have_base && (r >> 22 & 3) == 0) {
			d.base_hi = ~0U;
			d.base_lo = 0U - (mk_u32)used + (r >> 24 & 7) * 4 - 16;
		}
		good = d.size && d.width && d.height && d.width <= 0x7FFF && d.height <= 0x7FFF &&
		       d.stride >= line && (bytes == 3 || d.stride % bytes == 0) && used <= d.size &&
		       (!d.have_base || ((bytes == 3 || d.base_lo % bytes == 0) &&
					 ((mk_u64)d.base_hi << 32 | d.base_lo) + (used - 1) >= used - 1));
		if ((fwfb_check(&d, &shape) == 0) != good || (good && shape.used != used))
			return mk_fail("fwfb_check: %ux%u stride %x size %x bits %u at %x%08x", d.width,
				       d.height, d.stride, d.size, d.bpp, d.base_hi, d.base_lo);
		*(good ? &accepted : &refused) += 1;
	}
	return accepted < 1000 ? mk_fail("fwfb_check: only %lu accepted", accepted) :
	       mk_pass("fwfb_check: %lu good and %lu bad descriptions told apart", accepted, refused);
}

/* ---- framebuffers that this kernel makes --------------------------------------------------------- */

#define XRGB8888	0x34325258	/* DRM formats, for ramfb */
#define XBGR8888	0x34324258
#define RGB888		0x34324752

/* Memory for one with a guard of 64 KiB on both sides */
#define SIDE		0x10000UL
static int
in_ram(unsigned w, unsigned h, unsigned stride)
{
	static mk_u8 *ram;

	words = (stride * h + 2 * SIDE) / 4;
	if (!ram)
		ram = mk_pages_alloc((0x400000 + 2 * SIDE) / MK_PAGE);
	if (!ram || 4 * words > 0x400000 + 2 * SIDE)
		return mk_fail("no memory for a picture");
	area = (volatile mk_u32 *)ram;
	memset(&now, 0, sizeof now);
	now.base = (mk_uptr)ram + SIDE;
	now.size = (mk_u64)stride * h;
	now.width = w;
	now.height = h;
	now.stride = stride;
	now.bpp = 32;
	now.red = 0xFF0000;
	now.green = 0xFF00;
	now.blue = 0xFF;
	return 1;
}

/* The device shows a part of its memory: line for line with a gap, not from the start. */
static void
in_vram(unsigned w, unsigned h, unsigned virt_w, unsigned bits)
{
	unsigned bytes = bits / 8;

	bochs.w = w;
	bochs.h = h;
	bochs.bpp = bits;
	bochs.virt_w = virt_w;
	bochs.x = 8;
	bochs.y = 16;
	bochs_set(&bochs);
	memset(&now, 0, sizeof now);
	now.stride = virt_w * bytes;
	now.base = bochs.pci->bar[0].base + 16 * now.stride + 8 * bytes;
	now.size = (mk_u64)now.stride * h;
	now.width = w;
	now.height = h;
	now.bpp = bits;
	now.red = bits == 16 ? 0xF800 : 0xFF0000;
	now.green = bits == 16 ? 0x7E0 : 0xFF00;
	now.blue = bits == 16 ? 0x1F : 0xFF;
	area = mk_mmio_map(bochs.pci->bar[0].base, bochs.pci->bar[0].size);
	words = now.stride * (h + 40) / 4;
}

/* The bytes of the first pixels, as the driver left them. scene_buf has them as XRGB8888. */
static int
bytes_are(unsigned r, unsigned g, unsigned b, int rest)
{
	const volatile mk_u8 *p = (const volatile mk_u8 *)(mk_uptr)now.base;
	unsigned n = now.bpp / 8, i;

	for (i = 0; i < 100; i++, p += n)
		if (p[r] != mk_pattern(s.seed, 4 * i + 2) || p[g] != mk_pattern(s.seed, 4 * i + 1) ||
		    p[b] != mk_pattern(s.seed, 4 * i) || (rest && p[rest] != 0xFF))
			return mk_fail("%s: pixel %u is %02x %02x %02x", s.id, i, p[0], p[1], p[2]);
	return 1;
}

/* The layouts that the driver converts */
static int
layouts(void)
{
	static const struct {
		const char *format;
		mk_u32 fourcc, bpp, red, blue;
		unsigned w, h, stride;
	} t[] = {
		{ "x8b8g8r8", XBGR8888, 32, 0xFF, 0xFF0000, 1024, 600, 1024 * 4 + 64 },
		{ "r8g8b8", RGB888, 24, 0xFF0000, 0xFF, 1000, 500, 3000 + 52 },
		{ "b8g8r8", 0, 24, 0xFF, 0xFF0000, 1000, 500, 3000 + 52 }
	};
	unsigned i;

	s.id = "ramfb";
	for (i = 0; i < 3; i++) {
		if (!in_ram(t[i].w, t[i].h, t[i].stride))
			return 0;
		now.bpp = t[i].bpp;
		now.red = t[i].red;
		now.blue = t[i].blue;
		guard_fill();
		if (t[i].fourcc && !ramfb_set(&now, t[i].fourcc))
			return mk_fail("ramfb: no picture");
		if (!bind_fb(0, tree_with(&now, t[i].format)) || !open_display())
			return mk_fail("ramfb: %s: not bound", t[i].format);
		/* ramfb has no 24 bits with red first. There the memory has to do. */
		if (!t[i].fourcc) {
			if (!paint(&s, 0, 0, now.width, now.height, 60))
				return 0;
		} else if (!drawing(50 + 5 * i) || !refusals() ||
			   !picture(&s, now.width, now.height, XRGB, 60 + i))
			return 0;
		if (!bytes_are(t[i].red == 0xFF ? 0 : 2, 1, t[i].red == 0xFF ? 2 : 0,
			       t[i].bpp == 32 ? 3 : 0) || !guard_holds(t[i].format))
			return 0;
		mk_pass("ramfb: %s: the bytes in the memory are right, none outside", t[i].format);
	}
	s.id = "fb";
	return 1;
}

static int
kernel_made(void)
{
	udi_x_display_rect_t all = { 0, 0, 0, 0 };

	/* setup() has described this one before UDI started. */
	s.seed = 1;
	if (!open_display())
		return 0;
	mk_printf("DRAW: fb rect 0 0 800 600 1\n");
	if (!screen_is(&s, "shows") ||
	    !mk_pass("fb bound from a device tree: the picture from before is on the screen"))
		return 0;
	if (!drawing(2) || !guard_holds("drawing") || !refusals() || !guard_holds("refusals"))
		return 0;
	/* A client with a mapping draws itself. A flush without data is then a hint. */
	draw(8);
	mk_printf("DRAW: fb rect 0 0 800 600 8\n");
	all.w = 800;
	all.h = 600;
	if (scene_flush(&s, 1, &all, 0) != UDI_OK || !screen_is(&s, "shows"))
		return mk_fail("fb: a picture drawn in the mapped memory");
	mk_pass("fb: a picture drawn in the mapped memory, and a flush without data");
	if (!sleep(9) || !queue(12) || !rebind(30) || !guard_holds("queue and rebind") ||
	    !mk_pass("fb: every word outside the picture is as before") || !damaged() || !limits())
		return 0;
	/* RGB565 and another size, described without a device tree */
	in_vram(1280, 720, 1296, 16);
	guard_fill();
	if (!bind_fb(&now, 0) || !open_display() || !drawing(40) || !guard_holds("16 bits"))
		return mk_fail("fb: 16 bits");
	if (!layouts())
		return 0;
	in_vram(1024, 768, 1024, 32);
	guard_fill();
	return bind_fb(&now, 0) && open_display() && drawing(70) && handover(80);
}

/* ---- framebuffers that firmware has made ------------------------------------------------------------ */

static int
firmware_made(void)
{
	const mk_fb_t *fb = mk_boot_fb();
	const char *v = mk_variant();
	unsigned w = 1024, h = 768, bits = 32;
	int bios = v[0] == 'b';
	unsigned long base;
	unsigned stride;

	if (is(v, "uefi-800"))
		w = 800, h = 600;
	else if (is(v, "bios24"))
		w = 1280, h = 1024, bits = 24;
	else if (is(v, "bios16"))
		bits = 16;
	if (!fb)
		return mk_fail("fb: the boot loader has described no framebuffer");
	now = *fb;
	/* The description against the registers of the device */
	if (bochs.pci) {
		stride = bochs.virt_w * (bochs.bpp / 8);
		base = bochs.pci->bar[0].base + bochs.y * stride + bochs.x * (bochs.bpp / 8);
	} else {
		if (!ramfb_get(&bochs.w, &bochs.h, &stride, &base))
			return mk_fail("fb: ramfb has no picture with 32 bits");
		bochs.bpp = 32;
		w = 800, h = 600;		/* what this firmware prefers */
	}
	if (now.width != w || now.height != h || now.bpp != bits || bochs.w != w ||
	    bochs.h != h || bochs.bpp != bits || now.stride != stride || now.base != base)
		return mk_fail("fb: %ux%ux%u stride %u at %lx, but the device has %ux%ux%u stride %u at %lx",
			       now.width, now.height, now.bpp, now.stride, now.base, bochs.w, bochs.h,
			       bochs.bpp, stride, base);
	mk_pass("fb: the description by the %s agrees with the device: %ux%u, %u bits, stride %u",
		bios ? "BIOS" : "UEFI firmware", w, h, bits, now.stride);
	/* Behind the picture there is more video memory, or the rest of a page. */
	area = mk_mmio_map(now.base, now.size);
	words = bochs.pci ? now.stride * (h + 40) / 4 :
		(now.size + MK_PAGE - 1) / MK_PAGE * MK_PAGE / 4;
	guard_fill();
	if (!open_display() || !drawing(2) || !refusals() || !sleep(9) || !queue(12) ||
	    !rebind(30) || !guard_holds("drawing"))
		return 0;
	mk_pass("fb: every word behind the picture is as before");
	return handover(40);
}

/* ---- checks that must fail ------------------------------------------------------------------------------ */

static void
faults(void)
{
	static const udi_x_display_rect_t r = { 0, 0, 800, 16 };
	const mk_fb_t truth = now;
	scene_t old;

	/* A stride that is one pixel short. The description makes sense, so the driver
	 * believes it, and the host has to see that the picture is wrong. */
	now.stride -= 4;
	if (!bind_fb(&now, 0) || !open_display() || !paint(&s, 0, 0, 800, 600, 2) ||
	    !screen_is(&s, "slanted"))
		return;
	mk_pass("fb: a wrong stride does not go unnoticed");

	/* A host that binds the native driver without the unbind before it. */
	now = truth;
	if (!bind_fb(&now, 0) || !open_display() || mk_load(NATIVE) != UDI_OK)
		return;
	old = s;
	if (!native_draws(640, 480, 4))
		return;
	scene_fill(scene_buf, 5, 0, 800 * 16 * 4);
	if (scene_flush(&old, 1, &r, 800 * 16 * 4) != UDI_OK || !screen_is(&s, "spoiled"))
		return;
	mk_pass("fb: two drivers at once do not go unnoticed");

	/* Eight lines and as much memory more than there are. */
	agent_unload(NATIVE);
	in_vram(800, 600, 848, 32);
	guard_fill();
	now.height += 8;
	now.size += 8 * now.stride;
	if (!bind_fb(&now, 0) || !open_display() || !paint(&s, 0, 0, 800, 608, 3))
		return;
	now = truth;
	guard_holds("608 lines instead of 600");	/* the failure that run.sh expects */
}

/* ---- the group -------------------------------------------------------------------------------------------- */

static void
setup(void)
{
	const char *v = mk_variant();

	if (is(v, "usb")) {
		pc_setup();
		return;
	}
	if (!bochs_get(&bochs) && !mk_boot_fb())
		mk_panic("fwfb: no bochs-display");
	if (mk_boot_fb()) {
		mk_plat_fb(mk_boot_fb(), 0);
		return;
	}
	if (v[0] && !is(v, "fault"))
		return;				/* firmware_made() reports it */
	in_vram(800, 600, 848, 32);
	guard_fill();
	draw(1);
	if (is(v, "fault"))
		mk_plat_fb(&now, 0);
	else
		mk_plat_fb(0, tree_with(&now, "x8r8g8b8"));
}

static void
test(void)
{
	const char *v = mk_variant();

	if (is(v, "usb")) {
		pc_test();
		return;
	}
	mk_udi_report();
	if (is(v, "fault"))
		faults();
	else if (v[0])
		(void)firmware_made();
	else
		(void)kernel_made();
}

#ifdef MK_VIRT
MK_GROUP = { .name = "fwfb", .test = test, .setup = setup, .skip = "displaymap bochsfb",
	     .compatible = "qemu,fw-cfg-mmio" };
#else
MK_GROUP = { .name = "fwfb", .test = test, .setup = setup, .skip = "displaymap bochsfb" };
#endif
