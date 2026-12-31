/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* QEMU's cirrus-vga through udi_cirrus. drive.py keeps its own copy of the
 * video memory from the "DRAW:" lines printed here, and compares screendumps
 * and the device's memory with it. */
#define UDI_VERSION	0x101
#include <udi.h>
#include "group.h"
#include "mk_udi.h"
#include "client.h"
#include "late.h"

#define XRGB	UDI_X_DISPLAY_FMT_XRGB8888
#define R565	UDI_X_DISPLAY_FMT_RGB565
#define VRAM	(4UL << 20)
#define PERIOD	65521			/* of the test data, see drive.py */
#define QUEUE	8			/* the driver's max_req */
#define BAND	(1UL << 18)		/* bytes per flush */

static const mk_pci_dev_t *card;
static volatile mk_u8 *regs;		/* BAR1 */
static mk_u8 *fb;			/* BAR0 */
static udi_x_display_mode_t list[16];
static unsigned n_modes;
static struct {				/* what is on the screen */
	unsigned w, h, bytes;
	unsigned long pitch, start;
} now;
static unsigned seed;			/* of the last fill */
static mk_u8 out[BAND];

static int
is_variant(const char *name)
{
	const char *v = mk_variant();
	unsigned long n = strlen(name);

	return strlen(v) == n && memcmp(v, name, n) == 0;
}

/* ---- the state of an earlier driver ---------------------------------------------- */

static void
indexed(unsigned port, unsigned index, unsigned value)
{
	regs[port - 0x3C0] = (mk_u8)index;
	regs[port - 0x3C0 + 1] = (mk_u8)value;
}

/* Before UDI starts. In the "leftover" boot, leave the chip as badly as
 * possible: a system-to-screen BitBLT that waits for data and swallows writes to
 * the memory, the BitBLT registers inside the memory, extended write modes, a
 * cursor, a locked CRTC with a split screen, and the screen blanked. */
static void
setup(void)
{
	static const mk_u8 blt[][2] = {
		{ 0x20, 0xFF }, { 0x21, 0x03 }, { 0x22, 0xFF }, { 0x23, 0x01 },
		{ 0x24, 0x00 }, { 0x25, 0x04 }, { 0x28, 0x00 }, { 0x29, 0x00 },
		{ 0x2A, 0x00 }, { 0x30, 0x04 }, { 0x32, 0x0D }, { 0x33, 0x00 },
		{ 0x31, 0x02 }
	};
	unsigned i;

	if (is_variant("deferred"))
		cirrus_late = 1;
	card = mk_pci_by_id(0x1013, 0x00B8, 0);
	if (card && is_variant("nobar"))
		mk_pci_write(card->bdf, 0x14, 4, 0);	/* BAR1, as on the first GD5446s */
	if (!card || !is_variant("leftover"))
		return;
	mk_pci_write(card->bdf, 4, 2, mk_pci_read(card->bdf, 4, 2) | 2);
	regs = mk_mmio_map(card->bar[1].base, card->bar[1].size);
	fb = mk_mmio_map(card->bar[0].base, VRAM);
	regs[0x02] = 0x63;
	indexed(0x3C4, 0x06, 0x12);
	indexed(0x3C4, 0x07, 0x11);
	indexed(0x3C4, 0x12, 0x05);
	indexed(0x3C4, 0x10, 0x04);
	indexed(0x3C4, 0x11, 0x04);
	indexed(0x3D4, 0x11, 0x00);
	indexed(0x3D4, 0x07, 0x00);
	indexed(0x3D4, 0x09, 0x9F);
	indexed(0x3D4, 0x18, 0x20);
	indexed(0x3D4, 0x1A, 0x01);
	indexed(0x3D4, 0x1D, 0x80);
	indexed(0x3D4, 0x11, 0x80);
	indexed(0x3CE, 0x05, 0x44);
	indexed(0x3CE, 0x0B, 0x16);
	(void)regs[0x1A];
	regs[0x00] = 0x13;
	regs[0x00] = 0x07;
	(void)regs[0x06];			/* two reads into the hidden DAC sequence */
	(void)regs[0x06];
	for (i = 0; i < sizeof blt / sizeof blt[0]; i++)
		indexed(0x3CE, blt[i][0], blt[i][1]);
	indexed(0x3C4, 0x17, 0x44);
}

static int
leftover(void)
{
	regs[0x04] = 0x17;
	if (regs[0x05] & 0x44)
		return mk_fail("BitBLT registers are still inside the memory");
	regs[0x0E] = 0x31;
	return regs[0x0F] == 0 ? mk_pass("the driver stopped the BitBLT it found") :
	       mk_fail("BitBLT status %x after the bind", regs[0x0F]);
}

/* ---- requests -------------------------------------------------------------------- */

static unsigned
flush(const udi_x_display_rect_t *r, unsigned n, const void *data, unsigned long size)
{
	static request_t q;
	unsigned i;

	memset(&q, 0, sizeof q);
	for (i = 0; i < n && i < UDI_X_DISPLAY_MAX_RECTS; i++)
		q.flush.rect[i] = r[i];
	q.flush.n_rects = (udi_ubit8_t)n;
	return client_call(UDI_X_DISPLAY_FLUSH_CB_NUM, &q, data, size);
}

static unsigned
flip(unsigned long offset)
{
	static request_t q;

	memset(&q, 0, sizeof q);
	q.flip.fb_offset = (udi_ubit32_t)offset;
	return client_call(UDI_X_DISPLAY_FLIP_CB_NUM, &q, 0, 0);
}

static unsigned
control(unsigned op, unsigned value)
{
	static request_t q;

	memset(&q, 0, sizeof q);
	q.ctrl.op = (udi_ubit8_t)op;
	q.ctrl.value = value;
	return client_call(UDI_X_DISPLAY_CTRL_CB_NUM, &q, 0, 0);
}

static unsigned
mode_off(void)
{
	static request_t q;

	memset(&q, 0, sizeof q);
	q.modeset.flags = UDI_X_DISPLAY_MODESET_OFF;
	return client_call(UDI_X_DISPLAY_MODESET_CB_NUM, &q, 0, 0);
}

static unsigned
set_mode(const udi_x_display_mode_t *m, unsigned format, unsigned long offset,
	 unsigned long pitch)
{
	static request_t q;
	unsigned st;

	memset(&q, 0, sizeof q);
	q.modeset.mode = *m;
	q.modeset.width = m->hdisplay;
	q.modeset.height = m->vdisplay;
	q.modeset.format = (udi_ubit8_t)format;
	q.modeset.fb_offset = (udi_ubit32_t)offset;
	q.modeset.pitch = (udi_ubit32_t)pitch;
	st = client_call(UDI_X_DISPLAY_MODESET_CB_NUM, &q, 0, 0);
	if (st != UDI_OK)
		return st;
	now.w = m->hdisplay;
	now.h = m->vdisplay;
	now.bytes = format == XRGB ? 4 : 2;
	now.pitch = q.modeset.pitch;
	now.start = offset;
	mk_printf("DRAW: mode %u %u %u %lu %lu\n", now.w, now.h, now.bytes, now.pitch, now.start);
	return UDI_OK;
}

static const udi_x_display_mode_t *
find(unsigned w, unsigned h)
{
	unsigned i;

	for (i = 0; i < n_modes && (list[i].hdisplay != w || list[i].vdisplay != h); i++)
		;
	return &list[i % n_modes];
}

static int
mode(unsigned w, unsigned h, unsigned format, unsigned long offset, unsigned long pitch)
{
	unsigned st = set_mode(find(w, h), format, offset, pitch);

	if (st != UDI_OK || now.w != w || now.h != h)
		return mk_fail("mode %ux%u, format %u: status %x", w, h, format, st);
	if (now.pitch != (pitch ? pitch : (unsigned long)w * now.bytes))
		return mk_fail("mode %ux%u: pitch %lu", w, h, now.pitch);
	return 1;
}

static int
connector_is(int active)
{
	static request_t q;
	unsigned st;

	memset(&q, 0, sizeof q);
	st = client_call(UDI_X_DISPLAY_CONN_CB_NUM, &q, 0, 0);
	if (st != UDI_OK || q.conn.status != UDI_X_DISPLAY_CONNECTED ||
	    q.conn.flags != (active ? UDI_X_DISPLAY_CONN_ACTIVE : 0) ||
	    (n_modes != 0 && q.conn.n_modes != n_modes))
		return mk_fail("connector: status %x, %u, flags %x, %u modes", st,
			       q.conn.status, q.conn.flags, q.conn.n_modes);
	return 1;
}

/* ---- drawing --------------------------------------------------------------------- */

static const mk_u8 *
tile(unsigned s)
{
	static mk_u8 t[PERIOD];
	static unsigned of = ~0U;
	unsigned i;

	if (of != s)
		for (i = 0; i < PERIOD; i++)
			t[i] = mk_pattern(s, i);
	of = s;
	return t;
}

static void
make(mk_u8 *p, unsigned s, unsigned long at, unsigned long n)
{
	const mk_u8 *t = tile(s);
	unsigned long i;

	for (i = 0, at %= PERIOD; i < n; i++) {
		p[i] = t[at];
		at = at + 1 == PERIOD ? 0 : at + 1;
	}
}

/* All of the video memory, through the mapping. */
static void
fill(unsigned s)
{
	const mk_u8 *t = tile(s);
	unsigned long i, at = 0;
	mk_u32 v;
	int k;

	for (i = 0; i < VRAM; i += 4) {
		for (v = 0, k = 0; k < 32; k += 8) {
			v |= (mk_u32)t[at] << k;
			at = at + 1 == PERIOD ? 0 : at + 1;
		}
		*(volatile mk_u32 *)(fb + i) = v;
	}
	seed = s;
	mk_printf("DRAW: fill %u\n", s);
}

static void
rect(udi_x_display_rect_t *r, unsigned x, unsigned y, unsigned w, unsigned h)
{
	r->x = (udi_ubit16_t)x;
	r->y = (udi_ubit16_t)y;
	r->w = (udi_ubit16_t)w;
	r->h = (udi_ubit16_t)h;
}

/* A rectangle as flush data, in bands. */
static int
paint(unsigned x, unsigned y, unsigned w, unsigned h, unsigned s)
{
	const unsigned long row = (unsigned long)w * now.bytes;
	udi_x_display_rect_t r;
	unsigned done, n, st;

	mk_printf("DRAW: rect %u %u %u %u %u 0\n", x, y, w, h, s);
	for (done = 0; done < h; done += n) {
		n = BAND / row < h - done ? (unsigned)(BAND / row) : h - done;
		make(out, s, done * row, n * row);
		rect(&r, x, y + done, w, n);
		st = flush(&r, 1, out, n * row);
		if (st != UDI_OK)
			return mk_fail("flush of %ux%u at %u,%u: status %x", w, n, x, y + done, st);
	}
	return 1;
}

static int
shows(void)
{
	return mk_host("shows", 0, 0);
}

/* ---- the checks, in order ---------------------------------------------------------- */

static int
bound(void)
{
	const udi_x_display_bind_cb_t *i = client_bound();

	card = mk_pci_find(16 << 3);
	if (!card || !i)
		return mk_fail("no driver is bound to the display");
	if (card->vendor != 0x1013 || card->device != 0x00B8 || card->cls != 3 || card->sub != 0 ||
	    card->svid != 0x1AF4 || card->sid != 0x1100 || card->bar[0].size != 32UL << 20 ||
	    i->vendor_id != 0x1013 || i->device_id != 0x00B8 || i->fb_regset != 0 ||
	    i->fb_offset != 0 || i->fb_size != VRAM || i->n_connectors != 1 || i->n_pipes != 1 ||
	    i->max_req != QUEUE || i->n_ind != 0 || i->pitch_align != 8 ||
	    i->max_width != 1440 || i->max_height != 900 ||
	    i->caps != (UDI_X_DISPLAY_CAP_FB_MAPPABLE | UDI_X_DISPLAY_CAP_FLUSH_DATA |
			UDI_X_DISPLAY_CAP_FLIP) ||
	    i->formats != (UDI_X_DISPLAY_FMT_MASK(XRGB) | UDI_X_DISPLAY_FMT_MASK(R565)))
		return mk_fail("caps %x, formats %x, %u bytes, max %ux%u", i->caps, i->formats,
			       i->fb_size, i->max_width, i->max_height);
	regs = mk_mmio_map(card->bar[1].base, card->bar[1].size);
	fb = mk_mmio_map(card->bar[0].base, VRAM);
	mk_printf("DRAW: card %lu %lu\n", (unsigned long)card->bar[0].base, VRAM);
	return mk_pass("bound: %u KiB, max %ux%u", i->fb_size >> 10, i->max_width, i->max_height);
}

static int
mode_list(void)
{
	static const mk_u16 want[][2] = {
		{ 800, 600 }, { 640, 480 }, { 1024, 768 }, { 1280, 720 }, { 1280, 800 }, { 1440, 900 }
	};
	static request_t q;
	unsigned i, st;

	memset(&q, 0, sizeof q);
	st = client_call(UDI_X_DISPLAY_MODES_CB_NUM, &q, 0, 0);
	if (st != UDI_OK || q.modes.total != 6 || q.modes.count != 6)
		return mk_fail("modes: status %x, %u of %u", st, q.modes.count, q.modes.total);
	for (i = 0; i < 6; i++) {
		list[i] = q.modes.mode[i];
		if (list[i].hdisplay != want[i][0] || list[i].vdisplay != want[i][1] ||
		    !(list[i].flags & UDI_X_DISPLAY_MODE_PREFERRED) != (i != 0))
			return mk_fail("mode %u: %ux%u, flags %x", i, list[i].hdisplay,
				       list[i].vdisplay, list[i].flags);
	}
	n_modes = 6;
	/* a start past the end is an empty answer */
	memset(&q, 0, sizeof q);
	q.modes.start = 6;
	st = client_call(UDI_X_DISPLAY_MODES_CB_NUM, &q, 0, 0);
	if (st != UDI_OK || q.modes.count != 0)
		return mk_fail("modes from 6: status %x, %u modes", st, q.modes.count);
	return connector_is(0) && mk_pass("6 modes, 800x600 preferred, connector dark");
}

static int
nothing_lit(const char *when)
{
	udi_x_display_rect_t r;
	unsigned a, b, c;

	rect(&r, 0, 0, 1, 1);
	a = flush(&r, 1, out, 4);
	b = flip(0);
	c = control(UDI_X_DISPLAY_CTRL_DPMS, 0);
	if (a != UDI_STAT_INVALID_STATE || b != a || c != a)
		return mk_fail("flush, flip and DPMS %s: status %x, %x, %x", when, a, b, c);
	return mk_pass("flush, flip and DPMS refused %s", when);
}

/* The client draws first. This also shows that the driver has made plain memory
 * of whatever it found. */
static int
first_mode(void)
{
	fill(1);
	return mode(640, 480, XRGB, 0, 0) && connector_is(1) && shows() &&
	       mk_host("unspoilt", 0, 0) && mk_pass("drawn before the first mode was set");
}

static int
all_modes(void)
{
	unsigned i;

	for (i = 0; i < n_modes; i++)
		if (!mode(list[i].hdisplay, list[i].vdisplay, R565, 0, 0) || !shows())
			return 0;
	/* XRGB8888 at 800x600, and not one mode more */
	if (!mode(800, 600, XRGB, 0, 0) || !shows())
		return 0;
	for (i = 2; i < n_modes; i++)
		if (set_mode(&list[i], XRGB, 0, 0) != UDI_STAT_NOT_SUPPORTED)
			return mk_fail("%ux%u in 32 bits was not refused", list[i].hdisplay,
				       list[i].vdisplay);
	return shows() && mk_pass("6 modes in 16 bits, 2 in 32 bits");
}

/* One pixel with one wrong bit, which the host has to find, and its repair. */
static int
one_pixel(unsigned x, unsigned y)
{
	udi_x_display_rect_t r;
	unsigned st;

	rect(&r, x, y, 1, 1);
	make(out, seed, now.start + y * now.pitch + x * now.bytes, now.bytes);
	out[1] ^= 8;				/* red in RGB565, green in XRGB8888 */
	st = flush(&r, 1, out, now.bytes);
	mk_printf("DRAW: mark %u %u\n", x, y);
	if (st != UDI_OK || !mk_host("differs", 0, 0))
		return st == UDI_OK ? 0 : mk_fail("one pixel: status %x", st);
	out[1] ^= 8;
	st = flush(&r, 1, out, now.bytes);
	return st == UDI_OK ? shows() : mk_fail("one pixel: status %x", st);
}

/* Four rectangles in one request, odd sizes and all corners. */
static int
rectangles(unsigned s)
{
	udi_x_display_rect_t r[4];
	unsigned long size = 0;
	unsigned i, st;

	rect(&r[0], 0, 0, 33, 7);
	rect(&r[1], now.w - 1, 50, 1, now.h - 50);
	rect(&r[2], 201, 8, 97, 21);
	rect(&r[3], 0, now.h - 3, 301, 3);
	for (i = 0; i < 4; i++) {
		mk_printf("DRAW: rect %u %u %u %u %u %lu\n", r[i].x, r[i].y, r[i].w, r[i].h, s, size);
		size += (unsigned long)r[i].w * r[i].h * now.bytes;
	}
	make(out, s, 0, size);
	st = flush(r, 4, out, size);
	return st == UDI_OK ? shows() : mk_fail("four rectangles: status %x", st);
}

static int
flushes(void)
{
	fill(2);
	return mode(640, 480, XRGB, 0, 0) && one_pixel(321, 123) && rectangles(3) &&
	       paint(0, 0, 640, 480, 4) && shows() &&
	       mode(1024, 768, R565, 0, 0) && one_pixel(1023, 767) && rectangles(5) &&
	       paint(0, 0, 1024, 768, 6) && shows() && mk_host("unspoilt", 0, 0) &&
	       mk_pass("single pixels, four rectangles and whole screens as flush data");
}

/* Every start address bit, every way to spread the pitch over its registers. */
static int
flips(void)
{
	unsigned long at, last = VRAM - 1280 * 480;
	unsigned st, bit;

	fill(7);
	if (!mode(640, 480, XRGB, 8, 4088) || !shows() || !mode(640, 480, XRGB, 4, 2568) ||
	    !shows() || !mode(640, 480, R565, 0, 0))
		return 0;
	for (bit = 2; bit <= 22; bit++) {
		at = bit < 22 ? 1UL << bit : last;
		st = flip(at);
		if (st != UDI_OK)
			return mk_fail("flip to %lu: status %x", at, st);
		now.start = at;
		mk_printf("DRAW: flip %lu\n", at);
		if ((bit == 2 || bit >= 16) && !shows())
			return 0;
	}
	/* flushes follow the flip, to the last byte of the memory */
	if (!rectangles(8) || !paint(600, 470, 40, 10, 9) || !shows() ||
	    !mk_host("unspoilt", 0, 0))
		return 0;
	if ((st = flip(last + 4)) != UDI_STAT_INVALID_STATE ||
	    (st = flip(2)) != UDI_STAT_INVALID_STATE ||
	    (st = flip(0xFFFFFFFCUL)) != UDI_STAT_INVALID_STATE)
		return mk_fail("bad flip: status %x", st);
	return shows() && mk_pass("flips over all of the memory, and none beyond it");
}

static int
bad_modes(void)
{
	udi_x_display_mode_t m = *find(640, 480);
	const struct { unsigned format; unsigned long offset, pitch; unsigned st; } bad[] = {
		{ 0, 0, 0, UDI_STAT_NOT_SUPPORTED },
		{ 7, 0, 0, UDI_STAT_NOT_SUPPORTED },
		{ XRGB, 0, 2552, UDI_STAT_INVALID_STATE },	/* shorter than a line */
		{ XRGB, 0, 2564, UDI_STAT_INVALID_STATE },	/* not a multiple of 8 */
		{ XRGB, 0, 4096, UDI_STAT_INVALID_STATE },	/* ten bits */
		{ XRGB, 0, 0xFFFFFFF8UL, UDI_STAT_INVALID_STATE },
		{ R565, 2, 0, UDI_STAT_INVALID_STATE },
		{ XRGB, VRAM - 2560 * 480 + 4, 0, UDI_STAT_INVALID_STATE },
		{ XRGB, VRAM + 4, 0, UDI_STAT_INVALID_STATE },
		{ XRGB, 0xFFFFFFFCUL, 0, UDI_STAT_INVALID_STATE }
	};
	unsigned i, st;

	for (i = 0; i < sizeof bad / sizeof bad[0]; i++)
		if ((st = set_mode(&m, bad[i].format, bad[i].offset, bad[i].pitch)) != bad[i].st)
			return mk_fail("bad mode %u: status %x, not %x", i, st, bad[i].st);
	/* timings that the registers cannot hold */
	for (i = 0; i < 12; i++) {
		m = *find(640, 480);
		switch (i) {
		case 0: m.hdisplay = 0; break;
		case 1: m.vdisplay = 0; break;
		case 2: m.hdisplay = 636; break;
		case 3: m.vtotal = 1026; break;
		case 4: m.htotal = 2088; break;
		case 5: m.flags |= UDI_X_DISPLAY_MODE_INTERLACE; break;
		case 6: m.vdisplay = 491; break;		/* after the sync start */
		case 7: m.vsync_start = 1024; m.vsync_end = m.vtotal = 1025; break;
		case 8: m.hsync_start = 2056; m.hsync_end = 2072; m.htotal = 2080; break;
		case 9: m.hsync_end = m.hsync_start + 4; break;	/* inside a character */
		case 10: m.vdisplay = 901; m.vsync_start = 910; m.vsync_end = 912;
			 m.vtotal = 940; break;			/* more than max_height */
		default: m.hdisplay = 1448; m.hsync_start = 1456; m.hsync_end = 1552;
			 m.htotal = 1600; break;
		}
		if ((st = set_mode(&m, R565, 0, 0)) != UDI_STAT_NOT_SUPPORTED)
			return mk_fail("bad timing %u: status %x", i, st);
	}
	return 1;
}

static int
bad_flushes(void)
{
	const unsigned w = now.w, h = now.h, row = w * now.bytes;
	const struct { unsigned n, x, y, w, h; unsigned long size; } bad[] = {
		{ 0, 0, 0, 1, 1, 4 }, { 5, 0, 0, 1, 1, 64 }, { 1, 1, 0, w, 1, row },
		{ 1, 0, h - 1, w, 2, 2 * row }, { 1, 65535, 0, 2, 1, 8 }, { 1, 0, 65535, 1, 2, 8 },
		{ 1, 0, 0, w, 2, 2 * row - 1 }, { 1, 0, 0, 0, 1, 4 }, { 1, 0, 0, 1, 0, 4 },
		{ 2, 0, 0, 4, 4, 32 * now.bytes - 1 }
	};
	udi_x_display_rect_t r[5];
	unsigned i, k, st;

	make(out, 99, 0, 2 * row);		/* would show */
	for (i = 0; i < sizeof bad / sizeof bad[0]; i++) {
		for (k = 0; k < 5; k++)
			rect(&r[k], bad[i].x, bad[i].y, bad[i].w, bad[i].h);
		st = flush(r, bad[i].n, out, bad[i].size);
		if (st != UDI_STAT_NOT_UNDERSTOOD)
			return mk_fail("bad flush %u: status %x", i, st);
	}
	rect(&r[0], 0, 0, w, h);
	st = flush(r, 1, 0, 0);			/* drawn in place: nothing to do */
	return st == UDI_OK || mk_fail("flush without data: status %x", st);
}

static int
refusals(void)
{
	static request_t q;
	unsigned kind, st;

	fill(10);
	if (!mode(640, 480, XRGB, 0, 0) || !bad_modes() || !bad_flushes())
		return 0;
	/* There is only connector 0. */
	for (kind = UDI_X_DISPLAY_CONN_CB_NUM; kind <= UDI_X_DISPLAY_CTRL_CB_NUM; kind++) {
		memset(&q, 0, sizeof q);
		switch (kind) {
		case UDI_X_DISPLAY_CONN_CB_NUM: q.conn.connector = 1; break;
		case UDI_X_DISPLAY_MODES_CB_NUM: q.modes.connector = 1; break;
		case UDI_X_DISPLAY_MODESET_CB_NUM:
			q.modeset.connector = 1;
			q.modeset.flags = UDI_X_DISPLAY_MODESET_OFF;
			break;
		case UDI_X_DISPLAY_FLIP_CB_NUM: q.flip.connector = 1; q.flip.fb_offset = 1024; break;
		case UDI_X_DISPLAY_FLUSH_CB_NUM:
			q.flush.connector = 1;
			q.flush.n_rects = 1;
			rect(&q.flush.rect[0], 0, 0, 1, 1);
			break;
		default:
			q.ctrl.connector = 1;
			q.ctrl.op = UDI_X_DISPLAY_CTRL_DPMS;
			q.ctrl.value = 3;
			break;
		}
		st = client_call(kind, &q, kind == UDI_X_DISPLAY_FLUSH_CB_NUM ? out : 0, 4);
		if (st != UDI_STAT_NOT_UNDERSTOOD)
			return mk_fail("connector 1, request %u: status %x", kind, st);
	}
	if ((st = control(UDI_X_DISPLAY_CTRL_DPMS, 4)) != UDI_STAT_NOT_UNDERSTOOD ||
	    (st = control(UDI_X_DISPLAY_CTRL_SET_BACKLIGHT, 1)) != UDI_STAT_NOT_SUPPORTED ||
	    (st = control(UDI_X_DISPLAY_CTRL_VBLANK_ON, 0)) != UDI_STAT_NOT_SUPPORTED)
		return mk_fail("bad control request: status %x", st);
	return connector_is(1) && shows() && mk_host("unspoilt", 0, 0) &&
	       mk_pass("bad requests refused, picture and memory unchanged");
}

static int
power(void)
{
	unsigned st, level;

	fill(11);
	if (!mode(800, 600, R565, 4096, 0) || !shows())
		return 0;
	for (level = 1; level <= 3; level++)
		if ((st = control(UDI_X_DISPLAY_CTRL_DPMS, level)) != UDI_OK)
			return mk_fail("DPMS level %u: status %x", level, st);
	/* The buffer can change in the dark. */
	if (!connector_is(0) || !mk_host("dark", 0, 0) || !paint(10, 20, 300, 200, 12) ||
	    !mk_host("dark", 0, 0) || !mk_host("unspoilt", 0, 0))
		return 0;
	st = control(UDI_X_DISPLAY_CTRL_DPMS, 0);
	if (st != UDI_OK)
		return mk_fail("DPMS on: status %x", st);
	return connector_is(1) && shows() && mk_pass("DPMS off is black, on is the same buffer");
}

/* n flushes of the same place at once. Data k is at out + k * the result. */
static unsigned long
burst(request_t *q, unsigned n, unsigned w, unsigned h, unsigned s)
{
	const unsigned long size = (unsigned long)w * h * now.bytes;
	unsigned k;

	for (k = 0; k < n; k++) {
		make(out + k * size, s + k, 0, size);
		memset(&q[k], 0, sizeof q[k]);
		q[k].flush.n_rects = 1;
		rect(&q[k].flush.rect[0], 8, 9, w, h);
		if (!client_send((int)k, UDI_X_DISPLAY_FLUSH_CB_NUM, &q[k], out + k * size, size))
			return 0;
	}
	return size;
}

/* Wait for the burst. *ok ended well, and the others have to come after those,
 * with status st. */
static int
collect(unsigned n, unsigned st, unsigned *ok)
{
	mk_u64 end = mk_ticks + 20000;
	unsigned k, got;

	for (*ok = 0, k = 0; k < n; k++) {
		while (!client_done((int)k, &got)) {
			if (mk_ticks > end)
				return mk_fail("no answer to request %u", k);
			mk_udi_run(1);
		}
		if (got == UDI_OK && *ok == k)
			(*ok)++;
		else if (got != st)
			return mk_fail("request %u: status %x", k, got);
	}
	return 1;
}

static request_t many[REQUESTS];
static unsigned n_sent;

static int
last_answered(void)
{
	return client_answered((int)n_sent - 1);
}

/* The last flush wins, so the screen shows their order. In the "deferred" boot
 * the first one still waits when the others arrive: the driver takes as many as
 * it promised and refuses the rest. */
static int
queue(void)
{
	const int deferred = is_variant("deferred");
	const unsigned n = n_sent = deferred ? REQUESTS : QUEUE;
	unsigned ok;

	cirrus_late_hold = deferred;
	if (!burst(many, n, 100, 50, 20) || !mk_wait(last_answered, 20000))
		return mk_fail("queue: not sent or not answered");
	if (deferred && client_answered(0))
		return mk_fail("queue: the first flush did not wait");
	cirrus_late_hold = 0;
	if (!collect(n, deferred ? UDI_STAT_BUSY : UDI_OK, &ok))
		return 0;
	if (ok != QUEUE)
		return mk_fail("queue: %u of %u flushes done", ok, n);
	mk_printf("DRAW: rect 8 9 100 50 %u 0\n", 20 + QUEUE - 1);
	return shows() && mk_pass("%u flushes at once, %u done in order, %u refused", n, ok, n - ok);
}

/* The card stops decoding memory addresses: reads give nothing useful and writes
 * are lost. A modeset has to notice, and the next one has to work again. */
static int
silent(void)
{
	const unsigned command = mk_pci_read(card->bdf, 4, 2);
	udi_x_display_rect_t r;
	unsigned st;

	mk_pci_write(card->bdf, 4, 2, command & ~2U);
	st = set_mode(find(800, 600), XRGB, 0, 0);
	mk_pci_write(card->bdf, 4, 2, command);
	if (st != UDI_STAT_HW_PROBLEM)
		return mk_fail("modeset without a card: status %x", st);
	rect(&r, 0, 0, 1, 1);
	if (!connector_is(0) || (st = flush(&r, 1, out, 4)) != UDI_STAT_INVALID_STATE)
		return mk_fail("after the failed modeset: status %x", st);
	return mode(800, 600, XRGB, 0, 0) && connector_is(1) && shows() &&
	       mk_host("unspoilt", 0, 0) && mk_pass("a modeset without an answer fails, the next works");
}

static int
off(void)
{
	unsigned st = mode_off();

	if (st != UDI_OK)
		return mk_fail("mode off: status %x", st);
	return connector_is(0) && mk_host("dark", 0, 0) && mk_host("unspoilt", 0, 0) &&
	       nothing_lit("with the mode off");
}

/* Register access normally ends at once in this host, so the driver has done
 * every flush before the unbind reaches it. In the "deferred" boot the unbind
 * finds the first flush in progress. That one ends, the others are terminated.
 * Each is answered once, and the picture stays for the next console. */
static int
unbind(void)
{
	const unsigned done = is_variant("deferred") ? 1 : 6;
	unsigned long heap = mk_udi_heap_used();
	unsigned ok;

	fill(30);
	if (!mode(640, 480, XRGB, 0, 0) || !shows())
		return 0;
	n_sent = 6;
	cirrus_late_hold = is_variant("deferred");
	if (!burst(many, 6, 100, 100, 31) || !mk_unbind_start("udi_cirrus") ||
	    !mk_wait(last_answered, 20000))
		return mk_fail("unbind: the last flush was not answered");
	if (cirrus_late_hold && (client_answered(0) || mk_unbind_done()))
		return mk_fail("unbind: did not wait for the flush in progress");
	cirrus_late_hold = 0;
	if (!mk_wait(mk_unbind_done, 5000) || mk_bound("udi_cirrus") || mk_bound("cirrusclient"))
		return mk_fail("unbind did not finish");
	if (!collect(6, UDI_STAT_TERMINATED, &ok))
		return 0;
	if (ok != done)
		return mk_fail("unbind: %u flushes done, not %u", ok, done);
	if (mk_udi_heap_used() + 16384 > heap)
		return mk_fail("unbind: heap %lu -> %lu", heap, mk_udi_heap_used());
	mk_printf("DRAW: rect 8 9 100 100 %u 0\n", 31 + ok - 1);
	return shows() && mk_host("unspoilt", 0, 0) &&
	       mk_pass("unbound: %u flushes done, %u terminated, the picture stays", ok, 6 - ok);
}

static void
test(void)
{
	mk_udi_report();
	/* The driver has to refuse the card. run.sh looks for the reason. When a
	 * bind fails, the environment takes the driver away from other cards as
	 * well, so there is nothing more to see in the "second" boot. */
	if (is_variant("nobar") || is_variant("second")) {
		mk_pass("the boot goes on after a refused card");
		return;
	}
	if (is_variant("deferred") && cirrus_late_count == 0)
		mk_fail("no register script was deferred");
	if (!bound() || (is_variant("leftover") && !leftover()))
		return;
#ifdef __x86_64__
	/* SeaBIOS has run the VGA BIOS. */
	if (is_variant("") &&
	    !(mk_host("text", 0, 0) && mk_pass("the driver left the firmware's text screen alone")))
		return;
#endif
	(void)(mode_list() && nothing_lit("before the first mode") && first_mode() && all_modes() &&
	       flushes() && flips() && refusals() && power() && queue() && silent() &&
	       off() && unbind());
}

MK_GROUP = { .name = "cirrus", .setup = setup, .test = test, .skip = "displaymap" };
