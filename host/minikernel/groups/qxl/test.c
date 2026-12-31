/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* QEMU's qxl-vga and qxl through udi_qxl. drive.py keeps its own copy of the
 * framebuffer and of the screen from the "DRAW:" lines printed here, and
 * compares screendumps and the adapter's memory with them. */
#define UDI_VERSION	0x101
#include <udi.h>
#include "group.h"
#include "mk_udi.h"
#include "client.h"
#include "qxl_hw.h"

#define XRGB	UDI_X_DISPLAY_FMT_XRGB8888
#define BPP	4			/* bytes per pixel */
#define PERIOD	65521			/* of the test data, see drive.py */
#define QUEUE	8			/* the driver's max_req */
#define BAND	(1UL << 18)		/* bytes per flush */
#define GAP	65536UL			/* the driver's part, after the framebuffer */

static const mk_pci_dev_t *card;
static mk_u8 *ram;			/* BAR 0 */
static mk_u8 *fb;			/* the framebuffer in it */
static unsigned long fb_size;
static mk_u8 *header;			/* the RAM header */
static udi_x_display_mode_t list[48];
static unsigned n_modes;
static struct {				/* what is on the screen */
	unsigned w, h;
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

/* The guest's part of a refusal: "refused" is a boot in which bind fails. */
static int
refused(void)
{
	return is_variant("old") || is_variant("noports") || is_variant("noirq");
}

/* ---- the adapter behind the driver's back ------------------------------------------- */

static volatile mk_u32 *
word(mk_u8 *p, unsigned long at)
{
	return (volatile mk_u32 *)(p + at);
}

static void
port(unsigned n, unsigned value)
{
	mk_outb((mk_u16)(card->bar[3].base + n), (mk_u8)value);
}

/* The adapter ignores everything but a reset after a bad command. */
static void
upset(void)
{
	port(9, 99);				/* delete memory slot 99 */
}

/* Before UDI starts. In the "leftover" boot, leave the state of an earlier
 * driver: a small screen, a monitor of another size, all interrupts on and
 * pending, and the adapter upset. */
static void
setup(void)
{
	const unsigned long hdr = 0x1000000UL - 8192;
	mk_u64 end = mk_ticks + 5000;

	card = mk_pci_by_id(0x1b36, 0x0100, 0);
	if (!card)
		return;
	mk_pci_write(card->bdf, 4, 2, mk_pci_read(card->bdf, 4, 2) | 3);
	if (is_variant("noirq"))
		((mk_pci_dev_t *)card)->irq = 0xFF;	/* attaching fails */
	if (is_variant("noports"))
		mk_pci_write(card->bdf, 0x1C, 4, 0);
	if (!is_variant("leftover"))
		return;
	ram = mk_mmio_map(card->bar[0].base, card->bar[0].size);
	header = ram + hdr;
	*word(header, RAM_INT_MASK) = ~0U;
	*word(header, RAM_MEM_SLOT) = (mk_u32)card->bar[0].base;
	*word(header, RAM_MEM_SLOT + 4) = 0;
	*word(header, RAM_MEM_SLOT + 8) = (mk_u32)card->bar[0].base + 0x800000;
	*word(header, RAM_MEM_SLOT + 12) = 0;
	port(8, 1);				/* memory slot 1 */
	*word(header, RAM_CREATE_SURFACE + SURF_WIDTH) = 320;
	*word(header, RAM_CREATE_SURFACE + SURF_HEIGHT) = 200;
	*word(header, RAM_CREATE_SURFACE + SURF_STRIDE) = 1280;
	*word(header, RAM_CREATE_SURFACE + SURF_FORMAT) = SURF_FMT_XRGB8888;
	*word(header, RAM_CREATE_SURFACE + SURF_MEM) = 4096;
	*word(header, RAM_CREATE_SURFACE + SURF_MEM + 4) = 1U << 24;
	port(12, 0);				/* create the primary surface */
	*word(ram, MC_COUNT) = 1;
	*word(ram, MC_HEAD_WIDTH) = 300;
	*word(ram, MC_HEAD_HEIGHT) = 150;
	*word(header, RAM_MONITORS_CONFIG) = 0;
	*word(header, RAM_MONITORS_CONFIG + 4) = 1U << 24;
	port(IO_MONITORS_CONFIG_ASYNC, 0);
	while (!(*word(header, RAM_INT_PENDING) & INT_IO_CMD) && mk_ticks < end)
		;
	upset();
	mk_printf("leftover: pending %x\n", *word(header, RAM_INT_PENDING));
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
	now.pitch = q.modeset.pitch;
	now.start = offset;
	mk_printf("DRAW: mode %u %u %lu %lu\n", now.w, now.h, now.pitch, now.start);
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
mode(unsigned w, unsigned h, unsigned long offset, unsigned long pitch)
{
	unsigned st = set_mode(find(w, h), XRGB, offset, pitch);

	if (st != UDI_OK || now.w != w || now.h != h)
		return mk_fail("mode %ux%u: status %x", w, h, st);
	if (now.pitch != (pitch ? pitch : (unsigned long)w * BPP))
		return mk_fail("mode %ux%u: pitch %lu", w, h, now.pitch);
	return 1;
}

static int
connector_is(int active)
{
	static request_t q;
	unsigned st, hpd = is_variant("rev3") ? 0 : UDI_X_DISPLAY_CONN_HPD;

	memset(&q, 0, sizeof q);
	st = client_call(UDI_X_DISPLAY_CONN_CB_NUM, &q, 0, 0);
	if (st != UDI_OK || q.conn.status != UDI_X_DISPLAY_CONNECTED ||
	    q.conn.flags != (hpd | (active ? UDI_X_DISPLAY_CONN_ACTIVE : 0)) ||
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

/* Words from byte `at' of the framebuffer on, through the mapping. */
static void
put(unsigned long at, const mk_u8 *t, unsigned long from, unsigned long n)
{
	unsigned long i;
	mk_u32 v;
	int k;

	for (i = 0, from %= PERIOD; i < n; i += 4) {
		for (v = 0, k = 0; k < 32; k += 8) {
			v |= (mk_u32)t[from] << k;
			from = from + 1 == PERIOD ? 0 : from + 1;
		}
		*word(fb, at + i) = v;
	}
}

/* All of the framebuffer. This does not change the screen. */
static void
fill(unsigned s)
{
	put(0, tile(s), 0, fb_size);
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
	const unsigned long row = (unsigned long)w * BPP;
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

static int
unspoilt(void)
{
	return mk_host("unspoilt", 0, 0);
}

/* ---- the checks, in order ---------------------------------------------------------- */

static int
bound(void)
{
	const udi_x_display_bind_cb_t *i = client_bound();
	const int big = is_variant("secondary");
	const unsigned long total = big ? 64UL << 20 : 16UL << 20;
	const unsigned long surface = big ? 16UL << 20 : 8UL << 20;
	unsigned caps = UDI_X_DISPLAY_CAP_FB_MAPPABLE | UDI_X_DISPLAY_CAP_NEEDS_FLUSH |
			UDI_X_DISPLAY_CAP_FLUSH_DATA | UDI_X_DISPLAY_CAP_FLIP;

	if (!is_variant("rev3"))
		caps |= UDI_X_DISPLAY_CAP_HOTPLUG;
	if (!card || !i)
		return mk_fail("no driver is bound to the display");
	if (card->bar[0].size != total || i->vendor_id != 0x1b36 || i->device_id != 0x0100 ||
	    i->fb_regset != 0 || i->fb_offset != surface ||
	    i->fb_size != total - surface - 8192 - GAP || i->n_connectors != 1 ||
	    i->n_pipes != 1 || i->n_planes != 1 || i->max_req != QUEUE || i->n_ind != 1 ||
	    i->pitch_align != 4 || i->max_width != (big ? 2560 : 1920) ||
	    i->max_height != (big ? 2048 : 1200) || i->caps != caps ||
	    i->formats != UDI_X_DISPLAY_FMT_MASK(XRGB))
		return mk_fail("caps %x, formats %x, %u bytes at %x, max %ux%u", i->caps, i->formats,
			       i->fb_size, i->fb_offset, i->max_width, i->max_height);
	ram = mk_mmio_map(card->bar[0].base, card->bar[0].size);
	fb = ram + i->fb_offset;
	fb_size = i->fb_size;
	header = fb + fb_size + GAP;
	if (*word(header, RAM_MAGIC) != RAM_MAGIC_VALUE)
		return mk_fail("RAM header: %x", *word(header, RAM_MAGIC));
	mk_printf("DRAW: card %lu %lu\n", (unsigned long)card->bar[0].base + i->fb_offset, fb_size);
	return mk_pass("bound: %u KiB, max %ux%u", i->fb_size >> 10, i->max_width, i->max_height);
}

/* w x h is the preferred mode, before `rest' others. */
static int
mode_list(unsigned w, unsigned h, unsigned rest)
{
	static request_t q;
	unsigned i = 0, k, st;

	do {
		memset(&q, 0, sizeof q);
		q.modes.start = (udi_ubit16_t)i;
		st = client_call(UDI_X_DISPLAY_MODES_CB_NUM, &q, 0, 0);
		if (st != UDI_OK || q.modes.total != rest + 1 ||
		    q.modes.count > UDI_X_DISPLAY_MODES_PER_CB || i + q.modes.count > rest + 1)
			return mk_fail("modes from %u: status %x, %u of %u", i, st, q.modes.count,
				       q.modes.total);
		for (k = 0; k < q.modes.count; k++, i++) {
			list[i] = q.modes.mode[k];
			if (!(list[i].flags & UDI_X_DISPLAY_MODE_PREFERRED) != (i != 0))
				return mk_fail("mode %u: %ux%u, flags %x", i, list[i].hdisplay,
					       list[i].vdisplay, list[i].flags);
		}
	} while (q.modes.count != 0);
	n_modes = i;
	if (n_modes != rest + 1 || list[0].hdisplay != w || list[0].vdisplay != h)
		return mk_fail("%u modes, the first is %ux%u", n_modes, list[0].hdisplay,
			       list[0].vdisplay);
	return connector_is(now.w != 0) && mk_pass("%u modes, %ux%u preferred", n_modes, w, h);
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

static int
first_mode(void)
{
	fill(1);
	return mode(640, 480, 0, 0) && connector_is(1) && shows() && unspoilt() &&
	       mk_pass("drawn before the first mode was set");
}

static int
all_modes(void)
{
	unsigned i;

	for (i = 0; i < n_modes; i++)
		if (!mode(list[i].hdisplay, list[i].vdisplay, 0, 0) ||
		    !shows())
			return 0;
	return mk_pass("all %u modes", n_modes);
}

/* What is drawn through the mapping appears with a flush, and only there. */
static int
in_place(void)
{
	udi_x_display_rect_t r[2];
	unsigned st;

	if (!mode(800, 600, 0, 0) || !shows())
		return 0;
	fill(2);
	if (!shows())
		return 0;
	rect(&r[0], 3, 5, 201, 77);
	rect(&r[1], 700, 599, 100, 1);
	st = flush(r, 2, 0, 0);
	if (st != UDI_OK)
		return mk_fail("flush without data: status %x", st);
	mk_printf("DRAW: show 3 5 201 77\nDRAW: show 700 599 100 1\n");
	return shows() && unspoilt() && mk_pass("the framebuffer shows up where it is flushed");
}

/* One pixel with one wrong bit, which the host has to find, and its repair. */
static int
one_pixel(unsigned x, unsigned y)
{
	udi_x_display_rect_t r;
	unsigned st;

	rect(&r, x, y, 1, 1);
	make(out, seed, now.start + y * now.pitch + x * BPP, BPP);
	out[1] ^= 8;				/* green */
	st = flush(&r, 1, out, BPP);
	mk_printf("DRAW: mark %u %u\n", x, y);
	if (st != UDI_OK || !mk_host("differs", 0, 0))
		return st == UDI_OK ? 0 : mk_fail("one pixel: status %x", st);
	out[1] ^= 8;
	st = flush(&r, 1, out, BPP);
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
		size += (unsigned long)r[i].w * r[i].h * BPP;
	}
	make(out, s, 0, size);
	st = flush(r, 4, out, size);
	return st == UDI_OK ? shows() : mk_fail("four rectangles: status %x", st);
}

static int
flushes(void)
{
	fill(2);
	return mode(640, 480, 0, 0) && one_pixel(321, 123) && rectangles(3) &&
	       paint(0, 0, 640, 480, 4) && shows() &&
	       mode(1440, 900, 0, 0) && one_pixel(1439, 899) && rectangles(5) &&
	       paint(0, 0, 1440, 900, 6) && shows() && unspoilt() &&
	       mk_pass("single pixels, four rectangles and whole screens as flush data");
}

/* More commands than the ring has room for, and than the driver has memory for. */
static int
many_flushes(void)
{
	mk_u64 irqs = mk_irq_count(card->irq);
	udi_x_display_rect_t r;
	unsigned i, st;

	for (i = 0; i < 150; i++) {
		rect(&r, i, 2 * i, 40, 3);
		make(out, 40, 480UL * i, 480);
		st = flush(&r, 1, out, 120 * BPP);
		if (st != UDI_OK)
			return mk_fail("flush %u of 150: status %x", i, st);
		mk_printf("DRAW: rect %u %u 40 3 40 %u\n", i, 2 * i, 480 * i);
	}
	irqs = mk_irq_count(card->irq) - irqs;
	if (irqs < 150)
		return mk_fail("%lu interrupts for 150 flushes", irqs);
	return shows() && mk_pass("150 flushes, at least one interrupt each");
}

static int
flips(void)
{
	const unsigned long last = fb_size - 2560 * 480;
	unsigned long at;
	unsigned st, bit;

	fill(7);
	/* the longest pitch: seven rows of the framebuffer's end */
	if (!mode(640, 480, 8, 16372) || !shows() || !mode(640, 480, 4, 2564) ||
	    !shows() || !mode(640, 480, 0, 0))
		return 0;
	for (bit = 2; bit <= 23; bit++) {
		at = bit < 23 ? 1UL << bit : last;
		st = flip(at);
		if (st != UDI_OK)
			return mk_fail("flip to %lu: status %x", at, st);
		now.start = at;
		mk_printf("DRAW: flip %lu\n", at);
		if ((bit == 2 || bit >= 20) && !shows())
			return 0;
	}
	/* flushes follow the flip, to the last byte of the memory */
	if (!rectangles(8) || !paint(600, 470, 40, 10, 9) || !shows() || !unspoilt())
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
		{ UDI_X_DISPLAY_FMT_RGB565, 0, 0, UDI_STAT_NOT_SUPPORTED },
		{ XRGB, 0, 2556, UDI_STAT_INVALID_STATE },	/* shorter than a line */
		{ XRGB, 0, 2562, UDI_STAT_INVALID_STATE },	/* not a multiple of 4 */
		{ XRGB, 0, 65540, UDI_STAT_INVALID_STATE },
		{ XRGB, 0, 0xFFFFFFFCUL, UDI_STAT_INVALID_STATE },
		{ XRGB, 2, 0, UDI_STAT_INVALID_STATE },
		{ XRGB, fb_size - 2560 * 480 + 4, 0, UDI_STAT_INVALID_STATE },
		{ XRGB, fb_size + 4, 0, UDI_STAT_INVALID_STATE },
		{ XRGB, 0xFFFFFFFCUL, 0, UDI_STAT_INVALID_STATE }
	};
	unsigned i, st;

	for (i = 0; i < sizeof bad / sizeof bad[0]; i++)
		if ((st = set_mode(&m, bad[i].format, bad[i].offset, bad[i].pitch)) != bad[i].st)
			return mk_fail("bad mode %u: status %x, not %x", i, st, bad[i].st);
	for (i = 0; i < 6; i++) {
		m = *find(640, 480);
		switch (i) {
		case 0: m.hdisplay = 0; break;
		case 1: m.vdisplay = 0; break;
		case 2: m.hdisplay = client_bound()->max_width + 1; break;
		case 3: m.vdisplay = client_bound()->max_height + 1; break;
		case 4: m.flags |= UDI_X_DISPLAY_MODE_INTERLACE; break;
		default:			/* too much memory in total */
			m.hdisplay = client_bound()->max_width;
			m.vdisplay = client_bound()->max_height;
			break;
		}
		if ((st = set_mode(&m, XRGB, 0, 0)) != UDI_STAT_NOT_SUPPORTED)
			return mk_fail("bad timing %u: status %x", i, st);
	}
	return 1;
}

static int
bad_flushes(void)
{
	const unsigned w = now.w, h = now.h, row = w * BPP;
	const struct { unsigned n, x, y, w, h; unsigned long size; } bad[] = {
		{ 0, 0, 0, 1, 1, 4 }, { 5, 0, 0, 1, 1, 64 }, { 1, 1, 0, w, 1, row },
		{ 1, 0, h - 1, w, 2, 2 * row }, { 1, 65535, 0, 2, 1, 8 }, { 1, 0, 65535, 1, 2, 8 },
		{ 1, 0, 0, w, 2, 2 * row - 1 }, { 1, 0, 0, 0, 1, 4 }, { 1, 0, 0, 1, 0, 4 },
		{ 2, 0, 0, 4, 4, 32 * BPP - 1 }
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
	return 1;
}

static int
refusals(void)
{
	static request_t q;
	unsigned kind, st;

	fill(10);
	if (!mode(640, 480, 0, 0) || !bad_modes() || !bad_flushes())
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
	return connector_is(1) && shows() && unspoilt() &&
	       mk_pass("bad requests refused, picture and memory unchanged");
}

static int
power(void)
{
	unsigned st, level;

	fill(11);
	if (!mode(800, 600, 4096, 0) || !shows())
		return 0;
	for (level = 1; level <= 3; level++)
		if ((st = control(UDI_X_DISPLAY_CTRL_DPMS, level)) != UDI_OK)
			return mk_fail("DPMS level %u: status %x", level, st);
	/* The buffer can change in the dark. */
	if (!connector_is(0) || !mk_host("dark", 0, 0) || !paint(10, 20, 300, 200, 12) ||
	    !mk_host("dark", 0, 0) || !unspoilt())
		return 0;
	if ((st = flip(8192)) != UDI_OK)
		return mk_fail("flip in the dark: status %x", st);
	now.start = 8192;
	mk_printf("DRAW: flip 8192\n");
	if (!mk_host("dark", 0, 0))
		return 0;
	st = control(UDI_X_DISPLAY_CTRL_DPMS, 0);
	if (st != UDI_OK)
		return mk_fail("DPMS on: status %x", st);
	return connector_is(1) && shows() && mk_pass("DPMS off is black, on shows the framebuffer");
}

/* ---- faults ------------------------------------------------------------------------ */

/* n flushes of the same place at once. Data k is at out + k * the result. */
static unsigned long
burst(request_t *q, unsigned n, unsigned w, unsigned h, unsigned s)
{
	const unsigned long size = (unsigned long)w * h * BPP;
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
	mk_u64 end = mk_ticks + 30000;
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

/* With the adapter's interrupts masked the first request takes a second, until
 * the driver's timer. So the queue is really full. */
static int
queue(void)
{
	mk_u64 start = mk_ticks;
	unsigned ok;

	*word(header, RAM_INT_MASK) = 0;
	if (!burst(many, QUEUE + 1, 100, 50, 20) || !collect(QUEUE + 1, UDI_STAT_BUSY, &ok))
		return mk_fail("queue: not sent");
	if (ok != QUEUE || mk_ticks - start < 900)
		return mk_fail("queue: %u requests done in %lu ms", ok, mk_ticks - start);
	mk_printf("DRAW: rect 8 9 100 50 %u 0\n", 20 + QUEUE - 1);
	return shows() && mk_pass("%u flushes at once, in order, and one too many. "
				  "A missed interrupt costs a second", QUEUE);
}

/* The adapter stops working: first while the driver does nothing, then without
 * telling, so that the next request finds out. */
static int
errors(void)
{
	udi_x_display_rect_t r;
	mk_u64 irqs = mk_irq_count(card->irq);
	unsigned st;

	upset();
	mk_udi_run(300);
	if (mk_irq_count(card->irq) == irqs)
		return mk_fail("no error interrupt");
	if (!connector_is(1) || !paint(20, 20, 50, 50, 13) || !shows() || !unspoilt())
		return 0;
	mk_pass("the driver restarted an adapter that reported an error");

	*word(header, RAM_INT_MASK) = 0;
	upset();
	rect(&r, 100, 100, 10, 10);
	make(out, 14, 0, 100 * BPP);
	st = flush(&r, 1, out, 100 * BPP);
	/* It failed, but the pixels are in the framebuffer that is shown again. */
	mk_printf("DRAW: rect 100 100 10 10 14 0\n");
	if (st != UDI_STAT_HW_PROBLEM)
		return mk_fail("flush on an adapter that ignores it: status %x", st);
	return connector_is(1) && shows() && paint(30, 30, 50, 50, 15) && shows() &&
	       unspoilt() && mk_pass("a request failed, and the picture came back");
}

/* Spoil the list of released commands that the adapter returns next. */
static int
bad_release(void)
{
	udi_x_display_rect_t r;
	unsigned i, st = UDI_OK, failed = 0;

	rect(&r, 0, 0, 8, 8);
	if (!paint(0, 0, 8, 8, 16))
		return 0;
	i = *word(header, RAM_RELEASE_RING + RING_PROD) % RELEASE_RING_SIZE;
	if (*word(header, RAM_RELEASE_RING + RING_ITEMS + 8 * i) == 0)
		return mk_fail("release ring: no command");
	*word(header, RAM_RELEASE_RING + RING_ITEMS + 8 * i) = 0x7FFFFFFF;
	for (i = 0; i < 60; i++) {
		st = flush(&r, 1, 0, 0);
		if (st == UDI_STAT_HW_PROBLEM)
			failed++;
		else if (st != UDI_OK)
			break;
	}
	if (i != 60 || failed != 1)
		return mk_fail("bad release: %u flushes, %u failed, status %x", i, failed, st);
	return paint(40, 40, 50, 50, 17) && shows() && unspoilt() &&
	       mk_pass("an impossible release restarts the adapter");
}

static int
off(void)
{
	unsigned st = mode_off();

	if (st != UDI_OK)
		return mk_fail("mode off: status %x", st);
	return connector_is(0) && mk_host("dark", 0, 0) && unspoilt() &&
	       nothing_lit("with the mode off");
}

/* The masked interrupt keeps the first flush in the adapter until the timer. */
static int
unbind(void)
{
	unsigned long heap = mk_udi_heap_used();
	unsigned ok;

	fill(30);
	if (!mode(640, 480, 0, 0) || !shows())
		return 0;
	*word(header, RAM_INT_MASK) = 0;
	if (!burst(many, 6, 100, 100, 31) || !mk_unbind_start("udi_qxl") ||
	    !mk_wait(mk_unbind_done, 10000) ||
	    mk_bound("udi_qxl") != is_variant("two") || client_bound())
		return mk_fail("unbind did not finish");
	if (!collect(6, UDI_STAT_TERMINATED, &ok))
		return 0;
	if (ok != 1)
		return mk_fail("unbind: %u flushes done", ok);
	if (mk_udi_heap_used() + 16384 > heap)
		return mk_fail("unbind: heap %lu -> %lu", heap, mk_udi_heap_used());
	if (*word(header, RAM_INT_MASK) != 0 || (mk_pci_read(card->bdf, 4, 2) & CMD_INTX_OFF))
		return mk_fail("unbind: interrupt mask %x, command register %x",
			       *word(header, RAM_INT_MASK), mk_pci_read(card->bdf, 4, 2));
	mk_printf("DRAW: rect 8 9 100 100 31 0\n");
	return shows() && unspoilt() &&
	       mk_pass("unbound during a flush: 5 others terminated, the picture stays");
}

/* ---- a remote user ------------------------------------------------------------------ */

static int
hotplugs(void)
{
	static unsigned seen;

	if (client_hotplugs() == seen)
		return 0;
	seen++;
	return client_hotplugs() == seen;
}

/* INTx is off, but the adapter wants to interrupt because of a new size. */
static int
resized(void)
{
	return (*word(header, RAM_INT_PENDING) & INT_MONITORS) != 0 &&
	       (mk_pci_read(card->bdf, 4, 4) >> 16 & STS_INTX) != 0;
}

/* A SPICE client on the host. It sees what the driver draws, and the size of
 * its window becomes the preferred mode. */
static int
remote(void)
{
	udi_x_display_rect_t r;
	unsigned i, st, slow = 0, slowest = 0;
	mk_u64 at;

	fill(50);
	/* the size from QEMU's command line */
	if (!mode_list(1234, 500, 23) || !mode(1234, 500, 0, 0) || !shows() ||
	    !mk_host("connect", 0, 0) || !mk_host("remote", 0, 0))
		return 0;
	if (!rectangles(51) || !mk_host("remote", 0, 0))
		return 0;
	mk_pass("a remote client sees the same pixels");

	if (!mk_host("resize 902 702", 0, 0) || !mk_wait(hotplugs, 10000))
		return mk_fail("no hot-plug event for a new size");
	if (!mode_list(902, 702, 23) || !mode(902, 702, 4096, 0) || !shows() ||
	    !mk_host("remote", 0, 0) || !paint(1, 1, 900, 700, 52) || !mk_host("remote", 0, 0))
		return 0;
	/* too large for the adapter's memory */
	if (!mk_host("resize 4000 3000", 0, 0) || !mk_wait(hotplugs, 10000))
		return mk_fail("no hot-plug event for a size that is too large");
	if (!mode_list(1024, 768, 22))
		return 0;

	/* The driver finds a new size, even if it missed the bit that says so. */
	mk_pci_write(card->bdf, 4, 2, mk_pci_read(card->bdf, 4, 2) | CMD_INTX_OFF);
	if (!mk_host("resize 906 706", 0, 0) || !mk_wait(resized, 10000))
		return mk_fail("the adapter did not report a new size");
	*word(header, RAM_INT_PENDING) = 0;
	mk_pci_write(card->bdf, 4, 2, mk_pci_read(card->bdf, 4, 2) & ~CMD_INTX_OFF);
	if (!mk_wait(hotplugs, 10000) || !mode_list(906, 706, 23))
		return mk_fail("a new size was missed");

	/* A new size and an error together. The restart resets the size in the
	 * ROM as well. */
	mk_pci_write(card->bdf, 4, 2, mk_pci_read(card->bdf, 4, 2) | CMD_INTX_OFF);
	if (!mk_host("resize 910 710", 0, 0) || !mk_wait(resized, 10000))
		return mk_fail("the adapter did not report a new size");
	upset();
	mk_pci_write(card->bdf, 4, 2, mk_pci_read(card->bdf, 4, 2) & ~CMD_INTX_OFF);
	if (!mk_wait(hotplugs, 10000))
		return mk_fail("a new size was lost in a restart");
	mk_udi_run(300);
	if (!mode_list(910, 710, 23) || !shows() || !mk_host("remote", 0, 0))
		return 0;

	/* The server waits for a client that does not read. Meanwhile the user
	 * changes the window twice, and the last size has to arrive. */
	if (!mk_host("stall", 0, 0) || !mk_host("later 904 704 3", 0, 0) ||
	    !mk_host("later 908 708 4", 0, 0))
		return 0;
	rect(&r, 0, 0, now.w, now.h);
	for (i = 0; i < 120; i++) {
		at = mk_ticks;
		st = flush(&r, 1, 0, 0);
		if (st != UDI_OK)
			return mk_fail("flush %u to a slow client: status %x", i, st);
		slow += mk_ticks - at > 900;
		slowest = mk_ticks - at > slowest ? (unsigned)(mk_ticks - at) : slowest;
	}
	if (slowest < 2000 || slow > 3)
		return mk_fail("%u flushes waited, up to %u ms", slow, slowest);
	/* one event or two */
	if (!mk_wait(hotplugs, 10000))
		return mk_fail("no hot-plug event for a size that came during a flush");
	mk_udi_run(300);
	if (!mode_list(908, 708, 23))
		return 0;
	return shows() && mk_host("remote", 0, 0) &&
	       mk_pass("a flush waited for a slow client, and no window size got lost");
}

/* An adapter that does not even report its error, for longer than SPICE needs
 * to drop a dead client. */
static int
hang(void)
{
	udi_x_display_rect_t r;
	mk_u64 start;
	unsigned st;

	fill(60);
	if (!mode(800, 600, 0, 0) || !shows())
		return 0;
	*word(header, RAM_INT_MASK) = 0;
	upset();
	*word(header, RAM_INT_PENDING) = 0;
	start = mk_ticks;
	rect(&r, 0, 0, 10, 10);
	st = flush(&r, 1, 0, 0);
	if (st != UDI_STAT_HW_PROBLEM || mk_ticks - start < 35000)
		return mk_fail("hang: status %x after %lu ms", st, mk_ticks - start);
	return shows() && paint(5, 5, 100, 100, 61) && shows() &&
	       mk_pass("gave up on a silent adapter after 40 s and restarted it");
}

static void
test(void)
{
	mk_udi_report();
	if (refused()) {
		mk_pass("the boot goes on after a refused adapter");
		return;
	}
	if (!bound())
		return;
	if (is_variant("spice")) {
		(void)(remote() && unbind());
		return;
	}
	if (is_variant("hang")) {
		(void)(mode_list(1024, 768, 22) && hang() && unbind());
		return;
	}
	/* SeaBIOS has run the VGA BIOS. */
	if (!is_variant("leftover") && !is_variant("secondary") &&
	    !(mk_host("text", 0, 0) && mk_pass("the driver left the firmware's text screen alone")))
		return;
	(void)(mode_list(1024, 768, is_variant("secondary") ? 29 : 22) &&
	       nothing_lit("before the first mode") && first_mode() &&
	       all_modes() && in_place() && flushes() && flips() && many_flushes() &&
	       refusals() && power() && queue() && errors() && bad_release() && off() && unbind());
}

MK_GROUP = { .name = "qxl", .setup = setup, .test = test, .skip = "displaymap" };
