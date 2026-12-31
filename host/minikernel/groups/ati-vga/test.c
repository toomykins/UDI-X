/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* QEMU's ati-vga through udi_ati. drive.py keeps its own copy of the video
 * memory from the "DRAW:" lines printed here, and compares screendumps, the
 * device's memory and its registers with it. */
#define UDI_VERSION	0x101
#include <udi.h>
#include "group.h"
#include "mk_udi.h"
#include "client.h"

#define XRGB	UDI_X_DISPLAY_FMT_XRGB8888
#define R565	UDI_X_DISPLAY_FMT_RGB565
#define RAGE128	0x5046
#define RV100	0x5159
#define PERIOD	65521			/* of the test data, see drive.py */
#define QUEUE	8			/* the driver's max_req */
#define EVENTS	2			/* and n_ind */
#define BAND	(1UL << 18)		/* bytes per flush */
#define LINES	12000			/* the last start line that QEMU can do */

#define REG(card, r)	(*(volatile mk_u32 *)((card)->regs + (r)))
#define GEN_INT_CNTL	0x040
#define GEN_INT_STATUS	0x044
#define CRTC_GEN_CNTL	0x050
#define CRTC_EXT_CNTL	0x054
#define GPIO_MONID	0x068
#define CONFIG_CNTL	0x0E0

static struct card {
	const mk_pci_dev_t *pci;
	int unit;
	volatile mk_u8 *regs;		/* BAR2 */
	mk_u8 *fb;			/* BAR0 */
	unsigned long vram;		/* the driver's */
	udi_x_display_mode_t list[32];
	unsigned n_modes;
	/* what is on the screen */
	unsigned w, h, bytes;
	unsigned long pitch, start;
	unsigned seed;			/* of the last fill */
} cards[UNITS], *now = &cards[0];

static mk_u8 out[BAND];

static int
is_variant(const char *name)
{
	const char *v = mk_variant();
	unsigned long n = strlen(name);

	return strlen(v) == n && memcmp(v, name, n) == 0;
}

/* ---- before UDI starts -------------------------------------------------------------- */

static int bus_was_held;		/* the monitor kept the data line low */

/* Both lines of the monitor's bus, and a pause. */
static void
ddc(struct card *c, int clock, int data)
{
	REG(c, GPIO_MONID) = 0x06000000 | (clock ? 0 : 0x40000) | (data ? 0 : 0x20000);
	mk_udelay(5);
}

static void
ddc_start(struct card *c)
{
	ddc(c, 0, 1);
	ddc(c, 1, 1);
	ddc(c, 1, 0);
	ddc(c, 0, 0);
}

/* and a clock for the answer */
static void
ddc_byte(struct card *c, unsigned byte)
{
	int bit, data;

	for (bit = 7; bit >= -1; bit--) {
		data = bit < 0 || (byte >> bit & 1);
		ddc(c, 0, data);
		ddc(c, 1, data);
		ddc(c, 0, data);
	}
}

/* What an earlier driver may leave: byte swapping, a cursor in the picture, a
 * split address, a running interrupt, and the monitor in the middle of a byte
 * with the data line held low. */
static void
leave_a_mess(struct card *c)
{
	unsigned i;

	mk_pci_write(c->pci->bdf, 4, 2, mk_pci_read(c->pci->bdf, 4, 2) | 2);
	c->regs = mk_mmio_map(c->pci->bar[2].base, c->pci->bar[2].size);
	c->fb = mk_mmio_map(c->pci->bar[0].base, 4096);
	for (i = 0; i < 1024; i++)
		c->fb[i] = i % 16 < 8 ? 0x00 : 0xFF;		/* a white square */
	REG(c, 0x260) = 0;					/* the cursor's place */
	REG(c, 0x264) = 40 << 16 | 40;
	REG(c, 0x26C) = 0xFF0000;
	REG(c, 0x270) = 0xFFFFFF;
	REG(c, CONFIG_CNTL) = 0xF;
	REG(c, 0x200) = 0x00500063;
	REG(c, 0x208) = 0x0100020C;
	REG(c, 0x224) = 0x12340;
	REG(c, 0x228) = 0x10000;
	REG(c, 0x22C) = 0x00770077;
	REG(c, CRTC_GEN_CNTL) = 0x03010600;
	REG(c, CRTC_EXT_CNTL) = 0x8048;
	REG(c, GEN_INT_CNTL) = 1;
	/* Read from offset 0 up to the first bit, which is always 0. */
	ddc_start(c);
	ddc_byte(c, 0xA0);
	ddc_byte(c, 0);
	ddc_start(c);
	ddc_byte(c, 0xA1);
	ddc(c, 1, 1);
	bus_was_held = !(REG(c, GPIO_MONID) & 0x200);
}

static void
setup(void)
{
	mk_pci_dev_t *pci;

	/* The host reads the reference EDID there. Without a PC's firmware nobody
	 * has turned on the memory of a device that has no driver. */
	mk_pci_write(15 << 3, 4, 2, mk_pci_read(15 << 3, 4, 2) | 2);
	cards[0].pci = mk_pci_find(16 << 3);
	cards[1].pci = mk_pci_find(20 << 3);
	/* The kernel's own list says which line an interrupt has. */
	pci = (mk_pci_dev_t *)cards[0].pci;
	if (!pci)
		return;
	if (is_variant("noirq"))
		pci->irq = 0;
	if (is_variant("nobar"))
		mk_pci_write(pci->bdf, 0x18, 4, 0);
	if (is_variant("nofb"))
		mk_pci_write(pci->bdf, 0x10, 4, 0);
	if (is_variant("leftover"))
		leave_a_mess(&cards[0]);
}

static int
leftover(void)
{
	if (!bus_was_held)
		return mk_fail("left over: the monitor does not hold its data line");
	if ((REG(now, CONFIG_CNTL) & 0xF) || REG(now, GEN_INT_CNTL) ||
	    (REG(now, GEN_INT_STATUS) & 7))
		return mk_fail("left over: CONFIG_CNTL %x, GEN_INT_CNTL %x, status %x",
			       REG(now, CONFIG_CNTL), REG(now, GEN_INT_CNTL),
			       REG(now, GEN_INT_STATUS));
	return mk_pass("the driver undid the byte swapping and the interrupt it found");
}

/* ---- requests -------------------------------------------------------------------- */

static unsigned
call(unsigned kind, request_t *q)
{
	return client_call(now->unit, kind, q, 0, 0);
}

static unsigned
flush(const udi_x_display_rect_t *r, unsigned n, const void *data, unsigned long size)
{
	static request_t q;
	unsigned i;

	memset(&q, 0, sizeof q);
	for (i = 0; i < n && i < UDI_X_DISPLAY_MAX_RECTS; i++)
		q.flush.rect[i] = r[i];
	q.flush.n_rects = (udi_ubit8_t)n;
	return client_call(now->unit, UDI_X_DISPLAY_FLUSH_CB_NUM, &q, data, size);
}

static request_t last_flip;		/* the answer */

static unsigned
flip(unsigned long offset, unsigned flags, unsigned stamp)
{
	unsigned st;

	memset(&last_flip, 0, sizeof last_flip);
	last_flip.flip.fb_offset = (udi_ubit32_t)offset;
	last_flip.flip.flags = (udi_ubit8_t)flags;
	last_flip.flip.stamp = stamp;
	st = call(UDI_X_DISPLAY_FLIP_CB_NUM, &last_flip);
	if (st == UDI_OK) {
		now->start = offset;
		mk_printf("DRAW: flip %lu\n", offset);
	}
	return st;
}

static unsigned
control(unsigned op, unsigned value)
{
	static request_t q;

	memset(&q, 0, sizeof q);
	q.ctrl.op = (udi_ubit8_t)op;
	q.ctrl.value = value;
	return call(UDI_X_DISPLAY_CTRL_CB_NUM, &q);
}

static unsigned
mode_off(void)
{
	static request_t q;

	memset(&q, 0, sizeof q);
	q.modeset.flags = UDI_X_DISPLAY_MODESET_OFF;
	return call(UDI_X_DISPLAY_MODESET_CB_NUM, &q);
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
	st = call(UDI_X_DISPLAY_MODESET_CB_NUM, &q);
	if (st != UDI_OK)
		return st;
	now->w = m->hdisplay;
	now->h = m->vdisplay;
	now->bytes = format == XRGB ? 4 : 2;
	now->pitch = q.modeset.pitch;
	now->start = offset;
	mk_printf("DRAW: mode %u %u %u %lu %lu\n", now->w, now->h, now->bytes, now->pitch,
		  now->start);
	return UDI_OK;
}

static const udi_x_display_mode_t *
find(unsigned w, unsigned h)
{
	unsigned i;

	for (i = 0; i < now->n_modes; i++)
		if (now->list[i].hdisplay == w && now->list[i].vdisplay == h)
			return &now->list[i];
	return &now->list[0];
}

static int
mode(unsigned w, unsigned h, unsigned format, unsigned long offset, unsigned long pitch)
{
	unsigned st = set_mode(find(w, h), format, offset, pitch);

	if (st != UDI_OK || now->w != w || now->h != h)
		return mk_fail("mode %ux%u, format %u: status %x", w, h, format, st);
	if (now->pitch != (pitch ? pitch : ((unsigned long)w * now->bytes + 63) / 64 * 64))
		return mk_fail("mode %ux%u: pitch %lu", w, h, now->pitch);
	return 1;
}

/* Every connector request reads the EDID again. */
static request_t conn;

static int
connector_is(int active)
{
	unsigned st;

	memset(&conn, 0, sizeof conn);
	st = call(UDI_X_DISPLAY_CONN_CB_NUM, &conn);
	if (st != UDI_OK || conn.conn.status != UDI_X_DISPLAY_CONNECTED ||
	    conn.conn.flags != (active ? UDI_X_DISPLAY_CONN_ACTIVE : 0) ||
	    conn.conn.epoch != 1 || (now->n_modes != 0 && conn.conn.n_modes != now->n_modes))
		return mk_fail("connector: status %x, %u, flags %x, %u modes, epoch %u", st,
			       conn.conn.status, conn.conn.flags, conn.conn.n_modes,
			       conn.conn.epoch);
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

	for (i = 0; i < now->vram; i += 4) {
		for (v = 0, k = 0; k < 32; k += 8) {
			v |= (mk_u32)t[at] << k;
			at = at + 1 == PERIOD ? 0 : at + 1;
		}
		*(volatile mk_u32 *)(now->fb + i) = v;
	}
	now->seed = s;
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
	const unsigned long row = (unsigned long)w * now->bytes;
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

static void
use(struct card *c)
{
	now = c;
	mk_printf("DRAW: use %s\n", c == &cards[0] ? "screen" : "other");
}

/* ---- the checks, in order ---------------------------------------------------------- */

static int
bound(struct card *c)
{
	const mk_pci_dev_t *p = c->pci;
	const udi_x_display_bind_cb_t *i;
	const unsigned vblank = is_variant("noirq") ? 0 : UDI_X_DISPLAY_CAP_VBLANK;

	if (!p || p->vendor != 0x1002 || p->cls != 3 || p->sub != 0 || p->svid != 0x1AF4 ||
	    p->sid != 0x1100 || (c->unit = client_unit(p->device)) < 0)
		return mk_fail("no driver is bound to the display");
	i = client_bound(c->unit);
	if (i->vendor_id != 0x1002 || i->device_id != p->device || i->fb_regset != 0 ||
	    i->fb_offset != 0 || i->n_connectors != 1 || i->n_pipes != 1 ||
	    i->max_req != QUEUE || i->n_ind != EVENTS || i->pitch_align != 64 ||
	    i->max_width != 2048 || i->max_height != 2048 ||
	    i->fb_size != (p->bar[0].size > 64UL << 20 ? 64UL << 20 : p->bar[0].size) ||
	    i->caps != (UDI_X_DISPLAY_CAP_FB_MAPPABLE | UDI_X_DISPLAY_CAP_FLUSH_DATA |
			UDI_X_DISPLAY_CAP_FLIP | vblank) ||
	    i->formats != (UDI_X_DISPLAY_FMT_MASK(XRGB) | UDI_X_DISPLAY_FMT_MASK(R565)))
		return mk_fail("caps %x, formats %x, %u bytes, max %ux%u", i->caps, i->formats,
			       i->fb_size, i->max_width, i->max_height);
	c->vram = i->fb_size;
	c->regs = mk_mmio_map(p->bar[2].base, p->bar[2].size);
	c->fb = mk_mmio_map(p->bar[0].base, c->vram);
	use(c);
	mk_printf("DRAW: card %u %lu %lu %lu\n", p->device, (unsigned long)p->bar[0].base,
		  c->vram, (unsigned long)p->bar[2].base);
	return mk_pass("%04x bound: %lu KiB", p->device, c->vram >> 10);
}

/* The whole mode list, for the host to compare with the EDID. */
static int
mode_list(int edid)
{
	static request_t q;
	const mk_u8 *e;
	unsigned i, k, st, size;

	if (!connector_is(0))
		return 0;
	size = client_edid(now->unit, &e);
	if (size != (edid ? 128 : 0))
		return mk_fail("%u bytes of EDID", size);
	for (i = 0; i < size; i += 16) {
		mk_printf("DRAW: edid");
		for (k = 0; k < 16; k++)
			mk_printf(" %u", e[i + k]);
		mk_printf("\n");
	}
	do {
		memset(&q, 0, sizeof q);
		q.modes.start = (udi_ubit16_t)now->n_modes;
		st = call(UDI_X_DISPLAY_MODES_CB_NUM, &q);
		if (st != UDI_OK || q.modes.total != conn.conn.n_modes || q.modes.total > 32 ||
		    q.modes.count > UDI_X_DISPLAY_MODES_PER_CB ||
		    now->n_modes + q.modes.count > q.modes.total)
			return mk_fail("modes: status %x, %u of %u", st, q.modes.count,
				       q.modes.total);
		for (i = 0; i < q.modes.count; i++) {
			udi_x_display_mode_t *m = &now->list[now->n_modes++];

			*m = q.modes.mode[i];
			mk_printf("DRAW: listed %u %u %u %u %u %u %u %u %u %u\n", m->hdisplay,
				  m->hsync_start, m->hsync_end, m->htotal, m->vdisplay,
				  m->vsync_start, m->vsync_end, m->vtotal, m->clock_khz, m->flags);
		}
	} while (q.modes.count != 0);
	if (now->n_modes != conn.conn.n_modes)
		return mk_fail("%u of %u modes", now->n_modes, conn.conn.n_modes);
	mk_printf("DRAW: millimetres %u %u\n", conn.conn.width_mm, conn.conn.height_mm);
	return mk_host(edid ? "edid" : "noedid", 0, 0) &&
	       mk_pass("%u modes, %ux%u preferred, %s, connector dark", now->n_modes,
		       now->list[0].hdisplay, now->list[0].vdisplay, edid ? "EDID" : "no EDID");
}

static int
nothing_lit(const char *when)
{
	udi_x_display_rect_t r;
	unsigned a, b, c, d;

	rect(&r, 0, 0, 1, 1);
	a = flush(&r, 1, out, 4);
	b = flip(0, 0, 0);
	c = control(UDI_X_DISPLAY_CTRL_DPMS, 0);
	d = control(UDI_X_DISPLAY_CTRL_VBLANK_ON, 0);
	if (a != UDI_STAT_INVALID_STATE || b != a || c != a || d != a)
		return mk_fail("flush, flip, DPMS and vblank %s: status %x, %x, %x, %x", when,
			       a, b, c, d);
	return mk_pass("flush, flip, DPMS and vblank refused %s", when);
}

/* The client draws first. This also shows that the memory is plain memory. */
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
	unsigned i, f;

	for (i = 0; i < now->n_modes; i++)
		for (f = 0; f < 2; f++)
			if (!mode(now->list[i].hdisplay, now->list[i].vdisplay, f ? R565 : XRGB,
				  0, 0) || !shows() || !mk_host("registers", 0, 0))
				return 0;
	return mk_pass("%u modes in 16 and 32 bits", now->n_modes);
}

/* One pixel with one wrong bit, which the host has to find, and its repair. */
static int
one_pixel(unsigned x, unsigned y)
{
	udi_x_display_rect_t r;
	unsigned st;

	rect(&r, x, y, 1, 1);
	make(out, now->seed, now->start + y * now->pitch + x * now->bytes, now->bytes);
	out[1] ^= 8;				/* red in RGB565, green in XRGB8888 */
	st = flush(&r, 1, out, now->bytes);
	mk_printf("DRAW: mark %u %u\n", x, y);
	if (st != UDI_OK || !mk_host("differs", 0, 0))
		return st == UDI_OK ? 0 : mk_fail("one pixel: status %x", st);
	out[1] ^= 8;
	st = flush(&r, 1, out, now->bytes);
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
	rect(&r[1], now->w - 1, 50, 1, now->h - 50);
	rect(&r[2], 201, 8, 97, 21);
	rect(&r[3], 0, now->h - 3, 301, 3);
	for (i = 0; i < 4; i++) {
		mk_printf("DRAW: rect %u %u %u %u %u %lu\n", r[i].x, r[i].y, r[i].w, r[i].h, s, size);
		size += (unsigned long)r[i].w * r[i].h * now->bytes;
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

/* Every start address bit, at the vertical blank: each flip takes a new frame
 * and an interrupt, and never the driver's 250 ms timeout. */
static int
flips(void)
{
	const unsigned long pitch = 1280;
	unsigned long at, top, last = now->vram - pitch * 480;
	mk_u64 irqs = mk_irq_count(now->pci->irq), start;
	unsigned st, bit, frame = 0, n = 0;

	if (last > LINES * pitch)
		last = LINES * pitch;
	fill(7);
	if (!mode(640, 480, XRGB, 8, 4096) || !shows() || !mode(640, 480, XRGB, 8, 2624) ||
	    !shows() || !mode(640, 480, R565, 0, 0))
		return 0;
	for (bit = 3; 1UL << bit < last; bit++)
		;
	top = bit;
	for (bit = 3; bit <= top; bit++) {
		at = bit < top ? 1UL << bit : last;
		start = mk_ticks;
		st = flip(at, 0, bit);
		if (st != UDI_OK || mk_ticks - start > 200)
			return mk_fail("flip to %lu: status %x, %lu ms", at, st, mk_ticks - start);
		if (last_flip.flip.frame_lo <= frame || last_flip.flip.frame_hi != 0 ||
		    last_flip.flip.stamp != bit)
			return mk_fail("flip to %lu: frame %u after %u", at,
				       last_flip.flip.frame_lo, frame);
		frame = last_flip.flip.frame_lo;
		n++;
		if ((bit == 3 || bit >= 16) && !shows())
			return 0;
	}
	irqs = mk_irq_count(now->pci->irq) - irqs;
	if (irqs < n)
		return mk_fail("%u flips, %lu interrupts", n, irqs);
	/* asynchronous: no wait */
	st = flip(64, UDI_X_DISPLAY_FLIP_ASYNC, 1);
	if (st != UDI_OK || last_flip.flip.frame_lo != frame || !shows())
		return mk_fail("asynchronous flip: status %x", st);
	st = flip(last, 0, 0);
	/* flushes follow the flip */
	if (st != UDI_OK || !rectangles(8) || !paint(600, 470, 40, 10, 9) || !shows() ||
	    !mk_host("registers", 0, 0) || !mk_host("unspoilt", 0, 0))
		return st == UDI_OK ? 0 : mk_fail("flip to %lu: status %x", last, st);
	if ((st = flip(last + pitch, 0, 0)) != UDI_STAT_INVALID_STATE ||
	    (st = flip(4, 0, 0)) != UDI_STAT_INVALID_STATE ||
	    (st = flip(0xFFFFFFF8UL, 0, 0)) != UDI_STAT_INVALID_STATE)
		return mk_fail("bad flip: status %x", st);
	/* the end of the memory, with longer lines */
	at = now->vram - 4096 * 480;
	return shows() && mode(640, 480, XRGB, at, 4096) && shows() &&
	       mk_pass("%u flips with interrupts, one without", n);
}

/* ---- events ------------------------------------------------------------------------------ */

static unsigned long want_events;

static int
enough_events(void)
{
	return client_events(now->unit)->n >= want_events;
}

static int
events(void)
{
	events_t *e = client_events(now->unit);
	unsigned long before;
	mk_u64 irqs;
	unsigned st;

	memset(e, 0, sizeof *e);
	/* The host takes the time. This kernel's clock loses ticks on a busy
	 * machine. */
	if (!mk_host("clock", 0, 0))
		return 0;
	st = control(UDI_X_DISPLAY_CTRL_VBLANK_ON, 0);
	want_events = 31;
	if (st != UDI_OK || !mk_wait(enough_events, 5000))
		return mk_fail("vblank: status %x, %lu events", st, e->n);
	if (e->gaps || e->other)
		return mk_fail("vblank: %lu events, %lu gaps, %lu others", e->n, e->gaps,
			       e->other);
	if (!mk_host("blanks", 0, 0))
		return 0;
	st = control(UDI_X_DISPLAY_CTRL_VBLANK_ON, 0);		/* twice is once */
	if (st == UDI_OK)
		st = flip(4096, 0, 77);
	want_events = e->n + 2;
	if (st != UDI_OK || !mk_wait(enough_events, 1000) || e->stamp != 77 || e->gaps)
		return mk_fail("flip among events: status %x, stamp %u, %lu gaps", st, e->stamp,
			       e->gaps);
	/* Without its cbs the driver drops events. The next number shows it. */
	client_hold(now->unit, 1);
	before = e->n;
	mk_udi_run(200);
	if (e->n != before + EVENTS)
		return mk_fail("%lu events with %u cbs", e->n - before, EVENTS);
	client_hold(now->unit, 0);
	want_events = e->n + 3;
	if (!mk_wait(enough_events, 1000) || e->gaps != 1)
		return mk_fail("%lu gaps after dropped events", e->gaps);
	st = control(UDI_X_DISPLAY_CTRL_VBLANK_OFF, 0);
	mk_udi_run(20);
	before = e->n;
	irqs = mk_irq_count(now->pci->irq);
	mk_udi_run(100);
	if (st != UDI_OK || e->n != before || mk_irq_count(now->pci->irq) != irqs ||
	    REG(now, GEN_INT_CNTL) != 0)
		return mk_fail("vblank off: status %x, %lu events and %lu interrupts more", st,
			       e->n - before, mk_irq_count(now->pci->irq) - irqs);
	return shows() && mk_pass("vertical blank events, on, dropped and off");
}

/* ---- requests that must fail --------------------------------------------------------------- */

static int
bad_modes(void)
{
	udi_x_display_mode_t m = *find(640, 480);
	const struct { unsigned format; unsigned long offset, pitch; unsigned st; } bad[] = {
		{ 0, 0, 0, UDI_STAT_NOT_SUPPORTED },
		{ 7, 0, 0, UDI_STAT_NOT_SUPPORTED },
		{ XRGB, 0, 2496, UDI_STAT_INVALID_STATE },	/* shorter than a line */
		{ XRGB, 0, 2592, UDI_STAT_INVALID_STATE },	/* not a multiple of 64 */
		{ XRGB, 0, 32768, UDI_STAT_INVALID_STATE },	/* over 1023 characters */
		{ XRGB, 0, 0xFFFFFFC0UL, UDI_STAT_INVALID_STATE },
		{ R565, 4, 0, UDI_STAT_INVALID_STATE },
		{ XRGB, now->vram - 2560 * 480 + 8, 0, UDI_STAT_INVALID_STATE },
		{ XRGB, now->vram + 8, 0, UDI_STAT_INVALID_STATE },
		{ XRGB, 0xFFFFFFF8UL, 0, UDI_STAT_INVALID_STATE }
	};
	unsigned i, st;

	for (i = 0; i < sizeof bad / sizeof bad[0]; i++)
		if ((st = set_mode(&m, bad[i].format, bad[i].offset, bad[i].pitch)) != bad[i].st)
			return mk_fail("bad mode %u: status %x, not %x", i, st, bad[i].st);
	/* timings that the registers cannot hold */
	for (i = 0; i < 9; i++) {
		m = *find(640, 480);
		switch (i) {
		case 0: m.hdisplay = 0; break;
		case 1: m.vdisplay = 0; break;
		case 2: m.hdisplay = 636; break;
		case 3: m.vtotal = 2049; break;
		case 4: m.htotal = 4104; break;
		case 5: m.flags |= UDI_X_DISPLAY_MODE_INTERLACE; break;
		case 6: m.vdisplay = 491; break;		/* after the sync start */
		case 7: m.vsync_end = m.vsync_start + 32; m.vtotal = 600; break;
		default: m.hdisplay = 2056; m.hsync_start = 2064; m.hsync_end = 2096;
			 m.htotal = 2200; break;
		}
		if ((st = set_mode(&m, R565, 0, 0)) != UDI_STAT_NOT_SUPPORTED)
			return mk_fail("bad timing %u: status %x", i, st);
	}
	return 1;
}

static int
bad_flushes(void)
{
	const unsigned w = now->w, h = now->h, row = w * now->bytes;
	const struct { unsigned n, x, y, w, h; unsigned long size; } bad[] = {
		{ 0, 0, 0, 1, 1, 4 }, { 5, 0, 0, 1, 1, 64 }, { 1, 1, 0, w, 1, row },
		{ 1, 0, h - 1, w, 2, 2 * row }, { 1, 65535, 0, 2, 1, 8 }, { 1, 0, 65535, 1, 2, 8 },
		{ 1, 0, 0, w, 2, 2 * row - 1 }, { 1, 0, 0, 0, 1, 4 }, { 1, 0, 0, 1, 0, 4 },
		{ 2, 0, 0, 4, 4, 32 * now->bytes - 1 }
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
		st = client_call(now->unit, kind, &q,
				 kind == UDI_X_DISPLAY_FLUSH_CB_NUM ? out : 0, 4);
		if (st != UDI_STAT_NOT_UNDERSTOOD)
			return mk_fail("connector 1, request %u: status %x", kind, st);
	}
	if ((st = control(UDI_X_DISPLAY_CTRL_DPMS, 4)) != UDI_STAT_NOT_UNDERSTOOD ||
	    (st = control(UDI_X_DISPLAY_CTRL_SET_BACKLIGHT, 1)) != UDI_STAT_NOT_SUPPORTED ||
	    (st = control(99, 0)) != UDI_STAT_NOT_SUPPORTED)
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
	for (level = 1; level <= 3; level++) {
		st = control(UDI_X_DISPLAY_CTRL_DPMS, level);
		mk_printf("DRAW: dpms %u\n", level);
		if (st != UDI_OK || !mk_host("dark", 0, 0))
			return st == UDI_OK ? 0 : mk_fail("DPMS level %u: status %x", level, st);
	}
	/* The buffer can change in the dark, and so can its place. */
	if (!connector_is(0) || !paint(10, 20, 300, 200, 12) || flip(8192, 0, 0) != UDI_OK ||
	    !mk_host("dark", 0, 0) || !mk_host("unspoilt", 0, 0))
		return 0;
	st = control(UDI_X_DISPLAY_CTRL_DPMS, 0);
	mk_printf("DRAW: dpms 0\n");
	if (st != UDI_OK)
		return mk_fail("DPMS on: status %x", st);
	return connector_is(1) && shows() && mk_host("registers", 0, 0) &&
	       mk_pass("three DPMS levels are black, on is the same buffer");
}

/* ---- several requests at once ------------------------------------------------------------- */

static request_t many[REQUESTS];

/* A flip, then n flushes of the same place. Data k is at out + k * size. */
static int
burst(unsigned n, unsigned long offset, unsigned w, unsigned h, unsigned s)
{
	const unsigned long size = (unsigned long)w * h * now->bytes;
	unsigned k;

	memset(many, 0, sizeof many);
	many[0].flip.fb_offset = (udi_ubit32_t)offset;
	if (!client_send(now->unit, 0, UDI_X_DISPLAY_FLIP_CB_NUM, &many[0], 0, 0))
		return mk_fail("flip not sent");
	for (k = 1; k <= n; k++) {
		make(out + k * size, s + k, 0, size);
		many[k].flush.n_rects = 1;
		rect(&many[k].flush.rect[0], 8, 9, w, h);
		if (!client_send(now->unit, (int)k, UDI_X_DISPLAY_FLUSH_CB_NUM, &many[k],
				 out + k * size, size))
			return mk_fail("flush %u not sent", k);
	}
	return 1;
}

/* Requests from..to have to end with this status within ms. */
static int
answers(unsigned from, unsigned to, unsigned st, unsigned long ms)
{
	mk_u64 end = mk_ticks + ms;
	unsigned k, got;

	for (k = from; k <= to; k++) {
		while (!client_done(now->unit, (int)k, &got)) {
			if (mk_ticks > end)
				return mk_fail("no answer to request %u", k);
			mk_udi_run(1);
		}
		if (got != st)
			return mk_fail("request %u: status %x, not %x", k, got, st);
	}
	return 1;
}

static void
intx(int on)
{
	const mk_u32 command = mk_pci_read(now->pci->bdf, 4, 2);

	mk_pci_write(now->pci->bdf, 4, 2, on ? command & ~0x400U : command | 0x400);
}

/* With INTx off in the PCI command register, the driver's timer has to end the
 * flip. Meanwhile it holds the queue. */
static int
queue(void)
{
	mk_u64 irqs = mk_irq_count(now->pci->irq), start = mk_ticks;
	unsigned st;

	fill(20);
	if (!mode(640, 480, XRGB, 0, 0))
		return 0;
	intx(0);
	irqs = mk_irq_count(now->pci->irq);
	start = mk_ticks;
	if (!burst(REQUESTS - 1, 8192, 100, 50, 20) ||
	    !answers(QUEUE, REQUESTS - 1, UDI_STAT_BUSY, 60))
		return 0;
	if (client_done(now->unit, 0, &st) || client_done(now->unit, 1, &st))
		return mk_fail("the flip did not wait");
	if (!answers(0, QUEUE - 1, UDI_OK, 5000))
		return 0;
	if (mk_ticks - start < 230 || mk_irq_count(now->pci->irq) != irqs)
		return mk_fail("flip without INTx: %lu ms, %lu interrupts", mk_ticks - start,
			       mk_irq_count(now->pci->irq) - irqs);
	intx(1);
	now->start = 8192;
	mk_printf("DRAW: flip 8192\nDRAW: rect 8 9 100 50 %u 0\n", 20 + QUEUE - 1);
	start = mk_ticks;
	if (!shows() || flip(0, 0, 0) != UDI_OK || !shows() || !mk_host("unspoilt", 0, 0))
		return 0;
	return mk_pass("a flip without its interrupt, 7 flushes after it, 4 requests too many");
}

static int
off(void)
{
	unsigned st = control(UDI_X_DISPLAY_CTRL_VBLANK_ON, 0);
	unsigned long n;

	if (st == UDI_OK)
		st = mode_off();
	mk_printf("DRAW: dpms 3\n");
	n = client_events(now->unit)->n;
	mk_udi_run(100);
	if (st != UDI_OK || client_events(now->unit)->n > n + 1)
		return mk_fail("mode off: status %x, %lu events", st, client_events(now->unit)->n - n);
	return connector_is(0) && mk_host("dark", 0, 0) && mk_host("unspoilt", 0, 0) &&
	       nothing_lit("with the mode off");
}

/* Unbind while a flip waits, five flushes wait for it, and the client has the
 * driver's event cbs. The picture stays for the next console. */
static int
unbind(void)
{
	unsigned long heap = mk_udi_heap_used();
	unsigned st;

	fill(30);
	if (!mode(640, 480, XRGB, 0, 0) || !shows())
		return 0;
	client_hold(now->unit, 1);
	want_events = client_events(now->unit)->n + EVENTS;
	st = control(UDI_X_DISPLAY_CTRL_VBLANK_ON, 0);
	if (st != UDI_OK || !mk_wait(enough_events, 1000))
		return mk_fail("no events to hold: status %x", st);
	intx(0);
	mk_udi_run(20);
	if (!burst(5, 4096, 100, 100, 31) || !mk_unbind_start("udi_ati") ||
	    !answers(1, 5, UDI_STAT_TERMINATED, 60))
		return 0;
	if (client_done(now->unit, 0, &st))
		return mk_fail("unbind: the flip did not wait");
	if (!answers(0, 0, UDI_OK, 1000))
		return 0;
	mk_udi_run(50);
	if (mk_unbind_done())
		return mk_fail("unbind did not wait for the event cbs");
	client_hold(now->unit, 0);
	if (!mk_wait(mk_unbind_done, 5000) || mk_bound("udi_ati") || mk_bound("aticlient"))
		return mk_fail("unbind did not finish");
	if (REG(now, GEN_INT_CNTL) != 0 || mk_udi_heap_used() + 16384 > heap)
		return mk_fail("unbind: GEN_INT_CNTL %x, heap %lu -> %lu", REG(now, GEN_INT_CNTL),
			       heap, mk_udi_heap_used());
	mk_printf("DRAW: flip 4096\n");
	return shows() && mk_host("unspoilt", 0, 0) &&
	       mk_pass("unbound: the flip done, 5 flushes terminated, the picture stays");
}

/* ---- the short boots ------------------------------------------------------------------------ */

/* No interrupt: flips do not wait, and there are no events. */
static int
without_interrupt(void)
{
	unsigned st;
	mk_u64 start;

	fill(1);
	if (!mode(640, 480, XRGB, 0, 0) || !shows())
		return 0;
	start = mk_ticks;
	st = flip(1UL << 20, 0, 5);
	if (st != UDI_OK || mk_ticks - start > 200 || !shows())
		return mk_fail("flip: status %x, %lu ms", st, mk_ticks - start);
	st = control(UDI_X_DISPLAY_CTRL_VBLANK_ON, 0);
	if (st != UDI_STAT_NOT_SUPPORTED || REG(now, GEN_INT_CNTL) != 0)
		return mk_fail("vblank: status %x", st);
	if (!mk_unbind("udi_ati", 5000) || mk_bound("udi_ati"))
		return mk_fail("unbind did not finish");
	return shows() && mk_pass("works without an interrupt");
}

/* Two cards on one interrupt line, both busy. */
static int
pair(void)
{
	events_t *e[2];
	mk_u64 irqs;
	unsigned i, st;

	for (i = 0; i < 2; i++) {
		if (!bound(&cards[i]) || !mode_list(1))
			return 0;
		fill(40 + i);
		if (!mode(i ? 800 : 640, i ? 600 : 480, i ? R565 : XRGB, 0, 0))
			return 0;
		e[i] = client_events(now->unit);
		if ((st = control(UDI_X_DISPLAY_CTRL_VBLANK_ON, 0)) != UDI_OK)
			return mk_fail("vblank: status %x", st);
	}
	if (cards[0].pci->irq != cards[1].pci->irq)
		return mk_fail("lines %d and %d", cards[0].pci->irq, cards[1].pci->irq);
	want_events = 20;
	for (i = 0; i < 2; i++) {
		use(&cards[i]);
		if (!mk_wait(enough_events, 5000) || e[i]->gaps || e[i]->other)
			return mk_fail("card %u: %lu events, %lu gaps", i, e[i]->n, e[i]->gaps);
		st = flip(i ? 4096 : 65536, 0, 90 + i);
		if (st != UDI_OK || !shows() || !paint(5, 6, 70, 80, 50 + i))
			return mk_fail("card %u: status %x", i, st);
	}
	for (i = 0; i < 2; i++) {
		use(&cards[i]);
		if (e[i]->gaps || e[i]->stamp != 90 + i || !shows() || !mk_host("unspoilt", 0, 0))
			return mk_fail("card %u: %lu gaps, stamp %u", i, e[i]->gaps, e[i]->stamp);
	}
	mk_pass("two cards share interrupt %d", cards[0].pci->irq);

	/* One goes, the other works on. Which one goes first is up to the agent. */
	if (!mk_unbind("udi_ati", 5000) || mk_bound("udi_ati") != 1)
		return mk_fail("unbind did not finish");
	i = client_bound(cards[0].unit) == 0;
	if (REG(&cards[!i], GEN_INT_CNTL) != 0)
		return mk_fail("the unbound card's interrupt is on");
	use(&cards[!i]);
	if (!shows())
		return 0;
	use(&cards[i]);
	irqs = mk_irq_count(now->pci->irq);
	want_events = e[i]->n + 10;
	if (!mk_wait(enough_events, 5000) || e[i]->gaps || flip(0, 0, 0) != UDI_OK || !shows() ||
	    mk_irq_count(now->pci->irq) < irqs + 10)
		return mk_fail("card %u alone: %lu events, %lu gaps", i, e[i]->n, e[i]->gaps);
	return mk_unbind("udi_ati", 5000) && !mk_bound("udi_ati") &&
	       mk_pass("one card works on after the other is unbound");
}

static void
test(void)
{
	mk_udi_report();
	/* The driver has to refuse the card. run.sh looks for the reason. */
	if (is_variant("nobar") || is_variant("nofb") || is_variant("tiny")) {
		if (mk_bound("udi_ati"))
			mk_fail("the driver is bound");
		else
			mk_pass("the boot goes on after a refused card");
		return;
	}
	if (is_variant("pair")) {
		(void)pair();
		return;
	}
	if (!bound(&cards[0]) || (is_variant("leftover") && !leftover()))
		return;
#ifdef __x86_64__
	/* SeaBIOS has run the VGA BIOS. */
	if ((is_variant("") || is_variant("rv100")) &&
	    !(mk_host("text", 0, 0) && mk_pass("the driver left the firmware's text screen alone")))
		return;
#endif
	if (!mode_list(!is_variant("badedid")))
		return;
	if (is_variant("noirq") || is_variant("badedid")) {
		if (is_variant("noirq"))
			(void)without_interrupt();
		else
			(void)(first_mode() && all_modes());
		return;
	}
	(void)(nothing_lit("before the first mode") && first_mode() && all_modes() && flushes() &&
	       flips() && events() && refusals() && power() && queue() && off() && unbind());
}

MK_GROUP = { .name = "ati-vga", .setup = setup, .test = test, .skip = "displaymap" };
