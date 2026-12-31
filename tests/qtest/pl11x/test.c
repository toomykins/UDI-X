/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * udi_pl11x on QEMU's three variants of the controller. A canvas in this file
 * says what the screen has to show, and QEMU's screendump what it does show.
 * The registers are compared with values worked out by hand from the manuals.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <udi.h>
#include "qtest.h"
#include "qt_display.h"

#define XRGB	UDI_X_DISPLAY_FMT_XRGB8888
#define RGB565	UDI_X_DISPLAY_FMT_RGB565

#define UPBASE	0x10
#define RIS	0x20
#define MIS	0x24
#define ICR	0x28
#define LNBU	0x04
#define MBERROR	0x10
#define PERIPHID0 0xfe0

#define EN	0x0001u
#define PWR	0x0800u

#define FRAME	16667u			/* us: QEMU has 60 frames a second in any mode */
#define MAX_W	1024
#define MAX_H	768

/* ---- the boards ------------------------------------------------------------- */

static const struct qt_board versatilepb = {
	.name = "versatilepb", .qemu = "arm", .machine = "versatilepb", .args = QT_LIST("-audio", "none"),
	.ram_base = 0, .ram_size = 128 << 20, .intercept = { .path = "/machine/unattached/device[2]" },	/* PL190 */
};
static const struct qt_board integratorcp = {
	.name = "integratorcp", .qemu = "arm", .machine = "integratorcp", .args = QT_LIST("-audio", "none"),
	.ram_base = 0, .ram_size = 128 << 20, .intercept = { .path = "/machine/unattached/device[2]" },	/* its PIC */
};
static const struct qt_board vexpress_a9 = {
	.name = "vexpress-a9", .qemu = "arm", .machine = "vexpress-a9", .args = QT_LIST("-audio", "none"),
	.ram_base = 0x60000000, .ram_size = 128 << 20,
	.intercept = { .path = "/machine/unattached/device[1]" },	/* A9MPCore, whose inputs are the SPIs */
};

#define SYS_CLCD	0x10000050
#define VERSATILE_REGS	{ { .base = 0x10120000, .size = 0x1000, .widths = 4 }, { .base = SYS_CLCD, .size = 4, .widths = 4 } }
#define CLOCK(hz)	{ QT_U32("plat_clock_frequency", hz) }

static const struct qt_device versatile_lcd = {
	.name = "lcd", .compatible = { "arm,pl110", "arm,primecell" }, .regs = VERSATILE_REGS,
	.irqs = { QT_LINE(16) }, .attrs = CLOCK(80000000),
};
static const struct qt_device versatile_polled = {
	.name = "lcd", .compatible = { "arm,pl110", "arm,primecell" }, .regs = VERSATILE_REGS,
	.attrs = CLOCK(80000000),
};
static const struct qt_device integrator_lcd = {
	.name = "lcd", .compatible = { "arm,pl110", "arm,primecell" },
	.regs = { { .base = 0xc0000000, .size = 0x1000, .widths = 4 } },
	.irqs = { QT_LINE(22) }, .attrs = CLOCK(25175000),
};
static const struct qt_device tile_lcd = {		/* on the CoreTile with the CPU */
	.name = "tile", .compatible = { "arm,pl111", "arm,primecell" },
	.regs = { { .base = 0x10020000, .size = 0x1000, .widths = 4 } },
	.irqs = { QT_LINE(44) }, .attrs = CLOCK(130000000),
};
static const struct qt_device motherboard_lcd = {
	.name = "motherboard", .compatible = { "arm,pl111", "arm,primecell" },
	.regs = { { .base = 0x1001f000, .size = 0x1000, .widths = 4 } },
	.irqs = { QT_LINE(14) }, .attrs = CLOCK(65000000),
};

/* ---- registers ----------------------------------------------------------------- */

static unsigned unit;			/* the display under test */

static const struct qt_device *lcd(void) { return qt_case->devices[unit]; }
static uint32_t reg(uint32_t offset) { return (uint32_t)qt_read(lcd()->regs[0].base + offset, 4, QT_LITTLE); }
static void set_reg(uint32_t offset, uint32_t v) { qt_write(lcd()->regs[0].base + offset, 4, QT_LITTLE, v); }
static bool versatile(void) { return lcd()->regs[1].size != 0; }
static bool pl111(void) { return !strcmp(lcd()->compatible[0], "arm,pl111"); }
static uint32_t control(void) { return pl111() || versatile() ? 0x18 : 0x1c; }
static uint32_t mask(void) { return pl111() || versatile() ? 0x1c : 0x18; }

struct mode {
	unsigned w, h, clock;			/* what the driver offers, in kHz */
	uint32_t timing[3];
};
static const struct mode bypass_640 = { 640, 480, 25175, { 0x2f0f5f9c, 0x210a05df, 0x067f1800 } };
static const struct mode by2_800 = { 800, 600, 40000, { 0x57277fc4, 0x17010e57, 0x031f0000 } };
static const struct mode by3_640 = { 640, 480, 26666, { 0x2f0f5f9c, 0x210a05df, 0x027f1801 } };
static const struct mode by2_1024 = { 1024, 768, 65000, { 0x9f1787fc, 0x1d0316ff, 0x03ff1800 } };
static const struct mode bypass_1024 = { 1024, 768, 65000, { 0x9f1787fc, 0x1d0316ff, 0x07ff1800 } };
static const struct mode by5_640 = { 640, 480, 26000, { 0x2f0f5f9c, 0x210a05df, 0x027f1803 } };

static udi_x_display_mode_t offered[8];
static unsigned n_offered;
static uint32_t memory[QT_DISPLAYS];		/* where the driver's framebuffer is */

static uint32_t lit(unsigned format)
{
	/* TFT, interrupt at the front porch, and the format */
	return format == XRGB ? 0x392b : pl111() ? 0x392d : 0x3829;
}

static void expect_registers(const struct mode *m, unsigned format, uint32_t offset, const char *what)
{
	bool ok = reg(0) == m->timing[0] && reg(4) == m->timing[1] && reg(8) == m->timing[2] && reg(0xc) == 0 &&
		  reg(control()) == lit(format) && reg(UPBASE) == memory[unit] + offset;

	if (versatile())
		ok = ok && (qt_read(SYS_CLCD, 4, QT_LITTLE) & 0x3f) == (format == XRGB ? 0x14 : 0x17);
	qt_check(ok, "%s: the registers for %ux%u with %u bits at 0x%x", what, m->w, m->h, format == XRGB ? 32 : 16,
		 offset);
	if (!ok)
		qt_log("timing %08x %08x %08x %08x, control %04x, base %08x", reg(0), reg(4), reg(8), reg(0xc),
		       reg(control()), reg(UPBASE));
}

static void expect_dark(const char *what)
{
	qt_check(!(reg(control()) & (EN | PWR)) && !reg(mask()) &&
		 (!versatile() || !(qt_read(SYS_CLCD, 4, QT_LITTLE) & 0x3c)), "%s: the controller is off", what);
}

/* ---- requests ---------------------------------------------------------------------- */

static unsigned modeset_as(const udi_x_display_mode_t *m, unsigned format, uint32_t offset, uint32_t *pitch)
{
	union qt_display_request r = { .modeset = { .mode = *m, .fb_offset = offset, .pitch = *pitch,
		.width = m->hdisplay, .height = m->vdisplay, .format = (udi_ubit8_t)format, .pipe = 9 } };
	unsigned st = qt_display_call(unit, UDI_X_DISPLAY_MODESET_CB_NUM, &r, NULL, 0);

	*pitch = r.modeset.pitch;
	return st;
}

static unsigned modeset(const struct mode *m, unsigned format, uint32_t offset)
{
	uint32_t pitch = 0;
	unsigned i, st;

	for (i = 0; i < n_offered && offered[i].hdisplay != m->w; i++)
		;
	if (i == n_offered)
		qt_fatal("%ux%u is not offered", m->w, m->h);
	st = modeset_as(&offered[i], format, offset, &pitch);
	if (st == UDI_OK)
		qt_check(pitch == m->w * (format == XRGB ? 4 : 2), "%u bytes a line", pitch);
	return st;
}

static unsigned modeset_off(void)
{
	union qt_display_request r = { .modeset = { .flags = UDI_X_DISPLAY_MODESET_OFF } };

	return qt_display_call(unit, UDI_X_DISPLAY_MODESET_CB_NUM, &r, NULL, 0);
}

static unsigned flip(uint32_t offset, uint32_t stamp)
{
	union qt_display_request r = { .flip = { .fb_offset = offset, .stamp = stamp, .frame_lo = 77 } };
	unsigned st = qt_display_call(unit, UDI_X_DISPLAY_FLIP_CB_NUM, &r, NULL, 0);

	if (st == UDI_OK && r.flip.stamp != stamp)
		qt_check(false, "the flip's stamp comes back");
	if (qt_fault("stuck-page"))
		set_reg(UPBASE, memory[unit]);
	return st;
}

static unsigned ctrl(unsigned op, uint32_t value)
{
	union qt_display_request r = { .ctrl = { .op = (udi_ubit8_t)op, .value = value } };

	return qt_display_call(unit, UDI_X_DISPLAY_CTRL_CB_NUM, &r, NULL, 0);
}

static unsigned active(void)
{
	union qt_display_request r = { .conn = { .connector = 0 } };

	if (qt_display_call(unit, UDI_X_DISPLAY_CONN_CB_NUM, &r, NULL, 0) != UDI_OK)
		return QT_DISPLAY_LOST;
	return r.conn.flags & UDI_X_DISPLAY_CONN_ACTIVE;
}

/* ---- pictures --------------------------------------------------------------------------- */

static uint8_t canvas[MAX_H][MAX_W][3];

static unsigned bytes(unsigned format) { return format == XRGB ? 4 : 2; }

/* One pixel in memory, and the colour that a screendump has for it. */
static void pixel(unsigned format, unsigned seed, unsigned x, unsigned y, uint8_t *mem, uint8_t *shown)
{
	uint32_t v = (x * 0x010305u + y * 0x0b0701u) ^ seed * 0x9e3779b9u;

	mem[0] = (uint8_t)v;
	mem[1] = (uint8_t)(v >> 8);
	if (format == XRGB) {
		mem[2] = (uint8_t)(v >> 16);
		mem[3] = (uint8_t)(v >> 24);		/* must not matter */
		shown[0] = mem[2];
		shown[1] = mem[1];
		shown[2] = mem[0];
	} else {
		shown[0] = (uint8_t)(mem[1] & 0xf8);
		shown[1] = (uint8_t)((mem[1] & 7) << 5 | (mem[0] & 0xe0) >> 3);
		shown[2] = (uint8_t)((mem[0] & 0x1f) << 3);
	}
}

struct rect { unsigned x, y, w, h; };

/* Have the driver write up to four rectangles, each with a seed of its own. */
static unsigned flush(const struct rect *r, unsigned n, unsigned format, unsigned seed)
{
	union qt_display_request q = { .flush = { .n_rects = (udi_ubit8_t)n } };
	size_t size = 0;
	uint8_t *pixels, *p;
	unsigned i, x, y, st;

	for (i = 0; i < n; i++)
		size += (size_t)r[i].w * r[i].h * bytes(format);
	p = pixels = malloc(size);
	for (i = 0; i < n; i++) {
		q.flush.rect[i] = (udi_x_display_rect_t){ (udi_ubit16_t)r[i].x, (udi_ubit16_t)r[i].y,
							  (udi_ubit16_t)r[i].w, (udi_ubit16_t)r[i].h };
		for (y = 0; y < r[i].h; y++)
			for (x = 0; x < r[i].w; x++, p += bytes(format))
				pixel(format, seed + i, x, y, p, canvas[r[i].y + y][r[i].x + x]);
	}
	if (qt_fault("changed-flush"))
		pixels[size / 2 & ~3u] ^= 0x10;
	st = qt_display_call(unit, UDI_X_DISPLAY_FLUSH_CB_NUM, &q, pixels, size);
	free(pixels);
	return st;
}

static unsigned fill(const struct mode *m, unsigned format, unsigned seed)
{
	return flush(&(struct rect){ 0, 0, m->w, m->h }, 1, format, seed);
}

/* Only the first display of a board has a console that QMP can dump. */
static void expect_screen(const struct mode *m, const char *what)
{
	static uint8_t shown[MAX_H * MAX_W * 3];
	char header[32], got[32] = "";
	unsigned x, y, wrong = 0, bad_x = 0, bad_y = 0;
	int n = snprintf(header, sizeof header, "P6\n%u %u\n255\n", m->w, m->h);

	/* QEMU redraws what its own CPUs and devices wrote. It cannot see that this
	 * process wrote to the shared memory. Any register access redraws it all. */
	qt_write(qt_case->devices[0]->regs[0].base + ICR, 4, QT_LITTLE, 0);
	qt_qmp("{\"execute\": \"screendump\", \"arguments\": {\"filename\": \"%s\"}}", qt_path("screen.ppm"));
	qt_load("screen.ppm", 0, got, (size_t)n);
	if (strcmp(got, header)) {
		qt_check(false, "%s: the screen is not %ux%u", what, m->w, m->h);
		return;
	}
	qt_load("screen.ppm", (uint64_t)n, shown, (size_t)m->w * m->h * 3);
	for (y = 0; y < m->h; y++)
		for (x = 0; x < m->w; x++)
			if (memcmp(shown + (y * m->w + x) * 3, canvas[y][x], 3) && !wrong++) {
				bad_x = x;
				bad_y = y;
			}
	qt_check(!wrong, "%s: %u of %u pixels are wrong", what, wrong, m->w * m->h);
	if (wrong)
		qt_log("the first at %u,%u", bad_x, bad_y);
}

/* ---- checks ----------------------------------------------------------------------------------- */

static bool described(const struct mode *const *modes, unsigned n, bool interrupts)
{
	const udi_x_display_bind_cb_t *b = qt_display_bound(unit);
	union qt_display_request r = { .conn = { .connector = 0 } };
	uint32_t formats = 1u << XRGB | (pl111() || versatile() ? 1u << RGB565 : 0);
	unsigned i, st;

	if (!qt_check(b != NULL, "the driver and its client are bound"))
		return false;
	qt_check(b->caps == (UDI_X_DISPLAY_CAP_FLUSH_DATA | UDI_X_DISPLAY_CAP_FLIP |
			     (interrupts ? UDI_X_DISPLAY_CAP_VBLANK : 0u)) && b->formats == formats &&
		 b->fb_regset == UDI_X_DISPLAY_NO_REGSET && b->n_connectors == 1 && b->n_pipes == 1 && b->max_req == 8,
		 "caps 0x%x, formats 0x%x", (unsigned)b->caps, (unsigned)b->formats);
	qt_check(b->fb_size == 2 * modes[0]->w * modes[0]->h * 4, "memory for two pictures: %u", (unsigned)b->fb_size);
	st = qt_display_call(unit, UDI_X_DISPLAY_CONN_CB_NUM, &r, NULL, 0);
	qt_check(st == UDI_OK && r.conn.n_modes == n && r.conn.status == UDI_X_DISPLAY_STATUS_UNKNOWN && !r.conn.edid_buf &&
		 !(r.conn.flags & UDI_X_DISPLAY_CONN_ACTIVE), "a dark connector with %u modes", r.conn.n_modes);

	memset(&r.modes, 0, sizeof r.modes);
	st = qt_display_call(unit, UDI_X_DISPLAY_MODES_CB_NUM, &r, NULL, 0);
	qt_check(st == UDI_OK && r.modes.total == n && r.modes.count == n, "all %u modes in one answer", r.modes.count);
	n_offered = r.modes.count;
	memcpy(offered, r.modes.mode, sizeof offered);
	for (i = 0; i < n && i < n_offered; i++)
		qt_check(offered[i].hdisplay == modes[i]->w && offered[i].vdisplay == modes[i]->h &&
			 offered[i].clock_khz == modes[i]->clock &&
			 offered[i].vrefresh_mhz / 1000 == modes[i]->clock * 1000 / offered[i].htotal / offered[i].vtotal &&
			 !(offered[i].flags & UDI_X_DISPLAY_MODE_PREFERRED) == (i != 0),
			 "mode %u: %ux%u, %u kHz, %u mHz", i, offered[i].hdisplay, offered[i].vdisplay,
			 (unsigned)offered[i].clock_khz, (unsigned)offered[i].vrefresh_mhz);
	memset(&r.modes, 0, sizeof r.modes);
	r.modes.start = (udi_ubit16_t)n;
	st = qt_display_call(unit, UDI_X_DISPLAY_MODES_CB_NUM, &r, NULL, 0);
	qt_check(st == UDI_OK && r.modes.total == n && r.modes.count == 0, "and none after them");
	return true;
}

/* The first modeset shows where the driver has its memory. */
static void find_memory(const struct mode *m)
{
	qt_check(modeset(m, XRGB, 0) == UDI_OK, "the first modeset");
	memory[unit] = reg(UPBASE);
	qt_check(memory[unit] >= lcd()->regs[0].size && memory[unit] % 8 == 0, "the picture is at 0x%08x", memory[unit]);
	/* or this process has no such memory, and it ends here */
	(void)qt_ram(memory[unit], qt_display_bound(unit)->fb_size);
}

static void pages(const struct mode *m, unsigned format, unsigned seed)
{
	/* Odd places and sizes, up to the last pixel, and one inside another. */
	const struct rect some[4] = {
		{ m->w - 101, m->h - 57, 101, 57 }, { 3, 1, 64, 5 }, { 0, m->h - 1, 1, 1 }, { 5, 2, 7, 3 }
	};
	uint32_t page = m->w * m->h * bytes(format);

	qt_check(modeset(m, format, 0) == UDI_OK, "modeset %ux%u, %u bits", m->w, m->h, 8 * bytes(format));
	expect_registers(m, format, 0, "modeset");
	qt_check(fill(m, format, seed) == UDI_OK, "a flush of the whole screen");
	expect_screen(m, "whole screen");
	qt_check(flush(some, 4, format, seed + 1) == UDI_OK, "four rectangles");
	expect_screen(m, "rectangles");

	/* What is written after a flip goes to the new page. The old one stays. */
	qt_check(flip(page, 1) == UDI_OK, "flip to the second page");
	if (!qt_fault("stuck-page"))
		expect_registers(m, format, page, "flip");
	qt_check(fill(m, format, seed + 5) == UDI_OK, "a flush of the second page");
	expect_screen(m, "second page");
	qt_check(flip(0, 2) == UDI_OK && fill(m, format, seed + 6) == UDI_OK && flip(page, 3) == UDI_OK &&
		 flip(0, 4) == UDI_OK, "there and back again");
	expect_registers(m, format, 0, "flip back");
	expect_screen(m, "first page");
}

/* A timing that is not in the list, for a small panel: 80 MHz by 3. */
static void own_timing(void)
{
	static const struct mode small = { 320, 240, 26666, { 0x630f3f4c, 0x940a04ef, 0x013f0001 } };
	const udi_x_display_mode_t m = {
		.clock_khz = 26000, .hdisplay = 320, .hsync_start = 336, .hsync_end = 400, .htotal = 500,
		.vdisplay = 240, .vsync_start = 250, .vsync_end = 252, .vtotal = 400
	};
	uint32_t pitch = 0;

	qt_check(modeset_as(&m, XRGB, 64, &pitch) == UDI_OK && pitch == 1280, "a timing of the client's own");
	expect_registers(&small, XRGB, 64, "own timing");
	qt_check(fill(&small, XRGB, 60) == UDI_OK, "a small picture");
	expect_screen(&small, "own timing");
	qt_check(modeset(&by2_800, XRGB, 0) == UDI_OK && fill(&by2_800, XRGB, 61) == UDI_OK, "a listed mode again");
}

/* No refused request may change a register or the screen. */
static void refusals(const struct mode *m)
{
	const udi_x_display_mode_t good = offered[0];
	const uint32_t size = m->w * m->h * 4, end = (uint32_t)qt_display_bound(unit)->fb_size;
	unsigned long interrupts = qt_interrupts(NULL);
	static const uint32_t black[16 * 16];
	union qt_display_request r;
	udi_x_display_mode_t bad[11];
	uint32_t pitch;
	unsigned i, st;

#define REFUSED(status, call, what) \
	do { st = (call); qt_check(st == (status), "%s is refused (0x%x)", what, st); } while (0)
	for (i = 0; i < 11; i++)
		bad[i] = good;
	bad[0].hdisplay -= 8;				/* not a multiple of 16 */
	bad[1].clock_khz = good.clock_khz * 9 / 10;	/* the divider cannot do it */
	bad[2].clock_khz = 0;
	bad[3].hsync_end = bad[3].hsync_start;
	bad[4].hsync_end = (udi_ubit16_t)(bad[4].hsync_start + 257);	/* more than the field holds */
	bad[4].htotal = (udi_ubit16_t)(bad[4].hsync_end + 100);
	bad[5].vsync_end = (udi_ubit16_t)(bad[5].vsync_start + 65);
	bad[5].vtotal = (udi_ubit16_t)(bad[5].vsync_end + 10);
	bad[6].flags |= UDI_X_DISPLAY_MODE_INTERLACE;
	bad[7].hdisplay = 1280;				/* wider than the controller can */
	bad[7].hsync_start = 1300;
	bad[7].hsync_end = 1400;
	bad[7].htotal = 1500;
	bad[8].vtotal = bad[8].vsync_start;		/* ends before its sync */
	bad[9].hsync_start = (udi_ubit16_t)(bad[9].hdisplay - 1);
	bad[10].hdisplay = 0;
	for (i = 0; i < 11; i++) {
		pitch = 0;
		REFUSED(UDI_STAT_NOT_SUPPORTED, modeset_as(&bad[i], XRGB, 0, &pitch), "an impossible mode");
	}
	pitch = 0;
	REFUSED(UDI_STAT_NOT_SUPPORTED, modeset_as(&good, 7, 0, &pitch), "an unknown format");
	if (!pl111() && !versatile())
		REFUSED(UDI_STAT_NOT_SUPPORTED, modeset_as(&good, RGB565, 0, &pitch), "5:6:5, which a PL110 has not");
	pitch = good.hdisplay * 4u + 32;
	REFUSED(UDI_STAT_INVALID_STATE, modeset_as(&good, XRGB, 0, &pitch), "a gap between the lines");
	pitch = 0;
	REFUSED(UDI_STAT_INVALID_STATE, modeset_as(&good, XRGB, 4, &pitch), "a misaligned picture");
	REFUSED(UDI_STAT_INVALID_STATE, modeset_as(&good, XRGB, end - size + 8, &pitch), "one that ends outside the memory");
	REFUSED(UDI_STAT_INVALID_STATE, modeset_as(&good, XRGB, 0xfffffff8, &pitch), "one that wraps around");
	REFUSED(UDI_STAT_INVALID_STATE, flip(end - size + 8, 0), "a flip to the end of the memory");
	REFUSED(UDI_STAT_INVALID_STATE, flip(0xfffffff8, 0), "a flip that wraps around");
	REFUSED(UDI_STAT_INVALID_STATE, flip(4, 0), "a misaligned flip");

#define FLUSH(what, connector_, n, ...) do { \
	memset(&r, 0, sizeof r); \
	r.flush.connector = connector_; \
	r.flush.n_rects = n; \
	r.flush.rect[0] = (udi_x_display_rect_t){ __VA_ARGS__ }; \
	REFUSED(UDI_STAT_NOT_UNDERSTOOD, qt_display_call(unit, UDI_X_DISPLAY_FLUSH_CB_NUM, &r, black, sizeof black), what); \
	} while (0)
	FLUSH("a flush over the right edge", 0, 1, (udi_ubit16_t)(m->w - 15), 0, 16, 16);
	FLUSH("a flush over the lower edge", 0, 1, 0, (udi_ubit16_t)(m->h - 15), 16, 16);
	FLUSH("a flush far outside", 0, 1, 0xffff, 0xffff, 16, 16);
	FLUSH("a flush with too few pixels", 0, 1, 0, 0, 17, 16);
	FLUSH("a flush of no rectangle", 0, 0, 0, 0, 16, 16);
	FLUSH("a flush of five rectangles", 0, 5, 0, 0, 16, 16);
	FLUSH("a flush to another connector", 1, 1, 0, 0, 16, 16);
	memset(&r, 0, sizeof r);
	r.flush.n_rects = 1;
	REFUSED(UDI_STAT_NOT_SUPPORTED, qt_display_call(unit, UDI_X_DISPLAY_FLUSH_CB_NUM, &r, NULL, 0), "a flush without pixels");
	memset(&r, 0, sizeof r);
	r.flip.connector = 1;
	REFUSED(UDI_STAT_NOT_UNDERSTOOD, qt_display_call(unit, UDI_X_DISPLAY_FLIP_CB_NUM, &r, NULL, 0), "a flip of another connector");
	memset(&r, 0, sizeof r);
	r.modes.connector = 1;
	REFUSED(UDI_STAT_NOT_UNDERSTOOD, qt_display_call(unit, UDI_X_DISPLAY_MODES_CB_NUM, &r, NULL, 0), "another connector's mode list");
	memset(&r, 0, sizeof r);
	r.conn.connector = 1;
	REFUSED(UDI_STAT_NOT_UNDERSTOOD, qt_display_call(unit, UDI_X_DISPLAY_CONN_CB_NUM, &r, NULL, 0), "another connector");
	memset(&r, 0, sizeof r);
	r.flip.flags = 0x80;
	REFUSED(UDI_STAT_NOT_UNDERSTOOD, qt_display_call(unit, UDI_X_DISPLAY_FLIP_CB_NUM, &r, NULL, 0), "an unknown kind of flip");
	/* Switching off what is not there must leave the screen on. */
	for (i = 0; i < 2; i++) {
		memset(&r, 0, sizeof r);
		r.modeset.connector = i == 0;
		r.modeset.flags = UDI_X_DISPLAY_MODESET_OFF | (i ? 0x80 : 0);
		REFUSED(UDI_STAT_NOT_UNDERSTOOD, qt_display_call(unit, UDI_X_DISPLAY_MODESET_CB_NUM, &r, NULL, 0),
			i ? "an unknown kind of modeset" : "a modeset of another connector");
	}
	memset(&r, 0, sizeof r);
	r.ctrl.connector = 1;
	r.ctrl.op = UDI_X_DISPLAY_CTRL_DPMS;
	r.ctrl.value = 3;
	REFUSED(UDI_STAT_NOT_UNDERSTOOD, qt_display_call(unit, UDI_X_DISPLAY_CTRL_CB_NUM, &r, NULL, 0), "to switch off another connector");
	REFUSED(UDI_STAT_NOT_SUPPORTED, ctrl(UDI_X_DISPLAY_CTRL_SET_BACKLIGHT, 1), "a backlight");
	REFUSED(UDI_STAT_NOT_SUPPORTED, ctrl(99, 0), "an unknown control");
	REFUSED(UDI_STAT_NOT_UNDERSTOOD, ctrl(UDI_X_DISPLAY_CTRL_DPMS, 4), "an unknown power state");

	qt_check(qt_interrupts(NULL) == interrupts, "none of them causes an interrupt");
	expect_registers(m, XRGB, 0, "after the refusals");
	expect_screen(m, "after the refusals");
}

/* A flip ends with the interrupt of the next frame, not before and not later. */
static void timing(const struct mode *m)
{
	unsigned long interrupts = qt_interrupts(lcd()->name);
	uint64_t start, us;
	unsigned i;

	flip(0, 0);
	start = qt_now();
	for (i = 1; i <= 10; i++)
		flip(i % 2 ? m->w * m->h * 4 : 0, i);
	us = (qt_now() - start) / 1000;
	qt_check(us > 10 * FRAME - 1500 && us < 10 * FRAME + 1500, "ten flips take ten frames (%u us)", (unsigned)us);
	qt_check(qt_interrupts(lcd()->name) == interrupts + 11, "and an interrupt each");
	qt_run(5 * FRAME);
	qt_check(qt_interrupts(lcd()->name) == interrupts + 11, "there is none without a flip");

	/* The frames in between must not count as the one that shows the flip. */
	flip(0, 0);
	qt_run(3 * FRAME + 5000);
	start = qt_now();
	flip(m->w * m->h * 4, 0);
	us = (qt_now() - start) / 1000;
	qt_check(us > FRAME - 5000 - 1500 && us < FRAME - 5000 + 1500, "a flip 5 ms after a frame takes %u us", (unsigned)us);
	flip(0, 0);
	qt_run(FRAME);

	/* Another device on the same line. */
	qt_unclaimed();
	interrupts = qt_interrupts(lcd()->name);
	qt_set_line(qt_case->board->intercept.path, NULL, lcd()->irqs[0].line, true);
	qt_run(100);
	qt_set_line(qt_case->board->intercept.path, NULL, lcd()->irqs[0].line, false);
	qt_run(100);
	qt_check(qt_unclaimed() && qt_interrupts(lcd()->name) == interrupts, "the driver leaves another device's interrupt alone");
}

/* More requests than the driver takes. */
static void queue(const struct mode *m)
{
	static union qt_display_request r[QT_DISPLAY_REQUESTS];
	unsigned k, st, good = 0, busy = 0, sent = 0;
	uint32_t page = m->w * m->h * 4;

	for (k = 0; k < QT_DISPLAY_REQUESTS; k++) {
		memset(&r[k], 0, sizeof r[k]);
		r[k].flip.fb_offset = k % 2 ? 0 : page;
		sent += (unsigned)qt_display_send(unit, k, UDI_X_DISPLAY_FLIP_CB_NUM, &r[k], NULL, 0);
	}
	for (k = 0; k < QT_DISPLAY_REQUESTS; k++) {
		if (!QT_WAIT(qt_display_done(unit, k, &st), 1000))
			break;
		good += st == UDI_OK && k < 8;
		busy += st == UDI_STAT_BUSY && k >= 8;
	}
	qt_check(sent == 12 && good == 8 && busy == 4, "of 12 flips at once 8 are done and 4 find it busy");
	expect_registers(m, XRGB, 0, "the last of them");
}

static void vblanks(const struct mode *m)
{
	struct qt_display_events *e = qt_display_events(unit);
	unsigned long n;

	qt_check(!e->vblanks && ctrl(UDI_X_DISPLAY_CTRL_VBLANK_ON, 0) == UDI_OK, "vertical blank events on");
	qt_run(1000000);
	n = e->vblanks;
	qt_check(n >= 59 && n <= 61 && !e->gaps && !e->other, "%lu events in a second, without a gap", n);
	qt_check(flip(0, 0xabcd) == UDI_OK && QT_WAIT(e->stamp == 0xabcd, 40) && !e->gaps, "they name the flip on the screen");
	qt_display_hold(unit, 1);
	n = e->vblanks;
	qt_run(10 * FRAME);
	qt_check(e->vblanks == n + 2 && flip(0, 0) == UDI_OK, "a client that keeps the events gets two");
	qt_display_hold(unit, 0);
	qt_run(3 * FRAME);
	qt_check(e->gaps == 1 && e->vblanks >= n + 4, "then it sees that some are missing");
	/* They continue after the screen was off. */
	qt_check(ctrl(UDI_X_DISPLAY_CTRL_DPMS, 3) == UDI_OK, "display off");
	n = e->vblanks;
	qt_run(5 * FRAME);
	qt_check(e->vblanks == n, "no events while it is off");
	qt_check(ctrl(UDI_X_DISPLAY_CTRL_DPMS, 0) == UDI_OK && QT_WAIT(e->vblanks > n, 40), "they come back with it");
	qt_check(ctrl(UDI_X_DISPLAY_CTRL_VBLANK_OFF, 0) == UDI_OK && !reg(mask()), "events off");
	n = e->vblanks;
	qt_run(5 * FRAME);
	qt_check(e->vblanks == n && !e->other, "none any more");
	expect_registers(m, XRGB, 0, "after the events");
}

/* The order of the two switches is what keeps a panel from damage. */
static void power(const struct mode *m)
{
	union qt_display_request r = { .ctrl = { .op = UDI_X_DISPLAY_CTRL_DPMS, .value = 3 } };
	unsigned st = 99;

	qt_check(fill(m, XRGB, 70) == UDI_OK, "a picture");
	qt_display_send(unit, 1, UDI_X_DISPLAY_CTRL_CB_NUM, &r, NULL, 0);
	qt_run(5000);
	qt_check(reg(control()) == (lit(XRGB) & ~PWR), "off: first the power of the panel");
	qt_check(QT_WAIT(qt_display_done(unit, 1, &st), 100) && st == UDI_OK, "then all of it");
	expect_dark("display off");
	qt_check(!active() && flip(0, 0) == UDI_STAT_INVALID_STATE, "no flip while it is off");
	qt_check(ctrl(UDI_X_DISPLAY_CTRL_DPMS, 1) == UDI_OK, "off is off");
	r.ctrl.value = 0;
	qt_display_send(unit, 1, UDI_X_DISPLAY_CTRL_CB_NUM, &r, NULL, 0);
	qt_run(5000);
	qt_check(reg(control()) == (lit(XRGB) & ~PWR), "on: first the signals");
	qt_check(QT_WAIT(qt_display_done(unit, 1, &st), 100) && st == UDI_OK && active(), "then the power of the panel");
	expect_registers(m, XRGB, 0, "display on");
	expect_screen(m, "display on");

	/* Suspended, the driver keeps requests until it resumes. */
	qt_check(qt_display_power(unit, 0) == UDI_OK, "suspend");
	expect_dark("suspended");
	set_reg(0, 0);					/* it may forget everything */
	set_reg(4, 0);
	set_reg(8, 0);
	set_reg(UPBASE, 0);
	memset(&r, 0, sizeof r);
	qt_display_send(unit, 1, UDI_X_DISPLAY_FLIP_CB_NUM, &r, NULL, 0);
	qt_run(100000);
	qt_check(!qt_display_done(unit, 1, &st), "a flip waits");
	qt_check(qt_display_power(unit, 1) == UDI_OK, "resume");
	qt_check(QT_WAIT(qt_display_done(unit, 1, &st), 100) && st == UDI_OK, "the flip is done");
	expect_registers(m, XRGB, 0, "resumed");
	expect_screen(m, "resumed");

	qt_check(modeset_off() == UDI_OK && !active(), "a modeset to nothing");
	expect_dark("no mode");
	qt_check(flip(0, 0) == UDI_STAT_INVALID_STATE && fill(m, XRGB, 1) == UDI_STAT_INVALID_STATE &&
		 ctrl(UDI_X_DISPLAY_CTRL_DPMS, 0) == UDI_STAT_INVALID_STATE, "then there is nothing to flip, fill or switch on");
	qt_check(modeset(m, XRGB, 0) == UDI_OK && fill(m, XRGB, 71) == UDI_OK, "on again");
	expect_screen(m, "on again");
}

/* A controller that fails. */
static void errors(const struct mode *m)
{
	const struct qt_display_events *e = qt_display_events(unit);
	uint32_t page = m->w * m->h * 4;
	uint64_t start;
	unsigned st;

	qt_inject(lcd()->name, 0, MIS, MBERROR, 1);
	st = flip(page, 0);
	qt_check(st == UDI_STAT_HW_PROBLEM && !qt_injections_left(), "a bus error fails the flip (0x%x)", st);
	expect_registers(m, XRGB, 0, "after the bus error");
	expect_screen(m, "after the bus error");
	qt_check(flip(page, 0) == UDI_OK && flip(0, 0) == UDI_OK, "the next flips work");

	/* The frame comes, its interrupt does not. */
	qt_hold_interrupts(true);
	start = qt_now();
	qt_check(flip(0, 0) == UDI_OK && qt_now() - start < 60000000, "a flip without its interrupt takes %u us",
		 (unsigned)((qt_now() - start) / 1000));
	/* Neither comes. */
	qt_inject(lcd()->name, 0, RIS, 0, ~0u);
	start = qt_now();
	st = flip(page, 0);
	qt_check(st == UDI_STAT_HW_PROBLEM && qt_now() - start < 300000000, "a flip without a frame fails after %u ms",
		 (unsigned)((qt_now() - start) / 1000000));
	expect_registers(m, XRGB, 0, "after that");
	st = modeset(m, XRGB, 0);
	qt_check(st == UDI_STAT_HW_PROBLEM && !active(), "a modeset fails too (0x%x)", st);
	expect_dark("after the failed modeset");
	qt_inject(lcd()->name, 0, RIS, 0, 0);
	qt_hold_interrupts(false);
	qt_check(modeset(m, XRGB, 0) == UDI_OK && fill(m, XRGB, 80) == UDI_OK, "it works again when the controller does");
	expect_screen(m, "after the errors");

	/* The same while the driver resumes. */
	qt_inject(lcd()->name, 0, RIS, 0, ~0u);
	qt_hold_interrupts(true);
	qt_check(modeset(m, XRGB, 0) == UDI_STAT_HW_PROBLEM && qt_display_power(unit, 0) == UDI_OK &&
		 qt_display_power(unit, 1) == UDI_OK, "suspend and resume a dark display");
	qt_inject(lcd()->name, 0, RIS, 0, 0);
	qt_hold_interrupts(false);
	qt_check(modeset(m, XRGB, 0) == UDI_OK, "and light it");
	qt_check(qt_display_power(unit, 0) == UDI_OK, "suspend");
	qt_inject(lcd()->name, 0, RIS, 0, ~0u);
	qt_hold_interrupts(true);
	st = qt_display_power(unit, 1);
	qt_check(st == UDI_STAT_HW_PROBLEM && !active(), "a resume without a frame fails (0x%x)", st);
	expect_dark("after the failed resume");
	qt_check(e->other == 1 && e->other_kind == UDI_X_DISPLAY_EV_HOTPLUG &&
		 e->other_flags == UDI_X_DISPLAY_EVF_STATE_LOST, "the client hears that its mode is lost");
	qt_inject(lcd()->name, 0, RIS, 0, 0);
	qt_hold_interrupts(false);
	qt_check(modeset(m, XRGB, 0) == UDI_OK, "a modeset helps");

	/* Again, with a client that has all events and hears of it when it returns one. */
	qt_check(ctrl(UDI_X_DISPLAY_CTRL_VBLANK_ON, 0) == UDI_OK, "events on");
	qt_display_hold(unit, 1);
	qt_run(4 * FRAME);
	qt_check(qt_display_power(unit, 0) == UDI_OK, "suspend");
	qt_inject(lcd()->name, 0, RIS, 0, ~0u);
	qt_hold_interrupts(true);
	st = qt_display_power(unit, 1);
	qt_check(st == UDI_STAT_HW_PROBLEM && e->other == 1, "a failed resume without an event to tell it");
	qt_display_hold(unit, 0);
	qt_check(QT_WAIT(e->other == 2, 10) && e->other_flags == UDI_X_DISPLAY_EVF_STATE_LOST, "it is told later");
	qt_inject(lcd()->name, 0, RIS, 0, 0);
	qt_hold_interrupts(false);
	qt_check(modeset(m, XRGB, 0) == UDI_OK && ctrl(UDI_X_DISPLAY_CTRL_VBLANK_OFF, 0) == UDI_OK && e->other == 2,
		 "once, and a modeset helps");
}

/* Unbind with a flip that waits for its frame, more behind it, and events that
 * the client keeps. */
static void unbind(const struct mode *m)
{
	static union qt_display_request r[4];
	unsigned bound = qt_bound("pl11x"), k, st, ended = 0;
	uint64_t start;

	qt_check(ctrl(UDI_X_DISPLAY_CTRL_VBLANK_ON, 0) == UDI_OK, "events on");
	qt_display_hold(unit, 1);
	qt_run(3 * FRAME);
	flip(0, 0);					/* the frame has just begun */
	memset(r, 0, sizeof r);
	for (k = 0; k < 4; k++) {
		r[k].flip.fb_offset = m->w * m->h * 4;
		qt_display_send(unit, k, UDI_X_DISPLAY_FLIP_CB_NUM, &r[k], NULL, 0);
	}
	qt_run(2000);
	qt_check(!qt_display_done(unit, 0, &st) && (reg(mask()) & LNBU), "a flip waits for the frame");
	qt_unbind_start("pl11x");
	qt_run(200000);
	qt_check(!qt_unbound() && !(reg(mask()) & LNBU), "the driver waits for the client's events, not for the frame");
	start = qt_now();
	qt_display_hold(unit, 0);
	qt_check(QT_WAIT(qt_unbound(), 1000) && qt_bound("pl11x") == 0 && bound == 1, "the driver unbinds in %u ms",
		 (unsigned)((qt_now() - start) / 1000000));
	for (k = 0; k < 4; k++)
		ended += qt_display_done(unit, k, &st) && st == UDI_STAT_TERMINATED;
	qt_check(ended == 4, "the four flips end as terminated");
	expect_dark("unbound");
	qt_check(!qt_dma_in_use(), "no DMA memory is left");
}

/* What the firmware shows is not the driver's until the first modeset. */
static void inherited(const struct mode *m)
{
	uint32_t shown = lit(XRGB);

	set_reg(control(), shown);
	set_reg(mask(), 0x1e);			/* and it left its interrupts on */
	qt_rescan();
	qt_check(qt_bound("pl11x") == 1 && qt_display_bound(0) != NULL, "the driver binds again");
	qt_check(reg(control()) == shown && !reg(mask()), "the firmware's picture stays, its interrupts do not");
	qt_unbind("pl11x");
	qt_check(reg(control()) == shown, "also when the driver leaves");
	qt_rescan();
	find_memory(m);
	qt_check(fill(m, XRGB, 90) == UDI_OK, "a picture of ours");
	expect_registers(m, XRGB, 0, "taken over");
	expect_screen(m, "taken over");

	/* A controller that is none of the two, or gone. */
	qt_inject("lcd", 0, PERIPHID0, 0x12, 1);
	qt_rescan();
	qt_check(!qt_bound("pl11x"), "another part number is refused");
	qt_inject("lcd", 0, PERIPHID0 + 0x14, 0xffffffff, 1);
	qt_rescan();
	qt_check(!qt_bound("pl11x"), "a wrong identification is refused");
	qt_rescan();
	qt_check(qt_bound("pl11x") == 1, "the right one is not");
}

/* The client leaves with its events on, and no request under way. The picture
 * stays, the interrupts do not. */
static void client_leaves(const struct mode *m)
{
	unsigned long interrupts;

	find_memory(m);
	qt_check(fill(m, XRGB, 95) == UDI_OK && ctrl(UDI_X_DISPLAY_CTRL_VBLANK_ON, 0) == UDI_OK, "a picture and events");
	qt_display_hold(0, 1);
	qt_run(4 * FRAME);
	qt_unbind_start("pl11x");
	qt_run(1000);
	interrupts = qt_interrupts(lcd()->name);
	qt_run(5 * FRAME);
	qt_check(!qt_unbound() && !reg(mask()) && qt_interrupts(lcd()->name) == interrupts,
		 "no interrupts for a client that leaves (mask 0x%x, %lu)", reg(mask()),
		 qt_interrupts(lcd()->name) - interrupts);
	expect_registers(m, XRGB, 0, "the client leaves");
	expect_screen(m, "the client leaves");
	qt_display_hold(0, 0);
	qt_check(QT_WAIT(qt_unbound(), 1000), "then the driver unbinds");
	expect_dark("unbound again");
}

static void start_unbind(void) { qt_unbind_start("pl11x"); }

/* The client leaves while the driver resumes. That does not stop the resume. */
static void resume_and_unbind(const struct mode *m)
{
	unsigned st;

	qt_rescan();
	find_memory(m);
	qt_check(qt_display_power(0, 0) == UDI_OK, "suspend");
	/* The driver pauses for 20 ms and then waits for a frame. */
	qt_after(25000, start_unbind);
	st = qt_display_power(0, 1);
	qt_check(st == UDI_OK, "the resume ends well (0x%x)", st);
	qt_check(QT_WAIT(qt_unbound(), 1000), "then the driver unbinds");
	expect_dark("unbound after a resume");
}

/* ---- the cases -------------------------------------------------------------------------------------- */

static void run_versatile(void)
{
	const struct mode *const modes[] = { &by2_800, &by3_640 };

	if (!described(modes, 2, true))
		return;
	find_memory(&by2_800);
	pages(&by3_640, RGB565, 10);
	pages(&by3_640, XRGB, 20);
	pages(&by2_800, RGB565, 30);
	pages(&by2_800, XRGB, 40);
	own_timing();
	refusals(&by2_800);
	timing(&by2_800);
	queue(&by2_800);
	vblanks(&by2_800);
	power(&by2_800);
	errors(&by2_800);
	unbind(&by2_800);
	inherited(&by2_800);
	client_leaves(&by2_800);
	resume_and_unbind(&by2_800);
}

static void run_integrator(void)
{
	const struct mode *const modes[] = { &bypass_640 };

	if (!described(modes, 1, true))
		return;
	find_memory(&bypass_640);
	pages(&bypass_640, XRGB, 10);
	refusals(&bypass_640);
	timing(&bypass_640);
	queue(&bypass_640);
	vblanks(&bypass_640);
	power(&bypass_640);
	errors(&bypass_640);
	unbind(&bypass_640);
	inherited(&bypass_640);
	client_leaves(&bypass_640);
	resume_and_unbind(&bypass_640);
}

/* Two controllers, each with its driver. The screen is the first one's. */
static void run_vexpress(void)
{
	const struct mode *const modes[] = { &by2_1024, &by5_640 }, *const second[] = { &bypass_1024 };
	static union qt_display_request r[2];
	uint32_t page = 1024 * 768 * 4;
	unsigned st[2] = { 99, 99 }, seen = 0;

	qt_check(qt_bound("pl11x") == 2, "two controllers");
	if (!described(modes, 2, true))
		return;
	find_memory(&by2_1024);
	pages(&by5_640, RGB565, 10);
	pages(&by5_640, XRGB, 20);
	pages(&by2_1024, RGB565, 30);
	pages(&by2_1024, XRGB, 40);
	refusals(&by2_1024);
	timing(&by2_1024);
	queue(&by2_1024);
	vblanks(&by2_1024);
	power(&by2_1024);
	errors(&by2_1024);
	qt_check(fill(&by2_1024, XRGB, 50) == UDI_OK, "a picture");

	unit = 1;
	if (!described(second, 1, true))
		return;
	find_memory(&bypass_1024);
	qt_check(modeset(&bypass_1024, RGB565, 0) == UDI_OK, "the second one with 16 bits");
	expect_registers(&bypass_1024, RGB565, 0, "second");
	qt_check(modeset(&bypass_1024, XRGB, 0) == UDI_OK, "and with 32");
	expect_registers(&bypass_1024, XRGB, 0, "second");
	timing(&bypass_1024);
	/* Both at once: neither takes the other's interrupt. */
	r[0].flip.fb_offset = r[1].flip.fb_offset = page;
	qt_display_send(0, 1, UDI_X_DISPLAY_FLIP_CB_NUM, &r[0], NULL, 0);
	qt_display_send(1, 1, UDI_X_DISPLAY_FLIP_CB_NUM, &r[1], NULL, 0);
	QT_WAIT((seen |= (unsigned)qt_display_done(0, 1, &st[0]) | (unsigned)qt_display_done(1, 1, &st[1]) << 1) == 3, 40);
	qt_check(seen == 3 && st[0] == UDI_OK && st[1] == UDI_OK, "a flip on each at once");
	expect_registers(&bypass_1024, XRGB, page, "second");
	unit = 0;
	expect_registers(&by2_1024, XRGB, page, "first");
	qt_check(flip(0, 0) == UDI_OK, "flip back");
	expect_screen(&by2_1024, "the first still has its picture");
	qt_unbind("pl11x");
	expect_dark("first");
	unit = 1;
	expect_dark("second");
	unit = 0;
}

/* Without an interrupt the driver looks for the new frame itself. */
static void run_polled(void)
{
	const struct mode *const modes[] = { &by2_800, &by3_640 };
	uint64_t start, us;
	unsigned i;

	if (!described(modes, 2, false))
		return;
	find_memory(&by2_800);
	pages(&by2_800, XRGB, 10);
	flip(0, 0);
	start = qt_now();
	for (i = 0; i < 10; i++)
		flip(0, i);
	us = (qt_now() - start) / 1000;
	qt_check(us > 9 * FRAME && us < 14 * FRAME && !qt_interrupts(NULL), "ten flips take %u us", (unsigned)us);
	qt_check(ctrl(UDI_X_DISPLAY_CTRL_VBLANK_ON, 0) == UDI_STAT_NOT_SUPPORTED, "there are no vertical blank events");
	qt_unbind("pl11x");
	expect_dark("unbound");
}

/* Descriptions that do not fit the driver, and a PrimeCell of another kind. */
static const struct qt_device no_clock = {
	.name = "no-clock", .compatible = { "arm,pl110" }, .regs = VERSATILE_REGS, .irqs = { QT_LINE(16) },
};
static const struct qt_device slow_clock = {
	.name = "slow-clock", .compatible = { "arm,pl110" }, .regs = VERSATILE_REGS, .irqs = { QT_LINE(16) },
	.attrs = CLOCK(10000000),
};
static const struct qt_device few_registers = {
	.name = "few-registers", .compatible = { "arm,pl110" },
	.regs = { { .base = 0x10120000, .size = 0x800, .widths = 4 } }, .attrs = CLOCK(80000000),
};
static const struct qt_device a_uart = {
	.name = "uart", .compatible = { "arm,pl110" },
	.regs = { { .base = 0x101f1000, .size = 0x1000, .widths = 4 } }, .irqs = { QT_LINE(12) }, .attrs = CLOCK(80000000),
};

static void run_refused(void)
{
	qt_check(!qt_bound("pl11x") && !qt_display_bound(0), "the driver refuses all four");
	qt_check(!qt_interrupts(NULL), "without an interrupt");
}

const struct qt_case qt_cases[] = {
	{ .name = "versatilepb", .board = &versatilepb, .devices = QT_DEVICES(&versatile_lcd), .run = run_versatile },
	{ .name = "integratorcp", .board = &integratorcp, .devices = QT_DEVICES(&integrator_lcd), .run = run_integrator },
	{ .name = "vexpress-a9", .board = &vexpress_a9, .devices = QT_DEVICES(&tile_lcd, &motherboard_lcd),
	  .run = run_vexpress },
	{ .name = "polled", .board = &versatilepb, .devices = QT_DEVICES(&versatile_polled), .run = run_polled },
	{ .name = "refused", .board = &versatilepb,
	  .devices = QT_DEVICES(&no_clock, &slow_clock, &few_registers, &a_uart), .run = run_refused },
	{0}
};
