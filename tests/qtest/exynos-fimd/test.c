/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * udi_exynos_fimd on QEMU's model of the display controller. A canvas in this
 * file says what the screen has to show, and QEMU's screendump what it does
 * show. The registers are compared with values worked out by hand.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <udi.h>
#include "qtest.h"
#include "qt_display.h"

#define XRGB	UDI_X_DISPLAY_FMT_XRGB8888
#define RGB565	UDI_X_DISPLAY_FMT_RGB565

#define FIMD		0x11c00000u
#define VIDCON0		0x00
#define  ENVID_F	0x01u
#define  ENVID		0x02u
#define VIDCON1		0x04
#define VIDTCON(n)	(0x10u + 4 * (n))
#define WINCON(n)	(0x20u + 4 * (n))
#define  ENWIN		0x01u
#define SHADOWCON	0x34
#define VIDOSDA(n)	(0x40u + 16 * (n))
#define VIDOSDB(n)	(0x44u + 16 * (n))
#define VIDOSD0C	0x48
#define START(n)	(0xa0u + 8 * (n))
#define END(n)		(0xd0u + 8 * (n))
#define LINES(n)	(0x100u + 4 * (n))
#define VIDINTCON0	0x130
#define  FRAME_ON	0x1001u
#define VIDINTCON1	0x134
#define WINMAP(n)	(0x180u + 4 * (n))
#define  MAP		0x01000000u

#define FRAME	16667u			/* us, see panel() */
#define MAX_W	1024
#define MAX_H	768

/* ---- the boards ------------------------------------------------------------- */

#define COMBINER	0x10440000u	/* the external one: it has 8 inputs for each output */

/* What an interrupt controller's driver would do for group 11, the FIMD's. */
static void enable_group(void) { qt_write(COMBINER + 0x20, 4, QT_LITTLE, 0x07000000); }

#define BOARD(machine_, target) .name = (machine_), .qemu = (target), .machine = (machine_), \
	.ram_base = 0x40000000, .ram_size = 1024 << 20, .private_ram = true
#define DIRECT { .path = "/machine/unattached/device[31]", .output = "sysbus-irq" }
static const struct qt_board smdkc210 = {
	BOARD("smdkc210", "arm"), .intercept = { .path = "/machine/soc/ext-gic" }, .setup = enable_group,
};
static const struct qt_board nuri = { BOARD("nuri", "arm"), .intercept = DIRECT };
static const struct qt_board nuri_aarch64 = { BOARD("nuri", "aarch64"), .intercept = DIRECT };

#define LCD(...)	.name = "fimd", .compatible = { "samsung,exynos4210-fimd" }, \
	.regs = { { .base = FIMD, .size = 0x4114, .widths = 4 } }, __VA_ARGS__
#define CLOCK(hz)	.attrs = { QT_U32("plat_clock_frequency", hz) }
/* All three interrupts of the controller arrive on the line of their group. */
#define GROUPED		.irqs = { QT_LINE(11), QT_LINE(11), QT_LINE(11) }
#define SEPARATE	.irqs = { QT_LINE(0), QT_LINE(1), QT_LINE(2) }
static const struct qt_device smdkc210_lcd = { LCD(GROUPED, CLOCK(160000000)) };
static const struct qt_device nuri_lcd = { LCD(SEPARATE, CLOCK(65000000)) };
static const struct qt_device fast_lcd = { LCD(SEPARATE, CLOCK(800000000)) };
static const struct qt_device polled_lcd = { LCD(CLOCK(65000000)) };
/* One interrupt, which is not the one for frames. */
static const struct qt_device fifo_only_lcd = { LCD(.irqs = { QT_LINE(0) }, CLOCK(65000000)) };

/* ---- registers ----------------------------------------------------------------- */

static const unsigned unit;		/* the client's number for the display */

static uint32_t reg(uint32_t offset) { return (uint32_t)qt_read(FIMD + offset, 4, QT_LITTLE); }
static void set_reg(uint32_t offset, uint32_t v) { qt_write(FIMD + offset, 4, QT_LITTLE, v); }

/*
 * QEMU draws a frame only when somebody looks at the screen, and nobody does
 * here. It also draws one when a window begins or ceases to show a single
 * colour. Window 4 is off, so nothing of that is visible. This function is the
 * panel that takes 60 frames a second from the controller. They are complete
 * frames of the model, with the interrupt, and end a "per frame off".
 */
static bool panel_on;

static void draw(void) { set_reg(WINMAP(4), reg(WINMAP(4)) ^ MAP); }

static void panel(void)
{
	if (!panel_on)
		return;
	draw();
	qt_after(FRAME, panel);
}

static void start_panel(void)
{
	panel_on = true;
	qt_after(FRAME, panel);
}

/* From now on there are no frames, as if the pixel clock had stopped. */
static void stop_panel(void)
{
	panel_on = false;
	qt_run(FRAME + 1000);
}

struct mode {
	unsigned w, h, clock;			/* what the driver offers, in kHz */
	uint32_t vidcon0, vidcon1, vidtcon[3];
};
static const struct mode by3_1024 = { 1024, 600, 53333, 0x097, 0x60, { 0x000c0b09, 0x00639f3b, 0x0012bbff } };
static const struct mode by4_800 = { 800, 600, 40000, 0x0d7, 0x00, { 0x00160003, 0x0057277f, 0x0012bb1f } };
static const struct mode by5_800 = { 800, 480, 32000, 0x117, 0x60, { 0x001c0c02, 0x00a7272f, 0x000efb1f } };
static const struct mode by6_640 = { 640, 480, 26666, 0x157, 0x60, { 0x00200901, 0x002f0f5f, 0x000efa7f } };
static const struct mode direct_1024 = { 1024, 768, 65000, 0x007, 0x60, { 0x001c0205, 0x009f1787, 0x0017fbff } };
static const struct mode by2_800 = { 800, 480, 32500, 0x057, 0x60, { 0x001c0c02, 0x00a7272f, 0x000efb1f } };
static const struct mode by12_1024 = { 1024, 768, 66666, 0x2d7, 0x60, { 0x001c0205, 0x009f1787, 0x0017fbff } };
static const struct mode by16_1024 = { 1024, 600, 50000, 0x3d7, 0x60, { 0x000c0b09, 0x00639f3b, 0x0012bbff } };
static const struct mode by20_800 = { 800, 600, 40000, 0x4d7, 0x00, { 0x00160003, 0x0057277f, 0x0012bb1f } };
static const struct mode by24_800 = { 800, 480, 33333, 0x5d7, 0x60, { 0x001c0c02, 0x00a7272f, 0x000efb1f } };
static const struct mode by32_640 = { 640, 480, 25000, 0x7d7, 0x60, { 0x00200901, 0x002f0f5f, 0x000efa7f } };

static udi_x_display_mode_t offered[8];
static unsigned n_offered;
static uint32_t memory;			/* where the driver's framebuffer is */
static uint32_t polarity;		/* what a firmware left in VIDCON1 */

static void expect_registers_gap(const struct mode *m, unsigned format, uint32_t offset, uint32_t gap, const char *what)
{
	uint32_t line = m->w * (format == XRGB ? 4 : 2), start = memory + offset;
	const struct { unsigned reg; uint32_t value; } want[] = {
		{ VIDCON0, m->vidcon0 }, { VIDCON1, m->vidcon1 | polarity },
		{ VIDTCON(0), m->vidtcon[0] }, { VIDTCON(1), m->vidtcon[1] }, { VIDTCON(2), m->vidtcon[2] },
		/* 24 bits in words with the halves swapped, or 5:6:5 with the quarters */
		{ WINCON(0), format == XRGB ? 0x802d : 0x10015 },
		{ WINCON(1), 0 }, { WINCON(2), 0 }, { WINCON(3), 0 }, { WINCON(4), 0 }, { SHADOWCON, 1 },
		{ VIDOSDA(0), 0 }, { VIDOSDB(0), (m->w - 1) << 11 | (m->h - 1) }, { VIDOSD0C, m->w * m->h },
		{ START(0), start }, { END(0), start + (line + gap) * m->h }, { LINES(0), gap << 13 | line },
		{ WINMAP(0), 0 },
	};
	unsigned i, wrong = 0;

	for (i = 0; i < sizeof want / sizeof want[0]; i++)
		if (reg(want[i].reg) != want[i].value) {
			wrong++;
			qt_log("register 0x%03x is 0x%08x, not 0x%08x", want[i].reg, reg(want[i].reg), want[i].value);
		}
	qt_check(!wrong, "%s: the registers for %ux%u with %u bits at 0x%x", what, m->w, m->h, format == XRGB ? 32 : 16,
		 offset);
}

static void expect_registers(const struct mode *m, unsigned format, uint32_t offset, const char *what)
{
	expect_registers_gap(m, format, offset, 0, what);
}

static bool masked(void) { return !(reg(VIDINTCON0) & FRAME_ON); }

static void expect_dark(const char *what)
{
	qt_check(!reg(VIDCON0) && !(reg(WINCON(0)) & ENWIN) && !reg(SHADOWCON) && masked(), "%s: the controller is off", what);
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

	for (i = 0; i < n_offered && (offered[i].hdisplay != m->w || offered[i].vdisplay != m->h); i++)
		;
	if (i == n_offered)
		qt_fatal("%ux%u is not offered", m->w, m->h);
	st = modeset_as(&offered[i], format, offset, &pitch);
	if (st == UDI_OK && pitch != m->w * (format == XRGB ? 4 : 2))
		qt_check(false, "%u bytes a line", pitch);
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
		set_reg(START(0), memory);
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
		/* 5 or 6 bits become 8 so that all ones stay all ones */
		shown[0] = (uint8_t)((mem[1] & 0xf8) | mem[1] >> 5);
		shown[1] = (uint8_t)((mem[1] & 7) << 5 | (mem[0] & 0xe0) >> 3 | (mem[1] & 6) >> 1);
		shown[2] = (uint8_t)((mem[0] & 0x1f) << 3 | (mem[0] & 0x1c) >> 2);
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

static void expect_screen(const struct mode *m, const char *what)
{
	static uint8_t shown[MAX_H * MAX_W * 3];
	char header[32], got[32] = "";
	unsigned x, y, wrong = 0, bad_x = 0, bad_y = 0;
	int n = snprintf(header, sizeof header, "P6\n%u %u\n255\n", m->w, m->h);

	/* QEMU redraws what its own CPUs and devices wrote. It cannot see that this
	 * process wrote to the shared memory. This redraws it all. */
	draw();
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
	uint32_t formats = 1u << XRGB | 1u << RGB565;
	unsigned i, st;

	if (!qt_check(b != NULL, "the driver and its client are bound"))
		return false;
	qt_check(b->caps == (UDI_X_DISPLAY_CAP_FLUSH_DATA | UDI_X_DISPLAY_CAP_FLIP |
			     (interrupts ? UDI_X_DISPLAY_CAP_VBLANK : 0u)) && b->formats == formats &&
		 b->fb_regset == UDI_X_DISPLAY_NO_REGSET && b->n_connectors == 1 && b->n_pipes == 1 && b->max_req == 8,
		 "caps 0x%x, formats 0x%x", (unsigned)b->caps, (unsigned)b->formats);
	qt_check(b->fb_size == 2 * modes[0]->w * modes[0]->h * 4 && b->pitch_align == 8, "memory for two pictures: %u",
		 (unsigned)b->fb_size);
	st = qt_display_call(unit, UDI_X_DISPLAY_CONN_CB_NUM, &r, NULL, 0);
	qt_check(st == UDI_OK && r.conn.n_modes == n && r.conn.status == UDI_X_DISPLAY_STATUS_UNKNOWN && !r.conn.edid_buf &&
		 !(r.conn.flags & UDI_X_DISPLAY_CONN_ACTIVE), "a dark connector with %u modes", r.conn.n_modes);

	n_offered = 0;
	for (i = 0; i < n; i += r.modes.count) {	/* a few at a time */
		memset(&r.modes, 0, sizeof r.modes);
		r.modes.start = (udi_ubit16_t)i;
		st = qt_display_call(unit, UDI_X_DISPLAY_MODES_CB_NUM, &r, NULL, 0);
		if (!qt_check(st == UDI_OK && r.modes.total == n && r.modes.count && i + r.modes.count <= n,
			      "%u modes from the %uth", r.modes.count, i))
			return false;
		memcpy(offered + i, r.modes.mode, r.modes.count * sizeof offered[0]);
		n_offered += r.modes.count;
	}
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
	if (!qt_display_bound(unit))
		qt_fatal("the driver is not bound");
	qt_check(modeset(m, XRGB, 0) == UDI_OK, "the first modeset");
	memory = reg(START(0));
	/* or this process has no such memory, and it ends here */
	(void)qt_ram(memory, qt_display_bound(unit)->fb_size);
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

/* A timing that is not in the list, for a small panel, and lines with a gap
 * between them. 160 MHz by 16. */
static void own_timing(void)
{
	static const struct mode small = { 320, 240, 10000, 0x3d7, 0, { 0x00930901, 0x00630f3f, 0x0007793f } };
	const udi_x_display_mode_t m = {
		.clock_khz = 10000, .hdisplay = 320, .hsync_start = 336, .hsync_end = 400, .htotal = 500,
		.vdisplay = 240, .vsync_start = 250, .vsync_end = 252, .vtotal = 400
	};
	uint32_t pitch = 0;

	qt_check(modeset_as(&m, XRGB, 64, &pitch) == UDI_OK && pitch == 1280, "a timing of the client's own");
	expect_registers(&small, XRGB, 64, "own timing");
	qt_check(fill(&small, XRGB, 60) == UDI_OK, "a small picture");
	expect_screen(&small, "own timing");
	pitch = 1280 + 200;
	qt_check(modeset_as(&m, XRGB, 8, &pitch) == UDI_OK && pitch == 1480, "a pitch of the client's own");
	expect_registers_gap(&small, XRGB, 8, 200, "own pitch");
	qt_check(fill(&small, XRGB, 62) == UDI_OK, "a small picture");
	expect_screen(&small, "own pitch");
	pitch = 640 + 8;
	qt_check(modeset_as(&m, RGB565, 0, &pitch) == UDI_OK && pitch == 648, "the same with 16 bits");
	expect_registers_gap(&small, RGB565, 0, 8, "own pitch");
	qt_check(fill(&small, RGB565, 63) == UDI_OK, "a small picture");
	expect_screen(&small, "own pitch");
	qt_check(modeset(&by3_1024, XRGB, 0) == UDI_OK && fill(&by3_1024, XRGB, 61) == UDI_OK, "a listed mode again");
}

/* No refused request may change a register or the screen. */
static void refusals(const struct mode *m)
{
	const udi_x_display_mode_t good = offered[0];
	const uint32_t size = m->w * m->h * 4, end = (uint32_t)qt_display_bound(unit)->fb_size;
	unsigned long interrupts = qt_interrupts(NULL);
	static const uint32_t black[16 * 16];
	union qt_display_request r;
	udi_x_display_mode_t bad[15];
	uint32_t pitch;
	unsigned i, st;

#define REFUSED(status, call, what) \
	do { st = (call); qt_check(st == (status), "%s is refused (0x%x)", what, st); } while (0)
	for (i = 0; i < 15; i++)
		bad[i] = good;
	bad[0].hdisplay -= 1;				/* the DMA takes two pixels at a time */
	bad[1].clock_khz = good.clock_khz * 9 / 10;	/* the divider cannot do it */
	bad[2].clock_khz = 0;
	bad[3].hsync_end = bad[3].hsync_start;
	bad[4].hsync_end = (udi_ubit16_t)(bad[4].hsync_start + 257);	/* more than the field holds */
	bad[4].htotal = (udi_ubit16_t)(bad[4].hsync_end + 100);
	bad[5].vsync_end = (udi_ubit16_t)(bad[5].vsync_start + 257);
	bad[5].vtotal = (udi_ubit16_t)(bad[5].vsync_end + 10);
	bad[6].flags |= UDI_X_DISPLAY_MODE_INTERLACE;
	bad[7].hdisplay = 2048;				/* more than fits the line length */
	bad[7].hsync_start = 2100;
	bad[7].hsync_end = 2200;
	bad[7].htotal = 2300;
	bad[8].vtotal = bad[8].vsync_start;		/* ends before its sync */
	bad[9].hsync_start = (udi_ubit16_t)(bad[9].hdisplay - 1);
	bad[10].hdisplay = 0;
	bad[11].vsync_start = bad[11].vdisplay;		/* the porches cannot be empty */
	bad[12].vtotal = bad[12].vsync_end;
	bad[13].clock_khz = 100;			/* below what the divider can do */
	bad[14].hdisplay = 126;				/* too narrow for the bursts */
	for (i = 0; i < 15; i++) {
		pitch = 0;
		REFUSED(UDI_STAT_NOT_SUPPORTED, modeset_as(&bad[i], XRGB, 0, &pitch), "an impossible mode");
	}
	pitch = 0;
	REFUSED(UDI_STAT_NOT_SUPPORTED, modeset_as(&good, 7, 0, &pitch), "an unknown format");
	bad[0].hdisplay = (udi_ubit16_t)(good.hdisplay - 2);
	REFUSED(UDI_STAT_NOT_SUPPORTED, modeset_as(&bad[0], RGB565, 0, &pitch), "two pixels too few with 16 bits");
	pitch = good.hdisplay * 4u + 4;
	REFUSED(UDI_STAT_INVALID_STATE, modeset_as(&good, XRGB, 0, &pitch), "a pitch that is not a multiple of 8");
	pitch = good.hdisplay * 4u - 8;
	REFUSED(UDI_STAT_INVALID_STATE, modeset_as(&good, XRGB, 0, &pitch), "a pitch shorter than a line");
	pitch = good.hdisplay * 4u + 8192;
	REFUSED(UDI_STAT_INVALID_STATE, modeset_as(&good, XRGB, 0, &pitch), "a gap larger than its field");
	pitch = 0xfffffff8;
	REFUSED(UDI_STAT_INVALID_STATE, modeset_as(&good, XRGB, 0, &pitch), "a pitch that wraps around");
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
	unsigned long interrupts = qt_interrupts("fimd");
	uint64_t start, us;
	unsigned i;

	flip(0, 0);
	start = qt_now();
	for (i = 1; i <= 10; i++)
		flip(i % 2 ? m->w * m->h * 4 : 0, i);
	us = (qt_now() - start) / 1000;
	qt_check(us > 10 * FRAME - 1500 && us < 10 * FRAME + 1500, "ten flips take ten frames (%u us)", (unsigned)us);
	qt_check(qt_interrupts("fimd") == interrupts + 11, "and an interrupt each");
	qt_run(5 * FRAME);
	qt_check(qt_interrupts("fimd") == interrupts + 11, "there is none without a flip");

	/* The frames in between must not count as the one that shows the flip. */
	flip(0, 0);
	qt_run(3 * FRAME + 5000);
	start = qt_now();
	flip(m->w * m->h * 4, 0);
	us = (qt_now() - start) / 1000;
	qt_check(us > FRAME - 5000 - 1500 && us < FRAME - 5000 + 1500, "a flip 5 ms after a frame takes %u us", (unsigned)us);
	flip(0, 0);
	qt_run(FRAME);

	flip(0, 0);
}

/* Another interrupt of the same group, while a frame is pending but masked. */
static void shared_line(void)
{
	unsigned long interrupts;

	qt_run(2 * FRAME);
	qt_check(masked() && (reg(VIDINTCON1) & 2), "a masked frame is pending");
	qt_unclaimed();
	interrupts = qt_interrupts("fimd");
	qt_set_line("/machine/soc/ext-combiner", NULL, 11 * 8, true);
	qt_run(100);
	qt_set_line("/machine/soc/ext-combiner", NULL, 11 * 8, false);
	qt_run(100);
	qt_check(qt_unclaimed() && qt_interrupts("fimd") == interrupts, "the driver leaves another interrupt of the group alone");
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
	union qt_display_request r;
	unsigned long n;
	unsigned st;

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
	/* A flip clears the pending frame. If its interrupt was not served yet, it still counts. */
	qt_hold_interrupts(true);
	qt_run(2 * FRAME);
	n = e->vblanks;
	memset(&r, 0, sizeof r);
	qt_display_send(unit, 1, UDI_X_DISPLAY_FLIP_CB_NUM, &r, NULL, 0);
	qt_run(1000);
	qt_check(e->vblanks == n + 1 && !qt_display_done(unit, 1, &st), "a flip does not lose the frame before it");
	qt_hold_interrupts(false);
	qt_check(QT_WAIT(qt_display_done(unit, 1, &st), 40) && st == UDI_OK && e->gaps == 1, "nor does it end with that");
	/* They continue after the screen was off. */
	qt_check(ctrl(UDI_X_DISPLAY_CTRL_DPMS, 3) == UDI_OK, "display off");
	n = e->vblanks;
	qt_run(5 * FRAME);
	qt_check(e->vblanks == n, "no events while it is off");
	qt_check(ctrl(UDI_X_DISPLAY_CTRL_DPMS, 0) == UDI_OK && QT_WAIT(e->vblanks > n, 40), "they come back with it");
	qt_check(ctrl(UDI_X_DISPLAY_CTRL_VBLANK_OFF, 0) == UDI_OK && masked(), "events off");
	n = e->vblanks;
	qt_run(5 * FRAME);
	qt_check(e->vblanks == n && !e->other, "none any more");
	expect_registers(m, XRGB, 0, "after the events");
}

/*
 * An interrupt from before a flip that reaches the driver after it. The handler
 * runs outside the region, so its event can be late. What tells the driver is
 * the number of the wait in VIDINTCON0, which is made an older one here.
 */
static void late_interrupt(const struct mode *m)
{
	const struct qt_display_events *e = qt_display_events(unit);
	union qt_display_request r = { .flip = { .fb_offset = m->w * m->h * 4 } };
	uint32_t now;
	unsigned long n, interrupts;
	unsigned st, us;
	uint64_t start;

	qt_check(ctrl(UDI_X_DISPLAY_CTRL_VBLANK_ON, 0) == UDI_OK && flip(0, 0) == UDI_OK, "events on, and a frame begins");
	start = qt_now();
	n = e->vblanks;
	interrupts = qt_interrupts("fimd");
	qt_display_send(unit, 1, UDI_X_DISPLAY_FLIP_CB_NUM, &r, NULL, 0);
	qt_run(1000);
	now = reg(VIDINTCON0);
	qt_inject("fimd", 0, VIDINTCON0, (now & ~0x1cu) | ((now ^ 4) & 0x1c), 1);
	qt_run(FRAME);
	qt_check(!qt_injections_left() && e->vblanks == n + 1 && qt_interrupts("fimd") == interrupts + 1 &&
		 !qt_display_done(unit, 1, &st), "an interrupt from before the flip counts, but does not end it");
	qt_inject("fimd", 0, VIDINTCON0, 0, 0);		/* nothing may be left if none came */
	qt_check(QT_WAIT(qt_display_done(unit, 1, &st), 40) && st == UDI_OK, "the next one does");
	us = (unsigned)((qt_now() - start) / 1000);
	qt_check(us > 2 * FRAME - 1500 && us < 2 * FRAME + 1500 && e->vblanks == n + 2, "after two frames (%u us)", us);
	qt_check(flip(0, 0) == UDI_OK && ctrl(UDI_X_DISPLAY_CTRL_VBLANK_OFF, 0) == UDI_OK, "events off");
}

/* The hardware wants to finish its frame before it goes off. */
static void power(const struct mode *m)
{
	union qt_display_request r = { .ctrl = { .op = UDI_X_DISPLAY_CTRL_DPMS, .value = 3 } };
	unsigned st = 99;
	int i;

	qt_check(fill(m, XRGB, 70) == UDI_OK && flip(0, 0) == UDI_OK, "a picture");
	qt_display_send(unit, 1, UDI_X_DISPLAY_CTRL_CB_NUM, &r, NULL, 0);
	qt_run(5000);
	qt_check(reg(VIDCON0) == (m->vidcon0 & ~ENVID_F) && !(reg(WINCON(0)) & ENWIN) && !reg(SHADOWCON) &&
		 !qt_display_done(unit, 1, &st), "off: first to the end of the frame");
	qt_check(QT_WAIT(qt_display_done(unit, 1, &st), 20) && st == UDI_OK, "then all of it");
	expect_dark("display off");
	qt_check(!active() && flip(0, 0) == UDI_STAT_INVALID_STATE, "no flip while it is off");
	qt_check(ctrl(UDI_X_DISPLAY_CTRL_DPMS, 1) == UDI_OK, "off is off");
	qt_check(ctrl(UDI_X_DISPLAY_CTRL_DPMS, 0) == UDI_OK && active(), "display on");
	expect_registers(m, XRGB, 0, "display on");
	expect_screen(m, "display on");

	/* Suspended, the driver keeps requests until it resumes. */
	qt_check(qt_display_power(unit, 0) == UDI_OK, "suspend");
	expect_dark("suspended");
	for (i = 0; i < 3; i++)				/* it may forget everything */
		set_reg(VIDTCON(i), 0);
	set_reg(START(0), 0);
	set_reg(END(0), 0);
	set_reg(LINES(0), 0);
	set_reg(VIDOSDB(0), 0);
	set_reg(VIDOSD0C, 0);
	set_reg(WINCON(0), 0);
	set_reg(VIDCON1, 0);
	set_reg(VIDINTCON0, 0);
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

	/* The frame comes, its interrupt does not. */
	qt_hold_interrupts(true);
	start = qt_now();
	qt_check(flip(0, 0) == UDI_OK && qt_now() - start < 60000000, "a flip without its interrupt takes %u us",
		 (unsigned)((qt_now() - start) / 1000));
	qt_hold_interrupts(false);

	/* Neither comes. */
	stop_panel();
	start = qt_now();
	st = flip(page, 0);
	qt_check(st == UDI_STAT_HW_PROBLEM && qt_now() - start < 300000000, "a flip without a frame fails after %u ms",
		 (unsigned)((qt_now() - start) / 1000000));
	expect_registers(m, XRGB, 0, "after that");
	st = modeset(m, XRGB, 0);
	qt_check(st == UDI_STAT_HW_PROBLEM && !active(), "a modeset fails too (0x%x)", st);
	expect_dark("after the failed modeset");
	start_panel();
	qt_check(modeset(m, XRGB, 0) == UDI_OK && fill(m, XRGB, 80) == UDI_OK, "it works again when the controller does");
	expect_registers(m, XRGB, 0, "after the errors");
	expect_screen(m, "after the errors");

	/* The same while the driver resumes. */
	qt_check(modeset_off() == UDI_OK && qt_display_power(unit, 0) == UDI_OK && qt_display_power(unit, 1) == UDI_OK,
		 "suspend and resume a dark display");
	qt_check(modeset(m, XRGB, 0) == UDI_OK, "and light it");
	qt_check(qt_display_power(unit, 0) == UDI_OK, "suspend");
	stop_panel();
	st = qt_display_power(unit, 1);
	qt_check(st == UDI_STAT_HW_PROBLEM && !active(), "a resume without a frame fails (0x%x)", st);
	expect_dark("after the failed resume");
	qt_check(e->other == 1 && e->other_kind == UDI_X_DISPLAY_EV_HOTPLUG &&
		 e->other_flags == UDI_X_DISPLAY_EVF_STATE_LOST, "the client hears that its mode is lost");
	start_panel();
	qt_check(modeset(m, XRGB, 0) == UDI_OK, "a modeset helps");

	/* Again, with a client that has all events and hears of it when it returns one. */
	qt_check(ctrl(UDI_X_DISPLAY_CTRL_VBLANK_ON, 0) == UDI_OK, "events on");
	qt_display_hold(unit, 1);
	qt_run(4 * FRAME);
	qt_check(qt_display_power(unit, 0) == UDI_OK, "suspend");
	stop_panel();
	st = qt_display_power(unit, 1);
	qt_check(st == UDI_STAT_HW_PROBLEM && e->other == 1, "a failed resume without an event to tell it");
	qt_display_hold(unit, 0);
	qt_check(QT_WAIT(e->other == 2, 10) && e->other_flags == UDI_X_DISPLAY_EVF_STATE_LOST, "it is told later");
	start_panel();
	qt_check(modeset(m, XRGB, 0) == UDI_OK && ctrl(UDI_X_DISPLAY_CTRL_VBLANK_OFF, 0) == UDI_OK && e->other == 2,
		 "once, and a modeset helps");
}

/* Unbind with a flip that waits for its frame, more behind it, and events that
 * the client keeps. */
static void unbind(const struct mode *m)
{
	static union qt_display_request r[4];
	unsigned bound = qt_bound("exynosfimd"), k, st, ended = 0;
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
	qt_check(!qt_display_done(unit, 0, &st) && !masked(), "a flip waits for the frame");
	qt_unbind_start("exynosfimd");
	qt_run(2000);
	ended += qt_display_done(unit, 0, &st) && st == UDI_STAT_TERMINATED;
	qt_check(!qt_unbound() && ended == 1, "the driver waits for the client's events, not for the frame");
	start = qt_now();
	qt_display_hold(unit, 0);
	qt_check(QT_WAIT(qt_unbound(), 1000) && qt_bound("exynosfimd") == 0 && bound == 1, "the driver unbinds in %u ms",
		 (unsigned)((qt_now() - start) / 1000000));
	for (k = 1; k < 4; k++)
		ended += qt_display_done(unit, k, &st) && st == UDI_STAT_TERMINATED;
	qt_check(ended == 4, "the four flips end as terminated");
	expect_dark("unbound");
	qt_check(!qt_dma_in_use(), "no DMA memory is left");
}

/* The controller has the memory until it is certain to have stopped. */
static void unbind_without_frames(const struct mode *m)
{
	uint64_t start;

	qt_rescan();
	find_memory(m);
	stop_panel();
	qt_unbind_start("exynosfimd");
	qt_run(100000);
	qt_check(!qt_unbound() && (reg(VIDCON0) & ENVID) && qt_dma_in_use(), "without a frame it still has its memory");
	start = qt_now();
	qt_check(QT_WAIT(qt_unbound(), 1000) && !qt_dma_in_use() && qt_now() - start < 200000000, "it is stopped then, and unbinds");
	expect_dark("unbound without a frame");
	start_panel();
}

/* Nor does a client that leaves cut the last frame short. */
static void unbind_while_dark(const struct mode *m)
{
	union qt_display_request r = { .ctrl = { .op = UDI_X_DISPLAY_CTRL_DPMS, .value = 3 } };
	uint64_t start;
	unsigned st;

	qt_rescan();
	find_memory(m);
	qt_display_send(unit, 1, UDI_X_DISPLAY_CTRL_CB_NUM, &r, NULL, 0);
	qt_run(2000);
	qt_unbind_start("exynosfimd");
	qt_run(2000);
	qt_check(!qt_unbound() && reg(VIDCON0) == (m->vidcon0 & ~ENVID_F), "the client leaves while the last frame is shown");
	start = qt_now();
	qt_check(QT_WAIT(qt_unbound(), 1000) && qt_now() - start < 20000000 && qt_display_done(unit, 1, &st) && st == UDI_OK,
		 "the driver unbinds after it");
	expect_dark("unbound while it went off");
}

/* A picture of the firmware, in another window, and a colour in ours. */
#define SPLASH_W	320u
#define SPLASH_H	200u
#define SPLASH		(0x40000000u + (64 << 20))
static void splash(void)
{
	uint8_t *p = qt_ram(SPLASH, SPLASH_W * SPLASH_H * 4);
	unsigned x, y;

	for (y = 0; y < SPLASH_H; y++)
		for (x = 0; x < SPLASH_W; x++, p += 4)
			pixel(XRGB, 200, x, y, p, canvas[y][x]);
	set_reg(VIDCON1, 0xf0);
	set_reg(VIDTCON(2), (SPLASH_H - 1) << 11 | (SPLASH_W - 1));
	set_reg(VIDOSDA(3), 0);
	set_reg(VIDOSDB(3), (SPLASH_W - 1) << 11 | (SPLASH_H - 1));
	set_reg(START(3), SPLASH);
	set_reg(END(3), SPLASH + SPLASH_W * SPLASH_H * 4);
	set_reg(LINES(3), SPLASH_W * 4);
	set_reg(WINMAP(0), MAP | 0x123456);
	set_reg(WINCON(3), 0x802d);
	set_reg(SHADOWCON, 8);
	set_reg(VIDINTCON0, 0x19001);			/* and it left its interrupts on */
	set_reg(VIDCON0, 0xd7);
}

static bool splash_stays(void)
{
	return reg(VIDCON0) == 0xd7 && reg(VIDCON1) == 0xf0 && reg(WINCON(3)) == 0x802d && reg(SHADOWCON) == 8 &&
	       reg(START(3)) == SPLASH && reg(WINMAP(0)) == (MAP | 0x123456) && masked();
}

/* What the firmware shows is not the driver's until the first modeset. */
static void inherited(const struct mode *m)
{
	const struct mode shown = { .w = SPLASH_W, .h = SPLASH_H };

	splash();
	qt_rescan();
	qt_check(qt_bound("exynosfimd") == 1 && qt_display_bound(0) != NULL, "the driver binds again");
	qt_check(splash_stays(), "the firmware's picture stays, its interrupts do not");
	expect_screen(&shown, "firmware");
	qt_unbind("exynosfimd");
	qt_check(splash_stays(), "also when the driver leaves");
	expect_screen(&shown, "firmware");
	qt_rescan();
	polarity = 0x90;			/* the wiring, which only the firmware knew */
	find_memory(m);
	qt_check(fill(m, XRGB, 90) == UDI_OK, "a picture of ours");
	expect_registers(m, XRGB, 0, "taken over");
	expect_screen(m, "taken over");

	/* Something else at the address, or nothing. */
	qt_unbind("exynosfimd");
	qt_inject("fimd", 0, VIDINTCON0, 0xffffffff, 1);
	qt_rescan();
	qt_check(!qt_bound("exynosfimd"), "a controller that is not there is refused");
	qt_inject("fimd", 0, VIDINTCON0, 0, 1);
	qt_rescan();
	qt_check(!qt_bound("exynosfimd"), "one that does not keep what is written too");
	qt_rescan();
	qt_check(qt_bound("exynosfimd") == 1, "the right one is not");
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
	qt_unbind_start("exynosfimd");
	qt_run(1000);
	interrupts = qt_interrupts("fimd");
	qt_run(5 * FRAME);
	qt_check(!qt_unbound() && masked() && qt_interrupts("fimd") == interrupts,
		 "no interrupts for a client that leaves (%lu)", qt_interrupts("fimd") - interrupts);
	expect_registers(m, XRGB, 0, "the client leaves");
	expect_screen(m, "the client leaves");
	qt_display_hold(0, 0);
	qt_check(QT_WAIT(qt_unbound(), 1000), "then the driver unbinds");
	expect_dark("unbound again");
}

static void start_unbind(void) { qt_unbind_start("exynosfimd"); }

/* The client leaves while the driver resumes. That does not stop the resume. */
static void resume_and_unbind(const struct mode *m)
{
	unsigned st;

	qt_rescan();
	find_memory(m);
	qt_check(qt_display_power(0, 0) == UDI_OK, "suspend");
	qt_after(2000, start_unbind);		/* it waits for a frame then */
	st = qt_display_power(0, 1);
	qt_check(st == UDI_OK, "the resume ends well (0x%x)", st);
	qt_check(QT_WAIT(qt_unbound(), 1000), "then the driver unbinds");
	expect_dark("unbound after a resume");
}

/* ---- the cases -------------------------------------------------------------------------------------- */

static void run_smdkc210(void)
{
	const struct mode *const modes[] = { &by3_1024, &by4_800, &by5_800, &by6_640 };

	if (!described(modes, 4, true))
		return;
	start_panel();
	find_memory(&by3_1024);
	pages(&by6_640, RGB565, 10);
	pages(&by6_640, XRGB, 20);
	pages(&by5_800, XRGB, 25);
	pages(&by4_800, RGB565, 30);
	pages(&by3_1024, XRGB, 40);
	own_timing();
	refusals(&by3_1024);
	timing(&by3_1024);
	shared_line();
	queue(&by3_1024);
	vblanks(&by3_1024);
	late_interrupt(&by3_1024);
	power(&by3_1024);
	errors(&by3_1024);
	unbind(&by3_1024);
	unbind_without_frames(&by3_1024);
	unbind_while_dark(&by3_1024);
	inherited(&by3_1024);
	client_leaves(&by3_1024);
	resume_and_unbind(&by3_1024);
}

/* The pixel clock without a divider, and the frame interrupt's own line. */
static void run_nuri(void)
{
	const struct mode *const modes[] = { &direct_1024, &by2_800 };

	if (!described(modes, 2, true))
		return;
	start_panel();
	find_memory(&direct_1024);
	pages(&by2_800, RGB565, 10);
	pages(&direct_1024, RGB565, 20);
	pages(&direct_1024, XRGB, 30);
	timing(&direct_1024);
	queue(&direct_1024);
	unbind(&direct_1024);
}

/* The same machine in the other QEMU, with a clock for every mode. */
static void run_aarch64(void)
{
	const struct mode *const modes[] = { &by12_1024, &by16_1024, &by20_800, &by24_800, &by32_640 };

	if (!described(modes, 5, true))
		return;
	start_panel();
	find_memory(&by12_1024);
	pages(&by32_640, XRGB, 10);
	pages(&by24_800, RGB565, 20);
	pages(&by20_800, XRGB, 30);
	pages(&by16_1024, RGB565, 40);
	pages(&by12_1024, XRGB, 50);
	timing(&by12_1024);
	unbind(&by12_1024);
}

/* Without an interrupt the driver looks for the new frame itself. */
static void run_polled(void)
{
	const struct mode *const modes[] = { &direct_1024, &by2_800 };
	uint64_t start, us;
	unsigned i;

	if (!described(modes, 2, false))
		return;
	start_panel();
	find_memory(&direct_1024);
	pages(&by2_800, XRGB, 10);
	flip(0, 0);
	start = qt_now();
	for (i = 0; i < 10; i++)
		flip(0, i);
	us = (qt_now() - start) / 1000;
	qt_check(us > 9 * FRAME && us < 14 * FRAME && !qt_interrupts(NULL), "ten flips take %u us", (unsigned)us);
	qt_check(ctrl(UDI_X_DISPLAY_CTRL_VBLANK_ON, 0) == UDI_STAT_NOT_SUPPORTED, "there are no vertical blank events");
	qt_unbind("exynosfimd");
	expect_dark("unbound");
}

/* Descriptions that do not fit the driver, and a later FIMD, whose registers have
 * other places. */
static const struct qt_device no_clock = {
	.name = "no-clock", .compatible = { "samsung,exynos4210-fimd" },
	.regs = { { .base = FIMD, .size = 0x4114, .widths = 4 } }, SEPARATE,
};
static const struct qt_device slow_clock = {
	.name = "slow-clock", .compatible = { "samsung,exynos4210-fimd" },
	.regs = { { .base = FIMD, .size = 0x4114, .widths = 4 } }, SEPARATE, CLOCK(10000000),
};
static const struct qt_device few_registers = {
	.name = "few-registers", .compatible = { "samsung,exynos4210-fimd" },
	.regs = { { .base = FIMD, .size = 0x130, .widths = 4 } }, SEPARATE, CLOCK(65000000),
};
static const struct qt_device another_soc = {
	.name = "another-soc", .compatible = { "samsung,exynos5250-fimd" },
	.regs = { { .base = FIMD, .size = 0x4114, .widths = 4 } }, SEPARATE, CLOCK(65000000),
};

static void run_refused(void)
{
	qt_check(!qt_bound("exynosfimd") && !qt_display_bound(0), "the driver refuses all four");
	qt_check(!qt_interrupts(NULL) && !reg(VIDCON0) && !reg(VIDINTCON0), "without an interrupt or a change");
}

const struct qt_case qt_cases[] = {
	{ .name = "smdkc210", .board = &smdkc210, .devices = QT_DEVICES(&smdkc210_lcd), .run = run_smdkc210 },
	{ .name = "nuri", .board = &nuri, .devices = QT_DEVICES(&nuri_lcd), .run = run_nuri },
	{ .name = "nuri-aarch64", .board = &nuri_aarch64, .devices = QT_DEVICES(&fast_lcd), .run = run_aarch64 },
	{ .name = "polled", .board = &nuri, .devices = QT_DEVICES(&polled_lcd), .run = run_polled },
	{ .name = "fifo-only", .board = &nuri, .devices = QT_DEVICES(&fifo_only_lcd), .run = run_polled },
	{ .name = "refused", .board = &nuri,
	  .devices = QT_DEVICES(&no_clock, &slow_clock, &few_registers, &another_soc), .run = run_refused },
	{0}
};
