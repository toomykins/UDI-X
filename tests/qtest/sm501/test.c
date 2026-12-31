/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * udi_sm501 on QEMU's two variants of the chip: on the bus of an SH-4 and on
 * PCI. A canvas in this file says what the screen has to show, and QEMU's
 * screendump what it does show. The registers are compared with values worked
 * out by hand from the databook. On r2d the test adds the clocks and the delay
 * of a flip, which QEMU leaves out: see chip().
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "boards/g3beige.h"
#include "checks/usb.h"
#include "mk_serial.h"
#include "qt_display.h"

#define XRGB	UDI_X_DISPLAY_FMT_XRGB8888
#define RGB565	UDI_X_DISPLAY_FMT_RGB565
#define KIB	1024u
#define MIB	(1024u * KIB)

#define CRT	0			/* the connectors */
#define PANEL	1

#define SYSTEM	0x00
#define MISC	0x04
#define GPIO	0x0c
#define DRAM	0x10
#define GATE	0x38
#define CLOCK	0x3c
#define POWER	0x54
#define ID	0x60
#define I2C	0x10040			/* count, control, status, address, data */
#define I2C_STATUS (I2C + 2)
#define PANEL_CTL 0x80000
#define PANEL_FB 0x8000c
#define CRT_CTL	0x80200
#define CRT_FB	0x80204
#define FLIP	0x80000000u

#define FRAME	16667u			/* us, of chip() */
#define MAX_W	1280
#define MAX_H	1024

/* ---- the rest of the chip ------------------------------------------------------ */

/*
 * QEMU has fixed values for the clocks and shows a new picture at once. This
 * keeps the registers of the two power modes as the databook describes them,
 * watches the rules for a change, and lets a flip wait for the next frame. It
 * also notes in which order the panel gets its power.
 */
static struct {
	uint32_t gate[2], clock[2];
	unsigned mode, changes, wrong;
	uint64_t changed;
	uint64_t flips[2];		/* pending until then */
	uint32_t panel;			/* its power bits */
	unsigned steps;
	uint32_t step[16];
	uint64_t stepped;
} chip_state = { .gate = { 0x21807, 0x21807 }, .clock = { 0x2a1a0a09, 0x2a1a0a09 } };

static void chip(uint32_t offset, uint8_t *bytes, unsigned width, bool write)
{
	uint32_t v = 0, was, now;
	unsigned i, n;

	if (width != 4)
		return;
	for (i = 0; i < 4; i++)
		v |= (uint32_t)bytes[i] << 8 * i;
	if (write) {
		if (offset >= 0x40 && offset < 0x50) {
			i = (offset - 0x40) / 8;
			chip_state.wrong += i == chip_state.mode;	/* it is in use */
			*(offset & 4 ? &chip_state.clock[i] : &chip_state.gate[i]) = v;
		} else if (offset == POWER) {
			was = chip_state.clock[chip_state.mode];
			now = chip_state.clock[v & 1];
			for (i = n = 0; i < 4; i++)
				n += (was >> 8 * i & 0xff) != (now >> 8 * i & 0xff);
			/* one clock at a time, its source or its divider */
			chip_state.wrong += n > 1 || v > 1;
			chip_state.wrong += ((was ^ now) & 0x20000000) && ((was ^ now) & 0x1f000000);
			chip_state.wrong += ((was ^ now) & 0x00100000) && ((was ^ now) & 0x000f0000);
			chip_state.wrong += chip_state.changes && qt_now() - chip_state.changed < 16000000;
			chip_state.changed = qt_now();
			chip_state.changes++;
			if (!qt_fault("stuck-clock"))
				chip_state.mode = v & 1;
		} else if ((offset == CRT_FB || offset == PANEL_FB) && (v & FLIP))
			chip_state.flips[offset == PANEL_FB] = (qt_now() / (FRAME * 1000) + 1) * (FRAME * 1000);
		else if (offset == PANEL_CTL && (v & 0x0f000000) != chip_state.panel) {
			if (chip_state.steps < 16)
				chip_state.step[chip_state.steps++] = v & 0x0f000000;
			chip_state.wrong += qt_now() - chip_state.stepped < 10000000 && chip_state.stepped;
			chip_state.stepped = qt_now();
			chip_state.panel = v & 0x0f000000;
		}
		return;
	}
	if (offset == GATE)
		v = chip_state.gate[chip_state.mode];
	else if (offset == CLOCK)
		v = chip_state.clock[chip_state.mode];
	else if (offset == POWER)
		v = chip_state.mode;
	else if (offset == SYSTEM)
		v |= (qt_now() < chip_state.flips[CRT] ? 1u << 17 : 0) |
		     (qt_now() < chip_state.flips[PANEL] ? 1u << 23 : 0);
	else
		return;
	for (i = 0; i < 4; i++)
		bytes[i] = (uint8_t)(v >> 8 * i);
}

/* ---- the boards ---------------------------------------------------------------- */

#define R2D_MEMORY	0x10000000
#define R2D_REGS	0x13e00000
#define SM501_REGS	{ .base = R2D_REGS, .size = 0x200000, .widths = 5, .extra = chip }

static const struct qt_board r2d = { .name = "r2d", .qemu = "sh4", .machine = "r2d" };
static const struct qt_board r2d_eb = { .name = "r2d", .qemu = "sh4eb", .machine = "r2d" };
static const struct qt_device r2d_display = {
	.name = "display", .compatible = { "smi,sm501" },
	.regs = { { .base = R2D_MEMORY, .size = 8 * MIB }, SM501_REGS },
};
static const struct qt_device r2d_panel = {
	.name = "display", .compatible = { "smi,sm501" },
	.regs = { { .base = R2D_MEMORY, .size = 8 * MIB }, SM501_REGS },
	.attrs = { QT_U32("panel_width", 640), QT_U32("panel_height", 480) },
};

/* The chip's USB host and first serial port. The USB host reaches only the
 * chip's memory, of which udi_sm501 leaves it the last 256 KiB. The test lays
 * memory that it shares with QEMU over them. */
#define USB_MEMORY	(R2D_MEMORY + 8 * MIB - 256 * KIB)
static const struct qt_board r2d_companions = {
	.name = "r2d", .qemu = "sh4", .machine = "r2d",
	.ram_base = USB_MEMORY, .ram_size = 256 * KIB, .private_ram = true,
	.dma_base = USB_MEMORY, .dma_size = 256 * KIB, .dma_offset = -(int64_t)R2D_MEMORY,
	.intercept = { .path = "/machine/unattached/device[5]", .output = "sysbus-irq" },
};
static const struct qt_device r2d_ohci = {
	.name = "ohci", .compatible = { "generic-ohci" },
	.regs = { { .base = R2D_REGS + 0x40000, .size = 0x100, .widths = 4 } }, .irqs = { QT_LINE(0) },
};
/* QEMU does not connect the interrupt of this port. */
static const struct qt_device r2d_uart = {
	.name = "uart", .compatible = { "ns16550a" }, .regs = { { .base = R2D_REGS + 0x30000, .size = 0x20 } },
	.attrs = { QT_U32("plat_reg_shift", 2), QT_U32("plat_clock_frequency", 1843200) },
};

/* The PowerPC 460EX. The board has the chip in slot 6. Firmware opens the
 * window to the PCI bus. */
#define PCIX_REGS	0xc0ec80000
static void sam460ex_setup(void)
{
	static const struct { unsigned offset; uint32_t value; } window[] = {
		{ 0x70, 0 }, { 0x68, 0x80000000 }, { 0x6c, 0xc }, { 0x74, 0x80000000 }, { 0x78, 0 },
		{ 0x70, 0xc0000001 }			/* 1 GiB, and on */
	};
	unsigned i;

	for (i = 0; i < sizeof window / sizeof *window; i++)
		qt_write(PCIX_REGS + window[i].offset, 4, QT_LITTLE, window[i].value);
}
static const struct qt_pci_host sam460ex_pci = {
	.name = "pcix", .read = qt_pair_read, .write = qt_pair_write, .config = 0xc0ec00000, .data = 0xc0ec00004,
	.mem = { .cpu = 0xc80000000, .bus = 0x80000000, .size = 0x40000000 },
};
static const struct qt_board sam460ex = {
	.name = "sam460ex", .qemu = "ppc", .machine = "sam460ex", .pci = &sam460ex_pci, .setup = sam460ex_setup,
};

/* ---- registers ----------------------------------------------------------------- */

static uint64_t regs_at;		/* the registers, for the CPU */
static unsigned conn;			/* the connector under test */

static uint32_t reg(uint32_t offset) { return (uint32_t)qt_read(regs_at + offset, 4, QT_LITTLE); }
static void set_reg(uint32_t offset, uint32_t v) { qt_write(regs_at + offset, 4, QT_LITTLE, v); }
static bool on_pci(void) { return qt_case->board->pci != NULL; }

/* Where the registers are, and on PCI the name of the function. */
static char device[32] = "display";
static bool find_chip(void)
{
	const struct qt_pci_host *pci = qt_case->board->pci;
	unsigned slot;

	regs_at = R2D_REGS;
	if (!on_pci())
		return true;
	for (slot = 0; slot < 32; slot++)
		if (qt_pci_read(slot << 3, 0, 4) == 0x0501126f) {
			regs_at = (qt_pci_read(slot << 3, 0x14, 4) & ~0xfu) - pci->mem.bus + pci->mem.cpu;
			snprintf(device, sizeof device, "00:%02x.0", slot);
			return true;
		}
	return false;
}

struct mode {
	unsigned w, h, clock;		/* kHz, as the chip makes it */
	uint32_t timing[4];
	uint32_t sync;			/* the polarities */
	uint8_t field;			/* of the CRT's clock, and select PLL2 */
};
static const struct mode m640 = {
	640, 480, 24000, { 0x031f027f, 0x0060028f, 0x020c01df, 0x000201e9 }, 0x3000, 0x09	/* 288 / 3 / 2 / 2 */
};
static const struct mode m800 = {
	800, 600, 42000, { 0x041f031f, 0x00800347, 0x02730257, 0x00040258 }, 0, 0x12		/* 336 / 4 / 2 */
};
static const struct mode m1024 = {
	1024, 768, 72000, { 0x053f03ff, 0x00880417, 0x032502ff, 0x00060302 }, 0x3000, 0x01	/* 288 / 2 / 2 */
};

/* A timing that is in no list, for most checks: a small picture takes less time. */
static const struct mode small = {
	320, 240, 12000, { 0x01f3013f, 0x0040014f, 0x018f00ef, 0x000200f9 }, 0, 0x0a	/* 288 / 3 / 4 / 2 */
};
static const udi_x_display_mode_t small_mode = {
	.clock_khz = 12500, .hdisplay = 320, .hsync_start = 336, .hsync_end = 400, .htotal = 500,
	.vdisplay = 240, .vsync_start = 250, .vsync_end = 252, .vtotal = 400
};

static unsigned bytes(unsigned format) { return format == XRGB ? 4 : 2; }

static bool timing_is(uint32_t at, const uint32_t *t)
{
	return reg(at) == t[0] && reg(at + 4) == t[1] && reg(at + 8) == t[2] && reg(at + 12) == t[3];
}

static void expect_registers(const struct mode *m, unsigned format, uint32_t offset, const char *what)
{
	const uint32_t ctl = conn == CRT ? CRT_CTL : PANEL_CTL, fb = conn == CRT ? CRT_FB : PANEL_FB;
	const uint32_t t = conn == CRT ? 0x8020c : 0x80024;
	const uint32_t line = m->w * bytes(format);
	/* FIFO, syncs, timing, plane and format, and the CRT's own data or the panel's power */
	const uint32_t want = 0x10104 | m->sync | (format == XRGB ? 2 : 1) | (conn == CRT ? 0x200 : 0x0f000000);
	bool ok = timing_is(t, m->timing) && reg(fb + 4) == (line << 16 | line) && reg(ctl) == want &&
		  (reg(fb) & ~FLIP) == offset;

	if (conn == CRT)
		ok = ok && !(reg(SYSTEM) & 0xc0000004) && !(reg(MISC) & 0x1000);
	else
		ok = ok && !(reg(SYSTEM) & 1) && reg(0x80014) == m->w << 16 && reg(0x80018) == m->h << 16 &&
		     reg(0x8001c) == 0 && reg(0x80020) == ((m->h - 1) << 16 | (m->w - 1)) && !(reg(0x80040) & 4);
	qt_check(ok, "%s: the registers for %ux%u with %u bits at 0x%x", what, m->w, m->h, 8 * bytes(format), offset);
	if (!ok)
		qt_log("timing %08x %08x %08x %08x, line %08x, control %08x not %08x, address %08x, system %08x, misc %08x",
		       reg(t), reg(t + 4), reg(t + 8), reg(t + 12), reg(fb + 4), reg(ctl), want, reg(fb), reg(SYSTEM),
		       reg(MISC));
	if (!on_pci()) {
		uint32_t c = chip_state.clock[chip_state.mode], g = chip_state.gate[chip_state.mode];

		/* the panel's PLL2 is selected by the bit above the divider's five */
		c = conn == CRT ? c >> 16 & 0x1f : c >> 24 & 0x7f;
		qt_check(c == m->field && (g & 0x44) == 0x44 && !chip_state.wrong,
			 "%s: the clock is %u kHz (0x%02x, gates 0x%x, %u wrong)", what, m->clock, c, g, chip_state.wrong);
	}
}

/* Eight bits a pixel, all black. The syncs are gone as DPMS says. */
static void expect_dark(unsigned level, bool off, const char *what)
{
	uint32_t ctl = reg(conn == CRT ? CRT_CTL : PANEL_CTL), entry = conn == CRT ? 0x80c00 : 0x80400;
	bool ok = (ctl & 7) == 4;
	unsigned i;

	for (i = 0; i < 256; i++)
		ok = ok && reg(entry + 4 * i) == 0;
	if (conn == CRT)
		ok = ok && (ctl & 0x400) && !(ctl & 0x100) == off && reg(SYSTEM) >> 30 == level &&
		     !(reg(MISC) & 0x1000) == (level != 3);
	else
		ok = ok && !(ctl & 0x0f000100);
	qt_check(ok, "%s: the picture is off (control %08x, system %08x, misc %08x)", what, ctl, reg(SYSTEM), reg(MISC));
}

/* ---- requests ---------------------------------------------------------------------- */

static udi_x_display_mode_t offered[2][32];
static unsigned n_offered[2];

static unsigned call(unsigned kind, union qt_display_request *r)
{
	return qt_display_call(0, kind, r, NULL, 0);
}

static unsigned modeset_as(const udi_x_display_mode_t *m, unsigned format, uint32_t offset, uint32_t *pitch)
{
	union qt_display_request r = { .modeset = { .mode = *m, .fb_offset = offset, .pitch = *pitch,
		.width = m->hdisplay, .height = m->vdisplay, .format = (udi_ubit8_t)format, .pipe = 9,
		.connector = (udi_ubit8_t)conn } };
	unsigned st = call(UDI_X_DISPLAY_MODESET_CB_NUM, &r);

	*pitch = r.modeset.pitch;
	if (st == UDI_OK && r.modeset.pipe != conn)
		qt_check(false, "the pipe is %u", r.modeset.pipe);
	return st;
}

static const udi_x_display_mode_t *find_mode(const struct mode *m)
{
	unsigned i;

	if (m == &small)
		return &small_mode;
	for (i = 0; i < n_offered[conn]; i++)
		if (offered[conn][i].hdisplay == m->w && offered[conn][i].vdisplay == m->h &&
		    offered[conn][i].htotal == (m->timing[0] >> 16) + 1)
			return &offered[conn][i];
	qt_fatal("%ux%u is not offered", m->w, m->h);
}

static unsigned modeset(const struct mode *m, unsigned format, uint32_t offset)
{
	uint32_t pitch = 0;
	unsigned st = modeset_as(find_mode(m), format, offset, &pitch);

	if (st == UDI_OK && pitch != m->w * bytes(format))
		qt_check(false, "%u bytes a line", pitch);
	return st;
}

static unsigned modeset_off(void)
{
	union qt_display_request r = { .modeset = { .flags = UDI_X_DISPLAY_MODESET_OFF, .connector = (udi_ubit8_t)conn } };

	return call(UDI_X_DISPLAY_MODESET_CB_NUM, &r);
}

static unsigned flip(uint32_t offset, uint32_t stamp)
{
	union qt_display_request r = { .flip = { .connector = (udi_ubit8_t)conn, .fb_offset = offset, .stamp = stamp } };
	unsigned st = call(UDI_X_DISPLAY_FLIP_CB_NUM, &r);

	if (st == UDI_OK && r.flip.stamp != stamp)
		qt_check(false, "the flip's stamp comes back");
	if (qt_fault("stuck-page"))
		set_reg(conn == CRT ? CRT_FB : PANEL_FB, 0);
	return st;
}

static unsigned ctrl(unsigned op, uint32_t value)
{
	union qt_display_request r = { .ctrl = { .op = (udi_ubit8_t)op, .value = value, .connector = (udi_ubit8_t)conn } };

	return call(UDI_X_DISPLAY_CTRL_CB_NUM, &r);
}

static union qt_display_request connector(void)
{
	union qt_display_request r = { .conn = { .connector = (udi_ubit8_t)conn } };
	unsigned st = call(UDI_X_DISPLAY_CONN_CB_NUM, &r);

	if (st != UDI_OK)
		qt_check(false, "the connector answers (0x%x)", st);
	return r;
}

static bool active(void) { return connector().conn.flags & UDI_X_DISPLAY_CONN_ACTIVE; }

/* ---- pictures --------------------------------------------------------------------------- */

typedef uint8_t canvas_t[MAX_H][MAX_W][3];
static canvas_t canvas[2];		/* one for each connector */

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

/* Up to four rectangles, each with a seed of its own, for a flush. */
static uint8_t *draw(const struct rect *r, unsigned n, unsigned format, unsigned seed, union qt_display_request *q,
		     size_t *size)
{
	uint8_t *pixels, *p;
	unsigned i, x, y;

	memset(q, 0, sizeof *q);
	q->flush.connector = (udi_ubit8_t)conn;
	q->flush.n_rects = (udi_ubit8_t)n;
	for (*size = i = 0; i < n; i++)
		*size += (size_t)r[i].w * r[i].h * bytes(format);
	p = pixels = malloc(*size);
	for (i = 0; i < n; i++) {
		q->flush.rect[i] = (udi_x_display_rect_t){ (udi_ubit16_t)r[i].x, (udi_ubit16_t)r[i].y,
							   (udi_ubit16_t)r[i].w, (udi_ubit16_t)r[i].h };
		for (y = 0; y < r[i].h; y++)
			for (x = 0; x < r[i].w; x++, p += bytes(format))
				pixel(format, seed + i, x, y, p, canvas[conn][r[i].y + y][r[i].x + x]);
	}
	if (qt_fault("changed-flush"))
		pixels[*size / 2 & ~3u] ^= 0x10;
	return pixels;
}

static unsigned flush(const struct rect *r, unsigned n, unsigned format, unsigned seed)
{
	union qt_display_request q;
	size_t size;
	uint8_t *pixels = draw(r, n, format, seed, &q, &size);
	unsigned st = qt_display_call(0, UDI_X_DISPLAY_FLUSH_CB_NUM, &q, pixels, size);

	free(pixels);
	return st;
}

static unsigned fill(const struct mode *m, unsigned format, unsigned seed)
{
	return flush(&(struct rect){ 0, 0, m->w, m->h }, 1, format, seed);
}

/* The screen has this picture, or is black. */
static void expect_picture(const struct mode *m, uint8_t (*want)[MAX_W][3], const char *what)
{
	static uint8_t shown[MAX_H * MAX_W * 3];
	static const uint8_t black[3];
	char header[32], got[32] = "";
	unsigned x, y, wrong = 0, bad_x = 0, bad_y = 0;
	int n = snprintf(header, sizeof header, "P6\n%u %u\n255\n", m->w, m->h);

	qt_qmp("{\"execute\": \"screendump\", \"arguments\": {\"filename\": \"%s\"}}", qt_path("screen.ppm"));
	qt_load("screen.ppm", 0, got, (size_t)n);
	if (strcmp(got, header)) {
		qt_check(false, "%s: the screen is not %ux%u", what, m->w, m->h);
		return;
	}
	qt_load("screen.ppm", (uint64_t)n, shown, (size_t)m->w * m->h * 3);
	for (y = 0; y < m->h; y++)
		for (x = 0; x < m->w; x++)
			if (memcmp(shown + (y * m->w + x) * 3, want ? want[y][x] : black, 3) && !wrong++) {
				bad_x = x;
				bad_y = y;
			}
	qt_check(!wrong, "%s: %u of %u pixels are wrong", what, wrong, m->w * m->h);
	if (wrong)
		qt_log("the first at %u,%u", bad_x, bad_y);
}

static void expect_screen(const struct mode *m, const char *what) { expect_picture(m, canvas[conn], what); }
static void expect_black(const struct mode *m, const char *what) { expect_picture(m, NULL, what); }

/* ---- the monitor ------------------------------------------------------------------------ */

/* Read the EDID from the monitor without the driver. */
static void read_edid(uint8_t *edid)
{
	unsigned at, i;

	set_reg(GPIO, reg(GPIO) | 0xc000);
	for (at = 0; at < 128; at += 16) {
		qt_write(regs_at + I2C + 3, 1, QT_LITTLE, 0xa0);
		qt_write(regs_at + I2C, 1, QT_LITTLE, 0);
		qt_write(regs_at + I2C + 4, 1, QT_LITTLE, at);
		qt_write(regs_at + I2C + 1, 1, QT_LITTLE, 5);
		qt_write(regs_at + I2C + 1, 1, QT_LITTLE, 1);
		qt_write(regs_at + I2C + 3, 1, QT_LITTLE, 0xa1);
		qt_write(regs_at + I2C, 1, QT_LITTLE, 15);
		qt_write(regs_at + I2C + 1, 1, QT_LITTLE, 5);
		for (i = 0; i < 16; i++)
			edid[at + i] = (uint8_t)qt_read(regs_at + I2C + 4 + i, 1, QT_LITTLE);
		qt_write(regs_at + I2C + 1, 1, QT_LITTLE, 1);
	}
}

static void list_modes(void)
{
	union qt_display_request r;
	unsigned st, total = 0;

	n_offered[conn] = 0;
	do {
		memset(&r, 0, sizeof r);
		r.modes.connector = (udi_ubit8_t)conn;
		r.modes.start = (udi_ubit16_t)n_offered[conn];
		st = call(UDI_X_DISPLAY_MODES_CB_NUM, &r);
		if (st != UDI_OK || (total && r.modes.total != total) || n_offered[conn] + r.modes.count > 32)
			qt_fatal("the mode list ends with 0x%x", st);
		total = r.modes.total;
		memcpy(offered[conn] + n_offered[conn], r.modes.mode, r.modes.count * sizeof r.modes.mode[0]);
		n_offered[conn] += r.modes.count;
	} while (r.modes.count && n_offered[conn] < total);
	qt_check(n_offered[conn] == total && connector().conn.n_modes == total, "%u modes", total);
	memset(&r, 0, sizeof r);
	r.modes.connector = (udi_ubit8_t)conn;
	r.modes.start = (udi_ubit16_t)total;
	st = call(UDI_X_DISPLAY_MODES_CB_NUM, &r);
	qt_check(st == UDI_OK && r.modes.total == total && r.modes.count == 0, "and none after them");
}

/* What the driver says about itself and the monitor. want_w and want_h are the
 * monitor's preferred mode. */
static bool described(uint32_t memory, unsigned connectors, unsigned want_w, unsigned want_h)
{
	/* 288 or 336 MHz, by 1 or 3, by a power of two, and by two */
	static const unsigned clocks[] = { 168000, 144000, 84000, 72000, 56000, 48000, 42000, 36000, 28000, 24000,
					   21000, 18000 };
	const udi_x_display_bind_cb_t *b = qt_display_bound(0);
	const udi_x_display_mode_t *m;
	const unsigned char *got;
	uint8_t edid[128];
	size_t size;
	unsigned i, k, bad = 0, preferred = 0;

	if (!qt_check(find_chip() && b && qt_bound("udi_sm501") == 1,
		      "the driver and its client are bound"))
		return false;
	qt_check(b->caps == (UDI_X_DISPLAY_CAP_FB_MAPPABLE | UDI_X_DISPLAY_CAP_FLUSH_DATA | UDI_X_DISPLAY_CAP_FLIP) &&
		 b->formats == (1u << XRGB | 1u << RGB565) && b->fb_regset == 0 && b->fb_offset == 0 &&
		 b->n_connectors == connectors && b->n_pipes == connectors && b->max_req == 8 && b->pitch_align == 16,
		 "caps 0x%x, formats 0x%x, %u connectors", (unsigned)b->caps, (unsigned)b->formats, b->n_connectors);
	qt_check(b->fb_size == memory, "%u KiB for pictures", (unsigned)b->fb_size / KIB);

	conn = CRT;
	read_edid(edid);
	if (qt_fault("changed-edid"))
		qt_inject(device, 1, I2C + 4 + 9, edid[9] ^ 1u, ~0u);
	i = connector().conn.status;
	got = qt_display_edid(0, &size);
	qt_check(i == UDI_X_DISPLAY_CONNECTED && size == 128 && !memcmp(got, edid, 128) && !memcmp(edid, "\0\377\377\377", 4),
		 "a monitor with an EDID of %u bytes, as the test reads it", (unsigned)size);
	qt_check(connector().conn.width_mm / 10 == edid[21] && connector().conn.height_mm / 10 == edid[22],
		 "its size is %ux%u mm", connector().conn.width_mm, connector().conn.height_mm);
	list_modes();
	for (i = 0; i < n_offered[CRT]; i++) {
		m = &offered[CRT][i];
		for (k = 0; k < sizeof clocks / sizeof *clocks && clocks[k] != m->clock_khz; k++)
			;
		bad += k == sizeof clocks / sizeof *clocks || (uint32_t)m->hdisplay * m->vdisplay * 2 > memory ||
		       m->vrefresh_mhz / 1000 != m->clock_khz * 1000 / m->htotal / m->vtotal;
		preferred += m->flags & UDI_X_DISPLAY_MODE_PREFERRED ? 1 : 0;
		qt_log("%ux%u, %u kHz, %u mHz, flags 0x%x", m->hdisplay, m->vdisplay, (unsigned)m->clock_khz,
		       (unsigned)m->vrefresh_mhz, m->flags);
	}
	qt_check(!bad && preferred == 1 && (offered[CRT][0].flags & UDI_X_DISPLAY_MODE_PREFERRED) &&
		 offered[CRT][0].hdisplay == want_w && offered[CRT][0].vdisplay == want_h,
		 "the clocks are ones that the chip has, and %ux%u is preferred", offered[CRT][0].hdisplay,
		 offered[CRT][0].vdisplay);
	return true;
}

/* ---- checks ----------------------------------------------------------------------------------- */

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

/* No refused request may change a register or the screen. */
static void refusals(const struct mode *m)
{
	const udi_x_display_mode_t good = *find_mode(m);
	const uint32_t size = m->w * m->h * 4, end = (uint32_t)qt_display_bound(0)->fb_size;
	const unsigned other = qt_display_bound(0)->n_connectors;
	static const uint32_t black[16 * 16];
	union qt_display_request r;
	udi_x_display_mode_t bad[13];
	uint32_t pitch;
	unsigned i, st;

#define REFUSED(status, call, what) \
	do { st = (call); qt_check(st == (status), "%s is refused (0x%x)", what, st); } while (0)
	for (i = 0; i < 13; i++)
		bad[i] = good;
	bad[0].hdisplay -= 4;				/* a line is not a multiple of 16 bytes */
	bad[1].clock_khz = 100000;			/* between 84 and 144 MHz */
	bad[2].clock_khz = 0;
	bad[3].hsync_end = bad[3].hsync_start;
	bad[4].hsync_end = (udi_ubit16_t)(bad[4].hsync_start + 256);	/* more than the field holds */
	bad[4].htotal = (udi_ubit16_t)(bad[4].hsync_end + 100);
	bad[5].vsync_end = (udi_ubit16_t)(bad[5].vsync_start + 64);
	bad[5].vtotal = (udi_ubit16_t)(bad[5].vsync_end + 10);
	bad[6].flags |= UDI_X_DISPLAY_MODE_INTERLACE;
	bad[7].hdisplay = 1600;				/* wider than the chip can */
	bad[7].hsync_start = 1616;
	bad[7].hsync_end = 1700;
	bad[7].htotal = 1800;
	bad[8].vtotal = bad[8].vsync_start;		/* ends before its sync */
	bad[9].hsync_start = (udi_ubit16_t)(bad[9].hdisplay - 1);
	bad[10].hdisplay = 0;
	bad[11].vtotal = 2049;
	bad[12].flags |= UDI_X_DISPLAY_MODE_DBLSCAN;
	for (i = 0; i < 13; i++) {
		pitch = 0;
		REFUSED(UDI_STAT_NOT_SUPPORTED, modeset_as(&bad[i], XRGB, 0, &pitch), "an impossible mode");
	}
	pitch = 0;
	REFUSED(UDI_STAT_NOT_SUPPORTED, modeset_as(&good, 7, 0, &pitch), "an unknown format");
	pitch = good.hdisplay * 4u + 32;
	REFUSED(UDI_STAT_INVALID_STATE, modeset_as(&good, XRGB, 0, &pitch), "a gap between the lines");
	pitch = 0;
	REFUSED(UDI_STAT_INVALID_STATE, modeset_as(&good, XRGB, 8, &pitch), "a misaligned picture");
	REFUSED(UDI_STAT_INVALID_STATE, modeset_as(&good, XRGB, end - size + 16, &pitch), "one that ends outside the memory");
	REFUSED(UDI_STAT_INVALID_STATE, modeset_as(&good, XRGB, 0xfffffff0, &pitch), "one that wraps around");
	REFUSED(UDI_STAT_INVALID_STATE, flip(end - size + 16, 0), "a flip to the end of the memory");
	REFUSED(UDI_STAT_INVALID_STATE, flip(0xfffffff0, 0), "a flip that wraps around");
	REFUSED(UDI_STAT_INVALID_STATE, flip(8, 0), "a misaligned flip");

#define FLUSH(what, connector_, n, ...) do { \
	memset(&r, 0, sizeof r); \
	r.flush.connector = (udi_ubit8_t)(connector_); \
	r.flush.n_rects = n; \
	r.flush.rect[0] = (udi_x_display_rect_t){ __VA_ARGS__ }; \
	REFUSED(UDI_STAT_NOT_UNDERSTOOD, qt_display_call(0, UDI_X_DISPLAY_FLUSH_CB_NUM, &r, black, sizeof black), what); \
	} while (0)
	FLUSH("a flush over the right edge", conn, 1, (udi_ubit16_t)(m->w - 15), 0, 16, 16);
	FLUSH("a flush over the lower edge", conn, 1, 0, (udi_ubit16_t)(m->h - 15), 16, 16);
	FLUSH("a flush far outside", conn, 1, 0xffff, 0xffff, 16, 16);
	FLUSH("a flush of no width", conn, 1, 0, 0, 0, 16);
	FLUSH("a flush with too few pixels", conn, 1, 0, 0, 17, 16);
	FLUSH("a flush of no rectangle", conn, 0, 0, 0, 16, 16);
	FLUSH("a flush of five rectangles", conn, 5, 0, 0, 16, 16);
	FLUSH("a flush to another connector", other, 1, 0, 0, 16, 16);
	memset(&r, 0, sizeof r);
	r.flip.connector = (udi_ubit8_t)other;
	REFUSED(UDI_STAT_NOT_UNDERSTOOD, call(UDI_X_DISPLAY_FLIP_CB_NUM, &r), "a flip of another connector");
	memset(&r, 0, sizeof r);
	r.modes.connector = (udi_ubit8_t)other;
	REFUSED(UDI_STAT_NOT_UNDERSTOOD, call(UDI_X_DISPLAY_MODES_CB_NUM, &r), "another connector's mode list");
	memset(&r, 0, sizeof r);
	r.conn.connector = (udi_ubit8_t)other;
	REFUSED(UDI_STAT_NOT_UNDERSTOOD, call(UDI_X_DISPLAY_CONN_CB_NUM, &r), "another connector");
	memset(&r, 0, sizeof r);
	r.flip.flags = 0x80;
	REFUSED(UDI_STAT_NOT_UNDERSTOOD, call(UDI_X_DISPLAY_FLIP_CB_NUM, &r), "an unknown kind of flip");
	/* Switching off what is not there must leave the screen on. */
	for (i = 0; i < 2; i++) {
		memset(&r, 0, sizeof r);
		r.modeset.connector = (udi_ubit8_t)(i ? conn : other);
		r.modeset.flags = UDI_X_DISPLAY_MODESET_OFF | (i ? 0x80 : 0);
		REFUSED(UDI_STAT_NOT_UNDERSTOOD, call(UDI_X_DISPLAY_MODESET_CB_NUM, &r),
			i ? "an unknown kind of modeset" : "a modeset of another connector");
	}
	memset(&r, 0, sizeof r);
	r.ctrl.connector = (udi_ubit8_t)other;
	r.ctrl.op = UDI_X_DISPLAY_CTRL_DPMS;
	r.ctrl.value = 3;
	REFUSED(UDI_STAT_NOT_UNDERSTOOD, call(UDI_X_DISPLAY_CTRL_CB_NUM, &r), "to switch off another connector");
	REFUSED(UDI_STAT_NOT_SUPPORTED, ctrl(UDI_X_DISPLAY_CTRL_SET_BACKLIGHT, 1), "a backlight");
	REFUSED(UDI_STAT_NOT_SUPPORTED, ctrl(UDI_X_DISPLAY_CTRL_VBLANK_ON, 0), "vertical blank events");
	REFUSED(UDI_STAT_NOT_SUPPORTED, ctrl(99, 0), "an unknown control");
	REFUSED(UDI_STAT_NOT_UNDERSTOOD, ctrl(UDI_X_DISPLAY_CTRL_DPMS, 4), "an unknown power state");
	memset(&r, 0, sizeof r);
	r.flush.n_rects = 1;
	r.flush.connector = (udi_ubit8_t)conn;
	r.flush.rect[0] = (udi_x_display_rect_t){ 0, 0, 16, 16 };
	qt_check(call(UDI_X_DISPLAY_FLUSH_CB_NUM, &r) == UDI_OK, "a flush without pixels says that the client drew");

	expect_registers(m, XRGB, 0, "after the refusals");
	expect_screen(m, "after the refusals");
}

/* More requests than the driver takes, answered in their order. */
static void queue(const struct mode *m)
{
	static union qt_display_request r[QT_DISPLAY_REQUESTS];
	unsigned k, st, good = 0, busy = 0, sent = 0;
	uint32_t page = m->w * m->h * 4;
	uint64_t start = qt_now();

	/* Without chip() the first flip has to wait once, or each is done at once. */
	if (on_pci())
		qt_inject(device, 1, SYSTEM, reg(SYSTEM) | 1u << 17, 1);
	for (k = 0; k < QT_DISPLAY_REQUESTS; k++) {
		memset(&r[k], 0, sizeof r[k]);
		r[k].flip.connector = (udi_ubit8_t)conn;
		r[k].flip.fb_offset = k % 2 ? 0 : page;
		sent += (unsigned)qt_display_send(0, k, UDI_X_DISPLAY_FLIP_CB_NUM, &r[k], NULL, 0);
	}
	for (k = 0; k < QT_DISPLAY_REQUESTS; k++) {
		if (!QT_WAIT(qt_display_done(0, k, &st), 1000))
			break;
		good += st == UDI_OK && k < 8;
		busy += st == UDI_STAT_BUSY && k >= 8;
	}
	qt_check(sent == 12 && good == 8 && busy == 4, "of 12 flips at once 8 are done and 4 find it busy");
	if (!on_pci()) {
		start = (qt_now() - start) / 1000;
		qt_check(start > 7 * FRAME && start < 8 * FRAME + 10000, "they take eight frames (%u us)", (unsigned)start);
	}
	expect_registers(m, XRGB, 0, "the last of them");

	/* A flip that may tear waits for no frame, and the next one still does. */
	memset(&r[0], 0, sizeof r[0]);
	r[0].flip.connector = (udi_ubit8_t)conn;
	r[0].flip.fb_offset = page;
	r[0].flip.flags = UDI_X_DISPLAY_FLIP_ASYNC;
	if (on_pci())
		qt_inject(device, 1, SYSTEM, reg(SYSTEM) | 1u << 17, 1);
	start = qt_now();
	st = call(UDI_X_DISPLAY_FLIP_CB_NUM, &r[0]);
	start = (qt_now() - start) / 1000;
	qt_check(st == UDI_OK && start < 2000, "a flip at once (0x%x, %u us)", st, (unsigned)start);
	expect_registers(m, XRGB, page, "a flip at once");
	start = qt_now();
	st = flip(0, 0);
	start = (qt_now() - start) / 1000;
	qt_check(st == UDI_OK && (on_pci() || start > 2000), "one that waits (0x%x, %u us)", st, (unsigned)start);
	expect_registers(m, XRGB, 0, "one that waits");
}

static void power(const struct mode *m, unsigned format)
{
	union qt_display_request r = { .flip = { .connector = (udi_ubit8_t)conn } };
	unsigned st = 99, level;

	qt_check(fill(m, format, 70) == UDI_OK, "a picture");
	for (level = 1; level <= 3; level++) {
		qt_check(ctrl(UDI_X_DISPLAY_CTRL_DPMS, level) == UDI_OK && ctrl(UDI_X_DISPLAY_CTRL_DPMS, level) == UDI_OK,
			 "power state %u", level);
		expect_dark(level, false, "power state");
	}
	expect_black(m, "display off");
	qt_check(!active() && flip(0, 0) == UDI_STAT_INVALID_STATE, "no flip while it is off");
	/* The memory is still there. */
	qt_check(flush(&(struct rect){ 9, 9, 50, 50 }, 1, format, 72) == UDI_OK, "a flush while it is off");
	qt_check(ctrl(UDI_X_DISPLAY_CTRL_DPMS, 0) == UDI_OK && active(), "display on");
	expect_registers(m, format, 0, "display on");
	expect_screen(m, "display on");

	/* Suspended, the driver keeps requests until it resumes. */
	qt_check(qt_display_power(0, 0) == UDI_OK, "suspend");
	expect_dark(3, true, "suspended");
	expect_black(m, "suspended");
	for (level = 0; level < 16; level += 4)			/* it may forget the registers */
		set_reg((conn == CRT ? 0x8020c : 0x80024) + level, 0);
	set_reg(conn == CRT ? CRT_FB : PANEL_FB, 0x10000);
	qt_display_send(0, 1, UDI_X_DISPLAY_FLIP_CB_NUM, &r, NULL, 0);
	qt_run(100000);
	qt_check(!qt_display_done(0, 1, &st), "a flip waits");
	qt_check(qt_display_power(0, 1) == UDI_OK, "resume");
	qt_check(QT_WAIT(qt_display_done(0, 1, &st), 100) && st == UDI_OK, "the flip is done");
	expect_registers(m, format, 0, "resumed");
	expect_screen(m, "resumed");

	/* What DPMS has off is off while suspended too, and stays off afterwards. */
	qt_check(ctrl(UDI_X_DISPLAY_CTRL_DPMS, 1) == UDI_OK && qt_display_power(0, 0) == UDI_OK, "suspend in power state 1");
	expect_dark(3, true, "power state 1, suspended");
	qt_check(qt_display_power(0, 1) == UDI_OK && !active(), "resume");
	expect_dark(1, true, "power state 1, resumed");
	expect_black(m, "power state 1, resumed");
	qt_check(ctrl(UDI_X_DISPLAY_CTRL_DPMS, 0) == UDI_OK, "display on");
	expect_registers(m, format, 0, "on after that");
	expect_screen(m, "on after that");

	qt_check(modeset_off() == UDI_OK && !active(), "a modeset to nothing");
	expect_dark(3, true, "no mode");
	expect_black(m, "no mode");
	qt_check(flip(0, 0) == UDI_STAT_INVALID_STATE && fill(m, format, 1) == UDI_STAT_INVALID_STATE &&
		 ctrl(UDI_X_DISPLAY_CTRL_DPMS, 0) == UDI_STAT_INVALID_STATE, "then there is nothing to flip, fill or switch on");
	qt_check(qt_display_power(0, 0) == UDI_OK && qt_display_power(0, 1) == UDI_OK && !active(), "suspend and resume it");
	qt_check(modeset(m, format, 0) == UDI_OK && fill(m, format, 71) == UDI_OK, "on again");
	expect_screen(m, "on again");
}

/* A chip that fails. */
static void errors(const struct mode *m)
{
	const struct qt_display_events *e = qt_display_events(0);
	uint32_t page = m->w * m->h * 4;
	uint64_t start = qt_now();
	unsigned st, epoch;
	size_t size;

	/* A flip that never ends. */
	qt_inject(device, 1, SYSTEM, reg(SYSTEM) | 1u << 17, ~0u);
	st = flip(page, 0);
	start = (qt_now() - start) / 1000000;
	qt_check(st == UDI_STAT_HW_PROBLEM && start >= 100 && start < 200, "a flip without a frame fails after %u ms",
		 (unsigned)start);
	qt_inject(device, 1, SYSTEM, 0, 0);
	expect_registers(m, XRGB, 0, "after that");
	qt_check(flip(page, 0) == UDI_OK && flip(0, 0) == UDI_OK, "the next flips work");

	/* A register that does not take its value. */
	qt_inject(device, 1, 0x80214, 0x123, 1);
	st = modeset(m, XRGB, 0);
	qt_check(st == UDI_STAT_HW_PROBLEM && !qt_injections_left() && !active(), "a modeset checks its registers (0x%x)", st);
	/* The chip is in a power mode that does not exist. */
	qt_inject(device, 1, POWER, 3, 1);
	st = modeset(m, XRGB, 0);
	qt_check(st == UDI_STAT_HW_PROBLEM && !qt_injections_left(), "and the power mode (0x%x)", st);
	qt_check(modeset(m, XRGB, 0) == UDI_OK && fill(m, XRGB, 80) == UDI_OK, "it works again when the chip does");
	expect_screen(m, "after the errors");

	/* The same while the driver resumes. */
	qt_check(qt_display_power(0, 0) == UDI_OK, "suspend");
	qt_inject(device, 1, 0x80214, 0x123, 1);
	st = qt_display_power(0, 1);
	qt_check(st == UDI_STAT_HW_PROBLEM && !active(), "a resume fails (0x%x)", st);
	qt_check(e->other == 1 && e->other_kind == UDI_X_DISPLAY_EV_HOTPLUG &&
		 e->other_flags == UDI_X_DISPLAY_EVF_STATE_LOST, "the client hears that its mode is lost");
	qt_check(modeset(m, XRGB, 0) == UDI_OK, "a modeset helps");

	/* The monitor. */
	epoch = connector().conn.epoch;
	qt_check(connector().conn.epoch == epoch, "the same monitor");
	qt_inject(device, 1, I2C_STATUS, 0x4, 2);
	qt_check(connector().conn.status == UDI_X_DISPLAY_CONNECTED && !qt_injections_left(), "the third try gets the EDID");
	qt_inject(device, 1, I2C_STATUS, 0x1, 5);
	qt_check(connector().conn.epoch == epoch && !qt_injections_left(), "a slow transfer is waited for");
	/* Its transfers work, but one byte is always wrong. */
	(void)qt_display_edid(0, &size);
	qt_check(size == 128, "so far with an EDID");
	qt_inject(device, 1, I2C + 4 + 9, 0x5a, ~0u);
	st = connector().conn.status;
	(void)qt_display_edid(0, &size);
	qt_check(st == UDI_X_DISPLAY_STATUS_UNKNOWN && size == 0 && connector().conn.epoch == epoch + 1,
		 "an EDID with a wrong checksum is not used");
	qt_inject(device, 1, I2C + 4 + 9, 0, 0);
	qt_check(connector().conn.epoch == epoch + 2, "a good one is");
	epoch += 2;
	qt_inject(device, 1, I2C_STATUS, 0x4, ~0u);
	st = connector().conn.status;
	(void)qt_display_edid(0, &size);
	qt_check(st == UDI_X_DISPLAY_STATUS_UNKNOWN && size == 0 && connector().conn.epoch == epoch + 1, "a monitor that is silent");
	qt_inject(device, 1, I2C_STATUS, 0x1, ~0u);
	start = qt_now();
	st = connector().conn.status;
	start = (qt_now() - start) / 1000000;
	qt_check(st == UDI_X_DISPLAY_STATUS_UNKNOWN && start >= 60 && start < 200, "a bus that hangs is given up after %u ms",
		 (unsigned)start);
	list_modes();
	qt_check(offered[CRT][0].hdisplay == 1024 && offered[CRT][0].vdisplay == 768, "without a monitor 1024x768 is preferred");
	qt_inject(device, 1, I2C_STATUS, 0, 0);
	qt_check(connector().conn.status == UDI_X_DISPLAY_CONNECTED && connector().conn.epoch == epoch + 2, "and it is back");
	list_modes();
	expect_registers(m, XRGB, 0, "after the monitor's errors");
	expect_screen(m, "after the monitor's errors");
}

/* Unbind during a modeset, with more behind it. */
static void unbind(const struct mode *m)
{
	static union qt_display_request r[4];
	const struct rect some = { 0, 0, 16, 16 };
	uint32_t control = reg(CRT_CTL);
	static canvas_t before;
	unsigned k, st, ended = 0;
	uint8_t *pixels;
	uint64_t start;
	size_t size;

	/* Back from another mode, so that the clock has to change. */
	qt_check(modeset(&m800, RGB565, 0) == UDI_OK, "another mode");
	memcpy(before, canvas[conn], sizeof before);
	pixels = draw(&some, 1, XRGB, 81, &r[1], &size);
	memset(&r[0], 0, sizeof r[0]);
	r[0].modeset.mode = *find_mode(m);
	r[0].modeset.width = (udi_ubit16_t)m->w;
	r[0].modeset.height = (udi_ubit16_t)m->h;
	r[0].modeset.format = XRGB;
	qt_display_send(0, 0, UDI_X_DISPLAY_MODESET_CB_NUM, &r[0], NULL, 0);
	qt_display_send(0, 1, UDI_X_DISPLAY_FLUSH_CB_NUM, &r[1], pixels, size);
	memset(&r[2], 0, sizeof r[2]);
	qt_display_send(0, 2, UDI_X_DISPLAY_FLIP_CB_NUM, &r[2], NULL, 0);
	memset(&r[3], 0, sizeof r[3]);
	r[3].modeset.flags = UDI_X_DISPLAY_MODESET_OFF;
	qt_display_send(0, 3, UDI_X_DISPLAY_MODESET_CB_NUM, &r[3], NULL, 0);
	qt_run(5000);
	qt_check(!qt_display_done(0, 0, &st), "a modeset is under way");
	/* On PCI a suspend waits behind it as well. */
	if (on_pci())
		qt_power_start("udi_sm501", false);
	start = qt_now();
	qt_unbind_start("udi_sm501");
	qt_check(QT_WAIT(qt_unbound(), 1000) && !qt_bound("udi_sm501"), "the driver unbinds in %u ms",
		 (unsigned)((qt_now() - start) / 1000000));
	free(pixels);
	st = 99;
	qt_check(qt_display_done(0, 0, &st) && st == UDI_OK, "the modeset ends first (0x%x)", st);
	for (k = 1; k < 4; k++)
		ended += qt_display_done(0, k, &st) && st == UDI_STAT_TERMINATED;
	qt_check(ended == 3, "the others end as terminated");
	memcpy(canvas[conn], before, sizeof before);
	if (on_pci()) {
		qt_check(qt_powered(), "the suspend has been answered");
		expect_dark(3, true, "unbound, suspended");
		expect_black(m, "unbound, suspended");
		return;
	}
	qt_check(reg(CRT_CTL) == control, "the display stays on");
	expect_screen(m, "unbound");
}

static void start_unbind(void) { qt_unbind_start("udi_sm501"); }

/* Bind again, over a picture that is on, and with chips that are none. */
static void rebind(const struct mode *m)
{
	uint32_t control = reg(CRT_CTL);
	unsigned st;

	qt_rescan();
	qt_check(qt_bound("udi_sm501") == 1 && qt_display_bound(0) && reg(CRT_CTL) == control, "the driver binds again");
	if (!on_pci())
		expect_screen(m, "the old picture is still there");
	list_modes();
	qt_check(modeset(m, XRGB, 0) == UDI_OK && fill(m, XRGB, 90) == UDI_OK, "a picture");
	expect_registers(m, XRGB, 0, "bound again");
	expect_screen(m, "bound again");
	/* The client leaves while the driver resumes. That does not stop the resume. */
	qt_check(qt_display_power(0, 0) == UDI_OK, "suspend");
	qt_after(3000, start_unbind);
	st = qt_display_power(0, 1);
	qt_check(st == UDI_OK && QT_WAIT(qt_unbound(), 1000), "unbind during a resume (0x%x)", st);
	expect_screen(m, "unbound after a resume");

	qt_inject(device, 1, ID, 0x050200a0, 1);
	qt_rescan();
	qt_check(!qt_bound("udi_sm501"), "another chip is refused");
	qt_inject(device, 1, ID, 0xffffffff, 1);
	qt_rescan();
	qt_check(!qt_bound("udi_sm501"), "an absent one is refused");
	qt_inject(device, 1, DRAM, 6u << 13, 1);
	qt_rescan();
	qt_check(!qt_bound("udi_sm501"), "an unknown size of its memory is refused");
	/* An unbind and a bind without a monitor */
	qt_inject(device, 1, I2C_STATUS, 0x4, ~0u);
	qt_rescan();
	qt_check(qt_bound("udi_sm501") == 1 && connector().conn.status == UDI_X_DISPLAY_STATUS_UNKNOWN, "a missing monitor is not");
	qt_inject(device, 1, I2C_STATUS, 0, 0);
	qt_check(connector().conn.status == UDI_X_DISPLAY_CONNECTED, "it is found when it comes");
}

/* ---- the cases -------------------------------------------------------------------------------------- */

static void run_r2d(void)
{
	if (!described(8 * MIB - 256 * KIB, 1, 1280, 800))
		return;
	qt_check(!(reg(CRT_CTL) & 7) && !active(), "a bind leaves the display alone");
	pages(&small, RGB565, 10);
	pages(&small, XRGB, 20);
	qt_check(modeset(&m800, RGB565, 0) == UDI_OK && fill(&m800, RGB565, 30) == UDI_OK, "800x600");
	expect_registers(&m800, RGB565, 0, "800x600");
	expect_screen(&m800, "800x600");
	qt_check(modeset(&m1024, XRGB, 0) == UDI_OK, "1024x768");
	expect_registers(&m1024, XRGB, 0, "1024x768");
	qt_check(modeset(&small, XRGB, 0) == UDI_OK && fill(&small, XRGB, 61) == UDI_OK, "the small one again");
	refusals(&small);
	queue(&small);
	qt_unbind("udi_sm501");
}

static void run_trouble(void)
{
	if (!described(8 * MIB - 256 * KIB, 1, 1280, 800))
		return;
	qt_check(modeset(&small, XRGB, 0) == UDI_OK, "a mode");
	power(&small, XRGB);
	errors(&small);
	unbind(&small);
	rebind(&small);
}

/* The same chip on a big-endian CPU. */
static void run_big_endian(void)
{
	if (!described(8 * MIB - 256 * KIB, 1, 1280, 800))
		return;
	pages(&small, RGB565, 10);
	pages(&small, XRGB, 20);
	unbind(&small);
}

/* A panel and a monitor, each with a picture of its own. QEMU shows one of
 * them: the CRT while it is on. */
static void run_panel(void)
{
	static const uint32_t on[] = { 0x01000000, 0x03000000, 0x07000000, 0x0f000000 };
	static const uint32_t off[] = { 0x07000000, 0x03000000, 0x01000000, 0 };
	const uint32_t second = 0x400000;
	union qt_display_request r;

	if (!described(8 * MIB - 256 * KIB, 2, 1280, 800))
		return;
	conn = PANEL;
	r = connector();
	qt_check(r.conn.status == UDI_X_DISPLAY_CONNECTED && (r.conn.flags & UDI_X_DISPLAY_CONN_INTERNAL) &&
		 r.conn.pipe_mask == 2 && !r.conn.edid_buf, "a panel without an EDID");
	list_modes();
	qt_check(n_offered[PANEL] == 1 && offered[PANEL][0].clock_khz == 24000, "with one mode");
	pages(&m640, RGB565, 10);
	qt_check(chip_state.steps == 4 && !memcmp(chip_state.step, on, sizeof on), "its power comes in order");
	qt_check(modeset(&m640, XRGB, 0) == UDI_OK && fill(&m640, XRGB, 20) == UDI_OK, "32 bits");
	refusals(&m640);
	queue(&m640);
	qt_check(modeset(&m640, RGB565, 0) == UDI_OK, "16 bits again");
	power(&m640, RGB565);

	/* A size that it does not have. */
	{
		uint32_t pitch = 0;

		conn = CRT;
		r.modeset.mode = *find_mode(&m800);
		conn = PANEL;
		qt_check(modeset_as(&r.modeset.mode, XRGB, 0, &pitch) == UDI_STAT_NOT_SUPPORTED, "the panel has one size");
	}
	/* The monitor's picture is above the panel's in memory. */
	conn = CRT;
	qt_check(modeset(&m800, RGB565, second) == UDI_OK && fill(&m800, RGB565, 30) == UDI_OK, "a monitor as well");
	expect_registers(&m800, RGB565, second, "monitor");
	expect_screen(&m800, "monitor");
	conn = PANEL;
	expect_registers(&m640, RGB565, 0, "the panel goes on");
	qt_check(flip(0x130000, 0) == UDI_OK && fill(&m640, RGB565, 33) == UDI_OK, "a new page on the panel");
	conn = CRT;
	expect_registers(&m800, RGB565, second, "the monitor has its own address");
	expect_screen(&m800, "the monitor has its own picture");
	qt_check(modeset_off() == UDI_OK, "the monitor off");
	conn = PANEL;
	expect_registers(&m640, RGB565, 0x130000, "the panel stays");
	expect_screen(&m640, "the panel");

	/* Both sleep and wake. */
	conn = CRT;
	qt_check(modeset(&m800, RGB565, second) == UDI_OK, "the monitor again");
	chip_state.steps = 0;
	qt_check(qt_display_power(0, 0) == UDI_OK, "suspend both");
	qt_check(chip_state.steps == 4 && !memcmp(chip_state.step, off, sizeof off), "the panel's power goes in order");
	expect_dark(3, true, "monitor");
	conn = PANEL;
	expect_dark(3, true, "panel");
	qt_check(qt_display_power(0, 1) == UDI_OK, "resume both");
	expect_registers(&m640, RGB565, 0x130000, "panel");
	conn = CRT;
	expect_registers(&m800, RGB565, second, "monitor");
	expect_screen(&m800, "monitor");
	qt_unbind("udi_sm501");
}

/* The chip's three drivers at work at once. */
static void run_companions(void)
{
	static const char out[] = "The SM501 says hello.\r\n";
	char in[] = "And hello to the SM501.", got[64] = "";
	static union qt_display_request r[6];
	uint8_t *pixels[6];
	unsigned k, st, good = 0;
	size_t size, n = 0;

	if (!described(8 * MIB - 256 * KIB, 1, 1280, 800))
		return;
	if (!qt_check(usb_disk_ready() && qt_bound("udi_ohci") == 1 && mk_serial_ready(),
		      "the USB host with a disk and the serial port are bound"))
		return;
	qt_check(modeset(&m640, XRGB, 0) == UDI_OK, "a mode");
	/* The last picture ends where the USB host's memory begins. */
	qt_check(flip(8 * MIB - 256 * KIB - 640 * 480 * 4, 0) == UDI_OK, "a picture at the end of the memory");
	for (k = 0; k < 6; k++) {
		pixels[k] = draw(&(struct rect){ 0, k * 80, 640, 80 }, 1, XRGB, 7 + k, &r[k], &size);
		qt_display_send(0, k, UDI_X_DISPLAY_FLUSH_CB_NUM, &r[k], pixels[k], size);
	}
	qt_check(mk_serial_write(out, sizeof out - 1) == sizeof out - 1, "send a line");
	qt_check(usb_reads(190, 128, usb_want + 190 * USB_BLOCK), "read 64 KiB from the disk");
	for (k = 0; k < 6; k++) {
		good += QT_WAIT(qt_display_done(0, k, &st), 1000) && st == UDI_OK;
		free(pixels[k]);
	}
	qt_check(good == 6 && usb_disk_works(), "%u flushes meanwhile", good);
	expect_screen(&m640, "above the USB host's memory");
	qt_check(qt_receive("uart", got, sizeof out - 1, 1000) == sizeof out - 1 && !memcmp(got, out, sizeof out - 1),
		 "the line arrives");
	if (qt_fault("changed-line"))
		in[5] ^= 0x20;
	qt_send("uart", in, sizeof in - 1);
	memset(got, 0, sizeof got);
	QT_WAIT((n += mk_serial_read(got + n, sizeof got - n)) >= sizeof in - 1, 1000);
	qt_check(n == sizeof in - 1 && !memcmp(got, "And hello to the SM501.", n), "a line comes in");
	/* The display goes, the others stay. */
	qt_unbind("udi_sm501");
	qt_check(usb_disk_works() && mk_serial_write("x", 1) == 1 && qt_receive("uart", got, 1, 1000) == 1 && got[0] == 'x',
		 "the disk and the port work without the display");
	qt_unbind("udi_ohci");
	qt_unbind("udi_uart");
}

static void run_sam460ex(void)
{
	const uint32_t last = 64 * MIB - 320 * 240 * 4;

	if (!described(64 * MIB, 1, 1280, 800))
		return;
	pages(&small, RGB565, 10);
	qt_check(modeset(&small, XRGB, last) == UDI_OK && fill(&small, XRGB, 40) == UDI_OK,
		 "a picture at the end of the memory");
	expect_registers(&small, XRGB, last, "end of the memory");
	expect_screen(&small, "end of the memory");
	qt_check(modeset(&small, XRGB, 0) == UDI_OK && fill(&small, XRGB, 41) == UDI_OK, "and at the start");
	refusals(&small);
	queue(&small);
	power(&small, XRGB);
	errors(&small);
	unbind(&small);
	rebind(&small);
}

/* A card with the least memory. */
static void run_small(void)
{
	uint32_t pitch = 0;

	if (!described(2 * MIB, 1, 1280, 800))
		return;
	pages(&small, RGB565, 10);
	qt_check(modeset(&m1024, RGB565, 0) == UDI_OK && fill(&m1024, RGB565, 20) == UDI_OK, "1024x768 with 16 bits");
	expect_registers(&m1024, RGB565, 0, "1024x768");
	expect_screen(&m1024, "1024x768");
	qt_check(modeset_as(find_mode(&m1024), XRGB, 0, &pitch) == UDI_STAT_INVALID_STATE, "there is no room for 32");
	expect_registers(&m1024, RGB565, 0, "after that");
	qt_unbind("udi_sm501");
}

/* Descriptions that do not fit the driver. The panel's error costs only it. */
static const struct qt_device few_registers = {
	.name = "few-registers", .compatible = { "smi,sm501" },
	.regs = { { .base = R2D_MEMORY, .size = 8 * MIB }, { .base = R2D_REGS, .size = 0x80000, .widths = 5 } },
};
static const struct qt_device one_range = {
	.name = "one-range", .compatible = { "smi,sm501" }, .regs = { { .base = R2D_MEMORY, .size = 8 * MIB } },
};
static const struct qt_device little_memory = {
	.name = "little-memory", .compatible = { "smi,sm501" },
	.regs = { { .base = R2D_MEMORY, .size = MIB }, { .base = R2D_REGS, .size = 0x200000, .widths = 5 } },
};
static const struct qt_device no_chip = {
	.name = "no-chip", .compatible = { "smi,sm501" },
	.regs = { { .base = R2D_MEMORY, .size = 4 * MIB }, { .base = R2D_MEMORY + 4 * MIB, .size = 0x200000 } },
};
static const struct qt_device odd_panel = {
	.name = "display", .compatible = { "smi,sm501" },
	.regs = { { .base = R2D_MEMORY, .size = 8 * MIB }, SM501_REGS },
	.attrs = { QT_U32("panel_width", 641), QT_U32("panel_height", 480) },
};

static void run_refused(void)
{
	qt_check(qt_bound("udi_sm501") == 1 && qt_display_bound(0) && !qt_display_bound(1), "the driver refuses four of five");
	described(8 * MIB - 256 * KIB, 1, 1280, 800);
	qt_unbind("udi_sm501");
}

const struct qt_case qt_cases[] = {
	{ .name = "r2d", .board = &r2d, .devices = QT_DEVICES(&r2d_display), .run = run_r2d },
	{ .name = "trouble", .board = &r2d, .devices = QT_DEVICES(&r2d_display), .run = run_trouble },
	{ .name = "r2d-eb", .board = &r2d_eb, .devices = QT_DEVICES(&r2d_display), .run = run_big_endian },
	{ .name = "panel", .board = &r2d, .devices = QT_DEVICES(&r2d_panel), .run = run_panel },
	{ .name = "companions", .board = &r2d_companions, .devices = QT_DEVICES(&r2d_display, &r2d_ohci, &r2d_uart),
	  .links = { "uart" }, .prepare = usb_prepare, .run = run_companions,
	  .args = QT_LIST("-serial", "null", "-serial", "null", "-chardev", "socket,id=uart,fd={link:uart}",
			  "-serial", "chardev:uart", USB_DRIVE, "-device", USB_STICK "usb-bus.0") },
	{ .name = "sam460ex", .board = &sam460ex, .run = run_sam460ex },
	{ .name = "g3beige", .board = &g3beige, .run = run_small,
	  .args = QT_LIST("-vga", "none", "-device", "sm501,vram-size=2097152") },
	{ .name = "refused", .board = &r2d,
	  .devices = QT_DEVICES(&few_registers, &one_range, &little_memory, &no_chip, &odd_panel), .run = run_refused },
	{0}
};
