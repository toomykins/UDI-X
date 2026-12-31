/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * udi_ssd0303 on lm3s811evb and udi_ssd0323 on lm3s6965evb. A canvas in this file
 * says what the panel has to show, and QEMU's screendump what it does show, four
 * times as wide and high. The model shows a panel that is off like one that is on,
 * so for that the test looks at the bytes on the bus.
 */
#include <stdio.h>
#include <string.h>
#include <udi.h>
#include "boards/stellaris.h"
#include "qt_display.h"

#define SCALE	4
#define MAX_W	128
#define MAX_H	64
#define XRGB	UDI_X_DISPLAY_FMT_XRGB8888
#define RGB565	UDI_X_DISPLAY_FMT_RGB565
#define OFF	0xae
#define ON	0xaf

#define MODESET	UDI_X_DISPLAY_MODESET_CB_NUM
#define FLUSH	UDI_X_DISPLAY_FLUSH_CB_NUM
#define CTRL	UDI_X_DISPLAY_CTRL_CB_NUM
#define CONN	UDI_X_DISPLAY_CONN_CB_NUM
#define MODES	UDI_X_DISPLAY_MODES_CB_NUM
#define FLIP	UDI_X_DISPLAY_FLIP_CB_NUM

static const struct panel {
	const char *driver;
	unsigned w, h, shades;
} mono = { "ssd0303", 96, 16, 2 }, grey = { "ssd0323", 128, 64, 16 }, *p;

/* The shade that each pixel has to have, from 0 to shades - 1. */
static uint8_t canvas[MAX_H][MAX_W];

/* ---- the bus ------------------------------------------------------------------ */

/* The last two bytes on the bus that were commands. */
static uint8_t last[2];
static unsigned long commands;
static bool data_pin;

static void command_byte(uint8_t byte)
{
	last[0] = last[1];
	last[1] = byte;
	commands++;
}

/* The I2C controller's data register, then its command register. */
static void i2c_seen(uint32_t offset, uint8_t *bytes, unsigned width, bool write)
{
	static uint8_t byte;

	(void)width;
	if (write && offset == 0x08)
		byte = bytes[0];
	if (write && offset == 0x04 && (bytes[0] & 1))
		command_byte(byte);
}

static void ssi_seen(uint32_t offset, uint8_t *bytes, unsigned width, bool write)
{
	(void)width;
	if (write && offset == 0x08 && !data_pin)
		command_byte(bytes[0]);
}

static void pin_seen(uint32_t offset, uint8_t *bytes, unsigned width, bool write)
{
	(void)offset;
	(void)width;
	if (write)
		data_pin = bytes[0] & 0x80;
}

/* The panel was told to go on or off, and nothing after that. */
static bool told(uint8_t command)
{
	return last[1] == command && (p == &grey || last[0] == 0x80);
}

/* ---- the panel's memory, past the driver ----------------------------------------- */

static void i2c_byte(uint8_t byte, unsigned command)
{
	qt_write(LM3S_I2C0 + 0x08, 4, QT_LITTLE, byte);
	qt_write(LM3S_I2C0 + 0x04, 4, QT_LITTLE, command);
	qt_write(LM3S_I2C0 + 0x1c, 4, QT_LITTLE, 1);
}

static void ssi_byte(uint8_t byte)
{
	qt_write(LM3S_SSI0 + 0x08, 4, QT_LITTLE, byte);
	qt_read(LM3S_SSI0 + 0x08, 4, QT_LITTLE);
}

/* What the memory has after the panel had no power for a while. */
static void lose_power(void)
{
	static const uint8_t window[] = { 0x15, 0, 63, 0x75, 0, 63 };
	unsigned page, i;

	if (qt_fault("no-power-loss"))
		return;
	if (p == &mono) {
		qt_write(LM3S_I2C0, 4, QT_LITTLE, 0x3d << 1);
		for (page = 0; page < 2; page++) {
			i2c_byte(0x80, 3);
			i2c_byte((uint8_t)(0xb0 | page), 1);
			i2c_byte(0x80, 1);
			i2c_byte(0x04, 1);
			i2c_byte(0x80, 1);
			i2c_byte(0x12, 1);
			i2c_byte(0x40, 1);
			for (i = 0; i < 96; i++)
				i2c_byte((uint8_t)(i * 37 + 1), i == 95 ? 5 : 1);
		}
		return;
	}
	/* The controller is on and idle between the driver's transfers. */
	qt_write(LM3S_GPIO_C + LM3S_GPIO_PIN(7), 4, QT_LITTLE, 0);
	for (i = 0; i < sizeof window; i++)
		ssi_byte(window[i]);
	qt_write(LM3S_GPIO_C + LM3S_GPIO_PIN(7), 4, QT_LITTLE, 0x80);
	for (i = 0; i < 64 * 64; i++)
		ssi_byte((uint8_t)(i * 37 + 1));
	qt_write(LM3S_GPIO_C + LM3S_GPIO_PIN(7), 4, QT_LITTLE, 0);
}

/* ---- the screen -------------------------------------------------------------------- */

static unsigned wrong_pixels(void)
{
	static uint8_t shown[MAX_W * MAX_H * SCALE * SCALE * 3];
	unsigned w = p->w * SCALE, h = p->h * SCALE, x, y, wrong = 0;
	char header[32], got[32] = "";
	int n = snprintf(header, sizeof header, "P6\n%u %u\n255\n", w, h);

	qt_qmp("{\"execute\": \"screendump\", \"arguments\": {\"filename\": \"%s\"}}", qt_path("screen.ppm"));
	qt_load("screen.ppm", 0, got, (size_t)n);
	if (strcmp(got, header))
		return ~0u;
	qt_load("screen.ppm", (uint64_t)n, shown, (size_t)w * h * 3);
	for (y = 0; y < h; y++)
		for (x = 0; x < w; x++) {
			const uint8_t *s = shown + (y * w + x) * 3;
			unsigned want = canvas[y / SCALE][x / SCALE] * 255 / (p->shades - 1);

			wrong += s[0] != want || s[1] != want || s[2] != want;
		}
	return wrong;
}

static void expect_screen(const char *what)
{
	unsigned wrong = wrong_pixels();

	qt_check(!wrong, "%s: %u wrong pixels", what, wrong);
}

/* ---- requests ------------------------------------------------------------------------- */

static unsigned modeset(unsigned w, unsigned h, unsigned format, unsigned flags, unsigned offset, unsigned *pitch)
{
	union qt_display_request r = { .modeset = { .width = (uint16_t)w, .height = (uint16_t)h,
		.format = (uint8_t)format, .flags = (uint8_t)flags, .fb_offset = offset, .pitch = *pitch } };
	unsigned st;

	r.modeset.mode.hdisplay = (uint16_t)w;
	r.modeset.mode.vdisplay = (uint16_t)h;
	st = qt_display_call(0, MODESET, &r, NULL, 0);
	*pitch = r.modeset.pitch;
	return st;
}

static bool lit(unsigned format)
{
	unsigned pitch = 0;
	bool ok = modeset(p->w, p->h, format, 0, 0, &pitch) == UDI_OK && pitch == p->w * (format == XRGB ? 4 : 2);

	memset(canvas, 0, sizeof canvas);
	return ok && told(ON);
}

/* A shade of 16 and any brightness that belongs to it, without colour. */
static size_t put_grey(uint8_t *to, unsigned format, unsigned shade, unsigned within)
{
	unsigned v;

	if (format == XRGB) {
		to[0] = to[1] = to[2] = (uint8_t)(shade << 4 | within);
		to[3] = 0x5a;			/* has no meaning */
		return 4;
	}
	v = (shade << 1 | shade >> 3) << 11 | (shade << 2 | shade >> 2) << 5 | (shade << 1 | shade >> 3);
	to[0] = (uint8_t)v;
	to[1] = (uint8_t)(v >> 8);
	return 2;
}

/* Append the pixels of a rectangle, and put them on the canvas. */
static size_t rectangle(uint8_t *to, unsigned format, const udi_x_display_rect_t *r, unsigned seed)
{
	static uint8_t noise[MAX_W * MAX_H];
	size_t n = 0;
	unsigned x, y;

	qt_pattern(noise, sizeof noise, seed);
	for (y = 0; y < r->h; y++)
		for (x = 0; x < r->w; x++) {
			unsigned v = noise[y * r->w + x];

			canvas[r->y + y][r->x + x] = (uint8_t)((v >> 4) * p->shades / 16);
			if (qt_fault("changed-pixel") && y == r->h / 2 && x == r->w / 2)
				v ^= 0x80;
			n += put_grey(to + n, format, v >> 4, v & 15);
		}
	return n;
}

static uint8_t pixels[MAX_W * MAX_H * 4];

static unsigned flush(unsigned format, unsigned count, const udi_x_display_rect_t *rects, unsigned seed)
{
	union qt_display_request r = { .flush = { .n_rects = (uint8_t)count } };
	size_t size = 0;
	unsigned i;

	for (i = 0; i < count; i++) {
		r.flush.rect[i] = rects[i];
		size += rectangle(pixels + size, format, &rects[i], seed + i);
	}
	return qt_display_call(0, FLUSH, &r, pixels, size);
}

static unsigned dpms(unsigned value)
{
	union qt_display_request r = { .ctrl = { .op = UDI_X_DISPLAY_CTRL_DPMS, .value = value } };

	return qt_display_call(0, CTRL, &r, NULL, 0);
}

/* ---- checks ------------------------------------------------------------------------------ */

static bool bound(void)
{
	const udi_x_display_bind_cb_t *b = qt_display_bound(0);

	return qt_check(qt_bound(p->driver) == 1 && b != NULL && b->max_width == p->w && b->max_height == p->h &&
			b->caps == UDI_X_DISPLAY_CAP_FLUSH_DATA && b->n_connectors == 1, "the driver and its client are bound");
}

static void describe(void)
{
	union qt_display_request r = { .conn = { .connector = 0 } };

	qt_check(qt_display_call(0, CONN, &r, NULL, 0) == UDI_OK && r.conn.status == UDI_X_DISPLAY_CONNECTED &&
		 r.conn.n_modes == 1 && !(r.conn.flags & UDI_X_DISPLAY_CONN_ACTIVE), "a panel that is dark");
	memset(&r, 0, sizeof r);
	qt_check(qt_display_call(0, MODES, &r, NULL, 0) == UDI_OK && r.modes.count == 1 && r.modes.total == 1 &&
		 r.modes.mode[0].hdisplay == p->w && r.modes.mode[0].vdisplay == p->h, "with one mode, %ux%u", p->w, p->h);
	memset(&r, 0, sizeof r);
	r.modes.start = 1;
	qt_check(qt_display_call(0, MODES, &r, NULL, 0) == UDI_OK && r.modes.count == 0, "and no other");
}

static void pictures(void)
{
	const udi_x_display_rect_t whole = { 0, 0, (uint16_t)p->w, (uint16_t)p->h };
	const udi_x_display_rect_t part[4] = {
		{ 3, 5, 7, 6 }, { 21, 0, 1, (uint16_t)p->h }, { 0, (uint16_t)(p->h - 1), (uint16_t)p->w, 1 },
		{ (uint16_t)(p->w - 9), 2, 9, 9 }
	};
	static const struct { uint8_t b, g, r, x; } colours[4] = { { 0, 0, 255, 0 }, { 0, 255, 0, 0 }, { 255, 0, 0, 0 },
								   { 255, 255, 255, 0 } };
	/* 30 %, 59 %, 11 % and 100 % of the full brightness */
	static const uint8_t shade[4] = { 4, 9, 1, 15 };
	union qt_display_request r = { .flush = { .n_rects = 1, .rect = { { 40, 9, 4, 1 } } } };
	unsigned format, i;

	for (format = XRGB; format <= RGB565; format++) {
		const char *name = format == XRGB ? "XRGB8888" : "RGB565";

		lose_power();
		qt_check(lit(format), "a mode with %s", name);
		expect_screen("the panel is cleared");
		qt_check(flush(format, 1, &whole, 10 * format) == UDI_OK, "a whole picture");
		expect_screen(name);
		qt_check(flush(format, 4, part, 10 * format + 1) == UDI_OK, "four parts of it");
		expect_screen("their neighbours stay");
	}
	qt_check(lit(XRGB) && qt_display_call(0, FLUSH, &r, colours, sizeof colours) == UDI_OK, "red, green, blue, white");
	for (i = 0; i < 4; i++)
		canvas[9][40 + i] = (uint8_t)(shade[i] * p->shades / 16);
	expect_screen("as bright as they should be");
	qt_check(flush(XRGB, 1, &whole, 77) == UDI_OK, "another picture");
}

static bool refused_flush(unsigned x, unsigned y, unsigned w, unsigned h, size_t size)
{
	union qt_display_request r = { .flush = { .n_rects = 1, .rect = { { (uint16_t)x, (uint16_t)y, (uint16_t)w,
		(uint16_t)h } } } };

	return qt_display_call(0, FLUSH, &r, pixels, size) == UDI_STAT_NOT_UNDERSTOOD;
}

static void refusals(void)
{
	union qt_display_request r = { .flush = { .n_rects = 1, .rect = { { 0, 0, 1, 1 } } } };
	unsigned long before = commands;
	unsigned pitch = 0;

	qt_check(refused_flush(0, 0, p->w + 1, 1, 4096) && refused_flush(p->w - 1, 0, 2, 1, 8) &&
		 refused_flush(0, p->h, 1, 1, 4) && refused_flush(0, 0, 0, 1, 4) && refused_flush(0, 0, 2, 2, 15) &&
		 refused_flush(0xffff, 0xffff, 0xffff, 0xffff, 64), "rectangles outside the panel or without data");
	qt_check(qt_display_call(0, FLUSH, &r, NULL, 0) == UDI_STAT_NOT_SUPPORTED, "a flush without pixels");
	r.flush.connector = 1;
	qt_check(qt_display_call(0, FLUSH, &r, pixels, 4) == UDI_STAT_NOT_UNDERSTOOD, "another connector");
	qt_check(modeset(p->w * 2, p->h, XRGB, 0, 0, &pitch) == UDI_STAT_NOT_SUPPORTED &&
		 modeset(p->w, p->h, 3, 0, 0, &pitch) == UDI_STAT_NOT_SUPPORTED &&
		 modeset(p->w, p->h, XRGB, 0, 4, &pitch) == UDI_STAT_INVALID_STATE, "modes that it does not have");
	pitch = p->w * 4 + 4;
	qt_check(modeset(p->w, p->h, XRGB, 0, 0, &pitch) == UDI_STAT_INVALID_STATE, "another pitch");
	memset(&r, 0, sizeof r);
	qt_check(qt_display_call(0, FLIP, &r, NULL, 0) == UDI_STAT_NOT_SUPPORTED, "a flip");
	r.ctrl.op = UDI_X_DISPLAY_CTRL_SET_BACKLIGHT;
	qt_check(qt_display_call(0, CTRL, &r, NULL, 0) == UDI_STAT_NOT_SUPPORTED && dpms(4) == UDI_STAT_NOT_UNDERSTOOD,
		 "other controls");
	qt_check(commands == before, "nothing of that reached the bus");
	expect_screen("the picture is the same");
}

static void power(void)
{
	const udi_x_display_rect_t corner = { 1, 1, 10, 3 };
	unsigned pitch = 0;

	qt_check(dpms(3) == UDI_OK && told(OFF), "DPMS off");
	qt_check(flush(XRGB, 1, &corner, 5) == UDI_OK && dpms(0) == UDI_OK && told(ON), "a change while it is off, and on");
	expect_screen("the change is there");

	qt_check(qt_display_power(0, 0) == UDI_OK && told(OFF), "suspended, it is off");
	lose_power();
	if (qt_check(wrong_pixels() != 0, "the panel has lost its picture"))
		qt_log("%u pixels", wrong_pixels());
	qt_check(qt_display_power(0, 1) == UDI_OK && told(ON), "resumed, it is on");
	expect_screen("the picture is back");

	qt_check(modeset(p->w, p->h, XRGB, UDI_X_DISPLAY_MODESET_OFF, 0, &pitch) == UDI_OK && told(OFF), "switched off");
	qt_check(dpms(0) == UDI_STAT_INVALID_STATE && flush(XRGB, 1, &corner, 5) == UDI_STAT_INVALID_STATE,
		 "requests for a dark panel");
	qt_check(qt_display_power(0, 0) == UDI_OK && qt_display_power(0, 1) == UDI_OK && !told(ON),
		 "and it is dark after suspend and resume");
	qt_check(lit(XRGB), "on again");
}

/* The bus gives an error for the next transfer. */
static void break_bus(void)
{
	if (p == &mono) {
		qt_inject("i2c", 0, 0x04, 0x4a, 1);	/* a byte was refused */
	} else {
		qt_inject("ssi0", 0, 0x18, 1, 1);	/* RIS: receive overrun */
		qt_inject_skip(1);			/* not before the transfer */
	}
}

static void errors(void)
{
	const udi_x_display_rect_t whole = { 0, 0, (uint16_t)p->w, (uint16_t)p->h };
	const struct qt_display_events *e = qt_display_events(0);

	break_bus();
	qt_check(flush(XRGB, 1, &whole, 20) == UDI_STAT_HW_PROBLEM && !qt_injections_left(), "the bus fails in a flush");
	qt_check(flush(XRGB, 1, &whole, 20) == UDI_OK, "the next one works");
	expect_screen("as the picture shows");

	qt_check(qt_display_power(0, 0) == UDI_OK, "suspended");
	break_bus();
	qt_check(qt_display_power(0, 1) == UDI_STAT_HW_PROBLEM && QT_WAIT(e->other == 1, 10) &&
		 e->other_kind == UDI_X_DISPLAY_EV_HOTPLUG && e->other_flags == UDI_X_DISPLAY_EVF_STATE_LOST,
		 "the bus fails in the resume: the client hears that the state is lost");
	qt_check(dpms(0) == UDI_STAT_INVALID_STATE && lit(XRGB) && flush(XRGB, 1, &whole, 21) == UDI_OK, "it sets the mode");
	expect_screen("and draws");
}

static void unbind(void)
{
	static union qt_display_request r[QT_DISPLAY_REQUESTS];
	unsigned k, st, sent = 0, answered = 0, terminated = 0, busy = 0, done = 0;

	for (k = 0; k < QT_DISPLAY_REQUESTS; k++) {
		r[k].flush = (udi_x_display_flush_cb_t){ .n_rects = 1, .rect = { { 0, 0, (uint16_t)p->w, (uint16_t)p->h } } };
		sent += qt_display_send(0, k, FLUSH, &r[k], pixels, p->w * p->h * 4) != 0;
	}
	qt_unbind_start(p->driver);
	qt_check(QT_WAIT(qt_unbound(), 3000), "unbound with a queue full of flushes");
	for (k = 0; k < QT_DISPLAY_REQUESTS; k++)
		if (qt_display_done(0, k, &st)) {
			answered++;
			done += st == UDI_OK;
			terminated += st == UDI_STAT_TERMINATED;
			busy += st == UDI_STAT_BUSY;
		}
	qt_check(sent == QT_DISPLAY_REQUESTS && answered == sent && done + terminated + busy == sent && terminated >= 1,
		 "%u were done, %u terminated, %u refused as too many", done, terminated, busy);
	qt_check(told(OFF), "the panel is off");
	qt_rescan();
	qt_check(bound() && lit(XRGB), "bound again, it works");
	expect_screen("and the panel is cleared");
}

static void panel(void)
{
	if (!bound())
		return;
	qt_check(told(p == &mono ? 0x00 : 0xa4), "it was set up");
	describe();
	pictures();
	refusals();
	power();
	errors();
	unbind();
}

static void run_mono(void) { p = &mono; panel(); }
static void run_grey(void) { p = &grey; panel(); }

/* ---- the boards -------------------------------------------------------------------------- */

#define I2C(slave) { \
	.name = "i2c", .compatible = { "ti,lm3s-i2c" }, \
	.regs = { { .base = LM3S_I2C0, .size = 0x1000, .widths = 4, .extra = i2c_seen } }, .irqs = { QT_LINE(8) }, \
	.attrs = { QT_U32("plat_clock_frequency", 50000000), QT_STRING("^i2c_slave0", slave) }, \
}
static const struct qt_device i2c = I2C("solomon,ssd0303@3d"), i2c_wrong = I2C("solomon,ssd0303@3c");

/* The port's own select and the pin C7 beside it. The card's select, D0, stays idle,
 * which the model needs for the display. */
#define SSI(...) { \
	.name = "ssi0", .compatible = { "arm,pl022", "arm,primecell" }, \
	.regs = { \
		{ .base = LM3S_SSI0, .size = 0x1000, .extra = ssi_seen }, \
		{ .base = LM3S_GPIO_A + LM3S_GPIO_PIN(3), .size = 4, .widths = 4 }, \
		{ .base = LM3S_GPIO_C + LM3S_GPIO_PIN(7), .size = 4, .widths = 4, .extra = pin_seen }, \
	}, \
	.irqs = { QT_LINE(7) }, \
	.attrs = { QT_U32("plat_clock_frequency", 50000000), QT_STRING("spi_cs0_compatible", "solomon,ssd0323"), \
		   QT_U32("spi_cs0_on", 0), QT_U32("spi_cs0_off", 8), __VA_ARGS__ }, \
}
static struct qt_device ssi = SSI(QT_U32("spi_cs0_dc_set", 2), QT_U32("spi_cs0_command", 0),
				  QT_U32("spi_cs0_data", 0x80));
static const struct qt_device ssi_no_pin = SSI(QT_U32("spi_cs0_dc_set", 2), QT_U32("spi_cs0_command", 0));

static void prepare(void)
{
	if (qt_fault("stuck-pin"))
		ssi.attrs[6].value = 0;
}

/* The bus is there, the panel is not. */
static void absent(void)
{
	qt_run(20000);
	qt_check(qt_bound("i2cbus") == 1 && qt_bound("ssd0303") == 0 && qt_display_bound(0) == NULL && commands == 1,
		 "nobody at the address: no display");
}

static void no_pin(void)
{
	qt_run(20000);
	qt_check(qt_bound("pl022") == 1 && qt_bound("ssd0323") == 0 && qt_display_bound(0) == NULL && commands == 0,
		 "no pin for data: no display");
}

const struct qt_case qt_cases[] = {
	{ .name = "mono", .board = &lm3s811evb, .devices = QT_DEVICES(&i2c), .run = run_mono },
	{ .name = "grey", .board = &lm3s6965evb, .devices = QT_DEVICES(&ssi), .prepare = prepare, .run = run_grey },
	{ .name = "absent", .board = &lm3s811evb, .devices = QT_DEVICES(&i2c_wrong), .run = absent },
	{ .name = "no-pin", .board = &lm3s6965evb, .devices = QT_DEVICES(&ssi_no_pin), .run = no_pin },
	{0}
};
