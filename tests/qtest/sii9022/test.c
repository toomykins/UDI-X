/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * udi_sii9022 above udi_i2cbus and udi_versatile_i2c. In the case "board" the
 * chip is QEMU's, whose trace has the register writes. It answers every read
 * with zero, but for three registers, and always hands its DDC bus over. In the
 * others a small memory is in the place of the chip, where the writes stay, and
 * the test plays the chip's part in handing over the bus.
 */
#include <stdio.h>
#include <stdlib.h>
#include <udi.h>
#include "checks/i2c.h"
#include "checks/versatile_i2c.h"
#include "../udi_sii9022/sii9022_gio.h"

#define CHIP		0x39
#define DISPLAY		0x50
#define ROM		0x57
#define CTRL		0x1a
#define REQUEST		0x04
#define GRANTED		0x02
#define DOWN		0x10

/* Units: the chip and, in some cases, a second slave on the bus. */
static int chip(void) { return mk_gio_size(0) == SII9022_GIO_EDID_SIZE ? 0 : 1; }
static int rom(void) { return !chip(); }

static unsigned request(unsigned op, uint32_t lo, void *data, unsigned size)
{
	return mk_gio(chip(), op, lo, data, size, 3000);
}

static unsigned edid(uint32_t block, uint8_t *data)
{
	memset(data, 0xee, SII9022_GIO_EDID_SIZE);
	return request(SII9022_GIO_OP_EDID, block, data, SII9022_GIO_EDID_SIZE);
}

static unsigned mode(uint32_t hdmi, uint32_t clock, uint32_t width, uint32_t height, uint32_t rate, uint32_t code)
{
	uint32_t m[5] = { clock, qt_fault("other-mode") ? width + 8 : width, height, rate, code };

	return request(SII9022_GIO_OP_MODE, hdmi, m, sizeof m);
}

static uint32_t id = 0x0302b0;		/* of the memory */
static bool status_is(uint32_t flags)
{
	uint32_t s[2] = { ~0u, ~0u };

	return request(SII9022_GIO_OP_STATUS, 0, s, sizeof s) == UDI_OK && s[0] == flags && s[1] == id;
}

/* What the chip should have for a mode: ten bytes from 0, and 14 from 0x0c, by
 * hand from CTA-861. */
static const uint8_t video_720p[10] = { 0x01, 0x1d, 60, 0, 0x00, 0x05, 0xd0, 0x02, 0x60, 0x00 },
	avi_720p[14] = { 0x33, 0x10, 0x28, 0, 4 },
	video_vga[10] = { 0xd5, 0x09, 60, 0, 0x80, 0x02, 0xe0, 0x01, 0x60, 0x00 },
	avi_vga[14] = { 0x46, 0x10, 0x18, 0, 1 },
	video_xga[10] = { 0x64, 0x19, 60, 0, 0x00, 0x04, 0x00, 0x03, 0x60, 0x00 };
#define MODE_720P	SII9022_GIO_HDMI, 74250, 1280, 720, 60, 4
#define MODE_VGA	SII9022_GIO_HDMI, 25175, 640, 480, 60, 1
#define MODE_XGA	0, 65000, 1024, 768, 60, 0

/* ---- the board's chip --------------------------------------------------------------- */

struct write { unsigned reg, value; };
static struct write writes[64];
static char modes[64];		/* D and N: the chip has switched to DDC or back */

/* What the model's trace has since the last call. */
static unsigned traced(void)
{
	static long at;
	char line[256], *p;
	unsigned n = 0;
	size_t m = 0;
	FILE *f;

	qt_qemu_finish();
	f = fopen(qt_path("guest-errors.log"), "r");
	if (!f)
		qt_fatal("no trace");
	fseek(f, at, SEEK_SET);
	while (fgets(line, sizeof line, f)) {
		if ((p = strstr(line, "sii9022_write_reg")) && n < 64 &&
		    sscanf(p, "sii9022_write_reg addr %x, val %x", &writes[n].reg, &writes[n].value) == 2)
			n++;
		else if ((p = strstr(line, "sii9022_switch_mode mode: ")) && m < sizeof modes - 1)
			modes[m++] = p[26] == 'D' ? 'D' : 'N';
		else
			qt_fatal("unknown line in the trace: %s", line);
	}
	modes[m] = 0;
	at = ftell(f);
	fclose(f);
	return n;
}

static bool wrote(unsigned *i, unsigned reg, const uint8_t *bytes, unsigned n)
{
	unsigned k;

	for (k = 0; k < n; k++, ++*i)
		if (writes[*i].reg != reg + k || writes[*i].value != bytes[k]) {
			qt_log("write %u is 0x%02x to 0x%02x", *i, writes[*i].value, writes[*i].reg);
			return false;
		}
	return true;
}

static bool traced_mode(const uint8_t *video, const uint8_t *avi, uint8_t output)
{
	unsigned n = traced(), i = 0;
	uint8_t down = DOWN | output, zero = 0;

	return wrote(&i, CTRL, &down, 1) && wrote(&i, 0, video, 10) && (!avi || wrote(&i, 0x0c, avi, 14)) &&
	       wrote(&i, 0x1e, &zero, 1) && wrote(&i, CTRL, &output, 1) && i == n;
}

static void refusals(void)
{
	static const uint32_t bad[][6] = {
		{ 1, 74250, 1280, 720, 60, 4 }, { SII9022_GIO_HDMI | 1, 74250, 1280, 720, 60, 4 },
		{ 4, 24999, 640, 480, 60, 1 }, { 4, 165001, 1600, 1200, 60, 0 }, { 4, 74250, 0, 720, 60, 4 },
		{ 4, 74250, 1280, 0, 60, 4 }, { 4, 74250, 1280, 720, 0, 4 }, { 4, 74250, 1280, 720, 60, 128 },
		{ 4, 74250, 4096, 100, 60, 0 }, { 4, 74250, 100, 4096, 60, 0 }, { 4, 100000, 100, 100, 256, 0 },
		{ 4, 74250, 1920, 1080, 60, 16 }, { 0, 74250, 1280, 720, 60, 4 }, { 4, 0xffffffff, 1280, 720, 60, 4 },
	};
	static uint8_t data[256];
	unsigned i, refused = 0;

	for (i = 0; i < sizeof bad / sizeof *bad; i++) {
		uint32_t m[5];

		memcpy(m, bad[i] + 1, sizeof m);
		refused += request(SII9022_GIO_OP_MODE, bad[i][0], m, sizeof m) == UDI_STAT_NOT_UNDERSTOOD;
	}
	qt_check(refused == i, "%u of %u modes that cannot be are refused", refused, i);
	qt_check(request(SII9022_GIO_OP_EDID, 2, data, 128) == UDI_STAT_NOT_UNDERSTOOD &&
		 request(SII9022_GIO_OP_EDID, 0, data, 256) == UDI_STAT_NOT_UNDERSTOOD &&
		 request(SII9022_GIO_OP_STATUS, 0, data, 4) == UDI_STAT_NOT_UNDERSTOOD &&
		 request(SII9022_GIO_OP_STATUS, 1, data, 8) == UDI_STAT_NOT_UNDERSTOOD &&
		 request(SII9022_GIO_OP_MODE, 0, data, 16) == UDI_STAT_NOT_UNDERSTOOD &&
		 request(SII9022_GIO_OP_OFF, 0, data, 4) == UDI_STAT_NOT_UNDERSTOOD &&
		 mk_gio(chip(), SII9022_GIO_OP_OFF, 1ul << 32, NULL, 0, 100) == UDI_STAT_NOT_UNDERSTOOD &&
		 request(UDI_GIO_OP_READ, 0, data, 8) == UDI_STAT_NOT_SUPPORTED, "and other wrong requests");
}

/* Twelve requests, with SCL low during the first, and then an unbind. */
static void unbind(const char *driver)
{
	static uint8_t data[MK_GIO_SLOTS][128];
	unsigned i, status, terminated = 0, busy = 0;

	qt_inject("i2c", 0, 0, WIRE_SDA, 30);
	for (i = 0; i < MK_GIO_SLOTS; i++)
		mk_gio_start(chip(), (int)i, SII9022_GIO_OP_EDID, 0, data[i], 128);
	qt_run(2000);
	qt_unbind_start(driver);
	qt_run(500);
	qt_check(!qt_unbound(), "%s waits for the transfer", driver);
	qt_check(QT_WAIT(qt_unbound(), 1000), "and is unbound after it");
	for (i = 0; i < MK_GIO_SLOTS; i++)
		if (mk_gio_done(0, (int)i, &status, NULL)) {
			terminated += status == UDI_STAT_TERMINATED;
			busy += status == UDI_STAT_BUSY;
		}
	qt_check(terminated + busy == MK_GIO_SLOTS && terminated >= 8, "%u requests came back as terminated, %u as busy",
		 terminated, busy);
}

static void board(void)
{
	static uint8_t own[128], got[128];
	unsigned n, i = 0;
	uint8_t want[3] = { REQUEST, REQUEST | GRANTED, 0 };

	if (!qt_check(qt_bound("sii9022") == 1 && qt_bound("i2cbus") == 1 && mk_gio_units() == 1, "bound"))
		return;
	id = 0xb0;		/* the model has no more */
	n = traced();
	qt_check(n == 1 && writes[0].reg == 0xc7 && !writes[0].value, "the bind has written one register");
	qt_check(status_is(SII9022_GIO_PLUGGED | SII9022_GIO_ON), "a display is plugged in");

	qt_check(edid(0, got) == UDI_OK, "the EDID");
	n = traced();
	qt_check(n == 3 && wrote(&i, CTRL, want, 1) && wrote(&i, CTRL, want + 1, 1) && wrote(&i, CTRL, want + 2, 1) &&
		 !strcmp(modes, "DN"), "the chip handed DDC over and got it back");
	wire_read(DISPLAY, 0, 1, own, 128);
	qt_check(!memcmp(own, got, 128), "is what the test's own master reads");
	qt_check(!memcmp(got, "\x00\xff\xff\xff\xff\xff\xff\x00", 8) &&
		 (got[56] | (got[58] & 0xf0) << 4) == 1280 && (got[59] | (got[61] & 0xf0) << 4) == 800,
		 "a display with %u by %u", got[56] | (got[58] & 0xf0) << 4, got[59] | (got[61] & 0xf0) << 4);
	/* The model has 128 bytes and begins again behind them. */
	qt_check(edid(1, got) == UDI_OK && !memcmp(own, got, 128), "block 1");
	traced();

	qt_check(mode(MODE_720P) == UDI_OK && traced_mode(video_720p, avi_720p, 1), "HDMI with 1280 by 720");
	qt_check(status_is(SII9022_GIO_PLUGGED | SII9022_GIO_ON | SII9022_GIO_HDMI), "it is on");
	qt_check(edid(0, got) == UDI_OK && traced() == 3 && writes[0].value == (REQUEST | 1) && writes[2].value == 1,
		 "the EDID while it is on");
	qt_check(mode(MODE_XGA) == UDI_OK && traced_mode(video_xga, NULL, 0), "DVI with 1024 by 768");
	qt_check(status_is(SII9022_GIO_PLUGGED | SII9022_GIO_ON), "it is on");
	refusals();
	qt_check(!traced(), "without any register write");
	qt_check(request(SII9022_GIO_OP_OFF, 0, NULL, 0) == UDI_OK && traced() == 1 && writes[0].reg == CTRL &&
		 writes[0].value == DOWN && status_is(SII9022_GIO_PLUGGED), "off");

	unbind("sii9022");
	traced();
	qt_check(!strcmp(modes, "DN"), "DDC is back");
	qt_rescan();
	qt_check(edid(0, got) == UDI_OK && !memcmp(own, got, 128), "bound again, it works");
	unbind("versatile_i2c");
}

/* ---- a memory as the chip -------------------------------------------------------------- */

static uint8_t chip_image[256], display_image[256], rom_image[256];

static void seal(uint8_t *block)
{
	unsigned i, sum = 0;

	for (i = 0; i < 127; i++)
		sum += block[i];
	block[127] = (uint8_t)-sum;
}

static void poke_all(unsigned address, unsigned r, const uint8_t *bytes, unsigned n)
{
	wire_start();
	wire_send(address << 1);
	wire_send(r);
	while (n--)
		wire_send(*bytes++);
	wire_stop();
}

static void images(void)
{
	memset(chip_image, 0xa5, 256);
	chip_image[CTRL] = 0xe0 | DOWN | REQUEST;	/* left so by somebody. The upper bits mean nothing */
	memcpy(chip_image + 0x1b, "\xb0\x02\x03", 3);
	chip_image[0x3d] = 0;
	qt_pattern(display_image, 256, 1);
	seal(display_image);
	seal(display_image + 128);
	qt_pattern(rom_image, 256, 2);
}

/* Fill the memories before the drivers start. */
static void fill_rom(void)
{
	images();
	poke_all(ROM, 0, rom_image, 256);
}

static void fill_two(void)
{
	fill_rom();
	poke_all(CHIP, 0, chip_image, 256);
}

static void fill_three(void)
{
	uint8_t changed;

	fill_two();
	poke_all(DISPLAY, 0, display_image, 256);
	if (qt_fault("changed-edid")) {
		changed = display_image[5] ^ 1;
		poke_all(DISPLAY, 5, &changed, 1);
		changed = display_image[6] ^ 1;
		poke_all(DISPLAY, 6, &changed, 1);
	}
}

static void fill_wrong(void)
{
	fill_two();
	poke_all(CHIP, 0x1b, (const uint8_t[]){ 0xb4 }, 1);
}

static uint8_t reg(unsigned r)
{
	uint8_t value;

	wire_read(CHIP, r, 1, &value, 1);
	return value;
}

static void poke(unsigned address, unsigned r, uint8_t value)
{
	poke_all(address, r, &value, 1);
}

/* Ask for a block and hand over the bus after a while, as the chip may do. */
static uint8_t block[128];
static unsigned slow_edid(uint32_t n, bool grant)
{
	unsigned status;

	mk_gio_start(chip(), 1, SII9022_GIO_OP_EDID, n, block, 128);
	qt_run(100000);
	if (reg(CTRL) != (DOWN | REQUEST))
		qt_fatal("no request: 0x%02x", reg(CTRL));
	if (grant && !qt_fault("no-grant"))
		poke(CHIP, CTRL, DOWN | REQUEST | GRANTED);
	if (!QT_WAIT(mk_gio_done(chip(), 1, &status, NULL), 3000))
		qt_fatal("no answer");
	return status;
}

/* All that the driver reads is high for so many transfers with a one-byte
 * write, so nobody acknowledges the address: START, address and STOP. */
static void vanish(unsigned transfers)
{
	qt_inject("i2c", 0, 0, WIRE_SCL | WIRE_SDA, transfers * (2 + 2 * 9 + 2));
}

static bool rom_works(void)
{
	return !memcmp(i2c_transfer(rom(), ROM, "\x10", 1, 64)->data + 1, rom_image + 0x10, 64);
}

static void ddc(void)
{
	static struct i2c_xfer other;
	uint64_t began;

	qt_check(slow_edid(0, true) == UDI_OK && !memcmp(block, display_image, 128) && reg(CTRL) == DOWN,
		 "block 0, after the chip took 100 ms");
	qt_check(slow_edid(1, true) == UDI_OK && !memcmp(block, display_image + 128, 128) && reg(CTRL) == DOWN, "block 1");
	poke(DISPLAY, 5, display_image[5] ^ 1);
	qt_check(slow_edid(0, true) == UDI_STAT_DATA_ERROR && reg(CTRL) == DOWN, "a wrong sum");
	poke(DISPLAY, 5, display_image[5]);

	began = qt_now();
	qt_check(slow_edid(0, false) == UDI_STAT_TIMEOUT && qt_now() - began < 700000000 && reg(CTRL) == DOWN,
		 "a chip that keeps its bus, for %u ms", (unsigned)((qt_now() - began) / 1000000));

	/* Nobody else may use the bus meanwhile. */
	mk_gio_start(chip(), 1, SII9022_GIO_OP_EDID, 0, block, 128);
	qt_run(20000);
	other.data[0] = 0x10;
	i2c_start(rom(), 2, ROM, 1, &other, 65);
	qt_run(50000);
	qt_check(!mk_gio_done(rom(), 2, &other.status, &other.size), "another slave waits");
	poke(CHIP, CTRL, DOWN | REQUEST | GRANTED);
	i2c_finish(rom(), 2, &other);
	qt_check(mk_gio_done(chip(), 1, &other.status, NULL) && !memcmp(block, display_image, 128) &&
		 !memcmp(other.data + 1, rom_image + 0x10, 64), "until the EDID is there");
}

static void vanishing(void)
{
	unsigned i, status, wrong = 0;

	/* The first transfer of each request, and later ones of the EDID. */
	vanish(1);
	wrong += mode(MODE_VGA) != UDI_STAT_HW_PROBLEM;
	vanish(1);
	wrong += request(SII9022_GIO_OP_OFF, 0, NULL, 0) != UDI_STAT_HW_PROBLEM;
	vanish(1);
	wrong += edid(0, block) != UDI_STAT_HW_PROBLEM || reg(CTRL) != DOWN;
	qt_check(!wrong && !qt_injections_left(), "requests fail if the chip does not answer");

	/* The poll, and then up to five attempts to give DDC back. */
	for (i = 4; i <= 7; i += 3) {
		mk_gio_start(chip(), 1, SII9022_GIO_OP_EDID, 0, block, 128);
		qt_run(20000);
		vanish(i);
		if (!QT_WAIT(mk_gio_done(chip(), 1, &status, NULL), 1000))
			qt_fatal("no answer");
		qt_log("control is 0x%02x, %u reads left", reg(CTRL), qt_injections_left());
		qt_check(status == UDI_STAT_HW_PROBLEM && !qt_injections_left() &&
			 reg(CTRL) == (i == 4 ? DOWN : DOWN | REQUEST) && rom_works(),
			 i == 4 ? "one that is gone for a while gets its DDC back" : "one that is gone for long does not");
	}
	qt_check(slow_edid(0, true) == UDI_OK && reg(CTRL) == DOWN, "until the next request");
}

static void as_chip(void)
{
	static uint8_t regs[0x20];

	if (!qt_check(qt_bound("sii9022") == 1 && mk_gio_units() == 2, "bound"))
		return;
	qt_check(reg(CTRL) == DOWN && !reg(0xc7) && reg(0x1e) == 0xa5, "the bind releases DDC and leaves the output off");
	qt_check(status_is(0), "no display, no output");
	poke(CHIP, 0x3d, 0x04);
	qt_check(status_is(SII9022_GIO_PLUGGED), "now there is a display");

	qt_check(mode(MODE_VGA) == UDI_OK, "HDMI with 640 by 480");
	wire_read(CHIP, 0, 1, regs, sizeof regs);
	qt_check(!memcmp(regs, video_vga, 10) && !memcmp(regs + 0x0c, avi_vga, 14) && regs[CTRL] == 1 &&
		 regs[0x1e] == 0xa4 && regs[0x0a] == 0xa5 && regs[0x1f] == 0xa5, "is in the registers, and nothing else");
	qt_check(mode(MODE_XGA) == UDI_OK, "DVI with 1024 by 768");
	wire_read(CHIP, 0, 1, regs, sizeof regs);
	qt_check(!memcmp(regs, video_xga, 10) && !memcmp(regs + 0x0c, avi_vga, 14) && !regs[CTRL], "too");
	qt_check(request(SII9022_GIO_OP_OFF, 0, NULL, 0) == UDI_OK && reg(CTRL) == DOWN, "off");
	ddc();
	vanishing();
}

/* The display does not answer although the chip has handed its bus over. */
static void no_display(void)
{
	if (qt_check(qt_bound("sii9022") == 1 && mk_gio_units() == 2, "bound"))
		qt_check(slow_edid(0, true) == UDI_STAT_NOT_RESPONDING && reg(CTRL) == DOWN && rom_works(),
			 "nobody answers, and the bus goes on");
}

/* The control register never changes: DDC is always on this bus. This memory is
 * a file, which has 512 bytes at least, so there are two of the same halves. */
static void prepare_stuck(void)
{
	uint8_t twice[512];

	images();
	chip_image[CTRL] = REQUEST | GRANTED;
	memcpy(twice, chip_image, 256);
	memcpy(twice + 256, chip_image, 256);
	qt_save("chip.img", twice, 512);
}

static void fill_stuck(void)
{
	fill_rom();
	poke_all(DISPLAY, 0, display_image, 256);
}

static void stuck(void)
{
	uint64_t began = qt_now();

	if (qt_check(qt_bound("sii9022") == 1 && mk_gio_units() == 2, "bound"))
		qt_check(edid(0, block) == UDI_STAT_HW_PROBLEM && qt_now() - began < 700000000 && rom_works(),
			 "a chip that does not take its bus back is an error, after %u ms, and the bus goes on",
			 (unsigned)((qt_now() - began) / 1000000));
}

static void nothing(void)
{
	qt_check(qt_bound("i2cbus") == 1 && qt_bound("sii9022") == 0 && mk_gio_units() == 1 && rom_works(),
		 "the driver does not bind");
}

/* ---- cases -------------------------------------------------------------------------------- */

static const struct qt_device
	vexpress_i2c = QT_VERSATILE_I2C(VEXPRESS_I2C, QT_STRING("^i2c_slave0", "sil,sii9022-tpi@39")),
	versatile_i2c = QT_VERSATILE_I2C(VERSATILE_I2C, QT_STRING("^i2c_slave0", "sil,sii9022@39"),
					 QT_STRING("^i2c_slave1", "test,rom@57"));
static const struct qt_board
	vexpress_a9 = { .name = "vexpress-a9", .qemu = "arm", .machine = "vexpress-a9", .args = QT_LIST("-audio", "none") };

#define MEMORY(address, ...) "-device", "at24c-eeprom,bus=i2c,address=" address "," __VA_ARGS__
#define SMALL(address) MEMORY(address, "rom-size=256")
#define BOARD(f) (&(const struct qt_board){ .name = "versatilepb", .qemu = "arm", .machine = "versatilepb", \
					    .args = QT_LIST("-audio", "none"), .setup = f })
#define CASE(n, f, fill, ...) \
	{ .name = n, .board = BOARD(fill), .devices = QT_DEVICES(&versatile_i2c), .run = f, \
	  .args = QT_LIST(SMALL("0x57"), __VA_ARGS__) }
const struct qt_case qt_cases[] = {
	{ .name = "board", .board = &vexpress_a9, .devices = QT_DEVICES(&vexpress_i2c), .run = board,
	  .args = QT_LIST("-trace", "sii9022_write_reg", "-trace", "sii9022_switch_mode"),
	  .guest_errors = "the trace of the chip, which the test reads" },
	CASE("chip", as_chip, fill_three, SMALL("0x39"), SMALL("0x50")),
	CASE("no-display", no_display, fill_two, SMALL("0x39")),
	{ .name = "stuck", .board = BOARD(fill_stuck), .devices = QT_DEVICES(&versatile_i2c), .prepare = prepare_stuck,
	  .run = stuck, .args = QT_LIST(SMALL("0x57"), SMALL("0x50"), "-drive", "if=none,format=raw,id=chip,file={dir}/chip.img",
					MEMORY("0x39", "rom-size=512,address-size=1,writable=off,drive=chip")) },
	CASE("wrong-chip", nothing, fill_wrong, SMALL("0x39")),
	{ .name = "no-chip", .board = BOARD(fill_rom), .devices = QT_DEVICES(&versatile_i2c), .run = nothing,
	  .args = QT_LIST(SMALL("0x57")) },
	{0}
};
