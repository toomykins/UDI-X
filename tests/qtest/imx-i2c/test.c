/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * udi_imx_i2c against the I2C controllers of five i.MX boards and of two
 * PowerPC boards. The far ends are an EEPROM whose content is a file, the
 * clock that the PowerPC boards have, and QEMU's i2c-echo, a slave with three
 * bytes of memory that refuses a fourth.
 */
#include <stdio.h>
#include <string.h>
#include <udi.h>
#include "../common/i2c/i2c_gio.h"
#include "qtest.h"
#include "mk_gio.h"

#define IADR	0x00
#define IFDR	0x04
#define I2CR	0x08
#define I2SR	0x0c
#define I2DR	0x10

/* ---- boards ------------------------------------------------------------------ */

/* Addresses and interrupts are those of the device trees. The clocks are usual
 * values. */
#define I2C(id, addr, len, irq, second, first, ...)				\
	static const struct qt_device id = {					\
		.name = #id, .compatible = { first, second },			\
		.regs = { { .base = (addr), .size = (len), .widths = 1 } },	\
		.irqs = { irq }, .attrs = { __VA_ARGS__ } }
#define IMX	"fsl,imx21-i2c"
#define MPC	"fsl-i2c"
#define HZ(n)	QT_U32("plat_clock_frequency", n)

I2C(mx6_i2c1, 0x021a0000, 0x4000, QT_LINE(36), IMX, "fsl,imx6q-i2c", HZ(66000000));
/* The bus speed, as a device tree gives it. */
I2C(mx6_i2c2, 0x021a4000, 0x4000, QT_LINE(37), IMX, "fsl,imx6q-i2c", HZ(400000));
I2C(mx6_i2c3, 0x021a8000, 0x4000, QT_LINE(38), IMX, "fsl,imx6q-i2c", {0});

I2C(mx6ul_i2c1, 0x021a0000, 0x4000, QT_LINE(36), IMX, "fsl,imx6ul-i2c", HZ(66000000));
I2C(mx6ul_i2c2, 0x021a4000, 0x4000, QT_LINE(37), IMX, "fsl,imx6ul-i2c", HZ(66000000));
I2C(mx6ul_i2c3, 0x021a8000, 0x4000, QT_LINE(38), IMX, "fsl,imx6ul-i2c", HZ(66000000));
I2C(mx6ul_i2c4, 0x021f8000, 0x4000, QT_LINE(35), IMX, "fsl,imx6ul-i2c", HZ(66000000));

I2C(mx7_i2c1, 0x30a20000, 0x10000, QT_LINE(35), IMX, "fsl,imx7d-i2c", HZ(24000000));
I2C(mx7_i2c2, 0x30a30000, 0x10000, QT_LINE(36), IMX, "fsl,imx7d-i2c", HZ(24000000));
I2C(mx7_i2c3, 0x30a40000, 0x10000, QT_LINE(37), IMX, "fsl,imx7d-i2c", HZ(24000000));
I2C(mx7_i2c4, 0x30a50000, 0x10000, QT_LINE(38), IMX, "fsl,imx7d-i2c", HZ(24000000));

I2C(mx31_i2c1, 0x43f80000, 0x4000, QT_LINE(10), IMX, "fsl,imx31-i2c", HZ(66500000));
I2C(mx31_i2c2, 0x43f98000, 0x4000, QT_LINE(4), IMX, "fsl,imx31-i2c", HZ(66500000));
I2C(mx31_i2c3, 0x43f84000, 0x4000, QT_LINE(3), IMX, "fsl,imx31-i2c", HZ(66500000));

I2C(mx25_i2c1, 0x43f80000, 0x4000, QT_LINE(3), IMX, "fsl,imx25-i2c", HZ(66500000));
I2C(mx25_i2c2, 0x43f98000, 0x4000, QT_LINE(4), IMX, "fsl,imx25-i2c", HZ(66500000));
I2C(mx25_i2c3, 0x43f84000, 0x4000, QT_LINE(10), IMX, "fsl,imx25-i2c", HZ(66500000));

/* The line of the controller itself, as QEMU's OpenPIC cannot be watched
 * while the test watches this. */
I2C(ds_i2c, 0xe0003000, 0x100, QT_LINE(0), NULL, MPC, {0});
I2C(ds_fast, 0xe0003000, 0x100, QT_LINE(0), MPC, "fsl,mpc8544-i2c", HZ(400000));
I2C(e500_i2c, 0xfe0003000, 0x100, QT_LINE(0), MPC, "fsl,mpc8544-i2c", HZ(200000000));

/* An interrupt shared with another device, which asserts it when the test
 * says so, and a chip of the same name with another clock divider. */
static bool shared_line(void);
I2C(mx6_shared, 0x021a0000, 0x4000, QT_ASSERTED(shared_line), IMX, "fsl,imx6q-i2c", {0});
I2C(mpc5200, 0xe0003000, 0x100, QT_LINE(0), MPC, "fsl,mpc5200-i2c", {0});

#define BOARD(id, qemu_, machine_, ...)						\
	static const struct qt_board id = { .name = machine_, .qemu = qemu_, .machine = machine_, \
					    .intercept = { __VA_ARGS__ } }
BOARD(sabrelite, "arm", "sabrelite", .path = "/machine/soc/a9mpcore/gic");
BOARD(mcimx6ul, "arm", "mcimx6ul-evk", .path = "/machine/soc/a7mpcore/gic");
BOARD(mcimx7d, "arm", "mcimx7d-sabre", .path = "/machine/soc/a7mpcore/gic");
BOARD(kzm, "arm", "kzm", .path = "/machine/soc/avic");
BOARD(imx25, "arm", "imx25-pdk", .path = "/machine/soc/avic");
BOARD(imx25_64, "aarch64", "imx25-pdk", .path = "/machine/soc/avic");
#define MPC_LINE .path = "/machine/unattached/device[1]", .output = "sysbus-irq"
BOARD(mpc8544ds, "ppc", "mpc8544ds", MPC_LINE);
BOARD(mpc8544ds_64, "ppc64", "mpc8544ds", MPC_LINE);
BOARD(ppce500, "ppc", "ppce500", MPC_LINE);

#define MAX	1024u		/* the longest transfer */
#define ROM	0x50
#define ROM_SIZE 4096u
#define RTC	0x68
#define ECHO	0x30		/* on the first bus, 0x31 on the second... */
#define NOTHING	0x7e		/* nobody has this address */

/* ---- transfers ------------------------------------------------------------------ */

struct xfer {
	unsigned status;
	unsigned long size;	/* of the buffer that came back */
	uint8_t data[MAX + 8];
};

static void start(int unit, int slot, unsigned long lo, unsigned out, struct xfer *x, unsigned size)
{
	if (mk_gio_start(unit, slot, I2C_GIO_OP_XFER, (unsigned long)out << 32 | lo, x->data, size))
		qt_fatal("unit %d takes no request", unit);
}

static void finish(int unit, int slot, struct xfer *x)
{
	if (!QT_WAIT(mk_gio_done(unit, slot, &x->status, &x->size), 2000))
		qt_fatal("a transfer is not completed");
}

/* Write and then read. The bytes read are in the result behind those written. */
static struct xfer *transfer(int unit, unsigned long lo, const void *out, unsigned n_out, unsigned n_in)
{
	static struct xfer x;

	memset(&x, 0xee, sizeof x);
	if (n_out)
		memcpy(x.data, out, n_out);
	start(unit, 0, lo, n_out, &x, n_out + n_in);
	finish(unit, 0, &x);
	return &x;
}

static unsigned quick(int unit, unsigned address) { return transfer(unit, address, NULL, 0, 0)->status; }

/* The client numbers the buses as they were bound. Find the one where a slave
 * answers with an interrupt of this controller. */
static int unit_of(const char *device, unsigned slave)
{
	int unit;

	for (unit = 0; unit < mk_gio_units(); unit++) {
		unsigned long before = qt_interrupts(device);

		if (quick(unit, slave) == UDI_OK && qt_interrupts(device) == before + 1)
			return unit;
	}
	qt_check(false, "a bus of %s has slave 0x%02x", device, slave);
	qt_fatal("no transfer raises an interrupt of %s", device);
}

static unsigned reg(const struct qt_device *d, unsigned offset)
{
	return (unsigned)qt_read(d->regs[0].base + offset, 1, QT_LITTLE);
}

/* ---- the EEPROM ------------------------------------------------------------------- */

static uint8_t rom[ROM_SIZE];

static void prepare_rom(void)
{
	static const struct { unsigned at, count; } blocks[] = { { 0x100, 1 }, { 0x200, 2 }, { 0x300, 32 }, { 0x400, 0 },
								 { 0x500, 33 }, { 0x600, 255 } };
	unsigned i;

	qt_pattern(rom, sizeof rom, 11);
	for (i = 0; i < 6; i++)
		rom[blocks[i].at] = (uint8_t)blocks[i].count;
	rom[0x7ff] ^= qt_fault("changed-image");
	qt_save("rom.img", rom, sizeof rom);
	rom[0x7ff] ^= qt_fault("changed-image");
}

static bool rom_reads(int unit, unsigned at, unsigned size)
{
	const uint8_t pointer[2] = { (uint8_t)(at >> 8), (uint8_t)at };
	const struct xfer *x = transfer(unit, ROM, pointer, 2, size);

	return x->status == UDI_OK && x->size == 2 + size && !memcmp(x->data, pointer, 2) &&
	       !memcmp(x->data + 2, rom + at, size) && x->data[2 + size] == 0xee;
}

static bool rom_writes(int unit, unsigned at, unsigned size, unsigned seed)
{
	uint8_t data[MAX];
	struct xfer *x;

	data[0] = (uint8_t)(at >> 8);
	data[1] = (uint8_t)at;
	qt_pattern(data + 2, size, seed);
	memcpy(rom + at, data + 2, size);
	if (qt_fault("changed-write"))
		data[2 + size / 2] ^= 0x20;
	x = transfer(unit, ROM, data, 2 + size, 0);
	return x->status == UDI_OK && x->size == 2 + size;
}

static bool image_matches(void)
{
	uint8_t image[ROM_SIZE];

	qt_qemu_finish();
	qt_load("rom.img", 0, image, sizeof image);
	return !memcmp(image, rom, sizeof image);
}

/* A read whose length the slave gives. */
static struct xfer *block_read(int unit, unsigned at)
{
	const uint8_t pointer[2] = { (uint8_t)(at >> 8), (uint8_t)at };

	return transfer(unit, ROM | I2C_GIO_COUNTED, pointer, 2, 1 + I2C_GIO_BLOCK_MAX);
}

static void eeprom(int unit, const struct qt_device *device)
{
	static const unsigned sizes[] = { 1, 2, 3, 17, 256, MAX - 2 };
	unsigned i, at, ok, n;
	unsigned long before;
	struct xfer *x;

	qt_check(mk_gio_size(unit) == MAX, "transfers of up to %lu bytes", mk_gio_size(unit));
	for (i = 0; i < 6; i++)
		qt_check(rom_reads(unit, 0x7f0 - i, sizes[i]), "read %u bytes at 0x%x", sizes[i], 0x7f0 - i);
	for (at = ok = 0; at < ROM_SIZE; at += 512)
		ok += rom_reads(unit, at, 512);
	qt_check(ok == ROM_SIZE / 512, "the whole EEPROM is as in the file");
	/* The pointer is now back at 0. */
	x = transfer(unit, ROM, NULL, 0, 1);
	qt_check(x->status == UDI_OK && x->size == 1 && x->data[0] == rom[0], "1 byte without a write before");
	x = transfer(unit, ROM, NULL, 0, MAX);
	qt_check(x->status == UDI_OK && x->size == MAX && !memcmp(x->data, rom + 1, MAX), "%u bytes after it", MAX);

	before = qt_interrupts(device->name);
	rom_reads(unit, 0, 100);
	/* address, 2 bytes, address, 100 bytes */
	qt_check(qt_interrupts(device->name) - before == 104, "one interrupt for each byte on the bus: %lu",
		 qt_interrupts(device->name) - before);

	for (i = 0, at = 0x801; i < 6; at += sizes[i++])
		qt_check(rom_writes(unit, at, sizes[i], 20 + i) && image_matches(), "write %u bytes at 0x%x, and nothing else",
			 sizes[i], at);
	qt_check(rom_reads(unit, 0x800, 1000), "read them back");

	for (at = 0x100; at <= 0x300; at += 0x100) {
		n = rom[at];
		x = block_read(unit, at);
		qt_check(x->status == UDI_OK && x->size == 3 + n && !memcmp(x->data + 2, rom + at, 1 + n),
			 "a block of %u bytes, counted by the slave", n);
	}
	transfer(unit, ROM, "\2", 2, 0);
	x = transfer(unit, ROM | I2C_GIO_COUNTED, NULL, 0, 1 + I2C_GIO_BLOCK_MAX);
	qt_check(x->status == UDI_OK && x->size == 3 && !memcmp(x->data, rom + 0x200, 3), "a block without a write before");
	for (; at <= 0x600; at += 0x100) {
		x = block_read(unit, at);
		qt_check(x->status == UDI_STAT_DATA_ERROR, "a count of %u is an error", rom[at]);
		qt_check(rom_reads(unit, at, 4), "the bus works after it");
	}
	/* Enabled, neither master nor interrupts. The bus is free. */
	qt_check(reg(device, I2CR) == 0x80 && !(reg(device, I2SR) & 0x32), "the controller is idle");
}

/* ---- other slaves, and requests that fail --------------------------------------------- */

static void echo(int unit, unsigned address)
{
	const struct xfer *x = transfer(unit, address, "\x12\xa5\xff", 3, 3);

	qt_check(x->status == UDI_OK && !memcmp(x->data + 3, "\x12\xa5\xff", 3), "slave 0x%02x echoes three bytes", address);
	x = transfer(unit, address, "\x12\xa5\xff\x01\x02", 5, 0);
	qt_check(x->status == UDI_STAT_NOT_RESPONDING, "and refuses a fourth (status %u)", x->status);
	x = transfer(unit, address, "\x55", 1, 1);
	qt_check(x->status == UDI_OK && x->data[1] == 0x55, "the bus works after it");
}

static void requests(int unit, const struct qt_device *device)
{
	static struct xfer x[MK_GIO_SLOTS];
	unsigned i, n[2] = { 0 };
	unsigned long before;
	uint64_t since;

	x[0] = *transfer(unit, NOTHING, "abc", 3, 0);
	x[1] = *transfer(unit, NOTHING, NULL, 0, 5);
	since = qt_now();
	x[2] = *transfer(unit, NOTHING, "a", 1, 5);
	since = (qt_now() - since) / 1000;
	qt_check(x[0].status == UDI_STAT_NOT_RESPONDING && x[1].status == UDI_STAT_NOT_RESPONDING &&
		 x[2].status == UDI_STAT_NOT_RESPONDING && since < 12000, "nobody answers at 0x%02x, known after %u us", NOTHING,
		 (unsigned)since);

	/* One runs and eight wait. Three are too many. */
	for (i = 0; i < MK_GIO_SLOTS; i++) {
		memcpy(x[i].data, (uint8_t[]){ (uint8_t)(i >> 4), (uint8_t)(i << 4) }, 2);
		start(unit, (int)i, ROM, 2, &x[i], 2 + 16);
	}
	for (i = 0; i < MK_GIO_SLOTS; i++) {
		finish(unit, (int)i, &x[i]);
		n[0] += x[i].status == UDI_OK && !memcmp(x[i].data + 2, rom + 16 * i, 16);
		n[1] += x[i].status == UDI_STAT_BUSY;
	}
	qt_check(n[0] + n[1] == MK_GIO_SLOTS && n[0] >= 1 + I2C_GIO_QUEUE, "of %d requests %u are served and %u refused",
		 MK_GIO_SLOTS, n[0], n[1]);

	before = qt_interrupts(device->name);
	qt_check(transfer(unit, 0x80 | ROM, "a", 1, 0)->status == UDI_STAT_NOT_UNDERSTOOD &&
		 transfer(unit, 0x20000 | ROM, "a", 1, 0)->status == UDI_STAT_NOT_UNDERSTOOD, "a wrong address is refused");
	start(unit, 0, ROM, 5, &x[0], 4);
	finish(unit, 0, &x[0]);
	qt_check(x[0].status == UDI_STAT_NOT_UNDERSTOOD &&
		 transfer(unit, ROM, NULL, 0, MAX + 1)->status == UDI_STAT_NOT_UNDERSTOOD &&
		 transfer(unit, ROM | I2C_GIO_COUNTED, "a", 1, 32)->status == UDI_STAT_NOT_UNDERSTOOD,
		 "so are three wrong sizes");
	qt_check(mk_gio(unit, UDI_GIO_OP_READ, ROM, x[0].data, 4, 1000) == UDI_STAT_NOT_SUPPORTED, "and another operation");
	qt_check(reg(device, IADR) == 0xfe && quick(unit, 0x7f) == UDI_STAT_NOT_SUPPORTED, "and the controller's own address");
	qt_check(qt_interrupts(device->name) == before, "without anything on the bus");
}

static void divider(const struct qt_device *device, unsigned value, const char *what)
{
	unsigned got = reg(device, IFDR);

	qt_check(got == value, "%s: divider code 0x%02x, %s", device->name, got, what);
}

/* ---- a whole i.MX board ----------------------------------------------------------------- */

/* The EEPROM is on the last bus, and there is an i2c-echo on each. */
static void imx_board(unsigned long clock_code)
{
	const struct qt_device *const *d = qt_case->devices;
	unsigned n, i, address, wrong = 0;
	static struct xfer x[4];
	int unit[4] = { 0 };

	for (n = 0; d[n]; n++)
		;
	qt_check(qt_bound("imx_i2c") == n && mk_gio_units() == (int)n, "%u controllers and their clients are bound",
		 qt_bound("imx_i2c"));
	for (i = 0; i < n; i++) {
		unit[i] = unit_of(d[i]->name, ECHO + i);
		if (clock_code)
			divider(d[i], (unsigned)clock_code, "100 kHz at most");
		echo(unit[i], ECHO + i);
		/* Below 8 and above 0x77 are reserved addresses. */
		for (address = 8, wrong = 0; address < 0x78; address++)
			wrong += (quick(unit[i], address) == UDI_OK) !=
				 (address == ECHO + i || (address == ROM && i == n - 1));
		qt_check(!wrong, "nobody else is on the bus of %s", d[i]->name);
	}
	eeprom(unit[n - 1], d[n - 1]);
	requests(unit[n - 1], d[n - 1]);

	/* One request on each bus at the same time. */
	for (i = 0; i < n; i++) {
		memcpy(x[i].data, (uint8_t[]){ 6, (uint8_t)i }, 2);
		if (i == n - 1)
			start(unit[i], 0, ROM, 2, &x[i], 2 + 200);
		else
			start(unit[i], 0, ECHO + i, 2, &x[i], 2 + 2);
	}
	for (i = 0, wrong = 0; i < n; i++) {
		finish(unit[i], 0, &x[i]);
		wrong += x[i].status != UDI_OK ||
			 (i == n - 1 ? memcmp(x[i].data + 2, rom + 0x600 + i, 200) : memcmp(x[i].data + 2, x[i].data, 2));
	}
	qt_check(!wrong, "%u buses at once do not disturb each other", n);
	qt_unbind("imx_i2c");
	for (i = 0, wrong = 0; i < n; i++)
		wrong += reg(d[i], I2CR) != 0;
	qt_check(!wrong && image_matches(), "the controllers are switched off");
}

static void on_sabrelite(void)
{
	divider(&mx6_i2c1, 0x16, "66 MHz / 768");
	divider(&mx6_i2c2, 0x0e, "346 kHz for 400 kHz and an unknown clock");
	divider(&mx6_i2c3, 0x16, "100 kHz at most, for an unknown clock");
	imx_board(0);
}
static void on_24_mhz(void) { imx_board(0x0f); }	/* 24 MHz / 240 */
static void on_66_mhz(void) { imx_board(0x16); }	/* 66.5 MHz / 768 */

/* ---- a PowerPC board, with a clock on the bus --------------------------------------------- */

/* Seconds, minutes, hours, day of the week, day, month and year, in BCD. */
static bool rtc_reads(int unit, const char *time)
{
	const struct xfer *x = transfer(unit, RTC, "\0", 1, 7);
	char got[32];

	snprintf(got, sizeof got, "20%02x-%02x-%02x %02x:%02x:%02x", x->data[7], x->data[6], x->data[5], x->data[3], x->data[2],
		 x->data[1]);
	return qt_check(x->status == UDI_OK && x->size == 8 && !strcmp(got, time), "the clock says %s", got);
}

static void mpc_board(unsigned code, const char *speed)
{
	const struct qt_device *device = qt_case->devices[0];
	unsigned address, wrong = 0;
	uint8_t nvram[57];
	struct xfer *x;
	int unit;

	/* From -rtc, and just started. */
	rtc_reads(0, qt_fault("other-time") ? "2026-12-31 23:59:51" : "2026-12-31 23:59:50");
	qt_check(qt_bound("imx_i2c") == 1 && mk_gio_units() == 1, "the controller and its client are bound");
	unit = unit_of(device->name, ECHO);
	divider(device, code, speed);
	echo(unit, ECHO);
	for (address = 8; address < 0x78; address++)
		wrong += (quick(unit, address) == UDI_OK) != (address == ECHO || address == ROM || address == RTC);
	qt_check(!wrong, "only the three slaves answer to a Quick Command");
	eeprom(unit, device);
	requests(unit, device);

	/* Setting the clock is not checked: QEMU counts the time since the
	 * setting with the host's clock, and otherwise with the virtual one. */
	if (qt_now() < 13500000000)
		qt_run((13500000000 - qt_now()) / 1000);
	rtc_reads(unit, "2027-01-01 00:00:03");
	nvram[0] = 8;
	qt_pattern(nvram + 1, 56, 3);
	x = transfer(unit, RTC, nvram, 57, 0);
	wrong = x->status != UDI_OK;
	x = transfer(unit, RTC, nvram, 1, 56);
	qt_check(!wrong && x->status == UDI_OK && !memcmp(x->data + 1, nvram + 1, 56), "its memory keeps 56 bytes");
	qt_unbind("imx_i2c");
	qt_check(reg(device, I2CR) == 0 && image_matches(), "the controller is switched off");
}

static void on_mpc8544ds(void) { mpc_board(0x32, "333 MHz / 3584"); }
static void on_mpc8544ds_fast(void) { mpc_board(0x2a, "333 MHz / 896, 400 kHz at most"); }
static void on_ppce500(void) { mpc_board(0x2f, "200 MHz / 2048"); }

/* A relative that the driver does not know how to drive. */
static void refused(void)
{
	qt_check(mk_gio_units() == 0 && reg(&mpc5200, I2CR) == 0, "an MPC5200's controller is refused, and not touched");
}

/* ---- errors, injected or caused by the test ------------------------------------------------- */

/*
 * The status register is read once to see that the bus is free, once to clear
 * the flags, then until the START is out, and once more. The interrupt handler
 * reads it twice, the end of a transfer 20 times in 0.1 ms, once more and then
 * once in a ms.
 */
#define START_READS	4
#define HANDLER_READS	2
#define STOP_READS	21

/* A write whose first interrupt sees this status, count reads long. */
static unsigned answered(int unit, unsigned status, unsigned count)
{
	static struct xfer x;

	memcpy(x.data, "\0", 2);
	qt_hold_interrupts(true);
	start(unit, 0, ROM, 2, &x, 2);
	qt_run(1000);
	qt_inject(qt_case->devices[0]->name, 0, I2SR, status, count);
	qt_hold_interrupts(false);
	finish(unit, 0, &x);
	return x.status;
}

/* Let one interrupt through, and the driver work until the next one. */
static void one_interrupt(void)
{
	const char *name = qt_case->devices[0]->name;
	unsigned long before = qt_interrupts(name);
	unsigned i;

	qt_hold_interrupts(false);
	for (i = 0; i < 100 && qt_interrupts(name) == before; i++)
		qt_poll();
	qt_hold_interrupts(true);
	if (qt_interrupts(name) != before + 1)
		qt_fatal("%lu interrupts instead of one", qt_interrupts(name) - before);
	qt_run(1000);
}

/* A read whose last interrupt sees this status. */
static unsigned answered_last(int unit, unsigned status, unsigned size, struct xfer *x)
{
	unsigned i;

	qt_hold_interrupts(true);
	start(unit, 0, ROM, 0, x, size);
	qt_run(1000);
	for (i = 0; i < size; i++)		/* the address, and all but one */
		one_interrupt();
	qt_inject(qt_case->devices[0]->name, 0, I2SR, status, HANDLER_READS);
	qt_hold_interrupts(false);
	finish(unit, 0, x);
	return x->status;
}

static unsigned ms_since(uint64_t since) { return (unsigned)((qt_now() - since) / 1000000); }

static void errors(void)
{
	static const struct { unsigned stat, status; const char *what; } bad[] = {
		/* As a chip does it, and at once. */
		{ 0xa3, UDI_STAT_NOT_RESPONDING, "a refused address with an interrupt" },
		{ 0x92, UDI_STAT_ABORTED, "a lost arbitration" }, { 0x82, UDI_STAT_HW_PROBLEM, "a bus that is free too early" },
	};
	const struct qt_device *device = qt_case->devices[0];
	const char *name = device->name;
	static struct xfer x[3];
	unsigned i, status, ms;
	uint64_t since;
	int unit = unit_of(name, ROM);

	for (i = 0; i < 3; i++) {
		since = qt_now();
		status = answered(unit, bad[i].stat, 1);
		qt_check(status == bad[i].status && !qt_injections_left() && ms_since(since) < 4, "%s gives status %u", bad[i].what,
			 status);
		qt_check(rom_reads(unit, 0x20 * i, 300), "the next transfer is good");
	}

	/* The PowerPC chips make the STOP by themselves after a byte that they
	 * do not acknowledge, so the bus may be free when the last byte's
	 * interrupt comes. */
	transfer(unit, ROM, "\1", 2, 0);
	for (i = 1; i <= 2; i++) {
		x[0].status = answered_last(unit, 0x82, i, &x[0]);
		qt_check(x[0].status == UDI_OK && !qt_injections_left() && !memcmp(x[0].data, rom + 0xff + i, i),
			 "%u bytes are good if the STOP comes by itself", i);
	}
	qt_check(rom_reads(unit, 0, 300), "the next transfer is good");

	/* Another master is faster, or has the bus for a while, or for ever. */
	qt_inject(name, 0, I2SR, 0x91, START_READS);
	status = quick(unit, ROM);
	qt_check(status == UDI_STAT_ABORTED && !qt_injections_left(), "an arbitration lost at the START gives status %u", status);
	qt_check(rom_reads(unit, 0, 300), "the next transfer is good");
	qt_inject(name, 0, I2SR, 0xa1, 12);
	since = qt_now();
	qt_check(rom_reads(unit, 0, 300) && !qt_injections_left(), "a transfer waits until the bus is free");
	ms = ms_since(since);
	qt_check(ms >= 12 && ms <= 30, "for %u ms", ms);
	qt_inject(name, 0, I2SR, 0xa1, 1000);
	since = qt_now();
	status = quick(unit, ROM);
	ms = ms_since(since);
	qt_check(status == UDI_STAT_TIMEOUT && ms >= 50 && ms <= 110, "but gives up after %u ms", ms);
	qt_inject(name, 0, I2SR, 0, 0);
	qt_check(rom_reads(unit, 0, 300), "the next transfer is good");
	/* No START: 20 looks at the bus instead of one. */
	qt_inject(name, 0, I2SR, 0x81, START_READS + 19);
	status = quick(unit, ROM);
	qt_check(status == UDI_STAT_TIMEOUT && !qt_injections_left(), "a START that does not happen gives status %u", status);
	qt_check(rom_reads(unit, 0, 300), "the next transfer is good");

	/* A slave holds the clock before the STOP. The address and two bytes
	 * have an interrupt each, which see the same status. */
	since = qt_now();
	status = answered(unit, 0xa2, 3 * HANDLER_READS + STOP_READS + 12);
	ms = ms_since(since);
	qt_check(status == UDI_OK && !qt_injections_left() && ms >= 12 && ms <= 30, "a STOP that takes %u ms is waited for", ms);
	qt_check(rom_reads(unit, 0, 300), "the next transfer is good");
	since = qt_now();
	status = answered(unit, 0xa2, 1000);
	ms = ms_since(since);
	qt_check(status == UDI_STAT_TIMEOUT && ms >= 50 && ms <= 110, "an endless STOP gives status %u after %u ms", status, ms);
	qt_inject(name, 0, I2SR, 0, 0);
	qt_check(rom_reads(unit, 0, 300), "the next transfer is good");

	/* As when a slave holds the clock. */
	qt_hold_interrupts(true);
	since = qt_now();
	status = transfer(unit, ROM, "\0", 2, 16)->status;
	ms = ms_since(since);
	qt_check(status == UDI_STAT_TIMEOUT && ms >= 50 && ms <= 110, "a transfer without progress ends after %u ms", ms);
	qt_hold_interrupts(false);
	qt_run(5000);
	qt_check(rom_reads(unit, 0x123, 300), "the next transfer is good");

	/* Unbind with one on the bus and two in the queue. */
	qt_hold_interrupts(true);
	for (i = 0; i < 3; i++) {
		memcpy(x[i].data, "\0", 2);
		start(unit, (int)i, ROM, 2, &x[i], 2 + 16);
	}
	qt_run(1000);
	qt_check(!mk_gio_done(unit, 0, &status, NULL), "requests are outstanding");
	qt_unbind_start("imx_i2c");
	qt_run(3000);
	for (i = 0; i < 3; i++)
		qt_check(mk_gio_done(unit, (int)i, &x[i].status, NULL) && x[i].status == UDI_STAT_TERMINATED,
			 "unbinding returns request %u", i);
	qt_check(!qt_unbound(), "the driver still waits for the bus");
	qt_check(QT_WAIT(qt_unbound(), 200), "but not for ever");
	qt_hold_interrupts(false);
	qt_check(reg(device, I2CR) == 0, "the controller is switched off");

	/* The same while the driver waits for a free bus. */
	qt_rescan();
	qt_check(mk_gio_units() == 1, "bound again");
	qt_inject(name, 0, I2SR, 0xa1, 1000);
	start(0, 0, ROM, 2, &x[0], 2 + 16);
	qt_run(5000);
	since = qt_now();
	qt_unbind_start("imx_i2c");
	qt_check(QT_WAIT(qt_unbound(), 5) && mk_gio_done(0, 0, &x[0].status, NULL) && x[0].status == UDI_STAT_TERMINATED,
		 "unbinding does not wait for another master");
	qt_inject(name, 0, I2SR, 0, 0);

	/* A gated clock: registers do not keep what is written. */
	qt_inject(name, 0, IFDR, 0, 1);
	qt_rescan();
	qt_check(!qt_injections_left() && mk_gio_units() == 0, "a controller without clock is refused");
	qt_rescan();
	qt_check(qt_bound("imx_i2c") == 1 && mk_gio_units() == 1 && rom_reads(0, 0, 300) && image_matches(),
		 "bound again, it works");
	qt_unbind("imx_i2c");
}

/* ---- a shared interrupt ------------------------------------------------------------------------ */

static bool other_device;
static bool shared_line(void)
{
	return other_device || ((reg(&mx6_shared, I2CR) & 0xc0) == 0xc0 && (reg(&mx6_shared, I2SR) & 0x02));
}

static bool left_alone(void)
{
	other_device = true;
	qt_poll();
	other_device = false;
	return qt_unclaimed() > 0;
}

static void shared(void)
{
	int unit = unit_of("mx6_shared", ROM);
	static struct xfer x;

	qt_check(rom_reads(unit, 0, 300) && !qt_unclaimed(), "the driver claims its own interrupts");
	qt_check(left_alone(), "it leaves those of another device alone when idle");
	/* A refused address, which the model does without an interrupt. */
	start(unit, 0, NOTHING, 0, &x, 0);
	qt_run(1000);
	qt_check(reg(&mx6_shared, I2CR) == 0xf0 && left_alone(), "and while it waits for its own");
	finish(unit, 0, &x);
	qt_check(x.status == UDI_STAT_NOT_RESPONDING && rom_reads(unit, 0, 300) && !qt_unclaimed(), "and works after them");
	qt_unbind("imx_i2c");
}

/* ---- what the model does not check --------------------------------------------------------------- */

/*
 * The model neither minds a missing negative acknowledge nor a wrong order of
 * STOP and the last read. So compare the accesses to the control and data
 * registers, from QEMU's trace, with those that a chip needs.
 */
struct access { char kind; uint8_t offset, value; };

static unsigned traced(struct access *a, unsigned max)
{
	char line[256], *at;
	FILE *f = fopen(qt_path("guest-errors.log"), "r");
	unsigned n = 0;
	unsigned long long address, value;
	uint64_t base = qt_case->devices[0]->regs[0].base;

	if (!f)
		qt_fatal("there is no trace");
	while (fgets(line, sizeof line, f)) {
		bool write = strstr(line, "memory_region_ops_write") != NULL;

		if (!(at = strstr(line, " addr 0x")) || sscanf(at, " addr %llx value %llx", &address, &value) != 2)
			continue;
		if (n < max && (address == base + I2DR || (write && address == base + I2CR)))
			a[n++] = (struct access){ write ? 'w' : 'r', (uint8_t)(address - base), (uint8_t)value };
	}
	fclose(f);
	return n;
}

/* The first read of a transfer returns an old value, which does not count. */
static void sequence(const struct access *want, unsigned n_want, unsigned from, const char *what)
{
	static struct access got[4096];
	unsigned n, i, wrong = 0;
	bool first = true;

	qt_qemu_finish();
	n = traced(got, 4096) - from;
	for (i = 0; i < n && i < n_want; i++) {
		const struct access *g = &got[from + i];
		bool old = g->kind == 'r' && first;

		if (g->kind == 'r')
			first = false;
		wrong += g->kind != want[i].kind || g->offset != want[i].offset || (!old && g->value != want[i].value);
	}
	qt_check(n == n_want && !wrong, "%s: %u accesses in the right order", what, n);
	for (i = 0; i < n && (wrong || n != n_want); i++)
		qt_log("%c 0x%02x 0x%02x", got[from + i].kind, got[from + i].offset, got[from + i].value);
}

static unsigned mark(void)
{
	static struct access a[4096];

	qt_qemu_finish();
	return traced(a, 4096);
}

#define W(offset, value)	{ 'w', offset, value }
#define R(value)		{ 'r', I2DR, value }
/* START, the address, the pointer's two bytes, START and the address again. The
 * control register: on 80, interrupts 40, master 20, transmit 10, no
 * acknowledge 08, START again 04. */
#define POINTER(hi, lo) W(I2CR, 0xb0), W(I2CR, 0xf0), W(I2DR, 0xa0), W(I2DR, hi), W(I2DR, lo), W(I2CR, 0xf4), W(I2DR, 0xa1)
#define COUNT(a)		(sizeof (a) / sizeof *(a))

static void order(void)
{
	const uint8_t *r = rom + 0x700;
	const struct access one[] = { POINTER(7, 0), W(I2CR, 0xe8), R(0), W(I2CR, 0x80), R(r[0]) },
		two[] = { POINTER(7, 0), W(I2CR, 0xe0), R(0), W(I2CR, 0xe8), R(r[0]), W(I2CR, 0x80), R(r[1]) },
		three[] = { POINTER(7, 0), W(I2CR, 0xe0), R(0), W(I2CR, 0xe0), R(r[0]), W(I2CR, 0xe8), R(r[1]),
			    W(I2CR, 0x80), R(r[2]) },
		/* The count of 1 is read, and then the byte that is already on
		 * its way becomes the last. So it does for a count of 33. */
		block1[] = { POINTER(1, 0), W(I2CR, 0xe0), R(0), W(I2CR, 0xe0), R(1), W(I2CR, 0xe8), W(I2CR, 0x80),
			     R(rom[0x101]) },
		block2[] = { POINTER(2, 0), W(I2CR, 0xe0), R(0), W(I2CR, 0xe0), R(2), W(I2CR, 0xe8), R(rom[0x201]),
			     W(I2CR, 0x80), R(rom[0x202]) },
		block33[] = { POINTER(5, 0), W(I2CR, 0xe0), R(0), W(I2CR, 0xe0), R(33), W(I2CR, 0xe8), W(I2CR, 0x80),
			      R(rom[0x501]) },
		none[] = { W(I2CR, 0xb0), W(I2CR, 0xf0), W(I2DR, 0xa0), W(I2CR, 0x80) };
	int unit = unit_of(qt_case->devices[0]->name, ROM);
	unsigned from;
	bool ok;

#define TRY(call, want, what) (from = mark(), ok = (call), qt_check(ok, what " succeeds"), \
			       sequence(want, COUNT(want), from, what))
	TRY(quick(unit, ROM) == UDI_OK, none, "Quick Command");
	TRY(rom_reads(unit, 0x700, 1), one, "one byte");
	TRY(rom_reads(unit, 0x700, 2), two, "two bytes");
	TRY(rom_reads(unit, 0x700, 3), three, "three bytes");
	TRY(block_read(unit, 0x100)->status == UDI_OK, block1, "a block of one");
	TRY(block_read(unit, 0x200)->status == UDI_OK, block2, "a block of two");
	TRY(block_read(unit, 0x500)->status == UDI_STAT_DATA_ERROR, block33, "refusing a block of 33");
	qt_unbind("imx_i2c");
}

/* ---- cases --------------------------------------------------------------------------------------- */

#define DRIVE "-drive", "if=none,id=rom,format=raw,file={dir}/rom.img"
#define ROM_ON(bus) DRIVE, "-device", "at24c-eeprom,bus=" bus ",address=0x50,rom-size=4096,drive=rom"
#define ECHO_ON(bus, address) "-device", "i2c-echo,bus=" bus ",address=" address
#define THREE QT_LIST(ROM_ON("i2c-bus.2"), ECHO_ON("i2c-bus.0", "0x30"), ECHO_ON("i2c-bus.1", "0x31"), \
		      ECHO_ON("i2c-bus.2", "0x32"))
#define FOUR QT_LIST(ROM_ON("i2c-bus.3"), ECHO_ON("i2c-bus.0", "0x30"), ECHO_ON("i2c-bus.1", "0x31"), \
		     ECHO_ON("i2c-bus.2", "0x32"), ECHO_ON("i2c-bus.3", "0x33"))
#define PPC QT_LIST(ROM_ON("i2c"), ECHO_ON("i2c", "0x30"), "-rtc", "base=2026-12-31T23:59:50,clock=vm")
#define TRACE "-trace", "memory_region_ops_write", "-trace", "memory_region_ops_read"
#define CASE(n, b, r, a, ...) { .name = n, .board = &b, .devices = QT_DEVICES(__VA_ARGS__), .prepare = prepare_rom, \
				.run = r, .args = a }
#define TRACED(n, b, bus, d) { .name = n, .board = &b, .devices = QT_DEVICES(&d), .prepare = prepare_rom, \
			       .run = order, .args = QT_LIST(ROM_ON(bus), TRACE), \
			       .guest_errors = "the trace of register accesses" }

const struct qt_case qt_cases[] = {
	CASE("sabrelite", sabrelite, on_sabrelite, THREE, &mx6_i2c1, &mx6_i2c2, &mx6_i2c3),
	CASE("mcimx6ul", mcimx6ul, on_66_mhz, FOUR, &mx6ul_i2c1, &mx6ul_i2c2, &mx6ul_i2c3, &mx6ul_i2c4),
	CASE("mcimx7d", mcimx7d, on_24_mhz, FOUR, &mx7_i2c1, &mx7_i2c2, &mx7_i2c3, &mx7_i2c4),
	CASE("kzm", kzm, on_66_mhz, THREE, &mx31_i2c1, &mx31_i2c2, &mx31_i2c3),
	CASE("imx25", imx25, on_66_mhz, THREE, &mx25_i2c1, &mx25_i2c2, &mx25_i2c3),
	CASE("imx25-aarch64", imx25_64, on_66_mhz, THREE, &mx25_i2c1, &mx25_i2c2, &mx25_i2c3),
	CASE("mpc8544ds", mpc8544ds, on_mpc8544ds, PPC, &ds_i2c),
	CASE("mpc8544ds-ppc64", mpc8544ds_64, on_mpc8544ds_fast, PPC, &ds_fast),
	CASE("ppce500", ppce500, on_ppce500, PPC, &e500_i2c),
	CASE("mpc5200", mpc8544ds, refused, NULL, &mpc5200),
	CASE("errors-imx", sabrelite, errors, QT_LIST(ROM_ON("i2c-bus.0")), &mx6_i2c1),
	CASE("errors-mpc", mpc8544ds, errors, QT_LIST(ROM_ON("i2c")), &ds_i2c),
	CASE("shared", sabrelite, shared, QT_LIST(ROM_ON("i2c-bus.0")), &mx6_shared),
	TRACED("order-imx", sabrelite, "i2c-bus.0", mx6_i2c1),
	TRACED("order-mpc", mpc8544ds, "i2c", ds_i2c),
	{0}
};
