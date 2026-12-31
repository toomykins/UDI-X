/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * The I2C controllers of ref405ep and sam460ex, with EEPROMs whose image files
 * show what was written, and with the slaves that sam460ex has itself.
 */
#include "../common/i2c/i2c_gio.h"
#include "ppc.h"

#define EXTSTS		0x09
#define STS		0x08
#define  STS_ERR	0x04
#define  STS_PT		0x01
#define CNTL		0x06
#define XFRCNT		0x0e
#define CLKDIV		0x0c
#define XTCNTLSS	0x0f

/* What the driver writes to CNTL */
static uint8_t control[600];
static unsigned n_control;
static unsigned resets;
static void watch(uint32_t offset, uint8_t *bytes, unsigned width, bool write)
{
	(void)width;
	if (write && offset == CNTL && n_control < sizeof control)
		control[n_control++] = bytes[0];
	if (write && offset == XTCNTLSS && (bytes[0] & 1))
		resets++;
}

#define IIC(id, address, size_, line, clock) \
	const struct qt_device id = { \
		.name = #id, .compatible = { "ibm,iic-405ep", "ibm,iic" }, \
		.regs = { { .base = address, .size = size_, .widths = 1, .extra = watch } }, \
		.irqs = { QT_LINE(line) }, .attrs = { QT_U32("plat_clock_frequency", clock) } }
IIC(iic_405, 0xef600500, 0x11, 2, 33333333);
IIC(iic_460_0, 0x4ef600700ull, 0x12, 2, 115000000);
IIC(iic_460_1, 0x4ef600800ull, 0x12, 3, 115000000);
/* 20 MHz is the least. */
IIC(iic_slow, 0xef600500, 0x11, 2, 19999999);
const struct qt_device iic_no_clock = {
	.name = "iic_no_clock", .compatible = { "ibm,iic" },
	.regs = { { .base = 0xef600500, .size = 0x11, .widths = 1 } }, .irqs = { QT_LINE(2) },
};

#define NAME	(qt_case->devices[0]->name)
static uint8_t reg(unsigned r) { return (uint8_t)qt_read(qt_case->devices[0]->regs[0].base + r, 1, QT_BIG); }

/* ---- transfers ---------------------------------------------------------------- */

#define ROM	4096u
#define MAX	1024u
static uint8_t rom[2][ROM], file[ROM];
static const unsigned address[2] = { 0x51, 0x41 };

void iic_images(void)
{
	qt_pattern(rom[0], ROM, 0x405);
	qt_pattern(rom[1], ROM, 0x460);
	qt_save("a", rom[0], ROM);
	qt_save("b", rom[1], ROM);
}

static uint8_t data[MAX + 8];

static unsigned transfer(uint32_t lo, unsigned out, unsigned in)
{
	return request(I2C_GIO_OP_XFER, lo, out, data, out + in);
}

static bool read_rom(unsigned which, unsigned at, unsigned size)
{
	unsigned status, i;

	memset(data, 0xee, sizeof data);
	data[0] = (uint8_t)(at >> 8);
	data[1] = (uint8_t)at;
	status = transfer(address[which], 2, size);
	for (i = 0; i < size && data[2 + i] == rom[which][(at + i) % ROM]; i++)
		;
	if (status != UDI_OK || i != size || data[2 + size] != 0xee)
		qt_log("%u bytes at %u of 0x%02x: status %u, %u are right", size, at, address[which], status, i);
	return status == UDI_OK && i == size && data[2 + size] == 0xee;
}

static bool write_rom(unsigned which, unsigned at, unsigned size, unsigned seed)
{
	unsigned i, status;

	qt_pattern(data + 2, size, seed);
	data[0] = (uint8_t)(at >> 8);
	data[1] = (uint8_t)at;
	for (i = 0; i < size; i++)
		rom[which][(at + i) % ROM] = data[2 + i];
	status = transfer(address[which], 2 + size, 0);
	if (status != UDI_OK)
		qt_log("a write of %u bytes at %u to 0x%02x: status %u", size, at, address[which], status);
	return status == UDI_OK;
}

static bool images_right(void)
{
	static const char *const name[2] = { "a", "b" };
	uint8_t bit = rom[0][77] ^ 0x20;
	unsigned i, n = 0;

	qt_qemu_finish();
	if (qt_fault("changed-image"))
		qt_patch("a", 77, &bit, 1);
	for (i = 0; i < 2; i++) {
		qt_load(name[i], 0, file, ROM);
		n += !memcmp(file, rom[i], ROM);
	}
	return n == 2;
}

/* The transfers that the controller is told to do */
static bool controls(const uint8_t *want, unsigned n)
{
	unsigned i;

	if (n_control == n && !memcmp(control, want, n))
		return true;
	for (i = 0; i < n_control; i++)
		qt_log("CNTL %u: 0x%02x", i, control[i]);
	return false;
}

void iic_transfers(void)
{
	static const unsigned sizes[] = { 1, 2, 3, 4, 5, 6, 7, 8, 9, 31, 32, 33, 255, 256, 257, 1021, 1022 };
	unsigned i, n, w, count = sizeof sizes / sizeof sizes[0];
	uint64_t start;
	unsigned long before;

	if (!bound("at first"))
		return;
	qt_check(mk_gio_size(0) == MAX && reg(CLKDIV) == (qt_case->devices[0] == &iic_405 ? 3 : 11),
		 "up to %lu bytes, and the clock is divided by %u", mk_gio_size(0), reg(CLKDIV) + 1);
	start = qt_now();
	before = qt_interrupts(NAME);
	for (w = n = 0; w < 2; w++)
		for (i = 0; i < count; i++)
			n += read_rom(w, 97 * i, sizes[i]);
	qt_check(n == 2 * count, "%u of %u reads of 1 to 1022 bytes are right", n, 2 * count);
	qt_check(qt_interrupts(NAME) - before > 1000 && qt_now() - start < 200000000,
		 "with %lu interrupts, and no timeout (%u ms)", qt_interrupts(NAME) - before,
		 (unsigned)((qt_now() - start) / 1000000));
	for (w = n = 0; w < 2; w++)
		for (i = 0; i < count; i++) {
			n += write_rom(w, 131 * i + 5, sizes[i], 100 * w + i);
			n += read_rom(w, 131 * i, sizes[i] > 1000 ? sizes[i] : sizes[i] + 10);
		}
	qt_check(n == 4 * count, "%u of %u writes and reads are right", n, 4 * count);
	qt_check(images_right(), "the image files have what was written");

	/* Without an address the EEPROM goes on where it was. */
	read_rom(1, 1000, 5);
	memset(data, 0, sizeof data);
	qt_check(transfer(address[1], 0, 9) == UDI_OK && !memcmp(data, rom[1] + 1005, 9), "a read without a write before");
	n_control = 0;
	read_rom(1, 300, 6);
	{
		/* 1 and 1 byte out, the second before a repeated START, then 4,
		 * 1 and 1 byte in */
		static const uint8_t want[] = { 0x05, 0x09, 0x37, 0x07, 0x03 };

		qt_check(controls(want, sizeof want), "a write and a read are one transfer in five parts");
	}

	/* A block with its length in front */
	for (i = n = 0; i < 2; i++) {
		unsigned length = i ? 32 : 1, status = 99;
		unsigned long actual = 0;

		rom[1][2000] = data[2] = (uint8_t)length;
		data[0] = 2000 >> 8;
		data[1] = 2000 & 0xff;
		n += transfer(address[1], 3, 0) == UDI_OK;
		memset(data, 0xee, sizeof data);
		data[0] = 2000 >> 8;
		data[1] = 2000 & 0xff;
		if (mk_gio_start(0, 0, I2C_GIO_OP_XFER, 2ull << 32 | I2C_GIO_COUNTED | address[1], data, 2 + 33))
			qt_fatal("not accepted");
		n += QT_WAIT(mk_gio_done(0, 0, &status, &actual), 200) && status == UDI_OK && actual == 2 + 1 + length &&
			!memcmp(data + 2, rom[1] + 2000, 1 + length);
	}
	qt_check(n == 4, "blocks of 1 and 32 bytes with their length in front");
	qt_unbind("ppc_soc");
	qt_rescan();
	if (bound("again"))
		qt_check(read_rom(0, 7, 20) && images_right(), "the bus works again");
}

/* What sam460ex has on its first bus: the description of its memory module, and a
 * clock. */
void iic_board_slaves(void)
{
	unsigned i, sum = 0;
	uint8_t spd[128];

	if (!bound("at first"))
		return;
	data[0] = 0;
	qt_check(transfer(0x50, 1, 128) == UDI_OK, "the memory module answers");
	memcpy(spd, data + 1, 128);
	for (i = 0; i < 63; i++)
		sum += spd[i];
	/* The board makes a small module of what QEMU describes, type 4 instead of 2,
	 * and leaves the sum as it was. */
	qt_check(spd[0] == 128 && spd[1] == 8 && spd[2] == 8 && spd[20] == 4 && spd[63] == ((sum - 2) & 0xff),
		 "128 bytes, for a DDR2 module, with the sum 0x%02x", spd[63]);
	/* QEMU's clock starts at 2026-01-01. It may be a second behind. */
	qt_run(5000000);
	data[0] = 1;
	qt_check(transfer(0x68, 1, 7) == UDI_OK && data[1] >= 4 && data[1] <= 5 && data[2] == 0 && (data[3] & 0x3f) == 0 &&
		 data[5] == 1 && (data[6] & 0x1f) == 1 && data[7] == 0x26,
		 "the clock says %02x-%02x-%02x %02x:%02x:%02x", data[7], data[6] & 0x1f, data[5], data[3] & 0x3f,
		 data[2], data[1]);
	qt_check(transfer(0x23, 0, 1) == UDI_STAT_NOT_RESPONDING, "nobody else does");
	qt_unbind("ppc_soc");
}

/* ---- errors --------------------------------------------------------------------- */

/* The next transfer after an error works. */
static bool works(void) { return read_rom(0, 40, 9) && read_rom(1, 40, 9); }

void iic_errors(void)
{
	uint64_t start;
	unsigned n, status, i;

	if (!bound("at first"))
		return;
	resets = 0;
	start = qt_now();
	n = transfer(0x33, 0, 1) == UDI_STAT_NOT_RESPONDING;
	n += transfer(0x33, 1, 0) == UDI_STAT_NOT_RESPONDING;
	n += transfer(0x33, 40, 40) == UDI_STAT_NOT_RESPONDING;
	qt_check(n == 3 && qt_now() - start < 20000000 && works(), "an address where nobody is fails at once, and the bus works");

	/* The slave takes 4 bytes, and not the next 4. */
	data[0] = data[1] = 0;
	qt_inject(NAME, 0, STS, STS_ERR, 1);
	qt_inject_skip(5);	/* four for each part: before, after, for the interrupt, and again */
	n = transfer(address[1], 10, 0) == UDI_STAT_NOT_RESPONDING;
	qt_check(n && !qt_injections_left() && (reg(EXTSTS) & 0x70) == 0x40, "a byte that is not acknowledged ends the transfer, and the bus is free");
	qt_check(read_rom(0, 0, 4), "the next one works");
	/* The other EEPROM now has a part of the bytes. */
	data[0] = data[1] = 0;
	transfer(address[1], 2, 64);
	memcpy(rom[1], data + 2, 64);

	/* Fewer bytes than asked for */
	qt_inject(NAME, 0, XFRCNT, 2, 2);
	data[0] = data[1] = 0;
	qt_check(transfer(address[0], 2, 20) == UDI_STAT_NOT_RESPONDING && !qt_injections_left() && works(),
		 "a part that ends early is an error");

	/* Another master */
	qt_inject(NAME, 0, STS, STS_ERR, 2);
	qt_inject_also(NAME, 0, EXTSTS, 0x24, 1);
	data[0] = data[1] = 0;
	status = transfer(address[0], 2, 20);
	qt_inject(NAME, 0, STS, 0, 0);
	qt_check(status == UDI_STAT_ABORTED && works(), "arbitration that is lost is reported");

	qt_check(resets == 0, "none of this needs a reset");

	/* A slave that holds the clock for ever */
	start = qt_now();
	qt_hold_interrupts(true);
	qt_inject(NAME, 0, STS, STS_PT, 1000);
	data[0] = data[1] = 0;
	status = transfer(address[0], 2, 20);
	qt_inject(NAME, 0, STS, 0, 0);
	qt_hold_interrupts(false);
	qt_check(status == UDI_STAT_TIMEOUT && qt_now() - start >= 50000000 && qt_now() - start < 60000000 && resets == 1 && works(),
		 "a transfer that does not end is given up after %u ms, and the bus works after a reset",
		 (unsigned)((qt_now() - start) / 1000000));

	/* Only the interrupt is lost. */
	qt_hold_interrupts(true);
	start = qt_now();
	n = read_rom(0, 9, 1);
	qt_hold_interrupts(false);
	qt_check(n && qt_now() - start >= 140000000 && works(), "without interrupts a transfer is slow and right");

	/* Blocks with a length that cannot be */
	for (i = n = 0; i < 2; i++) {
		data[0] = 2000 >> 8;
		data[1] = 2000 & 0xff;
		rom[1][2000] = data[2] = i ? 33 : 0;
		n += transfer(address[1], 3, 0) == UDI_OK;
		data[0] = 2000 >> 8;
		data[1] = 2000 & 0xff;
		n += transfer(I2C_GIO_COUNTED | address[1], 2, 33) == UDI_STAT_DATA_ERROR && works();
	}
	qt_check(n == 4, "blocks of 0 and 33 bytes are errors");

	n = transfer(0x80, 0, 1) == UDI_STAT_NOT_UNDERSTOOD;
	n += transfer(0x51, 0, MAX + 1) == UDI_STAT_NOT_UNDERSTOOD;
	n += transfer(I2C_GIO_COUNTED | 0x51, 1, 5) == UDI_STAT_NOT_UNDERSTOOD;
	n += request(I2C_GIO_OP_XFER, 0x51, 5, data, 4) == UDI_STAT_NOT_UNDERSTOOD;
	n += request(I2C_GIO_OP_XFER, 0x51, 0, NULL, 0) == UDI_STAT_NOT_SUPPORTED;
	n += request(UDI_GIO_OP_READ, 0x51, 0, data, 4) == UDI_STAT_NOT_SUPPORTED;
	qt_check(n == 6 && works() && images_right(), "%u of 6 wrong requests are refused", n);
	qt_unbind("ppc_soc");
}

/* Twelve requests when one runs and eight can wait, and an unbind with the bus standing still */
void iic_inflight(void)
{
	static uint8_t b[MK_GIO_SLOTS][60];
	unsigned i, status, ended = 0, busy = 0, before;

	if (!bound("at first"))
		return;
	n_control = 0;
	qt_hold_interrupts(true);
	for (i = 0; i < MK_GIO_SLOTS; i++) {
		qt_pattern(b[i], 60, i);
		b[i][0] = (uint8_t)i;
		b[i][1] = 0;
		mk_gio_start(0, (int)i, I2C_GIO_OP_XFER, 60ull << 32 | address[1], b[i], 60);
	}
	qt_run(1000);
	before = n_control;
	qt_unbind_start("ppc_soc");
	qt_run(2000);
	qt_check(!qt_unbound() && before == 1 && n_control == 1, "the unbind waits for the transfer");
	qt_hold_interrupts(false);
	qt_check(QT_WAIT(qt_unbound(), 500), "and is over after it");
	for (i = 0; i < MK_GIO_SLOTS; i++)
		if (mk_gio_done(0, (int)i, &status, NULL)) {
			if (i == 0) {
				qt_check(status == UDI_OK, "the transfer that had begun is complete");
				continue;
			}
			ended += status == UDI_STAT_TERMINATED;
			busy += status == UDI_STAT_BUSY;
		}
	qt_check(ended == 8 && busy == 3, "%u other requests are terminated, %u did not fit", ended, busy);
	memcpy(rom[1], b[0] + 2, 58);
	qt_check(images_right(), "only the first has reached the EEPROM");
	qt_rescan();
	if (bound("again"))
		qt_check(works(), "the bus works again");
}

void iic_refused(void)
{
	qt_check(mk_gio_units() == 0, "nodes without a clock, or with one that is too slow, are refused");
}
