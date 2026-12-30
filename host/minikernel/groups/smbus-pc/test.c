/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* The PC's SMBus through udi_i801 and the shared GIO client: PIIX4 on the pc
 * board, ICH9 on q35 with interrupts, and ICH9 whose interrupts go to the
 * firmware. drive.py uses the same controller while the driver is idle. */
#define UDI_VERSION	0x101
#define UDI_GIO_VERSION	0x101
#include <udi.h>
#include "group.h"
#include "mk_udi.h"
#include "mk_gio.h"
#include "i2c_gio.h"

#define MS	2000UL
#define ECHO	0x42
#define BMC	0x10
#define EEPROM	0x50			/* to 0x57 */
#define SIZE	256

static const mk_pci_dev_t *dev;
static int ich9, interrupts;
static mk_u32 hostc;			/* ICH9's enable bits before the bind */
static mk_u8 b[SIZE + 8];

/* W bytes at buf go out, the rest of len comes in. */
static unsigned
xfer(unsigned slave, unsigned out, void *buf, unsigned len)
{
	return mk_gio(0, I2C_GIO_OP_XFER, slave | (unsigned long)out << 32, buf, len, MS);
}

/* Block Read into b: command, count, data. */
static unsigned
block_read(unsigned slave, unsigned command, unsigned long *len)
{
	mk_u64 end = mk_ticks + MS;
	unsigned st;

	memset(b, 0xEE, sizeof b);
	b[0] = (mk_u8)command;
	if (mk_gio_start(0, 0, I2C_GIO_OP_XFER, slave | I2C_GIO_COUNTED | 1UL << 32,
			 b, 2 + I2C_GIO_BLOCK_MAX) != 0)
		return MK_GIO_FAILED;
	while (!mk_gio_done(0, 0, &st, len)) {
		if (mk_ticks > end)
			return MK_GIO_TIMEOUT;
		mk_udi_run(1);
	}
	return st;
}

/* Block Write of n bytes of a pattern: the count goes over the bus too. */
static unsigned
block_write(unsigned slave, unsigned command, mk_u32 seed, unsigned n)
{
	mk_u8 m[2 + I2C_GIO_BLOCK_MAX];
	unsigned i;

	m[0] = (mk_u8)command;
	m[1] = (mk_u8)n;
	for (i = 0; i < n; i++)
		m[2 + i] = mk_pattern(seed, i);
	return xfer(slave, 2 + n, m, 2 + n);
}

/* ---- the checks, in order ------------------------------------------------------ */

static int
scan(void)
{
	mk_u64 before = mk_irq_count(dev->irq);
	unsigned a, st, found = 0, want;

	for (a = 0x08; a < 0x78; a++) {
		st = xfer(a, 0, 0, 0);
		want = a == BMC || a == ECHO || (a & 0x78) == EEPROM ?
		       UDI_OK : UDI_STAT_NOT_RESPONDING;
		if (st != want)
			return mk_fail("smbus: address %02x: status %x, not %x", a, st, want);
		found += st == UDI_OK;
	}
	before = mk_irq_count(dev->irq) - before;
	if (before != (interrupts ? 112 : 0))	/* more: not acknowledged */
		return mk_fail("smbus: %lu interrupts for 112 addresses", before);
	return mk_host("scanned", 0, 0) &&
	       mk_pass("smbus: 112 addresses, %u slaves, %lu interrupts", found, before);
}

/* The host has filled this EEPROM. */
#define SEED	7
static int
same(unsigned at, mk_u8 got, const char *how)
{
	mk_u8 want = mk_pattern(SEED, at & 0xFF);

	return got == want || mk_fail("smbus: EEPROM 53 byte %u is %02x, not %02x, %s",
				      at & 0xFF, got, want, how);
}

static int
reads(void)
{
	const unsigned slave = 0x53;
	unsigned i, st;

	if (!mk_host("fill 83 7", 0, 0))
		return 0;
	for (i = 0; i < SIZE; i++) {
		b[0] = (mk_u8)i;
		b[1] = 0xEE;
		st = xfer(slave, 1, b, 2);
		if (st != UDI_OK || b[0] != i)
			return mk_fail("smbus: Read Byte %u: status %x", i, st);
		if (!same(i, b[1], "Read Byte"))
			return 0;
	}
	for (i = 1; i < SIZE; i += 3) {		/* the last ones wrap */
		b[0] = (mk_u8)i;
		b[1] = b[2] = 0xEE;
		st = xfer(slave, 1, b, 3);
		if (st != UDI_OK)
			return mk_fail("smbus: Read Word %u: status %x", i, st);
		if (!same(i, b[1], "Read Word") || !same(i + 1, b[2], "Read Word"))
			return 0;
	}
	b[0] = 0xF9;
	if (xfer(slave, 1, b, 1) != UDI_OK)
		return mk_fail("smbus: Send Byte");
	for (i = 0xF9; i < 0x109; i++) {
		st = xfer(slave, 0, b, 1);
		if (st != UDI_OK)
			return mk_fail("smbus: Receive Byte: status %x", st);
		if (!same(i, b[0], "Receive Byte"))
			return 0;
	}
	return mk_pass("smbus: 256 Read Byte, 85 Read Word, 16 Receive Byte match the host's data");
}

static int
streams(void)
{
	static const struct { mk_u16 at, len; } part[] = {
		{ 0, 256 }, { 9, 3 }, { 100, 4 }, { 31, 32 }, { 63, 33 }, { 250, 17 }
	};
	unsigned k, i, st;

	for (k = 0; k < sizeof part / sizeof part[0]; k++) {
		memset(b, 0xEE, sizeof b);
		b[0] = (mk_u8)part[k].at;
		st = xfer(0x53, 1, b, 1U + part[k].len);
		if (st != UDI_OK)
			return mk_fail("smbus: I2C read of %u: status %x", part[k].len, st);
		for (i = 0; i < part[k].len; i++)
			if (!same(part[k].at + i, b[1 + i], "I2C read"))
				return 0;
		if (b[1 + i] != 0xEE)
			return mk_fail("smbus: I2C read of %u wrote too much", part[k].len);
	}
	return mk_pass("smbus: I2C reads of 3 to 256 bytes match the host's data");
}

static int
writes(void)
{
	static const struct { mk_u8 at, seed, n; } block[] = {
		{ 48, 23, 1 }, { 50, 24, 2 }, { 60, 25, 31 }, { 100, 26, 32 }
	};
	const unsigned slave = 0x54;
	unsigned long len;
	unsigned i, k, st = UDI_OK;

	for (i = 0; st == UDI_OK && i < 16; i++) {
		b[0] = (mk_u8)i;
		b[1] = mk_pattern(21, i);
		st = xfer(slave, 2, b, 2);
	}
	for (i = 0; st == UDI_OK && i < 32; i += 2) {
		b[0] = (mk_u8)(16 + i);
		b[1] = mk_pattern(22, i);
		b[2] = mk_pattern(22, i + 1);
		st = xfer(slave, 3, b, 3);
	}
	for (k = 0; st == UDI_OK && k < 4; k++)
		st = block_write(slave, block[k].at, block[k].seed, block[k].n);
	if (st != UDI_OK)
		return mk_fail("smbus: write status %x", st);
	if (!mk_host("compare 84 p0:21:16 p16:22:32 c48:23:1 c50:24:2 c60:25:31 c100:26:32", 0, 0))
		return 0;
	/* The EEPROM has stored the counts, so it can answer Block Read. */
	for (k = 0; k < 4; k++) {
		st = block_read(slave, block[k].at, &len);
		if (st != UDI_OK || len != 2U + block[k].n || b[1] != block[k].n)
			return mk_fail("smbus: Block Read of %u: status %x, %lu bytes, count %u",
				       block[k].n, st, len, b[1]);
		for (i = 0; i < block[k].n; i++)
			if (b[2 + i] != mk_pattern(block[k].seed, i))
				return mk_fail("smbus: Block Read of %u: byte %u is %02x",
					       block[k].n, i, b[2 + i]);
	}
	return mk_pass("smbus: byte, word and block writes, blocks of 1 to 32 read back");
}

/* Counts that SMBus 2.0 does not allow, and a good block right after each. */
static int
bad_counts(void)
{
	static const mk_u8 count[] = { 0, 33, 255 };
	unsigned long len;
	unsigned k, st;

	for (k = 0; k < 3; k++) {
		b[0] = 0xE0;
		b[1] = count[k];
		if (xfer(0x55, 2, b, 2) != UDI_OK)
			return mk_fail("smbus: write to 55");
		st = block_read(0x55, 0xE0, &len);
		if (st != UDI_STAT_DATA_ERROR)
			return mk_fail("smbus: count %u: status %x", count[k], st);
		st = block_write(0x55, 0x20, 30 + k, 32);
		if (st != UDI_OK)
			return mk_fail("smbus: write after count %u: status %x", count[k], st);
		st = block_read(0x55, 0x20, &len);
		if (st != UDI_OK || len != 34 || b[2] != mk_pattern(30 + k, 0) ||
		    b[33] != mk_pattern(30 + k, 31))
			return mk_fail("smbus: read after count %u: status %x", count[k], st);
	}
	return mk_pass("smbus: block counts 0, 33 and 255 refused, the next blocks are fine");
}

/* IPMI over SMBus: a request is a Block Write to 2, the answer a Block Read
 * from 3. The identity comes from QEMU's command line. */
static int
bmc(void)
{
	static mk_u8 get_device_id[] = { 2, 2, 0x18, 0x01 };
	unsigned long len;
	unsigned st;

	st = xfer(BMC, 4, get_device_id, 4);
	if (st != UDI_OK)
		return mk_fail("smbus: BMC request: status %x", st);
	st = block_read(BMC, 3, &len);
	if (st != UDI_OK || len != 16)
		return mk_fail("smbus: BMC answer: status %x, %lu bytes", st, len);
	return mk_pass("smbus: BMC says %02x%02x%02x %02x%02x %02x%02x %02x %02x "
		       "%02x%02x%02x %02x%02x", b[2], b[3], b[4], b[5], b[6], b[7], b[8],
		       b[9], b[10], b[11], b[12], b[13], b[14], b[15]);
}

/* i2c-echo returns the last three bytes written to it, from the first one. */
static int
echo(void)
{
	mk_u8 w[3] = { 0xA1, 0xB2, 0xC3 }, r[6];

	if (!mk_host("watch", 0, 0))
		return 0;
	if (xfer(ECHO, 3, w, 3) != UDI_OK || xfer(ECHO, 0, r, 1) != UDI_OK || r[0] != 0xA1)
		return mk_fail("smbus: echo of a word");
	r[0] = 0x5E;
	if (xfer(ECHO, 1, r, 3) != UDI_OK || r[1] != 0x5E || r[2] != 0xB2)
		return mk_fail("smbus: echo Read Word: %02x %02x", r[1], r[2]);
	r[0] = 0xD4;
	if (xfer(ECHO, 1, r, 1) != UDI_OK || xfer(ECHO, 0, r + 1, 1) != UDI_OK || r[1] != 0xD4)
		return mk_fail("smbus: echo of a byte: %02x", r[1]);
	if (ich9) {
		r[0] = 0x77;
		if (xfer(ECHO, 1, r, 6) != UDI_OK || r[1] != 0x77 || r[2] != 0xB2 ||
		    r[3] != 0xC3 || r[4] != 0xFF || r[5] != 0xFF)
			return mk_fail("smbus: echo I2C read");
	}
	return mk_host("watched", 0, 0) && mk_pass("smbus: i2c-echo returns what it was sent");
}

/* Every shape to an address without a slave. */
static int
absent(void)
{
	static const struct { mk_u8 out, in; } shape[] = {
		{ 0, 0 }, { 1, 0 }, { 0, 1 }, { 2, 0 }, { 3, 0 }, { 1, 1 }, { 1, 2 },
		{ 7, 0 }, { 1, 9 }
	};
	unsigned long len;
	unsigned k, st;

	for (k = 0; k < sizeof shape / sizeof shape[0] - !ich9; k++) {
		memset(b, 0, sizeof b);
		b[1] = 5;			/* the block's count */
		st = xfer(0x60, shape[k].out, b, 0U + shape[k].out + shape[k].in);
		if (st != UDI_STAT_NOT_RESPONDING)
			return mk_fail("smbus: %u out, %u in, no slave: status %x",
				       shape[k].out, shape[k].in, st);
	}
	st = block_read(0x60, 0, &len);
	if (st != UDI_STAT_NOT_RESPONDING)
		return mk_fail("smbus: Block Read, no slave: status %x", st);
	return mk_pass("smbus: no slave, no answer, in every protocol");
}

static int
refusals(void)
{
	static const struct { unsigned op; unsigned long offset; mk_u16 len, want, want9; } bad[] = {
		{ UDI_GIO_OP_READ, 0x50, 4, UDI_STAT_NOT_SUPPORTED, UDI_STAT_NOT_SUPPORTED },
		{ UDI_GIO_OP_WRITE, 0x50, 4, UDI_STAT_NOT_SUPPORTED, UDI_STAT_NOT_SUPPORTED },
		{ I2C_GIO_OP_XFER, 0x80, 1, UDI_STAT_NOT_UNDERSTOOD, UDI_STAT_NOT_UNDERSTOOD },
		{ I2C_GIO_OP_XFER, 0x20050, 1, UDI_STAT_NOT_UNDERSTOOD, UDI_STAT_NOT_UNDERSTOOD },
		/* more to write than there is */
		{ I2C_GIO_OP_XFER, 0x50 | 3UL << 32, 2, UDI_STAT_NOT_UNDERSTOOD, UDI_STAT_NOT_UNDERSTOOD },
		{ I2C_GIO_OP_XFER, 0x50 | 1UL << 32, 0, UDI_STAT_NOT_UNDERSTOOD, UDI_STAT_NOT_UNDERSTOOD },
		{ I2C_GIO_OP_XFER, 0x50 | 0xFFFFFFFFUL << 32, 2, UDI_STAT_NOT_UNDERSTOOD, UDI_STAT_NOT_UNDERSTOOD },
		/* longer than bind_ack said */
		{ I2C_GIO_OP_XFER, 0x50 | 1UL << 32, 258, UDI_STAT_NOT_UNDERSTOOD, UDI_STAT_NOT_UNDERSTOOD },
		/* counted, without room for 32 bytes */
		{ I2C_GIO_OP_XFER, 0x10050 | 1UL << 32, 33, UDI_STAT_NOT_UNDERSTOOD, UDI_STAT_NOT_UNDERSTOOD },
		/* no SMBus protocol: two bytes without a command, a word and one
		 * back, counted without a command, a block with a wrong count */
		{ I2C_GIO_OP_XFER, 0x50, 2, UDI_STAT_NOT_SUPPORTED, UDI_STAT_NOT_SUPPORTED },
		{ I2C_GIO_OP_XFER, 0x50 | 2UL << 32, 3, UDI_STAT_NOT_SUPPORTED, UDI_STAT_NOT_SUPPORTED },
		{ I2C_GIO_OP_XFER, 0x10050, 33, UDI_STAT_NOT_SUPPORTED, UDI_STAT_NOT_SUPPORTED },
		{ I2C_GIO_OP_XFER, 0x50 | 8UL << 32, 8, UDI_STAT_NOT_SUPPORTED, UDI_STAT_NOT_SUPPORTED },
		/* PIIX4 has no I2C read */
		{ I2C_GIO_OP_XFER, 0x50 | 1UL << 32, 4, UDI_STAT_NOT_SUPPORTED, UDI_OK }
	};
	unsigned k, st, want;

	for (k = 0; k < sizeof bad / sizeof bad[0]; k++) {
		memset(b, 0x77, sizeof b);
		st = mk_gio(0, bad[k].op, bad[k].offset, b, bad[k].len, MS);
		want = ich9 ? bad[k].want9 : bad[k].want;
		if (st != want)
			return mk_fail("smbus: refusal %u: status %x, not %x", k, st, want);
	}
	return mk_pass("smbus: bad sizes, addresses, operations and shapes refused");
}

/* One transfer runs, I2C_GIO_QUEUE wait and the next one is turned away. */
static int
queue(void)
{
	static mk_u8 w[I2C_GIO_QUEUE + 2][2];
	unsigned st, want;
	mk_u64 end = mk_ticks + MS;
	int k;

	for (k = 0; k < I2C_GIO_QUEUE + 2; k++) {
		w[k][0] = (mk_u8)(3 * k);
		if (mk_gio_start(0, k, I2C_GIO_OP_XFER, 0x53 | 1UL << 32, w[k], 2) != 0)
			return mk_fail("smbus: request %d not sent", k);
	}
	for (k = 0; k < I2C_GIO_QUEUE + 2; k++) {
		while (!mk_gio_done(0, k, &st, 0)) {
			if (mk_ticks > end)
				return mk_fail("smbus: no answer to request %d", k);
			mk_udi_run(1);
		}
		want = k <= I2C_GIO_QUEUE ? UDI_OK : UDI_STAT_BUSY;
		if (st != want)
			return mk_fail("smbus: request %d: status %x, not %x", k, st, want);
		if (st == UDI_OK && !same(3U * (unsigned)k, w[k][1], "queued"))
			return 0;
	}
	return mk_pass("smbus: %d requests queued, one more is told to wait", I2C_GIO_QUEUE + 1);
}

/* 1 if a Read Byte works. */
static int
works(unsigned at, const char *when)
{
	unsigned st;

	b[0] = (mk_u8)at;
	st = xfer(0x53, 1, b, 2);
	if (st != UDI_OK)
		return mk_fail("smbus: %s: status %x", when, st);
	return same(at, b[1], when);
}

static int
occupied(void)
{
	unsigned st;

	if (!mk_host("occupy", 0, 0))
		return 0;
	b[0] = 1;
	st = xfer(0x53, 1, b, 2);
	if (st != UDI_STAT_BUSY)
		return mk_fail("smbus: controller in use: status %x", st);
	return works(40, "after the other user") &&
	       mk_pass("smbus: a controller in use by somebody else is left alone");
}

/* With INTx off in the PCI command register, only the timer can tell. */
static int
no_interrupt(void)
{
	mk_u32 cmd = mk_pci_read(dev->bdf, 4, 2);
	mk_u64 start = mk_ticks, before = mk_irq_count(dev->irq);
	unsigned long len;
	unsigned st;

	mk_pci_write(dev->bdf, 4, 2, cmd | 0x400);
	if (!works(41, "without INTx") || !works(42, "without INTx"))
		return 0;
	st = block_read(0x54, 100, &len);
	if (st != UDI_OK || len != 34 || b[33] != mk_pattern(26, 31))
		return mk_fail("smbus: Block Read without INTx: status %x", st);
	before = mk_irq_count(dev->irq) - before;
	mk_pci_write(dev->bdf, 4, 2, cmd);
	if (before != 0 || mk_ticks - start < 500)
		return mk_fail("smbus: without INTx: %lu interrupts, %lu ms", before,
			       mk_ticks - start);
	mk_pass("smbus: transfers finish without interrupts, by the timer");

	start = mk_ticks;
	if (!works(43, "with INTx again") || !works(44, "with INTx again"))
		return 0;
	if (mk_ticks - start > 150)
		return mk_fail("smbus: %lu ms with interrupts back on", mk_ticks - start);
	return mk_pass("smbus: interrupts work again");
}

/* Nobody decodes the ports any more. */
static int
cut_off(void)
{
	mk_u32 on = mk_pci_read(dev->bdf, 0x40, 1);
	unsigned st;

	mk_pci_write(dev->bdf, 0x40, 1, on & ~1U);
	b[0] = 1;
	st = xfer(0x53, 1, b, 2);
	mk_pci_write(dev->bdf, 0x40, 1, on);
	if (!(on & 1) || st != UDI_STAT_HW_PROBLEM)
		return mk_fail("smbus: without registers: status %x", st);
	return works(45, "with the registers back") &&
	       mk_pass("smbus: missing registers are noticed");
}

static int
unbind(void)
{
	unsigned long heap = mk_udi_heap_used();
	mk_u32 cmd = mk_pci_read(dev->bdf, 4, 2);
	static mk_u8 w[4][2];
	unsigned st;
	int k;

	/* Without INTx the first transfer lasts until the timer looks. */
	if (interrupts)
		mk_pci_write(dev->bdf, 4, 2, cmd | 0x400);
	for (k = 0; k < 4; k++)
		if (mk_gio_start(0, k, I2C_GIO_OP_XFER, 0x53 | 1UL << 32, w[k], 2) != 0)
			return mk_fail("smbus: request %d not sent", k);
	(void)mk_udi_poll();
	for (k = 0; k < 4; k++)
		if (mk_gio_done(0, k, &st, 0))
			return mk_fail("smbus: request %d ended early", k);
	if (!mk_unbind("udi_i801", MS))
		return mk_fail("smbus: unbind did not finish");
	if (interrupts)
		mk_pci_write(dev->bdf, 4, 2, cmd);
	for (k = 0; k < 4; k++)
		if (!mk_gio_done(0, k, &st, 0) || st != UDI_STAT_TERMINATED)
			return mk_fail("smbus: request %d at unbind: status %x", k, st);
	if (mk_bound("udi_i801") || mk_bound("giomap") || mk_udi_heap_used() >= heap)
		return mk_fail("smbus: %d bound after unbind, heap %lu -> %lu",
			       mk_bound("udi_i801"), heap, mk_udi_heap_used());
	if (ich9 && mk_pci_read(dev->bdf, 0x40, 1) != hostc)
		return mk_fail("smbus: HOSTC is %x after unbind, not %x",
			       mk_pci_read(dev->bdf, 0x40, 1), hostc);
	if (ich9)			/* to look at the status */
		mk_pci_write(dev->bdf, 0x40, 1, 1);
	st = mk_inb((mk_u16)dev->bar[4].base);
	if (st != 0)
		return mk_fail("smbus: status %02x after unbind", st);
	return mk_pass("smbus: unbound during a transfer, 4 requests terminated");
}

/* What the driver has to cope with on ICH9: a controller that is off and set
 * to omit the block counts, or one that interrupts the firmware. */
static void
setup(void)
{
	dev = mk_pci_by_id(0x8086, 0x2930, 0);
	ich9 = dev != 0;
	if (!ich9) {
		dev = mk_pci_by_id(0x8086, 0x7113, 0);
		return;
	}
	interrupts = memcmp(mk_variant(), "smi", 4) != 0;
	hostc = interrupts ? 0x04 : 0x03;
	mk_pci_write(dev->bdf, 0x40, 1, hostc);
}

static void
test(void)
{
	mk_udi_report();
	if (!dev || mk_gio_units() != 1 || mk_gio_size(0) != (ich9 ? 257 : 34)) {
		mk_fail("smbus: %d bus(es), at most %lu bytes", mk_gio_units(), mk_gio_size(0));
		return;
	}
	(void)(scan() && reads() && (!ich9 || streams()) && writes() && bad_counts() &&
	       bmc() && echo() && absent() && refusals() && queue() && occupied() &&
	       (!interrupts || (no_interrupt() && cut_off())) && unbind());
}

MK_GROUP = { .name = "smbus-pc", .test = test, .setup = setup };
