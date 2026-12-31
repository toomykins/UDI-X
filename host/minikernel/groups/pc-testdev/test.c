/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* QEMU's pc-testdev through udi_qtestdev and the shared GIO client. drive.py
 * reads the device's register and memory, and QEMU's trace of the writes. */
#define UDI_VERSION	0x101
#define UDI_GIO_VERSION	0x101
#include <udi.h>
#include "group.h"
#include "mk_udi.h"
#include "mk_gio.h"
#include "qtestdev_gio.h"

#define MS	20000UL
#define LINE	5
#define PORTS	0xE0
#define LINES	0x2000
#define MEMORY	0xFF000000UL

static mk_u8 out[QTD_MEM_SIZE + 1], in[QTD_MEM_SIZE + 1], want[QTD_MEM_SIZE];

static void
fill(mk_u8 *p, mk_u32 seed, unsigned len)
{
	unsigned i;

	for (i = 0; i < len; i++)
		p[i] = mk_pattern(seed, i);
}

static mk_u32
le32(const mk_u8 *b)
{
	return b[0] | (mk_u32)b[1] << 8 | (mk_u32)b[2] << 16 | (mk_u32)b[3] << 24;
}

/* ---- the checks, in order ------------------------------------------------------ */

/* Each way to write the register. A different number goes in each time. */
static int
latch(void)
{
	static const mk_u8 width[] = { 4, 2, 1, 0 };
	static const mk_u32 number[] = { 0x12345678, 0xFEDCBA98, 0x80FF017F, 0x0F1E2D3C };
	mk_u8 b[QTD_LATCH_SIZE];
	unsigned k, i, st;

	if (!mk_host("trace on", 0, 0))
		return 0;
	for (k = 0; k < sizeof width; k++) {
		memset(b, 0xEE, sizeof b);
		for (i = 0; i < 4; i++)
			b[i] = (mk_u8)(number[k] >> 8 * i);
		b[4] = width[k];
		st = mk_gio(0, QTD_OP_LATCH, 0, b, sizeof b, MS);
		if (st != UDI_OK || le32(b) != number[k] || le32(b + 4) != number[k])
			return mk_fail("pc-testdev width %u: status %x, %x and %x, not %x",
				       width[k], st, le32(b), le32(b + 4), number[k]);
	}
	return mk_host("latch 0f1e2d3c", 0, 0) &&
	       mk_pass("pc-testdev register, 4 ways to write and 2 to read");
}

static int
write_mem(mk_u32 seed, unsigned at, unsigned len)
{
	unsigned st;

	fill(out, seed, len);
	st = mk_gio(0, UDI_GIO_OP_WRITE, at, out, len, MS);
	return st == UDI_OK ||
	       mk_fail("pc-testdev: write of %u bytes at %u: status %x", len, at, st);
}

static int
read_mem(unsigned at, unsigned len)
{
	unsigned st, i;

	memset(in, 0xEE, sizeof in);
	st = mk_gio(0, UDI_GIO_OP_READ, at, in, len, MS);
	if (st != UDI_OK)
		return mk_fail("pc-testdev: read of %u bytes at %u: status %x", len, at, st);
	for (i = 0; i < len; i++)
		if (in[i] != want[at + i])
			return mk_fail("pc-testdev: byte %u is %02x, not %02x", at + i,
				       in[i], want[at + i]);
	return in[len] == 0xEE || mk_fail("pc-testdev: read more than %u bytes", len);
}

static int
memory(void)
{
	static const struct { mk_u16 at, len; } piece[] = {
		{ 0, 1 }, { 1, 7 }, { 1000, 101 }, { 2047, 2 }, { 4000, 4097 }, { 65535, 1 }
	};
	unsigned k;

	fill(want, 1, QTD_MEM_SIZE);
	if (!write_mem(1, 0, QTD_MEM_SIZE) || !mk_host("memory 1", 0, 0) ||
	    !read_mem(0, QTD_MEM_SIZE))
		return 0;
	mk_pass("pc-testdev memory of %lu bytes", QTD_MEM_SIZE);
	for (k = 0; k < sizeof piece / sizeof piece[0]; k++) {
		if (!write_mem(10 + k, piece[k].at, piece[k].len))
			return 0;
		fill(want + piece[k].at, 10 + k, piece[k].len);
		if (!read_mem(piece[k].at, piece[k].len))
			return 0;
	}
	return read_mem(0, QTD_MEM_SIZE) &&
	       mk_pass("pc-testdev pieces of 1 to 4097 bytes leave the rest alone");
}

/* The page comes back as it was. drive.py sees that the device got its
 * address, which is all that shows from outside. */
static int
flush(void)
{
	static const mk_u16 len[] = { QTD_PAGE, 1, 100 };
	unsigned k, i, st;

	for (k = 0; k < 3; k++) {
		fill(in, 30 + k, len[k]);
		in[len[k]] = 0xEE;
		st = mk_gio(0, QTD_OP_FLUSH, 0, in, len[k], MS);
		if (st != UDI_OK || in[len[k]] != 0xEE)
			return mk_fail("pc-testdev flush %u: status %x", k, st);
		for (i = 0; i < len[k]; i++)
			if (in[i] != mk_pattern(30 + k, i))
				return mk_fail("pc-testdev flush %u: byte %u is %02x", k,
					       i, in[i]);
	}
	return mk_pass("pc-testdev flushes a page, which keeps its data");
}

static int
interrupts(void)
{
	mk_u64 before = mk_irq_count(LINE);
	mk_u8 b[4];
	mk_u32 k;
	unsigned st;

	for (k = 1; k <= 10; k++) {
		memset(b, 0xEE, 4);
		st = mk_gio(0, QTD_OP_INTERRUPT, 0, b, 4, MS);
		if (st != UDI_OK || le32(b) != k || mk_irq_count(LINE) - before != k)
			return mk_fail("pc-testdev interrupt %u: status %x, %u in the driver, "
				       "%lu on line %d", k, st, le32(b),
				       mk_irq_count(LINE) - before, LINE);
	}
	return mk_host("line 5 10", 0, 0) &&
	       mk_pass("pc-testdev interrupts: %lu on line %d",
		       mk_irq_count(LINE) - before, LINE);
}

static int
refusals(void)
{
	static const struct { mk_u32 op; unsigned long at, len; mk_u32 want; } bad[] = {
		{ UDI_GIO_OP_WRITE, 0, QTD_MEM_SIZE + 1, UDI_STAT_NOT_UNDERSTOOD },
		{ UDI_GIO_OP_WRITE, 1, QTD_MEM_SIZE, UDI_STAT_NOT_UNDERSTOOD },
		{ UDI_GIO_OP_WRITE, QTD_MEM_SIZE, 1, UDI_STAT_NOT_UNDERSTOOD },
		{ UDI_GIO_OP_WRITE, 1UL << 32, 1, UDI_STAT_NOT_UNDERSTOOD },
		{ UDI_GIO_OP_READ, 0xFFFFFFFF, 2, UDI_STAT_NOT_UNDERSTOOD },
		{ QTD_OP_LATCH, 0, QTD_LATCH_SIZE, UDI_STAT_NOT_UNDERSTOOD },	/* width */
		{ QTD_OP_LATCH, 0, 4, UDI_STAT_NOT_UNDERSTOOD },
		{ QTD_OP_FLUSH, 0, QTD_PAGE + 1, UDI_STAT_NOT_UNDERSTOOD },
		{ QTD_OP_FLUSH, 0, 0, UDI_STAT_NOT_UNDERSTOOD },
		{ QTD_OP_INTERRUPT, 0, 1, UDI_STAT_NOT_UNDERSTOOD },
		{ QTD_OP_RUN, 0, QTD_RUN_SIZE, UDI_STAT_NOT_SUPPORTED },
		{ UDI_GIO_OP_CUSTOM + 9, 0, 4, UDI_STAT_NOT_SUPPORTED },
		{ UDI_GIO_OP_WRITE, QTD_MEM_SIZE, 0, UDI_OK }
	};
	unsigned k, st;

	for (k = 0; k < sizeof bad / sizeof bad[0]; k++) {
		memset(out, 3, sizeof out);
		st = mk_gio(0, bad[k].op, bad[k].at, out, bad[k].len, MS);
		if (st != bad[k].want)
			return mk_fail("pc-testdev refusal %u: status %x, not %x", k, st,
				       bad[k].want);
	}
	return read_mem(0, QTD_MEM_SIZE) &&
	       mk_pass("pc-testdev: bad ranges, widths, lengths and operations refused");
}

/* Unbind while the memory is being written and two requests wait. */
static int
unbind(void)
{
	const volatile mk_u8 *mem = mk_mmio_map(MEMORY, QTD_MEM_SIZE);
	unsigned long heap = mk_udi_heap_used();
	unsigned st[3] = { 0, 0, 0 };
	int k;

	fill(out, 50, QTD_MEM_SIZE);
	if (mk_gio_start(0, 0, UDI_GIO_OP_WRITE, 0, out, QTD_MEM_SIZE) != 0 ||
	    mk_gio_start(0, 1, QTD_OP_INTERRUPT, 0, in, 4) != 0 ||
	    mk_gio_start(0, 2, UDI_GIO_OP_READ, 0, in, 4) != 0)
		return mk_fail("pc-testdev unbind: a request was not sent");
	(void)mk_udi_poll();
	if (!mk_unbind("udi_qtestdev", MS))
		return mk_fail("pc-testdev unbind did not finish");
	for (k = 0; k < 3; k++)
		if (!mk_gio_done(0, k, &st[k], 0) || st[k] != UDI_STAT_TERMINATED)
			return mk_fail("pc-testdev unbind: request %d: status %x", k, st[k]);
	/* The start has arrived and the end has not. */
	if (mem[0] != out[0] || mem[1] != out[1] || mem[2] != out[2] ||
	    mem[QTD_MEM_SIZE - 2] != want[QTD_MEM_SIZE - 2] ||
	    mem[QTD_MEM_SIZE - 3] != want[QTD_MEM_SIZE - 3] ||
	    mk_bound("udi_qtestdev") || mk_bound("giomap") ||
	    mk_udi_heap_used() + QTD_PAGE > heap)
		return mk_fail("pc-testdev unbind: %d bound, heap %lu -> %lu",
			       mk_bound("udi_qtestdev"), heap, mk_udi_heap_used());
	return mk_pass("pc-testdev unbound during a write, 3 requests terminated");
}

static void
mask(int on)			/* at the first 8259 */
{
	mk_outb(0x21, (mk_u8)((mk_inb(0x21) & ~(1 << LINE)) | on << LINE));
}

static mk_u64 irqs;
static int
arrived(void)
{
	return mk_irq_count(LINE) != irqs;
}

/* A masked line lets the driver's timer end the request. The interrupt that
 * the 8259 has kept comes later and must not confuse the driver. drive.py
 * looks at the line before that, as the interrupt handler lowers it too. */
static int
no_interrupt(void)
{
	mk_u64 start;
	mk_u8 b[4];
	unsigned st;

	if (!mk_host("trace on", 0, 0))
		return 0;
	start = mk_ticks;
	irqs = mk_irq_count(LINE);
	mask(1);
	st = mk_gio(0, QTD_OP_INTERRUPT, 0, b, 4, MS);
	if (st != UDI_STAT_TIMEOUT || mk_ticks - start < 900 || arrived())
		return mk_fail("pc-testdev masked: status %x after %lu ms", st,
			       mk_ticks - start);
	if (!mk_host("timed out", 0, 0))
		return 0;
	mask(0);
	if (!mk_wait(arrived, 1000))
		return mk_fail("pc-testdev: the late interrupt is lost");
	mk_udi_run(10);
	st = mk_gio(0, QTD_OP_INTERRUPT, 0, b, 4, MS);
	if (st != UDI_OK || le32(b) != 2)
		return mk_fail("pc-testdev after a late interrupt: status %x, %u", st,
			       le32(b));
	return mk_pass("pc-testdev request times out, later ones work");
}

/* Unbind while the driver waits for an interrupt. */
static int
unbind_waiting(void)
{
	mk_u64 start = mk_ticks;
	mk_u8 b[4];
	unsigned st = 0;

	mask(1);
	if (!mk_host("trace on", 0, 0) ||
	    mk_gio_start(0, 0, QTD_OP_INTERRUPT, 0, b, 4) != 0)
		return mk_fail("pc-testdev: request not sent");
	mk_udi_run(20);
	start = mk_ticks;
	if (mk_gio_done(0, 0, &st, 0) || !mk_unbind("udi_qtestdev", MS) ||
	    mk_ticks - start > 700 || !mk_gio_done(0, 0, &st, 0) ||
	    st != UDI_STAT_TERMINATED || mk_bound("udi_qtestdev") || mk_bound("giomap"))
		return mk_fail("pc-testdev unbind while waiting: status %x, %lu ms", st,
			       mk_ticks - start);
	return mk_host("line low", 0, 0) &&
	       mk_pass("pc-testdev unbound while it waited for an interrupt");
}

static int
variant_is(const char *name)
{
	return memcmp(mk_variant(), name, strlen(name) + 1) == 0;
}

static void
test(void)
{
	mk_udi_report();
	if (variant_is("absent")) {
		if (mk_bound("udi_qtestdev") || mk_gio_units())
			mk_fail("pc-testdev: bound without a device");
		else
			mk_pass("pc-testdev: no device, no driver");
		return;
	}
	if (mk_gio_units() != 1 || mk_gio_size(0) != QTD_MEM_SIZE) {
		mk_fail("pc-testdev: %d unit(s) of %lu bytes", mk_gio_units(), mk_gio_size(0));
		return;
	}
	if (variant_is("masked"))
		(void)(no_interrupt() && unbind_waiting());
	else
		(void)(latch() && memory() && flush() && interrupts() && refusals() &&
		       unbind());
}

static const mk_isa_dev_t isa[] = {
	{ .vendor = MK_ISA_VENDOR, .device = 0x7E57,
	  .reg = { { PORTS, 12, 0 }, { LINES, 24, 0 }, { MEMORY, QTD_MEM_SIZE, 1 } },
	  .irq = { LINE } },
	{ 0 }
};

MK_GROUP = { .name = "pc-testdev", .test = test, .isa = isa };
