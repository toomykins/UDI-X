/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * udi_sun4m on QEMU's sun4m machines. The IOMMU is judged by where the DMA of a disk
 * controller and of a NIC ends up, the counters by the virtual clock, power by the
 * events of QEMU, and the rest by registers.
 */
#include <stdio.h>
#include <string.h>
#define UDI_GIO_VERSION 0x101
#include <udi.h>
#define UDI_PHYSIO_VERSION 0x101
#include <udi_physio.h>
#include "boards.h"
#include "checks/nic.h"
#include "mk_gio.h"
#include "../../../drivers/udi_lance/am7990_hw.h"
#include "sun4m_gio.h"
#include "../../../drivers/common/timer/timer_gio.h"
#include "../../../drivers/common/gpio/gpio_gio.h"
#include "../../../drivers/udi_syscon_power/syscon_power_gio.h"

#define MS	1000000ull	/* ns */
#define SECOND	1000000000ull
#define PAGE	4096u
#define WINDOW	0xfc000000u

static const struct chips *chips(void)
{
	const char *m = qt_case->board->machine;

	return !strcmp(m, "LX") ? &lx_chips : !strcmp(m, "SS-10") ? &ss10_chips : !strcmp(m, "SS-20") ? &ss20_chips :
	       !strcmp(m, "SS-600MP") ? &ss600mp_chips : &ss5_chips;
}

static unsigned request(int unit, unsigned op, uint32_t low, uint32_t high, void *buf, unsigned long len)
{
	return mk_gio(unit, op, (unsigned long)high << 32 | low, buf, len, 1000);
}

static bool bound(unsigned n, const char *when)
{
	return qt_check(QT_WAIT(mk_gio_units() == (int)n, 100) && qt_bound("sun4m") == n, "%u devices have a driver and a client %s",
			n, when);
}

static unsigned events(int unit)
{
	return mk_gio_events(unit, NULL);
}

/* Requests that must fail and change nothing */
struct bad { uint32_t op, low, high, len; unsigned status; };

static void refuses(int unit, const struct bad *bad, unsigned n)
{
	static uint8_t zero[8192];
	unsigned i, good = 0;

	for (i = 0; i < n; i++) {
		unsigned status = request(unit, bad[i].op, bad[i].low, bad[i].high, zero, bad[i].len);

		if (status == bad[i].status)
			good++;
		else
			qt_log("bad request %u: status 0x%x", i, status);
	}
	qt_check(good == n, "%u of %u malformed requests are refused", good, n);
}
#define REFUSES(unit, table) refuses(unit, table, sizeof(table) / sizeof *(table))

/* ---- IOMMU --------------------------------------------------------------------------- */

/* The test drives the ESP as firmware would, with one request at a time. */
#define ESP_COUNT_LOW	0x00
#define ESP_COUNT_MID	0x04
#define ESP_FIFO	0x08
#define ESP_COMMAND	0x0c
#define ESP_STATUS	0x10		/* bit 7: an interrupt */
#define ESP_TARGET	0x10
#define ESP_INTERRUPT	0x14		/* a read clears it */
#define DMA_CONTROL	0x00
#define DMA_ADDRESS	0x04

#define DISK_SIZE	(1 << 20)
#define BLOCK		512u
#define SCRATCH		(DISK_SIZE / BLOCK - 1)	/* a block for writes from nowhere */

static uint8_t disk[DISK_SIZE];

static void make_disk(void)
{
	qt_pattern(disk, sizeof disk, 0x4d);
	qt_save("disk.img", disk, sizeof disk);
}

static void esp(unsigned reg, unsigned value)
{
	qt_write(chips()->esp + reg, 1, QT_BIG, value);
}

static bool esp_done(void)
{
	qt_qemu_finish();
	if (!QT_WAIT(qt_read(chips()->esp + ESP_STATUS, 1, QT_BIG) & 0x80, 1000))
		return false;
	qt_read(chips()->esp + ESP_INTERRUPT, 1, QT_BIG);
	return true;
}

/* Move blocks between the disk and SBus addresses. */
static bool transfer(bool write, unsigned block, uint32_t bus, unsigned size)
{
	const uint8_t command[11] = { 0x80, write ? 0x2a : 0x28, 0, 0, 0, (uint8_t)(block >> 8), (uint8_t)block, 0, 0,
				      (uint8_t)(size / BLOCK), 0 };
	unsigned i;
	static bool ready;
	bool ok;

	if (!ready) {
		ready = true;
		esp(ESP_COMMAND, 0x02);
		esp(ESP_COMMAND, 0x00);
		for (i = 0; i < 7; i++)
			esp(ESP_FIFO, i ? 0 : 0x80);	/* TEST UNIT READY takes the unit attention */
		esp(ESP_TARGET, 0);
		esp(ESP_COMMAND, 0x42);
		esp_done();
		esp(ESP_COMMAND, 0x11);
		esp_done();
		esp(ESP_COMMAND, 0x12);
		esp_done();
	}
	esp(ESP_COMMAND, 0x02);				/* reset the chip */
	esp(ESP_COMMAND, 0x00);
	esp(ESP_COMMAND, 0x01);				/* clear the FIFO */
	esp(ESP_TARGET, 0);
	for (i = 0; i < sizeof command; i++)
		esp(ESP_FIFO, command[i]);
	esp(ESP_COMMAND, 0x42);				/* select with ATN */
	ok = esp_done();
	qt_write(chips()->espdma + DMA_CONTROL, 4, QT_BIG, 0);
	qt_write(chips()->espdma + DMA_ADDRESS, 4, QT_BIG, bus);
	qt_write(chips()->espdma + DMA_CONTROL, 4, QT_BIG, write ? 0x200 : 0x300);
	esp(ESP_COUNT_LOW, size & 0xff);
	esp(ESP_COUNT_MID, size >> 8);
	esp(ESP_COMMAND, 0x90);				/* transfer by DMA */
	ok = ok && esp_done();
	esp(ESP_COMMAND, 0x11);				/* status and message */
	ok = ok && esp_done() && qt_read(chips()->esp + ESP_FIFO, 1, QT_BIG) == 0;
	qt_read(chips()->esp + ESP_FIFO, 1, QT_BIG);
	esp(ESP_COMMAND, 0x12);				/* accept the message */
	return ok && esp_done();
}

static unsigned map(uint32_t bus, const uint32_t *frame, unsigned n, unsigned flags)
{
	return request(0, SUN4M_IOMMU_MAP, bus, flags, (void *)frame, n * 4);
}

static unsigned unmap(uint32_t bus, unsigned n)
{
	return request(0, SUN4M_IOMMU_UNMAP, bus, n, NULL, 0);
}

static uint32_t iommu_reg(unsigned offset)
{
	return (uint32_t)qt_read(chips()->iommu + offset, 4, QT_BIG);
}

/* The entry of a page in the table that the IOMMU uses now */
static uint32_t entry(uint32_t bus)
{
	return (uint32_t)qt_read(((uint64_t)iommu_reg(4) << 4) + (bus - WINDOW) / PAGE * 4, 4, QT_BIG);
}

/* The model has no TLB, but its register for flushes keeps the last write. The driver writes 0. */
#define FLUSH		0x14
#define NO_FLUSH	0x5a5a5a5au
static void mark_flush(void)
{
	qt_write(chips()->iommu + FLUSH, 4, QT_BIG, NO_FLUSH);
}

static void *page(uint32_t frame)
{
	return qt_ram((uint64_t)frame * PAGE, PAGE);
}

/* One access that the IOMMU must stop */
static void faults(bool write, uint32_t bus, uint32_t at, const char *what)
{
	uint32_t f[3];
	unsigned before = events(0), code = 0;

	request(0, SUN4M_IOMMU_FAULTS, 0, 0, f, 12);
	transfer(write, SCRATCH, bus, BLOCK);
	qt_run(1000);
	qt_check(mk_gio_events(0, &code) > before && code == SUN4M_IOMMU_EVENT_FAULT, "%s: an event", what);
	qt_check(request(0, SUN4M_IOMMU_FAULTS, 0, 0, f, 12) == UDI_OK && f[0] && f[1] & SUN4M_AFSR_ERROR &&
		 !(f[1] & SUN4M_AFSR_READ) == !write && f[2] == at, "%u faults, the last one at 0x%08x, status 0x%08x",
		 f[0], f[2], f[1]);
	qt_check(request(0, SUN4M_IOMMU_FAULTS, 0, 0, f, 12) == UDI_OK && !f[0] && !f[1] && !f[2], "told once");
}

static bool prom_values(void)
{
	return iommu_reg(4) == PROM_BASE && iommu_reg(0) == ((uint32_t)chips()->iommu_chip << 24 | PROM_CONTROL);
}

static void iommu(void)
{
	/* Far apart and in no order */
	static const uint32_t frame[4] = { 0x0a00, 0x0903, 0x0ff0, 0x0901 };
	static const uint32_t last = 0xfffff000u, bus = WINDOW + 5 * PAGE;
	static const struct bad bad[] = {
		{ SUN4M_IOMMU_MAP, WINDOW - PAGE, 0, 4, UDI_STAT_NOT_UNDERSTOOD },
		{ SUN4M_IOMMU_MAP, WINDOW + 0x200000 + 4, 0, 4, UDI_STAT_NOT_UNDERSTOOD },
		{ SUN4M_IOMMU_MAP, WINDOW + 0x200000, 4, 4, UDI_STAT_NOT_UNDERSTOOD },
		{ SUN4M_IOMMU_MAP, WINDOW + 0x200000, 0, 0, UDI_STAT_NOT_UNDERSTOOD },
		{ SUN4M_IOMMU_MAP, WINDOW + 0x200000, 0, 6, UDI_STAT_NOT_UNDERSTOOD },
		{ SUN4M_IOMMU_MAP, WINDOW + 0x200000, 0, 4100, UDI_STAT_NOT_UNDERSTOOD },
		{ SUN4M_IOMMU_MAP, 0xfffff000u, 0, 8, UDI_STAT_NOT_UNDERSTOOD },
		{ SUN4M_IOMMU_MAP, WINDOW + 4 * PAGE, 0, 8, UDI_STAT_NOT_UNDERSTOOD },	/* one is in use */
		{ SUN4M_IOMMU_UNMAP, WINDOW + 7 * PAGE, 3, 0, UDI_STAT_NOT_UNDERSTOOD },	/* one is not */
		{ SUN4M_IOMMU_UNMAP, WINDOW + 5 * PAGE, 0, 0, UDI_STAT_NOT_UNDERSTOOD },
		{ SUN4M_IOMMU_UNMAP, WINDOW + 5 * PAGE, 0xffffffffu, 0, UDI_STAT_NOT_UNDERSTOOD },
		{ SUN4M_IOMMU_UNMAP, WINDOW + 5 * PAGE, 1, 4, UDI_STAT_NOT_UNDERSTOOD },
		{ SUN4M_IOMMU_INFO, 0, 0, 16, UDI_STAT_NOT_UNDERSTOOD },
		{ SUN4M_IOMMU_INFO, 1, 0, 12, UDI_STAT_NOT_UNDERSTOOD },
		{ SUN4M_IOMMU_FAULTS, 0, 1, 12, UDI_STAT_NOT_UNDERSTOOD },
		{ UDI_GIO_OP_READ, 0, 0, 4, UDI_STAT_NOT_SUPPORTED },
		{ UDI_GIO_OP_CUSTOM + 9, 0, 0, 0, UDI_STAT_NOT_SUPPORTED },
	};
	static uint32_t many[SUN4M_IOMMU_PAGES];
	uint8_t want[4 * PAGE], untouched[PAGE], after[DISK_SIZE];
	uint32_t w[3], beyond[2] = { 0x0a01, 0x1000000 };
	unsigned i, n, status, before, ok, terminated;

	if (!bound(1, "at first"))
		return;
	qt_check(mk_gio_size(0) == 64 << 20 && request(0, SUN4M_IOMMU_INFO, 0, 0, w, 12) == UDI_OK && w[0] == WINDOW &&
		 w[1] == 64 << 20 && w[2] == chips()->iommu_chip, "a window of 64 MiB, chip 0x%02x", w[2]);
	qt_check(iommu_reg(4) != PROM_BASE && iommu_reg(0) == ((uint32_t)chips()->iommu_chip << 24 | 2 << 2 | 1),
		 "the IOMMU is on, with another table");

	/* From the disk to memory. The transfer begins and ends within a page. */
	memset(untouched, 0x3c, sizeof untouched);
	for (i = 0; i < 4; i++)
		memcpy(page(frame[i]), untouched, PAGE);
	mark_flush();
	qt_check(map(bus, frame, 4, SUN4M_IOMMU_WRITE) == UDI_OK && !iommu_reg(FLUSH) && entry(bus) == (frame[0] << 8 | 6) &&
		 entry(bus + 3 * PAGE) == (frame[3] << 8 | 6), "four pages are mapped, and the TLB is flushed");
	if (qt_fault("other-page")) {
		qt_write(((uint64_t)iommu_reg(4) << 4) + 6 * 4, 4, QT_BIG, frame[2] << 8 | 6);
		qt_write(((uint64_t)iommu_reg(4) << 4) + 7 * 4, 4, QT_BIG, frame[1] << 8 | 6);
	}
	qt_check(transfer(false, 7, bus + 0x200, 24 * BLOCK), "24 blocks read by DMA");
	memset(want, 0x3c, sizeof want);
	memcpy(want + 0x200, disk + 7 * BLOCK, 24 * BLOCK);
	for (i = n = 0; i < 4; i++)
		n += !memcmp(page(frame[i]), want + i * PAGE, PAGE);
	qt_check(n == 4, "%u of 4 pages have what they should", n);

	/* And back, from a page that devices may only read, at the end of the window */
	qt_pattern(page(0x0b00), PAGE, 77);
	qt_check(map(last, &(uint32_t){ 0x0b00 }, 1, SUN4M_IOMMU_CACHE) == UDI_OK && entry(last) == (0x0b00 << 8 | 0x82),
		 "the last page is mapped to read");
	qt_check(transfer(true, 100, last, PAGE), "8 blocks written by DMA");
	faults(false, last + 0x400, last, "a write to it");
	qt_pattern(untouched, PAGE, 77);
	qt_check(!memcmp(page(0x0b00), untouched, PAGE), "it has not changed");

	mark_flush();
	REFUSES(0, bad);
	qt_check(map(WINDOW + 0x200000, beyond, 2, 0) == UDI_STAT_NOT_UNDERSTOOD, "nor is an address of more than 36 bits taken");
	for (i = n = 0; i < 1024; i++)
		n += entry(WINDOW + i * PAGE) != 0;
	qt_check(n == 4 && !entry(WINDOW + 0x200000) && iommu_reg(FLUSH) == NO_FLUSH, "and nothing has changed");

	qt_check(unmap(bus + PAGE, 2) == UDI_OK && !iommu_reg(FLUSH) && entry(bus) && !entry(bus + PAGE) && !entry(bus + 2 * PAGE) &&
		 entry(bus + 3 * PAGE), "two pages are taken away");
	faults(true, bus + PAGE, bus + PAGE, "a read from there");
	faults(false, WINDOW + 0x3000000, WINDOW + 0x3000000, "a write to a page that never was mapped");
	qt_check(map(bus + PAGE, &frame[3], 1, SUN4M_IOMMU_WRITE) == UDI_OK && transfer(false, 300, bus + PAGE, PAGE) &&
		 !memcmp(page(frame[3]), disk + 300 * BLOCK, PAGE), "a page is used again for another");

	/* Whole tables */
	for (i = 0; i < SUN4M_IOMMU_PAGES; i++)
		many[i] = 0x2000 + i * 3;
	for (i = n = 0; i < 4; i++)
		n += map(WINDOW + 0x1000000 + i * SUN4M_IOMMU_PAGES * PAGE, many, SUN4M_IOMMU_PAGES, 0) == UDI_OK;
	for (i = 0; i < 4 * SUN4M_IOMMU_PAGES; i++)
		n += entry(WINDOW + 0x1000000 + i * PAGE) == (many[i % SUN4M_IOMMU_PAGES] << 8 | 2);
	qt_check(n == 4 + 4 * SUN4M_IOMMU_PAGES && unmap(WINDOW + 0x1000000, 4 * SUN4M_IOMMU_PAGES) == UDI_OK &&
		 !entry(WINDOW + 0x1000000) && !entry(WINDOW + 0x1ffffff / PAGE * PAGE), "16 MiB at a time");

	qt_check(qt_interrupts("iommu") >= 3, "%lu interrupts", qt_interrupts("iommu"));

	/* An unbind with work to do, and what it leaves */
	before = events(0);
	for (i = 0; i < 6; i++)
		mk_gio_start(0, (int)i, SUN4M_IOMMU_MAP, WINDOW + 0x800000 + i * PAGE, many, 4);
	mark_flush();
	qt_unbind("sun4m");
	for (i = ok = terminated = 0; i < 6; i++)
		if (mk_gio_done(0, (int)i, &status, NULL)) {
			ok += status == UDI_OK;
			terminated += status == UDI_STAT_TERMINATED;
		}
	qt_check(ok + terminated == 6 && before == events(0), "unbinding answered 6 requests, %u of them as terminated", terminated);
	qt_check(prom_values() && !iommu_reg(FLUSH), "the IOMMU has the table of the PROM again, and is flushed");
	qt_rescan();
	if (bound(1, "again"))
		qt_check(!entry(bus) && map(bus, frame, 1, SUN4M_IOMMU_WRITE) == UDI_OK && transfer(false, 40, bus, PAGE) &&
			 !memcmp(page(frame[0]), disk + 40 * BLOCK, PAGE), "nothing was mapped, and it works");
	/* The client goes alone. */
	mark_flush();
	qt_unbind("giomap");
	qt_check(!entry(bus) && !iommu_reg(FLUSH), "a client that goes leaves nothing mapped");

	qt_qemu_finish();
	qt_load("disk.img", 0, after, sizeof after);
	qt_pattern(disk + 100 * BLOCK, PAGE, 77);
	memcpy(disk + SCRATCH * BLOCK, after + SCRATCH * BLOCK, BLOCK);
	qt_check(!memcmp(after, disk, sizeof disk), "the disk has what was written, and nothing else");
}

/* ---- a LANCE behind it --------------------------------------------------------------- */

/* The other DMA engine, ledma, has the upper 8 bits of its addresses in a register. The
 * test drives the LANCE as firmware would. */
#define LEDMA		0xef0400010ull
#define LE		0xef0c00000ull
#define FRAME		1200u
#define LE_BUS		(WINDOW + 0x123000)	/* 3 pages: tables, frame out, frame in */

static void le(unsigned reg, unsigned value)
{
	qt_write(LE + 2, 2, QT_BIG, reg);
	qt_write(LE, 2, QT_BIG, value);
}

static unsigned csr0(void)
{
	qt_write(LE + 2, 2, QT_BIG, 0);
	return (unsigned)qt_read(LE, 2, QT_BIG);
}

static void half(uint8_t *p, unsigned index, unsigned v)
{
	p[index * 2] = (uint8_t)(v >> 8);
	p[index * 2 + 1] = (uint8_t)v;
}

/* A ring of one buffer, whose descriptor is at half-word h of the tables */
static void ring(uint8_t *tables, unsigned h, unsigned base, uint32_t buffer, unsigned flags, unsigned size)
{
	half(tables, base, (LE_BUS + h * 2) & 0xffff);
	half(tables, base + 1, (LE_BUS + h * 2) >> 16 & 0xff);
	half(tables, h, buffer & 0xffff);
	half(tables, h + 1, flags << 8 | (buffer >> 16 & 0xff));
	half(tables, h + 2, 0x10000 - size);
	half(tables, h + 3, 0);
}

static void lance(void)
{
	static const uint32_t frame[3] = { 0x0c07, 0x0905, 0x0a03 };
	uint8_t *tables, out[FRAME], got[NIC_MAX], back[FRAME];
	uint32_t f[3];
	size_t n;

	if (!bound(1, "at first"))
		return;
	nic_frame(out, nic_peer, (const uint8_t[6]){ 8, 0, 0x20, 1, 2, 3 }, FRAME, 1);
	nic_frame(back, (const uint8_t[6]){ 0xff, 0xff, 0xff, 0xff, 0xff, 0xff }, nic_peer, FRAME, 2);
	tables = page(frame[0]);
	memset(tables, 0, PAGE);
	memcpy(page(frame[qt_fault("other-page") ? 2 : 1]), out, FRAME);
	ring(tables, 32, 8, LE_BUS + PAGE, 0, NIC_MAX);		/* not to receive yet */
	ring(tables, 40, 10, LE_BUS + PAGE, 0x83, FRAME);	/* to send, first and last */
	qt_check(map(LE_BUS, frame, 3, SUN4M_IOMMU_WRITE) == UDI_OK, "three pages are mapped");

	qt_write(LEDMA + 12, 4, QT_BIG, LE_BUS & 0xff000000);
	le(0, CSR0_STOP);
	le(3, CSR3_BSWP);
	le(1, LE_BUS & 0xffff);
	le(2, LE_BUS >> 16 & 0xff);
	le(0, CSR0_INIT);
	qt_check(QT_WAIT(csr0() & CSR0_IDON, 10), "the LANCE has read its tables");
	le(0, CSR0_IDON | CSR0_STRT);
	le(0, CSR0_TDMD);
	n = qt_receive_frame("wire", got, sizeof got, 1000);
	qt_check(n == FRAME && !memcmp(got, out, FRAME), "a frame of %u bytes was sent", (unsigned)n);
	qt_check(QT_WAIT(!(tables[41 * 2] & 0x80), 10), "the descriptor says so");

	le(0, CSR0_STOP);
	ring(tables, 32, 8, LE_BUS + 2 * PAGE, 0x80, NIC_MAX);
	le(3, CSR3_BSWP);
	le(1, LE_BUS & 0xffff);
	le(2, LE_BUS >> 16 & 0xff);
	le(0, CSR0_INIT);
	QT_WAIT(csr0() & CSR0_IDON, 10);
	le(0, CSR0_IDON | CSR0_STRT);
	qt_send_frame("wire", back, FRAME);
	qt_check(QT_WAIT(!(tables[33 * 2] & 0x80), 1000) && !memcmp(page(frame[2]), back, FRAME) &&
		 !memcmp(page(frame[qt_fault("other-page") ? 2 : 1]), out, FRAME), "a frame was received");
	qt_check(request(0, SUN4M_IOMMU_FAULTS, 0, 0, f, 12) == UDI_OK && !f[0], "without a fault");

	/* Without its tables it cannot start. */
	le(0, CSR0_STOP);
	qt_check(unmap(LE_BUS, 1) == UDI_OK, "its tables are taken away");
	le(1, LE_BUS & 0xffff);
	le(2, LE_BUS >> 16 & 0xff);
	le(0, CSR0_INIT);
	qt_run(1000);
	qt_check(request(0, SUN4M_IOMMU_FAULTS, 0, 0, f, 12) == UDI_OK && f[0] && f[1] & SUN4M_AFSR_READ && f[2] == LE_BUS,
		 "it cannot read them at 0x%08x", f[2]);
	le(0, CSR0_STOP);
	qt_unbind("sun4m");
	qt_check(prom_values(), "the IOMMU has the table of the PROM again");
}

/* ---- counters ------------------------------------------------------------------------- */

struct state {
	uint32_t mode, count;
	uint64_t elapsed, period;
};

static unsigned start(unsigned timer, unsigned mode, uint64_t ns)
{
	uint32_t time[2] = { (uint32_t)(ns / SECOND), (uint32_t)(ns % SECOND) };

	return request(0, TIMER_GIO_OP_START, timer, mode, time, sizeof time);
}

static unsigned stop(unsigned timer)
{
	return request(0, TIMER_GIO_OP_STOP, timer, 0, NULL, 0);
}

static struct state look(unsigned timer)
{
	uint32_t w[6];

	if (request(0, TIMER_GIO_OP_READ, timer, 0, w, sizeof w) != UDI_OK)
		qt_fatal("READ failed");
	return (struct state){ w[0], w[1], w[2] * SECOND + w[3], w[4] * SECOND + w[5] };
}

static uint64_t distance(uint64_t a, uint64_t b)
{
	return a > b ? a - b : b - a;
}

/* The registers of a counter. The last one is the system's. A read of the limit would clear
 * an interrupt. */
static uint64_t counter_at(unsigned timer)
{
	return qt_case->devices[0]->regs[timer].base;
}
static uint32_t limit(unsigned timer)
{
	return (uint32_t)qt_read(counter_at(timer), 4, QT_BIG) & 0x7fffffff;
}

static void counter(unsigned t)
{
	static const struct { uint64_t ns; unsigned count; } periods[] = {
		{ 10000, 200 }, { 100000, 50 }, { MS, 50 }, { 7 * MS + 654500, 5 },
	};
	struct state s;
	uint64_t began, took, told = 0, before, off, worst = 0;
	unsigned i, n, seen, back = 0;

	for (i = 0; i < sizeof periods / sizeof *periods; i++) {
		uint64_t ns = periods[i].ns;

		seen = events(0);
		n = periods[i].count;
		if (start(t, TIMER_GIO_REPEAT, qt_fault("other-period") ? ns * 11 / 10 : ns) != UDI_OK)
			qt_fatal("START failed");
		began = qt_now();
		qt_check(limit(t) == (ns / 500 + 1) << 9 && look(t).period == ns, "counter %u, %llu ns: limit 0x%08x", t,
			 (unsigned long long)ns, limit(t));
		if (!QT_WAIT(events(0) - seen >= n, ns * n / MS + 100))
			qt_fatal("only %u expiries of %u", events(0) - seen, n);
		took = qt_now() - began;
		mk_gio_events(0, &seen);
		qt_check(seen == t && took >= ns * n && took <= ns * n + 25000, "%u of them took %llu ns", n,
			 (unsigned long long)took);
	}

	/* Time as a client would tell it: it never goes back and keeps up. */
	start(t, TIMER_GIO_REPEAT, MS);
	began = qt_now();
	for (i = 0; i < 1000; i++) {
		before = told;
		s = look(t);
		told = s.count * s.period + s.elapsed;
		back += told < before || s.elapsed >= s.period;
		off = distance(told, qt_now() - began);
		worst = off > worst ? off : worst;
		qt_run(37 + i % 50);
	}
	qt_check(!back && s.count > 50 && worst <= 1000, "the time never went back in %u periods, and was at most %llu ns off",
		 s.count, (unsigned long long)worst);

	/* The interrupt is held up. READ counts, and then it does not count again. */
	QT_WAIT(look(t).elapsed < 100000, 10);
	n = look(t).count;
	seen = events(0);
	qt_hold_interrupts(true);
	qt_run(1200);
	s = look(t);
	qt_check(s.count == n + 1 && events(0) == seen + 1 && s.elapsed < 400000, "an expiry counts before its interrupt");
	qt_hold_interrupts(false);
	qt_run(100);
	qt_check(look(t).count == n + 1 && events(0) == seen + 1, "and not twice");
	qt_inject("counter", t, 4, 0x7ffffe00, 1);
	s = look(t);
	qt_check(!qt_injections_left() && !s.elapsed, "a counter beyond its limit is not a time");

	qt_check(stop(t) == UDI_OK && !limit(t), "STOP");
	seen = events(0);
	n = look(t).count;
	qt_run(20000);
	s = look(t);
	qt_check(events(0) == seen && s.mode == TIMER_GIO_STOPPED && s.count == n && !s.elapsed, "it has stopped");

	began = qt_now();
	qt_check(start(t, TIMER_GIO_ONCE, 5 * MS) == UDI_OK && look(t).mode == TIMER_GIO_ONCE &&
		 QT_WAIT(events(0) != seen, 100), "once");
	took = qt_now() - began;
	qt_run(50000);
	s = look(t);
	qt_check(took >= 5 * MS && took <= 5 * MS + 25000 && events(0) == seen + 1 && s.mode == TIMER_GIO_STOPPED &&
		 s.count == 1 && !s.elapsed && !limit(t), "after %llu ns, and has stopped", (unsigned long long)took);

	/* START forgets an expiry whose interrupt is held up. */
	seen = events(0);
	start(t, TIMER_GIO_ONCE, MS);
	qt_hold_interrupts(true);
	qt_run(1500);
	qt_check(start(t, TIMER_GIO_ONCE, 20 * MS) == UDI_OK, "START before the interrupt");
	qt_hold_interrupts(false);
	qt_run(15000);
	s = look(t);
	qt_check(events(0) == seen && s.mode == TIMER_GIO_ONCE && !s.count && distance(s.elapsed, 15 * MS) < 25000,
		 "the old expiry is not counted");
	qt_run(6000);
	qt_check(events(0) == seen + 1 && look(t).count == 1, "the new one is");
}

static void counters(void)
{
	static uint32_t time[2] = { 0, 1000000 }, w[6][6];
	unsigned n = chips()->cpus + 1u, i, status, ok = 0, terminated = 0, seen, total;
	const struct bad bad[] = {
		{ TIMER_GIO_OP_START, 0, 1, 8, UDI_STAT_NOT_UNDERSTOOD },		/* no time at all */
		{ TIMER_GIO_OP_START, 0, 0, 8, UDI_STAT_NOT_UNDERSTOOD },
		{ TIMER_GIO_OP_START, 0, 3, 8, UDI_STAT_NOT_UNDERSTOOD },
		{ TIMER_GIO_OP_START, n, 1, 8, UDI_STAT_NOT_UNDERSTOOD },
		{ TIMER_GIO_OP_START, 0, 1, 4, UDI_STAT_NOT_UNDERSTOOD },
		{ TIMER_GIO_OP_STOP, n, 0, 0, UDI_STAT_NOT_UNDERSTOOD },
		{ TIMER_GIO_OP_STOP, 0x100, 0, 0, UDI_STAT_NOT_UNDERSTOOD },
		{ TIMER_GIO_OP_READ, 0, 0, 20, UDI_STAT_NOT_UNDERSTOOD },
		{ TIMER_GIO_OP_READ, 0, 1, 24, UDI_STAT_NOT_UNDERSTOOD },
		{ TIMER_GIO_OP_LIMITS, n, 0, 16, UDI_STAT_NOT_UNDERSTOOD },
		{ UDI_GIO_OP_READ, 0, 0, 8, UDI_STAT_NOT_SUPPORTED },
		{ UDI_GIO_OP_CUSTOM + 9, 0, 0, 0, UDI_STAT_NOT_SUPPORTED },
	};
	uint32_t l[4];
	struct state s;

	if (!bound(1, "at first"))
		return;
	qt_check(mk_gio_size(0) == n && request(0, TIMER_GIO_OP_LIMITS, n - 1, 0, l, 16) == UDI_OK && !l[0] && l[1] == 10000 &&
		 l[2] == 2 && l[3] == 97151000, "%u counters, from %u ns to %u.%09u s", n, l[1], l[2], l[3]);
	qt_check(!qt_read(counter_at(n - 1) + 0x10, 4, QT_BIG), "none of them measures user time");
	for (i = 0; i < n; i++)
		counter(i);

	start(0, TIMER_GIO_REPEAT, 100 * MS);
	REFUSES(0, bad);
	qt_check(start(0, TIMER_GIO_ONCE, 9000) == UDI_STAT_NOT_UNDERSTOOD &&
		 start(0, TIMER_GIO_ONCE, 2 * SECOND + 98 * MS) == UDI_STAT_NOT_UNDERSTOOD &&
		 start(0, TIMER_GIO_ONCE, 3 * SECOND) == UDI_STAT_NOT_UNDERSTOOD, "so are times beyond the limits");
	s = look(0);
	qt_check(s.mode == TIMER_GIO_REPEAT && s.period == 100 * MS, "which changes nothing");
	qt_inject("counter", 0, 4, 0xffffffff, 3);
	qt_check(request(0, TIMER_GIO_OP_READ, 0, 0, w[0], 24) == UDI_STAT_HW_PROBLEM && stop(0) == UDI_STAT_HW_PROBLEM &&
		 start(0, TIMER_GIO_ONCE, MS) == UDI_STAT_HW_PROBLEM && !qt_injections_left(), "requests fail when nothing answers");

	/* All at once */
	seen = events(0);
	for (i = 0; i < n; i++)
		start(i, TIMER_GIO_REPEAT, (3 + i) * MS);
	qt_run(60500);
	for (i = ok = total = 0; i < n; i++) {
		ok += look(i).count == 60 / (3 + i);
		total += 60 / (3 + i);
	}
	qt_check(ok == n && events(0) - seen == total,
		 "together: %u of %u have the right number, %u events", ok, n, events(0) - seen);

	/* With a queue of requests */
	for (i = 0; i < 6; i++)
		mk_gio_start(0, (int)i, i & 1 ? TIMER_GIO_OP_START : TIMER_GIO_OP_READ,
			     i & 1 ? (unsigned long)TIMER_GIO_REPEAT << 32 : 0, i & 1 ? time : w[i], i & 1 ? 8 : 24);
	qt_unbind("sun4m");
	for (i = ok = 0; i < 6; i++)
		if (mk_gio_done(0, (int)i, &status, NULL)) {
			ok += status == UDI_OK;
			terminated += status == UDI_STAT_TERMINATED;
		}
	qt_check(ok + terminated == 6, "unbinding answered 6 requests, %u of them as terminated", terminated);
	for (i = ok = 0; i < n; i++)
		ok += !limit(i);
	qt_check(ok == n, "and all counters run free");
}

/* ---- power ----------------------------------------------------------------------------- */

/* The next event of the kind is there and has the reason. No other one is. */
static bool ended(const char *name, const char *reason)
{
	const char *other = strcmp(name, "RESET") ? "RESET" : "SHUTDOWN", *line;
	char text[100];

	snprintf(text, sizeof text, "\"reason\": \"%s\"", reason);
	qt_qemu_finish();
	qt_qmp("{\"execute\": \"query-status\"}");
	line = qt_qmp_event(name);
	return line && strstr(line, text) && strstr(line, "\"guest\": true") && !qt_qmp_event(name) && !qt_qmp_event(other);
}

static bool goes_on(void)
{
	qt_qemu_finish();
	qt_qmp("{\"execute\": \"query-status\"}");
	return !qt_qmp_event("SHUTDOWN") && !qt_qmp_event("RESET");
}

static void ends(int unit, unsigned op, const char *name, const char *reason)
{
	uint64_t began = qt_now();
	unsigned status;

	if (qt_fault("other-operation"))
		op = op == POWER_GIO_OP_OFF ? POWER_GIO_OP_RESET : POWER_GIO_OP_OFF;
	if (mk_gio_start(unit, 0, op, 0, NULL, 0))
		qt_fatal("not accepted");
	qt_run(1000);
	qt_check(ended(name, reason), "%s, %s", name, reason);
	qt_check(QT_WAIT(mk_gio_done(unit, 0, &status, NULL), 1100) && status == UDI_STAT_NOT_RESPONDING &&
		 qt_now() - began >= SECOND, "as the machine goes on there is an answer after a second");
}

/* Power control comes first, and so does its interrupt handler. A read of the IOMMU's status
 * takes QEMU's line down, also if the power failure had raised it: the model joins the two
 * without an OR gate. */
static void power(void)
{
	static const struct bad bad[] = {
		{ POWER_GIO_OP_OFF, 1, 0, 0, UDI_STAT_NOT_UNDERSTOOD },
		{ POWER_GIO_OP_OFF, 0, 1, 0, UDI_STAT_NOT_UNDERSTOOD },
		{ POWER_GIO_OP_RESET, 1, 0, 0, UDI_STAT_NOT_UNDERSTOOD },
		{ POWER_GIO_OP_RESET, 0, 0, 4, UDI_STAT_NOT_UNDERSTOOD },
		{ POWER_GIO_OP_FAIL, 0, 0, 0, UDI_STAT_NOT_SUPPORTED },
		{ UDI_GIO_OP_READ, 0, 0, 4, UDI_STAT_NOT_SUPPORTED },
	};
	const struct chips *c = chips();
	unsigned code = 0, status, i;

	if (!bound(2, "at first"))
		return;
	qt_check(goes_on(), "binding does nothing");
	if (c->config) {
		qt_check(qt_read(c->config, 1, QT_BIG) == 0x08, "power failures are detected");
		for (i = 1; i <= 2; i++) {
			qt_qmp("{\"execute\": \"system_powerdown\"}");
			qt_run(1000);
			qt_check(mk_gio_events(0, &code) == i && code == SUN4M_POWER_EVENT_FAILING && !events(1) &&
				 !(qt_read(c->aux2, 1, QT_BIG) & 0x20) && qt_interrupts("power") == i,
				 "the power fails: event %u, and not one of the IOMMU on the same line", i);
		}
	}
	REFUSES(0, bad);
	qt_check(goes_on(), "and do nothing");
	ends(0, POWER_GIO_OP_OFF, "SHUTDOWN", "guest-shutdown");
	ends(0, POWER_GIO_OP_RESET, "RESET", "guest-reset");
	qt_check(qt_read(c->control, 4, QT_BIG) == 2, "the chip says that software did it");

	mk_gio_start(0, 0, POWER_GIO_OP_OFF, 0, NULL, 0);
	mk_gio_start(0, 1, POWER_GIO_OP_RESET, 0, NULL, 0);
	qt_run(1000);
	if (c->config)
		qt_write(c->config, 1, QT_BIG, 0x0c);
	qt_unbind("sun4m");
	for (i = 0; i < 2; i++)
		qt_check(mk_gio_done(0, (int)i, &status, NULL) && status == UDI_STAT_TERMINATED, "unbinding ends request %u", i);
	qt_check(ended("SHUTDOWN", "guest-shutdown"), "of which only the first got to the chip");
	if (c->config)
		qt_check(qt_read(c->config, 1, QT_BIG) == 0x04, "power failures are ignored again, other bits stay");
	qt_run(1100000);
}

/* ---- auxiliary I/O ----------------------------------------------------------------------- */

static uint32_t levels(void)
{
	uint32_t v = 0;

	return request(0, GPIO_GIO_OP_LEVELS, 0, 0, &v, 4) == UDI_OK ? v : ~0u;
}

static unsigned set_pins(uint32_t mask, uint32_t value)
{
	uint32_t w[2] = { mask, value };

	return request(0, GPIO_GIO_OP_WRITE, 0, 0, w, 8);
}

static void auxio(void)
{
	static const struct bad bad[] = {
		{ GPIO_GIO_OP_LEVELS, 1, 0, 4, UDI_STAT_NOT_UNDERSTOOD },
		{ GPIO_GIO_OP_LEVELS, 0, 0, 8, UDI_STAT_NOT_UNDERSTOOD },
		{ GPIO_GIO_OP_WRITE, 1, 0, 8, UDI_STAT_NOT_UNDERSTOOD },
		{ GPIO_GIO_OP_WRITE, 0, 0, 4, UDI_STAT_NOT_UNDERSTOOD },
		{ GPIO_GIO_OP_FUNCTION, 1, 0, 4, UDI_STAT_NOT_UNDERSTOOD },
		{ GPIO_GIO_OP_FUNCTION, 32, 0, 4, UDI_STAT_NOT_UNDERSTOOD },
		{ GPIO_GIO_OP_SET_FUNCTION, 0, GPIO_GIO_INPUT, 0, UDI_STAT_NOT_UNDERSTOOD },
		{ GPIO_GIO_OP_SET_FUNCTION, 5, GPIO_GIO_OUTPUT, 0, UDI_STAT_NOT_UNDERSTOOD },
		{ GPIO_GIO_OP_SET_FUNCTION, 0, GPIO_GIO_ALT(0), 0, UDI_STAT_NOT_UNDERSTOOD },
		{ GPIO_GIO_OP_SET_PULL, 0, 0, 0, UDI_STAT_NOT_SUPPORTED },
		{ UDI_GIO_OP_READ, 0, 0, 4, UDI_STAT_NOT_SUPPORTED },
	};
	const struct chips *c = chips();
	bool leds = qt_case->board == &ss600mp_bare;
	uint32_t f = 9, v;
	unsigned i, n = 0;

	if (!bound(1, "at first"))
		return;
	qt_check(mk_gio_size(0) == (leds ? 32 : 6) && levels() == 0 && !qt_read(c->aux1, 1, QT_BIG), "%lu pins, all low",
		 mk_gio_size(0));
	qt_check(set_pins(1, 1) == UDI_OK && qt_read(c->aux1, 1, QT_BIG) == 0xc1 && levels() == 1, "the system LED is on");
	qt_check(set_pins(0x0c, 0x08) == UDI_OK && qt_read(c->aux1, 1, QT_BIG) == 0xc9 && levels() == 9,
		 "another pin changes, and it stays");
	qt_check(set_pins(1, 0xfffffffe) == UDI_OK && levels() == 8, "it is off");
	qt_inject("auxio", 0, 0, 0x28, 1);
	qt_check(levels() == 0x28 && !qt_injections_left(), "a high-density disk");
	qt_check(set_pins(0x20, 0) == UDI_STAT_NOT_UNDERSTOOD && set_pins(2, 2) == UDI_STAT_NOT_UNDERSTOOD &&
		 (leds || set_pins(0x10000, 0) == UDI_STAT_NOT_UNDERSTOOD) && levels() == 8, "what is no output does not change");
	qt_check(request(0, GPIO_GIO_OP_SET_FUNCTION, 0, GPIO_GIO_OUTPUT | GPIO_GIO_HIGH, NULL, 0) == UDI_OK && levels() == 9 &&
		 request(0, GPIO_GIO_OP_SET_FUNCTION, 3, GPIO_GIO_OUTPUT, NULL, 0) == UDI_OK && levels() == 1 &&
		 request(0, GPIO_GIO_OP_SET_FUNCTION, 5, GPIO_GIO_INPUT, NULL, 0) == UDI_OK, "functions set levels");
	for (i = 0; i < 32; i++)
		if (request(0, GPIO_GIO_OP_FUNCTION, i, 0, &f, 4) == UDI_OK)
			n += f == GPIO_GIO_OUTPUT ? 1 : 100;
	qt_check(n == (leds ? 119 : 103), "%u outputs and %u input", n % 100, n / 100);
	if (leds) {
		for (i = n = 0; i < 16; i++) {
			v = 1u << SUN4M_PIN_DIAG_LED(qt_fault("other-pin") ? i ^ 1 : i);
			n += set_pins(0xffff0000, v) == UDI_OK && qt_read(c->leds, 2, QT_BIG) == 1u << i && levels() == (v | 1);
		}
		qt_check(n == 16, "%u of 16 diagnostic LEDs light up alone", n);
		qt_check(set_pins(0x00ff0001, 0x00ff0000) == UDI_OK && qt_read(c->leds, 2, QT_BIG) == 0x80ff &&
			 levels() == 0x80ff0000, "both registers at once");
	}
	REFUSES(0, bad);
	v = levels();
	qt_inject("auxio", 0, 0, 0xff, 2);
	qt_check(levels() == ~0u && set_pins(1, 1) == UDI_STAT_HW_PROBLEM && !qt_injections_left() && levels() == v,
		 "requests fail when nothing answers");
	set_pins(1, 1);
	qt_unbind("sun4m");
	qt_check(qt_read(c->aux1, 1, QT_BIG) == 0xc1, "the LED stays on without the driver");
}

/* ---- standby ------------------------------------------------------------------------------- */

/* Writes to the register in QEMU's trace */
static unsigned standby_writes(void)
{
	FILE *log = fopen(qt_path("guest-errors.log"), "r");
	unsigned n = 0, value;
	char line[300], *at;

	qt_qemu_finish();
	while (log && fgets(line, sizeof line, log))
		if ((at = strstr(line, "apc_mem_writeb")) != NULL)
			n += (at = strstr(at, "0x")) != NULL && sscanf(at, "%x", &value) == 1 && value == 1 ? 1 : 100;
	if (log)
		fclose(log);
	return n;
}

static void apc(void)
{
	static const struct bad bad[] = {
		{ SUN4M_APC_STANDBY, 1, 0, 0, UDI_STAT_NOT_UNDERSTOOD },
		{ SUN4M_APC_STANDBY, 0, 1, 0, UDI_STAT_NOT_UNDERSTOOD },
		{ SUN4M_APC_STANDBY, 0, 0, 4, UDI_STAT_NOT_UNDERSTOOD },
		{ UDI_GIO_OP_READ, 0, 0, 4, UDI_STAT_NOT_SUPPORTED },
	};

	if (!bound(1, "at first"))
		return;
	REFUSES(0, bad);
	qt_inject("apc", 0, 0, 0xff, 1);
	qt_check(request(0, SUN4M_APC_STANDBY, 0, 0, NULL, 0) == UDI_STAT_HW_PROBLEM && !standby_writes() && !qt_line_level(0),
		 "nothing has stopped the CPU so far");
	if (!qt_fault("no-request"))
		qt_check(request(0, SUN4M_APC_STANDBY, 0, 0, NULL, 0) == UDI_OK, "standby");
	qt_check(standby_writes() == 1 && qt_line_level(0), "the line that stops the CPU goes up");
	qt_check(request(0, SUN4M_APC_STANDBY, 0, 0, NULL, 0) == UDI_OK && standby_writes() == 2, "and a second time");
	qt_unbind("sun4m");
	qt_check(standby_writes() == 2, "without another write");
}

/* ---- memory controller --------------------------------------------------------------------- */

#define ECC		0xf00000000ull
#define ECC_ENABLE	0x00
#define ECC_STATUS	0x08
#define ECC_ADDRESS0	0x10
#define ECC_ADDRESS1	0x14

/* QEMU's model never finds an error. The test has this one ready, until the driver writes the
 * status, and is the interrupt line as well. */
static struct { uint32_t status, address0, address1; unsigned stuck; } error;

static void put_big(uint8_t *bytes, uint32_t v)
{
	bytes[0] = (uint8_t)(v >> 24);
	bytes[1] = (uint8_t)(v >> 16);
	bytes[2] = (uint8_t)(v >> 8);
	bytes[3] = (uint8_t)v;
}

static void ecc_errors(uint32_t offset, uint8_t *bytes, unsigned width, bool write)
{
	(void)width;
	if (error.status == 0)
		return;
	if (write && offset == ECC_STATUS) {
		if (error.stuck)
			error.stuck--;
		else
			error.status = 0;
	} else if (!write && offset == ECC_STATUS)
		put_big(bytes, error.status);
	else if (!write && offset == ECC_ADDRESS0)
		put_big(bytes, error.address0);
	else if (!write && offset == ECC_ADDRESS1)
		put_big(bytes, error.address1);
}

static bool other_device;
static bool ecc_line(void)
{
	uint32_t enable = (uint32_t)qt_read(ECC + ECC_ENABLE, 4, QT_BIG);

	return other_device || (error.status & 1 && enable & 2) || error.status & 0x2000e;
}

static struct qt_device memory = {
	.name = "memory", .compatible = { "sun4m-eccmemctl" },
	.regs = { { .base = ECC, .size = 0x24, .widths = 4, .extra = ecc_errors } }, .irqs = { QT_ASSERTED(ecc_line) },
};

static void ecc_prom(void)
{
	large_prom();
	qt_write(ECC + ECC_ENABLE, 4, QT_BIG, qt_case->board->name[3] == '6' ? 0x100 : 0x8fc);
}
#define ECC_BOARD(var, machine_, controller) SUN(var, machine_, ecc_prom, controller, "-smp", "1")
ECC_BOARD(ss10_ecc, "SS-10", 3);
ECC_BOARD(ss20_ecc, "SS-20", 3);
ECC_BOARD(ss600mp_ecc, "SS-600MP", 3);

static void one_error(uint32_t status, uint32_t address0, uint32_t address1, unsigned corrected, unsigned others)
{
	unsigned before = events(0), code = 0;
	uint32_t w[6];

	error.status = qt_fault("other-error") ? status ^ 0x400 : status;
	error.address0 = address0;
	error.address1 = address1;
	qt_run(100);
	mk_gio_events(0, &code);
	qt_check(request(0, SUN4M_ECC_STATUS, 0, 0, w, 24) == UDI_OK && w[1] == corrected && w[2] == others && w[3] == status &&
		 w[4] == address0 && w[5] == address1 && events(0) == before + 1 && !error.status &&
		 code == (status & 0x2000e ? SUN4M_ECC_EVENT_ERROR : SUN4M_ECC_EVENT_CORRECTED),
		 "status 0x%x: event %u, %u corrected and %u other errors", w[3], code, w[1], w[2]);
}

static void ecc(void)
{
	static const struct bad bad[] = {
		{ SUN4M_ECC_STATUS, 1, 0, 24, UDI_STAT_NOT_UNDERSTOOD },
		{ SUN4M_ECC_STATUS, 0, 1, 24, UDI_STAT_NOT_UNDERSTOOD },
		{ SUN4M_ECC_STATUS, 0, 0, 20, UDI_STAT_NOT_UNDERSTOOD },
		{ UDI_GIO_OP_READ, 0, 0, 4, UDI_STAT_NOT_SUPPORTED },
	};
	const struct qt_board *b = qt_case->board;
	uint32_t chip = b == &ss10_ecc ? 0x10 : b == &ss20_ecc ? 0x20 : 0, set = b == &ss600mp_ecc ? 0x100 : 0x8fc, w[6];
	unsigned before;

	if (!bound(1, "at first"))
		return;
	qt_check(request(0, SUN4M_ECC_STATUS, 0, 0, w, 24) == UDI_OK && w[0] == chip && !w[1] && !w[2] && !w[3], "chip 0x%02x", w[0]);
	qt_check(qt_read(ECC + ECC_ENABLE, 4, QT_BIG) == (chip << 24 | set | 3), "memory is checked, and other settings are kept");
	one_error(0x00004531, 0x8000003f, 0x12345678, 1, 0);
	one_error(0x00010008, 0x90000001, 0xfffffff8, 1, 1);
	one_error(0x00020000, 0, 0, 1, 2);
	one_error(0x00000001, 0, 8, 2, 2);
	/* A bad chip: the driver counts each error and goes on. */
	before = events(0);
	error.status = 1;
	error.stuck = 101;
	qt_run(1000);
	qt_check(!error.status && request(0, SUN4M_ECC_STATUS, 0, 0, w, 24) == UDI_OK && w[1] > 20 && events(0) > before &&
		 qt_read(ECC + ECC_ENABLE, 4, QT_BIG) == (chip << 24 | set | 3), "after %u in a row the interrupt is still on", w[1] - 2);
	other_device = true;
	qt_run(10);
	other_device = false;
	qt_check(qt_unclaimed() && request(0, SUN4M_ECC_STATUS, 0, 0, w + 0, 24) == UDI_OK, "another device's interrupt is not taken");
	REFUSES(0, bad);
	qt_unbind("sun4m");
	qt_check(qt_read(ECC + ECC_ENABLE, 4, QT_BIG) == (chip << 24 | set), "the settings are the PROM's again");
	memory.regs[0].size = 0x14;
	qt_rescan();
	QT_WAIT(false, 10);
	qt_check(!qt_bound("sun4m"), "not bound: too few registers");
	memory.regs[0].size = 0x24;
	qt_inject("memory", 0, 0, 0x3000000c, 1);
	qt_rescan();
	QT_WAIT(false, 10);
	qt_check(!qt_bound("sun4m") && !qt_injections_left(), "not bound: an unknown chip");
	qt_rescan();
	bound(1, "again");
}

/* ---- every machine ------------------------------------------------------------------------- */

/* A little of each device, all of them at once */
static void machine(void)
{
	const struct chips *c = chips();
	uint32_t frame = 0x900, w[2] = { 0, 2000000 }, led[2] = { 1, 1 };
	unsigned t, n = 0;

	if (!bound(4, "at once"))
		return;
	qt_check(map(WINDOW, &frame, 1, SUN4M_IOMMU_WRITE) == UDI_OK && transfer(false, 9, WINDOW, PAGE) &&
		 !memcmp(page(frame), disk + 9 * BLOCK, PAGE), "a page from the disk through the IOMMU");
	for (t = 0; t <= c->cpus; t++)
		qt_check(request(1, TIMER_GIO_OP_START, t, TIMER_GIO_ONCE, w, 8) == UDI_OK && QT_WAIT(events(1) == t + 1, 3),
			 "counter %u", t);
	/* The longest period, and then as long without one, while the counters wrap */
	w[0] = 2;
	w[1] = 97 * MS;
	for (t = 0; t <= c->cpus; t++)
		n += request(1, TIMER_GIO_OP_START, t, TIMER_GIO_ONCE, w, 8) == UDI_OK;
	qt_run(2096000);
	qt_check(n == c->cpus + 1u && events(1) == n, "none of them is done after 2.096 s");
	qt_run(2000);
	qt_check(events(1) == 2 * n, "all are after 2.098 s");
	qt_run(4300000);
	qt_check(events(1) == 2 * n, "and then they are quiet");
	qt_check(request(3, GPIO_GIO_OP_WRITE, 0, 0, led, 8) == UDI_OK && qt_read(c->aux1, 1, QT_BIG) & 1, "the LED");
	ends(2, POWER_GIO_OP_OFF, "SHUTDOWN", "guest-shutdown");
	qt_unbind("sun4m");
	qt_check(prom_values(), "the IOMMU is as it was");
}

/* ---- refused ------------------------------------------------------------------------------- */

static struct qt_device fickle_iommu, fickle_counter, fickle_power;
static const struct qt_device *const fickle[] = { &fickle_iommu, &fickle_counter, &fickle_power, NULL };

static void fickle_setup(void)
{
	fickle_iommu = small_iommu;
	fickle_counter = small_counter;
	fickle_power = small_power;
	small_prom();
}
static const struct qt_board ss5_fickle = {
	.name = "SS-5", .qemu = "sparc", .machine = "SS-5", .ram_size = 64 << 20, .setup = fickle_setup,
	.intercept = { .path = "/machine/unattached/device[4]" },
};

static bool fickle_stays;
static void without(unsigned n, const char *what)
{
	qt_rescan();
	QT_WAIT(false, 10);
	qt_check(qt_bound("sun4m") == 3 - n && mk_gio_units() == (int)(3 - n) && !qt_injections_left(), "%s", what);
	/* What an unbind reads is not for the next injection. */
	if (n < 3 && !fickle_stays)
		qt_unbind("sun4m");
}

static void refused(void)
{
	uint32_t time[2] = { 0, 2000000 };

	if (!bound(3, "at first"))
		return;
	qt_unbind("sun4m");
	qt_inject("iommu", 0, 0, 0xffffffff, 1);
	qt_inject_also("counter", 1, 4, 0xffffffff, 1);
	qt_inject_also("power", 0, 0, 0xff, 1);
	without(3, "not bound: nothing answers");
	qt_check(prom_values() && !qt_dma_in_use(), "the IOMMU is as it was");

	if (!qt_fault("good-device")) {
		qt_inject("iommu", 0, 4, 0x12345678, 1);
		qt_inject_skip(1);			/* the PROM's value */
	}
	qt_inject_also("counter", 0, 0, 0x200, 2);	/* one to stop it */
	qt_inject_also("power", 1, 0, 0xffffffff, 1);
	without(3, "not bound: registers that do not keep their value, no system control");
	qt_check(prom_values() && !qt_dma_in_use(), "the PROM's table is back");

	fickle_iommu.irqs[0] = fickle_power.irqs[0] = fickle_counter.irqs[1] = (struct qt_irq){0};
	without(3, "not bound: an interrupt is missing");
	fickle_iommu.irqs[0] = fickle_power.irqs[0] = (struct qt_irq)QT_LINE(30);
	fickle_counter.irqs[1] = (struct qt_irq)QT_LINE(19);

	fickle_iommu.regs[0].size = 0x1000;
	fickle_counter.regs[1].size = 0x10;
	fickle_power.regs[1].size = 2;
	without(3, "not bound: too few registers");
	fickle_iommu.regs[0].size = 0x4000;
	fickle_counter.regs[1] = (struct qt_range){0};
	fickle_power.regs[1].size = 4;
	without(1, "not bound: a counter alone");
	fickle_counter.regs[1] = small_counter.regs[1];

	fickle_iommu.compatible[0] = "iommu";
	fickle_counter.compatible[0] = "counter";
	fickle_power.compatible[0] = "power";
	without(3, "not bound: other devices");
	fickle_iommu.compatible[0] = "sun4m-iommu";
	fickle_counter.compatible[0] = "sun4m-counter";
	fickle_power.compatible[0] = "sun4m-power";

	/* Without a configuration register, and without system control */
	fickle_power.regs[2] = (struct qt_range){0};
	fickle_power.irqs[0] = (struct qt_irq){0};
	without(0, "bound: power without failure detection");
	qt_check(!qt_read(0x71800000, 1, QT_BIG), "which is left alone");
	fickle_power.regs[1] = (struct qt_range){0};
	fickle_stays = true;
	without(0, "bound: power without reset");
	qt_check(request(2, POWER_GIO_OP_RESET, 0, 0, NULL, 0) == UDI_STAT_NOT_SUPPORTED, "RESET says so");
	qt_check(request(1, TIMER_GIO_OP_START, 1, TIMER_GIO_ONCE, time, 8) == UDI_OK && QT_WAIT(events(1) == 1, 3),
		 "the counters work");
}

/* ---- cases ----------------------------------------------------------------------------------- */

#define FAULTS	"QEMU logs what the IOMMU stops"
#define DISK	"-drive", "file={dir}/disk.img,format=raw,if=scsi,bus=0,unit=0,cache=writethrough"
#define PAUSE	"-action", "shutdown=pause"

#define MACHINE(name_, board_, devices_)									\
	{ .name = name_, .board = &board_, .devices = devices_, .args = QT_LIST(DISK, PAUSE), .prepare = make_disk,	\
	  .run = machine }

const struct qt_case qt_cases[] = {
	{ .name = "iommu-ss5", .board = &ss5_bare, .devices = QT_DEVICES(&small_iommu), .args = QT_LIST(DISK),
	  .prepare = make_disk, .run = iommu, .guest_errors = FAULTS },
	{ .name = "iommu-ss20", .board = &ss20_bare, .devices = QT_DEVICES(&large_iommu), .args = QT_LIST(DISK),
	  .prepare = make_disk, .run = iommu, .guest_errors = FAULTS },
	{ .name = "lance", .board = &ss20_bare, .devices = QT_DEVICES(&large_iommu), .links = { "wire" },
	  .args = QT_LIST("-nic", "socket,model=lance,mac=08:00:20:12:34:56,fd={link:wire}"), .run = lance,
	  .guest_errors = FAULTS },
	{ .name = "counters-ss5", .board = &ss5_bare, .devices = QT_DEVICES(&small_counter), .run = counters,
	  .max_step_us = 20 },
	{ .name = "counters-ss20", .board = &ss20_bare, .devices = QT_DEVICES(&large_counter), .run = counters,
	  .max_step_us = 20 },
	{ .name = "power-ss5", .board = &ss5_bare, .devices = QT_DEVICES(&small_power, &small_iommu),
	  .args = QT_LIST(PAUSE), .run = power },
	{ .name = "power-ss20", .board = &ss20_bare, .devices = QT_DEVICES(&large_power, &large_iommu),
	  .args = QT_LIST(PAUSE), .run = power },
	{ .name = "auxio-ss5", .board = &ss5_bare, .devices = QT_DEVICES(&small_auxio), .run = auxio },
	{ .name = "auxio-ss600mp", .board = &ss600mp_bare, .devices = QT_DEVICES(&ss600mp_auxio), .run = auxio },
	{ .name = "apc-ss5", .board = &ss5_bare, .devices = QT_DEVICES(&ss5_apc), .run = apc,
	  .args = QT_LIST("-trace", "apc_mem_writeb"), .guest_errors = "the log holds the trace of register writes",
	  .intercept = { "/machine/unattached/device[16]", "sysbus-irq" } },
	{ .name = "apc-voyager", .board = &voyager_bare, .devices = QT_DEVICES(&voyager_apc), .run = apc,
	  .args = QT_LIST("-trace", "apc_mem_writeb"), .guest_errors = "the log holds the trace of register writes",
	  .intercept = { "/machine/unattached/device[14]", "sysbus-irq" } },
	{ .name = "ecc-ss10", .board = &ss10_ecc, .devices = QT_DEVICES(&memory), .run = ecc },
	{ .name = "ecc-ss20", .board = &ss20_ecc, .devices = QT_DEVICES(&memory), .run = ecc },
	{ .name = "ecc-ss600mp", .board = &ss600mp_ecc, .devices = QT_DEVICES(&memory), .run = ecc },
	{ .name = "refused", .board = &ss5_fickle, .devices = fickle, .args = QT_LIST(PAUSE), .run = refused },
	MACHINE("ss10", ss10_bare, LARGE_DEVICES),
	MACHINE("ss600mp", ss600mp_bare, LARGE_DEVICES),
	MACHINE("voyager", voyager_bare, SMALL_DEVICES),
	MACHINE("lx", lx_bare, SMALL_DEVICES),
	MACHINE("ss4", ss4_bare, SMALL_DEVICES),
	MACHINE("sparcclassic", classic_bare, SMALL_DEVICES),
	MACHINE("sparcbook", sparcbook_bare, SMALL_DEVICES),
	{0}
};
