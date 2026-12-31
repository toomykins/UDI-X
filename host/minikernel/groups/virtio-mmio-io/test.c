/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* The virtio devices that the group virtio-mmio leaves out, in the virtio,mmio
 * slots of the board: a SCSI adapter with a disk, a console, a GPU, a keyboard,
 * a tablet and a mouse. drive.py is at the other end of each. */
#include "scene.h"
#include "mk_input.h"
#include "mk_serial.h"
#define SCSIMAP_PASSTHRU
#include "smap_disk.h"

#define MS	10000UL
#define SECTORS	2048U
#define PIECE	128U		/* sectors in the largest transfer */
#define BAD	1500U		/* reads of this sector fail, see run.sh */
#define BYTES	20000U		/* on the console, each way */

#define SERIAL_OUT 21		/* patterns, as in drive.py */
#define SERIAL_IN 22

/* Device types of the VIRTIO specification */
enum { CONSOLE = 3, SCSI = 8, GPU = 16, INPUT = 18 };

static scene_t screen = { .id = "gpu" };
static mk_u8 buf[PIECE * 512];

/* The nth device of this type */
static const mk_plat_dev_t *
device(mk_u32 type, int n)
{
	const mk_plat_dev_t *d;
	int i;

	for (i = 0; (d = mk_plat_dev(i)) != 0; i++)
		if (d->virtio == type && n-- == 0)
			return d;
	return 0;
}

static mk_u64
interrupts(mk_u32 type)
{
	const mk_plat_dev_t *d;
	mk_u64 sum = 0;
	int n;

	for (n = 0; (d = device(type, n)) != 0; n++)
		sum += mk_irq_count(d->irq[0]);
	return sum;
}

static mk_u32
status(const mk_plat_dev_t *d)
{
	return REG32(d->reg[0].base + 0x70);
}

/* ---- the disk ---------------------------------------------------------------- */

/* The first wrong byte of a piece, or -1 */
static long
wrong(mk_u32 lba, mk_u32 count)
{
	mk_u32 i;

	for (i = 0; i < count * 512; i++)
		if (buf[i] != mk_pattern(1, lba * 512 + i))
			return (long)(lba * 512 + i);
	return -1;
}

static int
contents(void)
{
	mk_u64 irqs = interrupts(SCSI);
	mk_u32 at, n, sense = 0;
	long bad;

	for (at = 0; at < SECTORS; at += n) {
		if (at == BAD)
			at++;
		n = at < BAD && at + PIECE > BAD ? BAD - at : SECTORS - at < PIECE ? SECTORS - at : PIECE;
		memset(buf, 0, sizeof buf);
		if (smap_read(0, at, 0, n, buf, &sense) != (int)n)
			return mk_fail("scsi: read of %u at %u, sense %06x", n, at, sense);
		bad = wrong(at, n);
		if (bad >= 0)
			return mk_fail("scsi: byte %ld is wrong", bad);
	}
	irqs = interrupts(SCSI) - irqs;
	return irqs >= SECTORS / PIECE ?
	       mk_pass("scsi: %u sectors, %lu interrupts", SECTORS - 1, irqs) :
	       mk_fail("scsi: %lu interrupts", irqs);
}

static int
disk_errors(void)
{
	static const mk_u8 past[10] = { 0x28, 0, 0, 0, SECTORS >> 8, 0, 0, 0, 1 };
	static const mk_u8 write[10] = { 0x2A, 0, 0, 0, 0, 0, 0, 0, 1 };
	mk_u32 got = 0, sense = 0;
	int r = smap_read(0, BAD, 0, 1, buf, &sense);

	if (r != -4 || sense != 0x0B0006)	/* ABORTED COMMAND, I/O process terminated */
		return mk_fail("scsi: the bad sector: rc %d, sense %06x", r, sense);
	r = smap_cdb(0, past, 10, 1, buf, 512, &got, &sense);
	if (r != -4 || sense != 0x052100)
		return mk_fail("scsi: read past the end: rc %d, sense %06x", r, sense);
	r = smap_cdb(0, write, 10, 0, buf, 0, &got, &sense);
	if (r != -5 || sense != 0x072700)
		return mk_fail("scsi: write: rc %d, sense %06x", r, sense);
	if (smap_read(0, BAD + 1, 0, 8, buf, &sense) != 8 || wrong(BAD + 1, 8) >= 0)
		return mk_fail("scsi: no good after the errors");
	return mk_pass("scsi: a bad sector, a read past the end and a write are refused");
}

static int
disk_unbind(void)
{
	mk_u32 sense = 0;
	int i, r;

	/* Use up the allowance of the throttled disk. */
	for (i = 0; i < 6; i++)
		if (smap_read(0, (mk_u32)i, 0, 1, buf, &sense) != 1)
			return mk_fail("scsi unbind: sector %d, sense %06x", i, sense);
	r = smap_start(0, SMAP_OP_READ, 0, 0, 64, buf);
	(void)mk_udi_poll();
	if (r != 0 || smap_poll(0, &sense) != -7)
		return mk_fail("scsi unbind: no read in progress");
	if (!mk_unbind("vioscsi", MS))
		return mk_fail("scsi unbind: not finished");
	r = smap_poll(0, &sense);
	if (r != 64 || wrong(0, 64) >= 0 || smap_ready(0) || mk_bound("vioscsi"))
		return mk_fail("scsi unbind: read rc %d, sense %06x", r, sense);
	return mk_pass("scsi: unbound after the read in progress");
}

/* ---- the console ----------------------------------------------------------------- */

static mk_u32 sent;

static unsigned long
put(unsigned long n)
{
	unsigned long i;

	for (i = 0; i < n; i++)
		buf[i] = mk_pattern(SERIAL_OUT, sent + (mk_u32)i);
	n = mk_serial_write(buf, n);
	sent += (mk_u32)n;
	return n;
}

static int
console(void)
{
	mk_u64 irqs = interrupts(CONSOLE), end = mk_ticks + MS;
	mk_u32 got = 0;
	unsigned long i, n;

	if (!mk_host("serial 20000", 0, 0))
		return 0;
	while (sent < BYTES || got < BYTES || mk_serial_tx()->waiting) {
		if (sent < BYTES)
			(void)put(BYTES - sent < 2000 ? BYTES - sent : 2000);
		n = mk_serial_read(buf, 2000);
		for (i = 0; i < n; i++, got++)
			if (buf[i] != mk_pattern(SERIAL_IN, got))
				return mk_fail("console: received byte %u is wrong", got);
		if (mk_ticks > end)
			return mk_fail("console: timeout after %u bytes out, %u in", sent, got);
		mk_udi_run(1);
	}
	irqs = interrupts(CONSOLE) - irqs;
	if (got != BYTES || mk_serial_tx()->failed || irqs < 5)
		return mk_fail("console: %u bytes in, %u failures, %lu interrupts", got,
			       mk_serial_tx()->failed, irqs);
	return mk_pass("console: %u bytes each way, with interrupts", BYTES);
}

/* The host stops reading, so the device keeps what it has. */
static int
console_unbind(void)
{
	const struct mk_serial_tx *tx = mk_serial_tx();
	unsigned long before = tx->bytes, last = before;
	mk_u64 idle = mk_ticks, end = mk_ticks + 2 * MS;
	unsigned waiting;
	char text[32];

	while (mk_ticks - idle < 300) {
		if (put(2000) || tx->bytes != last)
			idle = mk_ticks;
		last = tx->bytes;
		if (mk_ticks > end)
			return mk_fail("console unbind: the device never stalled");
		mk_udi_run(1);
	}
	waiting = tx->waiting;
	if (waiting < 2 || !mk_unbind("vioserial", MS) || mk_serial_ready() || tx->waiting)
		return mk_fail("console unbind: %u requests, then %u", waiting, tx->waiting);
	if (tx->terminated != waiting)
		return mk_fail("console unbind: %u of %u requests terminated", tx->terminated, waiting);
	(void)udi_snprintf(text, sizeof text, "rest %u", (unsigned)(last - before));
	return mk_host(text, 0, 0) && mk_pass("console: unbound, %u requests terminated", waiting);
}

/* ---- keyboard, mouse and tablet ------------------------------------------------------ */

struct event { unsigned page, usage; int value; unsigned flags; };

/* Exactly these events, from one device */
static int
events(const char *action, const struct event *want, unsigned n, int keyboard, unsigned *from)
{
	mk_u64 end = mk_ticks + MS;
	unsigned i = 0, extra = 50;
	struct mk_input e;
	int r;

	if (!mk_host(action, 0, 0))
		return 0;
	while (i < n || extra--) {
		if (mk_ticks > end)
			return mk_fail("%s: %u of %u events", action, i, n);
		r = mk_input_read(&e);
		if (r == 0) {
			mk_udi_run(1);
			continue;
		}
		if (r > 0 && e.type == MK_ATTACH)
			continue;
		if (r < 0 || i == n || e.type != MK_REPORT || !e.keyboard != !keyboard ||
		    e.page != want[i].page || e.usage != want[i].usage ||
		    e.value != want[i].value || e.flags != want[i].flags || (*from && e.id != *from))
			return mk_fail("%s: event %u of device %u: page %x, usage %x, value %d, flags %x",
				       action, i, e.id, e.page, e.usage, e.value, e.flags);
		*from = e.id;
		i++;
	}
	return 1;
}

#define EVENTS(a, k, f, ...) events(a, (const struct event[]){ __VA_ARGS__ }, \
	sizeof((const struct event[]){ __VA_ARGS__ }) / sizeof(struct event), k, f)
#define REL	MK_INPUT_REL
#define ABS	MK_INPUT_ABS

static int
input(void)
{
	mk_u64 before = interrupts(INPUT), irqs;
	unsigned kbd = 0, mouse = 0, tablet = 0;

	if (!EVENTS("keys-down", 1, &kbd, { 7, 0x04, 1, 0 }, { 7, 0xE5, 1, 0 }) ||
	    !EVENTS("keys-up", 1, &kbd, { 7, 0x04, 0, 0 }, { 7, 0xE5, 0, 0 }))
		return 0;
	mk_pass("keyboard: two keys");
	if (!EVENTS("mouse", 0, &mouse, { 1, 0x30, 17, REL }, { 1, 0x31, -9, REL }, { 9, 2, 1, 0 }) ||
	    !EVENTS("mouse-up", 0, &mouse, { 9, 2, 0, 0 }))
		return 0;
	mk_pass("mouse: motion and a button");
	if (!EVENTS("tablet", 0, &tablet, { 1, 0x30, 4660, ABS }, { 1, 0x31, 32767, ABS }, { 9, 1, 1, 0 }) ||
	    !EVENTS("tablet-up", 0, &tablet, { 9, 1, 0, 0 }))
		return 0;
	if (kbd == mouse || mouse == tablet || kbd == tablet)
		return mk_fail("input: devices %u, %u and %u", kbd, mouse, tablet);
	mk_pass("tablet: position and a button");
	irqs = interrupts(INPUT) - before;
	return irqs >= 6 ? mk_pass("input: %lu interrupts for 6 reports", irqs) :
	       mk_fail("input: %lu interrupts for 6 reports", irqs);
}

static int
input_unbind(void)
{
	struct mk_input e;
	int i, gone = 0;

	for (i = 0; i < 3; i++)
		if (!mk_unbind("vioinput", MS))
			return mk_fail("input: unbind %d not finished", i);
	if (mk_bound("vioinput") || !mk_host("keys-down", 0, 0) || !mk_host("mouse", 0, 0))
		return mk_fail("input: still bound");
	mk_udi_run(100);
	while ((i = mk_input_read(&e)) > 0) {
		if (e.type != MK_REMOVE)
			return mk_fail("input: an event after the unbind");
		gone++;
	}
	return i == 0 && gone == 3 ? mk_pass("input: unbound, no more events") :
	       mk_fail("input: %d devices gone", gone);
}

/* ---- the display --------------------------------------------------------------- */

static int
display(void)
{
	mk_u64 irqs = interrupts(GPU);
	unsigned st;

	screen.info = screen_find(device(GPU, 0)->bdf, &screen.unit);
	if (!screen.info || screen.info->max_width != 640 || !connector(&screen, 0, 0, 0, 0))
		return mk_fail("gpu: no display");
	if (!picture(&screen, 640, 480, XRGB, 1) || !one_pixel(&screen, 321, 123) ||
	    !rectangles(&screen, 2))
		return 0;
	irqs = interrupts(GPU) - irqs;
	if (irqs < 10)
		return mk_fail("gpu: %lu interrupts", irqs);
	mk_pass("gpu: a picture, a pixel and rectangles, %lu interrupts", irqs);
	st = try_mode(&screen, 800, 600, XRGB, 0, 0);
	if (st != UDI_STAT_NOT_SUPPORTED)
		return mk_fail("gpu: bad mode: status %x", st);
	return bad_flushes(&screen, UDI_STAT_NOT_SUPPORTED) && screen_is(&screen, "shows") &&
	       mk_pass("gpu: a bad mode and bad flushes are refused");
}

static int
display_unbind(void)
{
	static const udi_x_display_rect_t one[1] = { { 8, 9, 90, 60 } };
	unsigned long heap = mk_udi_heap_used();
	unsigned ok, stopped;

	if (!burst(&screen, 4, 1, one, 50) || !mk_unbind("viogpu", MS) || mk_bound("viogpu"))
		return mk_fail("gpu: unbind not finished");
	if (!collect(&screen, 4, UDI_STAT_TERMINATED, &ok, &stopped))
		return 0;
	if (!stopped || mk_udi_heap_used() + 640 * 480 * 4 > heap)
		return mk_fail("gpu unbind: %u terminated, heap %lu -> %lu", stopped, heap,
			       mk_udi_heap_used());
	return screen_is(&screen, "notice") &&
	       mk_pass("gpu: unbound, %u flushes done and %u terminated", ok, stopped);
}

/* ---- all of them ------------------------------------------------------------------ */

static int
ready(void)
{
	return smap_ready(0) && mk_serial_ready() && mk_bound("screenmap") == 1 &&
	       mk_bound("inputmap") == 3;
}

static int
bound(void)
{
	mk_u32 size, lo, hi, flags;
	int i;

	if (!mk_wait(ready, MS))
		return mk_fail("bound: disk %d, console %d, displays %d, input %d", smap_ready(0),
			       mk_serial_ready(), mk_bound("screenmap"), mk_bound("inputmap"));
	if (smap_info(0, &size, &lo, &hi, &flags) || size != 512 || lo != SECTORS || hi)
		return mk_fail("scsi: %u sectors of %u bytes", lo, size);
	for (i = 0; mk_plat_dev(i); i++)
		if ((status(mk_plat_dev(i)) & 0xC7) != 7)
			return mk_fail("%s: status %x", mk_plat_dev(i)->name, status(mk_plat_dev(i)));
	return mk_pass("%d devices run", i);
}

static int
reset(void)
{
	int i;

	for (i = 0; mk_plat_dev(i); i++)
		if (status(mk_plat_dev(i)))
			return mk_fail("%s was not reset", mk_plat_dev(i)->name);
	return mk_pass("every device was reset at the unbind");
}

static void
test(void)
{
	mk_udi_report();
	(void)(bound() && contents() && disk_errors() && console() && input() && display() &&
	       disk_unbind() && console_unbind() && display_unbind() && input_unbind() && reset());
}

MK_GROUP = { .name = "virtio-mmio-io", .test = test, .skip = "displaymap", .compatible = "virtio,mmio" };
