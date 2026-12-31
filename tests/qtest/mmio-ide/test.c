/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * udi_ata on the memory-mapped IDE channel of the SH-4 board r2d, whose
 * registers are two bytes apart. The test compares what the drives return and
 * what arrives in the image files with bytes that it computes.
 */
#include <stdio.h>
#include <string.h>
#include <udi.h>
#include "qtest.h"
#define SCSIMAP_PASSTHRU
#include "../../../udiref-2001-09-30/mapper/common/disk/smap_disk.h"

/* ---- the board ------------------------------------------------------------ */

#define COMMAND		0x14001000u	/* register n at 2 * n */
#define CONTROL		0x1400080cu
#define STATUS		0x0e		/* offset */
#define SHIFT		QT_U32("plat_reg_shift", 1)
#define COMMAND_BLOCK	{ .base = COMMAND, .size = 0x20, .widths = 1 | 2 }
#define CONTROL_BLOCK	{ .base = CONTROL, .size = 4, .widths = 1 }
#define GENERIC		.compatible = { "test,r2d-cf", "ata-generic" }

/*
 * The line goes through the board's FPGA to input IRL1 of the interrupt
 * controller. QEMU connects it before a test could intercept it, and neither
 * chip has a register that shows it. So QEMU traces the controller's inputs into
 * its log. The test reads that and accepts nothing else in it.
 */
#define IRLMSK		0x04000000u	/* of the FPGA */
#define IRLMSK_CF_IDE	0x0200
#define TRACE		"-trace", "sh_intc_sources"
#define TRACED		.guest_errors = "the trace of the interrupt lines, which the test checks"
static unsigned strange_lines;

static bool line(void)
{
	static const char event[] = "sh_intc_sources ";
	static bool level;
	static FILE *log;
	unsigned source;
	char text[200], *at;

	if (!log && !(log = fopen(qt_path("guest-errors.log"), "r")))
		qt_fatal("no log");
	clearerr(log);
	while (fgets(text, sizeof text, log)) {
		at = strstr(text, "interrupt source ");
		if (strncmp(text, event, strlen(event)) || !at || sscanf(at, "interrupt source %x", &source) != 1)
			strange_lines++;
		else if (source == 0x220)
			level = strstr(at, " asserted") != NULL;
	}
	return level;
}

/* Firmware or a kernel lets the channel's interrupt through. The register has
 * the order of the CPU. */
static void setup(void)
{
	qt_write(IRLMSK, 2, strcmp(qt_case->board->qemu, "sh4eb") ? QT_LITTLE : QT_BIG, IRLMSK_CF_IDE);
}

static const struct qt_device cf = {
	.name = "ide", GENERIC, .regs = { COMMAND_BLOCK, CONTROL_BLOCK }, .irqs = { QT_ASSERTED(line) },
	.attrs = { SHIFT },
}, no_interrupt = {
	.name = "ide", GENERIC, .regs = { COMMAND_BLOCK, CONTROL_BLOCK }, .attrs = { SHIFT },
};

/* Someone else's interrupt on the line of the channel. */
static bool foreign;
static bool either(void) { return line() || foreign; }
static const struct qt_device shared_line = {
	.name = "ide", GENERIC, .regs = { COMMAND_BLOCK, CONTROL_BLOCK }, .irqs = { QT_ASSERTED(either) },
	.attrs = { SHIFT },
};

/* Nodes that describe no usable channel. */
static const struct qt_device no_control = {
	.name = "no-control", GENERIC, .regs = { COMMAND_BLOCK }, .attrs = { SHIFT },
}, too_short = {
	.name = "too-short", GENERIC, .regs = { { .base = COMMAND, .size = 14 }, CONTROL_BLOCK }, .attrs = { SHIFT },
}, far_apart = {
	.name = "far-apart", GENERIC, .regs = { COMMAND_BLOCK, CONTROL_BLOCK }, .attrs = { QT_U32("plat_reg_shift", 32) },
}, no_registers = {
	.name = "no-registers", GENERIC,
};

/* No DMA, so no memory is shared. QEMU has the board for both byte orders. */
#define BOARD(cpu) { .name = "r2d", .qemu = cpu, .machine = "r2d", .private_ram = true,		\
	.args = QT_LIST("-audiodev", "none,id=silent", TRACE), .setup = setup }
static const struct qt_board sh4 = BOARD("sh4"), sh4eb = BOARD("sh4eb");

/* ---- media ----------------------------------------------------------------- */

#define SECTOR		512u
#define MOST		SMAP_MAX_XFER
#define CARD_SECTORS	467u
#define DISK_SECTORS	601u
#define CD_BLOCKS	101u
#define BAD_READ	400u			/* sectors of the disk that fail once */
#define BAD_WRITE	410u

enum { CARD, DISK, CD, N_MEDIA };
static struct medium {
	const char *ident, *file;
	unsigned block, blocks;
	uint8_t data[DISK_SECTORS * SECTOR];	/* what it should hold */
	int unit;
} media[N_MEDIA] = {
	{ .ident = "ATA QEMU MICRODRIVE", .file = "card.img", .block = SECTOR, .blocks = CARD_SECTORS },
	{ .ident = "ATA QEMU HARDDISK", .file = "disk.img", .block = SECTOR, .blocks = DISK_SECTORS },
	{ .ident = "QEMU QEMU DVD-ROM", .file = "cd.iso", .block = 2048, .blocks = CD_BLOCKS },
};
static uint8_t got[N_MEDIA][MOST + 16];

static void prepare(void)
{
	uint8_t bit;
	int k;

	for (k = 0; k < N_MEDIA; k++) {
		struct medium *m = &media[k];
		size_t size = m->blocks * m->block;

		qt_pattern(m->data, size, 1 + k);
		qt_save(m->file, m->data, size);
		bit = m->data[5 * m->block + 7] ^ 0x10;
		if ((k == DISK && qt_fault("changed-disk")) || (k == CD && qt_fault("changed-cd")))
			qt_patch(m->file, 5 * m->block + 7, &bit, 1);
	}
}

/* The unit number of a medium. */
static bool ready(int k)
{
	unsigned u, size, low, high, flags;
	char ident[40];

	media[k].unit = -1;
	for (u = 0; u < smap_units(); u++)
		if (!smap_info(u, &size, &low, &high, &flags) && !(flags & SMAP_GONE) && !high &&
		    low == media[k].blocks && size == media[k].block && !smap_ident(u, ident, sizeof ident) &&
		    !strncmp(ident, media[k].ident, strlen(media[k].ident)))
			media[k].unit = (int)u;
	return media[k].unit >= 0;
}

static bool wait_ready(int k)
{
	return qt_check(QT_WAIT(ready(k), 5000), "\"%s\" with %u blocks of %u bytes", media[k].ident, media[k].blocks,
			media[k].block);
}

static bool bound(void) { return qt_check(qt_bound("udi_ata") == 1, "the channel is bound"); }

static int finish(int k, unsigned *sense)
{
	int r = -7;

	*sense = 0;
	(void)QT_WAIT((r = smap_poll(media[k].unit, sense)) != -7, 60000);
	return r;
}

static int start(int k, unsigned lba, unsigned count)
{
	memset(got[k], 0xee, sizeof got[k]);
	return smap_start(media[k].unit, SMAP_OP_READ, lba, 0, count, got[k]);
}

/* The bytes of a read that has ended, and none behind them. */
static bool right(int k, unsigned lba, unsigned count)
{
	const struct medium *m = &media[k];
	unsigned i, size = count * m->block;

	if (memcmp(got[k], m->data + lba * m->block, size))
		return false;
	for (i = size; i < sizeof got[k]; i++)
		if (got[k][i] != 0xee)
			return false;
	return true;
}

static bool reads(int k, unsigned lba, unsigned count)
{
	unsigned sense;

	return !start(k, lba, count) && finish(k, &sense) == (int)count && right(k, lba, count);
}

static int start_write(int k, unsigned lba, unsigned count, const uint8_t *bytes)
{
	return smap_start(media[k].unit, SMAP_OP_WRITE, lba, 0, count, (uint8_t *)(uintptr_t)bytes);
}

/* A write of new bytes, which data[] then has too. Returns what the client got. */
static int writes(int k, unsigned lba, unsigned count, unsigned seed, unsigned *sense)
{
	static uint8_t bytes[MOST];
	int r;

	qt_pattern(bytes, count * SECTOR, seed);
	r = start_write(k, lba, count, bytes);
	if (!r)
		r = finish(k, sense);
	if (r == (int)count)
		memcpy(media[k].data + lba * SECTOR, bytes, count * SECTOR);
	return r;
}

/* The image file is what data[] says. */
static bool on_medium(int k)
{
	static uint8_t file[sizeof media[0].data];
	size_t size = media[k].blocks * media[k].block;

	qt_qemu_finish();
	qt_load(media[k].file, 0, file, size);
	return !memcmp(file, media[k].data, size);
}

/* A CDB of the test's own: 10 bytes, or READ(12). */
static int command(int k, unsigned op, unsigned lba, unsigned count, unsigned size, unsigned *sense)
{
	uint8_t cdb[12] = { (uint8_t)op, 0, (uint8_t)(lba >> 24), (uint8_t)(lba >> 16), (uint8_t)(lba >> 8),
			    (uint8_t)lba };
	unsigned actual;

	cdb[op == 0xa8 ? 9 : 8] = (uint8_t)count;
	memset(got[k], 0xee, sizeof got[k]);
	return smap_cdb(media[k].unit, cdb, op == 0xa8 ? 12 : 10, size ? 1 : 0, got[k], size, &actual, sense);
}

static void log_is_clean(void)
{
	(void)line();
	qt_check(!strange_lines, "QEMU logged only interrupt lines (%u others)", strange_lines);
}

/* ---- checks ------------------------------------------------------------------ */

/* A whole medium in reads of many sizes. Returns their number, or 0. */
static unsigned read_all(int k)
{
	unsigned most = MOST / media[k].block, blocks = media[k].blocks, lba, n, count = 0;

	for (lba = 0; lba < blocks; lba += n, count++) {
		n = count % 3 ? 1 + count * 37 % most : most;
		if (n > blocks - lba)
			n = blocks - lba;
		if (!reads(k, lba, n)) {
			qt_log("%s: %u+%u is wrong", media[k].ident, lba, n);
			return 0;
		}
	}
	return count;
}

/* QEMU has each sector of a disk ready while the driver still looks for it,
 * which takes the interrupt away. Other commands need one to end in time. */
static bool in_time(unsigned long interrupts, uint64_t since, unsigned commands)
{
	interrupts = qt_interrupts(NULL) - interrupts;
	since = (qt_now() - since) / 1000 / commands;
	return qt_check(interrupts >= commands && since < 2000, "%lu interrupts, %u us for each", interrupts,
			(unsigned)since);
}

static void contents(int k)
{
	unsigned long interrupts = qt_interrupts(NULL);
	uint64_t since = qt_now();
	unsigned n = read_all(k);

	qt_check(n, "%s: all %u blocks are right, in %u reads", media[k].ident, media[k].blocks, n);
	if (k == CD && n)
		in_time(interrupts, since, n);
}

static void bounds(int k)
{
	unsigned end = media[k].blocks, size = media[k].block, sense = 0;
	int r = command(k, 0x28, end, 1, size, &sense);

	qt_check(r == -4 && sense == 0x052100, "%s: a read past the end: %d, sense %06x", media[k].ident, r, sense);
	r = command(k, 0xa8, end - 1, 2, 2 * size, &sense);
	qt_check(r == -4 && sense == 0x052100 && reads(k, end - 1, 1), "one across it: %d, sense %06x", r, sense);
	qt_check(!command(k, 0xa8, 3, 7, 7 * size, &sense) && right(k, 3, 7), "READ(12)");
	if (k != CD)
		qt_check(!command(k, 0x2f, 100, 200, 0, &sense), "VERIFY of 200 blocks");
}

/* Both drives of the channel have a request at a time. */
static void together(void)
{
	unsigned round, sense, lba[2], good = 0;
	int k;

	for (round = 0; round < 8; round++) {
		for (k = CARD; k <= DISK; k++) {
			lba[k] = (round * 331 + 17) % (media[k].blocks - 9);
			(void)start(k, lba[k], 9);
		}
		for (k = CARD; k <= DISK; k++)
			good += finish(k, &sense) == 9 && right(k, lba[k], 9);
	}
	qt_check(good == 16, "%u of 16 reads from two drives at a time", good);
}

static const struct { unsigned lba, count; } places[] = { { 0, 1 }, { 7, 13 }, { 100, 128 }, { 150, 3 }, { 462, 5 } };
#define N_PLACES (sizeof places / sizeof *places)

static void writing(int k)
{
	unsigned long interrupts;
	unsigned i, sense = 0, good = 0;
	char ident[40];
	uint64_t since;

	if (!qt_check(!smap_ident(media[k].unit, ident, sizeof ident) &&
		      !smap_arm_write(media[k].unit, media[k].blocks, 0, ident), "writes to \"%s\" are allowed",
		      media[k].ident))
		return;
	interrupts = qt_interrupts(NULL);
	since = qt_now();
	for (i = 0; i < N_PLACES; i++)
		good += writes(k, places[i].lba, places[i].count, 100 + 10 * k + i, &sense) == (int)places[i].count;
	if (qt_case->devices[0]->irqs[0].kind)
		in_time(interrupts, since, N_PLACES);
	if (qt_fault("changed-write"))
		media[k].data[103 * SECTOR + 9] ^= 1;
	qt_check(good == N_PLACES && read_all(k), "%u writes, read back", good);
	qt_check(!smap_flush(media[k].unit, &sense) && on_medium(k), "%s holds them and nothing else changed",
		 media[k].file);
}

/* From the first flush of the disk on, one read and one write fail. */
static void bad_blocks(void)
{
	unsigned sense = 0;
	int r = start(DISK, BAD_READ - 5, 9);

	if (!r)
		r = finish(DISK, &sense);
	qt_check(r == -4 && sense == 0x0b0000, "a read of a bad block: %d, sense %06x", r, sense);
	qt_check(reads(DISK, BAD_READ - 5, 9), "the next one works");
	r = writes(DISK, BAD_WRITE, 1, 200, &sense);
	qt_check(r == -4 && sense == 0x0b0000, "a write of a bad block: %d, sense %06x", r, sense);
	qt_check(writes(DISK, BAD_WRITE, 1, 200, &sense) == 1 && reads(DISK, BAD_WRITE - 1, 3), "the next one works");
}

/* The driver has given the drive a command and waits for its end, but the drive
 * looks busy and no interrupt arrives. */
static void release(void)
{
	qt_inject("ide", 0, STATUS, 0, 0);
	qt_hold_interrupts(false);
}
static void hold(void)
{
	qt_hold_interrupts(true);
	while (qt_poll())
		;
	qt_inject("ide", 0, STATUS, 0x80, 100000000);
}

/* The card hangs with a command, or before it gets one. */
static void timeout(bool idle)
{
	unsigned sense = 0;
	uint64_t since = qt_now();
	int r;

	if (idle)
		hold();
	/* These bytes are there already. */
	(void)start_write(CARD, 128, 64, media[CARD].data + 128 * SECTOR);
	(void)start(DISK, 5, 9);
	if (!idle)
		hold();
	qt_after(2500000, release);
	r = finish(CARD, &sense);
	since = (qt_now() - since) / 1000000;
	qt_check(r < 0 && since >= 2000 && since < 3000, "a write to a card that %s fails (%d, after %u ms)",
		 idle ? "takes no command" : "hangs", r, (unsigned)since);
	r = finish(DISK, &sense);
	qt_check(r == 9 && right(DISK, 5, 9), "the disk's request, which waited, does not (%d)", r);
	qt_check(reads(CARD, 128, 128), "the card works after the reset");
}

/* A write that nothing flushed, then one that takes the disk its time and a read
 * that waits behind it, whose client is the first to go. */
static void unbind(void)
{
	static uint8_t bytes[64 * SECTOR];
	unsigned sense = 0;
	int a, b;

	qt_check(writes(CARD, 300, 9, 300, &sense) == 9, "a write that is not flushed");
	qt_pattern(bytes, sizeof bytes, 301);
	memcpy(media[DISK].data + 200 * SECTOR, bytes, sizeof bytes);
	qt_check(!start_write(DISK, 200, 64, bytes) && !start(CARD, 250, 64), "a write and a read begin");
	hold();
	qt_unbind_start("udi_ata");
	qt_run(20000);
	b = finish(CARD, &sense);
	qt_check(b < 0 && b != -7 && right(CARD, 0, 0), "the one that waits fails (%d)", b);
	qt_check(smap_poll(media[DISK].unit, &sense) == -7 && !qt_unbound(), "the unbind waits for the other");
	release();
	a = finish(DISK, &sense);
	qt_check(a == 64, "that one succeeds (%d)", a);
	qt_check(QT_WAIT(qt_unbound(), 5000) && !qt_bound("udi_ata"), "unbound");
	qt_check(on_medium(CARD) && on_medium(DISK), "all writes and nothing else are in the images");
	/* The channel's interrupt is off: IDENTIFY raises none. */
	qt_write(COMMAND + 0x0c, 1, QT_LITTLE, 0xa0);
	qt_write(COMMAND + STATUS, 1, QT_LITTLE, 0xec);
	qt_run(1000);
	qt_check((qt_read(CONTROL, 1, QT_LITTLE) & 0x88) == 0x08 && !line(),
		 "the line stays silent afterwards");
	/* It is not so if the interrupt is on. */
	qt_write(CONTROL, 1, QT_LITTLE, 4);
	qt_run(1000);
	qt_write(CONTROL, 1, QT_LITTLE, 0);
	qt_run(1000);
	qt_write(COMMAND + STATUS, 1, QT_LITTLE, 0xec);
	qt_run(1000);
	qt_check(line(), "and is heard if the test allows it");
	(void)qt_read(COMMAND + STATUS, 1, QT_LITTLE);
}

static void disks(void)
{
	if (!bound() || !wait_ready(CARD) || !wait_ready(DISK))
		return;
	contents(CARD);
	contents(DISK);
	bounds(CARD);
	bounds(DISK);
	together();
	writing(CARD);
	writing(DISK);
	bad_blocks();
	timeout(false);
	timeout(true);
	unbind();
	log_is_clean();
}

static void cd(void)
{
	unsigned sense = 0;
	int r;

	if (!bound() || !wait_ready(CD))
		return;
	contents(CD);
	bounds(CD);
	(void)qt_qmp("{'execute': 'eject', 'arguments': {'id': 'cd0', 'force': true}}");
	r = start(CD, 0, 32);
	if (!r)
		r = finish(CD, &sense);
	qt_check(r == -4 && (sense == 0x023a00 || sense == 0x062800), "a read without a medium: %d, sense %06x", r,
		 sense);
	qt_unbind("udi_ata");
	qt_check(on_medium(CD), "the image has not changed");
	log_is_clean();
}

/* The tick finds the end of every command. */
static void polled(void)
{
	if (!bound() || !wait_ready(CARD) || !wait_ready(DISK))
		return;
	qt_check(read_all(CARD) && read_all(DISK), "card and disk are right");
	writing(CARD);
	qt_check(!qt_interrupts(NULL), "without an interrupt");
	qt_unbind("udi_ata");
	log_is_clean();
}

/* The driver refuses an interrupt only if the drive is busy: ATA has no better
 * sign. An idle drive's driver claims it, and then has to cope with it. */
static void shared(void)
{
	unsigned long unclaimed, claimed;

	if (!bound() || !wait_ready(CARD) || !wait_ready(DISK))
		return;
	(void)qt_unclaimed();
	qt_inject("ide", 0, STATUS, 0x80, 1);
	foreign = true;
	(void)qt_poll();
	foreign = false;
	unclaimed = qt_unclaimed();
	qt_check(unclaimed == 1, "another device's interrupt is not claimed while the drive is busy (%lu)", unclaimed);
	claimed = qt_interrupts(NULL);
	foreign = true;
	(void)qt_poll();
	foreign = false;
	qt_check(qt_interrupts(NULL) > claimed, "one that comes while it is idle is");
	contents(CARD);
	qt_unbind("udi_ata");
	log_is_clean();
}

static void empty(void)
{
	(void)bound();
	qt_run(3000000);
	qt_check(!smap_units(), "no unit");
	qt_unbind("udi_ata");
	log_is_clean();
}

static void refused(void)
{
	qt_check(!qt_bound("udi_ata") && !smap_units(), "none is bound");
	log_is_clean();
}

static void again(void)
{
	unsigned i;

	if (!bound() || !wait_ready(CARD))
		return;
	qt_check(read_all(CARD), "the card is right");
	qt_unbind("udi_ata");
	/* Nothing answers: the driver has mapped the registers and gives up. */
	qt_inject("ide", 0, STATUS, 0xff, 1);
	for (i = 1; i < 7; i++)
		qt_inject_also("ide", 0, 2 * i, 0xff, 1);
	qt_rescan();
	qt_run(100000);
	qt_check(!qt_injections_left() && !qt_bound("udi_ata"), "registers that all read as FFh are refused");
	qt_rescan();
	qt_check(QT_WAIT(qt_bound("udi_ata") == 1, 5000), "bound again");
	if (wait_ready(CARD))
		qt_check(read_all(CARD), "the card is right again");
	qt_unbind("udi_ata");
	log_is_clean();
}

#define DRIVE_CARD "-drive", "if=none,id=card,format=raw,file={dir}/card.img", "-device", "ide-cf,drive=card,bus=ide.0,unit=0"
#define ONCE(n, event, sector) ",file.inject-error." #n ".event=" event ",file.inject-error." #n ".sector=" sector	\
	",file.inject-error." #n ".state=2,file.inject-error." #n ".once=on"
#define DRIVE_DISK "-drive", "if=none,id=disk,format=raw,file.driver=blkdebug,file.image.driver=file,"		\
	"file.image.filename={dir}/disk.img,file.set-state.0.event=flush_to_disk,file.set-state.0.new_state=2"	\
	ONCE(0, "read_aio", "400") ONCE(1, "write_aio", "410"),							\
	"-device", "ide-hd,drive=disk,bus=ide.0,unit=1"
#define DRIVE_CD "-drive", "if=none,id=cdrom,format=raw,readonly=on,file={dir}/cd.iso", "-device",			\
	"ide-cd,id=cd0,drive=cdrom,bus=ide.0,unit=0"
#define FAST .max_step_us = 10000, TRACED
#define CASE(n, b, d, f) { .name = (n), .board = &(b), .devices = QT_DEVICES(&(d)), .prepare = prepare, .run = (f),	\
	.args = QT_LIST(DRIVE_CARD, DRIVE_DISK), FAST }

const struct qt_case qt_cases[] = {
	CASE("sh4", sh4, cf, disks),
	CASE("sh4eb", sh4eb, cf, disks),
	{ .name = "cd", .board = &sh4, .devices = QT_DEVICES(&cf), .prepare = prepare, .run = cd,
	  .args = QT_LIST(DRIVE_CD), FAST },
	{ .name = "cd-eb", .board = &sh4eb, .devices = QT_DEVICES(&cf), .prepare = prepare, .run = cd,
	  .args = QT_LIST(DRIVE_CD), FAST },
	CASE("polled", sh4, no_interrupt, polled),
	CASE("shared", sh4, shared_line, shared),
	CASE("again", sh4, cf, again),
	{ .name = "empty", .board = &sh4, .devices = QT_DEVICES(&cf), .run = empty, TRACED },
	{ .name = "refused", .board = &sh4, .run = refused,
	  .devices = QT_DEVICES(&no_control, &too_short, &far_apart, &no_registers), TRACED },
	{0}
};
