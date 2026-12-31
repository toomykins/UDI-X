/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * udi_i8237 on the 82374 DMA controllers ("i82374", in the "i82378" bridge) of
 * an IBM 40p and an Alpha DP264. All DMA memory is above 16 MiB, which needs
 * the high page registers. The devices at the other end are the boards' floppy
 * controller and an added sound card, worked by their ports.
 */
#include <stdio.h>
#include <string.h>
#include <udi.h>
#include "qtest.h"
#include "mk_gio.h"
#include "i8237_gio.h"

#define PREP_IO		0x80000000ull
#define ALPHA_IO	0x801fc000000ull

static uint64_t io_base(void);
static void pc_out(unsigned port, unsigned value) { qt_write(io_base() + port, 1, QT_LITTLE, value); }
static unsigned pc_in(unsigned port) { return (unsigned)qt_read(io_base() + port, 1, QT_LITTLE); }
static void pc_pause(void) { qt_run(1000); }
#include "../../../host/minikernel/groups/i8237/pcdma.h"

#define MS	20000ul
#define SIZE	0x8000u
#define DISK	1474560u
#define HALF	4608u			/* 9 sectors */
#define SOUND	8000u
#define CARD	0x220
#define FLAGS(dir)	((unsigned long)(dir) << 32)

/* ---- the boards ------------------------------------------------------------------ */

/* What the driver tells the scatter/gather registers, which QEMU ignores. */
static unsigned sg_writes, sg_wrong;
static void sg_access(uint32_t offset, uint8_t *bytes, unsigned width, bool write)
{
	if (write && width == 1 && offset >= 0x10 && offset < 0x18 && offset != 0x14 && bytes[0] == 0x42)
		sg_writes |= 1u << (offset - 0x10);
	else
		sg_wrong++;
}

/* The hardware clears a channel's high page when its page or address register is
 * written, which QEMU does not. So these are the high pages of the hardware,
 * and those of the channels that were opened with a wrong one. */
static uint8_t high_page[8];
static unsigned opened, open_wrong;
static void high_access(uint32_t offset, uint8_t *bytes, unsigned width, bool write)
{
	static const int channel[16] = { -1, 2, 3, 1, -1, -1, -1, 0, -1, 6, 7, 5, -1, -1, -1, -1 };

	(void)width;
	if (write && channel[offset & 15] >= 0)
		high_page[channel[offset & 15]] = bytes[0];
}
static void page_access(uint32_t offset, uint8_t *bytes, unsigned width, bool write)
{
	uint8_t zero = 0;

	(void)bytes;
	high_access(offset, &zero, width, write);
}
static void registers(unsigned first, uint32_t reg, uint8_t value)
{
	unsigned channel = first + (value & 3);

	if (reg < 8 && !(reg & 1)) {
		high_page[first + reg / 2] = 0;
	} else if (reg == 0xa && !(value & 4) && channel != 4) {
		opened++;
		open_wrong += high_page[channel] != qt_case->board->dma_base >> 24;
	}
}
static void bytes_access(uint32_t offset, uint8_t *bytes, unsigned width, bool write)
{
	(void)width;
	if (write)
		registers(0, offset, bytes[0]);
}
static void words_access(uint32_t offset, uint8_t *bytes, unsigned width, bool write)
{
	(void)width;
	if (write)
		registers(4, offset / 2, bytes[0]);
}

#define CONTROLLERS(variable, io) \
	static const struct qt_device variable = { \
		.name = "dma", .compatible = { "intel,82374" }, \
		.regs = { { .base = (io) + 0x00, .size = 0x10, .widths = 1, .extra = bytes_access }, \
			  { .base = (io) + 0x80, .size = 0x10, .widths = 1, .extra = page_access }, \
			  { .base = (io) + 0xc0, .size = 0x20, .widths = 1, .extra = words_access }, \
			  { .base = (io) + 0x480, .size = 0x10, .widths = 1, .extra = high_access }, \
			  { .base = (io) + 0x400, .size = 0x40, .widths = 1, .extra = sg_access } } }
CONTROLLERS(prep_dma, PREP_IO);
CONTROLLERS(alpha_dma, ALPHA_IO);
CONTROLLERS(no_dma, PREP_IO + 0x2000);		/* nothing decodes these ports */

/* The bus addresses need different high pages. On the 40p only the first
 * memory module, 32 MiB, can be shared with this process. */
static const struct qt_board prep = {
	.name = "40p", .qemu = "ppc", .machine = "40p", .ram_size = 64 << 20, .private_ram = true,
	.dma_base = 0x01000000, .dma_size = 0x01000000,
};
static const struct qt_board alpha = {
	.name = "clipper", .qemu = "alpha", .machine = "clipper", .ram_size = 128 << 20,
	.dma_base = 0x05000000, .dma_size = 0x01000000,
};

static uint64_t io_base(void) { return qt_case->board == &alpha ? ALPHA_IO : PREP_IO; }

/* ---- requests ---------------------------------------------------------------------- */

static uint8_t disk[DISK], data[SIZE], got[SIZE + 1];
static uint32_t left, flags;

static int unit_of(unsigned channel) { return (int)(channel < 4 ? channel : channel - 1); }

static unsigned request(unsigned channel, unsigned op, unsigned long offset)
{
	return mk_gio(unit_of(channel), op, offset, NULL, 0, MS);
}

static unsigned start(unsigned channel, unsigned how, unsigned size)
{
	return request(channel, I8237_GIO_OP_START, FLAGS(how) | size);
}

static bool look(unsigned channel)
{
	uint8_t b[I8237_STATUS_SIZE] = { 0 };
	unsigned st = mk_gio(unit_of(channel), I8237_GIO_OP_STATUS, 0, b, sizeof b, MS);

	left = b[0] | (uint32_t)b[1] << 8 | (uint32_t)b[2] << 16 | (uint32_t)b[3] << 24;
	flags = b[4] | (uint32_t)b[5] << 8 | (uint32_t)b[6] << 16 | (uint32_t)b[7] << 24;
	return st == UDI_OK;
}

static bool holds(unsigned channel, const uint8_t *want, unsigned size)
{
	memset(got, 0xee, sizeof got);
	return mk_gio(unit_of(channel), UDI_GIO_OP_READ, 0, got, size, MS) == UDI_OK &&
	       !memcmp(got, want, size) && got[size] == 0xee;
}

/* ---- checks -------------------------------------------------------------------------- */

static void prepare(void)
{
	qt_pattern(disk, sizeof disk, 1);
	disk[1000] ^= qt_fault("changed-disk");
	qt_save("floppy.img", disk, sizeof disk);
	disk[1000] ^= qt_fault("changed-disk");
}

static bool bound(void)
{
	unsigned i, right = 0;

	for (i = 0; i < 7; i++)
		right += mk_gio_size((int)i) == SIZE;
	return qt_check(qt_bound("udi_i8237") == 1 && mk_gio_units() == 7 && right == 7,
			"the controllers and 7 channels are bound") &
	       qt_check(sg_writes == 0xef && sg_wrong == 0, "scatter/gather was stopped on each");
}

static void floppy(unsigned channel)
{
	static const uint8_t page[] = { 0x87, 0x83, 0x81, 0x82, 0, 0x8b, 0x89, 0x8a };
	unsigned high = (unsigned)(qt_case->board->dma_base >> 24);
	unsigned st;

	if (!qt_check(fd_start(), "the floppy controller works"))
		return;
	qt_check(start(channel, I8237_FROM_DEVICE, FD_CYLINDER) == UDI_OK &&
		 pc_in(0x400 + page[channel]) == high, "channel %u is open for memory at %u MiB",
		 channel, high * 16);
	/* The driver has the WAIT long before the end, and has to look again. */
	st = (unsigned)mk_gio_start(unit_of(channel), 1, I8237_GIO_OP_WAIT, 0, NULL, 0);
	qt_run(20000);
	qt_check(st == 0 && !mk_gio_done(unit_of(channel), 1, NULL, NULL), "a wait goes on");
	qt_check(fd_command(0, 18) && fd_result() == 0, "the controller reads a cylinder");
	st = 0xff;
	qt_check(QT_WAIT(mk_gio_done(unit_of(channel), 1, &st, NULL), 1000) && st == UDI_OK,
		 "the end is reported");
	qt_check(look(channel) && flags == I8237_S_ENDED && left == 0, "nothing is left");
	qt_check(holds(channel, disk, FD_CYLINDER), "the buffer has the cylinder");

	qt_pattern(data, HALF, 2);
	qt_check(mk_gio(unit_of(channel), UDI_GIO_OP_WRITE, 0, data, HALF, MS) == UDI_OK &&
		 start(channel, I8237_TO_DEVICE, HALF) == UDI_OK && fd_command(1, 18) &&
		 fd_result() == 0, "it writes %u bytes", HALF);
	qt_check(opened == 2 && open_wrong == 0,
		 "the high page was written after the page and address both times");
	/* This clears the end of all four channels in the hardware. */
	qt_check(look(channel < 4 ? channel ^ 1 : channel == 5 ? 6 : 5) &&
		 request(channel, I8237_GIO_OP_WAIT, 1000) == UDI_OK,
		 "the end is not lost by a look at another channel");
	memcpy(disk, data, HALF);
	disk[7] ^= qt_fault("changed-write");
	qt_qemu_finish();
	{
		static uint8_t image[DISK];

		qt_load("floppy.img", 0, image, sizeof image);
		qt_check(!memcmp(image, disk, sizeof image), "the disk has them and nothing else changed");
	}
}

/* QEMU records mono samples as two equal channels. */
static bool recorded(const uint8_t *samples, unsigned size)
{
	static uint8_t file[1 << 20], want[2 * SOUND];
	unsigned i, at, n;
	FILE *f = fopen(qt_path("sound.wav"), "rb");

	for (i = 0; i < size; i++)
		want[2 * (i & ~1u) + (i & 1)] = want[2 * (i & ~1u) + 2 + (i & 1)] = samples[i];
	if (!f)
		return false;
	n = (unsigned)fread(file, 1, sizeof file, f);
	fclose(f);
	for (at = 44; at + 2 * size <= n; at += 4)
		if (!memcmp(file + at, want, 2 * size))
			return true;
	return false;
}

/* 16-bit samples on channel 5. */
static void sound(void)
{
	qt_pattern(data, SOUND, 3);
	qt_check(sb_reset(CARD), "the sound card works");
	qt_check(mk_gio(unit_of(5), UDI_GIO_OP_WRITE, 0, data, SOUND, MS) == UDI_OK &&
		 start(5, I8237_TO_DEVICE, SOUND) == UDI_OK && sb_play(CARD, 1, 0, SOUND),
		 "it plays from channel 5");
	qt_check(QT_WAIT(sb_ended(CARD, 1), 5000) && request(5, I8237_GIO_OP_STOP, 0) == UDI_OK,
		 "to the end");
	data[SOUND / 2] ^= qt_fault("changed-sound");
	qt_run(300000);			/* or the next sound is mixed with it */
}

/* What the models do not do by themselves. */
static void errors(void)
{
	unsigned st;

	qt_inject("dma", 0, 5, 0x12, 1);	/* the count of channel 2 */
	st = start(2, I8237_TO_DEVICE, 100);
	qt_check(st == UDI_STAT_HW_PROBLEM && (pc_in(0x09) & 4) != 0 && look(2) && flags == 0,
		 "a count that is not taken is reported, and the channel is closed");
	qt_check(start(2, I8237_TO_DEVICE, 100) == UDI_OK && look(2) && flags == I8237_S_OPEN &&
		 left == 100, "the next start works");
	qt_inject("dma", 0, 5, 0xff, 4);
	st = mk_gio(2, I8237_GIO_OP_STATUS, 0, got, I8237_STATUS_SIZE, MS);
	qt_inject("dma", 0, 5, 0, 0);
	/* 0xffff is the end, which is no error */
	qt_check(st == UDI_OK && got[0] == 0 && got[1] == 0, "a count that has run out is 0 bytes");
	qt_inject("dma", 0, 5, 0x7f, 4);
	st = mk_gio(2, I8237_GIO_OP_STATUS, 0, got, I8237_STATUS_SIZE, MS);
	qt_inject("dma", 0, 5, 0, 0);
	qt_check(st == UDI_STAT_HW_PROBLEM, "an impossible count is reported (%x)", st);

	/* The count goes from 0x0100 to 0x00ff during the reads: before the
	 * third of the four, or before the second. */
	qt_check(request(2, I8237_GIO_OP_STOP, 0) == UDI_OK &&
		 start(2, I8237_TO_DEVICE, 0x1000) == UDI_OK, "start again");
	qt_inject("dma", 0, 5, 0x00, 1);
	qt_inject_also("dma", 0, 5, 0x01, 1);
	qt_inject_also("dma", 0, 5, 0xff, 1);
	qt_inject_also("dma", 0, 5, 0x00, 1);
	qt_check(look(2) && left == 0x101 && !qt_injections_left(),
		 "a count that changes between two reads is right (%x)", left);
	qt_inject("dma", 0, 5, 0x00, 2);
	qt_inject_also("dma", 0, 5, 0xff, 1);
	qt_inject_also("dma", 0, 5, 0x00, 1);
	qt_check(look(2) && left == 0x100 && !qt_injections_left(), "also between its two bytes (%x)", left);

	/* A cyclic channel has two ends, and then a WAIT that runs out. */
	qt_check(request(2, I8237_GIO_OP_STOP, 0) == UDI_OK &&
		 start(2, I8237_TO_DEVICE | I8237_CYCLIC, 100) == UDI_OK, "start a cyclic transfer");
	qt_inject("dma", 0, 8, 0x04, 1);
	st = request(2, I8237_GIO_OP_WAIT, 100);
	qt_inject_also("dma", 0, 8, 0x04, 1);
	qt_check(st == UDI_OK && request(2, I8237_GIO_OP_WAIT, 100) == UDI_OK &&
		 request(2, I8237_GIO_OP_WAIT, 100) == UDI_STAT_TIMEOUT && look(2) &&
		 flags == I8237_S_OPEN, "each end answers one wait");
	qt_check(request(2, I8237_GIO_OP_STOP, 0) == UDI_OK, "stop");
}

static void unbind(void)
{
	unsigned st = 0, k, terminated = 0;

	qt_check(sb_reset(CARD) && start(1, I8237_TO_DEVICE | I8237_CYCLIC, SOUND) == UDI_OK &&
		 sb_play(CARD, 0, 1, SOUND) && look(1) && flags == (I8237_S_OPEN | I8237_S_REQUEST),
		 "the card plays again and again");
	/* QEMU writes the recording in blocks of a few KiB. */
	qt_run(200000);
	qt_check(recorded(data, SOUND), "the recording has the %u bytes from channel 5", SOUND);
	for (k = 0; k < 7; k++)
		if (mk_gio_start(unit_of(1), (int)k, k ? UDI_GIO_OP_READ : I8237_GIO_OP_WAIT, 0,
				 k ? got : NULL, k ? 100 : 0) != 0)
			qt_check(false, "request %u is sent", k);
	qt_unbind("udi_i8237");
	for (k = 0; k < 7; k++)
		if (mk_gio_done(unit_of(1), (int)k, &st, NULL))
			terminated += st == UDI_STAT_TERMINATED || (k && (st == UDI_OK || st == UDI_STAT_BUSY));
	qt_check(terminated == 7, "unbind answers all requests");
	qt_check((pc_in(0x09) & 15) == 15 && (pc_in(0xd2) & 15) == 14, "and closes the channels");
}

/* ---- cases ------------------------------------------------------------------------------- */

static void run(void)
{
	if (!bound())
		return;
	floppy(2);
	sound();
	unbind();
	/* two for the floppy controller and two for the card */
	qt_check(opened == 4 && open_wrong == 0, "each of the 4 starts wrote the high page last");
	sg_writes = 0;
	qt_rescan();
	qt_check(bound() && look(2) && flags == 0 && left == 0, "bound again");
}

static void run_errors(void)
{
	if (bound())
		errors();
}

/* The case's name ends with the channel. */
static void run_channel(void)
{
	if (bound())
		floppy((unsigned)(qt_case->name[strlen(qt_case->name) - 1] - '0'));
}

static void refused(void)
{
	qt_check(qt_bound("udi_i8237") == 0 && mk_gio_units() == 0, "no controller, no driver");
}

/* Without default devices the boards leave out their floppy controller. */
#define FLOPPY(n)	"-drive", "if=none,id=disk,format=raw,file={dir}/floppy.img", \
			"-device", "isa-fdc,id=fdc,dma=" #n, "-device", "floppy,drive=disk"
#define ON_CHANNEL(n) \
	{ .name = "channel" #n, .board = &prep, .devices = QT_DEVICES(&prep_dma), .prepare = prepare, \
	  .run = run_channel, .args = QT_LIST(FLOPPY(n)) }
#define SOUND_CARD	"-audiodev", "wav,id=wav,path={dir}/sound.wav", \
			"-device", "sb16,audiodev=wav,iobase=0x220,irq=5,dma=1,dma16=5"

const struct qt_case qt_cases[] = {
	{ .name = "40p", .board = &prep, .devices = QT_DEVICES(&prep_dma), .prepare = prepare,
	  .run = run, .args = QT_LIST(FLOPPY(2), SOUND_CARD) },
	{ .name = "clipper", .board = &alpha, .devices = QT_DEVICES(&alpha_dma), .prepare = prepare,
	  .run = run, .args = QT_LIST(FLOPPY(2), SOUND_CARD) },
	{ .name = "errors", .board = &prep, .devices = QT_DEVICES(&prep_dma), .run = run_errors },
	ON_CHANNEL(0), ON_CHANNEL(1), ON_CHANNEL(3), ON_CHANNEL(5), ON_CHANNEL(6), ON_CHANNEL(7),
	{ .name = "no-controller", .board = &prep, .devices = QT_DEVICES(&no_dma), .run = refused,
	  .guest_errors = "no device has these ports" },
	{0}
};
