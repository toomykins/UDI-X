/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* The PC's two DMA controllers through udi_i8237. The devices at the other end
 * are the floppy controller and three sound cards, which this test works by
 * their ports (pcdma.h). */
#define UDI_VERSION	0x101
#define UDI_GIO_VERSION	0x101
#include <udi.h>
#include "group.h"
#include "mk_udi.h"
#include "mk_gio.h"
#include "i8237_gio.h"

static void pc_out(unsigned port, unsigned value) { mk_outb((mk_u16)port, (mk_u8)value); }
static unsigned pc_in(unsigned port) { return mk_inb((mk_u16)port); }
static void pc_pause(void) { mk_udi_run(1); }
#include "pcdma.h"

#define MS	20000UL
#define SIZE	0x8000u
#define HALF	4608u			/* 9 sectors, half a track */
#define SOUND	8000u
#define FLAGS(dir)	((unsigned long)(dir) << 32)

/* The driver's children are in the order of the channels, without number 4. */
enum { UNITS = 7 };
static const mk_u8 channel_of[UNITS] = { 0, 1, 2, 3, 5, 6, 7 };
static int unit_of(int channel) { return channel < 4 ? channel : channel - 1; }

/* one on each channel but 2 */
static const struct { mk_u16 port; mk_u8 narrow, wide; } card[3] = {
	{ 0x220, 1, 5 }, { 0x240, 0, 6 }, { 0x260, 3, 7 }
};

static mk_u8 out[UNITS][SIZE], in[SIZE + 1];

static void
fill(mk_u8 *p, mk_u32 seed, unsigned len)
{
	unsigned i;

	for (i = 0; i < len; i++)
		p[i] = mk_pattern(seed, i);
}

static int
variant_is(const char *name)
{
	return memcmp(mk_variant(), name, strlen(name) + 1) == 0;
}

/* ---- requests ------------------------------------------------------------------ */

static unsigned
write_at(int ch, unsigned at, void *p, unsigned len)
{
	return mk_gio(unit_of(ch), UDI_GIO_OP_WRITE, at, p, len, MS);
}

static int
holds(int ch, unsigned at, const mk_u8 *want, unsigned len)
{
	unsigned st, i;

	memset(in, 0xEE, sizeof in);
	st = mk_gio(unit_of(ch), UDI_GIO_OP_READ, at, in, len, MS);
	if (st != UDI_OK)
		return mk_fail("dma %d: buffer at %u: status %x", ch, at, st);
	for (i = 0; i < len; i++)
		if (in[i] != want[i])
			return mk_fail("dma %d: byte %u is %02x, not %02x", ch, at + i, in[i],
				       want[i]);
	return in[len] == 0xEE || mk_fail("dma %d: read too much", ch);
}

static int
start(int ch, unsigned flags, unsigned len)
{
	unsigned st = mk_gio(unit_of(ch), I8237_GIO_OP_START, FLAGS(flags) | len, 0, 0, MS);

	return st == UDI_OK || mk_fail("dma %d: start: status %x", ch, st);
}

static unsigned
wait_for(int ch, unsigned ms)
{
	return mk_gio(unit_of(ch), I8237_GIO_OP_WAIT, ms, 0, 0, MS);
}

static int
stop(int ch)
{
	unsigned st = mk_gio(unit_of(ch), I8237_GIO_OP_STOP, 0, 0, 0, MS);

	return st == UDI_OK || mk_fail("dma %d: stop: status %x", ch, st);
}

static mk_u32 left, flags;
static int
look(int ch)
{
	mk_u8 b[I8237_STATUS_SIZE];
	unsigned st = mk_gio(unit_of(ch), I8237_GIO_OP_STATUS, 0, b, sizeof b, MS);

	left = b[0] | (mk_u32)b[1] << 8 | (mk_u32)b[2] << 16 | (mk_u32)b[3] << 24;
	flags = b[4] | (mk_u32)b[5] << 8 | (mk_u32)b[6] << 16 | (mk_u32)b[7] << 24;
	return st == UDI_OK || mk_fail("dma %d: status %x", ch, st);
}

static int
state(int ch, mk_u32 want_flags, mk_u32 want_left)
{
	return look(ch) && ((flags == want_flags && left == want_left) ||
			    mk_fail("dma %d: flags %x and %u bytes left, not %x and %u", ch,
				    flags, left, want_flags, want_left));
}

/* ---- checks -------------------------------------------------------------------- */

static int
buffers(void)
{
	unsigned len, st;
	int u;

	for (u = 0; u < UNITS; u++) {
		fill(out[u], 40 + u, SIZE);
		if (mk_gio_size(u) != SIZE || !state(channel_of[u], 0, 0))
			return mk_fail("dma %d: %lu bytes", channel_of[u], mk_gio_size(u));
		if (write_at(channel_of[u], 0, out[u], SIZE) != UDI_OK)
			return mk_fail("dma %d: buffer not written", channel_of[u]);
		len = 1 + 1000 * u;
		if (write_at(channel_of[u], 77, out[0], len) != UDI_OK)
			return mk_fail("dma %d: part not written", channel_of[u]);
	}
	for (u = 0; u < UNITS; u++) {
		fill(out[u] + 77, 40, 1 + 1000 * u);
		if (!holds(channel_of[u], 0, out[u], SIZE))
			return 0;
		/* only the second controller moves words */
		st = mk_gio(u, I8237_GIO_OP_START, FLAGS(I8237_TO_DEVICE) | 7, 0, 0, MS);
		if (st != (channel_of[u] < 4 ? UDI_OK : UDI_STAT_NOT_UNDERSTOOD) ||
		    !stop(channel_of[u]) || !state(channel_of[u], 0, u < 4 ? 7 : 0))
			return mk_fail("dma %d: 7 bytes: status %x", channel_of[u], st);
	}
	return mk_pass("7 DMA channels with a buffer each");
}

/* The controller's end is what ends the command. */
static int
floppy_read(int ch)
{
	unsigned st;

	if (!start(ch, I8237_FROM_DEVICE, FD_CYLINDER) ||
	    !state(ch, I8237_S_OPEN, FD_CYLINDER))
		return 0;
	/* The driver has the WAIT long before the end, and has to look again. */
	if (mk_gio_start(unit_of(ch), 1, I8237_GIO_OP_WAIT, 0, 0, 0) != 0)
		return mk_fail("dma %d: not sent", ch);
	mk_udi_run(20);
	if (mk_gio_done(unit_of(ch), 1, 0, 0))
		return mk_fail("dma %d: a wait ended before the transfer", ch);
	if (!fd_command(0, 18))
		return mk_fail("floppy: no command");
	if (fd_result() != 0)
		return mk_fail("floppy: the read failed");
	mk_udi_run(50);
	if (!mk_gio_done(unit_of(ch), 1, &st, 0) || st != UDI_OK)
		return mk_fail("dma %d: the end was not seen, status %x", ch, st);
	fill(out[0], 3, FD_CYLINDER);
	return state(ch, I8237_S_ENDED, 0) && holds(ch, 0, out[0], FD_CYLINDER) &&
	       wait_for(ch, 1) == UDI_OK &&
	       mk_pass("floppy: %u bytes read on channel %d", FD_CYLINDER, ch);
}

/* The host compares the image. */
static int
floppy_write(int ch)
{
	fill(out[0], 4, HALF);
	if (write_at(ch, 0, out[0], HALF) != UDI_OK || !start(ch, I8237_TO_DEVICE, HALF) ||
	    !fd_command(1, 18) || fd_result() != 0)
		return mk_fail("floppy: the write failed");
	/* To look at another channel of the controller clears the hardware's
	 * note of the end. The driver has to keep it. */
	return look(ch + 1) && wait_for(ch, 1000) == UDI_OK && state(ch, I8237_S_ENDED, 0) &&
	       mk_pass("floppy: %u bytes written on channel %d", HALF, ch);
}

/* The disk has less than the channel was opened for. */
static int
floppy_short(void)
{
	unsigned st;
	mk_u64 begin;

	if (!start(2, I8237_FROM_DEVICE, SIZE) || !fd_command(0, 9))
		return mk_fail("floppy: no command");
	/* A real controller reports an abnormal end, QEMU's a normal one. */
	if (fd_result() < 0)
		return mk_fail("floppy: no result");
	/* 9 sectors on each head */
	if (!state(2, I8237_S_OPEN, SIZE - 2 * HALF))
		return 0;
	begin = mk_ticks;
	st = wait_for(2, 100);
	if (st != UDI_STAT_TIMEOUT || mk_ticks - begin < 95)
		return mk_fail("dma 2: status %x after %lu ms", st,
			       (unsigned long)(mk_ticks - begin));
	/* A second one is refused, and STOP ends the first. */
	if (mk_gio_start(2, 1, I8237_GIO_OP_WAIT, 0, 0, 0) != 0)
		return mk_fail("dma 2: not sent");
	st = wait_for(2, 0);
	if (st != UDI_STAT_BUSY || mk_gio_done(2, 1, 0, 0))
		return mk_fail("dma 2: second wait: status %x", st);
	if (!stop(2) || !mk_gio_done(2, 1, &st, 0) || st != UDI_STAT_ABORTED)
		return mk_fail("dma 2: wait after a stop: status %x", st);
	return state(2, 0, SIZE - 2 * HALF) && wait_for(2, 0) == UDI_STAT_INVALID_STATE &&
	       mk_pass("a short transfer leaves %u bytes, and a wait times out", left);
}

/* A cyclic channel stays open at the end. */
static int
cyclic(void)
{
	fill(out[0], 4, HALF);
	if (!start(2, I8237_FROM_DEVICE | I8237_CYCLIC, HALF) || !fd_command(0, 18) ||
	    fd_result() != 0)
		return mk_fail("floppy: the read failed");
	if (!look(2) || flags != (I8237_S_OPEN | I8237_S_ENDED))
		return mk_fail("dma 2: cyclic: flags %x", flags);
	if (wait_for(2, 1000) != UDI_OK || !look(2) || flags != I8237_S_OPEN ||
	    wait_for(2, 20) != UDI_STAT_TIMEOUT)
		return mk_fail("dma 2: cyclic: flags %x after the first end", flags);
	return holds(2, 0, out[0], HALF) && stop(2) && look(2) &&
	       (flags == 0 || mk_fail("dma 2: flags %x after a stop", flags)) &&
	       mk_pass("a cyclic channel reports its end and stays open");
}

/* All three cards at once. The host compares the recordings. */
static int
sounds(int wide)
{
	mk_u32 before[3];
	int k, ch, tries;

	for (k = 0; k < 3; k++) {
		ch = wide ? card[k].wide : card[k].narrow;
		fill(out[k], (wide ? 20 : 10) + ch, SOUND);
		if (write_at(ch, 0, out[k], SOUND) != UDI_OK || !start(ch, I8237_TO_DEVICE, SOUND))
			return 0;
	}
	for (k = 0; k < 3; k++)
		if (!sb_play(card[k].port, wide, 0, SOUND))
			return mk_fail("sound: card %d takes no command", k);
	for (k = 0; k < 3; k++) {
		if (!look(wide ? card[k].wide : card[k].narrow))
			return 0;
		before[k] = left;
		if ((flags & I8237_S_OPEN) == 0)
			return mk_fail("sound: card %d: flags %x", k, flags);
	}
	for (k = 0; k < 3; k++) {
		for (tries = 0; !sb_ended(card[k].port, wide); tries++) {
			if (tries == 5000)
				return mk_fail("sound: card %d does not end, %u bytes were left",
					       k, before[k]);
			pc_pause();
		}
		if (!stop(wide ? card[k].wide : card[k].narrow))
			return 0;
	}
	/* QEMU still has the last samples and would mix them with the next. */
	mk_udi_run(300);
	return mk_pass("3 cards played %u bytes at once in %d-bit samples", SOUND,
		       wide ? 16 : 8);
}

static int
refusals(void)
{
	static const struct { mk_u32 op; unsigned long at; unsigned len, want; } bad[] = {
		{ UDI_GIO_OP_READ, 0, SIZE + 1, UDI_STAT_NOT_UNDERSTOOD },
		{ UDI_GIO_OP_WRITE, SIZE, 1, UDI_STAT_NOT_UNDERSTOOD },
		{ UDI_GIO_OP_WRITE, 0xFFFFFFFF, 2, UDI_STAT_NOT_UNDERSTOOD },
		{ UDI_GIO_OP_WRITE, 1UL << 32, 2, UDI_STAT_NOT_UNDERSTOOD },
		{ I8237_GIO_OP_START, FLAGS(I8237_TO_DEVICE), 0, UDI_STAT_NOT_UNDERSTOOD },
		{ I8237_GIO_OP_START, FLAGS(I8237_TO_DEVICE) | (SIZE + 2), 0, UDI_STAT_NOT_UNDERSTOOD },
		{ I8237_GIO_OP_START, FLAGS(0) | 16, 0, UDI_STAT_NOT_UNDERSTOOD },
		{ I8237_GIO_OP_START, FLAGS(I8237_TO_DEVICE | I8237_FROM_DEVICE) | 16, 0, UDI_STAT_NOT_UNDERSTOOD },
		{ I8237_GIO_OP_START, FLAGS(I8237_TO_DEVICE | 1) | 16, 0, UDI_STAT_NOT_UNDERSTOOD },
		{ I8237_GIO_OP_START, FLAGS(I8237_TO_DEVICE) | 16, 4, UDI_STAT_NOT_UNDERSTOOD },
		{ I8237_GIO_OP_STATUS, 0, 4, UDI_STAT_NOT_UNDERSTOOD },
		{ I8237_GIO_OP_STOP, 1, 0, UDI_STAT_NOT_UNDERSTOOD },
		{ I8237_GIO_OP_WAIT, 1UL << 32, 0, UDI_STAT_NOT_UNDERSTOOD },
		{ UDI_GIO_OP_CUSTOM + 9, 0, 0, UDI_STAT_NOT_SUPPORTED }
	};
	unsigned k, st;

	memset(in, 0, sizeof in);
	for (k = 0; k < sizeof bad / sizeof bad[0]; k++) {
		st = mk_gio(unit_of(5), bad[k].op, bad[k].at, in, bad[k].len, MS);
		if (st != bad[k].want)
			return mk_fail("dma 5: refusal %u: status %x", k, st);
	}
	if (!start(5, I8237_TO_DEVICE, 16) ||
	    mk_gio(unit_of(5), I8237_GIO_OP_START, FLAGS(I8237_TO_DEVICE) | 16, 0, 0, MS) !=
	    UDI_STAT_INVALID_STATE || !state(5, I8237_S_OPEN, 16) || !stop(5) || !stop(5))
		return mk_fail("dma 5: started twice");
	return mk_pass("bad requests refused");
}

/* All cards play again and again, and the 8-bit channels have a WAIT. */
static int
unbind(void)
{
	unsigned long heap = mk_udi_heap_used();
	mk_u32 first;
	unsigned st;
	int k, u, turns = 0;

	for (k = 0; k < 3; k++)
		if (!start(card[k].narrow, I8237_TO_DEVICE | I8237_CYCLIC, SOUND) ||
		    !sb_play(card[k].port, 0, 1, SOUND) ||
		    mk_gio_start(card[k].narrow, 1, I8237_GIO_OP_WAIT, 0, 0, 0) != 0)
			return mk_fail("sound: card %d does not start", k);
	/* The count goes down, and up when the buffer begins again. */
	if (!look(1))
		return 0;
	for (k = 0, first = left; k < 5000 && turns < 2; k++) {
		pc_pause();
		if (!look(1))
			return 0;
		turns += left > first;
		first = left;
	}
	if (turns < 2 || !mk_host("playing", 0, 0))
		return mk_fail("dma 1: %d rounds, %u bytes left", turns, left);
	if (!mk_unbind("udi_i8237", MS))
		return mk_fail("dma: unbind did not finish");
	for (k = 0; k < 3; k++) {
		u = unit_of(card[k].narrow);
		if (!mk_gio_done(u, 1, &st, 0) || st != UDI_STAT_TERMINATED)
			return mk_fail("dma unbind: channel %d: status %x", card[k].narrow, st);
	}
	if (mk_bound("udi_i8237") || mk_bound("giomap") ||
	    mk_udi_heap_used() + UNITS * SIZE > heap)
		return mk_fail("dma unbind: heap %lu -> %lu", heap, mk_udi_heap_used());
	return mk_host("unbound", 0, 0) && mk_pass("unbound while 3 channels moved");
}

static void
test(void)
{
	int k;

	mk_udi_report();
	if (variant_is("absent")) {
		if (mk_bound("udi_i8237") || mk_gio_units())
			mk_fail("dma: bound without a controller");
		else
			mk_pass("no controller, no driver");
		return;
	}
	if (mk_gio_units() != UNITS) {
		mk_fail("dma: %d channels", mk_gio_units());
		return;
	}
	if (!fd_start()) {
		mk_fail("floppy: no controller");
		return;
	}
	if (variant_is("words")) {
		(void)(buffers() && floppy_read(5) && floppy_write(5));
		return;
	}
	for (k = 0; k < 3; k++)
		if (!sb_reset(card[k].port)) {
			mk_fail("sound: no card %d", k);
			return;
		}
	(void)(mk_host("bound", 0, 0) && buffers() && floppy_read(2) && floppy_short() &&
	       floppy_write(2) && cyclic() && sounds(0) && sounds(1) && refusals() && unbind());
}

/* No .dma here: that is for devices whose drivers program a channel
 * themselves, and this driver owns them all. */
static void
setup(void)
{
	static mk_isa_dev_t dma = {
		.vendor = MK_ISA_VENDOR, .device = 0x0200,
		.reg = { { 0x00, 16, 0 }, { 0x80, 16, 0 }, { 0xC0, 32, 0 } }
	};

	if (variant_is("absent"))
		dma.reg[0].base = 0x240;
	mk_isa_add(&dma);
}

MK_GROUP = { .name = "i8237", .test = test, .setup = setup };
