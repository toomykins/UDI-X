/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_gus/gus.c -- UDI driver for the Gravis UltraSound (GF1 chip) on
 * the ISA bus, a udi_x_audio provider for playback. The stream, the bind and
 * the client are in ../common/pcmring. See PROVENANCE.md.
 *
 * The GF1 mixes voices, each of which plays one channel from the memory on the
 * card. So the ring is there, as one ring per channel, and each period gets
 * there by DMA, one transfer per channel. Three voices run together:
 *	0, 1	the left and the right side. Mono data plays on both.
 *	2	silent. It goes round the first period only and interrupts each
 *		time, which is once per period of the ring.
 * The position is that of voice 0.
 */
#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_PCI_VERSION		0x101
#define UDI_X_AUDIO_VERSION	0x091
#include <udi.h>
#include <udi_physio.h>
#include <udi_pci.h>
#include <udi_x_audio.h>
#include "pcmring.h"
#include "pcmring_pio.h"

/* ---- registers ---------------------------------------------------------- */

/* register set 0: the board, base + 0 */
#define BOARD_MIXER	0x00
#define  MIXER_NO_LINE_IN 0x01		/* bit 1 would turn off the output */
#define  MIXER_LATCHES	0x08		/* interrupts and DMA reach the bus */
#define  MIXER_IRQ_LATCH 0x40		/* BOARD_LATCH is the one for IRQs */
#define BOARD_LATCH	0x0B
#define  LATCH_SHARED	0x40		/* one line or channel for both uses */
#define BOARD_SELECT	0x0F		/* what BOARD_LATCH is */
#define  SELECT_LATCH	0
#define  SELECT_CLEAR	5
#define BOARD_SIZE	0x10

/* register set 1: the GF1, base + 0x100 */
#define GF_VOICE	0x02		/* which voice */
#define GF_SELECT	0x03		/* which register */
#define GF_DATA		0x04		/* 16 bits */
#define GF_DATA_HIGH	0x05		/* 8 bits */
#define GF_DRAM		0x07		/* the byte at V_DRAM_ADDRESS */
#define GF_SIZE		0x08

/* GF1 registers of a voice. To read one, add READ. */
#define READ		0x80
#define V_CONTROL	0x00
#define  VOICE_STOP	0x03		/* it has stopped, and shall */
#define  VOICE_16	0x04
#define  VOICE_LOOP	0x08
#define  VOICE_IRQ	0x20		/* at the end of the loop */
#define V_RATE		0x01		/* 1024 is 44100 Hz, bit 0 is unused */
#define V_START		0x02		/* address: bits 19 to 7 */
#define V_END		0x04		/* and one register on, bits 6 to 0 */
#define V_VOLUME	0x09		/* 4 bits exponent, 8 bits mantissa */
#define V_ADDRESS	0x0A
#define V_PAN		0x0C		/* 0 is left, 15 right */
#define  PAN_RIGHT	15
#define V_RAMP		0x0D		/* the volume does not change by itself */
/* and of the chip */
#define G_VOICES	0x0E
#define  VOICES_14	(0xC0 | 13)	/* mixes 44100 frames a second */
#define G_IRQ_SOURCE	0x8F		/* read only, acknowledges */
#define  IRQ_NONE	0xC0		/* bit 7: no loop, bit 6: no ramp */
#define G_DMA		0x41
#define  DMA_ENABLE	0x01
#define  DMA_IRQ	0x20
#define  DMA_DATA_16	0x40		/* read: the transfer has ended */
#define  DMA_INVERT	0x80		/* bit 7, as voices take signed data */
#define G_DMA_ADDRESS	0x42		/* in units of 16 bytes */
#define G_DRAM_LOW	0x43
#define G_DRAM_HIGH	0x44
#define G_TIMERS	0x45
#define G_SAMPLING	0x49
#define G_RESET		0x4C
#define  RESET_RUN	0x01		/* 0 resets it */
#define  RESET_DAC	0x02
#define  RESET_IRQ	0x04

/* ---- memory on the card ------------------------------------------------- */

/* A voice with 16 bits cannot leave its 256 KiB, which every board has. Voices
 * that do not play stay at address 0, where silence is. */
#define PERIOD_MIN	512U		/* frames, as QEMU moves 10 ms at once */
#define PERIOD_MAX	1024U
#define RING_LEFT	0x4000UL
#define RING_RIGHT	0x9000UL	/* 16 KiB, and the first frame again */
#define ALIGN		32		/* bytes, stereo: 16 of each channel */

#define VOICES		3
#define TICKER		2

/* ---- PIO ---------------------------------------------------------------- */

/* The trans memory: pairs of a word that names a register and its value. 0
 * ends them. */
#define BYTE		0x100		/* a GF1 register of 8 bits */
#define WIDE		0x200		/* of 16 */
#define VOICE		0x400		/* the voice that comes next */
#define DRAM		0x800		/* a byte of the card's memory */
#define AGAIN		0x1000		/* wait before. The GF1 may just have
					 * written the same register itself */
#define START		0x2000		/* all voices, with this control byte */
#define PAIRS_MAX	56
#define M_LATCH_IRQ	0		/* L_LATCH */
#define M_LATCH_DMA	1
#define M_CHUNK		(4 * (PAIRS_MAX + 1))	/* fill() */
#define CHUNK		256
#define M_SIZE		(M_CHUNK + CHUNK)

#define SELECT(reg)	IMM(R0, (reg)), OUT(R0, GF_SELECT)
#define PUT8(reg, v)	SELECT(reg), IMM(R0, (v)), OUT(R0, GF_DATA_HIGH)
#define PUT16(reg, v)	SELECT(reg), IMM(R0, (v)), OUT2(R0, GF_DATA)
#define DRAM_AT(a)	PUT16(G_DRAM_LOW, (a) & 0xFFFF), PUT8(G_DRAM_HIGH, (a) >> 16)
#define POKE(a, v)	DRAM_AT(a), IMM(R0, (v)), OUT(R0, GF_DRAM)
#define CHECK(a, v)	DRAM_AT(a), IN(R1, GF_DRAM), ADDI(R1, 0x10000 - (v)), \
			SKIPZ(R1), ENDI(0)

/* R2: IRQ_VOICE and IRQ_DMA, if they are pending. Acknowledges them. The line
 * only drops, for the next edge, when nothing is left. R5 bounds it, in case
 * the card never stops asking. */
#define IRQ_VOICE	1
#define IRQ_DMA		2
#define ACKNOWLEDGE(voices, dma, done) \
	IMM(R2, 0), IMM(R5, 40), \
	LABEL(voices), \
	ADDI(R5, 0xFFFF), SKIPNZ(R5), BR(done), \
	SELECT(G_IRQ_SOURCE), IN(R1, GF_DATA_HIGH), ANDI(R1, IRQ_NONE), \
	ADDI(R1, 0x10000 - IRQ_NONE), SKIPNZ(R1), BR(dma), \
	ORI(R2, IRQ_VOICE), BR(voices), \
	LABEL(dma), \
	SELECT(G_DMA), IN(R1, GF_DATA_HIGH), ANDI(R1, DMA_DATA_16), SKIPNZ(R1), BR(done), \
	ORI(R2, IRQ_DMA), BR(voices), \
	LABEL(done)

#define L_PROBE		1	/* reset. Result 1: there is a GF1 with memory */
#define L_WRITE		2	/* the pairs */
#define L_QUIET		3	/* stop all voices */
#define L_LOOK		4	/* result: the address of voice 0, its low 16 bits */
#define L_ACK		5

static udi_pio_trans_t gf1_list[] = {
	LABEL(L_PROBE),
	PUT8(G_RESET, 0), DELAY(200), PUT8(G_RESET, RESET_RUN), DELAY(200),
	POKE(0x00000UL, 0xAA), POKE(0x00001UL, 0x55), POKE(0x0D001UL, 0x33),
	CHECK(0x00000UL, 0xAA), CHECK(0x00001UL, 0x55), CHECK(0x0D001UL, 0x33),
	POKE(0x00000UL, 0), POKE(0x00001UL, 0), POKE(0x00002UL, 0), POKE(0x00003UL, 0),
	ENDI(1),

	LABEL(L_WRITE),
	IMM(R3, 0),
	LABEL(20),
	LOAD2(R0, R3), SKIPNZ(R0), ENDI(0),
	ADDI(R3, 2), LOAD2(R1, R3), ADDI(R3, 2),
	MOV(R2, R0), ANDI(R2, AGAIN), SKIPZ(R2), DELAY(10),
	MOV(R2, R0), ANDI(R2, VOICE), SKIPNZ(R2), BR(21),
	OUT(R1, GF_VOICE), BR(20),
	LABEL(21),
	MOV(R2, R0), ANDI(R2, DRAM), SKIPNZ(R2), BR(22),
	OUT(R1, GF_DRAM), BR(20),
	LABEL(22),
	MOV(R2, R0), ANDI(R2, START), SKIPZ(R2), BR(24),
	OUT(R0, GF_SELECT),
	ANDI(R0, WIDE), SKIPNZ(R0), BR(23),
	OUT2(R1, GF_DATA), BR(20),
	LABEL(23),
	OUT(R1, GF_DATA_HIGH), BR(20),
	/* The card starts one voice at a time. All values are ready first, so
	 * that only port writes are between the left side and the right one. */
	LABEL(24),
	IMM(R4, 0),		/* V_CONTROL, and the first voice */
	IMM(R5, 1), IMM(R0, TICKER), MOV(R2, R1), ORI(R2, VOICE_IRQ),
	OUT(R4, GF_VOICE), OUT(R4, GF_SELECT), OUT(R1, GF_DATA_HIGH),
	OUT(R5, GF_VOICE), OUT(R4, GF_SELECT), OUT(R1, GF_DATA_HIGH),
	OUT(R0, GF_VOICE), OUT(R4, GF_SELECT), OUT(R2, GF_DATA_HIGH),
	BR(20),

	LABEL(L_QUIET),
	IMM(R4, 32),
	LABEL(30),
	ADDI(R4, 0xFFFF), OUT(R4, GF_VOICE),
	PUT8(V_CONTROL, VOICE_STOP), PUT8(V_RAMP, VOICE_STOP), DELAY(10),
	PUT8(V_CONTROL, VOICE_STOP), PUT8(V_RAMP, VOICE_STOP),
	PUT16(V_VOLUME, 0), PUT16(V_ADDRESS, 0), PUT16(V_ADDRESS + 1, 0),
	SKIPZ(R4), BR(30),
	ENDI(0),

	/* The two halves are from one moment if the high one did not change. */
	LABEL(L_LOOK),
	IMM(R0, 0), OUT(R0, GF_VOICE), IMM(R5, 8),
	LABEL(40),
	SELECT(READ | V_ADDRESS), IN2(R2, GF_DATA),
	SELECT(READ | (V_ADDRESS + 1)), IN2(R3, GF_DATA),
	SELECT(READ | V_ADDRESS), IN2(R4, GF_DATA),
	XOR(R4, R2), SKIPNZ(R4), BR(41),
	ADDI(R5, 0xFFFF), SKIPZ(R5), BR(40),
	LABEL(41),
	SHL(R2, 7), SHR(R3, 9), OR(R2, R3),
	END(R2),

	LABEL(L_ACK),
	ACKNOWLEDGE(50, 51, 52),
	END(R2)
};

/* The lines that the board uses. The registers cannot be read. */
#define L_LATCH		1
#define LATCH(m) \
	IMM(R3, (m)), LOAD1(R0, R3), OUT(R0, BOARD_LATCH)
#define LATCHES \
	IMM(R0, MIXER_NO_LINE_IN), OUT(R0, BOARD_MIXER), LATCH(M_LATCH_DMA), \
	IMM(R0, MIXER_NO_LINE_IN | MIXER_IRQ_LATCH), OUT(R0, BOARD_MIXER), LATCH(M_LATCH_IRQ), \
	DELAY(100)

static udi_pio_trans_t board_list[] = {
	LABEL(L_LATCH),
	IMM(R0, SELECT_CLEAR), OUT(R0, BOARD_SELECT),
	IMM(R0, MIXER_NO_LINE_IN), OUT(R0, BOARD_MIXER),
	IMM(R0, 0), OUT(R0, BOARD_LATCH),
	IMM(R0, SELECT_LATCH), OUT(R0, BOARD_SELECT),
	DELAY(100),
	LATCHES, LATCHES,
	IMM(R0, MIXER_NO_LINE_IN | MIXER_LATCHES), OUT(R0, BOARD_MIXER),
	ENDI(0)
};

/* Interrupt preprocessing. Result: IRQ_VOICE and IRQ_DMA. */
static udi_pio_trans_t intr_list[] = {
	IMM(R0, UDI_INTR_NO_EVENT), IMM(R1, 0),		/* 0: arming */
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 },
	ENDI(0),
	LABEL(1), LABEL(2), LABEL(3),
	ACKNOWLEDGE(50, 51, 52),
	SKIPNZ(R2), BR(9),
	END(R2),
	LABEL(9),
	NO_EVENT(UDI_INTR_UNCLAIMED)
};

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))

/* ---- the driver --------------------------------------------------------- */

#define DMA_MS		3		/* a transfer without an interrupt: look
					 * so often, */
#define DMA_LOOKS	40		/* and so many times */

typedef struct {
	pcmring_t	r;		/* first */
	unsigned	chan, looks;	/* PCMRING_FILL */
	udi_ubit16_t	*pair;		/* the end of the pairs */
} gus_t;

static void
begin(gus_t *g)
{
	g->pair = (udi_ubit16_t *)(void *)g->r.mem;
}

static void
put(gus_t *g, unsigned what, udi_ubit32_t value)
{
	udi_assert((udi_ubit8_t *)g->pair < g->r.mem + 4 * PAIRS_MAX);
	*g->pair++ = (udi_ubit16_t)what;
	*g->pair++ = (udi_ubit16_t)(value & 0xFFFF);
}

static void
write_pairs(gus_t *g)
{
	*g->pair = 0;
	pcmring_list(&g->r, 1, L_WRITE);
}

/* An address, in bytes or 16-bit words, to a pair of registers. */
static void
put_address(gus_t *g, unsigned reg, udi_ubit32_t at)
{
	put(g, WIDE | reg, at >> 7);
	put(g, WIDE | (reg + 1), at << 9);
}

static void
put_stop(gus_t *g)
{
	udi_ubit32_t v;

	for (v = 0; v < VOICES; v++) {
		put(g, VOICE, v);
		put(g, BYTE | V_CONTROL, VOICE_STOP);
		put(g, BYTE | AGAIN | V_CONTROL, VOICE_STOP);
	}
}

/* 6 dB are one step of the exponent. In between, 256 + mantissa of 512. */
static udi_ubit32_t
volume(const pcmring_t *r, udi_ubit32_t side)
{
	static const udi_ubit8_t mantissa[4] = { 255, 175, 106, 48 };
	udi_ubit32_t att;

	if (side >= 2 || r->mute[side])
		return 0;
	att = r->att[side];
	return (15 - att / 4) << 12 | (udi_ubit32_t)mantissa[att % 4] << 4;
}

static unsigned
width(const pcmring_t *r)
{
	return r->st.format == UDI_X_AUDIO_FMT_S16 ? 2 : 1;
}

/* Where a side's ring starts, in the unit of the voice's addresses. */
static udi_ubit32_t
ring_address(const pcmring_t *r, udi_ubit32_t side)
{
	return (side == 1 && r->st.channels == 2 ? RING_RIGHT : RING_LEFT) / width(r);
}

static udi_boolean_t
rate_ok(udi_ubit32_t rate)
{
	return rate >= 5000 && rate <= 48000;
}

/* ---- sequences ---------------------------------------------------------- */

static udi_boolean_t
bind_step(gus_t *g, unsigned step, udi_ubit16_t result)
{
	static const udi_ubit8_t irq_code[16] = {
		0, 0, 0, 3, 0, 2, 0, 4, 0, 1, 0, 5, 6, 0, 0, 7
	};
	pcmring_t *r = &g->r;

	switch (step) {
	case 0:
		pcmring_list(r, 1, L_PROBE);
		return TRUE;
	case 1:
		if (result != 1) {
			udi_debug_printf("udi_gus: no GF1 with memory\n");
			r->status = UDI_STAT_CANNOT_BIND;
			return FALSE;
		}
		udi_debug_printf("udi_gus: UltraSound, IRQ %u, DMA %u\n", (unsigned)r->irq,
				 (unsigned)r->channel);
		r->touched = TRUE;
		r->mem[M_LATCH_IRQ] = (udi_ubit8_t)(irq_code[r->irq] | LATCH_SHARED);
		r->mem[M_LATCH_DMA] = (udi_ubit8_t)((r->channel == 1 ? 1 : 2) | LATCH_SHARED);
		pcmring_list(r, 0, L_LATCH);
		return TRUE;
	case 2:
		pcmring_list(r, 1, L_QUIET);
		return TRUE;
	case 3:
		begin(g);
		put(g, BYTE | G_DMA, 0);
		put(g, BYTE | G_TIMERS, 0);
		put(g, BYTE | G_SAMPLING, 0);
		put(g, BYTE | G_VOICES, VOICES_14);
		write_pairs(g);
		return TRUE;
	case 4:
		pcmring_list(r, 1, L_ACK);
		return TRUE;
	case 5:
		begin(g);
		put(g, BYTE | G_RESET, RESET_RUN | RESET_DAC | RESET_IRQ);
		put(g, BYTE | AGAIN | G_RESET, RESET_RUN | RESET_DAC | RESET_IRQ);
		write_pairs(g);
		return TRUE;
	default:
		return FALSE;
	}
}

static void
start_voices(gus_t *g)
{
	pcmring_t *r = &g->r;
	pcmring_stream_t *st = &r->st;
	unsigned control = VOICE_LOOP | (width(r) == 2 ? VOICE_16 : 0U);
	udi_ubit32_t v, at;

	begin(g);
	for (v = 0; v < VOICES; v++) {
		at = ring_address(r, v);
		put(g, VOICE, v);
		put(g, BYTE | V_CONTROL, VOICE_STOP);
		put(g, BYTE | V_RAMP, VOICE_STOP);
		put(g, WIDE | V_RATE, (st->rate * 512 + 22050) / 44100 * 2);
		put_address(g, V_START, at);
		put_address(g, V_END, at + st->frames * (v == TICKER ? 1 : st->periods));
		put_address(g, V_ADDRESS, at);
		put(g, BYTE | V_PAN, v == 0 ? 0 : v == 1 ? PAN_RIGHT : 7);
		put(g, WIDE | V_VOLUME, volume(r, v));
	}
	put(g, START, control);
	put(g, START | AGAIN, control);
	write_pairs(g);
}

static udi_ubit32_t
frame_at(const pcmring_t *r, udi_ubit16_t result)
{
	udi_ubit32_t ring = r->st.periods * r->st.frames, first = ring_address(r, 0);

	if (result < first || result > first + ring)
		return PCMRING_LOST;
	return (result - first) % ring;
}

/* The period's samples to the DMA memory: all of the left side, then all of
 * the right one, padded with silence. */
static void
split(gus_t *g)
{
	pcmring_t *r = &g->r;
	pcmring_stream_t *st = &r->st;
	udi_size_t side = st->frames * width(r), size = pcmring_fill_size(r), at, n, i;
	udi_ubit8_t *chunk = r->mem + M_CHUNK, *to = r->dma;
	unsigned w = width(r), c, b;

	udi_memset(r->dma, w == 2 ? 0 : 0x80, side * st->channels);
	for (at = 0; at < size; at += n) {
		n = size - at < CHUNK ? size - at : CHUNK;
		udi_buf_read(r->fill_cb->buf, at, n, chunk);
		for (i = 0; i < n; i += st->frame, to += w)
			for (c = 0; c < st->channels; c++)
				for (b = 0; b < w; b++)
					to[c * side + b] = chunk[i + c * w + b];
	}
	udi_dma_mem_barrier(r->dmah);
}

/* One channel of the period: open the 8237's channel, tell the GF1, and wait
 * for its interrupt. If there is none, the 8237 knows. */
static udi_boolean_t
fill_step(gus_t *g, unsigned step, udi_ubit16_t result)
{
	enum { SPLIT, PROGRAM, UPLOAD, AWAIT, AWAITED, COUNT, COUNTED, NEXT };
	pcmring_t *r = &g->r;
	pcmring_stream_t *st = &r->st;
	udi_ubit32_t side = st->frames * width(r), at;
	udi_ubit8_t *data = r->dma + g->chan * side;
	unsigned i;

	switch (step) {
	case SPLIT:
		split(g);
		g->chan = 0;
		break;
	case UPLOAD:
		at = (g->chan ? RING_RIGHT : RING_LEFT) + r->fill_slot * side;
		g->looks = 0;
		r->step_irq = FALSE;
		begin(g);
		put(g, WIDE | G_DMA_ADDRESS, at >> 4);
		put(g, BYTE | G_DMA, DMA_ENABLE | DMA_IRQ |
		    (width(r) == 2 ? DMA_DATA_16 : DMA_INVERT));
		write_pairs(g);
		return TRUE;
	case AWAIT:
		pcmring_await(r, DMA_MS);
		return TRUE;
	case AWAITED:
		if (result == 0) {	/* its interrupt may have been lost */
			pcmring_list(r, 1, L_ACK);
			return TRUE;
		}
		/* FALLTHROUGH */
	case COUNT:
		r->step = COUNTED;
		pcmring_dma(r, ISADMA_COUNT);
		return TRUE;
	case COUNTED:
		if (isadma_left(r->channel, result) != 0) {
			if (++g->looks == DMA_LOOKS) {
				udi_debug_printf("udi_gus: the DMA channel stands still\n");
				r->status = UDI_STAT_HW_PROBLEM;
				return FALSE;
			}
			r->step_irq = FALSE;
			r->step = AWAITED;
			pcmring_await(r, DMA_MS);
			return TRUE;
		}
		if (r->fill_slot == 0) {
			/* A voice interpolates towards the frame after the last. */
			at = (g->chan ? RING_RIGHT : RING_LEFT) + st->periods * side;
			begin(g);
			for (i = 0; i < width(r); i++) {
				put(g, WIDE | G_DRAM_LOW, at + i);
				put(g, BYTE | G_DRAM_HIGH, at >> 16);
				put(g, DRAM, width(r) == 2 ? data[i] : data[i] ^ 0x80U);
			}
			write_pairs(g);
			return TRUE;
		}
		/* FALLTHROUGH */
	case NEXT:
		if (++g->chan == st->channels)
			return FALSE;
		break;
	default:
		break;
	}
	/* PROGRAM. It cannot fail: the bind has tried it with all the memory. */
	(void)isadma_setup(r->scratch, r->channel, r->bus + g->chan * side, side,
			   ISADMA_SINGLE | ISADMA_TO_DEVICE);
	r->step = UPLOAD;
	pcmring_dma(r, ISADMA_PROGRAM);
	return TRUE;
}

static udi_boolean_t
step_fn(pcmring_t *r, int seq, unsigned step, udi_ubit16_t result)
{
	gus_t *g = (gus_t *)(void *)r;
	udi_ubit32_t v;

	switch (seq) {
	case PCMRING_BIND:
		return bind_step(g, step, result);
	case PCMRING_START:
		if (step == 0)
			start_voices(g);
		return step == 0;
	case PCMRING_STOP:
		if (step == 0) {
			begin(g);
			put_stop(g);
			put(g, BYTE | G_DMA, 0);
			write_pairs(g);
		} else if (step == 1)
			pcmring_dma(r, ISADMA_STOP);	/* after an error */
		else if (step == 2)
			pcmring_list(r, 1, L_ACK);
		else if (step == 3)
			pcmring_list(r, 1, L_LOOK);
		else
			r->at = frame_at(r, result);
		return step < 4;
	case PCMRING_LOOK:
		if (step == 0)
			pcmring_list(r, 1, L_LOOK);
		else
			r->at = frame_at(r, result);
		return step == 0;
	case PCMRING_FILL:
		return fill_step(g, step, result);
	case PCMRING_LEVELS:
		if (step != 0 || !r->st.running)	/* start_voices() sets them */
			return FALSE;
		begin(g);
		for (v = 0; v < 2; v++) {
			put(g, VOICE, v);
			put(g, WIDE | V_VOLUME, volume(r, v));
			put(g, WIDE | AGAIN | V_VOLUME, volume(r, v));
		}
		write_pairs(g);
		return TRUE;
	case PCMRING_ACK:
		if (step == 0)
			pcmring_list(r, 1, L_ACK);
		return step == 0;
	default:			/* PCMRING_OFF */
		if (step == 0) {
			begin(g);
			put_stop(g);
			put(g, BYTE | G_RESET, 0);
			write_pairs(g);
		}
		return step == 0;
	}
}

static int
irq(pcmring_t *r, udi_ubit16_t result)
{
	(void)r;
	return (result & IRQ_VOICE ? PCMRING_PERIOD : 0) |
	       (result & IRQ_DMA ? PCMRING_STEP : 0);
}

const pcmring_hw_t pcmring_hw = {
	"udi_gus", 0x50434746UL, "50434746",
	1UL << UDI_X_AUDIO_FMT_U8 | 1UL << UDI_X_AUDIO_FMT_S16,
	UDI_X_AUDIO_RATE_CONT | UDI_X_AUDIO_RATE_8000 | UDI_X_AUDIO_RATE_11025 |
	UDI_X_AUDIO_RATE_16000 | UDI_X_AUDIO_RATE_22050 | UDI_X_AUDIO_RATE_32000 |
	UDI_X_AUDIO_RATE_44100 | UDI_X_AUDIO_RATE_48000, 5000, 48000,
	PERIOD_MIN, PERIOD_MAX, ALIGN,
	384, 48,			/* 1.5 dB */
	1U << 3 | 1U << 5 | 1U << 7 | 1U << 9 | 1U << 11 | 1U << 12 | 1U << 15,
	1U << 1 | 1U << 3,
	M_SIZE, 2 * 2 * PERIOD_MAX,
	{ { UDI_PCI_BAR_0, BOARD_SIZE, board_list, NELEM(board_list) },
	  { UDI_PCI_BAR_1, GF_SIZE, gf1_list, NELEM(gf1_list) } },
	{ UDI_PCI_BAR_1, GF_SIZE, intr_list, NELEM(intr_list) },
	step_fn, irq, rate_ok
};

static udi_primary_init_t primary_init = {
	&pcmring_mgmt_ops, pcmring_op_flags, 0, PCMRING_ATTRS, sizeof (gus_t), 0, 0
};

udi_init_t udi_init_info = {
	&primary_init, NULL, pcmring_ops_init, pcmring_cb_init, pcmring_gcb_init, NULL
};
