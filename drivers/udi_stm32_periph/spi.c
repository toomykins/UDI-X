/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * The SPI controller of the STM32F2 and F4 as a master, with the operations of
 * ../common/spi/spi_gio.h.
 *
 * It has one register for the word that goes out, one for the word that has
 * come in, and no FIFO. Only one word is under way at a time, so none can be
 * lost, and the clock stands still when the driver is late. A list waits for a
 * word only if that takes a few microseconds. With a slower clock a timer
 * does. An interrupt for every byte would cost more than either.
 *
 * Chip selects. Boards use GPIO pins. A chip select with the attributes
 * spi_cs<N>_on and spi_cs<N>_off has a 32-bit register in register set N + 1
 * that takes these values: BSRR of the pin's port, with the pin's reset bit and
 * its set bit. A single chip select may do without and is then the NSS pin, which
 * is low from the moment the controller is enabled until it is disabled.
 */
#include "periph.h"
#include "../common/spi/spi_gio.h"

/* Registers (RM0090, 28.5). 16 bits wide, and a read of 32 has zeroes above. */
#define R_CR1		0x00
#define  CR1_CPHA	0x0001
#define  CR1_CPOL	0x0002
#define  CR1_MSTR	0x0004
#define  CR1_BR_SHIFT	3		/* clock / 2^(BR + 1) */
#define  CR1_SPE	0x0040
#define  CR1_SSI	0x0100		/* the level that SSM puts in place of NSS */
#define  CR1_SSM	0x0200
#define  CR1_DFF	0x0800		/* words of 16 bits, not 8 */
#define  CR1_TEST	0x003B		/* CPHA, CPOL and BR, for the probe */
#define R_CR2		0x04
#define  CR2_SSOE	0x0004		/* NSS is an output */
#define R_SR		0x08
#define  SR_RXNE	0x0001
#define  SR_FAULT	0x0060		/* MODF, OVR */
#define  SR_BSY		0x0080
#define  SR_ZERO_SHIFT	9		/* the bits from here on are 0 */
#define R_DR		0x0C
#define R_I2SCFGR	0x1C
#define REG_SIZE	0x24

#define XFER_MAX	65535UL		/* bytes */
#define SPIN_WORD_US	16	/* the slowest word that a list waits for */
#define SPIN_US		64	/* and how long it may go on with such words */
#define STRIKES		5	/* looks without progress until we give up */

/* words of the trans memory */
#define M_CR1		0		/* without SPE */
#define M_CR2		1
#define M_PTR		2		/* the next word in this memory */
#define M_LEFT		3		/* words that have not come back */
#define M_WIDTH		4		/* bytes of a word in this memory */
#define M_POLLS		5		/* looks at SR for each word */
#define M_BURST		6		/* words to send in one go */
#define M_FLIGHT	7		/* a word is under way */
#define M_END_CR1	8		/* CR1 after the last word */
#define M_SELECT	9		/* for a chip select's register */

#define L_SETUP		3
#define L_RUN		4
#define L_END		5

/* R0 has SR. */
#define CHECK_SR	{ UDI_PIO_STORE + UDI_PIO_DIRECT + R1, B4, R0 }, \
			SHR(R1, SR_ZERO_SHIFT), SKIPZ(R1), ENDI(PIO_ABSENT)
/* Take a word that nobody wants, and with it the error flags. */
#define FLUSH		IN(R0, R_SR), ANDI(R0, SR_RXNE), SKIPZ(R0), IN(R0, R_DR), \
			IN(R0, R_SR)

static udi_pio_trans_t spi_regs[] = {
	/* Without its clock from the RCC the device reads as zero and ignores
	 * writes. */
	LABEL(L_PROBE),
	IN(R0, R_SR), CHECK_SR,
	OUTI(R_CR1, 0), OUTI(R_CR2, 0), OUTI(R_I2SCFGR, 0),
	OUTI(R_CR1, CR1_TEST), IN(R0, R_CR1), ADDI(R0, 0x10000L - CR1_TEST),
	SKIPZ(R0), ENDI(PIO_ABSENT),
	OUTI(R_CR1, 0),
	ENDI(PIO_OK),

	LABEL(L_QUIET),
	OUTI(R_CR1, 0), OUTI(R_CR2, 0), FLUSH,
	ENDI(PIO_OK),

	/* The settings may only change while the controller is off. CR2 comes
	 * first: a master whose NSS is an input that is low has a mode fault. */
	LABEL(L_SETUP),
	IN(R0, R_SR), CHECK_SR,
	LOAD(R2, M_CR2), OUT(R2, R_CR2),
	LOAD(R1, M_CR1), OUT(R1, R_CR1), FLUSH,
	ORI(R1, CR1_SPE), OUT(R1, R_CR1),
	ENDI(PIO_OK),

	LABEL(L_RUN),
	LOAD(R2, M_PTR), LOAD(R3, M_LEFT), LOAD(R4, M_BURST), LOAD(R7, M_FLIGHT),
	SKIPZ(R7), BR(21),
	LABEL(20),
	SKIPNZ(R3), BR(28),
	SKIPNZ(R4), BR(27),
	DEC(R4),
	LOAD(R0, M_WIDTH), DEC(R0), SKIPZ(R0), BR(30),
	{ UDI_PIO_LOAD + UDI_PIO_MEM + R2, B1, R1 }, ANDI(R1, 0xFF), OUT(R1, R_DR),
	LABEL(21),
	LOAD(R5, M_POLLS),
	LABEL(22),
	IN(R0, R_SR), CHECK_SR,
	{ UDI_PIO_STORE + UDI_PIO_DIRECT + R1, B4, R0 }, ANDI(R1, SR_FAULT),
	SKIPZ(R1), ENDI(PIO_ERROR),
	ANDI(R0, SR_RXNE), SKIPZ(R0), BR(23),
	DEC(R5), SKIPNZ(R5), BR(26),
	DELAY(1), BR(22),
	LABEL(23),
	IN(R1, R_DR), DEC(R3),
	LOAD(R0, M_WIDTH), DEC(R0), SKIPZ(R0), BR(31),
	{ UDI_PIO_STORE + UDI_PIO_MEM + R2, B1, R1 }, ADDI(R2, 1), BR(20),
	/* words of two bytes */
	LABEL(30),
	{ UDI_PIO_LOAD + UDI_PIO_MEM + R2, B2, R1 }, ANDI(R1, 0xFFFF), OUT(R1, R_DR),
	BR(21),
	LABEL(31),
	{ UDI_PIO_STORE + UDI_PIO_MEM + R2, B2, R1 }, ADDI(R2, 2), BR(20),
	LABEL(26),
	IMM(R7, 1), STORE(M_PTR, R2), STORE(M_LEFT, R3), STORE(M_FLIGHT, R7),
	ENDI(PIO_WAIT),
	LABEL(27),
	IMM(R7, 0), STORE(M_PTR, R2), STORE(M_LEFT, R3), STORE(M_FLIGHT, R7),
	ENDI(PIO_MORE),
	LABEL(28),
	IMM(R7, 0), STORE(M_LEFT, R3), STORE(M_FLIGHT, R7),
	ENDI(PIO_OK),

	/* BSY lasts a little longer than the last word. */
	LABEL(L_END),
	LOAD(R5, M_POLLS),
	LABEL(40),
	IN(R0, R_SR), CHECK_SR,
	ANDI(R0, SR_BSY), SKIPNZ(R0), BR(41),
	DEC(R5), SKIPNZ(R5), ENDI(PIO_WAIT),
	DELAY(1), BR(40),
	LABEL(41),
	LOAD(R1, M_END_CR1), OUT(R1, R_CR1),
	ENDI(PIO_OK)
};

/* A chip select. The read makes sure that the pin's port, another device on
 * another bus, has the value before the controller gets the next one. BSRR
 * reads as zero. */
static udi_pio_trans_t select_list[] = {
	LABEL(L_SETUP),
	LOAD(R0, M_SELECT), OUT(R0, 0),
	{ UDI_PIO_BARRIER, 0, 0 },
	IN(R0, 0),
	ENDI(PIO_OK)
};

/* ---- bind ------------------------------------------------------------------------- */

enum { A_NUM_CS, A_COMPATIBLE, A_MAX_HZ, A_ON, A_OFF };		/* attr */

static udi_boolean_t
attr_next(periph_t *p)
{
	static const char *const names[] = {
		"spi_num_cs", "spi_cs%u_compatible", "spi_cs%u_max_hz",
		"spi_cs%u_on", "spi_cs%u_off"
	};
	spi_t *s = &p->spi;

	if (s->attr != A_NUM_CS && s->attr_cs == s->n_cs)
		return FALSE;
	udi_snprintf(p->attr_name, sizeof p->attr_name, names[s->attr],
		     (unsigned)s->attr_cs);
	return TRUE;
}

static const char *
attr_got(periph_t *p, udi_instance_attr_type_t type, udi_size_t len)
{
	spi_t *s = &p->spi;
	spi_cs_t *cs = &s->cs[s->attr_cs];
	udi_boolean_t number = type == UDI_ATTR_UBIT32 && len == 4;
	udi_ubit32_t value = number ? UDI_ATTR32_GET((udi_ubit8_t *)p->attr) : 0;

	switch (s->attr) {
	case A_NUM_CS:
		s->n_cs = number ? value : 1;
		if (s->n_cs == 0 || s->n_cs > MAX_CHILDREN)
			return "no or too many chip selects";
		break;
	case A_COMPATIBLE:
		if (type == UDI_ATTR_STRING && len > 1 && len <= STR_SIZE) {
			udi_memcpy(cs->compatible, p->attr, len);
			cs->compatible[len - 1] = '\0';
		}
		break;
	case A_MAX_HZ:
		cs->max_hz = value;
		break;
	case A_ON:
		cs->on = value;
		cs->has_reg = number;
		break;
	default:
		cs->off = value;
		if (cs->has_reg != number)
			return "half a chip select register";
		/* NSS would select its device in every transfer of the others. */
		if (s->n_cs > 1 && !cs->has_reg)
			return "chip select without a register";
		s->attr_cs++;
		s->attr = A_COMPATIBLE;
		return NULL;
	}
	s->attr++;
	return NULL;
}

static const char *
configured(periph_t *p)
{
	/* The lower bound keeps a word below 10 ms. */
	if (p->clock < 1000000UL)
		return "clock frequency unknown";
	p->g.n = p->spi.n_cs;
	p->n_extra = (udi_ubit8_t)(p->spi.cs[0].has_reg ? p->spi.n_cs : 0);
	return NULL;
}

static void
chip_select(periph_t *p, udi_ubit32_t n, udi_boolean_t on)
{
	p->spi.active = on;
	p->spi.active_cs = n;
	p->mem[M_SELECT] = on ? p->spi.cs[n].on : p->spi.cs[n].off;
	periph_io(p, p->extra[n], L_SETUP);
}

/* Make every chip select idle. */
static udi_boolean_t
bind_step(periph_t *p, udi_ubit32_t step)
{
	if (step >= p->n_extra)
		return FALSE;
	chip_select(p, step, FALSE);
	return TRUE;
}

static udi_instance_attr_list_t *
describe(periph_t *p, udi_ubit32_t n, udi_instance_attr_list_t *a)
{
	a = gio_children_ubit32(a, "spi_cs", n);
	if (p->spi.cs[n].compatible[0] != '\0')
		a = gio_children_string(a, "compatible", p->spi.cs[n].compatible);
	return a;
}

/* ---- settings ------------------------------------------------------------------------- */

#define CEIL(a, b)	((a) / (b) + ((a) % (b) != 0))

/* Check a transfer and turn it into register values. */
static udi_status_t
prepare(periph_t *p)
{
	spi_t *s = &p->spi;
	const spi_cs_t *cs = &s->cs[p->g.from];
	udi_ubit32_t lo, hz, limit, bits, br;
	udi_size_t len = DATA_LEN(p);

	if (PARAMS(p) == NULL)
		return UDI_STAT_NOT_UNDERSTOOD;
	lo = PARAMS(p)->offset_lo;
	hz = PARAMS(p)->offset_hi;
	bits = SPI_GIO_WORD_OF(lo) != 0 ? SPI_GIO_WORD_OF(lo) : 8;
	if ((lo & ~SPI_GIO_KNOWN) != 0 || bits > 32 || len > XFER_MAX ||
	    ((lo & SPI_GIO_HOLD) && (lo & (SPI_GIO_NO_CS | SPI_GIO_LOOP))))
		return UDI_STAT_NOT_UNDERSTOOD;
	if ((bits != 8 && bits != 16) || (lo & SPI_GIO_LOOP) ||
	    (!cs->has_reg && (lo & SPI_GIO_NO_CS)))
		return UDI_STAT_NOT_SUPPORTED;
	if (bits == 16 && len % 2 != 0)
		return UDI_STAT_NOT_UNDERSTOOD;
	if (s->held && (((lo ^ s->held_lo) & ~SPI_GIO_HOLD) || hz != s->held_hz))
		return UDI_STAT_NOT_UNDERSTOOD;
	limit = hz;
	if (cs->max_hz != 0 && (limit == 0 || limit > cs->max_hz))
		limit = cs->max_hz;
	for (br = 0; br < 8 && (limit == 0 || CEIL(p->clock, 2UL << br) > limit); br++)
		;
	if (br == 8)
		return UDI_STAT_NOT_UNDERSTOOD;

	s->held_lo = lo;
	s->held_hz = hz;
	s->keep = (lo & SPI_GIO_HOLD) != 0;
	s->use_select = cs->has_reg && !(lo & SPI_GIO_NO_CS);
	s->bits = bits;
	s->word_us = CEIL(bits * 1000000UL, p->clock / (2UL << br));
	s->len = (udi_ubit32_t)len;
	s->done = 0;
	s->strikes = 0;
	p->mem[M_CR1] = CR1_MSTR | br << CR1_BR_SHIFT |
			(lo & SPI_GIO_CPHA ? CR1_CPHA : 0) |
			(lo & SPI_GIO_CPOL ? CR1_CPOL : 0) |
			(bits == 16 ? CR1_DFF : 0) |
			(cs->has_reg ? CR1_SSM | CR1_SSI : 0);
	p->mem[M_CR2] = cs->has_reg ? 0 : CR2_SSOE;
	/* Going off is what makes NSS idle. With a pin for the select, staying
	 * on keeps the clock line at its level. */
	p->mem[M_END_CR1] = p->mem[M_CR1] | (cs->has_reg || s->keep ? CR1_SPE : 0);
	p->mem[M_WIDTH] = bits / 8;
	p->mem[M_POLLS] = s->word_us <= SPIN_WORD_US ? 2 * s->word_us + 10 : 1;
	return UDI_OK;
}

static void
limits(periph_t *p)
{
	const spi_cs_t *cs = &p->spi.cs[p->g.from];
	udi_ubit32_t max = p->clock / 2;

	if (cs->max_hz != 0 && cs->max_hz < max)
		max = cs->max_hz;
	put32(p->reply + SPI_LIM_FLAGS, SPI_GIO_CPHA | SPI_GIO_CPOL | SPI_GIO_HOLD |
	      (cs->has_reg ? SPI_GIO_NO_CS : 0));
	put32(p->reply + SPI_LIM_LENGTH, XFER_MAX);
	put32(p->reply + SPI_LIM_MIN_HZ, CEIL(p->clock, 256));
	put32(p->reply + SPI_LIM_MAX_HZ, max);
	put32(p->reply + SPI_LIM_WORDS, 1UL << 7 | 1UL << 15);
	put32(p->reply + SPI_LIM_CS, p->g.from);
	periph_reply(p, SPI_LIMITS_SIZE);
}

/* ---- a transfer ------------------------------------------------------------------------- */

/* step: which list runs, or what the timer waits for */
enum { SETUP, SELECT, RUN, END, DESELECT, ABORT, RELEASE };

static void
finish(periph_t *p, udi_status_t st)
{
	spi_t *s = &p->spi;

	s->held = st == UDI_OK && s->keep;
	p->g.only = s->held ? p->g.from : GIO_CHILDREN_ANY;
	periph_done(p, st);
}

/* Stop, make the chip select idle, and answer. */
static void
fail(periph_t *p, udi_status_t st)
{
	p->spi.result = st;
	p->spi.step = ABORT;
	periph_io(p, p->regs, L_QUIET);
}

static void
run(periph_t *p)
{
	spi_t *s = &p->spi;

	s->step = RUN;
	p->mem[M_BURST] = s->word_us <= SPIN_WORD_US ? SPIN_US / s->word_us : 1;
	periph_io(p, p->regs, L_RUN);
}

static void
next_chunk(periph_t *p)
{
	spi_t *s = &p->spi;
	udi_ubit32_t n = s->len - s->done, i;
	udi_ubit8_t *b = (udi_ubit8_t *)p->mem + DATA_AT;
	udi_ubit16_t *w = (udi_ubit16_t *)(void *)(p->mem + MEM_WORDS);

	if (periph_cancelled(p)) {
		fail(p, UDI_STAT_TERMINATED);
		return;
	}
	if (n == 0) {
		s->step = END;
		s->strikes = 0;
		periph_io(p, p->regs, L_END);
		return;
	}
	if (n > DATA_SIZE)
		n = DATA_SIZE;
	s->part = n;
	udi_buf_read(p->g.req->data_buf, s->done, n, s->bytes);
	if (s->bits == 8)
		udi_memcpy(b, s->bytes, n);
	else
		for (i = 0; i < n / 2; i++)
			w[i] = (udi_ubit16_t)(s->bytes[2 * i] << 8 | s->bytes[2 * i + 1]);
	/* What arrives goes where it was sent from. */
	p->mem[M_PTR] = DATA_AT;
	p->mem[M_LEFT] = s->left = n / (s->bits / 8);
	p->mem[M_FLIGHT] = 0;
	s->strikes = 0;
	run(p);
}

static void
copied(udi_cb_t *gcb, udi_buf_t *buf)
{
	periph_t *p = ((gio_child_chan_t *)gcb->context)->rdata;

	p->g.req->data_buf = buf;
	p->spi.done += p->spi.part;
	next_chunk(p);
}

/* All words of the chunk are back. */
static void
chunk_done(periph_t *p)
{
	spi_t *s = &p->spi;
	udi_ubit16_t *w = (udi_ubit16_t *)(void *)(p->mem + MEM_WORDS);
	udi_ubit32_t i;

	if (s->bits == 8)
		udi_memcpy(s->bytes, p->mem + MEM_WORDS, s->part);
	else
		for (i = 0; i < s->part / 2; i++) {
			s->bytes[2 * i] = (udi_ubit8_t)(w[i] >> 8);
			s->bytes[2 * i + 1] = (udi_ubit8_t)w[i];
		}
	/* This may call back before it returns: nothing after it. */
	udi_buf_write(copied, UDI_GCB(p->g.req), s->bytes, s->part,
		      p->g.req->data_buf, s->done, s->part, p->path);
}

/* The word under way, or the end of BSY, takes longer than a list waits. */
static void
wait(periph_t *p)
{
	spi_t *s = &p->spi;

	if (p->mem[M_LEFT] != s->left) {
		s->left = p->mem[M_LEFT];
		s->strikes = 0;
	}
	if (++s->strikes > STRIKES) {
		udi_debug_printf("stm32 spi: stuck with %u words to come\n",
				 (unsigned)s->left);
		fail(p, UDI_STAT_TIMEOUT);
		return;
	}
	periph_after(p, s->strikes == 1 ? s->word_us : s->word_us + 1000);
}

static void
expired(periph_t *p)
{
	if (periph_cancelled(p))
		fail(p, UDI_STAT_TERMINATED);
	else if (p->spi.step == RUN)
		run(p);
	else
		periph_io(p, p->regs, L_END);
}

static void
ran(periph_t *p, udi_ubit16_t result)
{
	spi_t *s = &p->spi;

	switch (s->step) {
	case SETUP:
	case SELECT:
	case RUN:
	case END:
		if (result == PIO_ABSENT || result == PIO_ERROR) {
			udi_debug_printf("stm32 spi: %s\n", result == PIO_ABSENT ?
					 "the registers are gone" : "overrun or mode fault");
			fail(p, result == PIO_ABSENT ? UDI_STAT_NOT_RESPONDING :
						       UDI_STAT_HW_PROBLEM);
			return;
		}
		if (periph_cancelled(p)) {
			fail(p, UDI_STAT_TERMINATED);
			return;
		}
		break;
	case DESELECT:
		finish(p, s->result);
		return;
	case ABORT:
		if (s->active) {
			s->step = DESELECT;
			chip_select(p, s->active_cs, FALSE);
		} else
			finish(p, s->result);
		return;
	default:				/* RELEASE */
		if (s->active)
			chip_select(p, s->active_cs, FALSE);
		else {
			s->held = FALSE;
			periph_let_go(p);
		}
		return;
	}
	switch (s->step) {
	case SETUP:
		if (s->use_select && !s->active) {
			s->step = SELECT;
			chip_select(p, p->g.from, TRUE);
		} else
			next_chunk(p);
		return;
	case SELECT:
		next_chunk(p);
		return;
	case RUN:
		if (result == PIO_WAIT)
			wait(p);
		else if (result == PIO_MORE)
			run(p);
		else
			chunk_done(p);
		return;
	default:				/* END */
		if (result == PIO_WAIT)
			wait(p);
		else if (s->active && !s->keep) {
			s->step = DESELECT;
			s->result = UDI_OK;
			chip_select(p, s->active_cs, FALSE);
		} else
			finish(p, UDI_OK);
		return;
	}
}

static udi_status_t
start(periph_t *p)
{
	spi_t *s = &p->spi;
	udi_status_t st;

	switch (p->g.req->op) {
	case SPI_GIO_OP_LIMITS:
		if (DATA_LEN(p) != SPI_LIMITS_SIZE)
			return UDI_STAT_NOT_UNDERSTOOD;
		limits(p);
		return UDI_OK;
	case SPI_GIO_OP_XFER:
		break;
	default:
		return UDI_STAT_NOT_SUPPORTED;
	}
	st = prepare(p);
	if (st != UDI_OK)
		return st;
	if (s->held) {
		next_chunk(p);
		return UDI_OK;
	}
	s->step = SETUP;
	periph_io(p, p->regs, L_SETUP);
	return UDI_OK;
}

/* A client leaves while it holds the bus. */
static udi_boolean_t
release(periph_t *p, udi_ubit32_t n)
{
	if (!p->spi.held || p->g.from != n)
		return FALSE;
	p->spi.step = RELEASE;
	periph_io(p, p->regs, L_QUIET);
	return TRUE;
}

const kind_t spi_kind = {
	"st,stm32f4-spi", SPI_GIO_TYPE, spi_regs, NELEM(spi_regs), REG_SIZE, XFER_MAX,
	attr_next, attr_got, configured,
	select_list, NELEM(select_list), 4, bind_step,
	NULL, 0, 0, NULL,
	start, ran, expired, describe, release, NULL
};
