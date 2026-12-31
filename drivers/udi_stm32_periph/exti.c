/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * The external interrupt lines 0 to 15 of the STM32F2 and F4: EXTI, which
 * watches them for edges, and SYSCFG, which connects them to pins. A node for
 * EXTI may have SYSCFG as its second register set. A node for SYSCFG alone
 * only changes the connections. The operations are in exti_gio.h.
 *
 * Lines 16 and up belong to the RTC, USB and others and have interrupts of
 * their own. The driver leaves their bits alone.
 *
 * Lines 0 to 4 have an interrupt each, 5 to 9 share one and so do 10 to 15.
 * These are interrupts 0 to 6 of the node, or start at the attribute
 * exti_first_irq if others come before.
 */
#include "periph.h"
#include "exti_gio.h"

/* EXTI (RM0090, 12.3) */
#define R_IMR		0x00		/* 1: interrupt */
#define R_RTSR		0x08		/* 1: rising edge */
#define R_FTSR		0x0C
#define R_PR		0x14		/* write 1 to clear */
#define ZERO_SHIFT	23		/* the bits from here on are 0 */
#define EXTI_SIZE	0x18
#define ALL_LINES	0xFFFF
#define TEST		0xA5C3

/* SYSCFG (RM0090, 9.3): four lines in each EXTICR, 4 bits a line */
#define R_EXTICR	0x08
#define SYSCFG_SIZE	0x18

#define M_KEEP		0		/* bits that stay */
#define M_BIT		1
#define M_RISING	2
#define M_FALLING	3
#define M_ENABLE	4
#define M_REG		5
#define M_VALUE		6

#define L_EDGES		3		/* EXTI */
#define L_REARM		4
#define L_GET		3		/* SYSCFG */
#define L_SET		4

/* Clear bits 0 to 15 of a register. */
#define CLEAR_LINES(reg) \
	IN(R0, reg), { UDI_PIO_STORE + UDI_PIO_DIRECT + R1, B4, R0 }, \
	ANDI(R1, ALL_LINES), XOR(R0, R1), OUT(R0, reg)
#define CHANGE(reg, w)	IN(R0, reg), AND(R0, R2), LOAD(R1, w), OR(R0, R1), OUT(R0, reg)

static udi_pio_trans_t exti_regs[] = {
	LABEL(L_PROBE),
	IN(R0, R_IMR), SHR(R0, ZERO_SHIFT), SKIPZ(R0), ENDI(PIO_ABSENT),
	CLEAR_LINES(R_IMR),
	CLEAR_LINES(R_RTSR), IMM(R1, TEST), OR(R0, R1), OUT(R0, R_RTSR),
	IN(R1, R_RTSR), XOR(R1, R0), SKIPZ(R1), ENDI(PIO_ABSENT),
	BR(L_QUIET),

	LABEL(L_QUIET),
	CLEAR_LINES(R_IMR), CLEAR_LINES(R_RTSR), CLEAR_LINES(R_FTSR),
	OUTI(R_PR, ALL_LINES),
	ENDI(PIO_OK),

	/* The line is masked while its edges change, and what it has seen until
	 * then is dropped. */
	LABEL(L_EDGES),
	LOAD(R2, M_KEEP),
	IN(R0, R_IMR), AND(R0, R2), OUT(R0, R_IMR),
	CHANGE(R_RTSR, M_RISING), CHANGE(R_FTSR, M_FALLING),
	LOAD(R1, M_BIT), OUT(R1, R_PR),
	CHANGE(R_IMR, M_ENABLE),
	IN(R1, R_IMR), XOR(R1, R0), SKIPZ(R1), ENDI(PIO_ERROR),
	ENDI(PIO_OK),

	/* The lines in the scratch space may interrupt again. If there was
	 * another edge meanwhile, it is taken here and the line stays masked:
	 * the result is these lines. The chip would interrupt for it at once,
	 * QEMU not before the next edge. */
	LABEL(L_REARM),
	IMM(R6, 0), { UDI_PIO_LOAD + UDI_PIO_SCRATCH + R6, B4, R1 },
	IN(R0, R_PR), AND(R0, R1), SKIPZ(R0), BR(10),
	IN(R0, R_IMR), OR(R0, R1), OUT(R0, R_IMR),
	ENDI(0),
	LABEL(10),
	OUT(R0, R_PR),
	{ UDI_PIO_END, B2, R0 }
};

/* Interrupt preprocessing for the lines of one interrupt: clear the edges,
 * mask these lines until the region has seen them, and return them. A line
 * can so use one control block of the bridge and no more. */
#define EXTI_INTR(lines) { \
	INTR_ARM,							\
	IN(R1, R_IMR), IN(R0, R_PR), AND(R0, R1), ANDI(R0, lines),	\
	SKIPNZ(R0), BR(9),						\
	{ UDI_PIO_STORE + UDI_PIO_DIRECT + R2, B4, R1 },		\
	SHR(R2, ZERO_SHIFT), SKIPZ(R2), BR(9),				\
	XOR(R1, R0), OUT(R1, R_IMR), OUT(R0, R_PR), IN(R1, R_PR),	\
	{ UDI_PIO_END, B2, R0 },					\
	INTR_UNCLAIMED							\
}
#define N_EXTI_INTR	27

static udi_pio_trans_t exti_intr[MAX_INTR][N_EXTI_INTR] = {
	EXTI_INTR(0x0001), EXTI_INTR(0x0002), EXTI_INTR(0x0004), EXTI_INTR(0x0008),
	EXTI_INTR(0x0010), EXTI_INTR(0x03E0), EXTI_INTR(0xFC00)
};
/* As many events as the most lines that share an interrupt. */
#define INTR_EVENTS	6

static udi_pio_trans_t syscfg_regs[] = {
	LABEL(L_PROBE),
	IN(R0, R_EXTICR), SHR(R0, 16), SKIPZ(R0), ENDI(PIO_ABSENT),
	ENDI(PIO_OK),

	LABEL(L_QUIET),
	ENDI(PIO_OK),

	LABEL(L_GET),
	LOAD(R0, M_REG), IN_AT(R1, R0), STORE(M_VALUE, R1),
	SHR(R1, 16), SKIPZ(R1), ENDI(PIO_ABSENT),
	ENDI(PIO_OK),

	/* Without its clock from the RCC the device ignores this. */
	LABEL(L_SET),
	LOAD(R0, M_REG), IN_AT(R1, R0), LOAD(R2, M_KEEP), AND(R1, R2),
	LOAD(R2, M_VALUE), OR(R1, R2), OUT_AT(R1, R0),
	IN_AT(R2, R0), XOR(R2, R1), SKIPZ(R2), ENDI(PIO_ERROR),
	ENDI(PIO_OK)
};

/* ---- bind ------------------------------------------------------------------------- */

static udi_boolean_t
attr_next(periph_t *p)
{
	udi_strcpy(p->attr_name, "exti_first_irq");
	return !p->exti.asked;
}

static const char *
attr_got(periph_t *p, udi_instance_attr_type_t type, udi_size_t len)
{
	p->exti.asked = TRUE;
	if (type == UDI_ATTR_UBIT32 && len == 4)
		p->exti.first_irq = UDI_ATTR32_GET((udi_ubit8_t *)p->attr);
	return NULL;
}

static const char *
exti_configured(periph_t *p)
{
	udi_ubit32_t first = p->exti.first_irq, n;

	if (first != 0 && first >= p->n_irq)
		return "exti_first_irq is not one of its interrupts";
	if (first > 0xFF - MAX_INTR)		/* an index has 8 bits */
		return "exti_first_irq is too high";
	n = p->n_irq - first;
	p->first_intr = (udi_ubit8_t)first;
	p->n_intr = (udi_ubit8_t)(n < MAX_INTR ? n : MAX_INTR);
	p->n_extra = p->n_reg > 1;
	return NULL;
}

static const char *
syscfg_configured(periph_t *p)
{
	(void)p;
	return NULL;
}

static udi_boolean_t
bind_step(periph_t *p, udi_ubit32_t step)
{
	if (step >= p->n_extra)
		return FALSE;
	periph_io(p, p->extra[0], L_PROBE);
	return TRUE;
}

static udi_pio_trans_t *
intr_list(udi_ubit8_t n)
{
	return exti_intr[n];
}

/* ---- edges -------------------------------------------------------------------------- */

static void edges(periph_t *p, udi_intr_event_cb_t *cb, udi_ubit16_t lines);

static void
rearmed(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	(void)buf;
	edges(gcb->context, UDI_MCB(gcb, udi_intr_event_cb_t), st == UDI_OK ? result : 0);
}

/* Report edges on these lines and let the lines interrupt again. L_QUIET comes
 * after this list if the client is unbinding meanwhile. */
static void
edges(periph_t *p, udi_intr_event_cb_t *cb, udi_ubit16_t lines)
{
	lines &= p->watched;
	if (lines == 0) {
		udi_intr_event_rdy(cb);
		return;
	}
	periph_events(p, lines);
	*(udi_ubit32_t *)UDI_GCB(cb)->scratch = lines;
	udi_pio_trans(rearmed, UDI_GCB(cb), p->regs, L_REARM, NULL, NULL);
}

static void
intr(periph_t *p, udi_intr_event_cb_t *cb)
{
	edges(p, cb, cb->intr_result);
}

/* ---- requests ------------------------------------------------------------------------- */

static udi_status_t
start(periph_t *p)
{
	udi_boolean_t alone = p->kind == &syscfg_kind;
	udi_pio_handle_t syscfg = alone ? p->regs : p->extra[0];
	udi_ubit32_t line, arg, bit, shift;
	udi_size_t len = DATA_LEN(p);

	if (PARAMS(p) == NULL)
		return UDI_STAT_NOT_UNDERSTOOD;
	line = PARAMS(p)->offset_lo;
	arg = PARAMS(p)->offset_hi;
	switch (p->g.req->op) {
	case EXTI_GIO_OP_PORT:
	case EXTI_GIO_OP_SET_PORT:
		if (!alone && p->n_extra == 0)
			return UDI_STAT_NOT_SUPPORTED;
		break;
	case EXTI_GIO_OP_SET_EDGES:
		if (alone)
			return UDI_STAT_NOT_SUPPORTED;
		break;
	default:
		return UDI_STAT_NOT_SUPPORTED;
	}
	if (line >= EXTI_GIO_LINES)
		return UDI_STAT_NOT_UNDERSTOOD;
	bit = 1UL << line;
	shift = line % 4 * 4;
	switch (p->g.req->op) {
	case EXTI_GIO_OP_PORT:
		if (arg != 0 || len != 4)
			return UDI_STAT_NOT_UNDERSTOOD;
		p->mem[M_REG] = R_EXTICR + line / 4 * 4;
		periph_io(p, syscfg, L_GET);
		return UDI_OK;
	case EXTI_GIO_OP_SET_PORT:
		if (arg >= EXTI_GIO_PORTS || len != 0)
			return UDI_STAT_NOT_UNDERSTOOD;
		p->mem[M_REG] = R_EXTICR + line / 4 * 4;
		p->mem[M_KEEP] = 0xFFFF & ~(0xFUL << shift);
		p->mem[M_VALUE] = arg << shift;
		periph_io(p, syscfg, L_SET);
		return UDI_OK;
	default:
		if ((arg & ~(udi_ubit32_t)(EXTI_GIO_RISING | EXTI_GIO_FALLING)) != 0 ||
		    len != 0)
			return UDI_STAT_NOT_UNDERSTOOD;
		if ((line < 5 ? line : line < 10 ? 5 : 6) >= p->n_intr)
			return UDI_STAT_NOT_SUPPORTED;
		p->mem[M_BIT] = bit;
		p->mem[M_KEEP] = ~bit;
		p->mem[M_RISING] = arg & EXTI_GIO_RISING ? bit : 0;
		p->mem[M_FALLING] = arg & EXTI_GIO_FALLING ? bit : 0;
		p->mem[M_ENABLE] = arg != 0 ? bit : 0;
		/* Before the registers change, so that no new edge is missed. */
		p->events &= (udi_ubit16_t)~bit;
		p->watched = (udi_ubit16_t)((p->watched & ~bit) | p->mem[M_ENABLE]);
		periph_io(p, p->regs, L_EDGES);
		return UDI_OK;
	}
}

static void
ran(periph_t *p, udi_ubit16_t result)
{
	if (result != PIO_OK)
		periph_done(p, UDI_STAT_HW_PROBLEM);
	else if (p->g.req->op == EXTI_GIO_OP_PORT) {
		put32(p->reply, p->mem[M_VALUE] >> PARAMS(p)->offset_lo % 4 * 4 & 0xF);
		periph_reply(p, 4);
	} else
		periph_done(p, UDI_OK);
}

const kind_t exti_kind = {
	"st,stm32-exti", EXTI_GIO_TYPE, exti_regs, NELEM(exti_regs), EXTI_SIZE, EXTI_GIO_LINES,
	attr_next, attr_got, exti_configured,
	syscfg_regs, NELEM(syscfg_regs), SYSCFG_SIZE, bind_step,
	intr_list, N_EXTI_INTR, INTR_EVENTS, intr,
	start, ran, NULL, NULL, NULL, NULL
};
const kind_t syscfg_kind = {
	"st,stm32-syscfg", EXTI_GIO_TYPE, syscfg_regs, NELEM(syscfg_regs), SYSCFG_SIZE,
	EXTI_GIO_LINES,
	NULL, NULL, syscfg_configured,
	NULL, 0, 0, NULL,
	NULL, 0, 0, NULL,
	start, ran, NULL, NULL, NULL, NULL
};
