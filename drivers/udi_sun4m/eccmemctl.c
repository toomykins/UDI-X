/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * The memory controllers of the larger sun4m machines, MCC, EMC and SMC. They correct
 * single-bit errors in memory. The driver turns that on and counts what they report.
 * It changes nothing else: the system runs from this memory.
 */
#include "sun4m.h"
#include "sun4m_gio.h"

/* 32 bits, big-endian */
#define ENABLE		0x00
#define  EN_CHECK	0x01
#define  EN_INTR	0x02		/* for corrected errors. Others always do */
#define  EN_CHIP(v)	((v) >> 24)	/* implementation and version */
#define STATUS		0x08
#define  ST_CORRECTED	0x00000001UL
#define  ST_ERRORS	0x000F		/* corrected, bad slot, timeout, uncorrected, */
#define  ST_GRAPHICS	0x0002		/* and in the upper half this one */
#define ADDRESS0	0x10
#define ADDRESS1	0x14
#define SIZE		0x18
#define CHIP_MAX	0x2F		/* implementation 2, SMC */

#define W_ENABLE	0
#define W_STATUS	1		/* of an interrupt, where 0 is the bridge's */
#define W_ADDRESS0	2
#define W_ADDRESS1	3

#define L_PROBE		1
#define L_ON		2
#define L_REARM		3
#define L_RESTORE	4

/* NetBSD writes the status back to unlock the registers. QEMU keeps what is written,
 * so a zero follows. R3 is lost. */
#define UNLOCK(r)	OUT(r, B4, STATUS), IMM(R3, 0), OUT(R3, B4, STATUS)

static udi_pio_trans_t reg_list[] = {
	LABEL(L_PROBE),
	IN(R0, B4, ENABLE), STORE(W_ENABLE, R0),
	IF_ALL_ONES(R0, R1), ENDI(1),
	ENDI(0),

	/* Forget an error from before. */
	LABEL(L_ON),
	IN(R1, B4, STATUS), UNLOCK(R1),
	IN(R0, B4, ENABLE), ORI(R0, EN_CHECK | EN_INTR), OUT(R0, B4, ENABLE),
	IN(R0, B4, ENABLE), ANDI(R0, EN_CHECK), SKIPNZ(R0), ENDI(1),
	ENDI(0),

	LABEL(L_REARM),
	IN(R0, B4, ENABLE), ORI(R0, EN_INTR), OUT(R0, B4, ENABLE),
	ENDI(0),

	/* only the bits that the driver has changed */
	LABEL(L_RESTORE),
	IN(R0, B4, ENABLE), ORI(R0, EN_CHECK | EN_INTR),
	LOAD(R1, W_ENABLE), ANDI(R1, EN_CHECK | EN_INTR), XOR(R0, R1),
	IMM(R3, EN_CHECK | EN_INTR), XOR(R0, R3), OUT(R0, B4, ENABLE),
	ENDI(0)
};

/* A bad chip can have an error at each access. So the interrupt is off until the
 * region has counted this one and runs L_REARM. */
#define TAKE_ERROR \
	IN(R0, B4, STATUS), IF_ALL_ONES(R0, R1), BR(9),				\
	MOV(R1, R0), ANDI(R1, ST_ERRORS), MOV(R2, R0), SHR(R2, 16),		\
	ANDI(R2, ST_GRAPHICS), { UDI_PIO_OR + R1, B4, R2 }, SKIPNZ(R1), BR(9),	\
	IN(R1, B4, ENABLE), ORI(R1, EN_INTR), IMM(R3, EN_INTR), XOR(R1, R3),	\
	OUT(R1, B4, ENABLE),							\
	IN(R1, B4, ADDRESS0), IN(R2, B4, ADDRESS1)

static udi_pio_trans_t intr_list[] = {
	INTR_LABELS,
	TAKE_ERROR,
	STORE(W_STATUS, R0), STORE(W_ADDRESS0, R1), STORE(W_ADDRESS1, R2),
	UNLOCK(R0),
	ENDI(1),
	/* Nobody hears of this one, but the events before it turn the interrupt on. */
	LABEL(3),
	TAKE_ERROR, UNLOCK(R0),
	INTR_END
};

static const sun4m_set_t *
set(sun4m_t *s, udi_ubit8_t i)
{
	static const sun4m_set_t only = { SIZE, reg_list, NELEM(reg_list) };

	(void)s;
	return i == 0 ? &only : NULL;
}

static udi_ubit8_t
interrupts(sun4m_t *s)
{
	(void)s;
	return 1;
}

static void
probed(sun4m_t *s)
{
	s->u.ecc.control = sun4m_words(s)[W_ENABLE];
	if (!s->ok || EN_CHIP(s->u.ecc.control) > CHIP_MAX)
		sun4m_refuse(s, "no such chip", UDI_STAT_CANNOT_BIND);
	else
		sun4m_done(s);
}

static void
probe(sun4m_t *s)
{
	sun4m_pio(s, 0, L_PROBE, probed);
}

static void
on(sun4m_t *s)
{
	if (s->ok)
		sun4m_done(s);
	else
		sun4m_refuse(s, "it does not check memory", UDI_STAT_HW_PROBLEM);
}

static void
start(sun4m_t *s)
{
	sun4m_pio(s, 0, L_ON, on);
}

static void
finish(sun4m_t *s)
{
	if (!s->started) {
		sun4m_done(s);
		return;
	}
	sun4m_words(s)[W_ENABLE] = s->u.ecc.control;
	sun4m_pio(s, 0, L_RESTORE, sun4m_done);
}

static void
intr(sun4m_t *s, udi_ubit8_t i, const udi_ubit32_t *word)
{
	sun4m_ecc_t *e = &s->u.ecc;
	udi_boolean_t corrected = (word[W_STATUS] & (ST_ERRORS |
		(udi_ubit32_t)ST_GRAPHICS << 16)) == ST_CORRECTED;

	(void)i;
	if (corrected)
		e->corrected++;
	else
		e->others++;
	e->last[0] = word[W_STATUS];
	e->last[1] = word[W_ADDRESS0];
	e->last[2] = word[W_ADDRESS1];
	sun4m_event(s, corrected ? SUN4M_ECC_EVENT_CORRECTED : SUN4M_ECC_EVENT_ERROR);
}

static void
request(sun4m_t *s)
{
	const sun4m_ecc_t *e = &s->u.ecc;
	udi_ubit8_t i;

	if (s->req->op != SUN4M_ECC_STATUS) {
		sun4m_answer(s, UDI_STAT_NOT_SUPPORTED);
		return;
	}
	if (sun4m_params(s)->offset_lo != 0 || sun4m_params(s)->offset_hi != 0 ||
	    sun4m_length(s) != 24) {
		sun4m_answer(s, UDI_STAT_NOT_UNDERSTOOD);
		return;
	}
	sun4m_put32(s->reply, EN_CHIP(e->control));
	sun4m_put32(s->reply + 4, e->corrected);
	sun4m_put32(s->reply + 8, e->others);
	for (i = 0; i < 3; i++)
		sun4m_put32(s->reply + 12 + 4 * i, e->last[i]);
	sun4m_reply(s, 24);
}

const sun4m_kind_t sun4m_eccmemctl = {
	"sun4m-eccmemctl", SUN4M_ECC_TYPE, "memory controller", 1, intr_list,
	NELEM(intr_list), L_REARM, set, interrupts, probe, start, finish, NULL, request,
	NULL, intr
};
