/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_lsi53c8xx/script.c -- the SCRIPTS program of the 53C8xx and
 * the small assembler that puts it in memory.
 *
 * The program uses only what the first 53C810 has: no LOAD and STORE, no
 * on-chip RAM, no phase mismatch jumps. Each target has its own copy with the
 * counts and addresses of its current command in the MOVE instructions. This
 * way a reselection leads to the right data without the host's help.
 *
 * The program always stops for one of the A_ reasons or for an error that the
 * chip reports. The driver changes a target's block only while the chip is
 * stopped, or before it starts that target's command.
 */

#define UDI_VERSION	0x101
#include <udi.h>
#include "lsi53c8xx.h"

/* ---- instructions ------------------------------------------------------ */

/* phases, in bits 24 to 26 */
#define DATA_OUT	0x00000000UL
#define DATA_IN		0x01000000UL
#define COMMAND		0x02000000UL
#define STATUS		0x03000000UL
#define MSG_OUT		0x06000000UL
#define MSG_IN		0x07000000UL

#define MOVE(n)		(0x08000000UL | (n))
#define SELECT_ATN	0x41000000UL	/* target ID in bits 16 to 19 */
#define WAIT_DISCONNECT	0x48000000UL
#define WAIT_RESELECT	0x50000000UL
#define SET		0x58000000UL
#define CLEAR		0x60000000UL
#define  ACK		0x40
#define  ATN		0x08
#define REG(r)		((udi_ubit32_t)(r) << 16)
#define IMM(v)		((udi_ubit32_t)(v) << 8)
#define OR_TO_SFBR	0x72000000UL
#define AND_TO_SFBR	0x74000000UL
#define AND_TO_REG	0x7C000000UL
#define JUMP		0x80000000UL
#define INT		0x98000000UL
#define COPY(n)		(0xC0000000UL | (n))	/* has a third word */

/* conditions of JUMP and INT; WHEN waits for the target's next phase */
#define ALWAYS		0x00080000UL
#define IF_PHASE	0x000A0000UL
#define WHEN_PHASE	0x000B0000UL
#define WHEN_NOT_PHASE	0x00030000UL
#define IF_BYTE(v)	(0x000C0000UL | (v))
#define IF_NOT_BYTE(v)	(0x00040000UL | (v))
#define IGNORE(bits)	IMM(bits)	/* in the comparison */

/* what the second word is */
enum {
	W_VALUE,		/* itself */
	W_PLACE,		/* the address of a place */
	W_DATA,			/* an address in the target's block */
	W_REASON,		/* an A_ code, plus the target */
	W_COPY			/* copy an instruction: from, to << 8 */
};

typedef struct {
	udi_ubit8_t	place;		/* S_NONE: no name */
	udi_ubit8_t	kind;
	udi_ubit16_t	arg;
	udi_ubit32_t	op;
} insn_t;

#define JUMP_ID		W_VALUE, 0, JUMP | IF_BYTE(0x80)	/* to be patched */

static const insn_t common[] = {
	{ C_IDLE,	W_PLACE, C_WOKEN, WAIT_RESELECT },
	{ C_RESELECTED,	W_VALUE, 0, AND_TO_SFBR | REG(R_SSID) | IMM(0x8F) },
	/* lsi_script_load() adds the ID to each */
	{ C_TABLE, JUMP_ID }, { S_NONE, JUMP_ID }, { S_NONE, JUMP_ID },
	{ S_NONE, JUMP_ID }, { S_NONE, JUMP_ID }, { S_NONE, JUMP_ID },
	{ S_NONE, JUMP_ID }, { S_NONE, JUMP_ID }, { S_NONE, JUMP_ID },
	{ S_NONE, JUMP_ID }, { S_NONE, JUMP_ID }, { S_NONE, JUMP_ID },
	{ S_NONE, JUMP_ID }, { S_NONE, JUMP_ID }, { S_NONE, JUMP_ID },
	{ S_NONE, JUMP_ID },
	{ S_NONE,	W_REASON, A_STRAY, INT | ALWAYS },
	/* reading CTEST2 clears SIGP */
	{ C_WOKEN,	W_VALUE, 0, OR_TO_SFBR | REG(R_CTEST2) },
	{ S_NONE,	W_REASON, A_WOKEN, INT | ALWAYS }
};

/* Before the target may leave the bus, SCNTL2 has to stop treating that as an
 * error. The chip does the opposite at each (re)selection. */
#define EXPECT_BUS_FREE	W_VALUE, 0, AND_TO_REG | REG(R_SCNTL2) | IMM(0x7F)

/* A phase mismatch stops the chip in the MOVE, with the rest of the count in
 * DBC. QEMU 8.2.2 only reports it and goes on after the MOVE if the
 * command has ended while the program waited for data. DBC still has the count
 * then, so stop here. In a real chip SIP is never set while SCRIPTS run. */
#define STOP_IF_SHORT(why) \
	{ S_NONE, W_VALUE, 0, AND_TO_SFBR | REG(R_ISTAT) | IMM(ISTAT_SIP) }, \
	{ S_NONE, W_REASON, why, INT | IF_NOT_BYTE(0x00) }

static const insn_t target[] = {
	{ S_START,	W_PLACE, S_LOST, SELECT_ATN },
	{ S_NONE,	W_PLACE, S_DISPATCH, JUMP | WHEN_NOT_PHASE | MSG_OUT },
	{ S_NONE,	W_DATA, B_IDENTIFY, MOVE(1) | MSG_OUT },
	{ S_NONE,	W_PLACE, S_DISPATCH, JUMP | WHEN_NOT_PHASE | COMMAND },
	{ S_COMMAND,	W_DATA, B_CDB, MOVE(6) | COMMAND },

	{ S_DISPATCH,	W_PLACE, S_MESSAGE, JUMP | WHEN_PHASE | MSG_IN },
	{ S_NONE,	W_PLACE, S_IN, JUMP | IF_PHASE | DATA_IN },
	{ S_NONE,	W_PLACE, S_OUT, JUMP | IF_PHASE | DATA_OUT },
	{ S_NONE,	W_PLACE, S_STATUS, JUMP | IF_PHASE | STATUS },
	{ S_NONE,	W_REASON, A_PHASE, INT | ALWAYS },

	/* A MOVE that has finished is replaced with an INT. The driver sees
	 * that all data has gone, and the target cannot get it twice. */
	{ S_IN,		W_REASON, A_OVER_IN, INT | ALWAYS },
	STOP_IF_SHORT(A_SHORT_IN),
	{ S_NONE,	W_COPY, S_OVER_IN | S_IN << 8, COPY(8) },
	{ S_NONE,	W_PLACE, S_DISPATCH, JUMP | ALWAYS },
	{ S_OUT,	W_REASON, A_OVER_OUT, INT | ALWAYS },
	STOP_IF_SHORT(A_SHORT_OUT),
	{ S_NONE,	W_COPY, S_OVER_OUT | S_OUT << 8, COPY(8) },
	{ S_NONE,	W_PLACE, S_DISPATCH, JUMP | ALWAYS },

	{ S_STATUS,	W_DATA, B_STATUS, MOVE(1) | STATUS },
	{ S_NONE,	W_DATA, B_MSG_IN, MOVE(1) | MSG_IN },
	{ S_NONE,	W_REASON, A_MESSAGE, INT | IF_NOT_BYTE(0x00) },
	{ S_NONE,	EXPECT_BUS_FREE },
	{ S_NONE,	W_VALUE, 0, CLEAR | ACK },
	{ S_NONE,	W_VALUE, 0, WAIT_DISCONNECT },
	{ S_NONE,	W_REASON, A_DONE, INT | ALWAYS },

	{ S_MESSAGE,	W_DATA, B_MSG_IN, MOVE(1) | MSG_IN },
	{ S_NONE,	W_PLACE, S_DISCONNECT, JUMP | IF_BYTE(0x04) },
	{ S_NONE,	W_PLACE, S_ACCEPT, JUMP | IF_BYTE(0x02) },	/* SAVE DATA POINTER */
	{ S_NONE,	W_REASON, A_MESSAGE, INT | ALWAYS },
	{ S_ACCEPT,	W_VALUE, 0, CLEAR | ACK },
	{ S_NONE,	W_PLACE, S_DISPATCH, JUMP | ALWAYS },

	{ S_DISCONNECT,	EXPECT_BUS_FREE },
	{ S_NONE,	W_VALUE, 0, CLEAR | ACK },
	{ S_NONE,	W_VALUE, 0, WAIT_DISCONNECT },
	{ S_NONE,	W_PLACE, C_IDLE, JUMP | ALWAYS },

	/* IDENTIFY for LUN 0 */
	{ S_BACK,	W_DATA, B_MSG_IN, MOVE(1) | MSG_IN },
	{ S_NONE,	W_REASON, A_MESSAGE, INT | IF_NOT_BYTE(0x80) | IGNORE(0x78) },
	{ S_NONE,	W_PLACE, S_ACCEPT, JUMP | ALWAYS },

	{ S_LOST,	W_REASON, A_LOST, INT | ALWAYS },

	/* The chip goes on before the target has answered, and sets SCNTL2 when
	 * it does. So wait for the target's phase first. */
	{ S_ABORT,	W_PLACE, S_LOST, SELECT_ATN },
	{ S_NONE,	W_REASON, A_PHASE, INT | WHEN_NOT_PHASE | MSG_OUT },
	{ S_NONE,	EXPECT_BUS_FREE },
	{ S_NONE,	W_DATA, B_ABORT, MOVE(2) | MSG_OUT },
	{ S_DROPPED,	W_VALUE, 0, WAIT_DISCONNECT },
	{ S_NONE,	W_REASON, A_ABORTED, INT | ALWAYS },

	{ S_DROP,	W_VALUE, 0, SET | ATN },
	{ S_NONE,	W_VALUE, 0, CLEAR | ACK },
	{ S_NONE,	EXPECT_BUS_FREE },
	{ S_NONE,	W_DATA, B_ABORT + 1, MOVE(1) | MSG_OUT },
	{ S_NONE,	W_PLACE, S_DROPPED, JUMP | ALWAYS },

	{ S_OVER_IN,	W_REASON, A_OVER_IN, INT | ALWAYS },
	{ S_OVER_OUT,	W_REASON, A_OVER_OUT, INT | ALWAYS }
};

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))

/* ---- the assembler ----------------------------------------------------- */

void
lsi_put32(udi_ubit8_t *p, udi_ubit32_t v)
{
	p[0] = (udi_ubit8_t)(v & 0xFF);
	p[1] = (udi_ubit8_t)((v >> 8) & 0xFF);
	p[2] = (udi_ubit8_t)((v >> 16) & 0xFF);
	p[3] = (udi_ubit8_t)((v >> 24) & 0xFF);
}

udi_ubit32_t
lsi_get32(const udi_ubit8_t *p)
{
	return (udi_ubit32_t)p[0] | (udi_ubit32_t)p[1] << 8 |
	       (udi_ubit32_t)p[2] << 16 | (udi_ubit32_t)p[3] << 24;
}

/* Find the places. The length in bytes. */
static udi_ubit32_t
measure(lsi_script_t *s, const insn_t *p, udi_ubit32_t n)
{
	udi_ubit32_t at = 0;

	for (; n > 0; n--, p++) {
		if (p->place != S_NONE)
			s->at[p->place] = (udi_ubit16_t)at;
		at += p->kind == W_COPY ? 12 : 8;
	}
	return at;
}

static void
assemble(const lsi_script_t *s, udi_ubit8_t *out, const insn_t *p, udi_ubit32_t n,
	 int t)
{
	udi_ubit32_t v, op;

	for (; n > 0; n--, p++, out += 8) {
		op = p->op;
		v = p->arg;
		switch (p->kind) {
		case W_PLACE:
			v = lsi_script_at(s, p->arg, t);
			break;
		case W_DATA:
			v = s->bus + BLOCK_AT(t) + p->arg;
			break;
		case W_REASON:
			v |= (udi_ubit32_t)t << 8;
			break;
		case W_COPY:
			v = lsi_script_at(s, p->arg & 0xFF, t);
			lsi_put32(out + 8, lsi_script_at(s, p->arg >> 8, t));
			break;
		default:
			break;
		}
		if (p->op == SELECT_ATN)
			op |= (udi_ubit32_t)t << 16;
		lsi_put32(out, op);
		lsi_put32(out + 4, v);
		if (p->kind == W_COPY)
			out += 4;
	}
}

udi_ubit32_t
lsi_script_at(const lsi_script_t *s, int place, int t)
{
	return s->bus + (place <= C_WOKEN ? COMMON_AT : BLOCK_AT(t)) + s->at[place];
}

void
lsi_script_expect(lsi_script_t *s, int t, udi_boolean_t yes)
{
	udi_ubit8_t *jump = s->va + COMMON_AT + s->at[C_TABLE] + 8 * t;

	/* The unexpected go to the INT after the table. */
	lsi_put32(jump + 4, yes ? lsi_script_at(s, S_BACK, t) :
		  lsi_script_at(s, C_TABLE, 0) + 8 * MAX_TARGETS);
}

udi_boolean_t
lsi_script_load(lsi_script_t *s)
{
	int t;

	if (measure(s, common, NELEM(common)) > BLOCK_SIZE ||
	    measure(s, target, NELEM(target)) > B_CDB)
		return FALSE;
	assemble(s, s->va + COMMON_AT, common, NELEM(common), 0);
	for (t = 0; t < MAX_TARGETS; t++) {
		lsi_put32(s->va + COMMON_AT + s->at[C_TABLE] + 8 * t,
			  JUMP | IF_BYTE(0x80UL | (udi_ubit32_t)t));
		lsi_script_expect(s, t, FALSE);
	}
	for (t = 0; t < s->targets; t++)
		assemble(s, s->va + BLOCK_AT(t), target, NELEM(target), t);
	return TRUE;
}
