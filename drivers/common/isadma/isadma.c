/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/common/isadma/isadma.c -- see isadma.h. Written from the Intel
 * 8237A data sheet and the PC/AT's port assignment (IBM PC/AT Technical
 * Reference): the second controller moves words, its registers are two ports
 * apart, and a page register holds address bits 16 to 23.
 */
#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#include <udi.h>
#include <udi_physio.h>
#include "isadma.h"

#define B1	UDI_PIO_1BYTE
#define B2	UDI_PIO_2BYTE
#define R0	UDI_PIO_R0
#define R1	UDI_PIO_R1
#define R2	UDI_PIO_R2
#define R3	UDI_PIO_R3
#define R4	UDI_PIO_R4
#define R5	UDI_PIO_R5
#define R7	UDI_PIO_R7
#define IMM(r, v)	{ UDI_PIO_LOAD_IMM + (r), B2, (v) }
#define LABEL(n)	{ UDI_PIO_LABEL, 0, (n) }
#define IN(r, reg)	{ UDI_PIO_IN + UDI_PIO_DIRECT + (r), B1, (reg) }
#define OUT(r, reg)	{ UDI_PIO_OUT + UDI_PIO_DIRECT + (r), B1, (reg) }
#define PUT(reg, i)	IMM(R7, (i)), \
			{ UDI_PIO_LOAD + UDI_PIO_SCRATCH + R7, B1, R0 }, OUT(R0, reg)

/* Stand-ins that isadma_list() replaces: registers, and values with the
 * channel's number within its controller in bits 0 and 1. */
enum { ADDRESS, COUNT, PAGE, MASK, MODE, CLEAR, NREGS };
#define CHANNEL		0x100
#define OPEN		(CHANNEL | 0)
#define CLOSE		(CHANNEL | 4)

static udi_pio_trans_t template_list[] = {
	LABEL(ISADMA_PROGRAM),
	IMM(R0, CLOSE), OUT(R0, MASK),
	OUT(R0, CLEAR),				/* any value: low byte next */
	PUT(MODE, 5),
	PUT(ADDRESS, 0), PUT(ADDRESS, 1), PUT(PAGE, 2),
	PUT(COUNT, 3), PUT(COUNT, 4),
	IMM(R0, OPEN), OUT(R0, MASK),
	{ UDI_PIO_END_IMM, B2, 0 },

	LABEL(ISADMA_STOP),
	IMM(R0, CLOSE), OUT(R0, MASK),
	LABEL(ISADMA_COUNT),
	/* The two halves of a running count are not from one moment. If the
	 * high byte is the same twice, the second pair is right. Otherwise it
	 * has just changed, and the first pair is. */
	IMM(R0, 0), OUT(R0, CLEAR),
	IN(R1, COUNT), IN(R2, COUNT), IN(R3, COUNT), IN(R4, COUNT),
	IMM(R5, 0),
	{ UDI_PIO_XOR + R5, B2, R2 }, { UDI_PIO_XOR + R5, B2, R4 },
	{ UDI_PIO_CSKIP + R5, B2, UDI_PIO_Z },
	{ UDI_PIO_BRANCH, 0, 4 },
	{ UDI_PIO_SHIFT_LEFT + R4, B2, 8 }, { UDI_PIO_OR + R4, B2, R3 },
	{ UDI_PIO_END, B2, R4 },
	LABEL(4),
	{ UDI_PIO_SHIFT_LEFT + R2, B2, 8 }, { UDI_PIO_OR + R2, B2, R1 },
	{ UDI_PIO_END, B2, R2 }
};
#define N_TEMPLATE	(sizeof template_list / sizeof template_list[0])
typedef char fits[N_TEMPLATE <= ISADMA_LIST &&
		  sizeof (isadma_trans_t) == sizeof (udi_pio_trans_t) ? 1 : -1];

udi_ubit16_t
isadma_list(isadma_trans_t *list, udi_ubit32_t channel)
{
	/* ports 0x80 to 0x8F are at offset 0x10 */
	static const udi_ubit8_t page[8] = {
		0x17, 0x13, 0x11, 0x12, 0, 0x1B, 0x19, 0x1A
	};
	udi_ubit8_t n = (udi_ubit8_t)(channel & 3);
	udi_ubit8_t base = 0, step = 1, reg[NREGS];
	udi_ubit16_t i;

	if (channel > 7 || channel == 4)
		return 0;
	if (channel > 4) {
		base = 0x20;
		step = 2;
	}
	reg[ADDRESS] = (udi_ubit8_t)(base + 2 * n * step);
	reg[COUNT] = (udi_ubit8_t)(base + (2 * n + 1) * step);
	reg[MASK] = (udi_ubit8_t)(base + 0xA * step);
	reg[MODE] = (udi_ubit8_t)(base + 0xB * step);
	reg[CLEAR] = (udi_ubit8_t)(base + 0xC * step);
	reg[PAGE] = page[channel];
	for (i = 0; i < N_TEMPLATE; i++) {
		udi_ubit8_t op;

		op = list[i].pio_op = template_list[i].pio_op;
		list[i].tran_size = template_list[i].tran_size;
		list[i].operand = template_list[i].operand;
		if (op >= UDI_PIO_LOAD_IMM && op <= UDI_PIO_LOAD_IMM + 7) {
			if (list[i].operand & CHANNEL)
				list[i].operand = (udi_ubit16_t)((list[i].operand & 0xFF) | n);
		} else if (op <= UDI_PIO_OUT + UDI_PIO_DIRECT + 7) {
			list[i].operand = reg[list[i].operand];
		}
	}
	return i;
}

udi_boolean_t
isadma_setup(void *scratch, udi_ubit32_t channel, udi_ubit32_t busaddr,
	     udi_ubit32_t length, udi_ubit8_t mode)
{
	udi_ubit8_t *s = scratch;
	udi_ubit32_t wide = channel > 4, at = busaddr >> wide, count;

	if (channel > 7 || channel == 4 || length == 0 || length > ISADMA_MAX ||
	    (busaddr >> 24) != 0 || ((busaddr | length) & wide) != 0 ||
	    (busaddr >> 16) != ((busaddr + length - 1) >> 16))
		return FALSE;
	count = (length >> wide) - 1;
	s[0] = (udi_ubit8_t)(at & 0xFF);
	s[1] = (udi_ubit8_t)(at >> 8 & 0xFF);
	s[2] = (udi_ubit8_t)(busaddr >> 16);
	s[3] = (udi_ubit8_t)(count & 0xFF);
	s[4] = (udi_ubit8_t)(count >> 8);
	s[5] = (udi_ubit8_t)((mode & ~3U) | (channel & 3));
	return TRUE;
}

/* The count is one less than what is left, and 0xFFFF at the end. */
udi_ubit32_t
isadma_left(udi_ubit32_t channel, udi_ubit16_t result)
{
	return (((udi_ubit32_t)result + 1) & 0xFFFF) << (channel > 4);
}
