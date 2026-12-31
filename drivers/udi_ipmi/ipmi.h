/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * Inside drivers/udi_ipmi: what the engine (ipmi.c) and the two register
 * protocols (kcs.c, bt.c) know of each other.
 *
 * The engine owns the message, the PIO handle, the timer and the interrupt. It
 * runs one trans list at a time and hands each result to the protocol, which
 * only decides what to run next.
 */
#ifndef IPMI_H
#define IPMI_H

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_PCI_VERSION		0x101
#define UDI_GIO_VERSION		0x101
#include <udi.h>
#include <udi_physio.h>
#include <udi_pci.h>
#include "ipmi_gio.h"

/* ---- trans lists ----------------------------------------------------------- */

#define B1	UDI_PIO_1BYTE
#define B2	UDI_PIO_2BYTE
#define B4	UDI_PIO_4BYTE
#define R0	UDI_PIO_R0
#define R1	UDI_PIO_R1
#define R2	UDI_PIO_R2
#define R3	UDI_PIO_R3
#define R6	UDI_PIO_R6
#define R7	UDI_PIO_R7
#define IMM(r, v)	{ UDI_PIO_LOAD_IMM + (r), B2, (v) }
#define MOV(to, from)	{ UDI_PIO_STORE + UDI_PIO_DIRECT + (to), B4, (from) }
#define ANDI(r, v)	{ UDI_PIO_AND_IMM + (r), B4, (v) }
#define LABEL(n)	{ UDI_PIO_LABEL, 0, (n) }
#define BR(n)		{ UDI_PIO_BRANCH, 0, (n) }
#define SKIPZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_Z }
#define SKIPNZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_NZ }
#define IN1(r, reg)	IMM(r, 0), { UDI_PIO_IN + UDI_PIO_DIRECT + (r), B1, (reg) }
#define OUT1(r, reg)	{ UDI_PIO_OUT + UDI_PIO_DIRECT + (r), B1, (reg) }
#define PUT1(reg, v)	IMM(R6, (v)), OUT1(R6, reg)
#define ENDR(r)		{ UDI_PIO_END, B2, (r) }
#define ENDI(v)		{ UDI_PIO_END_IMM, B2, (v) }
/* Run the next operation only if r is FFh: nobody decodes the register. */
#define IFGONE(r, tmp)	IMM(tmp, 0xFF), { UDI_PIO_XOR + (tmp), B4, (r) }, SKIPNZ(tmp)
/* the word after the message in the trans memory */
#define GETWORD(r)	IMM(R6, M_WORD * 4), { UDI_PIO_LOAD + UDI_PIO_MEM + R6, B4, (r) }
#define SETWORD(r)	IMM(R6, M_WORD * 4), { UDI_PIO_STORE + UDI_PIO_MEM + R6, B4, (r) }

#define M_WORD		64	/* index of that word */
#define M_WORDS		65

/* Entry points that every protocol has, but for L_RECEIVE. All return the
 * status, except L_QUIET. */
#define L_PEEK		0	/* the start of the list: the status and nothing
				 * else, so that what waits still interrupts */
#define L_INIT		1	/* idle interface: reset what is ours, without
				 * interrupts where the device can */
#define L_LOOK		2
#define L_ARM		3	/* interrupts on */
#define L_QUIET		4	/* and off */
#define L_RECEIVE	5	/* a whole response. The engine does not look
				 * again by itself after it */
#define L_OWN		6	/* those that send something, from here to 7 */

/* An interrupt list has label 0 for arming and 1 to 3 for the interrupt. It
 * returns the status, or sets UDI_INTR_UNCLAIMED. */
#define INTR_ARMING \
	IMM(R0, UDI_INTR_NO_EVENT), IMM(R1, 0), \
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 }, \
	ENDI(0)
#define INTR_UNCLAIMED \
	IMM(R0, UDI_INTR_UNCLAIMED), IMM(R1, 0), \
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 }, \
	ENDI(0)

/* ---- the engine's state ------------------------------------------------------ */

typedef struct ipmi_state ipmi_state_t;

typedef const struct {
	const char	*name;
	udi_pio_trans_t	*list, *intr_list;
	udi_ubit16_t	list_len, intr_list_len;
	udi_ubit8_t	reg_size;
	/* A status that no working interface shows: is anything there? */
	udi_boolean_t	(*absent)(udi_ubit16_t status);
	/* Mode IPMI_RECOVER begins: bring the interface back to idle, then call
	 * ipmi_recovered(). */
	void		(*recover)(ipmi_state_t *s);
	/* An interrupt brought this status. A look at the device follows. */
	void		(*event)(ipmi_state_t *s, udi_ubit16_t status);
	/* L_PEEK brought this status. Is there still nothing to do for the
	 * message? */
	udi_boolean_t	(*waiting)(ipmi_state_t *s, udi_ubit16_t status);
	/* The list at label has ended. L_INIT and L_ARM count as L_LOOK. */
	void		(*done)(ipmi_state_t *s, udi_index_t label, udi_ubit16_t result);
} ipmi_protocol_t;

enum { IPMI_IDLE, IPMI_ACTIVE, IPMI_RECOVER };

/* The phase of a new message. Nothing of it has reached the BMC. */
#define IPMI_START	0

struct ipmi_state {
	void		*engine;	/* its region data */
	ipmi_protocol_t	*proto;
	udi_ubit32_t	*mem;		/* M_WORDS */

	udi_ubit8_t	mode;
	udi_ubit8_t	phase;		/* the protocol's, IPMI_START at first */
	udi_index_t	want;		/* list to run next, 0: none */
	udi_boolean_t	polled;		/* do not wait for interrupts */

	udi_ubit8_t	req[IPMI_MAX_REQUEST];
	udi_ubit16_t	req_len, req_pos;
	udi_ubit8_t	rsp[IPMI_MAX_RESPONSE];
	udi_ubit16_t	rsp_len;	/* can exceed sizeof rsp: overrun */

	udi_boolean_t	attention;	/* kcs: SMS_ATN is known to be set */
	udi_boolean_t	have_byte;	/* kcs: the interrupt took a byte */
	udi_ubit8_t	byte;
	udi_ubit8_t	seq;		/* bt */
};

/* The message has ended and the interface is idle. Checks the response. */
void	ipmi_finish(ipmi_state_t *s);
/* It has failed and the interface must recover. */
void	ipmi_fail(ipmi_state_t *s, udi_status_t st);
/* The interface was not idle at IPMI_START: recover, then begin again. */
void	ipmi_restart(ipmi_state_t *s);
void	ipmi_recovered(ipmi_state_t *s);
void	ipmi_attention(ipmi_state_t *s);

extern ipmi_protocol_t ipmi_kcs, ipmi_bt;

#endif
