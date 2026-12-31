/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * What the TPM drivers share: the udi_gio child (tpm_gio.h), its queue, and
 * the protocols of the two register interfaces, FIFO (also called TIS) and
 * CRB. It is compiled into each driver. The driver has one region and
 * supplies register access and a timer, both asynchronous.
 */
#ifndef TPM_CORE_H
#define TPM_CORE_H

#include "tpm_gio.h"

#define TPM_MAX		4096		/* bytes of a command or a response */

typedef struct {
	/* Set by the driver before tpm_core_probe(). */
	const char	*name;		/* for messages */
	udi_boolean_t	crb;		/* the register interface */
	udi_boolean_t	tpm2;		/* the family. CRB implies it. */
	udi_boolean_t	use_intr;	/* FIFO: tpm_core_event() will be called */
	udi_ubit32_t	r_access, r_sts, r_fifo, r_id, r_rev;	/* FIFO only */
	udi_ubit32_t	r_sum;		/* FIFO on I2C: a checksum. 0: none */
	udi_ubit8_t	*bytes;		/* max bytes of movable memory */
	udi_ubit32_t	max;
	udi_buf_path_t	path;

	/* Set by the driver before tpm_core_done(). */
	udi_ubit32_t	val;		/* of tpm_get() */

	/* For the driver to read. */
	udi_ubit32_t	id;		/* vendor in the low half, then device */
	udi_ubit32_t	rev;
	udi_ubit32_t	n_commands;

	/* private */
	udi_boolean_t	running;	/* probed and not stopped */
	udi_ubit8_t	job, state;
	udi_boolean_t	busy;		/* the driver does something for us */
	udi_boolean_t	napping;	/* and that is tpm_sleep() */
	udi_boolean_t	stepping, again;
	udi_status_t	io_status;
	udi_boolean_t	asked;		/* wrote what this state waits for */
	udi_boolean_t	have_locality;
	udi_ubit32_t	poll_reg;
	udi_timestamp_t	since;		/* the start of this wait */
	udi_ubit32_t	interval;	/* ms */
	udi_ubit32_t	limit;
	udi_ubit32_t	len, at;	/* bytes to move, and moved */
	udi_ubit32_t	room;		/* FIFO: left of the last burst count */
	udi_ubit8_t	giving_up;
	udi_boolean_t	expired, cancel;
	udi_boolean_t	uncancel;	/* FIFO: the cancel request is set */
	udi_boolean_t	event, interrupted, intr_works;
	udi_boolean_t	relied;		/* slept long, for the interrupt */
	udi_status_t	result;
	udi_boolean_t	stopping;

	udi_boolean_t	child_bound;
	udi_gio_xfer_cb_t *cur;
	udi_boolean_t	copying;	/* cur is in udi_buf_write() */
	udi_gio_xfer_cb_t *q[TPM_GIO_QUEUE];
	udi_ubit8_t	q_head, q_n;
	udi_gio_bind_cb_t *child_unbind;	/* waits for copying */
} tpm_core_t;

/* The context of the child's channel. */
typedef struct {
	void		*rdata;		/* udi_child_chan_context_t */
	udi_ubit32_t	child_ID;
} tpm_chan_t;

/* ---- the driver calls --------------------------------------------------------- */

/* Look for a TPM behind the registers. Ends in tpm_core_probed(). */
void tpm_core_probe(tpm_core_t *t);
/* Finish what the TPM is doing. Ends in tpm_core_stopped(). Not during the
 * probe, and not again. Works also if nothing was probed. */
void tpm_core_stop(tpm_core_t *t);
/* What the driver was asked to do has ended. */
void tpm_core_done(tpm_core_t *t, udi_status_t st);
/* The interrupt for a response has arrived. */
void tpm_core_event(tpm_core_t *t);
/* Answers udi_enumerate_req. */
void tpm_core_enumerate(tpm_core_t *t, udi_enumerate_cb_t *cb, udi_ubit8_t level,
			udi_index_t ops_idx);

extern udi_gio_provider_ops_t tpm_core_gio_ops;

/* ---- the driver provides ------------------------------------------------------- */

tpm_core_t *tpm_core_of(void *rdata);

/* One of these at a time. Each ends in tpm_core_done(), also within the call. */
void tpm_get(tpm_core_t *t, udi_ubit32_t reg);		/* 32 bits, to val */
void tpm_put(tpm_core_t *t, udi_ubit32_t reg, udi_ubit32_t size,
	     udi_ubit32_t val);				/* 1 or 4 bytes */
/* n bytes at bytes[at] from or to the FIFO, or in a CRB from reg on. */
void tpm_in(tpm_core_t *t, udi_ubit32_t reg, udi_ubit32_t at, udi_ubit32_t n);
void tpm_out(tpm_core_t *t, udi_ubit32_t reg, udi_ubit32_t at, udi_ubit32_t n);
void tpm_sleep(tpm_core_t *t, udi_ubit32_t ms);
/* End tpm_sleep() now, without tpm_core_done(). FALSE: it goes on. */
udi_boolean_t tpm_wake(tpm_core_t *t);
/* Locality 0 is ours: enable or disable the FIFO's interrupt for responses.
 * Only with use_intr. Ends in tpm_core_done(). */
void tpm_set_intr(tpm_core_t *t, udi_boolean_t on);

void tpm_core_probed(tpm_core_t *t, udi_status_t st);
void tpm_core_stopped(tpm_core_t *t);

#endif
