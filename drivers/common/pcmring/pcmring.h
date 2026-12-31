/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/common/pcmring/pcmring.h -- the common part of drivers for old PC
 * sound cards: a udi_x_audio provider with one playback endpoint, one volume
 * and one mute control. This is not a UDI module: each driver compiles
 * pcmring.c into its own module and defines pcmring_hw and udi_init_info.
 *
 * The card plays a ring of periods over and over by itself, and interrupts
 * about once per period. The ring is in main memory (udi_cs4231) or on the
 * card (udi_gus). The card's position decides what was played, never the
 * number of interrupts. A period that was played is refilled, or silenced if
 * the client has nothing for it, so a late client is heard as a gap.
 *
 * The registers are used by one sequence at a time. step() is called with
 * step 0, 1, 2... and each time does exactly one of
 *	pcmring_list()	run a trans list of the driver. Next: its result
 *	pcmring_dma()	run a list of isadma.h on the DMA channel. The same
 *	pcmring_wait()	sleep. Next: 0
 *	pcmring_await()	sleep until an interrupt with PCMRING_STEP. Next: 1,
 *			or 0 if none came in time
 * and returns TRUE. Or it returns FALSE: the sequence is over, and has failed
 * if step() has set `status'. It may change `step' for the next call.
 */
#ifndef PCMRING_H
#define PCMRING_H

#include "isadma.h"

#define PCMRING_PERIODS	8U		/* at most, and at least 2 */
#define PCMRING_REQS	32U		/* outstanding requests of the client */
#define PCMRING_EVENTS	2U

/* sequences */
enum {
	PCMRING_IDLE,
	PCMRING_BIND,		/* find the card and set it up, with the levels */
	PCMRING_START,		/* play the ring from its start */
	PCMRING_STOP,		/* stop it for good, and set `at' */
	PCMRING_LOOK,		/* set `at' to the frame that is played, counted
				 * from the ring's start, or to PCMRING_LOST */
	PCMRING_FILL,		/* fill_cb's frames to period fill_slot, and
				 * silence behind them. NULL: only silence */
	PCMRING_LEVELS,		/* att[] and mute[] to the card */
	PCMRING_ACK,		/* acknowledge what is pending */
	PCMRING_OFF		/* leave the card silent */
};
#define PCMRING_LOST	0xFFFFFFFFUL

/* what irq() returns */
#define PCMRING_PERIOD	1		/* look at the position */
#define PCMRING_STEP	2		/* what a sequence awaits */

typedef struct {
	udi_boolean_t	open, running, preparing;
	udi_boolean_t	failed, drained;	/* reasons to stop it */
	udi_ubit8_t	format, channels;
	udi_ubit8_t	frame;			/* bytes */
	udi_ubit32_t	rate, frames, periods;	/* frames of a period */

	udi_x_audio_data_cb_t *q[PCMRING_REQS];
	udi_ubit32_t	q_head, q_n;
	udi_ubit32_t	loaded;		/* so many are in the ring */
	udi_ubit32_t	slot;		/* the period that plays */
	udi_ubit32_t	ahead;		/* periods from there on that hold data,
					 * or are left silent */
	udi_boolean_t	has[PCMRING_PERIODS];	/* data, not silence */
	udi_boolean_t	stale[PCMRING_PERIODS];	/* neither: played before */
	udi_boolean_t	ended;		/* the last data was marked DF_LAST */
	udi_boolean_t	discont;	/* a gap before the next data */
	udi_x_audio_stream_cb_t *draining;

	udi_ubit32_t	pos_hi, pos_lo;	/* frames in completed periods */
	udi_ubit32_t	part;		/* and in the current one */
	udi_ubit32_t	xruns;
	udi_timestamp_t	looked, moved;	/* last look, last progress */
	udi_ubit32_t	still;		/* looks without progress */

	/* events that wait for a control block */
	udi_boolean_t	ev_error;
	udi_ubit8_t	ev_xruns;
	udi_ubit32_t	ev_frames;
} pcmring_stream_t;

/* The start of the driver's region data. */
typedef struct {
	udi_init_context_t init_context;

	/* for the driver */
	udi_ubit32_t	irq, channel;	/* interrupt line, DMA channel */
	udi_ubit8_t	*mem;		/* mem_size bytes, for the trans lists */
	udi_ubit8_t	*dma;		/* dma_size bytes for the DMA channel */
	udi_ubit32_t	bus;		/* and where that is */
	udi_dma_handle_t dmah;
	void		*scratch;	/* for isadma_setup() */
	pcmring_stream_t st;
	udi_ubit8_t	att[2];		/* steps of attenuation, 0 to `steps' */
	udi_ubit8_t	mute[2];
	udi_ubit32_t	rev;		/* of the card, set at bind */
	unsigned	step;
	udi_status_t	status;
	udi_ubit32_t	at;
	udi_ubit32_t	fill_slot;
	udi_x_audio_data_cb_t *fill_cb;
	udi_boolean_t	step_irq;	/* PCMRING_STEP seen. Clear it before
					 * the list that leads to one */

	/* pcmring.c only */
	udi_channel_event_cb_t *bound_cb;	/* until the bind completes */
	udi_cb_t	*bus_gcb;	/* the bus bind cb; NULL: not bound */
	udi_cb_t	*sio_gcb, *wait_gcb, *timer_gcb;
	udi_dma_constraints_t constraints;
	udi_boolean_t	have_constraints;
	udi_pio_handle_t map[2], dma_regs;
	isadma_trans_t	dma_list[ISADMA_LIST];
	udi_pio_handle_t intr_regs;	/* until the bridge takes it over */
	udi_channel_t	intr_channel;
	udi_boolean_t	intr_attached;
	unsigned	n_event_cbs;
	udi_boolean_t	touched;	/* the card has to be left silent */
	udi_boolean_t	up, leaving;

	int		seq;
	udi_boolean_t	in_step, ready, awaiting;
	udi_ubit16_t	result;
	udi_boolean_t	busy, again, look, timer_on, ticked;
	udi_boolean_t	irq_seen, progress;	/* since the last tick */
	udi_boolean_t	acked, no_irq;
	udi_ubit32_t	quiet;		/* ticks with progress, but no interrupt */
	udi_ubit32_t	n_intr;

	int		child;
	udi_x_audio_stream_cb_t *op_q[PCMRING_REQS], *op;
	udi_ubit32_t	op_head, op_n;
	unsigned	op_step;
	udi_x_audio_control_cb_t *ctl_q[PCMRING_REQS];	/* SETs on their way */
	udi_ubit32_t	ctl_n;
	udi_boolean_t	dirty;		/* the card does not have the levels */
	udi_x_audio_event_cb_t *ev[PCMRING_EVENTS];
	udi_ubit32_t	ev_n;
	udi_x_audio_bind_cb_t *child_cb;	/* its bind or unbind */
	udi_mgmt_cb_t	*unbind;
} pcmring_t;

typedef struct {
	udi_index_t	regset;
	udi_ubit32_t	length;
	udi_pio_trans_t	*list;
	udi_ubit16_t	n;		/* 0: no such map */
} pcmring_map_t;

typedef struct {
	const char	*name;		/* for messages */
	udi_ubit32_t	function_id;
	const char	*identifier;
	udi_ubit32_t	formats, rates, rate_min, rate_max;
	udi_ubit32_t	period_min, period_max, period_align;
	udi_ubit32_t	step;		/* of the volume, in 1/256 dB */
	udi_ubit8_t	steps;		/* that many below 0 dB */
	udi_ubit16_t	lines;		/* bit n: the card can use line n */
	udi_ubit8_t	channels;	/* the same for DMA channels */
	udi_size_t	mem_size, dma_size;
	pcmring_map_t	map[2], intr;	/* intr: label 1 is interrupt 0 */
	udi_boolean_t	(*step_fn)(pcmring_t *r, int seq, unsigned step,
				   udi_ubit16_t result);
	int		(*irq)(pcmring_t *r, udi_ubit16_t result);
	udi_boolean_t	(*rate_ok)(udi_ubit32_t rate);
} pcmring_hw_t;

extern const pcmring_hw_t pcmring_hw;	/* the driver's */

void pcmring_list(pcmring_t *r, int map, udi_index_t label);
void pcmring_dma(pcmring_t *r, udi_index_t label);
void pcmring_wait(pcmring_t *r, udi_ubit32_t ms);
void pcmring_await(pcmring_t *r, udi_ubit32_t ms);
/* The bytes of data that fill_cb brings, 0 for silence. */
udi_size_t pcmring_fill_size(const pcmring_t *r);

/* for the driver's udi_init_info. The manifest has the metas 1 udi_bridge and
 * 2 udi_x_audio, and
 *	parent_bind_ops 1 0 1 1
 *	child_bind_ops 2 0 2
 * and declares %isa_irq0 and %isa_dma0. */
#define PCMRING_ATTRS	5
extern udi_mgmt_ops_t pcmring_mgmt_ops;
extern udi_ops_init_t pcmring_ops_init[];
extern udi_cb_init_t pcmring_cb_init[];
extern udi_gcb_init_t pcmring_gcb_init[];
extern const udi_ubit8_t pcmring_op_flags[];

#endif
