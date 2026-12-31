/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * The parts of udi_stm32_periph. periph.c is the driver: bind, registers,
 * interrupts, time, events and unbind, and ../common/gio/gio_children.c is its
 * upper half. Each device of the chip has a file and a kind_t for the rest.
 *
 * One region, one device each. A device serves one request at a time, and has
 * at most one trans list, timer or buffer operation under way for it.
 */
#ifndef PERIPH_H
#define PERIPH_H

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_GIO_VERSION		0x101
#include <udi.h>
#include <udi_physio.h>
#include "../common/gio/gio_children.h"
#include "pio.h"

#define MAX_EXTRA	5	/* register sets 1 to 5 of the platform bus */
#define MAX_CHILDREN	MAX_EXTRA
#define MAX_INTR	7
#define MAX_REPLY	32	/* bytes */
#define STR_SIZE	64
#define INTR_SCRATCH	4	/* bytes */

/* The trans memory. Each device has its own names for the words. */
#define MEM_WORDS	16
#define DATA_AT		(MEM_WORDS * 4)
#define DATA_SIZE	256	/* bytes */
#define MEM_SIZE	(DATA_AT + DATA_SIZE)

/* what the lists for the registers return */
#define PIO_OK		0
#define PIO_ABSENT	1	/* nothing answers, or something else */
#define PIO_WAIT	2	/* not yet */
#define PIO_MORE	3
#define PIO_ERROR	4

/* labels that all of them have */
#define L_PROBE		1	/* is it there? Leaves it quiet */
#define L_QUIET		2	/* stop it, no interrupts */

typedef struct periph periph_t;

typedef struct {
	const char	*compatible;
	const char	*gio_type;
	udi_pio_trans_t	*regs;		/* register set 0 */
	udi_ubit16_t	n_regs;
	udi_ubit16_t	size;		/* bytes */
	udi_ubit32_t	bind_size;	/* what bind_ack reports */

	/* More attributes: put the next name in p->attr_name, FALSE if there is
	 * none, and take its value from p->attr. This and configured(), which
	 * comes after the last, return NULL or what is wrong. */
	udi_boolean_t	(*attr_next)(periph_t *p);
	const char	*(*attr_got)(periph_t *p, udi_instance_attr_type_t type,
				     udi_size_t len);
	const char	*(*configured)(periph_t *p);

	/* Register sets 1 to p->n_extra. NULL: no such */
	udi_pio_trans_t	*extra;
	udi_ubit16_t	n_extra, extra_size;
	/* Start list number step of the bind after L_PROBE, or return FALSE. */
	udi_boolean_t	(*bind_step)(periph_t *p, udi_ubit32_t step);

	/* The list for interrupt n of p->n_intr, and how many events can be on
	 * their way from it. The third gets the result of the list and calls
	 * udi_intr_event_rdy(), at once or later. */
	udi_pio_trans_t	*(*intr_list)(udi_ubit8_t n);
	udi_ubit16_t	n_intr_list;
	udi_ubit8_t	intr_events;
	void		(*intr)(periph_t *p, udi_intr_event_cb_t *cb);

	/* Serve p->g.req, whose tr_params may be missing. UDI_OK: one of the functions below was called, and the
	 * end follows. Otherwise the request ends with this status. */
	udi_status_t	(*start)(periph_t *p);
	/* The list that periph_io() started has ended, or the time is over. */
	void		(*ran)(periph_t *p, udi_ubit16_t result);
	void		(*expired)(periph_t *p);

	/* Attributes of child n after gio_type and address_locator. */
	udi_instance_attr_list_t *(*describe)(periph_t *p, udi_ubit32_t n,
					      udi_instance_attr_list_t *a);
	/* A child without a request unbinds. TRUE: a list was started, whose end
	 * must reach periph_let_go(). */
	udi_boolean_t	(*release)(periph_t *p, udi_ubit32_t n);
	/* A client that got events has gone, and the device is silent. */
	void		(*left)(periph_t *p);
} kind_t;

extern const kind_t spi_kind, adc_kind, exti_kind, syscfg_kind, timer_kind;

/* ---- SPI ---- */
typedef struct {
	udi_boolean_t	has_reg;	/* a pin with a register, not NSS */
	udi_ubit32_t	on, off;
	udi_ubit32_t	max_hz;		/* 0: unknown */
	char		compatible[STR_SIZE];	/* "": unknown */
} spi_cs_t;

typedef struct {
	udi_ubit32_t	n_cs;
	spi_cs_t	cs[MAX_CHILDREN];
	int		attr;
	udi_ubit32_t	attr_cs;

	int		step;
	udi_boolean_t	active;		/* the select of active_cs */
	udi_ubit32_t	active_cs;
	udi_boolean_t	held;		/* by that child, with these settings */
	udi_ubit32_t	held_lo, held_hz;
	udi_boolean_t	use_select, keep;
	udi_ubit32_t	bits, word_us;
	udi_ubit32_t	len, done, part;	/* bytes. part: this chunk */
	udi_ubit32_t	left;		/* words, the last time */
	udi_ubit8_t	strikes;
	udi_status_t	result;
	udi_ubit8_t	bytes[DATA_SIZE];
} spi_t;

/* ---- ADC ---- */
typedef struct {
	udi_ubit32_t	vref_mv;
	udi_boolean_t	asked;		/* for it */
	int		step;
	udi_ubit32_t	bits;
	udi_ubit8_t	strikes;
	udi_boolean_t	no_flags;	/* said so */
	udi_status_t	result;
} adc_t;

/* ---- EXTI and SYSCFG ---- */
typedef struct {
	udi_ubit32_t	first_irq;	/* the interrupt of line 0 */
	udi_boolean_t	asked;		/* for it */
} exti_t;

/* ---- timers ---- */
typedef struct { udi_ubit32_t hi, lo; } wide_t;

typedef struct {
	udi_ubit32_t	arr_max;
	wide_t		least, most;	/* clocks in a period */
	udi_ubit32_t	mode;		/* TIMER_GIO_xxx */
	udi_ubit32_t	start_mode;	/* of the request */
	udi_ubit32_t	number;		/* of the start */
	udi_ubit32_t	expiries;
	udi_ubit32_t	divisor;	/* clocks in a count */
	udi_ubit32_t	last;		/* ARR */
	udi_ubit32_t	seen_expiries, seen_counts;	/* by the last READ */
} stm32_timer_t;

/* ---- the device ---- */
struct periph {
	udi_init_context_t init_context;

	const kind_t	*kind;
	udi_channel_event_cb_t *bound_cb;	/* until the bind completes */
	udi_bus_bind_cb_t *bus_cb;	/* NULL: not bound. Also for lists */
	udi_cb_t	*timer_cb;
	udi_buf_path_t	path;
	udi_boolean_t	have_path;
	udi_ubit32_t	*mem;		/* MEM_SIZE bytes, for the lists */
	udi_pio_handle_t regs;
	udi_pio_handle_t extra[MAX_EXTRA];	/* [n]: register set n + 1 */
	udi_ubit8_t	n_extra;

	int		attr_no;	/* which attribute is being read */
	char		attr_name[32];
	udi_ubit32_t	attr[STR_SIZE / 4];
	udi_ubit32_t	clock, n_reg, n_irq;

	udi_ubit8_t	n_intr;		/* interrupts to use, from first_intr on */
	udi_ubit8_t	first_intr;
	udi_ubit8_t	intr_no;	/* being attached or detached */
	udi_ubit8_t	n_attached;
	udi_ubit8_t	n_intr_cbs;
	udi_pio_handle_t intr_regs;	/* until the bridge takes it over */
	udi_channel_t	intr_channel[MAX_INTR];
	udi_ubit32_t	intr_count;

	int		phase;
	udi_ubit32_t	step;		/* of the bind */
	udi_boolean_t	io_busy;

	gio_children_t	g;
	gio_child_t	child[MAX_CHILDREN];
	udi_gio_bind_cb_t *closing;	/* an unbind that is not passed on yet */
	udi_gio_event_cb_t *event_cb;	/* NULL: the client has it */
	udi_ubit16_t	watched;	/* events that the client wants */
	udi_ubit16_t	events;		/* those to report */
	udi_ubit8_t	last_event;
	udi_ubit8_t	reply[MAX_REPLY];

	udi_mgmt_cb_t	*unbind;

	spi_t		spi;		/* only one of them is in use */
	adc_t		adc;
	exti_t		exti;
	stm32_timer_t	timer;
};

/* Run a list on one of the handles, with p->mem. Then comes ran(). */
void periph_io(periph_t *p, udi_pio_handle_t h, udi_index_t label);
/* Come back in expired(). */
void periph_after(periph_t *p, udi_ubit32_t us);

/* The end of the request being served, without or with data. */
void periph_done(periph_t *p, udi_status_t st);
void periph_reply(periph_t *p, udi_size_t size);	/* p->reply */
/* The client of the request being served wants to unbind. */
udi_boolean_t periph_cancelled(periph_t *p);
/* After release(). */
void periph_let_go(periph_t *p);

/* Report these events, if the client wants them. */
void periph_events(periph_t *p, udi_ubit16_t events);

/* The parameters of p->g.req, and the size of its data. */
#define PARAMS(p)	((const udi_gio_rw_params_t *)(p)->g.req->tr_params)
#define DATA_LEN(p) \
	((p)->g.req->data_buf != NULL ? (p)->g.req->data_buf->buf_size : 0)

void put32(udi_ubit8_t *p, udi_ubit32_t v);

#endif
