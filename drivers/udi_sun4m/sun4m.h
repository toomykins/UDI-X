/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * Inside udi_sun4m. sun4m.c binds to the platform bus and serves one udi_gio
 * child: it maps registers, attaches interrupts, queues requests and sends events.
 * What the devices differ in is in a sun4m_kind_t each.
 *
 * One thing is done at a time: a step of the bind, a request, a chore, or the
 * coming and going of the client. It has the bus bind control block for its calls
 * and the scratch space of that, sun4m_words(), for its register accesses. It
 * ends with sun4m_answer(), sun4m_reply() or sun4m_done().
 */
#ifndef SUN4M_H
#define SUN4M_H

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_GIO_VERSION		0x101
#define UDI_X_PLATFORM_VERSION	0x091
#include <udi.h>
#include <udi_physio.h>
#include <udi_x_platform.h>

#define SUN4M_SETS	UDI_X_PLAT_MAX_REG
#define SUN4M_WORDS	4	/* of scratch space for register accesses */
#define SUN4M_REPLY	24	/* the longest answer in bytes */

typedef struct sun4m sun4m_t;
typedef void sun4m_fn_t(sun4m_t *s);

/* How to use a register set. The trans list has labels for its accesses, and
 * ends with 0 if all is well. */
typedef struct {
	udi_ubit32_t	size;		/* bytes that the driver uses */
	udi_pio_trans_t	*list;
	udi_ubit16_t	length;
} sun4m_set_t;

typedef struct {
	const char	*compatible;
	const char	*gio_type;
	const char	*name;		/* for messages */
	udi_ubit8_t	min_sets;
	/* Interrupt i is seen in register set i. */
	udi_pio_trans_t	*intr_list;	/* NULL: none */
	udi_ubit16_t	intr_length;
	udi_ubit8_t	rearm;		/* label in set 0 to run after each event, or 0 */

	/* Choose the way to use a register set, and so how many interrupts the
	 * device must have. */
	const sun4m_set_t *(*set)(sun4m_t *s, udi_ubit8_t i);
	udi_ubit8_t	(*interrupts)(sun4m_t *s);
	/* Steps of the bind, before and after the interrupts are attached. Each
	 * ends with sun4m_done(), or sun4m_refuse(). */
	sun4m_fn_t	*probe, *start;
	/* Undo that, after the interrupts are detached: the start if s->started, and
	 * what there is of the probe. */
	sun4m_fn_t	*finish;
	/* The client has come or gone (s->client). NULL: nothing to do */
	sun4m_fn_t	*client;
	/* s->req */
	sun4m_fn_t	*request;
	/* Something that is due (s->chore) */
	sun4m_fn_t	*chore;
	/* An interrupt, at any time. word is what the list left. */
	void		(*intr)(sun4m_t *s, udi_ubit8_t i, const udi_ubit32_t *word);
} sun4m_kind_t;

extern const sun4m_kind_t sun4m_iommu, sun4m_counter, sun4m_power, sun4m_auxio,
	sun4m_apc, sun4m_eccmemctl;

/* ---- state of the kinds --------------------------------------------------------- */

typedef struct {
	udi_ubit32_t	control, base;	/* as the firmware left them */
	udi_dma_handle_t dma;
	udi_ubit32_t	*table;		/* NULL: not allocated */
	udi_boolean_t	swap;
	udi_ubit32_t	table_base;	/* for the base register */
	sun4m_fn_t	*flushed;
	udi_ubit32_t	faults, status, address;
} sun4m_iommu_t;

typedef struct {
	udi_ubit32_t	mode;		/* TIMER_GIO_* */
	udi_ubit32_t	expired;
	udi_ubit32_t	period;		/* ticks */
	udi_ubit32_t	starting;	/* the period of a START that runs */
	udi_boolean_t	stop_due;	/* it has run once */
} sun4m_timer_t;

typedef struct {
	udi_ubit32_t	control;	/* as the firmware left it */
	udi_ubit32_t	corrected, others;
	udi_ubit32_t	last[3];
} sun4m_ecc_t;

struct sun4m {
	udi_init_context_t init_context;
	const sun4m_kind_t *kind;

	udi_channel_event_cb_t *bound_cb;	/* until the bind completes */
	udi_bus_bind_cb_t *bus_cb;		/* NULL: not bound */
	udi_dma_constraints_t constraints;
	udi_ubit8_t	attr[UDI_MAX_ATTR_SIZE];
	char		attr_name[24];
	udi_ubit8_t	i;			/* a loop of the bind or unbind */
	udi_ubit8_t	n_sets;
	udi_ubit8_t	n_mapped;
	udi_pio_handle_t regs[SUN4M_SETS];
	udi_ubit8_t	n_intrs;		/* to attach */
	struct sun4m_intr {
		sun4m_t		*s;
		udi_channel_t	channel;
		udi_pio_handle_t regs;		/* until the bridge takes it over */
		udi_boolean_t	attached;
		udi_ubit8_t	n_cbs;
	} intr[SUN4M_SETS];
	udi_boolean_t	started;		/* the last step of the bind has begun */
	udi_boolean_t	running;
	udi_mgmt_cb_t	*unbind;

	/* what is being done */
	udi_boolean_t	busy;
	udi_boolean_t	in_next;
	sun4m_fn_t	*then;			/* after a register access, */
	udi_boolean_t	ok;			/* which was successful */
	sun4m_fn_t	*done;			/* after a step that is no request */
	udi_boolean_t	waiting;		/* for a timer */
	udi_gio_xfer_cb_t *req, *first, *last;
	udi_boolean_t	chore_due;
	udi_ubit8_t	reply[SUN4M_REPLY];

	udi_gio_bind_cb_t *client_cb;		/* waits to be bound or unbound */
	udi_boolean_t	client;			/* there is one */
	udi_ubit32_t	size;			/* for its bind_ack */
	udi_gio_event_cb_t *event_cb;		/* NULL: the client has it */
	udi_ubit32_t	events_due;		/* a bit for each code */

	union {
		sun4m_iommu_t	iommu;
		sun4m_timer_t	timer[SUN4M_SETS];
		sun4m_ecc_t	ecc;
		udi_ubit32_t	word;		/* power: configuration as it was,
						 * auxio: half of an answer */
	} u;
};

/* ---- sun4m.c for the kinds ------------------------------------------------------- */

#define sun4m_gcb(s)	UDI_GCB((s)->bus_cb)
#define sun4m_words(s)	((udi_ubit32_t *)sun4m_gcb(s)->scratch)
#define sun4m_of(gcb)	((sun4m_t *)(gcb)->context)	/* sun4m_gcb's */

void sun4m_pio(sun4m_t *s, udi_ubit8_t set, udi_index_t label, sun4m_fn_t *then);
void sun4m_wait(sun4m_t *s, udi_ubit32_t seconds, sun4m_fn_t *then);
void sun4m_answer(sun4m_t *s, udi_status_t st);
void sun4m_reply(sun4m_t *s, udi_size_t size);		/* s->reply */
void sun4m_done(sun4m_t *s);
void sun4m_refuse(sun4m_t *s, const char *why, udi_status_t st);
void sun4m_event(sun4m_t *s, udi_ubit8_t code);		/* at any time */
void sun4m_chore(sun4m_t *s);				/* at any time */

/* The size of the request's buffer, and its parameters */
udi_size_t sun4m_length(sun4m_t *s);
#define sun4m_params(s)	((const udi_gio_rw_params_t *)(s)->req->tr_params)
void sun4m_put32(udi_ubit8_t *p, udi_ubit32_t v);
udi_ubit32_t sun4m_get32(const udi_ubit8_t *p);

/* ---- trans lists ------------------------------------------------------------------- */

#define B1	UDI_PIO_1BYTE
#define B2	UDI_PIO_2BYTE
#define B4	UDI_PIO_4BYTE
#define R0	UDI_PIO_R0
#define R1	UDI_PIO_R1
#define R2	UDI_PIO_R2
#define R3	UDI_PIO_R3
#define R6	UDI_PIO_R6
#define IMM(r, v)	{ UDI_PIO_LOAD_IMM + (r), B2, (v) }
#define MOV(rd, rs)	{ UDI_PIO_STORE + UDI_PIO_DIRECT + (rd), B4, (rs) }
#define LABEL(n)	{ UDI_PIO_LABEL, 0, (n) }
#define BR(n)		{ UDI_PIO_BRANCH, 0, (n) }
#define SKIPZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_Z }
#define SKIPNZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_NZ }
#define ENDI(v)		{ UDI_PIO_END_IMM, B2, (v) }
#define ANDI(r, v)	{ UDI_PIO_AND_IMM + (r), B4, (v) }
#define ORI(r, v)	{ UDI_PIO_OR_IMM + (r), B4, (v) }
#define SHR(r, n)	{ UDI_PIO_SHIFT_RIGHT + (r), B4, (n) }
#define XOR(rd, rs)	{ UDI_PIO_XOR + (rd), B4, (rs) }
#define IN(r, w, reg)	{ UDI_PIO_IN + UDI_PIO_DIRECT + (r), (w), (reg) }
#define OUT(r, w, reg)	{ UDI_PIO_OUT + UDI_PIO_DIRECT + (r), (w), (reg) }
/* Register <- word, word <- register. R6 is the address. */
#define LOAD(r, w)	IMM(R6, (w) * 4), { UDI_PIO_LOAD + UDI_PIO_SCRATCH + R6, B4, (r) }
#define STORE(w, r)	IMM(R6, (w) * 4), { UDI_PIO_STORE + UDI_PIO_SCRATCH + R6, B4, (r) }

/* Interrupt preprocessing. INTR_LABELS begins the list. Then it has the work, where
 * a branch to 9 means that the interrupt is not ours, and INTR_END. If all event
 * control blocks are in use the bridge uses label 3, which must not store words: it
 * has the scratch space of the bridge. R3 is lost. */
#define INTR_LABELS \
	IMM(R3, UDI_INTR_NO_EVENT), IMM(R6, 0),			\
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R6, B1, R3 },	\
	ENDI(0),						\
	LABEL(1), LABEL(2)
#define INTR_END \
	ENDI(1),						\
	LABEL(9),						\
	IMM(R3, UDI_INTR_UNCLAIMED), IMM(R6, 0),		\
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R6, B1, R3 },	\
	ENDI(0)

/* The next step runs only if r is all ones, as it is where nothing answers. r2 is
 * lost. */
#define IF_ALL_ONES(r, r2)	MOV(r2, r), { UDI_PIO_ADD_IMM + (r2), B4, 1 }, SKIPNZ(r2)

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))

#endif
