/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_iommu/iommu.c -- UDI driver for the IOMMUs of PCs, Intel VT-d and
 * AMD-Vi. A child of the platform bus and a udi_gio provider with the
 * operations of ../udi_vioiommu/viommu_gio.h. See PROVENANCE.md. One region,
 * strict C90.
 *
 * Bind sets up tables that let every endpoint pass, and then enables the
 * hardware. The client's requests are served one after the other. Each changes
 * tables, tells the hardware to forget what it has cached and waits until that
 * is done. Only then is it answered, and pages of tables are used again.
 *
 * An endpoint goes from one domain to another in two such steps, with a time in
 * between in which it is stopped. If the hardware does not answer, all further
 * requests are refused and the tables stay as they are.
 */
#include "iommu.h"

#define META_GIO	2
#define OPS_GIO		3
#define CB_EVENT	5
#define CB_GCB		6

#define LIMIT_MS	1000	/* for the hardware to do anything */
#define SLOW_TICK_MS	100	/* once interrupts have been seen */

/* Interrupt messages are written here. The hardware does not translate it, and
 * a page must not lead there. */
#define MSI_FIRST	0xFEE00000UL
#define MSI_LAST	0xFEEFFFFFUL

/* ---- PIO: a short program in memory ------------------------------------------- */

typedef struct {
	udi_ubit32_t	at;		/* the address of the next step */
	udi_ubit32_t	unused[3];
	step_t		step[MAX_STEPS + 1];
} script_t;
#define FIRST_STEP	16

#define B2	UDI_PIO_2BYTE
#define B4	UDI_PIO_4BYTE
#define R0	UDI_PIO_R0
#define R1	UDI_PIO_R1
#define R2	UDI_PIO_R2
#define R3	UDI_PIO_R3
#define R4	UDI_PIO_R4
#define R5	UDI_PIO_R5
#define R6	UDI_PIO_R6
#define R7	UDI_PIO_R7
#define IMM(r, v)	{ UDI_PIO_LOAD_IMM + (r), B2, (v) }
#define MOVE(to, from)	{ UDI_PIO_STORE + UDI_PIO_DIRECT + (to), B4, (from) }
#define ADDI(r, v)	{ UDI_PIO_ADD_IMM + (r), B4, (v) }
#define LESS1(r)	ADDI(r, 0xFFFF)
/* CPU register <- memory, memory <- CPU register. at has the address. */
#define LOAD(r, at)	{ UDI_PIO_LOAD + UDI_PIO_MEM + (at), B4, (r) }
#define STORE(at, r)	{ UDI_PIO_STORE + UDI_PIO_MEM + (at), B4, (r) }
#define LABEL(n)	{ UDI_PIO_LABEL, 0, (n) }
#define BR(n)		{ UDI_PIO_BRANCH, 0, (n) }
#define SKIPZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_Z }
#define SKIPNZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_NZ }
#define ENDI(v)		{ UDI_PIO_END_IMM, B2, (v) }

#define L_RUN		1
#define L_STEP		2
#define L_READ		3
#define L_WRITE		4
#define L_NEXT		5
#define L_POLL		6
#define POLL_TRIES	20	/* 5 us apart. After that the driver waits for 1 ms */

/* Result 0: all done. 1: a POLL step needs more time, go on with L_RUN. */
static udi_pio_trans_t step_list[] = {
	LABEL(L_RUN),
	IMM(R6, 0), LOAD(R7, R6),
	LABEL(L_STEP),
	MOVE(R6, R7), LOAD(R0, R6),			/* op */
	SKIPNZ(R0), ENDI(0),
	ADDI(R6, 4), LOAD(R1, R6),			/* reg */
	ADDI(R6, 4), LOAD(R2, R6),			/* value */
	LESS1(R0), SKIPNZ(R0), BR(L_READ),
	LESS1(R0), SKIPNZ(R0), BR(L_WRITE),
	ADDI(R6, 4), LOAD(R3, R6),			/* want */
	IMM(R5, POLL_TRIES),
	LABEL(L_POLL),
	{ UDI_PIO_IN_IND + R4, B4, R1 },
	{ UDI_PIO_AND + R4, B4, R2 },
	{ UDI_PIO_XOR + R4, B4, R3 },
	SKIPNZ(R4), BR(L_NEXT),
	{ UDI_PIO_DELAY, 0, 5 },
	LESS1(R5), SKIPZ(R5), BR(L_POLL),
	IMM(R6, 0), STORE(R6, R7),
	ENDI(1),
	LABEL(L_READ),
	{ UDI_PIO_IN_IND + R2, B4, R1 }, STORE(R6, R2),
	BR(L_NEXT),
	LABEL(L_WRITE),
	{ UDI_PIO_OUT_IND + R2, B4, R1 },
	LABEL(L_NEXT),
	ADDI(R7, sizeof (step_t)), BR(L_STEP)
};

typedef char step_is_16_bytes[sizeof (step_t) == 16 ? 1 : -1];

/* what UDI guarantees for the primary region's data */
typedef char rdata_fits[sizeof (rdata_t) <= UDI_MIN_ALLOC_LIMIT ? 1 : -1];

static int
step(job_t *j, udi_ubit32_t op, udi_ubit32_t reg, udi_ubit32_t value, udi_ubit32_t want)
{
	step_t *s = &j->step[j->n];

	udi_assert(j->n < MAX_STEPS);
	s->op = op;
	s->reg = reg;
	s->value = value;
	s->want = want;
	s[1].op = STEP_END;
	return j->n++;
}

int
step_read(job_t *j, udi_ubit32_t reg)
{
	return step(j, STEP_READ, reg, 0, 0);
}

int
step_write(job_t *j, udi_ubit32_t reg, udi_ubit32_t value)
{
	return step(j, STEP_WRITE, reg, value, 0);
}

int
step_poll(job_t *j, udi_ubit32_t reg, udi_ubit32_t bits, udi_ubit32_t want)
{
	return step(j, STEP_POLL, reg, bits, want);
}

static void stop(rdata_t *rd);
static then_t stopped;

/* Start a job if the registers are free. */
static void
pump(rdata_t *rd)
{
	script_t *script = rd->d.mem;
	job_t *j;

	if (rd->running != NULL)
		return;
	/* In turns, so that a stream of faults does not hold up the requests. */
	j = rd->faults.pending && !(rd->op.pending && rd->last == &rd->faults) ?
		&rd->faults : &rd->op;
	if (!j->pending) {
		if (rd->unbind != NULL)
			stop(rd);
		return;
	}
	rd->running = rd->last = j;
	rd->polls = 0;
	script->at = FIRST_STEP;
	udi_memcpy(script->step, j->step, sizeof (step_t) * (j->n + 1U));
	plat_dev_io(&rd->d, L_RUN);
}

/* Do the steps, then call back. Without steps that is at once. */
static void
run(rdata_t *rd, job_t *j, then_t *then)
{
	if (j->n == 0) {
		then(rd, UDI_OK);
		return;
	}
	j->then = then;
	j->pending = TRUE;
	pump(rd);
}

void
plat_dev_done(plat_dev_t *d, udi_status_t st, udi_ubit16_t result)
{
	rdata_t *rd = (rdata_t *)d;
	job_t *j = rd->running;
	then_t *then;

	if (rd->polls & 1) {			/* the wait has ended */
		rd->polls++;
		plat_dev_io(d, L_RUN);
		return;
	}
	if (st == UDI_OK && result != 0) {
		if (rd->polls < 2 * LIMIT_MS) {
			rd->polls++;
			plat_dev_wait(d, 1);
			return;
		}
		st = UDI_STAT_TIMEOUT;
	}
	udi_memcpy(j->step, ((script_t *)d->mem)->step, sizeof (step_t) * j->n);
	j->n = 0;
	j->pending = FALSE;
	rd->running = NULL;
	then = j->then;
	then(rd, st);
	if (then != stopped)	/* which was the end */
		pump(rd);
}

/* ---- memory ----------------------------------------------------------------------- */

/* Memory for the hardware is little-endian. */
udi_ubit32_t
to_le32(udi_ubit32_t v)
{
	union {
		udi_ubit8_t	b[4];
		udi_ubit32_t	v;
	} u;

	u.b[0] = (udi_ubit8_t)v;
	u.b[1] = (udi_ubit8_t)(v >> 8);
	u.b[2] = (udi_ubit8_t)(v >> 16);
	u.b[3] = (udi_ubit8_t)(v >> 24);
	return u.v;
}

static void
got_block(udi_cb_t *gcb, udi_dma_handle_t h, void *mem, udi_size_t gap,
	  udi_boolean_t single, udi_scgth_t *sg, udi_boolean_t must_swap)
{
	rdata_t *rd = gcb->context;
	block_t *b = rd->want;

	(void)gap;
	(void)must_swap;		/* no data types here: see to_le32() */
	if (mem == NULL || !single || sg->scgth_num_elements != 1 ||
	    !(sg->scgth_format & UDI_SCGTH_32) || sg->scgth_elements.el32p[0].block_length <
	    (udi_ubit32_t)rd->want_pages * PAGE) {
		if (mem != NULL)
			udi_dma_free(h);
		rd->got(rd, UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	b->va = mem;
	b->dmah = h;
	b->bus = sg->scgth_elements.el32p[0].block_busaddr;
	rd->got(rd, UDI_OK);
}

/* Contiguous, aligned, zeroed pages. */
static void
get_block(rdata_t *rd, block_t *b, udi_ubit16_t pages, then_t *got)
{
	rd->want = b;
	rd->want_pages = pages;
	rd->got = got;
	udi_dma_mem_alloc(got_block, rd->gcb, rd->constraints, UDI_DMA_IN | UDI_DMA_OUT |
			  UDI_DMA_LITTLE_ENDIAN, pages, PAGE, 0);
}

static void
get_chunk(rdata_t *rd, then_t *got)
{
	get_block(rd, &rd->chunk[rd->n_chunks].mem, CHUNK_PAGES, got);
}

static void
have_chunk(rdata_t *rd)
{
	rd->chunk[rd->n_chunks].free = 0xFFFFFFFFUL;
	rd->chunk[rd->n_chunks].stale = 0;
	rd->n_chunks++;
}

static void
free_block(block_t *b)
{
	if (b->va != NULL)
		udi_dma_free(b->dmah);
	b->va = NULL;
}

/* ---- commands ------------------------------------------------------------------------ */

void
command(rdata_t *rd, udi_ubit32_t w0, udi_ubit32_t w1, udi_ubit32_t w2, udi_ubit32_t w3)
{
	udi_ubit32_t *c = (udi_ubit32_t *)((udi_ubit8_t *)rd->shared.va + RING_AT) +
		4 * rd->tail;

	/* The ring is empty when a request starts, and takes 255. */
	c[0] = to_le32(w0);
	c[1] = to_le32(w1);
	c[2] = to_le32(w2);
	c[3] = to_le32(w3);
	rd->tail = (udi_ubit16_t)((rd->tail + 1) % RING_SLOTS);
}

static void tick(udi_cb_t *gcb);
static void read_faults(rdata_t *rd);

static udi_ubit32_t
tick_ms(const rdata_t *rd)
{
	return rd->d.interrupts != 0 ? SLOW_TICK_MS : 1;
}

static void
start_tick(rdata_t *rd)
{
	udi_time_t t;

	t.seconds = 0;
	t.nanoseconds = tick_ms(rd) * 1000000UL;
	rd->ticking = TRUE;
	udi_timer_start(tick, rd->gcb, t);
}

static void
wait_over(rdata_t *rd, udi_status_t st)
{
	rd->waiting = FALSE;
	if (rd->ticking)
		udi_timer_cancel(rd->gcb);
	rd->ticking = FALSE;
	if (st == UDI_OK)
		pages_forgotten(rd);
	rd->after(rd, st);
}

/* Whether the last command was carried out. */
static void
look(rdata_t *rd)
{
	const volatile udi_ubit32_t *done =
		(udi_ubit32_t *)((udi_ubit8_t *)rd->shared.va + DONE_AT);

	if (!rd->waiting)
		return;
	udi_dma_mem_barrier(rd->shared.dmah);
	if (from_le32(*done) == rd->number)
		wait_over(rd, UDI_OK);
}

static void
fail(rdata_t *rd, udi_status_t st)
{
	if (!rd->failed)
		udi_debug_printf("iommu: %s does not go on. Requests are refused "
				 "until the next bind\n", rd->hw->name);
	rd->failed = TRUE;
	if (rd->waiting)
		wait_over(rd, st);
}

void
broken(rdata_t *rd, const char *what, udi_ubit32_t value)
{
	udi_debug_printf("iommu: %s %08x\n", what, (unsigned)value);
	fail(rd, UDI_STAT_HW_PROBLEM);
}

static void
tick(udi_cb_t *gcb)
{
	rdata_t *rd = gcb->context;

	rd->ticking = FALSE;
	rd->waited = (udi_ubit16_t)(rd->waited + tick_ms(rd));
	look(rd);
	if (!rd->waiting || rd->ticking)
		return;
	if (rd->waited >= LIMIT_MS) {
		fail(rd, UDI_STAT_TIMEOUT);
		read_faults(rd);	/* why, if no interrupt has said it */
	} else
		start_tick(rd);
}

static void
submitted(rdata_t *rd, udi_status_t st)
{
	if (st == UDI_OK && rd->failed)
		st = UDI_STAT_HW_PROBLEM;
	rd->waiting = TRUE;
	rd->waited = 0;
	if (st != UDI_OK) {
		fail(rd, st);
		return;
	}
	look(rd);
	if (rd->waiting)
		start_tick(rd);
}

/* Have the hardware carry out the commands in the ring. It must see the changed
 * tables before it forgets the old entries. */
static void
submit(rdata_t *rd, then_t *after)
{
	int i;

	rd->number++;
	rd->after = after;
	rd->hw->write_done(rd);
	for (i = 0; i < rd->n_chunks; i++)
		udi_dma_mem_barrier(rd->chunk[i].mem.dmah);
	if (rd->table.va != NULL)
		udi_dma_mem_barrier(rd->table.dmah);
	udi_dma_mem_barrier(rd->shared.dmah);
	rd->hw->doorbell(rd, &rd->op);
	run(rd, &rd->op, submitted);
}

/* ---- faults ------------------------------------------------------------------------------ */

static void
put32(udi_ubit8_t *p, udi_ubit32_t v)
{
	p[0] = (udi_ubit8_t)v;
	p[1] = (udi_ubit8_t)(v >> 8);
	p[2] = (udi_ubit8_t)(v >> 16);
	p[3] = (udi_ubit8_t)(v >> 24);
}

static udi_ubit32_t
get32(const udi_ubit8_t *p)
{
	return p[0] | (udi_ubit32_t)p[1] << 8 | (udi_ubit32_t)p[2] << 16 |
		(udi_ubit32_t)p[3] << 24;
}

static u64_t
get64(const udi_ubit8_t *p)
{
	u64_t v;

	v.lo = get32(p);
	v.hi = get32(p + 4);
	return v;
}

/* One more after the newest that is kept. */
void
lost_fault(rdata_t *rd)
{
	udi_ubit8_t *f;

	if (rd->fault_n == 0)
		return;
	f = rd->fault[(rd->fault_head + rd->fault_n - 1) % VIOMMU_FAULTS];
	put32(f + 12, get32(f + 12) + 1);
}

/* The first faults are kept: they say most about what went wrong. */
void
keep_fault(rdata_t *rd, udi_ubit32_t reason, udi_ubit32_t flags, udi_ubit32_t ep,
	   u64_t address)
{
	udi_ubit8_t *f;

	if (rd->fault_n == VIOMMU_FAULTS) {
		lost_fault(rd);
		return;
	}
	f = rd->fault[(rd->fault_head + rd->fault_n) % VIOMMU_FAULTS];
	rd->fault_n++;
	put32(f, reason);
	put32(f + 4, flags);
	put32(f + 8, ep);
	put32(f + 12, 0);
	put32(f + 16, address.lo);
	put32(f + 20, address.hi);
	if (rd->armed)
		gio_events_send(&rd->e, VIOMMU_EVENT_FAULT);
}

static void
answer_fault(rdata_t *rd)
{
	rd->fault_asked = FALSE;
	if (rd->fault_n == 0) {
		udi_memset(rd->answer, 0, VIOMMU_FAULT_SIZE);
		put32(rd->answer, VIOMMU_FAULT_NONE);
	} else {
		udi_memcpy(rd->answer, rd->fault[rd->fault_head], VIOMMU_FAULT_SIZE);
		rd->fault_head = (udi_ubit8_t)((rd->fault_head + 1) % VIOMMU_FAULTS);
		rd->fault_n--;
	}
	gio_events_reply(rd, rd->answer, VIOMMU_FAULT_SIZE, rd->d.path);
}

static void
faults_read(rdata_t *rd, udi_status_t st)
{
	udi_boolean_t again;

	if (st != UDI_OK)
		fail(rd, st);
	else {
		rd->hw->next_faults(rd, &rd->faults);
		if (rd->faults.n != 0) {
			run(rd, &rd->faults, faults_read);
			return;
		}
	}
	rd->reading = FALSE;
	again = rd->fault_again;
	/* "None" is an answer only after a look that began after the question. */
	if (rd->fault_asked && (rd->fault_n != 0 || !again))
		answer_fault(rd);
	if (again)
		read_faults(rd);
}

static void
read_faults(rdata_t *rd)
{
	/* This can be called from next_faults(): broken() ends a request, and the
	 * next one may ask for a fault. */
	if (rd->reading) {
		rd->fault_again = TRUE;
		return;
	}
	rd->reading = TRUE;
	rd->fault_again = FALSE;
	rd->hw->first_faults(rd, &rd->faults);
	run(rd, &rd->faults, faults_read);
}

void
plat_dev_intr(plat_dev_t *d, udi_ubit16_t result)
{
	rdata_t *rd = (rdata_t *)d;

	if (!rd->started || rd->unbind != NULL)
		return;
	if (result & INTR_OVERFLOW)
		rd->overflow = TRUE;
	if (result & (INTR_FAULT | INTR_OVERFLOW))
		read_faults(rd);
	look(rd);
}

/* ---- requests -------------------------------------------------------------------------------- */

gio_children_t *
gio_children_of(void *rdata)
{
	return &((rdata_t *)rdata)->g;
}

gio_events_t *
gio_events_of(void *rdata)
{
	return &((rdata_t *)rdata)->e;
}

static void
finish(rdata_t *rd, udi_status_t st)
{
	gio_children_done(&rd->g, st);
	gio_events_settle(rd);
}

static domain_t *
find_domain(rdata_t *rd, udi_ubit32_t id)
{
	int i;

	for (i = 0; i < MAX_DOMAINS; i++)
		if (rd->domain[i].used && rd->domain[i].id == id)
			return &rd->domain[i];
	return NULL;
}

/* A new one without endpoints, or NULL if there is no memory or no number. */
static domain_t *
new_domain(rdata_t *rd, udi_ubit32_t id, udi_boolean_t bypass)
{
	domain_t *dom;
	int i;

	for (i = 0; i < MAX_DOMAINS && rd->domain[i].used; i++)
		;
	if (i == MAX_DOMAINS)
		return NULL;
	dom = &rd->domain[i];
	dom->root = bypass ? 0 : page_alloc(rd);
	if (!bypass && dom->root == 0)
		return NULL;
	dom->used = TRUE;
	dom->bypass = bypass;
	dom->id = id;
	dom->refs = 0;
	return dom;
}

static void begin(rdata_t *rd);

static void
grown(rdata_t *rd, udi_status_t st)
{
	if (st != UDI_OK) {
		finish(rd, VIOMMU_STAT(VIOMMU_S_NOMEM));
		return;
	}
	have_chunk(rd);
	begin(rd);
}

/* No page was left for a table: get more and start the request again. */
static void
grow(rdata_t *rd, udi_status_t st)
{
	if (st != UDI_OK)
		finish(rd, st);
	else if (rd->n_chunks == MAX_CHUNKS)
		finish(rd, VIOMMU_STAT(VIOMMU_S_NOMEM));
	else
		get_chunk(rd, grown);
}

/* ATTACH, second step: the endpoint is stopped and forgotten. */
static void
attach_new(rdata_t *rd, udi_status_t st)
{
	if (st != UDI_OK) {
		finish(rd, st);
		return;
	}
	rd->dom->refs++;
	rd->hw->attach(rd, rd->ep, rd->dom);
	rd->hw->forget_endpoint(rd, rd->ep, DID_NONE);
	rd->hw->forget_domain(rd, DID(rd, rd->dom));
	submit(rd, finish);
}

/* Give the domain that lost an endpoint up if that was the last. */
static void
release_old(rdata_t *rd)
{
	domain_t *old = rd->old;

	if (old == NULL || --old->refs > 0)
		return;
	if (!old->bypass) {
		tables_drop(rd, old);
		pages_forgotten(rd);	/* no entry leads to them any more */
	}
	old->used = FALSE;
}

static void
detached_for_attach(rdata_t *rd, udi_status_t st)
{
	if (st == UDI_OK)
		release_old(rd);
	attach_new(rd, st);
}

static void
detached(rdata_t *rd, udi_status_t st)
{
	if (st != UDI_OK || !rd->bypass) {
		if (st == UDI_OK)
			release_old(rd);
		finish(rd, st);
		return;
	}
	release_old(rd);
	/* back to the others, which pass */
	rd->hw->release(rd, rd->ep);
	rd->hw->forget_endpoint(rd, rd->ep, DID_NONE);
	rd->hw->forget_domain(rd, DID_BYPASS);
	submit(rd, finish);
}

/* Stop the endpoint and have it forgotten. */
static void
take_out(rdata_t *rd, then_t *then)
{
	udi_ubit32_t did = rd->hw->get_did(rd, rd->ep);

	rd->hw->block(rd, rd->ep);
	rd->hw->forget_endpoint(rd, rd->ep, did);
	rd->hw->forget_domain(rd, did);
	submit(rd, then);
}

static domain_t *
domain_of(rdata_t *rd, udi_ubit32_t ep)
{
	udi_ubit32_t did = rd->hw->get_did(rd, ep);

	return did < DID_FIRST ? NULL : &rd->domain[did - DID_FIRST];
}

static void
attach(rdata_t *rd)
{
	udi_ubit32_t id = get32(rd->arg), flags = get32(rd->arg + 8);
	udi_boolean_t bypass = (flags & VIOMMU_ATTACH_BYPASS) != 0;
	int i, used = 0;

	rd->ep = get32(rd->arg + 4);
	if (rd->ep > 0xFFFF) {
		finish(rd, VIOMMU_STAT(VIOMMU_S_NOENT));
		return;
	}
	rd->dom = find_domain(rd, id);
	if (rd->dom != NULL && rd->dom->bypass != bypass) {
		finish(rd, VIOMMU_STAT(VIOMMU_S_INVAL));
		return;
	}
	rd->old = domain_of(rd, rd->ep);
	if (rd->dom != NULL && rd->dom == rd->old) {
		finish(rd, UDI_OK);
		return;
	}
	for (i = 0; i < MAX_DOMAINS; i++)
		used += rd->domain[i].used;
	if (rd->dom == NULL && used == MAX_DOMAINS) {
		finish(rd, VIOMMU_STAT(VIOMMU_S_NOMEM));
		return;
	}
	if (!rd->hw->own_entry(rd, rd->ep) ||
	    (rd->dom == NULL && (rd->dom = new_domain(rd, id, bypass)) == NULL)) {
		grow(rd, UDI_OK);
		return;
	}
	take_out(rd, detached_for_attach);
}

static void
detach(rdata_t *rd)
{
	domain_t *dom = find_domain(rd, get32(rd->arg));

	rd->ep = get32(rd->arg + 4);
	if (dom == NULL || rd->ep > 0xFFFF) {
		finish(rd, VIOMMU_STAT(VIOMMU_S_NOENT));
		return;
	}
	rd->old = domain_of(rd, rd->ep);
	if (rd->old != dom) {
		finish(rd, VIOMMU_STAT(VIOMMU_S_INVAL));
		return;
	}
	take_out(rd, detached);
}

/* The domain, start and end of MAP and UNMAP. */
static udi_status_t
check_range(rdata_t *rd, u64_t *start, u64_t *end)
{
	u64_t top;

	*start = get64(rd->arg + 8);
	*end = get64(rd->arg + 16);
	top.lo = 0xFFFFFFFFUL;
	top.hi = rd->width == 32 ? 0 : (1UL << (rd->width - 32)) - 1;
	if (LOW(start->lo) != 0 || LOW(end->lo) != 0xFFF || below(*end, *start) ||
	    below(top, *end))
		return UDI_STAT_NOT_UNDERSTOOD;
	return UDI_OK;
}

static udi_status_t
map_domain(rdata_t *rd)
{
	rd->dom = find_domain(rd, get32(rd->arg));
	if (rd->dom == NULL)
		return VIOMMU_STAT(VIOMMU_S_NOENT);
	return rd->dom->bypass ? VIOMMU_STAT(VIOMMU_S_INVAL) : UDI_OK;
}

static void
map(rdata_t *rd)
{
	udi_ubit32_t flags = get32(rd->arg + 4);
	u64_t start, end, phys = get64(rd->arg + 24), last;
	udi_status_t st = check_range(rd, &start, &end);

	last = plus(phys, minus(end, start));
	if (flags & ~(udi_ubit32_t)(VIOMMU_MAP_READ | VIOMMU_MAP_WRITE))
		st = UDI_STAT_NOT_SUPPORTED;
	/* An entry has 52 bits for the address, and one without permissions
	 * would be empty. */
	else if (flags == 0 || LOW(phys.lo) != 0 || below(last, phys) || last.hi >> 20 != 0 ||
		 (phys.hi == 0 && phys.lo <= MSI_LAST && (last.hi != 0 || last.lo >= MSI_FIRST)))
		st = UDI_STAT_NOT_UNDERSTOOD;
	if (st == UDI_OK)
		st = map_domain(rd);
	if (st == UDI_OK && range_used(rd, rd->dom, start, end))
		st = VIOMMU_STAT(VIOMMU_S_INVAL);
	if (st != UDI_OK) {
		finish(rd, st);
		return;
	}
	st = range_map(rd, rd->dom, start, end, phys, flags) ? UDI_OK : UDI_STAT_BUSY;
	/* Some units also remember that nothing was there, and others need a
	 * push to see the new entries. */
	rd->hw->forget_domain(rd, DID(rd, rd->dom));
	submit(rd, st == UDI_OK ? finish : grow);
}

static void
unmap(rdata_t *rd)
{
	u64_t start, end;
	udi_status_t st = check_range(rd, &start, &end);

	if (st == UDI_OK)
		st = map_domain(rd);
	if (st == UDI_OK && range_splits(rd, rd->dom, start, end))
		st = VIOMMU_STAT(VIOMMU_S_RANGE);
	if (st != UDI_OK) {
		finish(rd, st);
		return;
	}
	range_unmap(rd, rd->dom, start, end);
	rd->hw->forget_domain(rd, DID(rd, rd->dom));
	submit(rd, finish);
}

static void
set_bypass(rdata_t *rd)
{
	udi_ubit32_t on = get32(rd->arg);

	if (on > 1) {
		finish(rd, UDI_STAT_NOT_UNDERSTOOD);
		return;
	}
	rd->bypass = on != 0;
	rd->hw->unattached(rd);
	rd->hw->forget_all(rd);
	submit(rd, finish);
}

/* Serve ATTACH, DETACH, MAP, UNMAP or BYPASS, whose argument is in rd->arg. */
static void
begin(rdata_t *rd)
{
	if (rd->failed) {
		finish(rd, UDI_STAT_HW_PROBLEM);
		return;
	}
	switch (rd->g.req->op) {
	case VIOMMU_OP_ATTACH:
		if (get32(rd->arg + 8) & ~(udi_ubit32_t)VIOMMU_ATTACH_BYPASS)
			finish(rd, UDI_STAT_NOT_SUPPORTED);
		else
			attach(rd);
		return;
	case VIOMMU_OP_DETACH:
		detach(rd);
		return;
	case VIOMMU_OP_MAP:
		map(rd);
		return;
	case VIOMMU_OP_UNMAP:
		unmap(rd);
		return;
	default:
		set_bypass(rd);
		return;
	}
}

static void
geometry(rdata_t *rd)
{
	udi_ubit8_t *a = rd->answer;
	int level;
	udi_ubit32_t sizes = 0;

	for (level = 1; level <= rd->leaf_level; level++)
		sizes |= size_mask(level).lo + 1;
	udi_memset(a, 0, VIOMMU_GEOMETRY_SIZE);
	put32(a, sizes);
	put32(a + 16, 0xFFFFFFFFUL);
	put32(a + 20, rd->width == 32 ? 0 : (1UL << (rd->width - 32)) - 1);
	put32(a + 28, 0xFFFFFFFFUL);
	put32(a + 32, VIOMMU_CAN_MAP | VIOMMU_CAN_PROBE | VIOMMU_CAN_BYPASS);
	put32(a + 36, rd->bypass);
	gio_events_reply(rd, a, VIOMMU_GEOMETRY_SIZE, rd->d.path);
}

/* All endpoints have the same reserved range. */
static void
reserved(rdata_t *rd, udi_size_t size)
{
	udi_ubit8_t *a = rd->answer;

	if (get32(rd->arg) > 0xFFFF) {
		finish(rd, VIOMMU_STAT(VIOMMU_S_NOENT));
		return;
	}
	udi_memset(a, 0, sizeof rd->answer);
	put32(a, 1);
	put32(a + 8, VIOMMU_RANGE_MSI);
	put32(a + 16, MSI_FIRST);
	put32(a + 24, MSI_LAST);
	gio_events_reply(rd, a, size, rd->d.path);
}

void
gio_children_start(void *rdata)
{
	rdata_t *rd = rdata;
	udi_gio_xfer_cb_t *cb = rd->g.req;
	udi_size_t size = cb->data_buf != NULL ? cb->data_buf->buf_size : 0, need;

	if (gio_events_refuse(&rd->e, &rd->g))
		return;
	switch (cb->op) {
	case VIOMMU_OP_GEOMETRY: need = VIOMMU_GEOMETRY_SIZE; break;
	case VIOMMU_OP_ATTACH: need = VIOMMU_ATTACH_SIZE; break;
	case VIOMMU_OP_DETACH: need = VIOMMU_DETACH_SIZE; break;
	case VIOMMU_OP_MAP: need = VIOMMU_MAP_SIZE; break;
	case VIOMMU_OP_UNMAP: need = VIOMMU_UNMAP_SIZE; break;
	case VIOMMU_OP_BYPASS: need = VIOMMU_BYPASS_SIZE; break;
	case VIOMMU_OP_FAULT: need = VIOMMU_FAULT_SIZE; break;
	case VIOMMU_OP_PROBE:
		need = size >= VIOMMU_PROBE_SIZE(0) && size <= sizeof rd->answer &&
		       (size - VIOMMU_PROBE_SIZE(0)) % VIOMMU_RANGE_SIZE == 0 ?
		       size : VIOMMU_PROBE_SIZE(0);
		break;
	default:
		gio_children_done(&rd->g, UDI_STAT_NOT_SUPPORTED);
		return;
	}
	if (size != need) {
		gio_children_done(&rd->g, UDI_STAT_NOT_UNDERSTOOD);
		return;
	}
	udi_memset(rd->arg, 0, sizeof rd->arg);
	if (cb->op & UDI_GIO_DIR_WRITE)
		udi_buf_read(cb->data_buf, 0, size < sizeof rd->arg ? size : sizeof rd->arg,
			     rd->arg);
	switch (cb->op) {
	case VIOMMU_OP_GEOMETRY:
		geometry(rd);
		return;
	case VIOMMU_OP_PROBE:
		reserved(rd, size);
		return;
	case VIOMMU_OP_FAULT:
		rd->fault_asked = TRUE;		/* also without interrupts */
		read_faults(rd);
		return;
	default:
		begin(rd);
		return;
	}
}

/* The client leaves. What it has set up stays: an endpoint that lost its domain
 * could reach all memory. */
void
gio_events_quiet(void *rdata)
{
	gio_events_stopped(rdata);
}

/* ---- bind, in the order of the functions ------------------------------------------------------ */

static void
end_bind(rdata_t *rd, udi_status_t st)
{
	rd->g.open = st == UDI_OK;
	if (st == UDI_OK)
		udi_debug_printf("iommu: %s, %d levels, addresses of %u bits\n",
				 rd->hw->name, rd->levels, (unsigned)rd->width);
	plat_dev_bound(&rd->d, st);
}

static void
hw_ready(rdata_t *rd, udi_status_t st)
{
	if (st == UDI_OK) {
		rd->hw->enable(rd, &rd->op);
		run(rd, &rd->op, end_bind);
	} else
		end_bind(rd, st);
}

static void
hw_started(rdata_t *rd, udi_status_t st)
{
	if (st != UDI_OK) {
		end_bind(rd, st);
		return;
	}
	rd->hw->forget_all(rd);
	submit(rd, hw_ready);
}

/* What the firmware or an earlier system had running is off. */
static void
hw_quiet(rdata_t *rd, udi_status_t st)
{
	if (st != UDI_OK) {
		end_bind(rd, st);
		return;
	}
	rd->hw->init(rd);
	rd->started = TRUE;
	rd->hw->start(rd, &rd->op);
	run(rd, &rd->op, hw_started);
}

static void
got_all(rdata_t *rd, udi_status_t st)
{
	if (st != UDI_OK) {
		udi_debug_printf("iommu: no memory for %u contiguous pages\n",
				 (unsigned)rd->want_pages);
		end_bind(rd, st);
		return;
	}
	have_chunk(rd);
	rd->hw->stop(rd, &rd->op);
	run(rd, &rd->op, hw_quiet);
}

static void
got_table(rdata_t *rd, udi_status_t st)
{
	if (st == UDI_OK)
		get_chunk(rd, got_all);
	else
		got_all(rd, st);
}

static void
got_shared(rdata_t *rd, udi_status_t st)
{
	if (st == UDI_OK && rd->hw->table_pages != 0)
		get_block(rd, &rd->table, rd->hw->table_pages, got_table);
	else
		got_table(rd, st);
}

static void
got_constraints(udi_cb_t *gcb, udi_dma_constraints_t c, udi_status_t st)
{
	rdata_t *rd = gcb->context;

	if (st != UDI_OK) {
		end_bind(rd, st);
		return;
	}
	rd->constraints = c;
	rd->have_constraints = TRUE;
	get_block(rd, &rd->shared, SHARED_SIZE / PAGE, got_shared);
}

static void
probed(rdata_t *rd, udi_status_t st)
{
	static const udi_dma_constraints_attr_spec_t attrs[] = {
		{ UDI_DMA_ADDRESSABLE_BITS, 32 },
		{ UDI_DMA_SCGTH_MAX_ELEMENTS, 1 },
		{ UDI_DMA_SCGTH_FORMAT, UDI_SCGTH_32 | UDI_SCGTH_DRIVER_MAPPED },
		{ UDI_DMA_ELEMENT_ALIGNMENT_BITS, 12 }
	};

	if (st == UDI_OK)
		st = rd->hw->check(rd);
	if (st != UDI_OK) {
		end_bind(rd, st);
		return;
	}
	udi_dma_constraints_attr_set(got_constraints, rd->gcb, rd->d.constraints, attrs,
				     sizeof attrs / sizeof attrs[0], UDI_DMA_CONSTRAINTS_COPY);
}

static void
got_msi_data(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t length)
{
	rdata_t *rd = gcb->context;

	(void)length;
	rd->msi_data = UDI_ATTR32_GET(rd->attr);
	if (type != UDI_ATTR_UBIT32 || rd->d.n_irq == 0)
		rd->have_msi = FALSE;
	rd->hw->probe(&rd->op);
	run(rd, &rd->op, probed);
}

static void
got_msi_address(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t length)
{
	rdata_t *rd = gcb->context;

	(void)length;
	rd->msi_address = UDI_ATTR32_GET(rd->attr);
	rd->have_msi = type == UDI_ATTR_UBIT32;
	udi_instance_attr_get(got_msi_data, gcb, "msi_data", 0, rd->attr, sizeof rd->attr);
}

static void
got_gcb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;

	new_cb->context = rd;
	rd->gcb = new_cb;
	udi_instance_attr_get(got_msi_address, new_cb, "msi_address", 0, rd->attr,
			      sizeof rd->attr);
}

void
plat_dev_ready(plat_dev_t *d)
{
	rdata_t *rd = (rdata_t *)d;

	rd->g.child = rd->child;
	rd->g.n = 1;
	rd->g.only = GIO_CHILDREN_ANY;
	rd->e.cb_idx = CB_EVENT;
	rd->bypass = TRUE;
	udi_cb_alloc(got_gcb, UDI_GCB(d->bus_cb), CB_GCB, UDI_NULL_CHANNEL);
}

static udi_boolean_t
same(const char *a, const char *b)
{
	return udi_strcmp(a, b) == 0;
}

const plat_dev_kind_t *
plat_dev_kind(plat_dev_t *d)
{
	rdata_t *rd = (rdata_t *)d;

	rd->hw = same(d->compatible, "intel,vt-d") ? &vtd_hw :
		same(d->compatible, "amd,iommu") ? &amdvi_hw : NULL;
	if (rd->hw == NULL)
		return NULL;
	rd->kind.regs = step_list;
	rd->kind.n_regs = sizeof step_list / sizeof step_list[0];
	rd->kind.size = rd->hw->reg_size;
	rd->kind.intr = rd->hw->intr;
	rd->kind.n_intr = rd->hw->n_intr;
	rd->kind.mem_size = sizeof (script_t);
	return &rd->kind;
}

/* ---- unbind --------------------------------------------------------------------------------------- */

static void
stopped(rdata_t *rd, udi_status_t st)
{
	udi_mgmt_cb_t *cb = rd->unbind;
	int i;

	if (st != UDI_OK)
		/* It may still read the tables. To lose them is better than to
		 * let devices write where these have led to. */
		udi_debug_printf("iommu: %s does not stop, its memory is lost\n", rd->hw->name);
	else {
		free_block(&rd->shared);
		free_block(&rd->table);
		for (i = 0; i < rd->n_chunks; i++)
			free_block(&rd->chunk[i].mem);
	}
	if (rd->have_constraints)
		udi_dma_constraints_free(rd->constraints);
	rd->have_constraints = FALSE;
	if (rd->gcb != NULL)
		udi_cb_free(rd->gcb);
	rd->gcb = NULL;
	plat_dev_release(&rd->d, cb);
}

/* From pump(), when no job is left. The children are gone, and with them
 * all requests. */
static void
stop(rdata_t *rd)
{
	if (rd->stopping)
		return;
	rd->stopping = TRUE;
	if (rd->started)
		rd->hw->stop(rd, &rd->op);
	run(rd, &rd->op, stopped);
}

/* ---- management ------------------------------------------------------------------------------------- */

static void
usage_ind(udi_usage_cb_t *cb, udi_ubit8_t level)
{
	(void)level;
	udi_usage_res(cb);
}

static void
enumerate_req(udi_enumerate_cb_t *cb, udi_ubit8_t level)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_instance_attr_list_t *a = cb->attr_list;

	switch (level) {
	case UDI_ENUMERATE_START:
	case UDI_ENUMERATE_START_RESCAN:
		rd->enumerated = FALSE;
		break;
	case UDI_ENUMERATE_NEXT:
		break;
	case UDI_ENUMERATE_RELEASE:
		udi_enumerate_ack(cb, UDI_ENUMERATE_RELEASED, 0);
		return;
	default:			/* the child never changes */
		udi_enumerate_ack(cb, UDI_ENUMERATE_FAILED, 0);
		return;
	}
	if (!rd->g.open || rd->enumerated) {
		udi_enumerate_ack(cb, UDI_ENUMERATE_DONE, 0);
		return;
	}
	if (!rd->armed) {
		/* The bind has ended, so the interrupt has a handler now. */
		rd->armed = TRUE;
		read_faults(rd);
	}
	rd->enumerated = TRUE;
	a = gio_children_string(a, "gio_type", "iommu");
	a = gio_children_string(a, "address_locator", "0");
	cb->attr_valid_length = (udi_ubit8_t)(a - cb->attr_list);
	cb->child_ID = 0;
	udi_enumerate_ack(cb, UDI_ENUMERATE_OK, OPS_GIO);
}

static void
devmgmt_req(udi_mgmt_cb_t *cb, udi_ubit8_t op, udi_ubit8_t parent_id)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	(void)parent_id;
	if (op != UDI_DMGMT_UNBIND || rd->unbind != NULL) {
		udi_devmgmt_ack(cb, 0, UDI_OK);
		return;
	}
	rd->g.open = FALSE;
	if (rd->d.mem == NULL) {		/* the bind did not get far */
		plat_dev_release(&rd->d, cb);
		return;
	}
	rd->unbind = cb;
	pump(rd);
}

static void
final_cleanup_req(udi_mgmt_cb_t *cb)
{
	udi_final_cleanup_ack(cb);
}

/* ---- init tables -------------------------------------------------------------------------------------- */

static udi_mgmt_ops_t mgmt_ops = {
	usage_ind, enumerate_req, devmgmt_req, final_cleanup_req
};
static const udi_ubit8_t op_flags[8] = { 0 };
static udi_primary_init_t primary_init = {
	&mgmt_ops, op_flags, 0, 2, sizeof (rdata_t), 0, 0
};
static udi_ops_init_t ops_init_list[] = {
	PLAT_DEV_OPS(op_flags),
	GIO_EVENTS_OPS(OPS_GIO, META_GIO, op_flags),
	{ 0 }
};
static udi_cb_init_t cb_init_list[] = {
	PLAT_DEV_CBS,
	{ CB_EVENT, META_GIO, UDI_GIO_EVENT_CB_NUM, 0, 0, NULL },
	{ 0 }
};
static udi_gcb_init_t gcb_init_list[] = {
	{ CB_GCB, 0 },
	{ 0 }
};

udi_init_t udi_init_info = {
	&primary_init, NULL, ops_init_list, cb_init_list, gcb_init_list, NULL
};
