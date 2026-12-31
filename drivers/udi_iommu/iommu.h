/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * What the parts of drivers/udi_iommu share: iommu.c has the requests, the
 * domains and the order of things, tables.c the page tables in memory, vtd.c
 * and amdvi.c the two kinds of hardware.
 *
 * Both kinds have the same outline. A table in memory gives each endpoint a
 * domain and its page tables, of 512 entries at each of 3 or 4 levels. A ring
 * in memory takes commands that empty the hardware's caches. Its last command
 * writes a number to memory and raises an interrupt.
 */
#ifndef IOMMU_H
#define IOMMU_H

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_GIO_VERSION		0x101
#include <udi.h>
#include <udi_physio.h>
#include "../common/platform/plat_dev.h"
#include "../common/gio/gio_events.h"
#include "../udi_vioiommu/viommu_gio.h"

#define PAGE		4096U
#define LOW(address)	((address) & 0xFFFU)

typedef struct {
	udi_ubit32_t	hi, lo;
} u64_t;

/* ---- register accesses ------------------------------------------------------- */

/* A short program for the registers, run by the PIO list in iommu.c. */
typedef struct {
	udi_ubit32_t	op;
	udi_ubit32_t	reg;
	udi_ubit32_t	value;	/* read or to write. POLL: the bits to look at */
	udi_ubit32_t	want;	/* POLL: until they are this */
} step_t;
#define STEP_END	0
#define STEP_READ	1
#define STEP_WRITE	2
#define STEP_POLL	3
#define MAX_STEPS	24

typedef struct rdata rdata_t;
typedef void then_t(rdata_t *rd, udi_status_t st);

/* There are two of these, as faults are read while a request waits. */
typedef struct {
	step_t		step[MAX_STEPS + 1];
	udi_ubit8_t	n;
	udi_boolean_t	pending;
	then_t		*then;
} job_t;

/* Each returns the index of the step. */
int step_read(job_t *j, udi_ubit32_t reg);
int step_write(job_t *j, udi_ubit32_t reg, udi_ubit32_t value);
int step_poll(job_t *j, udi_ubit32_t reg, udi_ubit32_t bits, udi_ubit32_t want);

/* ---- memory -------------------------------------------------------------------- */

typedef struct {
	void		*va;	/* NULL: none */
	udi_ubit32_t	bus;
	udi_dma_handle_t dmah;
} block_t;

/* Tables come from chunks of 32 pages. More are allocated when they run out. */
#define MAX_CHUNKS	16
#define CHUNK_PAGES	32

typedef struct {
	block_t		mem;
	udi_ubit32_t	free;	/* a bit for each page */
	udi_ubit32_t	stale;	/* free once the hardware has forgotten them */
} chunk_t;

/* The pages of the block "shared" */
#define RING_AT		0U	/* commands */
#define LOG_AT		4096U	/* AMD: events */
#define DONE_AT		8192U	/* the number that the last command writes */
#define SHARED_SIZE	12288U
#define RING_SLOTS	256	/* of 16 bytes, as the log */

/* ---- domains --------------------------------------------------------------------- */

typedef struct {
	udi_boolean_t	used;
	udi_boolean_t	bypass;
	udi_ubit32_t	id;	/* the client's */
	udi_ubit32_t	root;	/* bus address of the top table */
	udi_ubit32_t	refs;	/* endpoints */
} domain_t;

/* The hardware's numbers. Some hardware has only 16. 0 stands for endpoints
 * that are stopped, or on AMD without a domain. VT-d units in caching mode
 * remember under this number that an entry was not present (section 6.1). */
#define DID_NONE	0
#define DID_BYPASS	1
#define DID_FIRST	2
#define MAX_DOMAINS	14
#define DID(rd, dom)	((udi_ubit32_t)((dom) - (rd)->domain) + DID_FIRST)

/* ---- the hardware ------------------------------------------------------------------ */

/* The preprocessing of the interrupt returns these. */
#define INTR_OVERFLOW	0x1	/* AMD: the log has stopped */
#define INTR_FAULT	0x2
#define INTR_DONE	0x4

typedef struct {
	const char	*name;
	udi_ubit32_t	reg_size;
	udi_pio_trans_t	*intr;		/* preprocessing */
	udi_ubit16_t	n_intr;
	udi_ubit16_t	table_pages;	/* a contiguous table for endpoints, or 0 */

	/* Bind. check() looks at what the steps of probe() have read, and sets
	 * the part of rdata_t that says so. */
	void		(*probe)(job_t *j);
	udi_status_t	(*check)(rdata_t *rd);
	void		(*init)(rdata_t *rd);		/* the tables */
	void		(*start)(rdata_t *rd, job_t *j); /* take commands */
	void		(*enable)(rdata_t *rd, job_t *j); /* and translate */
	void		(*stop)(rdata_t *rd, job_t *j);

	/* Commands, for the ring */
	void		(*forget_all)(rdata_t *rd);
	void		(*forget_endpoint)(rdata_t *rd, udi_ubit32_t ep, udi_ubit32_t did);
	void		(*forget_domain)(rdata_t *rd, udi_ubit32_t did);
	void		(*write_done)(rdata_t *rd);
	void		(*doorbell)(rdata_t *rd, job_t *j);

	/* The table of endpoints */
	udi_boolean_t	(*own_entry)(rdata_t *rd, udi_ubit32_t ep); /* FALSE: no memory */
	udi_ubit32_t	(*get_did)(rdata_t *rd, udi_ubit32_t ep);
	void		(*block)(rdata_t *rd, udi_ubit32_t ep);
	void		(*attach)(rdata_t *rd, udi_ubit32_t ep, const domain_t *dom);
	/* Back to those without a domain, which pass or stop as rd->bypass says */
	void		(*release)(rdata_t *rd, udi_ubit32_t ep);
	void		(*unattached)(rdata_t *rd);	/* rd->bypass has changed */

	/* Entries of page tables, as two halves. level is that of the table
	 * that they are in, 1 for the last. */
	void		(*leaf)(udi_ubit32_t e[2], u64_t phys, udi_ubit32_t flags, int level);
	void		(*link)(udi_ubit32_t e[2], udi_ubit32_t bus, int level);
	udi_boolean_t	(*is_leaf)(udi_ubit32_t lo, int level);

	/* Faults. next_faults() takes in what the steps have read and adds
	 * more, until there is nothing left. */
	void		(*first_faults)(rdata_t *rd, job_t *j);
	void		(*next_faults)(rdata_t *rd, job_t *j);
} hw_t;

extern const hw_t vtd_hw, amdvi_hw;

/* ---- the driver's data ---------------------------------------------------------------- */

struct rdata {
	plat_dev_t	d;		/* first: plat_dev.h */
	gio_children_t	g;
	gio_events_t	e;
	gio_child_t	child[1];
	udi_boolean_t	enumerated;

	const hw_t	*hw;
	plat_dev_kind_t	kind;
	udi_cb_t	*gcb;		/* for allocations and the timer */
	udi_dma_constraints_t constraints;
	udi_boolean_t	have_constraints;
	udi_ubit32_t	msi_address, msi_data;	/* VT-d */
	udi_boolean_t	have_msi;
	udi_ubit8_t	attr[4];

	/* registers */
	job_t		op, faults;
	job_t		*running, *last;
	udi_ubit16_t	polls;		/* ms that a POLL step waits */

	/* set by check() */
	int		levels;
	udi_ubit32_t	width;		/* bits of an address to translate */
	int		leaf_level;	/* the largest page: 1 4 KiB, 2 2 MiB, 3 1 GiB */
	udi_ubit32_t	keep;		/* bits of the control register, of the firmware */
	udi_ubit32_t	control;	/* what is in it now */
	udi_ubit32_t	top_width;	/* VT-d: for entries that bypass */
	udi_ubit32_t	fault_reg, fault_regs;	/* VT-d */

	/* memory */
	block_t		shared, table;
	chunk_t		chunk[MAX_CHUNKS];
	udi_ubit8_t	n_chunks;
	/* VT-d: the root table, and the context table that buses share */
	udi_ubit32_t	*root, *others;
	udi_ubit32_t	root_bus, others_bus;
	block_t		*want;		/* what is being allocated */
	udi_ubit16_t	want_pages;
	then_t		*got;

	/* commands */
	udi_ubit16_t	tail;
	udi_ubit32_t	number;		/* the last command writes it */
	udi_boolean_t	waiting, ticking;
	udi_ubit16_t	waited;		/* ms */
	then_t		*after;

	/* state */
	udi_boolean_t	started;	/* the hardware knows the memory */
	udi_boolean_t	armed;		/* interrupts have a handler */
	udi_boolean_t	failed;
	udi_boolean_t	queue_error;	/* VT-d: it has stopped at a command */
	udi_boolean_t	bypass;
	domain_t	domain[MAX_DOMAINS];
	udi_mgmt_cb_t	*unbind;
	udi_boolean_t	stopping;

	/* the request */
	udi_ubit8_t	arg[VIOMMU_MAP_SIZE];
	udi_ubit8_t	answer[VIOMMU_PROBE_SIZE(VIOMMU_MAX_RANGES)];
	udi_ubit32_t	ep;
	domain_t	*dom, *old;

	/* faults, as VIOMMU_OP_FAULT returns them */
	udi_ubit8_t	fault[VIOMMU_FAULTS][VIOMMU_FAULT_SIZE];
	udi_ubit8_t	fault_head, fault_n;
	udi_boolean_t	fault_asked;	/* the request waits for the job */
	udi_boolean_t	reading;	/* from read_faults() to the end of its jobs */
	udi_boolean_t	fault_again;	/* somebody wants another look after it */
	udi_boolean_t	overflow;
	udi_ubit16_t	log_head;	/* AMD */
	udi_boolean_t	log_stopped;	/* AMD: before its tail was read */
	udi_ubit16_t	fault_at, fault_left;	/* VT-d */
	udi_boolean_t	old_faults;	/* VT-d: those from before the bind */
	int		fault_step;	/* of the job, or -1 */
};

/* ---- iommu.c ------------------------------------------------------------------------------ */

udi_ubit32_t to_le32(udi_ubit32_t v);	/* and back */
#define from_le32(v)	to_le32(v)

/* Put a command into the ring. */
void command(rdata_t *rd, udi_ubit32_t w0, udi_ubit32_t w1, udi_ubit32_t w2,
	     udi_ubit32_t w3);
void keep_fault(rdata_t *rd, udi_ubit32_t reason, udi_ubit32_t flags,
		udi_ubit32_t ep, u64_t address);
void lost_fault(rdata_t *rd);
/* The hardware has reported that it cannot go on. */
void broken(rdata_t *rd, const char *what, udi_ubit32_t value);

/* ---- tables.c ----------------------------------------------------------------------------- */

udi_boolean_t below(u64_t a, u64_t b);
u64_t plus(u64_t a, u64_t b);
u64_t minus(u64_t a, u64_t b);
u64_t size_mask(int level);		/* the size of a page - 1 */

/* A zeroed page: its bus address, or 0. */
udi_ubit32_t page_alloc(rdata_t *rd);
void page_stale(rdata_t *rd, udi_ubit32_t bus);
udi_ubit32_t *page_va(rdata_t *rd, udi_ubit32_t bus);
udi_dma_handle_t page_handle(rdata_t *rd, udi_ubit32_t bus);
void pages_forgotten(rdata_t *rd);	/* stale ones become free */

/* Write a table entry of 64 bits that the hardware may read at any time. */
void entry_set(udi_ubit32_t *e, udi_ubit32_t lo, udi_ubit32_t hi, udi_dma_handle_t dmah);
void entry_clear(udi_ubit32_t *e);

/* The ranges include their last byte. */
udi_boolean_t range_used(rdata_t *rd, const domain_t *dom, u64_t start, u64_t end);
/* Whether one of its ends is inside a page. */
udi_boolean_t range_splits(rdata_t *rd, const domain_t *dom, u64_t start, u64_t end);
/* FALSE: no memory, and nothing is mapped. Pages may have become stale. */
udi_boolean_t range_map(rdata_t *rd, const domain_t *dom, u64_t start, u64_t end,
			u64_t phys, udi_ubit32_t flags);
void range_unmap(rdata_t *rd, const domain_t *dom, u64_t start, u64_t end);
void tables_drop(rdata_t *rd, const domain_t *dom);

#endif
