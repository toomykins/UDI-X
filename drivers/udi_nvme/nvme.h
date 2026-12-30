/*
 * drivers/udi_nvme/nvme.h -- udi_nvme internals shared by the controller
 * core (nvme.c) and the front end that presents namespaces to the OS
 * (today nvme_scsi.c: udi_scsi, one target per namespace).  A later
 * udi_x_blk front end replaces nvme_scsi.c and uses the same interface:
 *
 *   front end -> core   nvme_req_get / nvme_req_put / nvme_req_io,
 *                       nvme_ready, the namespace table rd->ns[]
 *   core -> front end   nvme_fe_req_freed, nvme_fe_ns_quiet,
 *                       nvme_fe_enum_attrs, nvme_fe_ops (child ops)
 *
 * A request (nvme_req_t) is one front-end operation.  The core splits an
 * I/O request into NVMe commands ("chunks") no larger than MDTS and
 * NVME_MAX_XFER_PAGES, moves the data between the request's udi_buf_t
 * and the driver's DMA pages, and calls r->done once with an
 * nvme_status_t.
 *
 * Copyright (c) 2026 the UDI-X port authors.  BSD 2-clause.
 */
#ifndef NVME_H
#define NVME_H

#ifndef UDI_VERSION
#define UDI_VERSION		0x101
#endif
#ifndef UDI_PHYSIO_VERSION
#define UDI_PHYSIO_VERSION	0x101
#endif
#ifndef UDI_PCI_VERSION
#define UDI_PCI_VERSION		0x101
#endif
#ifndef UDI_SCSI_VERSION
#define UDI_SCSI_VERSION	0x101
#endif
#include <udi.h>
#include <udi_physio.h>
#include <udi_pci.h>
#include <udi_scsi.h>

#include "nvme_hw.h"

/* ---- sizes (all build-time overridable) --------------------------------- */

#define NVME_PAGE		4096U	/* CC.MPS = 0, and the DMA page size */
#ifndef NVME_MAX_NS
#define NVME_MAX_NS		8	/* namespaces presented */
#endif
#ifndef NVME_NREQ
#define NVME_NREQ		24	/* front-end requests at once */
#endif
#ifndef NVME_NSLOT
#define NVME_NSLOT		32	/* I/O commands in flight (CIDs) */
#endif
#ifndef NVME_DATA_PAGES
#define NVME_DATA_PAGES		32	/* bounce pages (<= 32: one bitmap) */
#endif
#ifndef NVME_MAX_XFER_PAGES
#define NVME_MAX_XFER_PAGES	16	/* 64 KiB per NVMe command at most */
#endif
#ifndef NVME_IOQ_DEPTH
#define NVME_IOQ_DEPTH		64	/* 64 x 64 B = one 4 KiB SQ page */
#endif
#define NVME_AQ_DEPTH		16	/* admin SQ and CQ entries */
#define NVME_WAITQ		32	/* front-end ops waiting for a req */
#define NVME_RESP_LEN		112	/* local answers and sense data */
#define NVME_PRP_STRIDE		128	/* per-slot PRP list in the PRP page */

#if NVME_DATA_PAGES > 32 || NVME_MAX_XFER_PAGES > NVME_DATA_PAGES || \
    NVME_MAX_XFER_PAGES * 8 > NVME_PRP_STRIDE + 8 || \
    NVME_NSLOT * NVME_PRP_STRIDE > 4096 || NVME_IOQ_DEPTH > 64 || \
    NVME_NREQ > 254 || NVME_NSLOT > 64
#error "udi_nvme: inconsistent sizes"
#endif

/* DMA pages: fixed ones, then the data pages */
#define PG_ASQ			0
#define PG_ACQ			1
#define PG_IOSQ			2
#define PG_IOCQ			3
#define PG_ID			4	/* Identify data, admin scratch */
#define PG_PRP			5	/* PRP lists, NVME_PRP_STRIDE each */
#define PG_DATA			6
#define NVME_NPAGE		(PG_DATA + NVME_DATA_PAGES)

/* ---- status passed to r->done ------------------------------------------- */

/* NVMe status as (SCT << 8) | SC, NVME_ST_OK, or one of these */
typedef udi_ubit16_t nvme_status_t;
#define NVME_ST_OK		0x0000
#define NVME_ST_TIMEOUT		0x1000	/* no answer, even after a reset */
#define NVME_ST_GONE		0x1001	/* the controller went away */
#define NVME_ST_HW		0x1002	/* controller failed (reset failed) */
#define NVME_ST_ABORTED		0x1003	/* unbind */
#define NVME_ST_BADBUF		0x1004	/* the request's buffer is short */
#define NVME_ST_IS_NVME(st)	((st) < 0x1000)

/* ---- namespaces ---------------------------------------------------------- */

typedef struct {
	udi_ubit32_t	nsid;
	udi_ubit32_t	blocks_lo, blocks_hi;	/* NSZE */
	udi_ubit8_t	lba_shift;		/* 9..12 */
	udi_ubit8_t	dlfeat;
	udi_boolean_t	bound;			/* a child is bound */
	udi_ubit8_t	nguid[16];
	udi_ubit8_t	eui64[8];
	udi_ubit16_t	max_sense;		/* from the PD's bind */
	udi_ubit16_t	active;			/* requests held */
	udi_scsi_bind_cb_t *unbind_cb;		/* waits for active == 0 */
} nvme_ns_t;

/* ---- requests ------------------------------------------------------------- */

struct nvme_rdata;
struct nvme_req;

typedef void nvme_req_done_t(struct nvme_rdata *rd, struct nvme_req *r,
			     nvme_status_t st);
/* fill a data-out page for a non-read/write command (DSM ranges) */
typedef void nvme_req_fill_t(struct nvme_rdata *rd, struct nvme_req *r,
			     udi_ubit8_t *va);

/* request states */
#define R_FREE		0
#define R_FE		1	/* the front end's (local answer, sense) */
#define R_WAIT		2	/* on the resource queue */
#define R_HW		3	/* a chunk is on the controller */
#define R_COPY		4	/* read data being copied out */
#define R_RESUB		5	/* chunk dropped by a reset: resubmit */

/* data direction */
#define NVME_DIR_NONE	0
#define NVME_DIR_IN	1
#define NVME_DIR_OUT	2

typedef struct nvme_req {
	udi_ubit8_t	state;
	udi_ubit8_t	ns;		/* namespace index */
	udi_ubit8_t	opc;		/* NVMe I/O opcode */
	udi_ubit8_t	dir;
	udi_ubit8_t	retries;	/* resubmissions after a reset */
	udi_boolean_t	timed_out;	/* this chunk's deadline passed */
	udi_boolean_t	abort_sent;
	udi_ubit8_t	next;		/* resource queue link, 0xFF end */
	udi_ubit8_t	slot;		/* 0xFF: none */
	udi_ubit8_t	npg;		/* data pages held */
	udi_ubit8_t	copy_i;		/* copy-out: next page */
	udi_ubit8_t	pg[NVME_MAX_XFER_PAGES];
	udi_ubit16_t	cid;
	udi_ubit32_t	slba_lo, slba_hi;	/* this/next chunk */
	udi_ubit32_t	nlb_left;	/* blocks not yet done */
	udi_ubit32_t	c_nlb;		/* this chunk's blocks */
	udi_ubit32_t	c_bytes;	/* this chunk's data bytes */
	udi_ubit32_t	cdw10, cdw11;	/* non-read/write commands */
	udi_ubit32_t	rw_flags;	/* CDW12 bits 31:16 (FUA) */
	udi_ubit32_t	out_bytes;	/* fill(): data-out bytes */
	udi_ubit32_t	buf_off;	/* where this chunk's data goes */
	udi_ubit32_t	deadline;	/* in ticks */
	udi_ubit32_t	timeout_ms;
	udi_ubit32_t	dw0;		/* completion DW0 */
	udi_scsi_io_cb_t *io;		/* the front end's operation */
	nvme_req_done_t	*done;
	nvme_req_fill_t	*fill;
	udi_ubit32_t	fe_len;		/* front end: bytes it answers */
} nvme_req_t;

/* ---- the control-register script engine (from udi_ehci/udi_atl1e) ------- */

struct nvme_rdata;
typedef void nvme_eng_done_t(struct nvme_rdata *rd, udi_status_t st);

typedef struct {
	udi_cb_t	*gcb;
	udi_ubit32_t	*mem;		/* script */
	udi_ubit16_t	n;
	udi_boolean_t	busy;
	udi_boolean_t	timed_out;
	udi_pio_handle_t pio;
	udi_ubit32_t	poll_ms;
	nvme_eng_done_t	*done;
} nvme_eng_t;

typedef struct {
	udi_ubit8_t	*va;
	udi_ubit32_t	bus_lo, bus_hi;
	udi_dma_handle_t dmah;
} nvme_page_t;

/* admin completion callback */
typedef void nvme_adm_done_t(struct nvme_rdata *rd, nvme_status_t st,
			     udi_ubit32_t dw0);

/* controller states */
#define C_DOWN		0	/* bind in progress */
#define C_INIT		1	/* (re-)initialising */
#define C_LIVE		2	/* I/O queue up */
#define C_RESET		3	/* recovery reset in progress */
#define C_STOP		4	/* unbind: shutting down */
#define C_DEAD		5	/* failed or gone: every request fails */

/* ---- region data (must stay under UDI_MIN_ALLOC_LIMIT) ----------------- */

typedef struct nvme_rdata {
	udi_init_context_t init_context;

	/* bind / unbind */
	udi_cb_t	*active_cb;	/* parent channel event (BOUND) */
	udi_cb_t	*bind_gcb;	/* the bus bind cb */
	udi_mgmt_cb_t	*unbind_mgmt;	/* UNBIND in progress */
	udi_boolean_t	bus_bound, bind_done;
	udi_ubit8_t	init_i;
	udi_ubit8_t	step;		/* bring-up / reset / stop step */
	udi_pio_handle_t vm;		/* BAR0 register scripts */
	udi_pio_handle_t cfg;		/* PCI configuration space */
	udi_pio_handle_t isr;		/* BAR0 interrupt preprocessing */
	udi_pio_handle_t dbh;		/* BAR0 doorbell writer */
	udi_dma_constraints_t constraints;
	udi_boolean_t	have_constraints, have_path;
	udi_buf_path_t	buf_path;
	udi_channel_t	intr_channel;
	udi_boolean_t	intr_attached;
	udi_ubit8_t	n_intr_cb;
	nvme_eng_t	eng;
	udi_cb_t	*tick_gcb;
	udi_boolean_t	tick_on;
	udi_cb_t	*db_gcb;
	udi_ubit32_t	*db_mem;
	udi_boolean_t	db_busy, db_again;
	udi_boolean_t	free_wait;	/* teardown waits for db_busy */
	udi_cb_t	*attr_gcb;
	udi_ubit32_t	attr_val;

	/* controller */
	udi_ubit8_t	cstate;
	udi_boolean_t	gone;		/* all-ones registers */
	udi_ubit32_t	pci_id;		/* device << 16 | vendor */
	udi_ubit32_t	pci_class;
	udi_ubit32_t	cap_lo, cap_hi, vs, cc, csts;
	udi_ubit8_t	dstrd;
	udi_ubit32_t	to_ms;		/* CAP.TO */
	udi_ubit16_t	ioq_depth;
	udi_ubit8_t	max_pages;	/* per command: MDTS and ours */
	udi_ubit8_t	vwc;		/* volatile write cache present */
	udi_ubit16_t	oncs;
	udi_ubit32_t	nn, rtd3e;
	udi_ubit16_t	vid;
	char		sn[21], mn[41], fr[9];
	udi_boolean_t	writable;
	udi_boolean_t	is_qemu;

	/* namespaces */
	nvme_ns_t	*ns;		/* [NVME_MAX_NS] */
	udi_ubit8_t	nns;
	udi_ubit8_t	id_i;		/* bring-up: next namespace */
	udi_ubit32_t	nsids[NVME_MAX_NS];

	/* queues (shadows of what the controller has been told) */
	udi_ubit16_t	asq_tail, acq_head, iosq_tail, iocq_head;
	udi_ubit8_t	acq_phase, iocq_phase;
	udi_boolean_t	db_asq, db_acq, db_iosq, db_iocq, db_unmask;
	udi_boolean_t	ioq_up;

	/* the one admin command in flight */
	udi_boolean_t	adm_busy;
	udi_ubit16_t	adm_cid;
	udi_ubit32_t	adm_deadline;
	nvme_adm_done_t	*adm_done;
	udi_ubit8_t	abort_req;	/* req waiting to send its Abort,
					   0xFF none */

	/* I/O */
	nvme_page_t	*pg;		/* [NVME_NPAGE] */
	nvme_req_t	*req;		/* [NVME_NREQ] */
	udi_ubit8_t	*resp;		/* [NVME_NREQ][NVME_RESP_LEN] */
	udi_ubit32_t	pgfree;		/* data page bitmap, 1 = free */
	udi_ubit8_t	slot_req[NVME_NSLOT];	/* 0xFF free */
	udi_ubit8_t	slot_gen[NVME_NSLOT];
	udi_ubit8_t	nslot;		/* slots in use */
	udi_ubit8_t	rq_head, rq_tail;	/* resource queue */
	udi_boolean_t	kicking;	/* rq_kick running */
	udi_ubit32_t	ticks;
	udi_ubit8_t	resets;		/* in a row, without success */

	/* statistics */
	udi_ubit32_t	n_cmds, n_intr, n_timeouts, n_aborts, n_resets;
	udi_ubit32_t	n_errors;

	/* front end */
	udi_scsi_io_cb_t *waitq[NVME_WAITQ];
	udi_ubit8_t	wq_head, wq_n;
	udi_enumerate_cb_t *enum_new;
	udi_ubit8_t	enum_pos;
	udi_ubit16_t	n_refused;
} nvme_rdata_t;

/* child channel context (starts like udi_child_chan_context_t) */
typedef struct {
	nvme_rdata_t	*rd;
	udi_ubit32_t	child_ID;	/* namespace index */
} nvme_chan_t;

/* ---- core services (nvme.c) ---------------------------------------------- */

/* 1 if the controller takes I/O now (not resetting, not dead) */
int nvme_ready(nvme_rdata_t *rd);
/* a request for io on namespace ns, or NULL (none free: wait for
   nvme_fe_req_freed).  The request starts in state R_FE. */
nvme_req_t *nvme_req_get(nvme_rdata_t *rd, udi_scsi_io_cb_t *io, int ns);
void nvme_req_put(nvme_rdata_t *rd, nvme_req_t *r);
/* the request's local answer / sense buffer (NVME_RESP_LEN bytes) */
udi_ubit8_t *nvme_req_resp(nvme_rdata_t *rd, nvme_req_t *r);
/*
 * Run an NVMe I/O command for r (opc, slba, nlb_left, buf_off, rw_flags,
 * or cdw10/cdw11/fill/out_bytes, timeout_ms, done set by the caller).
 * Data moves between r->io->data_buf (from r->buf_off) and the
 * controller.  r->done(rd, r, st) is called exactly once.
 */
void nvme_req_io(nvme_rdata_t *rd, nvme_req_t *r);

/* ---- front-end hooks (nvme_scsi.c) --------------------------------------- */

extern udi_scsi_hd_ops_t nvme_fe_ops;
#define NVME_FE_META_OPS_NUM	UDI_SCSI_HD_OPS_NUM
#define NVME_FE_CHAN_CONTEXT	sizeof (nvme_chan_t)
#define NVME_FE_N_ATTR		10	/* enumeration attributes */
void nvme_fe_req_freed(nvme_rdata_t *rd);
void nvme_fe_ns_quiet(nvme_rdata_t *rd, int ns);
void nvme_fe_enum_attrs(nvme_rdata_t *rd, int ns, udi_enumerate_cb_t *cb);
/* unbind: every operation the front end holds fails (NOT_PRESENT) */
void nvme_fe_flush_waiting(nvme_rdata_t *rd);

/* helpers shared by both files */
void nvme_put32(udi_ubit8_t *p, udi_ubit32_t v);
udi_ubit32_t nvme_get32(const udi_ubit8_t *p);

#ifdef NVME_DEBUG
#define DPRINTF(x)	udi_debug_printf x
#else
#define DPRINTF(x)
#endif

#endif /* NVME_H */
