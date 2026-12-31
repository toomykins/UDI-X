/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_megasas/megasas.c -- UDI driver for LSI MegaRAID SAS
 * controllers that speak the MFI firmware interface: SAS1078 (first
 * generation) and SAS2108 (second).  A udi_scsi host adapter (HD).
 * Strict ISO C90, one region.
 *
 * Bring-up.  Mask interrupts, then walk the firmware to READY by its
 * state register (scratch pad 0).  An INIT frame hands over the reply
 * queue and makes the firmware OPERATIONAL.  Direct commands (DCMD) then
 * list the logical disks (LD), the physical devices (PD) that the firmware
 * exposes to the host, and all PDs.  The children are
 *   - every LD that is not offline and answers INQUIRY as a disk,
 *   - every exposed PD ("JBOD", system drives),
 *   - every other PD that is not a disk (CD, tape, enclosure).
 * A PD disk that is part of an array is never presented: a write to it
 * would damage the array.
 *
 * Commands.  A slot is one message frame with room for its scatter list
 * and sense data, and stays with one udi_scsi request.  Plain READs and
 * WRITEs to an LD become LD READ and LD WRITE frames; everything else goes
 * to the target as a CDB in a pass-through frame.  Data passes through the
 * driver's own DMA pages.  A command is never split: one with more data
 * than the pages, the firmware's scatter list or its transfer limit allow
 * is refused with UDI_STAT_NOT_SUPPORTED.  MFI does not report residual
 * counts, so data-in pages are cleared first and the full length is
 * returned, as with other hosts of this firmware.
 *
 * Completion.  The firmware writes the frame's 32-bit context to the reply
 * queue.  It holds the slot number and a generation, so a late or invalid
 * reply is recognised.  The interrupt preprocessing clears the doorbell,
 * the region drains the queue.  The driver's 10 ms tick drains it too.
 *
 * Recovery.  A command past its deadline is aborted (MFI ABORT) and
 * answered with UDI_STAT_TIMEOUT.  If the abort does not end it, or the
 * firmware leaves the OPERATIONAL state, the controller is taken through
 * the bring-up again; commands to disks are then sent again.  A FAULT
 * needs a chip reset, which only the SAS2108 offers to the host.  On the
 * SAS1078, or after MS_MAX_RESETS vain attempts, every request fails.
 *
 * Unbind.  A child's unbind aborts its commands (UDI_STAT_TERMINATED).
 * The controller then flushes its caches and shuts down.
 */

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_PCI_VERSION		0x101
#define UDI_SCSI_VERSION	0x101
#include <udi.h>
#include <udi_physio.h>
#include <udi_pci.h>
#include <udi_scsi.h>

#include "mfi_hw.h"

/* ---- indices (udiprops.txt) ------------------------------------------- */

#define MS_META_BUS		1
#define MS_META_SCSI		2

#define MS_OPS_BUS		1
#define MS_OPS_SCSI		2
#define MS_OPS_IRQ		3

#define MS_CB_BUS_BIND		1
#define MS_CB_INTR_ATTACH	2
#define MS_CB_INTR_EVENT	3
#define MS_CB_INTR_DETACH	4
#define MS_CB_GCB		5

#define MS_N_ATTR		10

#define PCI_ID_SAS1078		0x0060
#define PCI_ID_SAS2108		0x0079

/* ---- sizes and times ----------------------------------------------------- */

#define MS_PAGE			4096U
#define MS_NSLOT		32	/* requests on the controller */
#define MS_CTL			MS_NSLOT	/* the driver's own frame */
#define MS_MAX_PAGES		32	/* data per command: 128 KiB */
#define MS_NDATA		64	/* data pages, shared */
#define MS_NUNIT		32	/* children */
#define MS_NWAIT		64	/* requests waiting for a slot */
#define MS_NEVENT		4	/* interrupt event cbs */
#define MS_NREG			48	/* register accesses per batch */

/* a frame slot in its page */
#define SLOT_STRIDE		512
#define SLOT_SENSE		384	/* past header and MS_MAX_PAGES SGEs */
#define SLOT_SENSE_LEN		96
#define SLOT_DUMMY		480	/* see sgl_put() */
#define SLOTS_PER_PAGE		(MS_PAGE / SLOT_STRIDE)
#define MS_NFRAME		(MS_NSLOT / SLOTS_PER_PAGE + 1)

/* DMA blocks */
#define DB_COMM			0	/* queue indices, INIT information */
#define DB_INFO			1	/* answers to the driver's commands */
#define DB_FRAME		2
#define DB_DATA			(DB_FRAME + MS_NFRAME)
#define DB_REPLY		(DB_DATA + MS_NDATA)	/* at bring-up */
#define MS_NDMA			((int)DB_REPLY + 1)
#define MS_MAX_DMA		8192U	/* the largest: DB_INFO, DB_REPLY */
#define MS_MAX_REPLY		(MS_MAX_DMA / 4)

/* DB_COMM: the firmware writes one index, the driver the other */
#define COMM_PRODUCER		0
#define COMM_CONSUMER		64
#define COMM_QINFO		128

#define MS_TICK_MS		10
#define MS_STATE_MS		180000UL	/* per firmware state */
#define MS_INIT_MS		60000UL
#define MS_CTL_MS		30000UL
#define MS_FLUSH_MS		180000UL	/* cache flush and shutdown */
#define MS_HALT_MS		10000UL
#define MS_IO_MS		30000UL	/* when the request says 0 */
#define MS_ABORT_MS		10000UL	/* from ABORT to completion */
#define MS_HEALTH_MS		1000UL
#define MS_UNLOCK_MS		1000UL	/* SAS2108 reset: after the keys */
#define MS_RESET_MS		10000UL	/*  and before the first look */
#define MS_RESET_MAX_MS		110000UL
#define MS_RESET_POLL_MS	100UL
#define MS_MAX_RESETS		3	/* in a row, without a good command */
#define MS_MAX_RETRIES		2	/* of a command dropped by resets */
#define MS_CAP_TRIES		5	/* READ CAPACITY at bring-up */

/* ---- SCSI (SPC-4, SBC-3) ---------------------------------------------- */

#define SCSI_CHECK		0x02
#define SCSI_RESERVED		0x18
#define KEY_ILLEGAL		0x05
#define KEY_PROTECT		0x07
#define ASC_LBA			0x21
#define ASC_FIELD		0x24
#define ASC_WP			0x27
#define FIXED_SENSE		18
#define INQ_LEN			36

/* ---- data ------------------------------------------------------------------ */

typedef struct {
	udi_ubit8_t	*va;
	udi_ubit32_t	bus;
	udi_dma_handle_t dmah;
} ms_dma_t;

/* slot states */
#define SL_FREE		0
#define SL_FE		1	/* being answered */
#define SL_HW		2	/* the firmware has the frame */
#define SL_COPY		3	/* data-in on its way to the request's buffer */
#define SL_RESUB	4	/* was SL_HW when a reset began */

typedef struct {
	udi_scsi_io_cb_t *io;
	udi_ubit8_t	state;
	udi_ubit8_t	unit;
	udi_ubit8_t	extra;		/* 64-byte frames after the first */
	udi_ubit8_t	npg, copied;
	udi_ubit8_t	retries;
	udi_boolean_t	data_in;
	udi_boolean_t	want_abort, abort_sent;
	udi_status_t	abort_status;	/* the answer if the abort works */
	udi_ubit8_t	scsi_status;
	udi_ubit8_t	pg[MS_MAX_PAGES];
	udi_ubit32_t	context;
	udi_ubit32_t	len;
	udi_ubit32_t	deadline;	/* in ticks */
} ms_slot_t;

typedef struct {
	udi_boolean_t	pd;		/* physical device, else logical disk */
	udi_ubit8_t	target, lun;
	udi_ubit8_t	type;		/* peripheral device type */
	udi_ubit32_t	bsize;		/* disks: block size, 0 unknown */
	udi_boolean_t	bound;
	udi_ubit16_t	max_sense;
	udi_ubit16_t	active;		/* slots in use */
	udi_scsi_bind_cb_t *unbind_cb;	/* waits for active == 0 */
	udi_scsi_ctl_cb_t *ctl_cb;	/* and this */
	udi_ubit8_t	inq[INQ_LEN];
} ms_unit_t;

/* controller states */
#define C_DOWN		0	/* binding or unbinding, nothing to stop */
#define C_INIT		1
#define C_LIVE		2
#define C_RESET		3
#define C_STOP		4
#define C_DEAD		5

/* what the tick and the register reads drive */
#define S_IDLE		0
#define S_STATE		1	/* waiting for READY */
#define S_FWINIT	2	/* INIT frame */
#define S_UNLOCK	3	/* SAS2108 reset: MFI_DIAG write enable */
#define S_CHIP		4	/*  and the end of the reset */
#define S_HALT		5	/* to READY, after a failure */
#define S_MASKED	6	/* unbind: interrupts off */
#define S_DETACH	7
#define S_UNBIND	8

struct ms_rdata;
typedef void ms_ctl_done_t(struct ms_rdata *rd, udi_ubit8_t status);

typedef struct {
	udi_ubit32_t	*mem;		/* {op, offset, value}, op 0 ends */
	udi_ubit8_t	n;
	udi_ubit8_t	epoch;		/* rd->epoch of its last entry */
} ms_batch_t;

typedef struct ms_rdata {
	udi_init_context_t init_context;

	/* bind and unbind */
	udi_cb_t	*active_cb;	/* the BOUND event */
	udi_cb_t	*bus_cb;	/* the bus bind cb */
	udi_cb_t	*reg_gcb, *tick_gcb;
	udi_mgmt_cb_t	*unbind_mgmt;
	udi_boolean_t	bus_bound, bind_done, tick_on, intr_attached;
	udi_boolean_t	teardown_wait;	/* for the register batch */
	udi_ubit8_t	init_i;
	udi_ubit8_t	attr[4];
	udi_pio_handle_t regs, isr;
	udi_dma_constraints_t constraints;
	udi_boolean_t	have_constraints, have_path;
	udi_buf_path_t	buf_path;
	udi_channel_t	intr_channel;
	udi_enumerate_cb_t *enum_new;
	udi_ubit8_t	enum_i;

	/* register access: one batch runs, the other collects */
	ms_batch_t	batch[2];
	udi_ubit8_t	next;		/* the collecting one */
	udi_boolean_t	reg_busy, reading;
	udi_ubit8_t	epoch;		/* reads from before a reset are void */

	/* controller */
	udi_boolean_t	gen2, is_qemu, writable, attr_writes;
	udi_boolean_t	gone;		/* registers read all ones */
	udi_ubit8_t	cstate, step;
	udi_ubit32_t	fw_state;	/* last seen, MFI_ST_MASK */
	udi_ubit32_t	deadline, next_poll;
	udi_boolean_t	chip_tried;	/* reset since the last INIT */
	udi_ubit8_t	resets;
	udi_ubit32_t	ticks;

	/* limits */
	udi_ubit8_t	nslot;
	udi_ubit8_t	max_pages;
	udi_ubit32_t	max_bytes;
	udi_ubit32_t	info_bytes;	/* controller information's, or 0 */
	char		serial[17];

	/* reply queue */
	udi_ubit16_t	nreply, reply_alloc;
	udi_ubit16_t	consumer;
	udi_boolean_t	queue_up;

	/* the driver's own command */
	udi_boolean_t	ctl_busy;
	udi_ubit16_t	ctl_gen;
	udi_ubit32_t	ctl_context, ctl_deadline;
	ms_ctl_done_t	*ctl_done;

	/* requests */
	ms_slot_t	*slot;		/* [MS_NSLOT] */
	udi_ubit16_t	slot_gen;
	udi_boolean_t	kicking;
	udi_scsi_io_cb_t *wait[MS_NWAIT];
	udi_ubit8_t	wait_head, wait_n;

	ms_unit_t	*unit;		/* [MS_NUNIT] */
	udi_ubit8_t	nunit;
	udi_ubit8_t	probe_i, probe_tries;

	ms_dma_t	*dma;		/* [MS_NDMA] */
	udi_ubit32_t	pgfree[(MS_NDATA + 31) / 32];
	udi_ubit8_t	npgfree;

	udi_ubit32_t	n_cmd, n_intr, n_error, n_timeout, n_reset;
	udi_ubit8_t	n_stray;	/* reported */
} ms_rdata_t;

typedef struct {
	ms_rdata_t	*rd;		/* udi_child_chan_context_t */
	udi_ubit32_t	child_ID;	/* unit */
} ms_chan_t;

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))

static void bringup(ms_rdata_t *rd);
static void bringup_fail(ms_rdata_t *rd, const char *why);
static void chip_reset(ms_rdata_t *rd);
static void ctrl_reset(ms_rdata_t *rd, const char *why, udi_boolean_t chip);
static void ctrl_dead(ms_rdata_t *rd, const char *why);
static void reset_done(ms_rdata_t *rd);
static void discover(ms_rdata_t *rd);
static void abort_pump(ms_rdata_t *rd);
static void stop_check(ms_rdata_t *rd);
static void teardown(ms_rdata_t *rd);
static void teardown_finish(ms_rdata_t *rd);
static void kick(ms_rdata_t *rd);
static void slot_free(ms_rdata_t *rd, ms_slot_t *s);

/* ---- small helpers ------------------------------------------------------- */

static void
put16(udi_ubit8_t *p, udi_ubit32_t v)
{
	p[0] = (udi_ubit8_t)v;
	p[1] = (udi_ubit8_t)(v >> 8);
}

static void
put32(udi_ubit8_t *p, udi_ubit32_t v)
{
	put16(p, v);
	put16(p + 2, v >> 16);
}

/* the firmware may be writing these: read memory, once per byte */
static udi_ubit32_t
le16(const volatile udi_ubit8_t *p)
{
	udi_ubit32_t lo = p[0];

	return lo | ((udi_ubit32_t)p[1] << 8);
}

static udi_ubit32_t
le32(const volatile udi_ubit8_t *p)
{
	udi_ubit32_t lo = le16(p);

	return lo | (le16(p + 2) << 16);
}

/*
 * The queue indices are shared with the running firmware.  Each is one
 * access of 32 bits: from single bytes, a step from 0xFF to 0x100 could be
 * seen as 0x1FF.
 */
typedef union {
	udi_ubit32_t	w;
	udi_ubit8_t	b[4];
} ms_le32_t;

static udi_ubit32_t
index_read(const udi_ubit8_t *p)
{
	ms_le32_t u;

	u.w = *(const volatile udi_ubit32_t *)(const void *)p;
	return le32(u.b);
}

static void
index_write(udi_ubit8_t *p, udi_ubit32_t v)
{
	ms_le32_t u;

	put32(u.b, v);
	*(volatile udi_ubit32_t *)(void *)p = u.w;
}

static udi_ubit32_t
be16(const udi_ubit8_t *p)
{
	return ((udi_ubit32_t)p[0] << 8) | p[1];
}

static udi_ubit32_t
be32(const udi_ubit8_t *p)
{
	return (be16(p) << 16) | be16(p + 2);
}

/* the tick count ms from now */
static udi_ubit32_t
after(const ms_rdata_t *rd, udi_ubit32_t ms)
{
	return rd->ticks + ms / MS_TICK_MS + 1;
}

static udi_boolean_t
reached(const ms_rdata_t *rd, udi_ubit32_t t)
{
	return (udi_boolean_t)((udi_ubit32_t)(rd->ticks - t) < 0x80000000UL);
}

/* n characters of a device's string, without trailing blanks */
static udi_ubit8_t
trimmed(const udi_ubit8_t *p, udi_ubit8_t n)
{
	while (n > 0 && (p[n - 1] == ' ' || p[n - 1] == 0))
		n--;
	return n;
}

static void
copy_string(char *d, const udi_ubit8_t *s, udi_ubit8_t n)
{
	udi_ubit8_t i;

	n = trimmed(s, n);
	for (i = 0; i < n && s[i] != 0; i++)
		d[i] = (char)(s[i] >= 0x20 && s[i] < 0x7F ? s[i] : '?');
	d[i] = 0;
}

static udi_ubit8_t *
frame_va(const ms_rdata_t *rd, int i)
{
	return rd->dma[DB_FRAME + i / SLOTS_PER_PAGE].va +
	       i % SLOTS_PER_PAGE * SLOT_STRIDE;
}

static udi_ubit32_t
frame_bus(const ms_rdata_t *rd, int i)
{
	return rd->dma[DB_FRAME + i / SLOTS_PER_PAGE].bus +
	       i % SLOTS_PER_PAGE * SLOT_STRIDE;
}

/* ---- PIO ------------------------------------------------------------------ */

#define B1	UDI_PIO_1BYTE
#define B2	UDI_PIO_2BYTE
#define B4	UDI_PIO_4BYTE
#define R0	UDI_PIO_R0
#define R1	UDI_PIO_R1
#define R2	UDI_PIO_R2
#define R6	UDI_PIO_R6
#define IMM(r, v)	{ UDI_PIO_LOAD_IMM + (r), B2, (v) }
#define ADDI(r, v)	{ UDI_PIO_ADD_IMM + (r), B4, (udi_ubit16_t)(v) }
#define LDM(ra, rd)	{ UDI_PIO_LOAD + UDI_PIO_MEM + (ra), B4, (rd) }
#define STM(ra, rs)	{ UDI_PIO_STORE + UDI_PIO_MEM + (ra), B4, (rs) }
#define IN(rd, ro)	{ UDI_PIO_IN_IND + (rd), B4, (ro) }
#define OUT(rs, ro)	{ UDI_PIO_OUT_IND + (rs), B4, (ro) }
#define LABEL(n)	{ UDI_PIO_LABEL, 0, (n) }
#define BR(n)		{ UDI_PIO_BRANCH, 0, (n) }
#define SKIP(r, c)	{ UDI_PIO_CSKIP + (r), B4, (c) }
#define ENDI(v)		{ UDI_PIO_END_IMM, B2, (v) }

#define REG_WRITE	1
#define REG_READ	2

/* run a batch: {op, offset, value} entries at R6 */
static udi_pio_trans_t reg_list[] = {
	IMM(R6, 0),
	LABEL(1),
	LDM(R6, R0), ADDI(R6, 4),
	SKIP(R0, UDI_PIO_NZ), ENDI(0),
	LDM(R6, R1), ADDI(R6, 4),
	ADDI(R0, 0xFFFF),			/* - 1 */
	SKIP(R0, UDI_PIO_Z), BR(2),
	LDM(R6, R2), OUT(R2, R1), ADDI(R6, 4), BR(1),
	LABEL(2),
	IN(R2, R1), STM(R6, R2), ADDI(R6, 4), BR(1)
};

/*
 * Interrupt preprocessing.  Label 0 arms, with nothing to do.  Labels 1 to
 * 3: if one of the generation's status bits is set, write the status back
 * to the doorbell clear register and let the region have the event, with
 * bit 2 of the status in the result.  All ones is a device that is gone.
 */
#define ISR_HEAD \
	IMM(R0, UDI_INTR_NO_EVENT), IMM(R1, 0), \
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 }, \
	ENDI(0), \
	LABEL(1), LABEL(2), LABEL(3), \
	IMM(R1, MFI_OSTS), IN(R0, R1), \
	{ UDI_PIO_STORE + UDI_PIO_DIRECT + R2, B4, R0 }, \
	ADDI(R2, 1), SKIP(R2, UDI_PIO_NZ), BR(9), \
	{ UDI_PIO_STORE + UDI_PIO_DIRECT + R2, B4, R0 }
#define ISR_TAIL \
	LABEL(9), \
	IMM(R0, UDI_INTR_UNCLAIMED), IMM(R1, 0), \
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 }, \
	ENDI(0), \
	LABEL(8), \
	IMM(R1, MFI_ODCR), OUT(R0, R1), \
	IMM(R1, MFI_OSTS), IN(R2, R1),		/* posts the write */ \
	{ UDI_PIO_AND_IMM + R0, B4, MFI_INTR_STATE }, \
	{ UDI_PIO_END, B2, R0 }

static udi_pio_trans_t isr_gen1[] = {
	ISR_HEAD,
	SKIP(R2, UDI_PIO_NNEG), BR(8),		/* bit 31 */
	{ UDI_PIO_AND_IMM + R2, B4, (udi_ubit16_t)MFI_INTR_GEN1 },
	SKIP(R2, UDI_PIO_Z), BR(8),
	ISR_TAIL
};

static udi_pio_trans_t isr_gen2[] = {
	ISR_HEAD,
	{ UDI_PIO_AND_IMM + R2, B4, (udi_ubit16_t)MFI_INTR_GEN2 },
	SKIP(R2, UDI_PIO_Z), BR(8),
	ISR_TAIL
};

static void reg_value(ms_rdata_t *rd, udi_ubit32_t off, udi_ubit32_t v);
static void reg_flush(ms_rdata_t *rd);

static void
reg_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	ms_rdata_t *rd = gcb->context;
	ms_batch_t *b = &rd->batch[!rd->next];
	udi_ubit32_t off = 0, v = 0;
	udi_boolean_t got = FALSE;
	int i;

	(void)buf;
	(void)result;
	if (st != UDI_OK)
		udi_debug_printf("megasas: register access failed (%d)\n",
				 (int)st);
	/* (there is one read at a time) */
	for (i = 0; i < b->n; i++)
		if (b->mem[3 * i] == REG_READ && b->epoch == rd->epoch) {
			off = b->mem[3 * i + 1];
			v = st == UDI_OK ? b->mem[3 * i + 2] : 0xFFFFFFFFUL;
			got = TRUE;
		}
	b->n = 0;
	rd->reg_busy = FALSE;
	if (rd->teardown_wait) {
		rd->teardown_wait = FALSE;
		teardown_finish(rd);
		return;
	}
	reg_flush(rd);
	if (got && rd->reading) {
		rd->reading = FALSE;
		reg_value(rd, off, v);
	}
}

static void
reg_flush(ms_rdata_t *rd)
{
	ms_batch_t *b = &rd->batch[rd->next];

	if (rd->reg_busy || b->n == 0)
		return;
	b->mem[3 * b->n] = 0;
	rd->next ^= 1;
	rd->reg_busy = TRUE;
	udi_dma_mem_barrier(rd->dma[DB_FRAME].dmah);
	udi_pio_trans(reg_done, rd->reg_gcb, rd->regs, 0, NULL, b->mem);
}

/* add to the collecting batch; reg_flush() sends it */
static void
reg_op(ms_rdata_t *rd, udi_ubit32_t op, udi_ubit32_t off, udi_ubit32_t v)
{
	ms_batch_t *b = &rd->batch[rd->next];

	/* each slot posts once until it completes, the rest is a handful */
	udi_assert(b->n < MS_NREG - 1);
	b->mem[3 * b->n] = op;
	b->mem[3 * b->n + 1] = off;
	b->mem[3 * b->n + 2] = v;
	b->n++;
	b->epoch = rd->epoch;
}

static void
reg_write(ms_rdata_t *rd, udi_ubit32_t off, udi_ubit32_t v)
{
	reg_op(rd, REG_WRITE, off, v);
}

/* reg_value() gets the answer; one at a time */
static void
reg_read(ms_rdata_t *rd, udi_ubit32_t off)
{
	if (rd->reading)
		return;
	rd->reading = TRUE;
	reg_op(rd, REG_READ, off, 0);
	reg_flush(rd);
}

/* forget what is not written yet, and any read */
static void
reg_restart(ms_rdata_t *rd)
{
	rd->batch[rd->next].n = 0;
	rd->reading = FALSE;
	rd->epoch++;
}

/* ---- frames ----------------------------------------------------------------- */

static udi_ubit8_t *
frame_begin(ms_rdata_t *rd, int i, udi_ubit8_t cmd, udi_ubit32_t context)
{
	udi_ubit8_t *f = frame_va(rd, i);

	udi_memset(f, 0, SLOT_STRIDE);
	f[FR_CMD] = cmd;
	f[FR_STATUS] = MFI_STAT_PENDING;
	put32(f + FR_CONTEXT, context);
	return f;
}

static void
frame_post(ms_rdata_t *rd, int i, udi_ubit8_t extra)
{
	reg_write(rd, MFI_IQP, MFI_IQP_POST(frame_bus(rd, i), extra));
}

static void
sge_put(udi_ubit8_t *p, udi_ubit32_t bus, udi_ubit32_t len)
{
	put32(p, bus);
	put32(p + 4, len);
}

/* ---- the driver's own commands, one at a time ----------------------------- */

static udi_ubit8_t *
ctl_begin(ms_rdata_t *rd, udi_ubit8_t cmd, ms_ctl_done_t *done)
{
	udi_assert(!rd->ctl_busy);
	rd->ctl_busy = TRUE;
	rd->ctl_done = done;
	rd->ctl_gen++;
	rd->ctl_context = ((udi_ubit32_t)rd->ctl_gen << 8) | MS_CTL;
	rd->ctl_deadline = after(rd, MS_CTL_MS);
	return frame_begin(rd, MS_CTL, cmd, rd->ctl_context);
}

/* len bytes of DB_INFO as the frame's data-in */
static void
ctl_data(ms_rdata_t *rd, udi_ubit8_t *f, int sgl, udi_ubit32_t len)
{
	if (len == 0)
		return;
	udi_memset(rd->dma[DB_INFO].va, 0, len);
	f[FR_SGE_COUNT] = 1;
	put16(f + FR_FLAGS, MFI_FLAG_READ);
	put32(f + FR_DATA_LEN, len);
	sge_put(f + sgl, rd->dma[DB_INFO].bus, len);
}

static void
ctl_dcmd(ms_rdata_t *rd, udi_ubit32_t opcode, udi_ubit32_t mbox,
	 udi_ubit32_t len, ms_ctl_done_t *done)
{
	udi_ubit8_t *f = ctl_begin(rd, MFI_CMD_DCMD, done);

	put32(f + FR_DCMD_OPCODE, opcode);
	put32(f + FR_DCMD_MBOX, mbox);
	ctl_data(rd, f, FR_DCMD_SGL, len);
	frame_post(rd, MS_CTL, 0);
	reg_flush(rd);
}

/* the parts of a pass-through frame that do not depend on the data */
static void
pass_fill(const ms_rdata_t *rd, int i, udi_ubit8_t *f, const ms_unit_t *u,
	  const udi_ubit8_t *cdb, udi_ubit8_t cdb_len)
{
	f[FR_TARGET] = u->target;
	f[FR_LUN] = u->lun;
	f[FR_CDB_LEN] = cdb_len;
	f[FR_SENSE_LEN] = SLOT_SENSE_LEN;
	put32(f + FR_PASS_SENSE, frame_bus(rd, i) + SLOT_SENSE);
	udi_memcpy(f + FR_PASS_CDB, cdb, cdb_len);
}

static void
ctl_scsi(ms_rdata_t *rd, const ms_unit_t *u, const udi_ubit8_t *cdb,
	 udi_ubit8_t cdb_len, udi_ubit32_t len, ms_ctl_done_t *done)
{
	udi_ubit8_t *f = ctl_begin(rd, u->pd ? MFI_CMD_PD_SCSI :
				   MFI_CMD_LD_SCSI, done);

	pass_fill(rd, MS_CTL, f, u, cdb, cdb_len);
	ctl_data(rd, f, FR_PASS_SGL, len);
	frame_post(rd, MS_CTL, 0);
	reg_flush(rd);
}

static void
abort_answered(ms_rdata_t *rd, udi_ubit8_t status)
{
	/* The aborted command's own reply decides.  This one only says that
	 * the firmware can take the next abort. */
	(void)status;
	abort_pump(rd);
}

static void
ctl_abort(ms_rdata_t *rd, int i)
{
	udi_ubit8_t *f = ctl_begin(rd, MFI_CMD_ABORT, abort_answered);

	put32(f + FR_ABORT_CONTEXT, rd->slot[i].context);
	put32(f + FR_ABORT_ADDR, frame_bus(rd, i));
	frame_post(rd, MS_CTL, 0);
	reg_flush(rd);
}

/* ---- slots and data pages ---------------------------------------------------- */

static ms_rdata_t *
rd_of(udi_cb_t *gcb)
{
	return ((ms_chan_t *)gcb->context)->rd;
}

static ms_slot_t *
slot_of(ms_rdata_t *rd, udi_cb_t *gcb)
{
	int i;

	for (i = 0; i < MS_NSLOT; i++)
		if (rd->slot[i].state != SL_FREE &&
		    UDI_GCB(rd->slot[i].io) == gcb)
			return &rd->slot[i];
	udi_assert(0);
	return NULL;
}

static udi_ubit8_t *
page_va(const ms_rdata_t *rd, const ms_slot_t *s, int k)
{
	return rd->dma[DB_DATA + s->pg[k]].va;
}

static void
pages_take(ms_rdata_t *rd, ms_slot_t *s, int n)
{
	int i, k = 0;

	for (i = 0; k < n; i++)
		if (rd->pgfree[i / 32] & (1UL << (i % 32))) {
			rd->pgfree[i / 32] &= ~(1UL << (i % 32));
			s->pg[k++] = (udi_ubit8_t)i;
		}
	s->npg = (udi_ubit8_t)n;
	rd->npgfree = (udi_ubit8_t)(rd->npgfree - n);
}

static void
pages_free(ms_rdata_t *rd, ms_slot_t *s)
{
	int k;

	for (k = 0; k < s->npg; k++)
		rd->pgfree[s->pg[k] / 32] |= 1UL << (s->pg[k] % 32);
	rd->npgfree = (udi_ubit8_t)(rd->npgfree + s->npg);
	s->npg = 0;
}

/* ---- answers ---------------------------------------------------------------- */

static void
slot_ack(ms_rdata_t *rd, ms_slot_t *s)
{
	udi_scsi_io_cb_t *io = s->io;

	udi_scsi_io_ack(io);
	slot_free(rd, s);
}

/* fail without sense data */
static void
slot_nak(ms_rdata_t *rd, ms_slot_t *s, udi_status_t st, udi_ubit8_t scsi_status)
{
	udi_scsi_io_cb_t *io = s->io;

	rd->n_error++;
	udi_scsi_io_nak(io, st, scsi_status, UDI_OK, NULL);
	slot_free(rd, s);
}

static void
sense_written(udi_cb_t *gcb, udi_buf_t *buf)
{
	ms_rdata_t *rd = rd_of(gcb);
	ms_slot_t *s = slot_of(rd, gcb);

	rd->n_error++;
	udi_scsi_io_nak(s->io, UDI_SCSI_STAT_NONZERO_STATUS_BYTE,
			s->scsi_status, UDI_OK, buf);
	slot_free(rd, s);
}

/* fail with CHECK CONDITION and n bytes from the slot's sense area */
static void
slot_check(ms_rdata_t *rd, ms_slot_t *s, udi_ubit32_t n)
{
	udi_ubit32_t max = rd->unit[s->unit].max_sense;

	if (max == 0)
		max = FIXED_SENSE;
	s->state = SL_FE;
	s->scsi_status = SCSI_CHECK;
	udi_buf_write(sense_written, UDI_GCB(s->io),
		      frame_va(rd, (int)(s - rd->slot)) + SLOT_SENSE,
		      n < max ? n : max, NULL, 0, 0, rd->buf_path);
}

/* the driver's own CHECK CONDITION, fixed format */
static void
slot_refuse(ms_rdata_t *rd, ms_slot_t *s, udi_ubit8_t asc)
{
	udi_ubit8_t *d = frame_va(rd, (int)(s - rd->slot)) + SLOT_SENSE;

	udi_memset(d, 0, FIXED_SENSE);
	d[0] = 0x70;
	d[2] = asc == ASC_WP ? KEY_PROTECT : KEY_ILLEGAL;
	d[7] = FIXED_SENSE - 8;
	d[12] = asc;
	slot_check(rd, s, FIXED_SENSE);
}

/* ---- commands ------------------------------------------------------------------ */

/* the length SPC-4 gives a CDB with this operation code, 0 if any */
static udi_ubit8_t
cdb_size(udi_ubit8_t op)
{
	switch (op >> 5) {
	case 0:
		return 6;
	case 1:
	case 2:
		return 10;
	case 4:
		return 16;
	case 5:
		return 12;
	default:
		return 0;
	}
}

typedef struct {
	udi_boolean_t	write;
	udi_boolean_t	plain;		/* no FUA, DPO, protection bits */
	udi_ubit32_t	lba_lo, lba_hi, count;
} ms_rw_t;

/* a READ or WRITE of cdb_size() bytes? */
static udi_boolean_t
rw_decode(const udi_ubit8_t *c, ms_rw_t *rw)
{
	rw->plain = c[1] == 0;
	rw->lba_hi = 0;
	switch (c[0]) {
	case 0x08: case 0x0A:
		rw->plain = (c[1] & 0xE0) == 0;
		rw->lba_lo = be32(c) & 0x1FFFFFUL;
		rw->count = c[4] ? c[4] : 256;
		break;
	case 0x28: case 0x2A:
		rw->lba_lo = be32(c + 2);
		rw->count = be16(c + 7);
		break;
	case 0xA8: case 0xAA:
		rw->lba_lo = be32(c + 2);
		rw->count = be32(c + 6);
		break;
	case 0x88: case 0x8A:
		rw->lba_hi = be32(c + 2);
		rw->lba_lo = be32(c + 6);
		rw->count = be32(c + 10);
		break;
	default:
		return FALSE;
	}
	rw->write = (c[0] & 0x02) != 0;
	return TRUE;
}

/* commands that cannot change the medium, for the read-only default */
static udi_boolean_t
cdb_harmless(const udi_ubit8_t *c)
{
	switch (c[0]) {
	case 0x00:			/* TEST UNIT READY */
	case 0x03:			/* REQUEST SENSE */
	case 0x08: case 0x28: case 0xA8: case 0x88:	/* READ */
	case 0x12:			/* INQUIRY */
	case 0x1A: case 0x5A:		/* MODE SENSE */
	case 0x25:			/* READ CAPACITY(10) */
	case 0x35: case 0x91:		/* SYNCHRONIZE CACHE */
	case 0xA0:			/* REPORT LUNS */
		return TRUE;
	case 0x9E:			/* READ CAPACITY(16) */
		return (udi_boolean_t)((c[1] & 0x1F) == 0x10);
	default:
		return FALSE;
	}
}

/* the scatter list at f + at; the number of extra frames it takes */
static udi_ubit8_t
sgl_put(ms_rdata_t *rd, ms_slot_t *s, udi_ubit8_t *f, int at)
{
	udi_ubit32_t left = s->len, n;
	int k;

	for (k = 0; k < s->npg; k++, left -= n) {
		n = left < MS_PAGE ? left : MS_PAGE;
		sge_put(f + at + 8 * k, rd->dma[DB_DATA + s->pg[k]].bus, n);
	}
	if (k == 0 && rd->is_qemu) {
		/* QEMU fails a pass-through frame without a scatter list,
		 * even if the command has no data. */
		sge_put(f + at, frame_bus(rd, (int)(s - rd->slot)) + SLOT_DUMMY, 4);
		k = 1;
	}
	f[FR_SGE_COUNT] = (udi_ubit8_t)k;
	return (udi_ubit8_t)((at + 8 * k - 1) / MFI_FRAME_SIZE);
}

/* build s's frame; rw is NULL for a pass-through command */
static void
slot_build(ms_rdata_t *rd, ms_slot_t *s, const ms_rw_t *rw)
{
	int i = (int)(s - rd->slot);
	const ms_unit_t *u = &rd->unit[s->unit];
	udi_scsi_io_cb_t *io = s->io;
	udi_ubit32_t sec;
	udi_ubit8_t *f;

	rd->slot_gen++;
	s->context = ((udi_ubit32_t)rd->slot_gen << 8) | (udi_ubit32_t)i;
	if (rw != NULL) {
		f = frame_begin(rd, i, rw->write ? MFI_CMD_LD_WRITE :
				MFI_CMD_LD_READ, s->context);
		f[FR_TARGET] = u->target;
		f[FR_SENSE_LEN] = SLOT_SENSE_LEN;
		if (rd->is_qemu)
			/* Reserved in these frames.  QEMU 8.2 fails them
			 * unless it covers the CDB that QEMU makes. */
			f[FR_CDB_LEN] = 16;
		put32(f + FR_IO_SENSE, frame_bus(rd, i) + SLOT_SENSE);
		put32(f + FR_IO_LBA, rw->lba_lo);
		put32(f + FR_IO_LBA + 4, rw->lba_hi);
		put32(f + FR_DATA_LEN, rw->count);
		s->extra = sgl_put(rd, s, f, FR_IO_SGL);
	} else {
		f = frame_begin(rd, i, u->pd ? MFI_CMD_PD_SCSI : MFI_CMD_LD_SCSI,
				s->context);
		pass_fill(rd, i, f, u, io->cdb_ptr, io->cdb_len);
		put32(f + FR_DATA_LEN, s->len);
		if (u->pd) {
			/* A margin, so that the driver's own abort is first. */
			sec = (io->timeout ? io->timeout : MS_IO_MS) / 1000 + 5;
			put16(f + FR_TIMEOUT, sec < 0xFFFF ? sec : 0xFFFF);
		}
		s->extra = sgl_put(rd, s, f, FR_PASS_SGL);
	}
	if (s->len > 0)
		put16(f + FR_FLAGS, s->data_in ? MFI_FLAG_READ : MFI_FLAG_WRITE);
}

static void
slot_post(ms_rdata_t *rd, ms_slot_t *s)
{
	s->state = SL_HW;
	s->want_abort = s->abort_sent = FALSE;
	s->deadline = after(rd, s->io->timeout ? s->io->timeout : MS_IO_MS);
	rd->n_cmd++;
	frame_post(rd, (int)(s - rd->slot), s->extra);
}

/*
 * Start io, or answer it if it cannot be started.  FALSE: it has to wait
 * for a slot or for pages.
 */
static udi_boolean_t
io_start(ms_rdata_t *rd, udi_scsi_io_cb_t *io)
{
	udi_ubit32_t n = ((ms_chan_t *)UDI_GCB(io)->context)->child_ID;
	ms_unit_t *u = &rd->unit[n];
	udi_ubit16_t dir = io->flags & (UDI_SCSI_DATA_IN | UDI_SCSI_DATA_OUT);
	udi_size_t len = io->data_buf != NULL ? io->data_buf->buf_size : 0;
	const udi_ubit8_t *c = io->cdb_ptr;
	udi_ubit8_t need;
	udi_boolean_t is_rw;
	udi_ubit32_t npg, k;
	ms_slot_t *s;
	ms_rw_t rw;
	int i;

	if (len > rd->max_bytes) {
		rd->n_error++;
		udi_scsi_io_nak(io, UDI_STAT_NOT_SUPPORTED, 0, UDI_OK, NULL);
		return TRUE;
	}
	npg = ((udi_ubit32_t)len + MS_PAGE - 1) / MS_PAGE;
	if (u->ctl_cb != NULL || npg > rd->npgfree)
		return FALSE;
	for (i = 0; i < rd->nslot && rd->slot[i].state != SL_FREE; i++)
		;
	if (i == rd->nslot)
		return FALSE;
	s = &rd->slot[i];
	s->io = io;
	s->state = SL_FE;
	s->unit = (udi_ubit8_t)n;
	s->len = (udi_ubit32_t)len;
	s->data_in = dir == UDI_SCSI_DATA_IN;
	s->npg = s->copied = s->retries = 0;
	u->active++;

	need = io->cdb_len > 0 ? cdb_size(c[0]) : 1;
	if (io->cdb_len > 16 || io->cdb_len < need ||
	    (len > 0 && dir != UDI_SCSI_DATA_IN && dir != UDI_SCSI_DATA_OUT)) {
		slot_refuse(rd, s, ASC_FIELD);
		return TRUE;
	}
	if (!rd->writable && (!cdb_harmless(c) || (len > 0 && !s->data_in))) {
		slot_refuse(rd, s, ASC_WP);
		return TRUE;
	}
	/* The firmware is not to be trusted with a buffer that does not fit
	 * the CDB. */
	is_rw = u->bsize != 0 && rw_decode(c, &rw);
	if (is_rw && (rw.count > rd->max_bytes / u->bsize ||
		      rw.count * u->bsize != len ||
		      (len > 0 && rw.write == s->data_in))) {
		slot_refuse(rd, s, ASC_FIELD);
		return TRUE;
	}
	pages_take(rd, s, (int)npg);
	for (k = 0; k < npg; k++) {
		if (!s->data_in)
			udi_buf_read(io->data_buf, k * MS_PAGE,
				     len - k * MS_PAGE < MS_PAGE ?
				     len - k * MS_PAGE : MS_PAGE,
				     page_va(rd, s, (int)k));
		else if (!is_rw)
			udi_memset(page_va(rd, s, (int)k), 0, MS_PAGE);
	}
	slot_build(rd, s, is_rw && !u->pd && rw.plain && len > 0 ? &rw : NULL);
	slot_post(rd, s);
	return TRUE;
}

/* start what waits, in order, as far as slots and pages go */
static void
kick(ms_rdata_t *rd)
{
	udi_scsi_io_cb_t *io;

	if (rd->kicking || rd->cstate != C_LIVE)
		return;
	rd->kicking = TRUE;
	while (rd->wait_n > 0 && rd->cstate == C_LIVE) {
		io = rd->wait[rd->wait_head];
		if (!io_start(rd, io))
			break;
		rd->wait_head = (udi_ubit8_t)((rd->wait_head + 1) % MS_NWAIT);
		rd->wait_n--;
	}
	rd->kicking = FALSE;
	reg_flush(rd);
}

/* fail what waits for unit n, or everything if n < 0 */
static void
wait_fail(ms_rdata_t *rd, int n, udi_status_t st)
{
	udi_scsi_io_cb_t *io;
	int k = rd->wait_n;

	while (k-- > 0) {
		io = rd->wait[rd->wait_head];
		rd->wait_head = (udi_ubit8_t)((rd->wait_head + 1) % MS_NWAIT);
		rd->wait_n--;
		if (n < 0 || ((ms_chan_t *)UDI_GCB(io)->context)->child_ID ==
		    (udi_ubit32_t)n)
			udi_scsi_io_nak(io, st, 0, UDI_OK, NULL);
		else
			rd->wait[(rd->wait_head + rd->wait_n++) % MS_NWAIT] = io;
	}
}

/* s has been answered: whoever waited for that goes on */
static void
slot_free(ms_rdata_t *rd, ms_slot_t *s)
{
	ms_unit_t *u = &rd->unit[s->unit];
	udi_scsi_bind_cb_t *b;
	udi_scsi_ctl_cb_t *c;

	/* After a FAULT that nothing cured, the pages stay out of use. */
	if (rd->cstate != C_DEAD)
		pages_free(rd, s);
	s->state = SL_FREE;
	s->io = NULL;
	if (--u->active == 0) {
		c = u->ctl_cb;
		b = u->unbind_cb;
		u->ctl_cb = NULL;
		u->unbind_cb = NULL;
		if (c != NULL)
			udi_scsi_ctl_ack(c, UDI_OK);
		if (b != NULL)
			udi_scsi_unbind_ack(b);
	}
	kick(rd);
	stop_check(rd);
}

/* ---- completion ---------------------------------------------------------------- */

static void copy_next(ms_rdata_t *rd, ms_slot_t *s);

static void
page_copied(udi_cb_t *gcb, udi_buf_t *buf)
{
	ms_rdata_t *rd = rd_of(gcb);
	ms_slot_t *s = slot_of(rd, gcb);

	s->io->data_buf = buf;
	copy_next(rd, s);
}

/* the next page of data-in, or the answer */
static void
copy_next(ms_rdata_t *rd, ms_slot_t *s)
{
	udi_ubit32_t at = (udi_ubit32_t)s->copied * MS_PAGE, n;

	if (at >= s->len) {
		slot_ack(rd, s);
		return;
	}
	n = s->len - at < MS_PAGE ? s->len - at : MS_PAGE;
	/* this may call back before it returns */
	udi_buf_write(page_copied, UDI_GCB(s->io), page_va(rd, s, s->copied++),
		      n, s->io->data_buf, at, n, UDI_NULL_BUF_PATH);
}

static void
slot_good(ms_rdata_t *rd, ms_slot_t *s)
{
	const udi_ubit8_t op = s->io->cdb_ptr[0];

	rd->resets = 0;
	if (!s->data_in || s->len == 0) {
		slot_ack(rd, s);
		return;
	}
	if (!rd->writable) {
		/* the WP bit of the mode parameter header */
		if (op == 0x1A && s->len > 2)
			page_va(rd, s, 0)[2] |= 0x80;
		if (op == 0x5A && s->len > 3)
			page_va(rd, s, 0)[3] |= 0x80;
	}
	s->state = SL_COPY;
	s->copied = 0;
	copy_next(rd, s);
}

/* the firmware is done with slot i */
static void
slot_done(ms_rdata_t *rd, int i)
{
	ms_slot_t *s = &rd->slot[i];
	const udi_ubit8_t *f = frame_va(rd, i), *sense = f + SLOT_SENSE;
	udi_ubit8_t st = *(const volatile udi_ubit8_t *)(f + FR_STATUS);
	udi_ubit8_t ss = *(const volatile udi_ubit8_t *)(f + FR_SCSI_STATUS);

	s->state = SL_FE;
	if (st == MFI_STAT_OK && ss == 0) {
		slot_good(rd, s);
		return;
	}
	if (s->want_abort) {
		slot_nak(rd, s, s->abort_status, 0);
		return;
	}
	switch (st) {
	case MFI_STAT_OK:
	case MFI_STAT_SCSI_DONE_WITH_ERROR:
		if (ss == 0) {
			slot_nak(rd, s, UDI_STAT_HW_PROBLEM, 0);
		} else if (ss != SCSI_CHECK || (sense[0] & 0x7C) != 0x70) {
			slot_nak(rd, s, UDI_SCSI_STAT_NONZERO_STATUS_BYTE, ss);
		} else {
			/* The bytes that follow, as the target counts them.
			 * Fixed and descriptor format agree on this one. */
			slot_check(rd, s, sense[7] > SLOT_SENSE_LEN - 8 ?
				   SLOT_SENSE_LEN : 8U + sense[7]);
		}
		return;
	case MFI_STAT_LBA_OUT_OF_RANGE:
		slot_refuse(rd, s, ASC_LBA);
		return;
	case MFI_STAT_RESERVATION_CONFLICT:
		slot_nak(rd, s, UDI_SCSI_STAT_NONZERO_STATUS_BYTE, SCSI_RESERVED);
		return;
	case MFI_STAT_DEVICE_NOT_FOUND:
	case MFI_STAT_LD_OFFLINE:
		slot_nak(rd, s, UDI_SCSI_STAT_SELECTION_TIMEOUT, 0);
		return;
	case MFI_STAT_SCSI_IO_FAILED:
		slot_nak(rd, s, UDI_SCSI_STAT_HD_ABORTED, 0);
		return;
	default:
		udi_debug_printf("megasas: command 0x%02x: firmware status "
				 "0x%02x\n", (unsigned)s->io->cdb_ptr[0],
				 (unsigned)st);
		slot_nak(rd, s, UDI_STAT_HW_PROBLEM, 0);
		return;
	}
}

static void
stray(ms_rdata_t *rd, udi_ubit32_t context)
{
	if (rd->n_stray < 8) {
		rd->n_stray++;
		udi_debug_printf("megasas: reply with unknown context 0x%08x\n",
				 (unsigned)context);
	}
}

/* take every reply off the queue */
static void
drain(ms_rdata_t *rd)
{
	udi_ubit8_t *comm = rd->dma[DB_COMM].va, st;
	ms_ctl_done_t *done;
	udi_ubit32_t producer, context;
	int i, taken = 0;

	while (rd->queue_up) {
		producer = index_read(comm + COMM_PRODUCER);
		if (producer >= rd->nreply) {
			ctrl_reset(rd, "bad reply queue index", FALSE);
			break;
		}
		if (producer == rd->consumer)
			break;
		if (++taken > rd->nreply)
			break;		/* the tick goes on */
		udi_dma_mem_barrier(rd->dma[DB_REPLY].dmah);
		context = le32(rd->dma[DB_REPLY].va + 4 * rd->consumer);
		if (++rd->consumer == rd->nreply)
			rd->consumer = 0;
		index_write(comm + COMM_CONSUMER, rd->consumer);
		i = (int)(context & 0xFF);
		if (i == MS_CTL && rd->ctl_busy && context == rd->ctl_context) {
			st = *(volatile udi_ubit8_t *)(frame_va(rd, MS_CTL) +
						       FR_STATUS);
			done = rd->ctl_done;
			rd->ctl_busy = FALSE;
			done(rd, st);
			stop_check(rd);
		} else if (i < MS_NSLOT && rd->slot[i].state == SL_HW &&
			   context == rd->slot[i].context) {
			slot_done(rd, i);
		} else {
			stray(rd, context);
		}
	}
}

/* ---- aborts --------------------------------------------------------------------- */

static void
slot_abort(ms_rdata_t *rd, ms_slot_t *s, udi_status_t st)
{
	(void)rd;
	if ((s->state != SL_HW && s->state != SL_RESUB) || s->want_abort)
		return;
	s->want_abort = TRUE;
	s->abort_status = st;
}

static void
unit_abort(ms_rdata_t *rd, udi_ubit32_t n, udi_status_t st)
{
	int i;

	for (i = 0; i < MS_NSLOT; i++)
		if (rd->slot[i].state != SL_FREE && rd->slot[i].unit == n)
			slot_abort(rd, &rd->slot[i], st);
	abort_pump(rd);
}

/* send the next wanted abort */
static void
abort_pump(ms_rdata_t *rd)
{
	int i;

	if (rd->ctl_busy || rd->cstate != C_LIVE)
		return;
	for (i = 0; i < MS_NSLOT; i++) {
		ms_slot_t *s = &rd->slot[i];

		if (s->state == SL_HW && s->want_abort && !s->abort_sent) {
			s->abort_sent = TRUE;
			s->deadline = after(rd, MS_ABORT_MS);
			ctl_abort(rd, i);
			return;
		}
	}
}

/* ---- bring-up ----------------------------------------------------------------------- */

static void
state_enter(ms_rdata_t *rd, udi_ubit8_t step, udi_ubit32_t ms)
{
	rd->step = step;
	rd->deadline = after(rd, ms);
}

/* from any state to READY, then INIT; the firmware forgets all commands */
static void
bringup(ms_rdata_t *rd)
{
	reg_restart(rd);
	rd->queue_up = FALSE;
	rd->ctl_busy = FALSE;
	rd->fw_state = 1;		/* none */
	reg_write(rd, MFI_OMSK, 0xFFFFFFFFUL);
	state_enter(rd, S_STATE, MS_STATE_MS);
	reg_read(rd, MFI_OSP0);
}

/* SAS2108: the key sequence that unlocks the diagnostic register */
static void
chip_reset(ms_rdata_t *rd)
{
	static const udi_ubit8_t key[] = { 0x0, 0x4, 0xB, 0x2, 0x7, 0xD };
	udi_ubit8_t i;

	udi_debug_printf("megasas: chip reset\n");
	reg_restart(rd);
	rd->queue_up = FALSE;
	rd->ctl_busy = FALSE;
	rd->chip_tried = TRUE;
	for (i = 0; i < NELEM(key); i++)
		reg_write(rd, MFI_SEQ, key[i]);
	reg_flush(rd);
	state_enter(rd, S_UNLOCK, MS_RESET_MS + MS_UNLOCK_MS);
	rd->next_poll = after(rd, MS_UNLOCK_MS);
}

static void reply_got(udi_cb_t *gcb, udi_dma_handle_t h, void *mem,
		      udi_size_t gap, udi_boolean_t single, udi_scgth_t *sg,
		      udi_boolean_t must_swap);

static void
fw_init(ms_rdata_t *rd)
{
	udi_ubit8_t *comm = rd->dma[DB_COMM].va, *q = comm + COMM_QINFO, *f;
	udi_ubit32_t bus = rd->dma[DB_COMM].bus;

	udi_memset(rd->dma[DB_REPLY].va, 0, rd->nreply * 4U);
	udi_memset(comm, 0, MS_PAGE);
	put32(q + QI_ENTRIES, rd->nreply);
	put32(q + QI_REPLY, rd->dma[DB_REPLY].bus);
	put32(q + QI_PRODUCER, bus + COMM_PRODUCER);
	put32(q + QI_CONSUMER, bus + COMM_CONSUMER);
	rd->consumer = 0;

	/* There is no queue yet: watch the status byte. */
	f = frame_begin(rd, MS_CTL, MFI_CMD_INIT, MS_CTL);
	put16(f + FR_FLAGS, MFI_FLAG_DONT_POST);
	put32(f + FR_DATA_LEN, QI_LEN);
	put32(f + FR_INIT_QINFO, bus + COMM_QINFO);
	state_enter(rd, S_FWINIT, MS_INIT_MS);
	frame_post(rd, MS_CTL, 0);
	reg_flush(rd);
}

/* READY: scratch pad 0 also has the limits */
static void
fw_ready(ms_rdata_t *rd, udi_ubit32_t v)
{
	udi_ubit32_t cmds = MFI_ST_CMDS(v), sge = MFI_ST_SGE(v);

	/* One command is the driver's own, for aborts.  One stays unused: a
	 * full reply queue would look like an empty one. */
	if (cmds < 3 || sge == 0) {
		udi_debug_printf("megasas: firmware offers %u commands, %u "
				 "SGEs\n", (unsigned)cmds, (unsigned)sge);
		bringup_fail(rd, "unusable limits");
		return;
	}
	rd->nslot = (udi_ubit8_t)(cmds - 2 < MS_NSLOT ? cmds - 2 : MS_NSLOT);
	rd->max_pages = (udi_ubit8_t)(sge < MS_MAX_PAGES ? sge : MS_MAX_PAGES);
	rd->max_bytes = rd->max_pages * MS_PAGE;
	/* (after a reset nobody asks for the information again) */
	if (rd->info_bytes != 0 && rd->info_bytes < rd->max_bytes)
		rd->max_bytes = rd->info_bytes;
	/* As many entries as the firmware has commands: QEMU wraps there,
	 * whatever the INIT frame says. */
	rd->nreply = (udi_ubit16_t)(cmds < MS_MAX_REPLY ? cmds : MS_MAX_REPLY);
	if (rd->reply_alloc >= rd->nreply) {
		fw_init(rd);
		return;
	}
	if (rd->reply_alloc != 0) {
		bringup_fail(rd, "the firmware's limits have grown");
		return;
	}
	rd->step = S_IDLE;
	udi_dma_mem_alloc(reply_got, rd->bus_cb, rd->constraints,
			  UDI_DMA_IN | UDI_DMA_OUT | UDI_DMA_LITTLE_ENDIAN, 1,
			  rd->nreply * 4U, 0);
}

/* the firmware's state while the driver waits for READY */
static void
fw_state(ms_rdata_t *rd, udi_ubit32_t v)
{
	udi_ubit32_t st = v & MFI_ST_MASK, kick_bits = 0;

	if (st == rd->fw_state) {
		if (reached(rd, rd->deadline)) {
			udi_debug_printf("megasas: firmware state 0x%08x does "
					 "not change\n", (unsigned)v);
			bringup_fail(rd, "firmware not ready");
		}
		return;
	}
	rd->fw_state = st;
	rd->deadline = after(rd, MS_STATE_MS);
	switch (st) {
	case MFI_ST_READY:
		fw_ready(rd, v);
		return;
	case MFI_ST_FAULT:
		udi_debug_printf("megasas: firmware fault 0x%08x\n",
				 (unsigned)v);
		if (rd->gen2 && !rd->chip_tried)
			chip_reset(rd);
		else
			bringup_fail(rd, "firmware fault");
		return;
	case MFI_ST_OPERATIONAL:	/* left by the BIOS or a crash */
		kick_bits = MFI_IDB_READY | MFI_IDB_ABORT | MFI_IDB_MFIMODE;
		break;
	case MFI_ST_HANDSHAKE:
		kick_bits = MFI_IDB_CLR_HANDSHAKE | MFI_IDB_HOTPLUG;
		break;
	case MFI_ST_BOOT_MSG:
		kick_bits = MFI_IDB_HOTPLUG;
		break;
	default:
		break;			/* it moves on by itself */
	}
	if (kick_bits != 0) {
		reg_write(rd, MFI_IDB, kick_bits);
		reg_flush(rd);
	}
}

/* INIT succeeded */
static void
fw_operational(ms_rdata_t *rd)
{
	rd->step = S_IDLE;
	rd->chip_tried = FALSE;
	rd->queue_up = TRUE;
	reg_write(rd, MFI_ODCR, 0xFFFFFFFFUL);
	reg_write(rd, MFI_OMSK, ~(rd->gen2 ? MFI_INTR_GEN2 : MFI_INTR_GEN1) &
		  0xFFFFFFFFUL);
	if (rd->bind_done)
		reset_done(rd);
	else
		discover(rd);
	reg_flush(rd);
}

/* the answer to reg_read() */
static void
reg_value(ms_rdata_t *rd, udi_ubit32_t off, udi_ubit32_t v)
{
	udi_ubit32_t st = v & MFI_ST_MASK;

	switch (rd->step) {
	case S_STATE:
		if (v == 0xFFFFFFFFUL) {
			rd->gone = TRUE;
			bringup_fail(rd, "registers read all ones");
			return;
		}
		fw_state(rd, v);
		return;
	case S_UNLOCK:
		if (v != 0xFFFFFFFFUL && (v & MFI_DIAG_WRITE_ENABLE)) {
			reg_write(rd, MFI_DIAG, v | MFI_DIAG_RESET);
			reg_flush(rd);
			state_enter(rd, S_CHIP, MS_RESET_MAX_MS);
			rd->next_poll = after(rd, MS_RESET_MS);
		} else if (reached(rd, rd->deadline))
			bringup_fail(rd, "diagnostic register locked");
		return;
	case S_CHIP:
		/* (all ones while the chip is off the bus) */
		if (!(v & MFI_DIAG_RESET))
			bringup(rd);
		else if (reached(rd, rd->deadline))
			bringup_fail(rd, "chip reset does not end");
		return;
	case S_HALT:
		/* (all ones, a device that is gone, looks like FAULT) */
		if (st != MFI_ST_READY && st != MFI_ST_FAULT &&
		    !reached(rd, rd->deadline))
			return;
		rd->step = S_DETACH;
		teardown(rd);
		return;
	case S_MASKED:
		rd->step = S_DETACH;
		teardown(rd);
		return;
	default:
		break;
	}
	/* the health check */
	if (off != MFI_OSP0 || rd->cstate != C_LIVE ||
	    st == MFI_ST_OPERATIONAL)
		return;
	if (v == 0xFFFFFFFFUL) {
		rd->gone = TRUE;
		ctrl_dead(rd, "registers read all ones");
		return;
	}
	udi_debug_printf("megasas: firmware state 0x%08x\n", (unsigned)v);
	if (st != MFI_ST_FAULT)
		ctrl_reset(rd, "firmware restarted", FALSE);
	else if (rd->gen2)
		ctrl_reset(rd, "firmware fault", TRUE);
	else
		ctrl_dead(rd, "firmware fault");	/* no reset on the 1078 */
}

/* ---- discovery ------------------------------------------------------------------------ */

static void info_got(ms_rdata_t *rd, udi_ubit8_t status);
static void lds_got(ms_rdata_t *rd, udi_ubit8_t status);
static void exposed_got(ms_rdata_t *rd, udi_ubit8_t status);
static void pds_got(ms_rdata_t *rd, udi_ubit8_t status);
static void probe(ms_rdata_t *rd);
static void inquiry_got(ms_rdata_t *rd, udi_ubit8_t status);
static void capacity_got(ms_rdata_t *rd, udi_ubit8_t status);
static void bind_complete(ms_rdata_t *rd);

static void
discover(ms_rdata_t *rd)
{
	rd->nunit = 0;
	ctl_dcmd(rd, DCMD_CTRL_GET_INFO, 0, CI_LEN, info_got);
}

static void
unit_add(ms_rdata_t *rd, udi_boolean_t pd, udi_ubit8_t target, udi_ubit8_t lun)
{
	ms_unit_t *u;
	int i;

	for (i = 0; i < rd->nunit; i++) {
		u = &rd->unit[i];
		if (u->pd == pd && u->target == target && u->lun == lun)
			return;
	}
	if (rd->nunit == MS_NUNIT) {
		udi_debug_printf("megasas: more than %d devices: %s %u is not "
				 "presented\n", MS_NUNIT, pd ? "PD" : "LD",
				 (unsigned)target);
		return;
	}
	u = &rd->unit[rd->nunit++];
	udi_memset(u, 0, sizeof *u);
	u->pd = pd;
	u->target = target;
	u->lun = lun;
}

static void
info_got(ms_rdata_t *rd, udi_ubit8_t status)
{
	const udi_ubit8_t *d = rd->dma[DB_INFO].va;
	static const char tag[] = "-QEMU";
	udi_ubit32_t sectors, strips;
	char name[41];
	int i;

	if (status != MFI_STAT_OK) {
		udi_debug_printf("megasas: controller information: status "
				 "0x%02x\n", (unsigned)status);
		bringup_fail(rd, "no controller information");
		return;
	}
	for (i = 0; i <= CI_PACKAGE_LEN - (int)(sizeof tag - 1); i++)
		if (udi_memcmp(d + CI_PACKAGE + i, tag, sizeof tag - 1) == 0)
			rd->is_qemu = TRUE;
#if defined(MEGASAS_READ_ONLY)
	rd->writable = FALSE;
#elif defined(MEGASAS_ALLOW_WRITES)
	rd->writable = TRUE;
#else
	rd->writable = rd->is_qemu || rd->attr_writes;
#endif
	copy_string(name, d + CI_PRODUCT, sizeof name - 1);
	copy_string(rd->serial, d + CI_SERIAL, sizeof rd->serial - 1);
	sectors = le32(d + CI_MAX_SECTORS);
	if (sectors != 0 && sectors < rd->max_bytes / 512)
		rd->max_bytes = sectors * 512;
	strips = le16(d + CI_STRIPS_PER_IO);
	if (strips != 0 && d[CI_STRIPE_MIN] < 16) {
		sectors = strips << d[CI_STRIPE_MIN];
		if (sectors < rd->max_bytes / 512)
			rd->max_bytes = sectors * 512;
	}
	rd->info_bytes = rd->max_bytes;
	udi_debug_printf("megasas: \"%s\", serial %s, %s\n", name, rd->serial,
			 rd->writable ? "writable" : "read-only");
	udi_debug_printf("megasas: %u commands, %u bytes each, %u replies\n",
			 (unsigned)rd->nslot, (unsigned)rd->max_bytes,
			 (unsigned)rd->nreply);
	ctl_dcmd(rd, DCMD_LD_GET_LIST, 0, LL_LEN, lds_got);
}

static void
lds_got(ms_rdata_t *rd, udi_ubit8_t status)
{
	const udi_ubit8_t *d = rd->dma[DB_INFO].va, *e;
	udi_ubit32_t n = le32(d), i;

	if (status != MFI_STAT_OK) {
		udi_debug_printf("megasas: LD list: status 0x%02x\n",
				 (unsigned)status);
		n = 0;
	}
	for (i = 0; i < n && i < LL_MAX; i++) {
		e = d + LL_ENTRY + i * LL_SIZE;
		if (e[LL_STATE] != LD_STATE_OFFLINE)
			unit_add(rd, FALSE, e[LL_TARGET], 0);
		else
			udi_debug_printf("megasas: LD %u is offline\n",
					 (unsigned)e[LL_TARGET]);
	}
	ctl_dcmd(rd, DCMD_PD_LIST_QUERY, MBOX_PD_EXPOSED, PL_LEN, exposed_got);
}

/* all: only what is not a disk */
static void
pds_add(ms_rdata_t *rd, udi_boolean_t all)
{
	const udi_ubit8_t *d = rd->dma[DB_INFO].va, *e;
	udi_ubit32_t n = le32(d + PL_COUNT), i, id;

	for (i = 0; i < n && i < PL_MAX; i++) {
		e = d + PL_ENTRY + i * PL_SIZE;
		id = le16(e + PL_DEVICE);
		if (all && (e[PL_TYPE] & 0x1F) == 0)
			continue;
		if (rd->is_qemu)	/* SCSI ID and LUN, a byte each */
			unit_add(rd, TRUE, (udi_ubit8_t)(id >> 8),
				 (udi_ubit8_t)id);
		else if (id < 0x100)	/* all that a frame has room for */
			unit_add(rd, TRUE, (udi_ubit8_t)id, 0);
	}
}

static void
exposed_got(ms_rdata_t *rd, udi_ubit8_t status)
{
	/* (firmware without system drives does not know the command) */
	if (status == MFI_STAT_OK)
		pds_add(rd, FALSE);
	ctl_dcmd(rd, DCMD_PD_GET_LIST, 0, PL_LEN, pds_got);
}

static void
pds_got(ms_rdata_t *rd, udi_ubit8_t status)
{
	if (status == MFI_STAT_OK)
		pds_add(rd, TRUE);
	else
		udi_debug_printf("megasas: PD list: status 0x%02x\n",
				 (unsigned)status);
	rd->probe_i = 0;
	probe(rd);
}

/* INQUIRY to the next candidate */
static void
probe(ms_rdata_t *rd)
{
	static const udi_ubit8_t cdb[6] = { 0x12, 0, 0, 0, INQ_LEN, 0 };

	if (rd->probe_i == rd->nunit) {
		bind_complete(rd);
		return;
	}
	rd->probe_tries = 0;
	ctl_scsi(rd, &rd->unit[rd->probe_i], cdb, sizeof cdb, INQ_LEN,
		 inquiry_got);
}

static void
probe_capacity(ms_rdata_t *rd)
{
	static const udi_ubit8_t cdb[10] = { 0x25, 0, 0, 0, 0, 0, 0, 0, 0, 0 };

	rd->probe_tries++;
	ctl_scsi(rd, &rd->unit[rd->probe_i], cdb, sizeof cdb, 8, capacity_got);
}

static void
inquiry_got(ms_rdata_t *rd, udi_ubit8_t status)
{
	ms_unit_t *u = &rd->unit[rd->probe_i];
	const udi_ubit8_t *d = rd->dma[DB_INFO].va;
	int i;

	/* Connected.  An LD is a disk; QEMU lists CD drives as LDs too, and
	 * the PD list has them as what they are. */
	if (status != MFI_STAT_OK || (d[0] >> 5) != 0 ||
	    (!u->pd && d[0] != 0)) {
		udi_debug_printf("megasas: %s %u:%u not presented (status "
				 "0x%02x, type 0x%02x)\n", u->pd ? "PD" : "LD",
				 (unsigned)u->target, (unsigned)u->lun,
				 (unsigned)status, (unsigned)d[0]);
		rd->nunit--;
		for (i = rd->probe_i; i < rd->nunit; i++)
			rd->unit[i] = rd->unit[i + 1];
		probe(rd);
		return;
	}
	udi_memcpy(u->inq, d, INQ_LEN);
	u->type = d[0] & 0x1F;
	if (u->type == 0) {
		probe_capacity(rd);
		return;
	}
	rd->probe_i++;
	probe(rd);
}

static void
capacity_got(ms_rdata_t *rd, udi_ubit8_t status)
{
	udi_ubit32_t bs = be32(rd->dma[DB_INFO].va + 4);

	/* The first commands may only report a UNIT ATTENTION each. */
	if (status == MFI_STAT_SCSI_DONE_WITH_ERROR &&
	    rd->probe_tries < MS_CAP_TRIES) {
		probe_capacity(rd);
		return;
	}
	if (status == MFI_STAT_OK && bs >= 512 && bs <= 4096 &&
	    (bs & (bs - 1)) == 0)
		rd->unit[rd->probe_i].bsize = bs;
	rd->probe_i++;
	probe(rd);
}

/* ---- recovery ------------------------------------------------------------------------------ */

static void
ctrl_reset(ms_rdata_t *rd, const char *why, udi_boolean_t chip)
{
	int i;

	if (rd->cstate != C_LIVE) {
		/* C_INIT and C_STOP have their own answer to a failure */
		if (rd->cstate == C_INIT || rd->cstate == C_STOP)
			bringup_fail(rd, why);
		return;
	}
	if (++rd->resets > MS_MAX_RESETS) {
		ctrl_dead(rd, why);
		return;
	}
	rd->n_reset++;
	udi_debug_printf("megasas: controller reset: %s\n", why);
	rd->cstate = C_RESET;
	/* The frames and pages stay as they are: until the firmware is READY
	 * it may still use them. */
	for (i = 0; i < MS_NSLOT; i++)
		if (rd->slot[i].state == SL_HW)
			rd->slot[i].state = SL_RESUB;
	if (chip)
		chip_reset(rd);
	else
		bringup(rd);
}

static void
reset_done(ms_rdata_t *rd)
{
	ms_slot_t *s;
	udi_ubit8_t *f;
	int i;

	udi_debug_printf("megasas: reset done\n");
	rd->cstate = C_LIVE;
	for (i = 0; i < MS_NSLOT; i++) {
		s = &rd->slot[i];
		if (s->state != SL_RESUB)
			continue;
		if (s->want_abort) {
			slot_nak(rd, s, s->abort_status, 0);
		} else if (i >= rd->nslot || s->len > rd->max_bytes ||
			   rd->unit[s->unit].type != 0 ||
			   s->retries++ >= MS_MAX_RETRIES) {
			/* repeating it could do harm, or did no good */
			slot_nak(rd, s, UDI_SCSI_STAT_ABORTED_HD_BUS_RESET, 0);
		} else {
			f = frame_va(rd, i);
			f[FR_STATUS] = MFI_STAT_PENDING;
			f[FR_SCSI_STATUS] = 0;
			f[FR_SENSE_LEN] = SLOT_SENSE_LEN;
			udi_memset(f + SLOT_SENSE, 0, SLOT_SENSE_LEN);
			s->context = (((s->context >> 8) + 1) << 8) |
				     (udi_ubit32_t)i;
			put32(f + FR_CONTEXT, s->context);
			slot_post(rd, s);
		}
	}
	kick(rd);
	reg_flush(rd);
	stop_check(rd);
}

/*
 * The way out when the firmware cannot be shut down in good order.  It may
 * still own frames; in the READY state it has given up all of them.
 */
static void
halt(ms_rdata_t *rd)
{
	rd->queue_up = FALSE;
	rd->ctl_busy = FALSE;
	reg_restart(rd);
	if (rd->gone) {
		rd->step = S_DETACH;
		teardown(rd);
		return;
	}
	reg_write(rd, MFI_OMSK, 0xFFFFFFFFUL);
	reg_write(rd, MFI_IDB, MFI_IDB_READY | MFI_IDB_ABORT | MFI_IDB_MFIMODE);
	state_enter(rd, S_HALT, MS_HALT_MS);
	reg_read(rd, MFI_OSP0);
}

/* out of service until the unbind */
static void
ctrl_dead(ms_rdata_t *rd, const char *why)
{
	udi_status_t st = rd->gone ? UDI_SCSI_STAT_NOT_PRESENT :
		UDI_STAT_HW_PROBLEM;
	int i;

	udi_debug_printf("megasas: out of service: %s\n", why);
	rd->cstate = C_DEAD;
	rd->step = S_IDLE;
	rd->queue_up = FALSE;
	rd->ctl_busy = FALSE;
	reg_restart(rd);
	if (!rd->gone)
		reg_write(rd, MFI_OMSK, 0xFFFFFFFFUL);
	reg_flush(rd);
	wait_fail(rd, -1, st);
	for (i = 0; i < MS_NSLOT; i++)
		if (rd->slot[i].state == SL_HW || rd->slot[i].state == SL_RESUB)
			slot_nak(rd, &rd->slot[i], rd->slot[i].want_abort ?
				 rd->slot[i].abort_status : st, 0);
	stop_check(rd);
}

/* the bring-up, a reset or the shutdown failed */
static void
bringup_fail(ms_rdata_t *rd, const char *why)
{
	switch (rd->cstate) {
	case C_INIT:
		udi_debug_printf("megasas: bind failed: %s\n", why);
		halt(rd);
		return;
	case C_RESET:
		if (!rd->gone && ++rd->resets <= MS_MAX_RESETS && rd->gen2) {
			udi_debug_printf("megasas: reset failed: %s\n", why);
			chip_reset(rd);
			return;
		}
		ctrl_dead(rd, why);
		return;
	case C_STOP:
		udi_debug_printf("megasas: shutdown: %s\n", why);
		halt(rd);
		return;
	default:
		return;
	}
}

/* ---- the tick --------------------------------------------------------------------------------- */

static void
tick_live(ms_rdata_t *rd)
{
	ms_slot_t *s;
	int i;

	for (i = 0; i < MS_NSLOT; i++) {
		s = &rd->slot[i];
		if (s->state != SL_HW || !reached(rd, s->deadline))
			continue;
		if (s->abort_sent) {
			ctrl_reset(rd, "a command cannot be aborted", FALSE);
			return;
		}
		if (!s->want_abort) {
			rd->n_timeout++;
			udi_debug_printf("megasas: command 0x%02x timed out\n",
					 (unsigned)s->io->cdb_ptr[0]);
			slot_abort(rd, s, UDI_STAT_TIMEOUT);
		}
	}
	abort_pump(rd);
	if (reached(rd, rd->next_poll)) {
		rd->next_poll = after(rd, MS_HEALTH_MS);
		reg_read(rd, MFI_OSP0);
	}
}

static void
tick(void *context, udi_ubit32_t nmissed)
{
	ms_rdata_t *rd = context;
	udi_ubit8_t st;

	rd->ticks += 1 + nmissed;
	switch (rd->step) {
	case S_STATE:
	case S_HALT:
		reg_read(rd, MFI_OSP0);
		return;
	case S_FWINIT:
		st = *(volatile udi_ubit8_t *)(frame_va(rd, MS_CTL) + FR_STATUS);
		if (st == MFI_STAT_OK) {
			fw_operational(rd);
		} else if (st != MFI_STAT_PENDING) {
			udi_debug_printf("megasas: INIT: status 0x%02x\n",
					 (unsigned)st);
			bringup_fail(rd, "INIT refused");
		} else if (reached(rd, rd->deadline))
			bringup_fail(rd, "INIT timed out");
		return;
	case S_UNLOCK:
	case S_CHIP:
		if (reached(rd, rd->next_poll)) {
			rd->next_poll = after(rd, MS_RESET_POLL_MS);
			reg_read(rd, MFI_DIAG);
		}
		return;
	default:
		break;
	}
	drain(rd);
	if (rd->ctl_busy && reached(rd, rd->ctl_deadline)) {
		ctrl_reset(rd, "the firmware does not answer", FALSE);
		return;
	}
	if (rd->cstate == C_LIVE)
		tick_live(rd);
}

/* ---- interrupts -------------------------------------------------------------------------------- */

static void
ms_intr_event_ind(udi_intr_event_cb_t *cb, udi_ubit8_t flags)
{
	ms_rdata_t *rd = UDI_GCB(cb)->context;

	(void)flags;
	rd->n_intr++;
	if ((cb->intr_result & MFI_INTR_STATE) && rd->cstate == C_LIVE)
		reg_read(rd, MFI_OSP0);
	udi_intr_event_rdy(cb);
	drain(rd);
}

static void
ms_intr_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

/* ---- udi_scsi HD ops ----------------------------------------------------------------------------- */

static void
ms_scsi_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

static void
ms_scsi_bind_req(udi_scsi_bind_cb_t *cb, udi_ubit16_t bind_flags,
		 udi_ubit16_t queue_depth, udi_ubit16_t max_sense_len,
		 udi_ubit16_t aen_buf_size)
{
	ms_chan_t *ch = UDI_GCB(cb)->context;
	ms_rdata_t *rd = ch->rd;

	(void)bind_flags;
	(void)queue_depth;
	(void)aen_buf_size;
	cb->events = 0;			/* none is ever sent */
	if (ch->child_ID >= rd->nunit || rd->unbind_mgmt != NULL ||
	    rd->unit[ch->child_ID].bound) {
		udi_scsi_bind_ack(cb, 0, UDI_STAT_CANNOT_BIND);
		return;
	}
	rd->unit[ch->child_ID].bound = TRUE;
	rd->unit[ch->child_ID].max_sense = max_sense_len;
	/* what a timeout may take on top: the abort */
	udi_scsi_bind_ack(cb, MS_ABORT_MS, UDI_OK);
}

static void
ms_scsi_unbind_req(udi_scsi_bind_cb_t *cb)
{
	ms_chan_t *ch = UDI_GCB(cb)->context;
	ms_rdata_t *rd = ch->rd;
	ms_unit_t *u = &rd->unit[ch->child_ID];

	u->bound = FALSE;
	wait_fail(rd, (int)ch->child_ID, UDI_STAT_TERMINATED);
	if (u->active == 0) {
		udi_scsi_unbind_ack(cb);
		return;
	}
	u->unbind_cb = cb;		/* slot_free() acks */
	unit_abort(rd, ch->child_ID, UDI_STAT_TERMINATED);
}

static void
ms_scsi_io_req(udi_scsi_io_cb_t *cb)
{
	ms_chan_t *ch = UDI_GCB(cb)->context;
	ms_rdata_t *rd = ch->rd;

	if (rd->gone || !rd->unit[ch->child_ID].bound) {
		udi_scsi_io_nak(cb, UDI_SCSI_STAT_NOT_PRESENT, 0, UDI_OK, NULL);
		return;
	}
	if (rd->cstate == C_DEAD) {
		udi_scsi_io_nak(cb, UDI_STAT_HW_PROBLEM, 0, UDI_OK, NULL);
		return;
	}
	if (rd->wait_n == MS_NWAIT) {
		udi_scsi_io_nak(cb, UDI_STAT_RESOURCE_UNAVAIL, 0, UDI_OK, NULL);
		return;
	}
	rd->wait[(rd->wait_head + rd->wait_n) % MS_NWAIT] = cb;
	rd->wait_n++;
	kick(rd);
}

/* MFI can abort commands.  It has no resets of single targets. */
static void
ms_scsi_ctl_req(udi_scsi_ctl_cb_t *cb)
{
	ms_chan_t *ch = UDI_GCB(cb)->context;
	ms_rdata_t *rd = ch->rd;
	ms_unit_t *u = &rd->unit[ch->child_ID];

	if (cb->ctrl_func != UDI_SCSI_CTL_ABORT_TASK_SET &&
	    cb->ctrl_func != UDI_SCSI_CTL_CLEAR_TASK_SET) {
		udi_scsi_ctl_ack(cb, UDI_STAT_NOT_SUPPORTED);
		return;
	}
	if (u->ctl_cb != NULL) {
		udi_scsi_ctl_ack(cb, UDI_SCSI_CTL_STAT_FAILED);
		return;
	}
	wait_fail(rd, (int)ch->child_ID, UDI_SCSI_STAT_HD_ABORTED);
	if (u->active == 0) {
		udi_scsi_ctl_ack(cb, UDI_OK);
		return;
	}
	u->ctl_cb = cb;			/* slot_free() acks */
	unit_abort(rd, ch->child_ID, UDI_SCSI_STAT_HD_ABORTED);
}

static void
ms_scsi_event_res(udi_scsi_event_cb_t *cb)
{
	udi_cb_free(UDI_GCB(cb));
}

/* ---- enumeration ------------------------------------------------------------------------------------ */

static void
attr32(udi_instance_attr_list_t *a, const char *name, udi_ubit32_t v)
{
	udi_strcpy(a->attr_name, name);
	UDI_ATTR32_SET(a->attr_value, v);
	a->attr_length = sizeof (udi_ubit32_t);
	a->attr_type = UDI_ATTR_UBIT32;
}

static void
attr_str(udi_instance_attr_list_t *a, const char *name, const void *s,
	 udi_ubit8_t n)
{
	n = trimmed(s, n);
	udi_strcpy(a->attr_name, name);
	udi_memcpy(a->attr_value, s, n);
	a->attr_value[n] = 0;
	a->attr_length = (udi_ubit8_t)(n + 1);
	a->attr_type = UDI_ATTR_STRING;
}

static void
enum_unit(ms_rdata_t *rd, udi_enumerate_cb_t *cb, udi_ubit8_t n)
{
	const ms_unit_t *u = &rd->unit[n];
	udi_instance_attr_list_t *a = cb->attr_list;
	char where[16], id[40];

	udi_snprintf(where, sizeof where, "%s%u.%u", u->pd ? "pd" : "ld",
		     (unsigned)u->target, (unsigned)u->lun);
	udi_snprintf(id, sizeof id, "%s-%s", rd->serial, where);
	attr32(a++, "scsi_bus", u->pd);	/* LD and PD numbers overlap */
	attr32(a++, "scsi_target", u->target);
	udi_strcpy(a->attr_name, "scsi_lun");
	udi_memset(a->attr_value, 0, 8);
	a->attr_value[1] = u->lun;
	a->attr_length = 8;
	a->attr_type = UDI_ATTR_ARRAY8;
	a++;
	attr32(a++, "scsi_dev_type", u->type);
	attr32(a++, "scsi_dev_pqual", 0);
	attr_str(a++, "scsi_vendor_id", u->inq + 8, 8);
	attr_str(a++, "scsi_product_id", u->inq + 16, 16);
	attr_str(a++, "scsi_product_rev", u->inq + 32, 4);
	attr_str(a++, "identifier", id, (udi_ubit8_t)udi_strlen(id));
	attr_str(a++, "address_locator", where, (udi_ubit8_t)udi_strlen(where));
	cb->attr_valid_length = (udi_ubit8_t)(a - cb->attr_list);
	cb->child_ID = n;
	udi_enumerate_ack(cb, UDI_ENUMERATE_OK, MS_OPS_SCSI);
}

static void
ms_enumerate_req(udi_enumerate_cb_t *cb, udi_ubit8_t level)
{
	ms_rdata_t *rd = UDI_GCB(cb)->context;

	switch (level) {
	case UDI_ENUMERATE_START:
	case UDI_ENUMERATE_START_RESCAN:
		rd->enum_i = 0;
		/* FALLTHROUGH */
	case UDI_ENUMERATE_NEXT:
		if (rd->enum_i < rd->nunit && rd->unbind_mgmt == NULL)
			enum_unit(rd, cb, rd->enum_i++);
		else
			udi_enumerate_ack(cb, UDI_ENUMERATE_DONE, 0);
		return;
	case UDI_ENUMERATE_NEW:
		if (rd->enum_new != NULL)
			break;
		rd->enum_new = cb;	/* the firmware's events are not used */
		return;
	case UDI_ENUMERATE_RELEASE:
		udi_enumerate_ack(cb, UDI_ENUMERATE_RELEASED, 0);
		return;
	default:
		break;
	}
	udi_enumerate_ack(cb, UDI_ENUMERATE_FAILED, 0);
}

/* ---- unbind -------------------------------------------------------------------------------------------- */

static void
shutdown_done(ms_rdata_t *rd, udi_ubit8_t status)
{
	udi_debug_printf("megasas: controller shut down, status 0x%02x\n",
			 (unsigned)status);
	rd->queue_up = FALSE;
	reg_restart(rd);		/* an older read must not count */
	reg_write(rd, MFI_OMSK, 0xFFFFFFFFUL);
	rd->step = S_MASKED;
	reg_read(rd, MFI_OMSK);		/* posts the write */
}

/* A write cache may take long to reach the disks. */
static void
stop_dcmd(ms_rdata_t *rd, udi_ubit32_t opcode, udi_ubit32_t mbox,
	  ms_ctl_done_t *done)
{
	ctl_dcmd(rd, opcode, mbox, 0, done);
	rd->ctl_deadline = after(rd, MS_FLUSH_MS);
}

static void
flush_done(ms_rdata_t *rd, udi_ubit8_t status)
{
	if (status != MFI_STAT_OK)
		udi_debug_printf("megasas: cache flush: status 0x%02x\n",
				 (unsigned)status);
	stop_dcmd(rd, DCMD_CTRL_SHUTDOWN, 0, shutdown_done);
}

/* begin the shutdown when nothing is in progress any more */
static void
stop_check(ms_rdata_t *rd)
{
	int i;

	if (rd->unbind_mgmt == NULL ||
	    (rd->cstate != C_LIVE && rd->cstate != C_DEAD) || rd->ctl_busy)
		return;
	for (i = 0; i < MS_NSLOT; i++)
		if (rd->slot[i].state != SL_FREE)
			return;
	if (rd->cstate == C_DEAD) {
		rd->cstate = C_STOP;
		halt(rd);
		return;
	}
	rd->cstate = C_STOP;
	stop_dcmd(rd, DCMD_CTRL_CACHE_FLUSH, MBOX_FLUSH_ALL, flush_done);
}

static void
ms_devmgmt_req(udi_mgmt_cb_t *cb, udi_ubit8_t op, udi_ubit8_t parent_id)
{
	ms_rdata_t *rd = UDI_GCB(cb)->context;
	udi_enumerate_cb_t *e = rd->enum_new;

	(void)parent_id;
	if (op != UDI_DMGMT_UNBIND || rd->unbind_mgmt != NULL ||
	    !rd->bind_done) {
		udi_devmgmt_ack(cb, 0, UDI_OK);
		return;
	}
	rd->unbind_mgmt = cb;
	rd->enum_new = NULL;
	if (e != NULL)
		udi_enumerate_ack(e, UDI_ENUMERATE_FAILED, 0);
	stop_check(rd);
}

static void
free_all(ms_rdata_t *rd)
{
	int i;

	for (i = 0; rd->dma != NULL && i < MS_NDMA; i++)
		if (rd->dma[i].dmah != UDI_NULL_DMA_HANDLE)
			udi_dma_free(rd->dma[i].dmah);
	if (rd->dma != NULL)
		udi_mem_free(rd->dma);
	rd->dma = NULL;
	if (rd->slot != NULL)
		udi_mem_free(rd->slot);
	rd->slot = NULL;
	if (rd->unit != NULL)
		udi_mem_free(rd->unit);
	rd->unit = NULL;
	for (i = 0; i < 2; i++) {
		if (rd->batch[i].mem != NULL)
			udi_mem_free(rd->batch[i].mem);
		rd->batch[i].mem = NULL;
	}
	if (rd->have_path)
		udi_buf_path_free(rd->buf_path);
	rd->have_path = FALSE;
	if (rd->regs != UDI_NULL_PIO_HANDLE)
		udi_pio_unmap(rd->regs);
	/* (after the attach it is the bridge's) */
	if (rd->isr != UDI_NULL_PIO_HANDLE)
		udi_pio_unmap(rd->isr);
	rd->regs = rd->isr = UDI_NULL_PIO_HANDLE;
	if (rd->have_constraints)
		udi_dma_constraints_free(rd->constraints);
	rd->have_constraints = FALSE;
	if (rd->reg_gcb != NULL)
		udi_cb_free(rd->reg_gcb);
	if (rd->tick_gcb != NULL)
		udi_cb_free(rd->tick_gcb);
	rd->reg_gcb = rd->tick_gcb = NULL;
	/* a region's end closes its bind channels only */
	if (rd->intr_channel != UDI_NULL_CHANNEL)
		udi_channel_close(rd->intr_channel);
	rd->intr_channel = UDI_NULL_CHANNEL;
	if (rd->bus_cb != NULL)
		udi_cb_free(rd->bus_cb);
	rd->bus_cb = NULL;
}

/* all off: free everything and answer the UNBIND, or fail the bind */
static void
teardown_finish(ms_rdata_t *rd)
{
	udi_mgmt_cb_t *m = rd->unbind_mgmt;
	udi_cb_t *a = rd->active_cb;

	if (rd->reg_busy) {
		rd->teardown_wait = TRUE;	/* reg_done() calls again */
		return;
	}
	free_all(rd);
	rd->cstate = C_DOWN;
	rd->step = S_IDLE;
	rd->unbind_mgmt = NULL;
	rd->active_cb = NULL;
	if (m != NULL) {
		udi_debug_printf("megasas: unbound: %u commands, %u interrupts, "
				 "%u errors, %u timeouts, %u resets\n",
				 (unsigned)rd->n_cmd, (unsigned)rd->n_intr,
				 (unsigned)rd->n_error, (unsigned)rd->n_timeout,
				 (unsigned)rd->n_reset);
		udi_devmgmt_ack(m, 0, UDI_OK);
	} else if (a != NULL)
		udi_channel_event_complete(UDI_MCB(a, udi_channel_event_cb_t),
					   UDI_STAT_CANNOT_BIND);
}

static void detach_cb_got(udi_cb_t *gcb, udi_cb_t *new_cb);

/* the tick, the interrupt, the bus, then the memory */
static void
teardown(ms_rdata_t *rd)
{
	if (rd->tick_on) {
		udi_timer_cancel(rd->tick_gcb);
		rd->tick_on = FALSE;
	}
	if (rd->intr_attached) {
		udi_cb_alloc(detach_cb_got, rd->bus_cb, MS_CB_INTR_DETACH,
			     rd->bus_cb->channel);
		return;
	}
	if (rd->bus_bound) {
		rd->step = S_UNBIND;
		rd->bus_bound = FALSE;
		udi_bus_unbind_req(UDI_MCB(rd->bus_cb, udi_bus_bind_cb_t));
		return;
	}
	teardown_finish(rd);
}

static void
detach_cb_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	udi_intr_detach_cb_t *d = UDI_MCB(new_cb, udi_intr_detach_cb_t);

	new_cb->context = gcb->context;
	d->interrupt_idx = 0;
	udi_intr_detach_req(d);
}

static void
ms_intr_detach_ack(udi_intr_detach_cb_t *cb)
{
	ms_rdata_t *rd = UDI_GCB(cb)->context;

	udi_cb_free(UDI_GCB(cb));
	rd->intr_attached = FALSE;
	teardown(rd);
}

static void
ms_bus_unbind_ack(udi_bus_bind_cb_t *cb)
{
	ms_rdata_t *rd = UDI_GCB(cb)->context;

	if (rd->step == S_UNBIND)
		teardown_finish(rd);
}

/* a resource is missing: nothing has been said to the controller yet */
static void
bind_fail(ms_rdata_t *rd, const char *why)
{
	udi_debug_printf("megasas: bind failed: %s\n", why);
	rd->step = S_DETACH;
	teardown(rd);
}

/* ---- management --------------------------------------------------------------------------------------- */

static void
ms_usage_ind(udi_usage_cb_t *cb, udi_ubit8_t level)
{
	(void)level;
	udi_usage_res(cb);
}

static void
ms_final_cleanup_req(udi_mgmt_cb_t *cb)
{
	udi_final_cleanup_ack(cb);
}

/* ---- bind: attributes, memory, bus, handles, DMA, interrupt ------------------------------------------- */

static void attr_got(udi_cb_t *gcb, udi_instance_attr_type_t type,
		     udi_size_t len);
static void mem_got(udi_cb_t *gcb, void *mem);
static void gcb_got(udi_cb_t *gcb, udi_cb_t *new_cb);
static void path_got(udi_cb_t *gcb, udi_buf_path_t path);
static void regs_got(udi_cb_t *gcb, udi_pio_handle_t h);
static void isr_got(udi_cb_t *gcb, udi_pio_handle_t h);
static void constraints_got(udi_cb_t *gcb, udi_dma_constraints_t c,
			    udi_status_t st);
static void dma_got(udi_cb_t *gcb, udi_dma_handle_t h, void *mem,
		    udi_size_t gap, udi_boolean_t single, udi_scgth_t *sg,
		    udi_boolean_t must_swap);
static void channel_got(udi_cb_t *gcb, udi_channel_t ch);
static void attach_cb_got(udi_cb_t *gcb, udi_cb_t *new_cb);
static void event_cb_got(udi_cb_t *gcb, udi_cb_t *new_cb);

static const char *const bind_attrs[] = { "pci_device_id", "%megasas_writes" };

static void
ms_bus_channel_event_ind(udi_channel_event_cb_t *cb)
{
	ms_rdata_t *rd = UDI_GCB(cb)->context;

	if (cb->event != UDI_CHANNEL_BOUND) {
		udi_channel_event_complete(cb, UDI_OK);
		return;
	}
	rd->active_cb = UDI_GCB(cb);
	rd->regs = rd->isr = UDI_NULL_PIO_HANDLE;
	rd->intr_channel = UDI_NULL_CHANNEL;
	rd->init_i = 0;
	udi_instance_attr_get(attr_got, UDI_GCB(cb), bind_attrs[0], 0, rd->attr,
			      sizeof rd->attr);
}

static udi_size_t
mem_size(udi_ubit8_t i)
{
	switch (i) {
	case 0:
		return MS_NSLOT * sizeof (ms_slot_t);
	case 1:
		return MS_NUNIT * sizeof (ms_unit_t);
	case 2:
		return MS_NDMA * sizeof (ms_dma_t);
	default:
		return MS_NREG * 3 * sizeof (udi_ubit32_t);
	}
}

static void
attr_got(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t len)
{
	ms_rdata_t *rd = gcb->context;

	if (rd->init_i++ == 0) {
		rd->gen2 = type == UDI_ATTR_UBIT32 && len == 4 &&
			UDI_ATTR32_GET(rd->attr) == PCI_ID_SAS2108;
		udi_instance_attr_get(attr_got, gcb, bind_attrs[1], 0, rd->attr,
				      sizeof rd->attr);
		return;
	}
	rd->attr_writes = (type == UDI_ATTR_UBIT32 && len == 4 &&
			   UDI_ATTR32_GET(rd->attr) != 0) ||
		(type == UDI_ATTR_BOOLEAN && len >= 1 && rd->attr[0] != 0);
	rd->init_i = 0;
	udi_mem_alloc(mem_got, gcb, mem_size(0), 0);
}

static void
mem_got(udi_cb_t *gcb, void *mem)
{
	ms_rdata_t *rd = gcb->context;
	int i;

	switch (rd->init_i++) {
	case 0:
		rd->slot = mem;
		break;
	case 1:
		rd->unit = mem;
		break;
	case 2:
		rd->dma = mem;
		for (i = 0; i < MS_NDMA; i++)
			rd->dma[i].dmah = UDI_NULL_DMA_HANDLE;
		break;
	case 3:
		rd->batch[0].mem = mem;
		break;
	default:
		rd->batch[1].mem = mem;
		udi_bus_bind_req(UDI_MCB(UDI_MCB(gcb, udi_channel_event_cb_t)->
					 params.parent_bound.bind_cb,
					 udi_bus_bind_cb_t));
		return;
	}
	udi_mem_alloc(mem_got, gcb, mem_size(rd->init_i),
		      rd->init_i > 2 ? UDI_MEM_MOVABLE : 0);
}

static void
ms_bus_bind_ack(udi_bus_bind_cb_t *cb, udi_dma_constraints_t constraints,
		udi_ubit8_t endianness, udi_status_t st)
{
	ms_rdata_t *rd = UDI_GCB(cb)->context;

	(void)endianness;
	rd->bus_cb = UDI_GCB(cb);
	rd->constraints = constraints;
	rd->have_constraints = TRUE;
	if (st != UDI_OK) {
		bind_fail(rd, "bus");
		return;
	}
	rd->bus_bound = TRUE;
	udi_cb_alloc(gcb_got, rd->bus_cb, MS_CB_GCB, UDI_NULL_CHANNEL);
}

static void
gcb_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	ms_rdata_t *rd = gcb->context;

	new_cb->context = rd;
	if (rd->reg_gcb == NULL) {
		rd->reg_gcb = new_cb;
		udi_cb_alloc(gcb_got, gcb, MS_CB_GCB, UDI_NULL_CHANNEL);
		return;
	}
	rd->tick_gcb = new_cb;
	udi_buf_path_alloc(path_got, gcb);
}

static void
path_got(udi_cb_t *gcb, udi_buf_path_t path)
{
	ms_rdata_t *rd = gcb->context;

	rd->buf_path = path;
	rd->have_path = TRUE;
	udi_pio_map(regs_got, gcb, rd->gen2 ? UDI_PCI_BAR_1 : UDI_PCI_BAR_0, 0,
		    MFI_REG_LEN, reg_list, NELEM(reg_list),
		    UDI_PIO_LITTLE_ENDIAN, 0, 0);
}

static void
regs_got(udi_cb_t *gcb, udi_pio_handle_t h)
{
	ms_rdata_t *rd = gcb->context;

	rd->regs = h;
	udi_pio_map(isr_got, gcb, rd->gen2 ? UDI_PCI_BAR_1 : UDI_PCI_BAR_0, 0,
		    MFI_REG_LEN, rd->gen2 ? isr_gen2 : isr_gen1,
		    (udi_ubit16_t)(rd->gen2 ? NELEM(isr_gen2) : NELEM(isr_gen1)),
		    UDI_PIO_LITTLE_ENDIAN, 0, 0);
}

static void
isr_got(udi_cb_t *gcb, udi_pio_handle_t h)
{
	ms_rdata_t *rd = gcb->context;
	static const udi_dma_constraints_attr_spec_t attrs[] = {
		/* the inbound queue port and 32-bit scatter lists */
		{ UDI_DMA_ADDRESSABLE_BITS, 32 },
		{ UDI_DMA_SCGTH_MAX_ELEMENTS, 1 },
		{ UDI_DMA_SCGTH_FORMAT, UDI_SCGTH_32 | UDI_SCGTH_DRIVER_MAPPED },
		{ UDI_DMA_ELEMENT_ALIGNMENT_BITS, 12 },
		{ UDI_DMA_ELEMENT_LENGTH_BITS, 13 }	/* MS_MAX_DMA */
	};

	rd->isr = h;
	udi_dma_constraints_attr_set(constraints_got, gcb, rd->constraints,
				     attrs, NELEM(attrs), 0);
}

static void
dma_alloc(ms_rdata_t *rd, udi_cb_t *gcb)
{
	udi_dma_mem_alloc(dma_got, gcb, rd->constraints,
			  UDI_DMA_IN | UDI_DMA_OUT | UDI_DMA_LITTLE_ENDIAN, 1,
			  rd->init_i == DB_INFO ? MS_MAX_DMA : MS_PAGE, 0);
}

static void
constraints_got(udi_cb_t *gcb, udi_dma_constraints_t c, udi_status_t st)
{
	ms_rdata_t *rd = gcb->context;

	rd->constraints = c;
	if (st != UDI_OK) {
		bind_fail(rd, "DMA constraints");
		return;
	}
	rd->init_i = 0;
	dma_alloc(rd, gcb);
}

/* keep a DMA block; FALSE if the controller cannot use it */
static udi_boolean_t
dma_keep(ms_rdata_t *rd, int i, udi_dma_handle_t h, void *mem,
	 udi_boolean_t single, const udi_scgth_t *sg, udi_ubit32_t len)
{
	ms_dma_t *d = &rd->dma[i];

	d->dmah = h;
	if (mem == NULL || !single || sg->scgth_num_elements != 1 ||
	    !(sg->scgth_format & UDI_SCGTH_32) ||
	    sg->scgth_elements.el32p[0].block_length < len ||
	    (sg->scgth_elements.el32p[0].block_busaddr & (MS_PAGE - 1)) != 0)
		return FALSE;
	d->va = mem;
	d->bus = sg->scgth_elements.el32p[0].block_busaddr;
	return TRUE;
}

static void
dma_got(udi_cb_t *gcb, udi_dma_handle_t h, void *mem, udi_size_t gap,
	udi_boolean_t single, udi_scgth_t *sg, udi_boolean_t must_swap)
{
	ms_rdata_t *rd = gcb->context;
	udi_ubit8_t i = rd->init_i;

	(void)gap;
	(void)must_swap;		/* all accesses are by byte */
	if (!dma_keep(rd, i, h, mem, single, sg,
		      i == DB_INFO ? MS_MAX_DMA : MS_PAGE)) {
		bind_fail(rd, "DMA memory");
		return;
	}
	if (++rd->init_i < DB_REPLY) {
		dma_alloc(rd, gcb);
		return;
	}
	for (i = 0; i < MS_NDATA; i++)
		rd->pgfree[i / 32] |= 1UL << (i % 32);
	rd->npgfree = MS_NDATA;
	udi_channel_spawn(channel_got, gcb, gcb->channel, 0, MS_OPS_IRQ, rd);
}

/* the reply queue, whose size only the firmware knows */
static void
reply_got(udi_cb_t *gcb, udi_dma_handle_t h, void *mem, udi_size_t gap,
	  udi_boolean_t single, udi_scgth_t *sg, udi_boolean_t must_swap)
{
	ms_rdata_t *rd = gcb->context;

	(void)gap;
	(void)must_swap;
	if (!dma_keep(rd, DB_REPLY, h, mem, single, sg, rd->nreply * 4U)) {
		bringup_fail(rd, "DMA memory");
		return;
	}
	rd->reply_alloc = rd->nreply;
	fw_init(rd);
}

static void
channel_got(udi_cb_t *gcb, udi_channel_t ch)
{
	ms_rdata_t *rd = gcb->context;

	rd->intr_channel = ch;
	udi_cb_alloc(attach_cb_got, gcb, MS_CB_INTR_ATTACH, gcb->channel);
}

static void
attach_cb_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	ms_rdata_t *rd = gcb->context;
	udi_intr_attach_cb_t *a = UDI_MCB(new_cb, udi_intr_attach_cb_t);

	new_cb->context = rd;
	a->interrupt_idx = 0;
	a->min_event_pend = 2;
	a->preprocessing_handle = rd->isr;
	rd->isr = UDI_NULL_PIO_HANDLE;
	udi_intr_attach_req(a);
}

static void
ms_intr_attach_ack(udi_intr_attach_cb_t *cb, udi_status_t st)
{
	ms_rdata_t *rd = UDI_GCB(cb)->context;

	udi_cb_free(UDI_GCB(cb));
	if (st != UDI_OK) {
		/* With nobody to clear the doorbell, the line would stay
		 * asserted for others. */
		bind_fail(rd, "interrupt");
		return;
	}
	rd->intr_attached = TRUE;
	rd->init_i = 0;
	udi_cb_alloc(event_cb_got, rd->bus_cb, MS_CB_INTR_EVENT,
		     rd->intr_channel);
}

static void
event_cb_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	ms_rdata_t *rd = gcb->context;
	udi_time_t t;

	new_cb->context = rd;
	udi_intr_event_rdy(UDI_MCB(new_cb, udi_intr_event_cb_t));
	if (++rd->init_i < MS_NEVENT) {
		udi_cb_alloc(event_cb_got, gcb, MS_CB_INTR_EVENT,
			     rd->intr_channel);
		return;
	}
	t.seconds = 0;
	t.nanoseconds = MS_TICK_MS * 1000000UL;
	rd->tick_on = TRUE;
	udi_timer_start_repeating(tick, rd->tick_gcb, t);
	rd->cstate = C_INIT;
	bringup(rd);
}

static void
bind_complete(ms_rdata_t *rd)
{
	udi_cb_t *a = rd->active_cb;

	udi_debug_printf("megasas: %s ready, %u device%s\n",
			 rd->gen2 ? "SAS2108" : "SAS1078", (unsigned)rd->nunit,
			 rd->nunit == 1 ? "" : "s");
	rd->bind_done = TRUE;
	rd->cstate = C_LIVE;
	rd->active_cb = NULL;
	rd->next_poll = after(rd, MS_HEALTH_MS);
	udi_channel_event_complete(UDI_MCB(a, udi_channel_event_cb_t), UDI_OK);
}

/* ---- init tables ---------------------------------------------------------------------------------------- */

static udi_mgmt_ops_t ms_mgmt_ops = {
	ms_usage_ind,
	ms_enumerate_req,
	ms_devmgmt_req,
	ms_final_cleanup_req
};

static udi_bus_device_ops_t ms_bus_ops = {
	ms_bus_channel_event_ind,
	ms_bus_bind_ack,
	ms_bus_unbind_ack,
	ms_intr_attach_ack,
	ms_intr_detach_ack
};

static udi_intr_handler_ops_t ms_intr_ops = {
	ms_intr_channel_event_ind,
	ms_intr_event_ind
};

static udi_scsi_hd_ops_t ms_scsi_ops = {
	ms_scsi_channel_event_ind,
	ms_scsi_bind_req,
	ms_scsi_unbind_req,
	ms_scsi_io_req,
	ms_scsi_ctl_req,
	ms_scsi_event_res
};

static const udi_ubit8_t ms_flags[8] = { 0 };

static udi_primary_init_t ms_primary_init = {
	&ms_mgmt_ops,
	ms_flags,
	0,			/* mgmt scratch */
	MS_N_ATTR,		/* enumeration attr list length */
	sizeof (ms_rdata_t),
	0,
	0
};

static udi_ops_init_t ms_ops_init_list[] = {
	{ MS_OPS_BUS, MS_META_BUS, UDI_BUS_DEVICE_OPS_NUM, 0,
	  (udi_ops_vector_t *)&ms_bus_ops, ms_flags },
	{ MS_OPS_SCSI, MS_META_SCSI, UDI_SCSI_HD_OPS_NUM, sizeof (ms_chan_t),
	  (udi_ops_vector_t *)&ms_scsi_ops, ms_flags },
	{ MS_OPS_IRQ, MS_META_BUS, UDI_BUS_INTR_HANDLER_OPS_NUM, 0,
	  (udi_ops_vector_t *)&ms_intr_ops, ms_flags },
	{ 0, 0, 0, 0, NULL, NULL }
};

static udi_cb_init_t ms_cb_init_list[] = {
	{ MS_CB_BUS_BIND, MS_META_BUS, UDI_BUS_BIND_CB_NUM, 0, 0, NULL },
	{ MS_CB_INTR_ATTACH, MS_META_BUS, UDI_BUS_INTR_ATTACH_CB_NUM, 0, 0,
	  NULL },
	{ MS_CB_INTR_EVENT, MS_META_BUS, UDI_BUS_INTR_EVENT_CB_NUM, 0, 0,
	  NULL },
	{ MS_CB_INTR_DETACH, MS_META_BUS, UDI_BUS_INTR_DETACH_CB_NUM, 0, 0,
	  NULL },
	{ 0, 0, 0, 0, 0, NULL }
};

static udi_gcb_init_t ms_gcb_init_list[] = {
	{ MS_CB_GCB, 0 },
	{ 0, 0 }
};

udi_init_t udi_init_info = {
	&ms_primary_init,
	NULL,
	ms_ops_init_list,
	ms_cb_init_list,
	ms_gcb_init_list,
	NULL
};
