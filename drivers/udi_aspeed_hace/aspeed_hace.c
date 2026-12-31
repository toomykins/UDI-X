/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_aspeed_hace/aspeed_hace.c -- UDI driver for the hash half of
 * the Hash and Crypto Engine in ASPEED's management controllers. A udi_gio
 * provider (hash_gio.h). See PROVENANCE.md. One region, strict C90.
 *
 * The engine takes the address of a message in memory, its length, the address
 * for the digest, and a command. It does the padding itself and raises an
 * interrupt when it has written the digest. The AST2600 and the AST1030 can
 * also collect a message from a list of pieces.
 *
 * Messages are copied into one block of DMA memory: the digest, the list, and
 * then the message. The queue is that of common/gio, so there is one request
 * at a time.
 *
 * Nothing can stop the engine, and writing its command register always starts
 * it. So the driver never reuses or frees the memory while the engine is busy.
 */

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_GIO_VERSION		0x101
#define UDI_X_PLATFORM_VERSION	0x091
#include <udi.h>
#include <udi_physio.h>
#include <udi_x_platform.h>
#include "../common/gio/gio_children.h"
#include "hash_gio.h"

#define META_BUS	1
#define META_GIO	2

#define OPS_BUS		1
#define OPS_GIO		2
#define OPS_INTR	3

#define CB_BUS_BIND	1
#define CB_INTR_ATTACH	2
#define CB_INTR_EVENT	3
#define CB_INTR_DETACH	4
#define CB_GCB		5

/* registers, 32 bits wide */
#define R_STATUS	0x1C
#define  ST_BUSY	0x0001		/* the hash engine */
#define  ST_DONE	0x0200		/* the same; cleared by writing it */
#define  ST_ALL_DONE	0xB200		/* and the other engines */
#define R_SOURCE	0x20
#define R_DIGEST	0x24
#define R_LENGTH	0x2C
#define R_COMMAND	0x30
#define  CMD_MD5_LE	0x00000004UL	/* byte order of the digest */
#define  CMD_SHA_BE	0x00000008UL
#define  CMD_SHA1	0x00000020UL
#define  CMD_SHA224	0x00000040UL
#define  CMD_SHA256	0x00000050UL
#define  CMD_SHA512	0x00000060UL
#define  CMD_INTR	0x00000200UL
#define  CMD_SHA384	0x00000460UL
#define  CMD_LIST	0x00040000UL
#define REG_SIZE	0x34

/* an entry of the list: length, address, both little-endian */
#define LIST_ENTRY	8
#define LIST_LAST	0x80000000UL	/* in the length */

/* the DMA memory */
#define AREA_DIGEST	0
#define AREA_LIST	256		/* away from the digest's cache line */
#define AREA_MESSAGE	512
#define AREA_SIZE	(AREA_MESSAGE + HASH_GIO_MAX_MESSAGE)
#define PIECES		((AREA_MESSAGE - AREA_LIST) / LIST_ENTRY)

/*
 * ASPEED's engine does about 12 MB/s, so 64 KiB take 6 ms. A timer looks at it
 * in case an interrupt got lost, and gives up after LIMIT times.
 */
#define PERIOD_MS	20
#define LIMIT		25

#define EVENT_CBS	2

/* ---- PIO ------------------------------------------------------------------- */

/* words of the trans memory */
#define M_SOURCE	0	/* in */
#define M_DIGEST	1	/* in */
#define M_LENGTH	2	/* in */
#define M_COMMAND	3	/* in */
#define M_STATUS	4	/* out */
#define M_KEPT		5	/* out, two */
#define M_WORDS		7

#define B2	UDI_PIO_2BYTE
#define B4	UDI_PIO_4BYTE
#define R0	UDI_PIO_R0
#define R1	UDI_PIO_R1
#define R6	UDI_PIO_R6
#define IMM(r, v)	{ UDI_PIO_LOAD_IMM + (r), B2, (v) }
#define ANDI(r, v)	{ UDI_PIO_AND_IMM + (r), B4, (v) }
#define SHL(r, n)	{ UDI_PIO_SHIFT_LEFT + (r), B4, (n) }
#define ORR(r, s)	{ UDI_PIO_OR + (r), B4, (s) }
#define LABEL(n)	{ UDI_PIO_LABEL, 0, (n) }
#define BR(n)		{ UDI_PIO_BRANCH, 0, (n) }
#define SKIPNZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_NZ }
#define SKIPZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_Z }
#define ENDI(v)		{ UDI_PIO_END_IMM, B2, (v) }
#define IN(r, reg)	{ UDI_PIO_IN + UDI_PIO_DIRECT + (r), B4, (reg) }
#define OUT(r, reg)	{ UDI_PIO_OUT + UDI_PIO_DIRECT + (r), B4, (reg) }
#define SET(reg, v)	IMM(R1, v), OUT(R1, reg)
/* CPU register <- word, word <- CPU register. R6 is the address. */
#define LOAD(r, w)	IMM(R6, (w) * 4), { UDI_PIO_LOAD + UDI_PIO_MEM + R6, B4, (r) }
#define STORE(w, r)	IMM(R6, (w) * 4), { UDI_PIO_STORE + UDI_PIO_MEM + R6, B4, (r) }
#define PUT(reg, w)	LOAD(R1, w), OUT(R1, reg)
#define GET(w, reg)	IN(R1, reg), STORE(w, R1)

#define L_PROBE		1
#define L_START		2
#define L_LOOK		3

/* Two patterns that every chip's address register can hold. */
#define PATTERN_A	0x0AA8
#define PATTERN_B	0x0550

static udi_pio_trans_t list[] = {
	/* Leave a busy engine alone. */
	LABEL(L_PROBE),
	GET(M_STATUS, R_STATUS),
	ANDI(R1, ST_BUSY), SKIPZ(R1), BR(9),
	SET(R_STATUS, ST_ALL_DONE),
	IMM(R0, PATTERN_A), SHL(R0, 16), IMM(R1, PATTERN_A), ORR(R0, R1),
	OUT(R0, R_SOURCE), GET(M_KEPT, R_SOURCE),
	IMM(R0, PATTERN_B), SHL(R0, 16), IMM(R1, PATTERN_B), ORR(R0, R1),
	OUT(R0, R_SOURCE), GET(M_KEPT + 1, R_SOURCE),
	LABEL(9),
	ENDI(0),

	LABEL(L_START),
	SET(R_STATUS, ST_DONE),
	PUT(R_SOURCE, M_SOURCE),
	PUT(R_DIGEST, M_DIGEST),
	PUT(R_LENGTH, M_LENGTH),
	PUT(R_COMMAND, M_COMMAND),
	ENDI(0),

	/* Leave ST_DONE to the next look as long as the engine is busy: looked()
	 * does not count it yet. */
	LABEL(L_LOOK),
	GET(M_STATUS, R_STATUS),
	ANDI(R1, ST_BUSY), SKIPZ(R1), BR(8),
	LOAD(R1, M_STATUS),
	ANDI(R1, ST_DONE), SKIPZ(R1), OUT(R1, R_STATUS),
	LABEL(8),
	ENDI(0)
};

/* Interrupt preprocessing: clear the status bit, or say that it was not us. */
static udi_pio_trans_t intr_list[] = {
	IMM(R0, UDI_INTR_NO_EVENT), IMM(R1, 0),
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, UDI_PIO_1BYTE, R0 },
	ENDI(0),
	LABEL(1), LABEL(2), LABEL(3),
	IN(R0, R_STATUS), ANDI(R0, ST_DONE), SKIPNZ(R0), BR(9),
	OUT(R0, R_STATUS),
	/* It must have arrived before the interrupt controller looks again. */
	IN(R1, R_STATUS),
	ENDI(0),
	LABEL(9),
	IMM(R0, UDI_INTR_UNCLAIMED), IMM(R1, 0),
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, UDI_PIO_1BYTE, R0 },
	ENDI(0)
};

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))

/* ---- chips and algorithms ------------------------------------------------------ */

#define OLD_ALGORITHMS	0x0F		/* MD5 to SHA-256 */
#define NEW_ALGORITHMS	0x3F

/* The engine reaches one memory and leaves out the upper address bits. */
typedef struct {
	const char	*compatible;
	udi_ubit32_t	base;		/* of that memory */
	udi_ubit32_t	mask;		/* bits of the address registers */
	udi_boolean_t	new;		/* with SHA-512 and lists */
} chip_t;

static const chip_t chips[] = {
	{ "aspeed,ast2400-hace", 0x40000000UL, 0x0FFFFFFFUL, FALSE },
	{ "aspeed,ast2500-hace", 0x80000000UL, 0x3FFFFFFFUL, FALSE },
	{ "aspeed,ast2600-hace", 0x80000000UL, 0x7FFFFFFFUL, TRUE },
	{ "aspeed,ast1030-hace", 0x00000000UL, 0x7FFFFFFFUL, TRUE }
};

static const struct {
	udi_ubit8_t	size;
	udi_ubit32_t	command;
} algorithms[HASH_GIO_ALGORITHMS] = {
	{ 16, CMD_MD5_LE },
	{ 20, CMD_SHA1 | CMD_SHA_BE },
	{ 28, CMD_SHA224 | CMD_SHA_BE },
	{ 32, CMD_SHA256 | CMD_SHA_BE },
	{ 48, CMD_SHA384 | CMD_SHA_BE },
	{ 64, CMD_SHA512 | CMD_SHA_BE }
};

/* The digests of the empty message. Nobody says what the engine does with a
 * length of 0, and the one in QEMU does nothing. */
static const udi_ubit8_t empty[HASH_GIO_ALGORITHMS][HASH_GIO_MAX_DIGEST] = {
	{ 0xd4, 0x1d, 0x8c, 0xd9, 0x8f, 0x00, 0xb2, 0x04, 0xe9, 0x80, 0x09, 0x98,
	  0xec, 0xf8, 0x42, 0x7e },
	{ 0xda, 0x39, 0xa3, 0xee, 0x5e, 0x6b, 0x4b, 0x0d, 0x32, 0x55, 0xbf, 0xef,
	  0x95, 0x60, 0x18, 0x90, 0xaf, 0xd8, 0x07, 0x09 },
	{ 0xd1, 0x4a, 0x02, 0x8c, 0x2a, 0x3a, 0x2b, 0xc9, 0x47, 0x61, 0x02, 0xbb,
	  0x28, 0x82, 0x34, 0xc4, 0x15, 0xa2, 0xb0, 0x1f, 0x82, 0x8e, 0xa6, 0x2a,
	  0xc5, 0xb3, 0xe4, 0x2f },
	{ 0xe3, 0xb0, 0xc4, 0x42, 0x98, 0xfc, 0x1c, 0x14, 0x9a, 0xfb, 0xf4, 0xc8,
	  0x99, 0x6f, 0xb9, 0x24, 0x27, 0xae, 0x41, 0xe4, 0x64, 0x9b, 0x93, 0x4c,
	  0xa4, 0x95, 0x99, 0x1b, 0x78, 0x52, 0xb8, 0x55 },
	{ 0x38, 0xb0, 0x60, 0xa7, 0x51, 0xac, 0x96, 0x38, 0x4c, 0xd9, 0x32, 0x7e,
	  0xb1, 0xb1, 0xe3, 0x6a, 0x21, 0xfd, 0xb7, 0x11, 0x14, 0xbe, 0x07, 0x43,
	  0x4c, 0x0c, 0xc7, 0xbf, 0x63, 0xf6, 0xe1, 0xda, 0x27, 0x4e, 0xde, 0xbf,
	  0xe7, 0x6f, 0x65, 0xfb, 0xd5, 0x1a, 0xd2, 0xf1, 0x48, 0x98, 0xb9, 0x5b },
	{ 0xcf, 0x83, 0xe1, 0x35, 0x7e, 0xef, 0xb8, 0xbd, 0xf1, 0x54, 0x28, 0x50,
	  0xd6, 0x6d, 0x80, 0x07, 0xd6, 0x20, 0xe4, 0x05, 0x0b, 0x57, 0x15, 0xdc,
	  0x83, 0xf4, 0xa9, 0x21, 0xd3, 0x6c, 0xe9, 0xce, 0x47, 0xd0, 0xd1, 0x3c,
	  0x5d, 0x85, 0xf2, 0xb0, 0xff, 0x83, 0x18, 0xd2, 0x87, 0x7e, 0xec, 0x2f,
	  0x63, 0xb9, 0x31, 0xbd, 0x47, 0x41, 0x7a, 0x81, 0xa5, 0x38, 0x32, 0x7a,
	  0xf9, 0x27, 0xda, 0x3e }
};

/* ---- state ------------------------------------------------------------------- */

/* the asynchronous service that uses io_gcb */
enum { IO_NONE, IO_PROBE, IO_SYNC_OUT, IO_START, IO_LOOK, IO_SYNC_IN };

/*
 * What the engine is doing. It starts only when IDLE. After a request that did
 * not end with an interrupt the driver waits for a period (SETTLE), because
 * the interrupt may still be on its way and must not count for the next one.
 * STUCK: it has timed out and is busy.
 */
enum { HW_IDLE, HW_RUN, HW_SETTLE, HW_STUCK };

typedef struct {
	udi_init_context_t init_context;

	udi_channel_event_cb_t *bound_cb;	/* until the bind completes */
	udi_cb_t	*bus_gcb;	/* the bus bind cb; NULL: not bound */
	udi_cb_t	*io_gcb, *timer_gcb;
	udi_dma_constraints_t constraints;
	udi_boolean_t	have_constraints;
	udi_pio_handle_t regs;
	udi_pio_handle_t intr_regs;	/* until the bridge takes it over */
	udi_ubit32_t	*w;		/* trans memory */
	udi_dma_handle_t dma;
	udi_boolean_t	have_dma;
	udi_ubit8_t	*area;
	udi_scgth_t	*pieces;	/* the same for the engine */
	udi_buf_path_t	path;
	udi_boolean_t	have_path;
	udi_channel_t	intr_channel;
	udi_boolean_t	intr_attached;
	udi_ubit8_t	n_event_cbs;

	udi_ubit8_t	attr[UDI_MAX_ATTR_SIZE];
	udi_ubit8_t	attr_i;
	const chip_t	*chip;

	gio_children_t	g;
	gio_child_t	child;

	int		io, hw;
	udi_boolean_t	timer_on;
	udi_ubit8_t	ticks;
	udi_boolean_t	done;		/* the interrupt came */
	udi_boolean_t	parked;		/* g.req waits for HW_IDLE */
	udi_ubit32_t	algorithm, length;	/* of g.req */
	udi_ubit8_t	reply[HASH_GIO_MAX_DIGEST];

	udi_mgmt_cb_t	*unbind;
	udi_ubit32_t	n_intr, n_late;
} rdata_t;

static void probed(rdata_t *rd, udi_status_t st);
static void leave(rdata_t *rd);

static void
put_le32(udi_ubit8_t *p, udi_ubit32_t v)
{
	p[0] = (udi_ubit8_t)v;
	p[1] = (udi_ubit8_t)(v >> 8);
	p[2] = (udi_ubit8_t)(v >> 16);
	p[3] = (udi_ubit8_t)(v >> 24);
}

/* ---- the timer and the registers ------------------------------------------------- */

static void looked(rdata_t *rd, udi_status_t st);
static void finish(rdata_t *rd, udi_boolean_t late);
static void fail(rdata_t *rd, udi_status_t st);
static void io(rdata_t *rd, int what, udi_index_t label);

static void tick(udi_cb_t *gcb);

static void
start_timer(rdata_t *rd)
{
	udi_time_t t;

	t.seconds = 0;
	t.nanoseconds = PERIOD_MS * 1000000UL;
	rd->timer_on = TRUE;
	udi_timer_start(tick, rd->timer_gcb, t);
}

static void
stop_timer(rdata_t *rd)
{
	if (rd->timer_on)
		udi_timer_cancel(rd->timer_gcb);
	rd->timer_on = FALSE;
}

static void
io_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	rdata_t *rd = gcb->context;
	int was = rd->io;

	(void)buf;
	(void)result;
	rd->io = IO_NONE;
	if (was == IO_PROBE)
		probed(rd, st);
	else if (was == IO_LOOK)
		looked(rd, st);
	else if (rd->done)			/* it was that quick */
		finish(rd, FALSE);
	else {
		if (st != UDI_OK) {
			/* Nobody knows whether it has started. */
			rd->hw = HW_SETTLE;
			start_timer(rd);
			fail(rd, UDI_STAT_HW_PROBLEM);
			return;
		}
		start_timer(rd);
	}
}

static void
io(rdata_t *rd, int what, udi_index_t label)
{
	udi_assert(rd->io == IO_NONE);
	rd->io = what;
	udi_pio_trans(io_done, rd->io_gcb, rd->regs, label, NULL, rd->w);
}

static void
tick(udi_cb_t *gcb)
{
	rdata_t *rd = gcb->context;

	rd->timer_on = FALSE;
	if (rd->bound_cb != NULL)
		io(rd, IO_PROBE, L_PROBE);
	else if (rd->io == IO_NONE)
		io(rd, IO_LOOK, L_LOOK);
	else
		start_timer(rd);
}

/* ---- requests ------------------------------------------------------------------------ */

/* Messages may be secret. */
static void
wipe(rdata_t *rd)
{
	udi_memset(rd->area, 0, AREA_MESSAGE + rd->length);
}

static void
fail(rdata_t *rd, udi_status_t st)
{
	wipe(rd);
	gio_children_done(&rd->g, st);
}

static void
digest_written(udi_cb_t *gcb, udi_buf_t *buf)
{
	rdata_t *rd = ((gio_child_chan_t *)gcb->context)->rdata;

	rd->g.req->data_buf = buf;
	gio_children_done(&rd->g, UDI_OK);
}

/* The digest goes behind the message. */
static void
answer(rdata_t *rd, const udi_ubit8_t *digest)
{
	udi_buf_write(digest_written, UDI_GCB(rd->g.req), digest,
		      algorithms[rd->algorithm].size, rd->g.req->data_buf, rd->length,
		      algorithms[rd->algorithm].size, rd->path);
}

static void
digest_synced(udi_cb_t *gcb)
{
	rdata_t *rd = gcb->context;
	udi_ubit8_t some = 0;
	int i;

	rd->io = IO_NONE;
	udi_memcpy(rd->reply, rd->area + AREA_DIGEST, sizeof rd->reply);
	for (i = 0; i < algorithms[rd->algorithm].size; i++)
		some |= rd->reply[i];
	if (some == 0) {
		/* As before it started: it has written elsewhere, or nothing. */
		udi_debug_printf("udi_aspeed_hace: the engine wrote no digest\n");
		fail(rd, UDI_STAT_HW_PROBLEM);
		return;
	}
	wipe(rd);
	answer(rd, rd->reply);
}

/* The engine has done its work. late: without an interrupt. */
static void
finish(rdata_t *rd, udi_boolean_t late)
{
	stop_timer(rd);
	rd->hw = HW_IDLE;
	if (late) {
		rd->n_late++;
		rd->hw = HW_SETTLE;
		start_timer(rd);
	}
	rd->io = IO_SYNC_IN;
	udi_dma_sync(digest_synced, rd->io_gcb, rd->dma, AREA_DIGEST,
		     HASH_GIO_MAX_DIGEST, UDI_DMA_IN);
}

static void
message_synced(udi_cb_t *gcb)
{
	rdata_t *rd = gcb->context;

	rd->io = IO_NONE;
	rd->done = FALSE;
	rd->ticks = 0;
	rd->hw = HW_RUN;
	io(rd, IO_START, L_START);
}

/* Describe the message to the engine piece by piece. */
static void
fill_list(rdata_t *rd)
{
	const udi_scgth_element_32_t *el = rd->pieces->scgth_elements.el32p;
	udi_ubit8_t *p = rd->area + AREA_LIST;
	udi_ubit32_t skip = AREA_MESSAGE, left = rd->length, n;

	/* The first piece is longer than skip, and all are long enough for left. */
	for (; left != 0; el++, p += LIST_ENTRY, skip = 0) {
		n = el->block_length - skip;
		if (n > left)
			n = left;
		left -= n;
		put_le32(p, left == 0 ? n | LIST_LAST : n);
		put_le32(p + 4, el->block_busaddr + skip);
	}
}

static void
begin(rdata_t *rd)
{
	udi_ubit32_t bus = rd->pieces->scgth_elements.el32p[0].block_busaddr;

	udi_memset(rd->area, 0, AREA_MESSAGE);
	udi_buf_read(rd->g.req->data_buf, 0, rd->length, rd->area + AREA_MESSAGE);
	rd->w[M_COMMAND] = algorithms[rd->algorithm].command | CMD_INTR;
	rd->w[M_SOURCE] = bus + AREA_MESSAGE;
	if (rd->chip->new) {
		fill_list(rd);
		rd->w[M_COMMAND] |= CMD_LIST;
		rd->w[M_SOURCE] = bus + AREA_LIST;
	}
	rd->w[M_DIGEST] = bus + AREA_DIGEST;
	rd->w[M_LENGTH] = rd->length;
	rd->io = IO_SYNC_OUT;
	udi_dma_sync(message_synced, rd->io_gcb, rd->dma, 0, AREA_MESSAGE + rd->length,
		     UDI_DMA_OUT);
}

static udi_ubit32_t
offered(rdata_t *rd)
{
	return rd->chip->new ? NEW_ALGORITHMS : OLD_ALGORITHMS;
}

gio_children_t *
gio_children_of(void *rdata)
{
	return &((rdata_t *)rdata)->g;
}

void
gio_children_start(void *rdata)
{
	rdata_t *rd = rdata;
	udi_gio_xfer_cb_t *cb = rd->g.req;
	udi_gio_rw_params_t *params = cb->tr_params;
	udi_size_t len = cb->data_buf != NULL ? cb->data_buf->buf_size : 0;

	if (cb->op == HASH_GIO_OP_INFO) {
		if (len != HASH_GIO_INFO_SIZE || params->offset_hi != 0) {
			gio_children_done(&rd->g, UDI_STAT_NOT_UNDERSTOOD);
			return;
		}
		udi_memset(rd->reply, 0, HASH_GIO_INFO_SIZE);
		put_le32(rd->reply, HASH_GIO_VERSION);
		put_le32(rd->reply + 4, offered(rd));
		put_le32(rd->reply + 8, HASH_GIO_MAX_MESSAGE);
		gio_children_reply(&rd->g, rd->reply, HASH_GIO_INFO_SIZE, rd->path);
		return;
	}
	rd->algorithm = params->offset_lo;
	if (cb->op != HASH_GIO_OP_DIGEST || rd->algorithm >= HASH_GIO_ALGORITHMS ||
	    !(offered(rd) >> rd->algorithm & 1)) {
		gio_children_done(&rd->g, UDI_STAT_NOT_SUPPORTED);
		return;
	}
	if (params->offset_hi != 0 || len < algorithms[rd->algorithm].size ||
	    len - algorithms[rd->algorithm].size > HASH_GIO_MAX_MESSAGE) {
		gio_children_done(&rd->g, UDI_STAT_NOT_UNDERSTOOD);
		return;
	}
	rd->length = (udi_ubit32_t)len - algorithms[rd->algorithm].size;
	if (rd->length == 0)
		answer(rd, empty[rd->algorithm]);
	else if (rd->hw == HW_STUCK)
		gio_children_done(&rd->g, UDI_STAT_NOT_RESPONDING);
	else if (rd->hw == HW_SETTLE)
		rd->parked = TRUE;		/* looked() goes on */
	else
		begin(rd);
}

/* ---- the engine without an interrupt ------------------------------------------------------ */

static void
look_at_running(rdata_t *rd, udi_boolean_t busy, udi_boolean_t done)
{
	if (rd->done)			/* the interrupt came after all */
		finish(rd, FALSE);
	else if (done)
		finish(rd, TRUE);
	else if (++rd->ticks < LIMIT)
		start_timer(rd);
	else {
		udi_debug_printf("udi_aspeed_hace: %u bytes timed out, status %08x\n",
				 (unsigned)rd->length, (unsigned)rd->w[M_STATUS]);
		rd->hw = busy ? HW_STUCK : HW_SETTLE;
		start_timer(rd);
		fail(rd, UDI_STAT_TIMEOUT);
	}
}

/* The timer has read the status. It also cleared ST_DONE, unless busy. */
static void
looked(rdata_t *rd, udi_status_t st)
{
	udi_ubit32_t status = rd->w[M_STATUS];
	udi_boolean_t busy = st != UDI_OK || (status & ST_BUSY) != 0;
	udi_boolean_t parked = rd->parked;

	if (rd->hw == HW_RUN) {
		look_at_running(rd, busy, !busy && (status & ST_DONE) != 0);
		return;
	}
	rd->parked = FALSE;
	if (busy) {
		rd->hw = HW_STUCK;
		rd->ticks += rd->unbind != NULL;
		start_timer(rd);
		if (parked)
			fail(rd, UDI_STAT_NOT_RESPONDING);
	} else if (rd->hw == HW_STUCK) {
		udi_debug_printf("udi_aspeed_hace: the engine works again\n");
		rd->hw = HW_SETTLE;
		start_timer(rd);
	} else {
		rd->hw = HW_IDLE;
		if (parked)
			begin(rd);
	}
	if (rd->unbind != NULL)
		leave(rd);
}

/* ---- interrupts ---------------------------------------------------------------------- */

static void
intr_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

static void
intr_event_ind(udi_intr_event_cb_t *cb, udi_ubit8_t flags)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	(void)flags;
	udi_intr_event_rdy(cb);
	rd->n_intr++;
	if (rd->hw != HW_RUN || rd->done)	/* too late */
		return;
	rd->done = TRUE;
	if (rd->io == IO_NONE)
		finish(rd, FALSE);
}

/* ---- bind, in the order of the functions ------------------------------------------------ */

static void
bind_fail(rdata_t *rd, const char *why, udi_status_t st)
{
	udi_channel_event_cb_t *cb = rd->bound_cb;

	/* The management agent unbinds next, which releases everything. */
	udi_debug_printf("udi_aspeed_hace: bind failed: %s\n", why);
	rd->bound_cb = NULL;
	udi_channel_event_complete(cb, st);
}

static void
bus_channel_event_ind(udi_channel_event_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	if (cb->event != UDI_CHANNEL_BOUND) {
		udi_channel_event_complete(cb, UDI_OK);
		return;
	}
	rd->bound_cb = cb;
	rd->regs = rd->intr_regs = UDI_NULL_PIO_HANDLE;
	rd->intr_channel = UDI_NULL_CHANNEL;
	rd->g.child = &rd->child;
	rd->g.n = 1;
	rd->g.size_lo = HASH_GIO_MAX_MESSAGE;
	rd->g.only = GIO_CHILDREN_ANY;
	udi_bus_bind_req(UDI_MCB(cb->params.parent_bound.bind_cb, udi_bus_bind_cb_t));
}

static void
got_path(udi_cb_t *gcb, udi_buf_path_t path)
{
	rdata_t *rd = gcb->context;
	udi_channel_event_cb_t *cb = rd->bound_cb;

	rd->path = path;
	rd->have_path = TRUE;
	udi_debug_printf("udi_aspeed_hace: %s, memory in %u piece(s)\n",
			 rd->chip->compatible, (unsigned)rd->pieces->scgth_num_elements);
	rd->g.open = TRUE;
	rd->bound_cb = NULL;
	udi_channel_event_complete(cb, UDI_OK);
}

static void
got_event_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;

	new_cb->context = rd;
	udi_intr_event_rdy(UDI_MCB(new_cb, udi_intr_event_cb_t));
	if (++rd->n_event_cbs < EVENT_CBS) {
		udi_cb_alloc(got_event_cb, gcb, CB_INTR_EVENT, rd->intr_channel);
		return;
	}
	udi_buf_path_alloc(got_path, gcb);
}

static void
intr_attach_ack(udi_intr_attach_cb_t *cb, udi_status_t st)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	if (st != UDI_OK) {
		rd->intr_regs = cb->preprocessing_handle;	/* still ours */
		udi_cb_free(UDI_GCB(cb));
		bind_fail(rd, "no interrupt", st);
		return;
	}
	udi_cb_free(UDI_GCB(cb));
	rd->intr_attached = TRUE;
	udi_cb_alloc(got_event_cb, rd->bus_gcb, CB_INTR_EVENT, rd->intr_channel);
}

static void
got_attach(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;
	udi_intr_attach_cb_t *a = UDI_MCB(new_cb, udi_intr_attach_cb_t);

	new_cb->context = rd;
	a->interrupt_idx = 0;
	a->min_event_pend = EVENT_CBS;
	a->preprocessing_handle = rd->intr_regs;
	rd->intr_regs = UDI_NULL_PIO_HANDLE;
	udi_intr_attach_req(a);
}

static void
got_intr_channel(udi_cb_t *gcb, udi_channel_t channel)
{
	rdata_t *rd = gcb->context;

	rd->intr_channel = channel;
	udi_cb_alloc(got_attach, gcb, CB_INTR_ATTACH, rd->bus_gcb->channel);
}

static void
intr_mapped(udi_cb_t *gcb, udi_pio_handle_t h)
{
	rdata_t *rd = gcb->context;

	if (UDI_HANDLE_IS_NULL(h, udi_pio_handle_t)) {
		bind_fail(rd, "no registers", UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	rd->intr_regs = h;
	udi_channel_spawn(got_intr_channel, gcb, gcb->channel, 0, OPS_INTR, rd);
}

/* Whether the memory is as begin() and the engine need it. */
static udi_boolean_t
usable(rdata_t *rd)
{
	const udi_scgth_element_32_t *el = rd->pieces->scgth_elements.el32p;
	udi_ubit32_t outside = ~rd->chip->mask, sum = 0, i, last;

	if (!(rd->pieces->scgth_format & UDI_SCGTH_32) ||
	    rd->pieces->scgth_num_elements == 0 ||
	    rd->pieces->scgth_num_elements > (rd->chip->new ? PIECES : 1) ||
	    el[0].block_length <= AREA_MESSAGE)
		return FALSE;
	for (i = 0; i < rd->pieces->scgth_num_elements && sum < AREA_SIZE; i++) {
		if (el[i].block_length == 0 || el[i].block_length > AREA_SIZE ||
		    el[i].block_busaddr % 8 != 0)
			return FALSE;
		last = el[i].block_busaddr + (el[i].block_length - 1);
		if ((el[i].block_busaddr & outside) != rd->chip->base ||
		    (last & outside) != rd->chip->base)
			return FALSE;
		sum += el[i].block_length;
	}
	return sum >= AREA_SIZE;
}

static void
got_dma(udi_cb_t *gcb, udi_dma_handle_t h, void *mem, udi_size_t gap,
	udi_boolean_t single, udi_scgth_t *pieces, udi_boolean_t must_swap)
{
	rdata_t *rd = gcb->context;

	(void)gap;
	(void)single;
	(void)must_swap;
	rd->dma = h;
	rd->have_dma = TRUE;
	rd->area = mem;
	rd->pieces = pieces;
	if (mem == NULL || !usable(rd)) {
		bind_fail(rd, "no memory that the engine reaches",
			  UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	udi_pio_map(intr_mapped, gcb, 0, 0, REG_SIZE, intr_list, NELEM(intr_list),
		    UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER, 0, 0);
}

static void
got_constraints(udi_cb_t *gcb, udi_dma_constraints_t c, udi_status_t st)
{
	rdata_t *rd = gcb->context;

	rd->constraints = c;
	rd->have_constraints = TRUE;
	if (st != UDI_OK) {
		bind_fail(rd, "DMA constraints", st);
		return;
	}
	udi_dma_mem_alloc(got_dma, gcb, c, UDI_DMA_OUT | UDI_DMA_IN | UDI_DMA_NEVERSWAP,
			  1, AREA_SIZE, 0);
}

static void
set_constraints(rdata_t *rd)
{
	/* A page or more, with the digest and the list in the first one. With
	 * a list, nobody has to find 64 KiB in one piece. */
	static const udi_dma_constraints_attr_spec_t one[] = {
		{ UDI_DMA_ADDRESSABLE_BITS, 32 },
		{ UDI_DMA_SCGTH_FORMAT, UDI_SCGTH_32 | UDI_SCGTH_DRIVER_MAPPED },
		{ UDI_DMA_ELEMENT_ALIGNMENT_BITS, 12 },
		{ UDI_DMA_SCGTH_MAX_ELEMENTS, 1 }
	}, many[] = {
		{ UDI_DMA_ADDRESSABLE_BITS, 32 },
		{ UDI_DMA_SCGTH_FORMAT, UDI_SCGTH_32 | UDI_SCGTH_DRIVER_MAPPED },
		{ UDI_DMA_ELEMENT_ALIGNMENT_BITS, 12 },
		{ UDI_DMA_SCGTH_MAX_ELEMENTS, PIECES },
		{ UDI_DMA_ELEMENT_LENGTH_BITS, 12 }
	};

	rd->have_constraints = FALSE;		/* attr_set consumes them */
	udi_dma_constraints_attr_set(got_constraints, rd->bus_gcb, rd->constraints,
				     rd->chip->new ? many : one,
				     rd->chip->new ? NELEM(many) : NELEM(one), 0);
}

static void
probed(rdata_t *rd, udi_status_t st)
{
	const udi_ubit32_t *w = rd->w;

	if (st != UDI_OK) {
		bind_fail(rd, "access failed", UDI_STAT_CANNOT_BIND);
		return;
	}
	if (w[M_STATUS] & ST_BUSY) {		/* the firmware's last request */
		if (++rd->ticks < LIMIT)
			start_timer(rd);
		else
			bind_fail(rd, "always busy", UDI_STAT_CANNOT_BIND);
		return;
	}
	if (w[M_KEPT] != (PATTERN_A * 0x10000UL | PATTERN_A) ||
	    w[M_KEPT + 1] != (PATTERN_B * 0x10000UL | PATTERN_B)) {
		/* An engine in reset or without a clock ignores what is written. */
		udi_debug_printf("udi_aspeed_hace: address register %08x %08x\n",
				 (unsigned)w[M_KEPT], (unsigned)w[M_KEPT + 1]);
		bind_fail(rd, "no working engine", UDI_STAT_CANNOT_BIND);
		return;
	}
	set_constraints(rd);
}

static void
regs_mapped(udi_cb_t *gcb, udi_pio_handle_t h)
{
	rdata_t *rd = gcb->context;

	if (UDI_HANDLE_IS_NULL(h, udi_pio_handle_t)) {
		bind_fail(rd, "no registers", UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	rd->regs = h;
	io(rd, IO_PROBE, L_PROBE);
}

static const char *const compatible_names[UDI_X_PLAT_MAX_COMPATIBLE] = {
	"compatible", "compatible1", "compatible2", "compatible3", "compatible4",
	"compatible5", "compatible6", "compatible7"
};

static void
got_compatible(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t length)
{
	rdata_t *rd = gcb->context;
	unsigned i;

	if (type != UDI_ATTR_STRING || length == 0)
		rd->attr[0] = 0;
	rd->attr[sizeof rd->attr - 1] = 0;
	for (i = 0; i < NELEM(chips); i++)
		if (udi_strcmp((const char *)rd->attr, chips[i].compatible) == 0) {
			rd->chip = &chips[i];
			udi_pio_map(regs_mapped, gcb, 0, 0, REG_SIZE, list,
				    NELEM(list), UDI_PIO_LITTLE_ENDIAN |
				    UDI_PIO_STRICTORDER, 0, 0);
			return;
		}
	if (++rd->attr_i == UDI_X_PLAT_MAX_COMPATIBLE) {
		bind_fail(rd, "unknown chip", UDI_STAT_CANNOT_BIND);
		return;
	}
	udi_instance_attr_get(got_compatible, gcb, compatible_names[rd->attr_i], 0,
			      rd->attr, sizeof rd->attr);
}

static void
got_words(udi_cb_t *gcb, void *mem)
{
	rdata_t *rd = gcb->context;

	rd->w = mem;
	udi_instance_attr_get(got_compatible, gcb, compatible_names[0], 0, rd->attr,
			      sizeof rd->attr);
}

static void
got_gcb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;

	new_cb->context = rd;
	if (rd->io_gcb == NULL) {
		rd->io_gcb = new_cb;
		udi_cb_alloc(got_gcb, gcb, CB_GCB, UDI_NULL_CHANNEL);
		return;
	}
	rd->timer_gcb = new_cb;
	udi_mem_alloc(got_words, gcb, M_WORDS * sizeof (udi_ubit32_t), UDI_MEM_MOVABLE);
}

static void
bus_bind_ack(udi_bus_bind_cb_t *cb, udi_dma_constraints_t constraints,
	     udi_ubit8_t endianness, udi_status_t st)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	(void)endianness;
	if (st != UDI_OK) {
		udi_cb_free(UDI_GCB(cb));
		bind_fail(rd, "no bus", st);
		return;
	}
	rd->bus_gcb = UDI_GCB(cb);
	rd->constraints = constraints;
	rd->have_constraints = TRUE;
	udi_cb_alloc(got_gcb, rd->bus_gcb, CB_GCB, UDI_NULL_CHANNEL);
}

/* ---- unbind ---------------------------------------------------------------------------------- */

static void
got_detach(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	udi_intr_detach_cb_t *d = UDI_MCB(new_cb, udi_intr_detach_cb_t);

	new_cb->context = gcb->context;
	d->interrupt_idx = 0;
	udi_intr_detach_req(d);
}

static void
intr_detach_ack(udi_intr_detach_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	udi_cb_free(UDI_GCB(cb));
	rd->intr_attached = FALSE;
	leave(rd);
}

/* The client has gone. Go too, when the engine is idle or after LIMIT periods. */
static void
leave(rdata_t *rd)
{
	if (rd->hw != HW_IDLE && !(rd->hw == HW_STUCK && rd->ticks >= LIMIT))
		return;			/* looked() comes back */
	stop_timer(rd);
	if (rd->intr_attached)
		udi_cb_alloc(got_detach, rd->bus_gcb, CB_INTR_DETACH,
			     rd->bus_gcb->channel);
	else
		udi_bus_unbind_req(UDI_MCB(rd->bus_gcb, udi_bus_bind_cb_t));
}

static void
bus_unbind_ack(udi_bus_bind_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_mgmt_cb_t *mgmt = rd->unbind;

	/* The environment closes only bind channels by itself. */
	if (rd->intr_channel != UDI_NULL_CHANNEL)
		udi_channel_close(rd->intr_channel);
	if (rd->have_path)
		udi_buf_path_free(rd->path);
	udi_pio_unmap(rd->regs);
	udi_pio_unmap(rd->intr_regs);
	if (rd->hw == HW_STUCK)
		udi_debug_printf("udi_aspeed_hace: the engine is still busy, its memory is lost\n");
	else if (rd->have_dma)
		udi_dma_free(rd->dma);
	if (rd->w != NULL)
		udi_mem_free(rd->w);
	if (rd->have_constraints)
		udi_dma_constraints_free(rd->constraints);
	if (rd->io_gcb != NULL)
		udi_cb_free(rd->io_gcb);
	if (rd->timer_gcb != NULL)
		udi_cb_free(rd->timer_gcb);
	udi_cb_free(UDI_GCB(cb));
	rd->bus_gcb = NULL;
	rd->unbind = NULL;
	udi_debug_printf("udi_aspeed_hace: unbound after %u interrupts, %u missed\n",
			 (unsigned)rd->n_intr, (unsigned)rd->n_late);
	udi_devmgmt_ack(mgmt, 0, UDI_OK);
}

/* ---- management -------------------------------------------------------------------------------- */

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
	udi_instance_attr_list_t *a;

	switch (level) {
	case UDI_ENUMERATE_START:
	case UDI_ENUMERATE_START_RESCAN:
		if (!rd->g.open)
			break;
		a = gio_children_string(cb->attr_list, "gio_type", HASH_GIO_TYPE);
		(void)gio_children_string(a, "address_locator", "0");
		cb->attr_valid_length = 2;
		cb->child_ID = 0;
		udi_enumerate_ack(cb, UDI_ENUMERATE_OK, OPS_GIO);
		return;
	case UDI_ENUMERATE_NEXT:
		break;
	case UDI_ENUMERATE_RELEASE:
		udi_enumerate_ack(cb, UDI_ENUMERATE_RELEASED, 0);
		return;
	default:			/* the one child never changes */
		udi_enumerate_ack(cb, UDI_ENUMERATE_FAILED, 0);
		return;
	}
	udi_enumerate_ack(cb, UDI_ENUMERATE_DONE, 0);
}

static void
devmgmt_req(udi_mgmt_cb_t *cb, udi_ubit8_t op, udi_ubit8_t parent_id)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	(void)parent_id;
	if (op != UDI_DMGMT_UNBIND || rd->bus_gcb == NULL || rd->unbind != NULL) {
		udi_devmgmt_ack(cb, 0, UDI_OK);
		return;
	}
	rd->g.open = FALSE;
	rd->unbind = cb;
	rd->ticks = 0;
	leave(rd);
}

static void
final_cleanup_req(udi_mgmt_cb_t *cb)
{
	udi_final_cleanup_ack(cb);
}

/* ---- init tables ------------------------------------------------------------------------------- */

static udi_mgmt_ops_t mgmt_ops = {
	usage_ind, enumerate_req, devmgmt_req, final_cleanup_req
};
static udi_bus_device_ops_t bus_ops = {
	bus_channel_event_ind, bus_bind_ack, bus_unbind_ack, intr_attach_ack,
	intr_detach_ack
};
static udi_intr_handler_ops_t intr_ops = {
	intr_channel_event_ind, intr_event_ind
};

static const udi_ubit8_t op_flags[8] = { 0 };

static udi_primary_init_t primary_init = {
	&mgmt_ops, op_flags, 0, 2, sizeof (rdata_t), 0, 0
};
static udi_ops_init_t ops_init_list[] = {
	{ OPS_BUS, META_BUS, UDI_BUS_DEVICE_OPS_NUM, 0,
	  (udi_ops_vector_t *)&bus_ops, op_flags },
	GIO_CHILDREN_OPS(OPS_GIO, META_GIO, op_flags),
	{ OPS_INTR, META_BUS, UDI_BUS_INTR_HANDLER_OPS_NUM, 0,
	  (udi_ops_vector_t *)&intr_ops, op_flags },
	{ 0 }
};
static udi_cb_init_t cb_init_list[] = {
	{ CB_BUS_BIND, META_BUS, UDI_BUS_BIND_CB_NUM, 0, 0, NULL },
	{ CB_INTR_ATTACH, META_BUS, UDI_BUS_INTR_ATTACH_CB_NUM, 0, 0, NULL },
	{ CB_INTR_EVENT, META_BUS, UDI_BUS_INTR_EVENT_CB_NUM, 0, 0, NULL },
	{ CB_INTR_DETACH, META_BUS, UDI_BUS_INTR_DETACH_CB_NUM, 0, 0, NULL },
	{ 0 }
};
static udi_gcb_init_t gcb_init_list[] = {
	{ CB_GCB, 0 },
	{ 0 }
};

udi_init_t udi_init_info = {
	&primary_init, NULL, ops_init_list, cb_init_list, gcb_init_list, NULL
};
