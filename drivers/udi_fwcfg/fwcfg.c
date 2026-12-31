/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_fwcfg/fwcfg.c -- UDI driver for QEMU's firmware configuration
 * device, a udi_gio provider (fwcfg_gio.h). Written from QEMU's
 * docs/specs/fw_cfg.rst, vmcoreinfo.rst and vmgenid.rst. See PROVENANCE.md.
 * One region, strict C90.
 *
 * The device holds numbered items. Item 0x19 is a directory that gives some of
 * them the names and sizes of files. The selector register picks an item and
 * the data register returns it byte by byte. With the DMA interface, a
 * descriptor in memory does the same for a block, and only that can write.
 * There is no interrupt: QEMU finishes before the register write returns. The
 * driver still looks and polls, as the specification asks.
 *
 * Everything is one state machine on one control block. A step starts at most
 * one asynchronous service and names the step that follows it. run() calls
 * the steps in a loop, so that services which call back at once do not nest.
 */

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_PCI_VERSION		0x101
#define UDI_GIO_VERSION		0x101
#include <udi.h>
#include <udi_physio.h>
#include <udi_pci.h>
#include "../common/gio/gio_children.h"
#include "fwcfg_gio.h"

#define META_BUS	1
#define META_GIO	2

#define OPS_BUS		1
#define OPS_GIO		2

#define CB_BUS_BIND	1

/* items */
#define KEY_SIGNATURE	0x0000
#define KEY_FEATURES	0x0001
#define  FEATURE_DMA	0x2
#define KEY_DIRECTORY	0x0019
#define KEY_FILES	0x0020		/* the first file */
#define KEY_WRITE	0x4000		/* historical, for writes to the data register */
#define KEY_MAX		0xFFFF
#define MAX_FILES	0x3FE0UL	/* keys up to 0x3FFF */

/* The directory: a 32-bit count, then entries. All numbers are big-endian. */
#define DIR_HEADER	4
#define DIR_SIZE	0
#define DIR_KEY		4
#define DIR_NAME	8
#define DIR_ENTRY	64

#define VMCI_SIZE	16		/* etc/vmcoreinfo, little-endian */
#define VMCI_HOST	0		/* 16 bits: formats that the host takes */
#define VMCI_GUEST	2		/* 16 bits: the format of the note */
#define VMCI_LENGTH	4
#define VMCI_ADDR	8		/* 64 bits */
#define  VMCI_ELF	1
#define NOTE_HEADER	12		/* of an ELF note, for 32 and 64 bits */

#define GUID_OFFSET	40		/* in etc/vmgenid_guid */

/* The DMA descriptor, big-endian */
#define D_CONTROL	0
#define  CTL_ERROR	0x01
#define  CTL_READ	0x02
#define  CTL_SKIP	0x04
#define  CTL_SELECT	0x08		/* the item in the upper 16 bits */
#define  CTL_WRITE	0x10
#define D_LENGTH	4
#define D_ADDR		8		/* 64 bits */
#define AREA_DATA	16		/* data after the descriptor */
#define AREA_SIZE	UDI_DMA_MIN_ALLOC_LIMIT

#define SIG_HIGH	0x51454D55UL	/* "QEMU" */
#define SIG_LOW		0x20434647UL	/* " CFG" */

#define PIO_CHUNK	1024		/* bytes in one trans list */
#define DMA_CHUNK	(AREA_SIZE - AREA_DATA)
#define SPREE		64		/* chunks before others get a turn */
#define POLL_NS		1000000UL
#define POLLS		1000

/* children */
#define CHILD_ITEMS	0
#define CHILD_VMCI	1
#define CHILD_GENID	2
#define CHILDREN	3

/* ---- PIO ------------------------------------------------------------------- */

/* The trans memory: words, then PIO_CHUNK bytes of data. */
#define M_KEY		0	/* or the upper half of the DMA address */
#define M_SKIP		1	/* or the lower */
#define M_COUNT		2
#define M_JUNK		3
#define M_DATA		4
#define MEM_SIZE	(M_DATA * 4 + PIO_CHUNK)

#define B1	UDI_PIO_1BYTE
#define B2	UDI_PIO_2BYTE
#define B4	UDI_PIO_4BYTE
#define R0	UDI_PIO_R0
#define R1	UDI_PIO_R1
#define R2	UDI_PIO_R2
#define R3	UDI_PIO_R3
#define R6	UDI_PIO_R6
#define IMM(r, v)	{ UDI_PIO_LOAD_IMM + (r), B2, (v) }
#define LABEL(n)	{ UDI_PIO_LABEL, 0, (n) }
#define ENDI(v)		{ UDI_PIO_END_IMM, B2, (v) }
#define GETM(r, w)	IMM(R6, (w) * 4), { UDI_PIO_LOAD + UDI_PIO_MEM + R6, B4, (r) }
#define PUTM(w, r)	IMM(R6, (w) * 4), { UDI_PIO_STORE + UDI_PIO_MEM + R6, B4, (r) }
#define OUT(r, size, reg) { UDI_PIO_OUT + UDI_PIO_DIRECT + (r), (size), (reg) }
/* R3 bytes from the register at R2 to the memory at R1, or all to one byte */
#define BYTES(stride)	{ UDI_PIO_REP_IN_IND, B1, \
			  UDI_PIO_REP_ARGS(UDI_PIO_MEM, R1, stride, R2, 0, R3) }

#define L_PROBE		1	/* items 0 and 1, four bytes each */
#define L_SELECT	2	/* select M_KEY and go on with L_NEXT */
#define L_NEXT		3	/* drop M_SKIP bytes and read M_COUNT */

/* The ports and the memory-mapped registers differ in their order. */
#define REG_LIST(sel, data) { \
	LABEL(L_PROBE), \
	IMM(R2, data), IMM(R3, 4), \
	IMM(R0, KEY_SIGNATURE), OUT(R0, B2, sel), IMM(R1, M_DATA * 4), BYTES(1), \
	IMM(R0, KEY_FEATURES), OUT(R0, B2, sel), IMM(R1, M_DATA * 4 + 4), BYTES(1), \
	ENDI(0), \
	LABEL(L_SELECT), \
	GETM(R0, M_KEY), OUT(R0, B2, sel), \
	LABEL(L_NEXT), \
	IMM(R2, data), \
	IMM(R1, M_JUNK * 4), GETM(R3, M_SKIP), BYTES(0), \
	IMM(R1, M_DATA * 4), GETM(R3, M_COUNT), BYTES(1), \
	ENDI(0) \
}

#define PORT_SIZE	2	/* the selector is little-endian here */
#define PORT_DMA	4
#define MMIO_SIZE	10	/* and big-endian here */
#define MMIO_DMA	16
static udi_pio_trans_t port_list[] = REG_LIST(0, 1);
static udi_pio_trans_t mmio_list[] = REG_LIST(8, 0);

/* The DMA address register is big-endian everywhere. The write to the lower
 * half starts the operation. */
#define DMA_REG_SIZE	8
#define L_SIGNATURE	1
#define L_KICK		2
static udi_pio_trans_t dma_list[] = {
	LABEL(L_SIGNATURE),
	{ UDI_PIO_IN + UDI_PIO_DIRECT + R0, B4, 0 }, PUTM(M_KEY, R0),
	{ UDI_PIO_IN + UDI_PIO_DIRECT + R0, B4, 4 }, PUTM(M_SKIP, R0),
	ENDI(0),
	LABEL(L_KICK),
	GETM(R0, M_KEY), GETM(R1, M_SKIP),
	OUT(R0, B4, 0), OUT(R1, B4, 4),
	ENDI(0)
};

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))

/* ---- state ------------------------------------------------------------------- */

struct rdata;
typedef void step_t(struct rdata *rd);

typedef struct {
	udi_dma_handle_t dmah;
	udi_ubit8_t	*va;		/* NULL: none */
	udi_ubit32_t	bus;
	udi_ubit32_t	size;
} dma_t;

typedef struct rdata {
	udi_init_context_t init_context;

	udi_channel_event_cb_t *bound_cb;	/* until the bind completes */
	udi_cb_t	*gcb;		/* the bus bind cb, for all the work */
	udi_dma_constraints_t constraints;
	udi_boolean_t	have_constraints;
	udi_buf_path_t	path;
	udi_boolean_t	have_path;
	udi_pio_handle_t regs, dma_regs;
	udi_boolean_t	mmio;
	udi_ubit32_t	*mem;
	dma_t		area;		/* the descriptor and DMA_CHUNK bytes */
	udi_boolean_t	dma;		/* the DMA interface works */
	udi_ubit8_t	*data;		/* the bytes of an access */
	udi_ubit32_t	chunk;		/* and how many there can be */
	udi_ubit8_t	attr[UDI_MAX_ATTR_SIZE];
	udi_mgmt_cb_t	*unbind;

	/* the steps */
	step_t		*next;
	udi_boolean_t	looping, again, leave;
	udi_status_t	st;		/* of the service that ended */

	/* an access: one block of one item */
	udi_boolean_t	a_write;
	udi_ubit32_t	a_key, a_off, a_len;
	udi_ubit32_t	a_skip;		/* bytes still to drop without DMA */
	step_t		*a_then;
	udi_status_t	a_st;
	step_t		*k_then;	/* after a descriptor */
	udi_ubit32_t	polls;
	udi_boolean_t	stuck;		/* the device may still use the memory */
	udi_ubit32_t	spree;
	/* Without DMA, the bytes after the last access can be read without
	 * starting over. at_key KEY_WRITE: unknown */
	udi_ubit32_t	at_key, at_off;

	/* a search in the directory */
	char		l_name[FWCFG_NAME_SIZE];
	udi_ubit32_t	l_i, l_files, l_part;
	udi_ubit32_t	l_key, l_size;	/* the answer. l_key 0: not found */
	step_t		*l_then;

	/* requests */
	gio_children_t	g;
	gio_child_t	child[CHILDREN];
	udi_ubit32_t	key, off, len, done, part;
	udi_ubit8_t	reply[FWCFG_ENTRY_SIZE];
	udi_ubit32_t	vmci_key, genid_key;	/* 0: no such device */
	dma_t		note, new_mem;	/* the host may read note at any time */
} rdata_t;

/* ---- the loop ------------------------------------------------------------------- */

static void
run(rdata_t *rd)
{
	step_t *step;

	if (rd->looping) {
		rd->again = TRUE;
		return;
	}
	rd->looping = TRUE;
	do {
		rd->again = FALSE;
		step = rd->next;
		rd->next = NULL;
		(*step)(rd);
	} while (rd->again);
	rd->looping = FALSE;
	if (rd->leave) {
		/* The region may be gone after this. */
		rd->leave = FALSE;
		udi_bus_unbind_req(UDI_MCB(rd->gcb, udi_bus_bind_cb_t));
	}
}

static void
pio_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	rdata_t *rd = gcb->context;

	(void)buf;				/* the lists have none */
	(void)result;
	rd->st = st;
	run(rd);
}

static void
timer_done(udi_cb_t *gcb)
{
	rdata_t *rd = gcb->context;

	rd->st = UDI_OK;
	run(rd);
}

/* Go on with next in a millisecond. Everybody else gets a turn meanwhile. */
static void
pause(rdata_t *rd, step_t *next)
{
	udi_time_t t;

	t.seconds = 0;
	t.nanoseconds = POLL_NS;
	rd->next = next;
	udi_timer_start(timer_done, rd->gcb, t);
}

static void
buf_written(udi_cb_t *gcb, udi_buf_t *buf)
{
	rdata_t *rd = ((gio_child_chan_t *)gcb->context)->rdata;

	rd->g.req->data_buf = buf;
	run(rd);
}

/* Memory for the device goes to new_mem. va stays NULL if there is none. */
static void
got_dma(udi_cb_t *gcb, udi_dma_handle_t h, void *mem, udi_size_t gap,
	udi_boolean_t single, udi_scgth_t *sg, udi_boolean_t must_swap)
{
	rdata_t *rd = gcb->context;

	(void)gap;
	(void)must_swap;			/* the driver writes bytes */
	rd->new_mem.va = NULL;
	if (mem != NULL && (!single || sg->scgth_num_elements != 1 ||
			    !(sg->scgth_format & UDI_SCGTH_32) ||
			    sg->scgth_elements.el32p[0].block_length < rd->new_mem.size))
		udi_dma_free(h);
	else if (mem != NULL) {
		rd->new_mem.dmah = h;
		rd->new_mem.va = mem;
		rd->new_mem.bus = sg->scgth_elements.el32p[0].block_busaddr;
	}
	run(rd);
}

static void
get_dma(rdata_t *rd, udi_ubit32_t size, step_t *next)
{
	rd->new_mem.size = size;
	rd->next = next;
	udi_dma_mem_alloc(got_dma, rd->gcb, rd->constraints,
			  UDI_DMA_IN | UDI_DMA_OUT | UDI_DMA_NEVERSWAP, 1, size, 0);
}

static void
put_dma(dma_t *m)
{
	if (m->va != NULL)
		udi_dma_free(m->dmah);
	m->va = NULL;
}

/* ---- numbers ---------------------------------------------------------------------- */

static udi_ubit32_t
be32(const udi_ubit8_t *b)
{
	return (udi_ubit32_t)b[0] << 24 | (udi_ubit32_t)b[1] << 16 |
	       (udi_ubit32_t)b[2] << 8 | (udi_ubit32_t)b[3];
}

static void
put_be32(udi_ubit8_t *b, udi_ubit32_t v)
{
	b[0] = (udi_ubit8_t)(v >> 24 & 0xFF);
	b[1] = (udi_ubit8_t)(v >> 16 & 0xFF);
	b[2] = (udi_ubit8_t)(v >> 8 & 0xFF);
	b[3] = (udi_ubit8_t)(v & 0xFF);
}

static void
put_le32(udi_ubit8_t *b, udi_ubit32_t v)
{
	b[0] = (udi_ubit8_t)(v & 0xFF);
	b[1] = (udi_ubit8_t)(v >> 8 & 0xFF);
	b[2] = (udi_ubit8_t)(v >> 16 & 0xFF);
	b[3] = (udi_ubit8_t)(v >> 24 & 0xFF);
}

/* ---- one access ---------------------------------------------------------------------- */

static void
access_end(rdata_t *rd, udi_status_t st)
{
	rd->a_st = st;
	(*rd->a_then)(rd);
}

/* The device clears the control word when it has finished. */
static void
kicked(rdata_t *rd)
{
	udi_ubit32_t control;

	if (rd->st != UDI_OK) {
		/* Nobody knows whether the device has started. */
		udi_debug_printf("udi_fwcfg: DMA register, status %x\n",
				 (unsigned)rd->st);
		rd->stuck = TRUE;
		access_end(rd, UDI_STAT_HW_PROBLEM);
		return;
	}
	udi_dma_mem_barrier(rd->area.dmah);
	control = be32(rd->area.va + D_CONTROL);
	udi_dma_mem_barrier(rd->area.dmah);	/* before the data is read */
	if (control & CTL_ERROR)
		access_end(rd, rd->a_write ? UDI_STAT_DATA_ERROR : UDI_STAT_HW_PROBLEM);
	else if (control == 0)
		(*rd->k_then)(rd);
	else if (++rd->polls <= POLLS)
		pause(rd, kicked);
	else {
		udi_debug_printf("udi_fwcfg: DMA timed out, control %08x\n",
				 (unsigned)control);
		rd->stuck = TRUE;
		access_end(rd, UDI_STAT_TIMEOUT);
	}
}

static void
kick(rdata_t *rd, udi_ubit32_t control, udi_ubit32_t len, step_t *then)
{
	udi_ubit8_t *d = rd->area.va;

	put_be32(d + D_LENGTH, len);
	put_be32(d + D_ADDR, 0);
	put_be32(d + D_ADDR + 4, rd->area.bus + AREA_DATA);
	put_be32(d + D_CONTROL, control);
	udi_dma_mem_barrier(rd->area.dmah);
	rd->mem[M_KEY] = 0;
	rd->mem[M_SKIP] = rd->area.bus;
	rd->polls = 0;
	rd->k_then = then;
	rd->next = kicked;
	udi_pio_trans(pio_done, rd->gcb, rd->dma_regs, L_KICK, NULL, rd->mem);
}

static void
dma_ended(rdata_t *rd)
{
	access_end(rd, UDI_OK);
}

static void
dma_skipped(rdata_t *rd)
{
	kick(rd, rd->a_write ? CTL_WRITE : CTL_READ, rd->a_len, dma_ended);
}

static void
pio_ended(rdata_t *rd)
{
	udi_ubit32_t dropped = rd->mem[M_SKIP], got = rd->mem[M_COUNT];

	if (rd->st != UDI_OK) {
		rd->at_key = KEY_WRITE;
		access_end(rd, UDI_STAT_HW_PROBLEM);
		return;
	}
	rd->at_key = rd->a_key;
	rd->at_off += dropped + got;
	rd->a_skip -= dropped;
	if (got == rd->a_len) {
		access_end(rd, UDI_OK);
		return;
	}
	if (++rd->spree % SPREE == 0) {
		/* Let an unbind get through on the way to a far offset. */
		if (rd->g.req != NULL && rd->child[rd->g.from].unbind != NULL) {
			access_end(rd, UDI_STAT_TERMINATED);
			return;
		}
		rd->mem[M_COUNT] = rd->mem[M_SKIP] = 0;
		pause(rd, pio_ended);
		return;
	}
	rd->mem[M_SKIP] = rd->a_skip < PIO_CHUNK ? rd->a_skip : PIO_CHUNK;
	rd->mem[M_COUNT] = rd->a_skip <= PIO_CHUNK ? rd->a_len : 0;
	rd->next = pio_ended;
	udi_pio_trans(pio_done, rd->gcb, rd->regs, L_NEXT, NULL, rd->mem);
}

/*
 * Move len bytes, 1 to rd->chunk, between rd->data and the item, and go on with
 * then. a_st has the result.
 */
static void
access(rdata_t *rd, udi_boolean_t write, udi_ubit32_t key, udi_ubit32_t off,
       udi_ubit32_t len, step_t *then)
{
	rd->a_write = write;
	rd->a_key = key;
	rd->a_off = off;
	rd->a_len = len;
	rd->a_then = then;
	if (rd->stuck) {
		access_end(rd, UDI_STAT_HW_PROBLEM);
		return;
	}
	if (rd->dma) {
		/* Each access selects the item again, in case someone else, such
		 * as the kernel or the firmware, has been at the device. */
		if (off != 0)
			kick(rd, key << 16 | CTL_SELECT | CTL_SKIP, off, dma_skipped);
		else
			kick(rd, key << 16 | CTL_SELECT | (write ? CTL_WRITE : CTL_READ),
			     len, dma_ended);
		return;
	}
	if (rd->at_key != key || rd->at_off > off) {
		rd->at_key = KEY_WRITE;
		rd->at_off = 0;
	}
	rd->a_skip = off - rd->at_off;
	rd->mem[M_KEY] = key;
	rd->mem[M_SKIP] = rd->a_skip < PIO_CHUNK ? rd->a_skip : PIO_CHUNK;
	rd->mem[M_COUNT] = rd->a_skip <= PIO_CHUNK ? len : 0;
	rd->next = pio_ended;
	udi_pio_trans(pio_done, rd->gcb, rd->regs,
		      rd->at_key == key ? L_NEXT : L_SELECT, NULL, rd->mem);
}

/* ---- the directory ------------------------------------------------------------------------ */

static void lookup_part(rdata_t *rd);

static void
lookup_look(rdata_t *rd)
{
	const udi_ubit8_t *e = rd->data;
	udi_ubit32_t i;

	if (rd->a_st != UDI_OK) {
		(*rd->l_then)(rd);
		return;
	}
	for (i = 0; i < rd->l_part; i++, e += DIR_ENTRY)
		if (udi_strncmp((const char *)e + DIR_NAME, rd->l_name,
				FWCFG_NAME_SIZE) == 0) {
			rd->l_size = be32(e + DIR_SIZE);
			rd->l_key = (udi_ubit32_t)e[DIR_KEY] << 8 | e[DIR_KEY + 1];
			if (rd->l_key < KEY_FILES || rd->l_key >= KEY_WRITE)
				rd->l_key = 0;		/* not a file's */
			(*rd->l_then)(rd);
			return;
		}
	rd->l_i += rd->l_part;
	lookup_part(rd);
}

static void
lookup_part(rdata_t *rd)
{
	rd->l_part = rd->l_files - rd->l_i;
	if (rd->l_part > rd->chunk / DIR_ENTRY)
		rd->l_part = rd->chunk / DIR_ENTRY;
	if (rd->l_part == 0) {
		(*rd->l_then)(rd);
		return;
	}
	access(rd, FALSE, KEY_DIRECTORY, DIR_HEADER + rd->l_i * DIR_ENTRY,
	       rd->l_part * DIR_ENTRY, lookup_look);
}

static void
lookup_count(rdata_t *rd)
{
	if (rd->a_st == UDI_OK) {
		rd->l_files = be32(rd->data);
		if (rd->l_files > MAX_FILES)
			rd->l_files = MAX_FILES;
		lookup_part(rd);
		return;
	}
	(*rd->l_then)(rd);
}

/* Find l_name and go on with then. a_st has the result. */
static void
lookup(rdata_t *rd, step_t *then)
{
	rd->l_then = then;
	rd->l_i = rd->l_files = 0;
	rd->l_key = rd->l_size = 0;
	access(rd, FALSE, KEY_DIRECTORY, 0, DIR_HEADER, lookup_count);
}

/* ---- requests --------------------------------------------------------------------------------- */

static void
answer(rdata_t *rd)
{
	gio_children_done(&rd->g, rd->a_st);
}

static void read_part(rdata_t *rd);

static void
read_copied(rdata_t *rd)
{
	rd->done += rd->part;
	/* Let an unbind get through. */
	if (rd->done < rd->len && ++rd->spree % SPREE == 0)
		pause(rd, read_part);
	else
		read_part(rd);
}

static void
read_got(rdata_t *rd)
{
	if (rd->a_st != UDI_OK) {
		answer(rd);
		return;
	}
	rd->next = read_copied;
	udi_buf_write(buf_written, UDI_GCB(rd->g.req), rd->data, rd->part,
		      rd->g.req->data_buf, rd->done, rd->part, rd->path);
}

static void
read_part(rdata_t *rd)
{
	if (rd->done == rd->len || rd->child[rd->g.from].unbind != NULL) {
		gio_children_done(&rd->g, UDI_OK);
		return;
	}
	rd->part = rd->len - rd->done;
	if (rd->part > rd->chunk)
		rd->part = rd->chunk;
	access(rd, FALSE, rd->key, rd->off + rd->done, rd->part, read_got);
}

static void
looked_up(rdata_t *rd)
{
	if (rd->a_st != UDI_OK) {
		answer(rd);
		return;
	}
	udi_memset(rd->reply, 0, sizeof rd->reply);
	udi_strcpy((char *)rd->reply + FWCFG_ENTRY_NAME, rd->l_name);
	if (rd->l_key != 0) {
		put_le32(rd->reply + FWCFG_ENTRY_LENGTH, rd->l_size);
		put_le32(rd->reply + FWCFG_ENTRY_KEY, rd->l_key);
	}
	gio_children_reply(&rd->g, rd->reply, FWCFG_ENTRY_SIZE, rd->path);
}

static void
items_request(rdata_t *rd)
{
	udi_gio_xfer_cb_t *cb = rd->g.req;
	udi_gio_rw_params_t *params = cb->tr_params;
	udi_buf_t *buf = cb->data_buf;

	rd->len = buf != NULL ? (udi_ubit32_t)buf->buf_size : 0;
	switch (cb->op) {
	case FWCFG_OP_LOOKUP:
		if (rd->len != FWCFG_ENTRY_SIZE)
			break;
		udi_buf_read(buf, FWCFG_ENTRY_NAME, FWCFG_NAME_SIZE, rd->l_name);
		if (rd->l_name[0] == 0 ||
		    udi_memchr(rd->l_name, 0, FWCFG_NAME_SIZE) == NULL)
			break;
		lookup(rd, looked_up);
		return;
	case UDI_GIO_OP_READ:
	case UDI_GIO_OP_WRITE:
		rd->key = params->offset_hi;
		rd->off = params->offset_lo;
		rd->done = 0;
		if (rd->key > KEY_MAX || (rd->key & KEY_WRITE) ||
		    rd->len > 0xFFFFFFFFUL - rd->off)
			break;
		if (cb->op == UDI_GIO_OP_READ) {
			if (!rd->dma && rd->off + rd->len > FWCFG_PIO_MAX)
				break;
			read_part(rd);
			return;
		}
		if (!rd->dma) {
			gio_children_done(&rd->g, UDI_STAT_NOT_SUPPORTED);
			return;
		}
		if (rd->len > FWCFG_WRITE_MAX)
			break;
		if (rd->len == 0) {
			gio_children_done(&rd->g, UDI_OK);
			return;
		}
		udi_buf_read(buf, 0, rd->len, rd->data);
		access(rd, TRUE, rd->key, rd->off, rd->len, answer);
		return;
	default:
		gio_children_done(&rd->g, UDI_STAT_NOT_SUPPORTED);
		return;
	}
	gio_children_done(&rd->g, UDI_STAT_NOT_UNDERSTOOD);
}

/* Tell the host where the note in new_mem is, or that there is none. */
static void
announce(rdata_t *rd, step_t *then)
{
	udi_boolean_t some = rd->new_mem.va != NULL;

	udi_memset(rd->data, 0, VMCI_SIZE);
	rd->data[VMCI_HOST] = VMCI_ELF;		/* as it was */
	if (some) {
		udi_dma_mem_barrier(rd->new_mem.dmah);
		rd->data[VMCI_GUEST] = VMCI_ELF;
		put_le32(rd->data + VMCI_LENGTH, rd->new_mem.size);
		put_le32(rd->data + VMCI_ADDR, rd->new_mem.bus);
	}
	access(rd, TRUE, rd->vmci_key, 0, VMCI_SIZE, then);
}

/* The host knows about new_mem now, unless the write failed. */
static void
announced(rdata_t *rd)
{
	if (rd->a_st == UDI_OK) {
		put_dma(&rd->note);
		rd->note = rd->new_mem;
		rd->new_mem.va = NULL;
	} else if (!rd->stuck)
		put_dma(&rd->new_mem);
}

static void
note_set(rdata_t *rd)
{
	announced(rd);
	answer(rd);
}

static void
note_got(rdata_t *rd)
{
	if (rd->new_mem.va == NULL) {
		gio_children_done(&rd->g, UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	udi_buf_read(rd->g.req->data_buf, 0, rd->new_mem.size, rd->new_mem.va);
	announce(rd, note_set);
}

/* The host ignores a note that is not complete, without a word. */
static udi_boolean_t
note_ok(udi_buf_t *buf, udi_ubit32_t len)
{
	udi_ubit32_t h[NOTE_HEADER / 4];	/* name size, content size, type */

	if (len < NOTE_HEADER || len > VMCOREINFO_MAX)
		return FALSE;
	udi_buf_read(buf, 0, NOTE_HEADER, h);
	return h[0] <= len && h[1] <= len &&
	       NOTE_HEADER + ((h[0] + 3) & ~3UL) + ((h[1] + 3) & ~3UL) == len;
}

static void
vmci_request(rdata_t *rd)
{
	udi_buf_t *buf = rd->g.req->data_buf;
	udi_size_t len = buf != NULL ? buf->buf_size : 0;

	if (rd->g.req->op != VMCOREINFO_OP_SET)
		gio_children_done(&rd->g, UDI_STAT_NOT_SUPPORTED);
	else if (rd->stuck)
		gio_children_done(&rd->g, UDI_STAT_HW_PROBLEM);
	else if (len == 0)
		announce(rd, note_set);
	else if (len > VMCOREINFO_MAX || !note_ok(buf, (udi_ubit32_t)len))
		gio_children_done(&rd->g, UDI_STAT_NOT_UNDERSTOOD);
	else
		get_dma(rd, (udi_ubit32_t)len, note_got);
}

static void
genid_got(rdata_t *rd)
{
	if (rd->a_st != UDI_OK) {
		answer(rd);
		return;
	}
	udi_memcpy(rd->reply, rd->data, VMGENID_SIZE);
	gio_children_reply(&rd->g, rd->reply, VMGENID_SIZE, rd->path);
}

/* The file has the ID that this QEMU was started with, also after it took over
 * the state of another one. Firmware's copy in memory is not needed. */
static void
genid_request(rdata_t *rd)
{
	udi_buf_t *buf = rd->g.req->data_buf;

	if (rd->g.req->op != VMGENID_OP_GET)
		gio_children_done(&rd->g, UDI_STAT_NOT_SUPPORTED);
	else if (buf == NULL || buf->buf_size != VMGENID_SIZE)
		gio_children_done(&rd->g, UDI_STAT_NOT_UNDERSTOOD);
	else
		access(rd, FALSE, rd->genid_key, GUID_OFFSET, VMGENID_SIZE, genid_got);
}

static void
request(rdata_t *rd)
{
	rd->at_key = KEY_WRITE;		/* others may have used the device */
	switch (rd->g.from) {
	case CHILD_VMCI:
		vmci_request(rd);
		return;
	case CHILD_GENID:
		genid_request(rd);
		return;
	default:
		items_request(rd);
		return;
	}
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

	rd->next = request;
	run(rd);
}

/* ---- bind, in the order of the functions ------------------------------------------------ */

static void
bind_done(rdata_t *rd, const char *problem, udi_status_t st)
{
	udi_channel_event_cb_t *cb = rd->bound_cb;

	/* After a failure the management agent unbinds, which frees the rest. */
	if (problem != NULL)
		udi_debug_printf("udi_fwcfg: bind failed: %s\n", problem);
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
	rd->regs = rd->dma_regs = UDI_NULL_PIO_HANDLE;
	rd->at_key = KEY_WRITE;
	rd->g.child = rd->child;
	rd->g.n = CHILDREN;
	rd->g.only = GIO_CHILDREN_ANY;
	udi_bus_bind_req(UDI_MCB(cb->params.parent_bound.bind_cb, udi_bus_bind_cb_t));
}

static void
set_name(rdata_t *rd, const char *name)
{
	udi_memset(rd->l_name, 0, sizeof rd->l_name);
	udi_strcpy(rd->l_name, name);
}

static void
b_genid(rdata_t *rd)
{
	if (rd->a_st != UDI_OK) {
		bind_done(rd, "the directory cannot be read", rd->a_st);
		return;
	}
	if (rd->l_size >= GUID_OFFSET + VMGENID_SIZE)
		rd->genid_key = rd->l_key;
	udi_debug_printf("udi_fwcfg: %s, %s, %u files%s%s\n",
			 rd->mmio ? "memory-mapped" : "I/O ports",
			 rd->dma ? "DMA" : "no DMA", (unsigned)rd->l_files,
			 rd->vmci_key != 0 ? ", vmcoreinfo" : "",
			 rd->genid_key != 0 ? ", vmgenid" : "");
	rd->g.open = TRUE;
	bind_done(rd, NULL, UDI_OK);
}

static void
b_find_genid(rdata_t *rd)
{
	set_name(rd, "etc/vmgenid_guid");
	lookup(rd, b_genid);
}

static void
b_vmci_record(rdata_t *rd)
{
	if (rd->a_st == UDI_OK && (rd->data[VMCI_HOST] & VMCI_ELF))
		rd->vmci_key = rd->l_key;
	b_find_genid(rd);
}

static void
b_vmci(rdata_t *rd)
{
	/* The record can only be written with DMA. */
	if (rd->a_st == UDI_OK && rd->dma && rd->l_key != 0 && rd->l_size == VMCI_SIZE)
		access(rd, FALSE, rd->l_key, 0, VMCI_SIZE, b_vmci_record);
	else
		b_find_genid(rd);
}

static void
b_find_vmci(rdata_t *rd)
{
	set_name(rd, "etc/vmcoreinfo");
	lookup(rd, b_vmci);
}

static void
b_area(rdata_t *rd)
{
	if (rd->new_mem.va == NULL) {
		bind_done(rd, "no DMA memory", UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	rd->area = rd->new_mem;
	rd->new_mem.va = NULL;
	rd->dma = TRUE;
	rd->data = rd->area.va + AREA_DATA;
	rd->chunk = DMA_CHUNK;
	b_find_vmci(rd);
}

static void
b_constraints(rdata_t *rd)
{
	if (rd->st != UDI_OK)
		bind_done(rd, "DMA constraints refused", rd->st);
	else
		get_dma(rd, AREA_SIZE, b_area);
}

static void
got_constraints(udi_cb_t *gcb, udi_dma_constraints_t constraints, udi_status_t st)
{
	rdata_t *rd = gcb->context;

	if (st == UDI_OK)
		rd->constraints = constraints;
	rd->st = st;
	run(rd);
}

static void
b_signature(rdata_t *rd)
{
	/* The device takes 64-bit addresses. Nothing here needs them. */
	static const udi_dma_constraints_attr_spec_t attrs[] = {
		{ UDI_DMA_ADDRESSABLE_BITS, 32 },
		{ UDI_DMA_SCGTH_MAX_ELEMENTS, 1 },
		{ UDI_DMA_SCGTH_FORMAT, UDI_SCGTH_32 | UDI_SCGTH_DRIVER_MAPPED }
	};

	if (rd->st != UDI_OK || rd->mem[M_KEY] != SIG_HIGH || rd->mem[M_SKIP] != SIG_LOW) {
		udi_debug_printf("udi_fwcfg: DMA register %08x %08x, not used\n",
				 (unsigned)rd->mem[M_KEY], (unsigned)rd->mem[M_SKIP]);
		b_find_vmci(rd);
		return;
	}
	rd->next = b_constraints;
	udi_dma_constraints_attr_set(got_constraints, rd->gcb, rd->constraints, attrs,
				     NELEM(attrs), 0);
}

static udi_boolean_t
mapped(rdata_t *rd, udi_pio_handle_t h)
{
	if (!UDI_HANDLE_IS_NULL(h, udi_pio_handle_t))
		return TRUE;
	bind_done(rd, "no register mapping", UDI_STAT_RESOURCE_UNAVAIL);
	return FALSE;
}

static void
dma_mapped(udi_cb_t *gcb, udi_pio_handle_t h)
{
	rdata_t *rd = gcb->context;

	rd->dma_regs = h;
	if (!mapped(rd, h))
		return;
	rd->next = b_signature;
	udi_pio_trans(pio_done, gcb, h, L_SIGNATURE, NULL, rd->mem);
}

static void
b_probed(rdata_t *rd)
{
	const udi_ubit8_t *b = rd->data;

	if (rd->st != UDI_OK || be32(b) != SIG_HIGH) {
		udi_debug_printf("udi_fwcfg: status %x, signature %08x\n",
				 (unsigned)rd->st, (unsigned)be32(b));
		bind_done(rd, "not a fw_cfg device", UDI_STAT_CANNOT_BIND);
		return;
	}
	/* Without this bit there may be nothing at the address of the DMA
	 * register, and some processors take an exception for that. */
	if (!(b[4] & FEATURE_DMA)) {
		b_find_vmci(rd);
		return;
	}
	udi_pio_map(dma_mapped, rd->gcb, 0, rd->mmio ? MMIO_DMA : PORT_DMA,
		    DMA_REG_SIZE, dma_list, NELEM(dma_list),
		    UDI_PIO_BIG_ENDIAN | UDI_PIO_STRICTORDER, 0, 0);
}

static void
regs_mapped(udi_cb_t *gcb, udi_pio_handle_t h)
{
	rdata_t *rd = gcb->context;

	rd->regs = h;
	if (!mapped(rd, h))
		return;
	rd->next = b_probed;
	udi_pio_trans(pio_done, gcb, h, L_PROBE, NULL, rd->mem);
}

static void
got_bus_type(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t len)
{
	rdata_t *rd = gcb->context;

	rd->mmio = type == UDI_ATTR_STRING && len <= sizeof rd->attr &&
		   udi_strcmp((char *)rd->attr, "platform") == 0;
	if (rd->mmio)
		udi_pio_map(regs_mapped, gcb, 0, 0, MMIO_SIZE, mmio_list,
			    NELEM(mmio_list), UDI_PIO_BIG_ENDIAN | UDI_PIO_STRICTORDER,
			    0, 0);
	else
		udi_pio_map(regs_mapped, gcb, 0, 0, PORT_SIZE, port_list,
			    NELEM(port_list),
			    UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER, 0, 0);
}

static void
got_mem(udi_cb_t *gcb, void *mem)
{
	rdata_t *rd = gcb->context;

	rd->mem = mem;
	rd->data = (udi_ubit8_t *)&rd->mem[M_DATA];
	rd->chunk = PIO_CHUNK;
	udi_instance_attr_get(got_bus_type, gcb, "bus_type", 0, rd->attr,
			      sizeof rd->attr);
}

static void
got_path(udi_cb_t *gcb, udi_buf_path_t path)
{
	rdata_t *rd = gcb->context;

	rd->path = path;
	rd->have_path = TRUE;
	udi_mem_alloc(got_mem, gcb, MEM_SIZE, UDI_MEM_MOVABLE);
}

static void
bus_bind_ack(udi_bus_bind_cb_t *cb, udi_dma_constraints_t constraints,
	     udi_ubit8_t endianness, udi_status_t st)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	(void)endianness;			/* the device's is known */
	if (st != UDI_OK) {
		udi_cb_free(UDI_GCB(cb));	/* an unbind will not see it */
		bind_done(rd, "no bus", st);
		return;
	}
	rd->gcb = UDI_GCB(cb);
	rd->constraints = constraints;
	rd->have_constraints = TRUE;
	udi_buf_path_alloc(got_path, rd->gcb);
}

/* The device has no interrupt. */
static void
intr_attach_ack(udi_intr_attach_cb_t *cb, udi_status_t st)
{
	(void)st;
	udi_cb_free(UDI_GCB(cb));
}

static void
intr_detach_ack(udi_intr_detach_cb_t *cb)
{
	udi_cb_free(UDI_GCB(cb));
}

/* ---- unbind ---------------------------------------------------------------------------------- */

static void
withdrawn(rdata_t *rd)
{
	announced(rd);
	rd->leave = TRUE;
}

/* All children have gone, and with them all requests. */
static void
unbinding(rdata_t *rd)
{
	/* The host must not look for the note in memory that is free. */
	if (rd->note.va != NULL && !rd->stuck) {
		rd->new_mem.va = NULL;
		announce(rd, withdrawn);
	} else
		rd->leave = TRUE;
}

static void
bus_unbind_ack(udi_bus_bind_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_mgmt_cb_t *mgmt = rd->unbind;

	if (rd->note.va != NULL)
		udi_debug_printf("udi_fwcfg: the host still has the note, memory lost\n");
	if (rd->stuck)
		udi_debug_printf("udi_fwcfg: DMA may not have ended, memory lost\n");
	else
		put_dma(&rd->area);
	udi_pio_unmap(rd->dma_regs);
	udi_pio_unmap(rd->regs);
	if (rd->mem != NULL)
		udi_mem_free(rd->mem);
	if (rd->have_path)
		udi_buf_path_free(rd->path);
	if (rd->have_constraints)
		udi_dma_constraints_free(rd->constraints);
	udi_cb_free(UDI_GCB(cb));
	rd->gcb = NULL;
	rd->unbind = NULL;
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
	static const char *const types[CHILDREN] = {
		FWCFG_GIO_TYPE, VMCOREINFO_GIO_TYPE, VMGENID_GIO_TYPE
	};
	static const char *const places[CHILDREN] = { "0", "1", "2" };
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_instance_attr_list_t *a;
	udi_ubit32_t i;

	switch (level) {
	case UDI_ENUMERATE_START:
	case UDI_ENUMERATE_START_RESCAN:
		i = CHILD_ITEMS;
		break;
	case UDI_ENUMERATE_NEXT:
		i = cb->child_ID + 1;
		break;
	case UDI_ENUMERATE_RELEASE:
		udi_enumerate_ack(cb, UDI_ENUMERATE_RELEASED, 0);
		return;
	default:			/* the children never change */
		udi_enumerate_ack(cb, UDI_ENUMERATE_FAILED, 0);
		return;
	}
	if (i == CHILD_VMCI && rd->vmci_key == 0)
		i++;
	if (i == CHILD_GENID && rd->genid_key == 0)
		i++;
	if (!rd->g.open || i >= CHILDREN) {
		udi_enumerate_ack(cb, UDI_ENUMERATE_DONE, 0);
		return;
	}
	a = gio_children_string(cb->attr_list, "gio_type", types[i]);
	(void)gio_children_string(a, "address_locator", places[i]);
	cb->attr_valid_length = 2;
	cb->child_ID = i;
	udi_enumerate_ack(cb, UDI_ENUMERATE_OK, OPS_GIO);
}

static void
devmgmt_req(udi_mgmt_cb_t *cb, udi_ubit8_t op, udi_ubit8_t parent_id)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	(void)parent_id;
	if (op != UDI_DMGMT_UNBIND || rd->gcb == NULL || rd->unbind != NULL) {
		udi_devmgmt_ack(cb, 0, UDI_OK);
		return;
	}
	rd->g.open = FALSE;
	rd->unbind = cb;
	rd->next = unbinding;
	run(rd);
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

static const udi_ubit8_t op_flags[8] = { 0 };

static udi_primary_init_t primary_init = {
	&mgmt_ops, op_flags, 0, 2, sizeof (rdata_t), 0, 0
};
static udi_ops_init_t ops_init_list[] = {
	{ OPS_BUS, META_BUS, UDI_BUS_DEVICE_OPS_NUM, 0,
	  (udi_ops_vector_t *)&bus_ops, op_flags },
	GIO_CHILDREN_OPS(OPS_GIO, META_GIO, op_flags),
	{ 0 }
};
static udi_cb_init_t cb_init_list[] = {
	{ CB_BUS_BIND, META_BUS, UDI_BUS_BIND_CB_NUM, 0, 0, NULL },
	{ 0 }
};

udi_init_t udi_init_info = {
	&primary_init, NULL, ops_init_list, cb_init_list, NULL, NULL
};
