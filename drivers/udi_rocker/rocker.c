/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_rocker/rocker.c -- UDI driver for the Rocker switch, which QEMU
 * emulates. Each front-panel port is a udi_nic child of its own. PROVENANCE.md
 * has the sources and the limits. One region, strict C90.
 *
 * The switch forwards nothing between its ports. Five entries in its tables,
 * and two more for each port, send every frame to the processor, that is, to
 * the receive ring of the port it came in on.
 *
 * The switch has only MSI-X interrupts, and UDI 1.01 has no service for those.
 * So a timer looks at the rings: every millisecond while frames arrive, every
 * ten milliseconds otherwise, and not at all while no port is in use.
 *
 * advance() is the engine. It is called whenever something has changed and
 * takes the next step from `state'. At most one register script (script_list)
 * and one timer run at a time.
 */

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_PCI_VERSION		0x101
#define UDI_NIC_VERSION		0x101
#include <udi.h>
#include <udi_physio.h>
#include <udi_pci.h>
#include <udi_nic.h>
#include "rocker_hw.h"

#define META_BUS	1
#define META_NIC	2

#define OPS_BUS		1
#define OPS_CTRL	2
#define OPS_TX		3
#define OPS_RX		4

#define CB_BUS_BIND	1
#define CB_NIC_STATUS	2
#define CB_NIC_TX	3
#define CB_GCB		4

/* ---- sizes --------------------------------------------------------------- */

#define PAGE		4096

/* The switch's own page: the command and event rings and their messages. */
#define NCMD		4
#define NEVENT		16
#define CMD_RING_AT	0
#define EVENT_RING_AT	512
#define CMD_MSG_AT	1024		/* one command at a time */
#define CMD_MSG_SIZE	512
#define EVENT_MSG_AT	2048
#define EVENT_MSG_SIZE	128

/* A port's memory: one page for the rings, then two frames in each page.
 * Every slot starts with the message that describes the frame. A switch with
 * many ports has half as much for each: 62 ports take 5 MiB. */
#define MANY_PORTS	16
#define NTX		16
#define NRX		64
#define RX_RING_AT	1024
#define NBUF		((NRX + NTX) / 2)
#define SLOT		2048
#define FRAME_AT	128

#define MIN_FRAME	14
#define PAD_FRAME	60
#define MAX_FRAME	1518		/* without FCS, with a VLAN tag */
#define NTXCB		NTX
#define MAX_MCAST	32

/* 802.1Q reserves this VLAN. Untagged frames have it inside the switch. */
#define VLAN_PLAIN	4095
#define VLAN_ANY	1		/* with a mask of 0 */

/* ---- times in milliseconds ----------------------------------------------- */

#define BUSY_MS		1
#define IDLE_MS		10
#define LIVELY		100		/* fast looks after the last frame */
#define RESET_MS	100
#define COMMAND_MS	2000
#define TX_STALL_MS	2000
#define RETRY_MS	1000		/* after a failed start */

/* ---- PIO ----------------------------------------------------------------- */

/* An entry of a script: operation, register, value */
#define OP_END		0
#define OP_WRITE	1
#define OP_READ		2
#define ENTRY		3		/* words */
#define MAX_ENTRIES	(2 * MAX_PORTS + 8)
#define SCRIPT_SIZE	(4 * ENTRY * (MAX_ENTRIES + 1))

#define B2	UDI_PIO_2BYTE
#define B4	UDI_PIO_4BYTE
#define R0	UDI_PIO_R0
#define R1	UDI_PIO_R1
#define R2	UDI_PIO_R2
#define R6	UDI_PIO_R6
#define R7	UDI_PIO_R7
#define MOV(rd, rs)	{ UDI_PIO_STORE + UDI_PIO_DIRECT + (rd), B4, (rs) }
#define LDM(ra, rd)	{ UDI_PIO_LOAD + UDI_PIO_MEM + (ra), B4, (rd) }
#define STM(ra, rs)	{ UDI_PIO_STORE + UDI_PIO_MEM + (ra), B4, (rs) }
#define INI(rd, ra)	{ UDI_PIO_IN_IND + (rd), B4, (ra) }
#define OUTI(rs, ra)	{ UDI_PIO_OUT_IND + (rs), B4, (ra) }
#define IMM(r, v)	{ UDI_PIO_LOAD_IMM + (r), B2, (v) }
#define ADDI(r, v)	{ UDI_PIO_ADD_IMM + (r), B4, (v) }
#define LABEL(n)	{ UDI_PIO_LABEL, 0, (n) }
#define BR(n)		{ UDI_PIO_BRANCH, 0, (n) }
#define SKIPNZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_NZ }
#define SKIPZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_Z }
#define ENDI(v)		{ UDI_PIO_END_IMM, B2, (v) }

/* R7: the current entry, R6: a word of it */
static udi_pio_trans_t script_list[] = {
	IMM(R7, 0),
	LABEL(1),
	MOV(R6, R7), LDM(R6, R0),
	SKIPNZ(R0), BR(3),
	ADDI(R6, 4), LDM(R6, R1),
	ADDI(R6, 4),
	ADDI(R7, 4 * ENTRY),
	ADDI(R0, 0xFFFF), SKIPZ(R0), BR(2),
	LDM(R6, R2), OUTI(R2, R1), BR(1),
	LABEL(2),
	INI(R2, R1), STM(R6, R2), BR(1),
	LABEL(3),
	ENDI(0)
};

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))
#define TEST_VALUE	0x12345678UL

/* ---- state --------------------------------------------------------------- */

struct rdata;

typedef struct {
	void		*va;
	udi_ubit32_t	bus;
	udi_dma_handle_t dmah;
} page_t;

/* A front-panel port. i is its number from 0 on. */
typedef struct {
	struct rdata	*rd;
	udi_ubit32_t	i;
	udi_cb_t	*status_gcb;
	page_t		ring, buf[NBUF];	/* receive slots, then transmit */
	udi_ubit8_t	npages;
	udi_ubit8_t	factory_mac[6];
	udi_ubit32_t	mbps;
	udi_boolean_t	full;

	/* the client */
	udi_channel_t	nic_channel, tx_channel, rx_channel;
	udi_index_t	rx_spawn_idx;
	udi_boolean_t	nic_bound, enabled;
	udi_boolean_t	enable_sent;	/* enable_cb's port is being enabled */
	udi_nic_cb_t	*enable_cb, *nic_unbind;
	udi_boolean_t	link, link_told, status_busy;

	/* what it wants to receive: the driver filters, not the switch */
	udi_ubit8_t	mac[6];
	udi_ubit8_t	mcast[MAX_MCAST][6];
	udi_ubit8_t	nmcast;
	udi_boolean_t	promisc, allmulti, too_many;

	/* transmit: entries cons to prod - 1 are the switch's */
	udi_nic_tx_cb_t	*tx_idle;	/* not with the client */
	udi_nic_tx_cb_t	*txq_head, *txq_tail;
	udi_ubit8_t	ntxcb, tx_prod, tx_cons;
	udi_ubit8_t	tx_head;	/* what the switch was told */
	udi_ubit32_t	tx_stalled;	/* ms without progress */

	/* receive: all entries but one are the switch's */
	udi_nic_rx_cb_t	*rxq_head, *rxq_tail;
	udi_ubit8_t	rx_next, rx_want, rx_head;
	udi_boolean_t	copying, rx_looping;

	udi_ubit32_t	tx_packets, rx_packets, tx_errors, rx_errors, tx_discards;
} port_t;

/* context of a child's control channel */
typedef struct {
	void		*rdata;		/* udi_child_chan_context_t */
	udi_ubit32_t	child_ID;	/* the port's number from 0 on */
} chan_t;

enum {
	ST_BIND,		/* bind callbacks lead */
	ST_ALLOC,		/* the ports' memory */
	ST_RESET, ST_RESETTING,
	ST_COMMAND, ST_COMMANDED,	/* fill the switch's tables */
	ST_RINGS,		/* give each port its rings */
	ST_UP,
	ST_HOLD,		/* the start failed: try again later */
	ST_DEAD,		/* the bind failed */
	ST_QUIET, ST_QUIETING,	/* reset for the unbind */
	ST_GONE
};

typedef struct rdata {
	udi_init_context_t init_context;

	int		state;
	udi_boolean_t	looping, again;		/* advance() */
	udi_boolean_t	waiting;		/* for an allocation or script */

	udi_channel_event_cb_t *bound_cb;	/* until the bind completes */
	udi_cb_t	*bus_gcb;	/* the bus bind cb; NULL: not bound */
	udi_cb_t	*io_gcb, *timer_gcb;
	udi_dma_constraints_t constraints;
	udi_boolean_t	have_constraints;
	udi_pio_handle_t regs;
	udi_ubit32_t	*mem;		/* the script */
	udi_buf_path_t	path;
	udi_boolean_t	have_path;
	udi_mgmt_cb_t	*unbind;

	unsigned	n;		/* entries in the script */
	void		(*done)(struct rdata *);
	unsigned	at;		/* the one that answers */
	udi_boolean_t	timer_on, expired;
	udi_ubit32_t	interval;	/* of the last look, in ms */
	udi_ubit32_t	left;		/* ms to go for a command or reset */
	udi_ubit32_t	enable[2];	/* what the register has to have */

	page_t		page;
	unsigned	nrx, ntx;	/* entries in each port's rings */
	udi_ubit32_t	nports, step;	/* of ST_ALLOC, _COMMAND, _RINGS */
	port_t		*port[MAX_PORTS];
	udi_ubit32_t	enum_pos;

	udi_ubit8_t	cmd_next, event_next, event_want, event_head;
	udi_boolean_t	running;	/* bound */
	udi_boolean_t	want_enable, want_link, want_reset;
	udi_boolean_t	started;	/* the switch may use our memory */
	udi_boolean_t	told, unsafe;
	udi_ubit8_t	lively;
	udi_ubit32_t	n_resets;
} rdata_t;

/* UDI guarantees no more than 4000 bytes for each. */
typedef char rdata_fits[sizeof (rdata_t) <= 4000 ? 1 : -1];
typedef char port_fits[sizeof (port_t) <= 4000 ? 1 : -1];
typedef char script_fits[SCRIPT_SIZE <= 4000 ? 1 : -1];

static void advance(rdata_t *rd);
static void tell_link(port_t *p);

/* ---- memory that the switch reads and writes, by byte -------------------- */

static udi_ubit32_t
get16(const udi_ubit8_t *p)
{
	return (udi_ubit32_t)p[0] | (udi_ubit32_t)p[1] << 8;
}

static udi_ubit32_t
get32(const udi_ubit8_t *p)
{
	return get16(p) | get16(p + 2) << 16;
}

static void
put16(udi_ubit8_t *p, udi_ubit32_t v)
{
	p[0] = (udi_ubit8_t)(v & 0xFF);
	p[1] = (udi_ubit8_t)(v >> 8 & 0xFF);
}

static void
put32(udi_ubit8_t *p, udi_ubit32_t v)
{
	put16(p, v);
	put16(p + 2, v >> 16);
}

/* A new descriptor. Its completion is clear. */
static void
put_desc(udi_ubit8_t *d, udi_ubit32_t bus, udi_ubit32_t room, udi_ubit32_t len)
{
	udi_memset(d, 0, DESC_SIZE);
	put32(d + D_ADDR, bus);
	put16(d + D_BUF_SIZE, room);
	put16(d + D_TLV_SIZE, len);
}

static udi_ubit8_t *
own(rdata_t *rd, udi_size_t at)
{
	return (udi_ubit8_t *)rd->page.va + at;
}

static udi_ubit8_t *
txd(port_t *p, unsigned i)
{
	return (udi_ubit8_t *)p->ring.va + DESC_SIZE * i;
}

static udi_ubit8_t *
rxd(port_t *p, unsigned i)
{
	return (udi_ubit8_t *)p->ring.va + RX_RING_AT + DESC_SIZE * i;
}

/* slots 0 to nrx - 1 receive, the others transmit */
static udi_ubit8_t *
slot_va(port_t *p, unsigned s)
{
	return (udi_ubit8_t *)p->buf[s / 2].va + s % 2 * SLOT;
}

static udi_ubit32_t
slot_bus(port_t *p, unsigned s)
{
	return p->buf[s / 2].bus + s % 2 * SLOT;
}

/* ---- messages ------------------------------------------------------------ */

typedef struct {
	udi_ubit8_t	*at;
	unsigned	n;
} msg_t;

/* An item with a value of len bytes, all zero. Returns where the value is. */
static udi_ubit8_t *
item(msg_t *m, udi_ubit32_t type, unsigned len)
{
	udi_ubit8_t *p = m->at + m->n;
	unsigned total = (TLV_HDR + len + 7) & ~7U;

	udi_memset(p, 0, total);
	put32(p, type);
	put16(p + 4, TLV_HDR + len);
	m->n += total;
	return p + TLV_HDR;
}

static void
item8(msg_t *m, udi_ubit32_t type, udi_ubit32_t v)
{
	*item(m, type, 1) = (udi_ubit8_t)v;
}

static void
item16(msg_t *m, udi_ubit32_t type, udi_ubit32_t v)
{
	put16(item(m, type, 2), v);
}

static void
item32(msg_t *m, udi_ubit32_t type, udi_ubit32_t v)
{
	put32(item(m, type, 4), v);
}

static void
item64(msg_t *m, udi_ubit32_t type, udi_ubit32_t v)
{
	put32(item(m, type, 8), v);
}

/* in network order */
static void
item_n16(msg_t *m, udi_ubit32_t type, udi_ubit32_t v)
{
	put16(item(m, type, 2), (v >> 8 & 0xFF) | (v & 0xFF) << 8);
}

/* A list starts here. list_end() takes what this returns. */
static unsigned
list(msg_t *m, udi_ubit32_t type)
{
	unsigned start = m->n;

	(void)item(m, type, 0);
	return start;
}

static void
list_end(msg_t *m, unsigned start)
{
	put16(m->at + start + 4, m->n - start);
}

/* The value of the first item of this type with at least len bytes. The
 * switch has written the message: nothing outside of its size is touched. */
static const udi_ubit8_t *
find(const udi_ubit8_t *msg, udi_ubit32_t size, udi_ubit32_t type, udi_ubit32_t len,
     udi_ubit32_t *found)
{
	udi_ubit32_t n;

	while (size >= TLV_HDR) {
		n = get16(msg + 4);
		if (n < TLV_HDR || n > size)
			break;
		if (get32(msg) == type) {
			if (n - TLV_HDR < len)
				break;
			if (found != NULL)
				*found = n - TLV_HDR;
			return msg + TLV_HDR;
		}
		n = (n + 7) & ~7UL;
		if (n > size)
			break;
		msg += n;
		size -= n;
	}
	return NULL;
}

/* ---- scripts and the timer ----------------------------------------------- */

static void
op(rdata_t *rd, udi_ubit32_t what, udi_ubit32_t reg, udi_ubit32_t v)
{
	udi_ubit32_t *w = rd->mem + ENTRY * rd->n++;

	udi_assert(rd->n <= MAX_ENTRIES);
	w[0] = what;
	w[1] = reg;
	w[2] = v;
}

static void
wr(rdata_t *rd, udi_ubit32_t reg, udi_ubit32_t v)
{
	op(rd, OP_WRITE, reg, v);
}

/* The number of the entry, for value(). */
static unsigned
rr(rdata_t *rd, udi_ubit32_t reg)
{
	op(rd, OP_READ, reg, 0);
	return rd->n - 1;
}

static udi_ubit32_t
value(rdata_t *rd, unsigned entry)
{
	return rd->mem[ENTRY * entry + 2];
}

/* The start of a ring. The first half of the address has to be first. */
static void
wr_ring(rdata_t *rd, unsigned ring, udi_ubit32_t bus, udi_ubit32_t entries)
{
	wr(rd, R_RING(ring) + RING_ADDR, bus);
	wr(rd, R_RING(ring) + RING_ADDR + 4, 0);
	wr(rd, R_RING(ring) + RING_SIZE, entries);
}

static void fail(rdata_t *rd, const char *why, udi_status_t st);

static void
script_ran(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	rdata_t *rd = gcb->context;

	(void)buf;
	(void)result;
	rd->waiting = FALSE;
	if (st != UDI_OK && rd->state >= ST_QUIET) {
		rd->unsafe = TRUE;
		rd->state = ST_GONE;
	} else if (st != UDI_OK)
		fail(rd, "no access to the registers", UDI_STAT_HW_PROBLEM);
	else
		(*rd->done)(rd);
	advance(rd);
}

static void
run(rdata_t *rd, void (*done)(rdata_t *))
{
	udi_assert(!rd->waiting);
	rd->mem[ENTRY * rd->n] = OP_END;
	rd->n = 0;
	rd->done = done;
	rd->waiting = TRUE;
	udi_pio_trans(script_ran, rd->io_gcb, rd->regs, 0, NULL, rd->mem);
}

static void
timer_expired(udi_cb_t *gcb)
{
	rdata_t *rd = gcb->context;

	rd->timer_on = FALSE;
	rd->expired = TRUE;
	advance(rd);
}

static void
start_timer(rdata_t *rd, udi_ubit32_t ms)
{
	udi_time_t t;

	udi_assert(!rd->timer_on);
	t.seconds = ms / 1000;
	t.nanoseconds = ms % 1000 * 1000000UL;
	rd->interval = ms;
	rd->timer_on = TRUE;
	udi_timer_start(timer_expired, rd->timer_gcb, t);
}

static void
stop_timer(rdata_t *rd)
{
	if (rd->timer_on)
		udi_timer_cancel(rd->timer_gcb);
	rd->timer_on = rd->expired = FALSE;
}

/* ---- link state ---------------------------------------------------------- */

static void
got_status(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	port_t *p = gcb->context;
	udi_nic_status_cb_t *s = UDI_MCB(new_cb, udi_nic_status_cb_t);

	p->status_busy = FALSE;
	if (!p->enabled || p->enable_cb != NULL) {
		udi_cb_free(new_cb);
		advance(p->rd);			/* an unbind may wait */
		return;
	}
	p->link_told = p->link;
	s->event = p->link ? UDI_NIC_LINK_UP : UDI_NIC_LINK_DOWN;
	udi_nsr_status_ind(s);
	tell_link(p);
}

static void
tell_link(port_t *p)
{
	if (!p->enabled || p->enable_cb != NULL || p->status_busy ||
	    p->link_told == p->link)
		return;
	p->status_busy = TRUE;
	udi_cb_alloc(got_status, p->status_gcb, CB_NIC_STATUS, p->nic_channel);
}

/* ---- transmit ------------------------------------------------------------ */

/* Give a chain of cbs to the client, or keep it if there is none. */
static void
tx_return(port_t *p, udi_nic_tx_cb_t *head)
{
	udi_nic_tx_cb_t *cb;

	if (head == NULL)
		return;
	if (p->enabled && p->enable_cb == NULL) {
		udi_nsr_tx_rdy(head);
		return;
	}
	for (cb = head; cb->chain != NULL; cb = cb->chain)
		;
	cb->chain = p->tx_idle;
	p->tx_idle = head;
}

/* Copy frame i into its slot and describe it. */
static void
tx_fill(port_t *p, unsigned i, udi_buf_t *buf, udi_size_t len)
{
	unsigned s = p->rd->nrx + i, frags, frag;
	udi_ubit8_t *data = slot_va(p, s) + FRAME_AT;
	udi_size_t padded = len < PAD_FRAME ? PAD_FRAME : len;
	msg_t m;

	udi_buf_read(buf, 0, len, data);
	if (padded > len)		/* nothing of an old frame */
		udi_memset(data + len, 0, padded - len);
	m.at = slot_va(p, s);
	m.n = 0;
	frags = list(&m, TLV_TX_FRAGS);
	frag = list(&m, TLV_TX_FRAG);
	item64(&m, TLV_TX_FRAG_ADDR, slot_bus(p, s) + FRAME_AT);
	item16(&m, TLV_TX_FRAG_LEN, (udi_ubit32_t)padded);
	list_end(&m, frag);
	list_end(&m, frags);
	udi_dma_mem_barrier(p->buf[s / 2].dmah);
	put_desc(txd(p, i), slot_bus(p, s), FRAME_AT, m.n);
}

/* Put queued frames on the ring. Without a link they wait. The switch hears
 * of them in the next script. */
static void
tx_start(port_t *p)
{
	udi_nic_tx_cb_t *cb, *head = NULL, **end = &head;
	udi_size_t len;

	while (p->rd->state == ST_UP && p->enabled && p->enable_cb == NULL &&
	       p->link && (cb = p->txq_head) != NULL &&
	       (p->tx_prod + 1) % p->rd->ntx != p->tx_cons) {
		p->txq_head = cb->chain;
		len = cb->tx_buf != NULL ? cb->tx_buf->buf_size : 0;
		if (len < MIN_FRAME || len > MAX_FRAME)
			p->tx_discards++;
		else {
			tx_fill(p, p->tx_prod, cb->tx_buf, len);
			p->tx_prod = (udi_ubit8_t)((p->tx_prod + 1) % p->rd->ntx);
		}
		/* The frame has been copied. */
		*end = cb;
		end = &cb->chain;
	}
	*end = NULL;
	tx_return(p, head);
}

static void
tx_reclaim(port_t *p)
{
	udi_ubit32_t comp;

	if (p->tx_cons == p->tx_prod)
		return;
	udi_dma_mem_barrier(p->ring.dmah);
	while (p->tx_cons != p->tx_prod &&
	       ((comp = get16(txd(p, p->tx_cons) + D_COMP)) & COMP_DONE)) {
		if (comp & COMP_ERROR)
			p->tx_errors++;
		else
			p->tx_packets++;
		p->tx_cons = (udi_ubit8_t)((p->tx_cons + 1) % p->rd->ntx);
		p->tx_stalled = 0;
	}
	tx_start(p);
}

/* The switch was reset: what was on the ring is lost. */
static void
tx_drop_ring(port_t *p)
{
	p->tx_discards += (udi_ubit32_t)((p->tx_prod + p->rd->ntx - p->tx_cons) % p->rd->ntx);
	p->tx_prod = p->tx_cons = p->tx_head = 0;
	p->tx_stalled = 0;
}

static void
tx_drop_queue(port_t *p)
{
	udi_nic_tx_cb_t *head = p->txq_head, *cb;

	for (cb = head; cb != NULL; cb = cb->chain)
		p->tx_discards++;
	p->txq_head = NULL;
	tx_return(p, head);
}

static void
nd_tx_req(udi_nic_tx_cb_t *cb)
{
	port_t *p = UDI_GCB(cb)->context;

	if (!p->enabled) {
		/* The client returns unused cbs, or was too late. */
		tx_return(p, cb);
		return;
	}
	if (p->txq_head == NULL)
		p->txq_head = cb;
	else
		p->txq_tail->chain = cb;
	while (cb->chain != NULL)
		cb = cb->chain;
	p->txq_tail = cb;
	tx_start(p);
	advance(p->rd);
}

/* ---- receive ------------------------------------------------------------- */

/* Entry i with an empty slot. The switch replaces the message. */
static void
rx_fill(port_t *p, unsigned i)
{
	msg_t m;

	m.at = slot_va(p, i);
	m.n = 0;
	item64(&m, TLV_RX_FRAG_ADDR, slot_bus(p, i) + FRAME_AT);
	item16(&m, TLV_RX_FRAG_MAX, MAX_FRAME);
	udi_dma_mem_barrier(p->buf[i / 2].dmah);
	put_desc(rxd(p, i), slot_bus(p, i), FRAME_AT, m.n);
}

/* Entry rx_next is free again. It becomes the one that stays empty, and the
 * switch may have the one before it. */
static void
rx_recycle(port_t *p)
{
	rx_fill(p, p->rx_next);
	p->rx_want = p->rx_next;
	p->rx_next = (udi_ubit8_t)((p->rx_next + 1) % p->rd->nrx);
}

/* Does the client want a frame for this address? */
static udi_boolean_t
wanted(const port_t *p, const udi_ubit8_t *dst)
{
	int i;

	if (p->promisc)
		return TRUE;
	if (!(dst[0] & 1))
		return udi_memcmp(dst, p->mac, 6) == 0;
	if (p->allmulti || p->too_many ||
	    (dst[0] & dst[1] & dst[2] & dst[3] & dst[4] & dst[5]) == 0xFF)
		return TRUE;
	for (i = 0; i < p->nmcast; i++)
		if (udi_memcmp(dst, p->mcast[i], 6) == 0)
			return TRUE;
	return FALSE;
}

static void rx_poll(port_t *p);

static void
rx_copied(udi_cb_t *gcb, udi_buf_t *buf)
{
	port_t *p = gcb->context;
	udi_nic_rx_cb_t *cb = UDI_MCB(gcb, udi_nic_rx_cb_t);

	cb->rx_buf = buf;
	p->copying = FALSE;
	/* (Otherwise the ring will be made anew. That waits for this copy.) */
	if (p->rd->state == ST_UP)
		rx_recycle(p);
	if (p->enabled && p->enable_cb == NULL) {
		p->rx_packets++;
		udi_nsr_rx_ind(cb);
	} else {
		cb->chain = p->rxq_head;
		if (p->rxq_head == NULL)
			p->rxq_tail = cb;
		p->rxq_head = cb;
	}
	if (!p->rx_looping) {
		rx_poll(p);
		advance(p->rd);
	}
}

/* The length of the frame in entry i, or 0 if it is no good. */
static udi_ubit32_t
rx_length(port_t *p, unsigned i)
{
	const udi_ubit8_t *d = rxd(p, i), *v;
	udi_ubit32_t size = get16(d + D_TLV_SIZE), len;

	if ((get16(d + D_COMP) & COMP_ERROR) || size > FRAME_AT)
		return 0;
	v = find(slot_va(p, i), size, TLV_RX_FRAG_LEN, 2, NULL);
	len = v != NULL ? get16(v) : 0;
	return len >= MIN_FRAME && len <= MAX_FRAME ? len : 0;
}

/* Take what has arrived. The switch gets the entries back in the next script,
 * so this ends after one turn of the ring. */
static void
rx_poll(port_t *p)
{
	udi_nic_rx_cb_t *cb;
	udi_ubit8_t *data;
	udi_ubit32_t len;

	if (p->rx_looping)
		return;
	p->rx_looping = TRUE;
	while (p->rd->state == ST_UP && !p->copying) {
		udi_dma_mem_barrier(p->ring.dmah);
		if (!(get16(rxd(p, p->rx_next) + D_COMP) & COMP_DONE))
			break;
		/* The rest is valid only if it is read after that. */
		udi_dma_mem_barrier(p->ring.dmah);
		udi_dma_mem_barrier(p->buf[p->rx_next / 2].dmah);
		p->rd->lively = LIVELY;
		if (!p->enabled || p->enable_cb != NULL) {
			rx_recycle(p);
			continue;
		}
		len = rx_length(p, p->rx_next);
		data = slot_va(p, p->rx_next) + FRAME_AT;
		if (len == 0 || !wanted(p, data)) {
			if (len == 0)
				p->rx_errors++;
			rx_recycle(p);
			continue;
		}
		if ((cb = p->rxq_head) == NULL)
			break;			/* nd_rx_rdy() goes on */
		p->rxq_head = cb->chain;
		cb->chain = NULL;
		cb->rx_status = 0;
		cb->rx_valid = 0;
		cb->addr_match = !(data[0] & 1) ?
				 (udi_memcmp(data, p->mac, 6) == 0 ?
				  UDI_NIC_RX_EXACT : UDI_NIC_RX_UNKNOWN) :
				 (data[0] & data[1] & data[2] & data[3] & data[4] &
				  data[5]) == 0xFF ? UDI_NIC_RX_BROADCAST :
				 UDI_NIC_RX_HASH;
		p->copying = TRUE;
		udi_buf_write(rx_copied, UDI_GCB(cb), data, len, cb->rx_buf, 0,
			      cb->rx_buf != NULL ? cb->rx_buf->buf_size : 0,
			      p->rd->path);
	}
	p->rx_looping = FALSE;
}

static void
nd_rx_rdy(udi_nic_rx_cb_t *cb)
{
	port_t *p = UDI_GCB(cb)->context;

	if (p->rxq_head == NULL)
		p->rxq_head = cb;
	else
		p->rxq_tail->chain = cb;
	while (cb->chain != NULL)
		cb = cb->chain;
	p->rxq_tail = cb;
	rx_poll(p);
	advance(p->rd);
}

/* ---- commands ------------------------------------------------------------ */

/* The switch's tables are filled in this order. Each command waits for the
 * one before it. */
enum { C_GROUP_PLAIN, C_GROUP_TAGGED, C_INGRESS, C_ACL_PLAIN, C_ACL_TAGGED, C_PORTS };
enum { C_GET, C_SET, C_VLAN_PLAIN, C_VLAN_TAGGED, C_PER_PORT };

static const char *
command_name(udi_ubit32_t step)
{
	static const char *const common[] = {
		"group add", "group add", "ingress flow add", "policy flow add",
		"policy flow add"
	};
	static const char *const port[] = {
		"port query", "port setup", "VLAN flow add", "VLAN flow add"
	};

	return step < C_PORTS ? common[step] : port[(step - C_PORTS) % C_PER_PORT];
}

/* To the processor, without the VLAN tag if the switch has added it. */
static void
group(msg_t *m, udi_ubit32_t vlan, udi_boolean_t pop)
{
	item32(m, TLV_GROUP_ID, GROUP_L2(vlan, PPORT_CPU));
	item32(m, TLV_OUT_PPORT, PPORT_CPU);
	item8(m, TLV_POP_VLAN, pop);
}

/* What all flows have. The number of the command is the flow's name. */
static void
flow(rdata_t *rd, msg_t *m, udi_ubit32_t table, udi_ubit32_t priority)
{
	item16(m, TLV_TABLE, table);
	item32(m, TLV_PRIORITY, priority);
	item32(m, TLV_HARDTIME, 0);
	item64(m, TLV_COOKIE, rd->step + 1);
}

/* The last table: a VLAN of frames from any port goes to its group. */
static void
policy(rdata_t *rd, msg_t *m, udi_ubit32_t priority, udi_ubit32_t vlan,
       udi_ubit32_t mask)
{
	flow(rd, m, TABLE_ACL, priority);
	item32(m, TLV_IN_PPORT, 0);
	item32(m, TLV_IN_PPORT_MASK, 0);
	item_n16(m, TLV_ETHERTYPE, 0);
	item_n16(m, TLV_VLAN_ID, vlan);
	item_n16(m, TLV_VLAN_ID_MASK, mask);
	item32(m, TLV_GROUP_ID, GROUP_L2(vlan, PPORT_CPU));
}

static void
send_command(rdata_t *rd)
{
	udi_ubit32_t step = rd->step, pport = 0, type, bus;
	unsigned info;
	udi_ubit8_t *kind;
	msg_t m;

	m.at = own(rd, CMD_MSG_AT);
	m.n = 0;
	kind = item(&m, TLV_CMD_TYPE, 2);
	info = list(&m, TLV_CMD_INFO);
	if (step >= C_PORTS) {
		pport = (step - C_PORTS) / C_PER_PORT + 1;
		step = C_PORTS + (step - C_PORTS) % C_PER_PORT;
	}
	type = CMD_FLOW_ADD;
	switch (step) {
	case C_GROUP_PLAIN:
	case C_GROUP_TAGGED:
		type = CMD_GROUP_ADD;
		group(&m, step == C_GROUP_PLAIN ? VLAN_PLAIN : VLAN_ANY,
		      step == C_GROUP_PLAIN);
		break;
	case C_INGRESS:			/* front-panel ports, not tunnels */
		flow(rd, &m, TABLE_INGRESS, 1);
		item32(&m, TLV_IN_PPORT, 0);
		item32(&m, TLV_IN_PPORT_MASK, 0xFFFF0000UL);
		item16(&m, TLV_GOTO_TABLE, TABLE_VLAN);
		break;
	case C_ACL_PLAIN:
		policy(rd, &m, 2, VLAN_PLAIN, 0xFFFF);
		break;
	case C_ACL_TAGGED:
		policy(rd, &m, 1, VLAN_ANY, 0);
		break;
	case C_PORTS + C_GET:
		type = CMD_GET_PORT;
		item32(&m, TLV_PORT_PPORT, pport);
		break;
	case C_PORTS + C_SET:
		/* Nobody listens to the addresses that it learns. A reset
		 * does not stop it. */
		type = CMD_SET_PORT;
		item32(&m, TLV_PORT_PPORT, pport);
		item8(&m, TLV_PORT_MODE, MODE_OF_DPA);
		item8(&m, TLV_PORT_LEARNING, 0);
		break;
	case C_PORTS + C_VLAN_PLAIN:
		/* The switch wants every frame to have a VLAN. */
		flow(rd, &m, TABLE_VLAN, 2);
		item32(&m, TLV_IN_PPORT, pport);
		item_n16(&m, TLV_VLAN_ID, 0);
		item_n16(&m, TLV_VLAN_ID_MASK, 0xFFFF);
		item_n16(&m, TLV_NEW_VLAN_ID, VLAN_PLAIN);
		item16(&m, TLV_GOTO_TABLE, TABLE_TERM_MAC);
		break;
	default:				/* C_VLAN_TAGGED */
		flow(rd, &m, TABLE_VLAN, 1);
		item32(&m, TLV_IN_PPORT, pport);
		item_n16(&m, TLV_VLAN_ID, VLAN_ANY);
		item_n16(&m, TLV_VLAN_ID_MASK, 0);
		item16(&m, TLV_GOTO_TABLE, TABLE_TERM_MAC);
		break;
	}
	put16(kind, type);
	list_end(&m, info);

	bus = rd->page.bus + CMD_MSG_AT;
	put_desc(own(rd, CMD_RING_AT + DESC_SIZE * rd->cmd_next), bus, CMD_MSG_SIZE,
		 m.n);
	udi_dma_mem_barrier(rd->page.dmah);
	wr(rd, R_RING(RING_CMD) + RING_HEAD, (rd->cmd_next + 1) % NCMD);
	rd->left = COMMAND_MS;
}

/* The answer to C_GET */
static udi_boolean_t
port_settings(rdata_t *rd, port_t *p)
{
	const udi_ubit8_t *d = own(rd, CMD_RING_AT + DESC_SIZE * rd->cmd_next);
	const udi_ubit8_t *info, *mac, *speed, *duplex, *mode;
	udi_ubit32_t size = get16(d + D_TLV_SIZE), len = 0;

	if (size > CMD_MSG_SIZE)
		return FALSE;
	info = find(own(rd, CMD_MSG_AT), size, TLV_CMD_INFO, 0, &len);
	if (info == NULL)
		return FALSE;
	mac = find(info, len, TLV_PORT_MAC, 6, NULL);
	mode = find(info, len, TLV_PORT_MODE, 1, NULL);
	speed = find(info, len, TLV_PORT_SPEED, 4, NULL);
	duplex = find(info, len, TLV_PORT_DUPLEX, 1, NULL);
	if (mac == NULL || (mac[0] & 1) || mode == NULL || *mode != MODE_OF_DPA ||
	    (mac[0] | mac[1] | mac[2] | mac[3] | mac[4] | mac[5]) == 0)
		return FALSE;
	udi_memcpy(p->factory_mac, mac, 6);
	p->mbps = speed != NULL ? get32(speed) : 0;
	p->full = duplex != NULL && *duplex != 0;
	return TRUE;
}

/* The command has been given. Has the switch finished it? */
static void
check_command(rdata_t *rd)
{
	udi_ubit8_t *d = own(rd, CMD_RING_AT + DESC_SIZE * rd->cmd_next);
	udi_ubit32_t comp;
	port_t *p;

	udi_dma_mem_barrier(rd->page.dmah);
	comp = get16(d + D_COMP);
	if (!(comp & COMP_DONE)) {
		if (rd->left == 0)
			fail(rd, "a command timed out", UDI_STAT_TIMEOUT);
		else {
			rd->left--;
			start_timer(rd, 1);
		}
		return;
	}
	udi_dma_mem_barrier(rd->page.dmah);
	if (comp & COMP_ERROR) {
		udi_debug_printf("udi_rocker: %s: error %u\n",
				 command_name(rd->step), (unsigned)(comp & COMP_ERROR));
		fail(rd, "a command was refused", UDI_STAT_HW_PROBLEM);
		return;
	}
	if (rd->step >= C_PORTS && (rd->step - C_PORTS) % C_PER_PORT == C_GET) {
		p = rd->port[(rd->step - C_PORTS) / C_PER_PORT];
		if (!port_settings(rd, p)) {
			fail(rd, "unusable port settings", UDI_STAT_HW_PROBLEM);
			return;
		}
	}
	rd->cmd_next = (udi_ubit8_t)((rd->cmd_next + 1) % NCMD);
	rd->step++;
	rd->state = ST_COMMAND;
}

/* ---- start and stop ------------------------------------------------------ */

static void
enable_answer(port_t *p, udi_status_t st)
{
	udi_nic_cb_t *cb = p->enable_cb;
	udi_nic_tx_cb_t *tx;

	p->enable_cb = NULL;
	p->enable_sent = FALSE;
	if (cb == NULL)
		return;
	if (st != UDI_OK)
		p->enabled = FALSE;
	udi_nsr_enable_ack(cb, st);
	if (st == UDI_OK) {
		tx = p->tx_idle;
		p->tx_idle = NULL;
		tx_return(p, tx);
	}
}

static void
links_down(rdata_t *rd)
{
	udi_ubit32_t i;

	for (i = 0; i < rd->nports; i++)
		if (rd->port[i] != NULL) {
			rd->port[i]->link = FALSE;
			tell_link(rd->port[i]);
		}
}

static void
fail(rdata_t *rd, const char *why, udi_status_t st)
{
	udi_channel_event_cb_t *cb = rd->bound_cb;
	udi_ubit32_t i;

	if (!rd->told)
		udi_debug_printf("udi_rocker: %s%s\n", cb != NULL ? "bind failed: " :
				 "", why);
	if (cb != NULL) {
		/* The management agent unbinds next, which releases
		 * everything. */
		rd->state = ST_DEAD;
		rd->bound_cb = NULL;
		udi_channel_event_complete(cb, st);
		return;
	}
	rd->told = TRUE;
	rd->state = ST_HOLD;
	stop_timer(rd);
	for (i = 0; i < rd->nports; i++)
		enable_answer(rd->port[i], st);
	links_down(rd);
	start_timer(rd, RETRY_MS);
}

/* Both ports and DMA stop with a reset, and the tables are empty after it. */
static void
send_reset(rdata_t *rd)
{
	wr(rd, R_ENABLE, 0);
	wr(rd, R_ENABLE + 4, 0);
	rd->enable[0] = rd->enable[1] = 0;
	wr(rd, R_CONTROL, CONTROL_RESET);
	rd->left = RESET_MS;
}

/* The command ring has no entries after a reset. But a register that is out of
 * reach can also read as 0: the other one proves that the switch answers. */
static void
look_for_reset(rdata_t *rd)
{
	rd->at = rr(rd, R_RING(RING_CMD) + RING_SIZE);
	(void)rr(rd, R_BOGUS);
}

static void
reset_looked(rdata_t *rd)
{
	udi_ubit32_t size = value(rd, rd->at), bogus = value(rd, rd->at + 1);
	udi_boolean_t done = size == 0 && bogus == BOGUS_VALUE;

	if (rd->state == ST_QUIETING) {
		/* All ones can mean that the switch has gone, but also that
		 * only its registers have. It could still write then. */
		if (done || rd->left == 0) {
			rd->unsafe = !done;
			rd->state = ST_GONE;
			return;
		}
	} else if (done) {
		rd->step = 0;
		rd->state = ST_COMMAND;
		return;
	} else if (rd->left == 0) {
		fail(rd, bogus == BOGUS_VALUE ? "no reset" :
		     "the switch does not answer", UDI_STAT_HW_PROBLEM);
		return;
	}
	rd->left--;
	start_timer(rd, 1);
}

static void
event_fill(rdata_t *rd, unsigned i)
{
	put_desc(own(rd, EVENT_RING_AT + DESC_SIZE * i),
		 rd->page.bus + EVENT_MSG_AT + EVENT_MSG_SIZE * i, EVENT_MSG_SIZE, 0);
}

/* The rings for commands and events go with the first command. */
static void
own_rings(rdata_t *rd)
{
	unsigned i;

	udi_memset(rd->page.va, 0, PAGE);
	for (i = 0; i < NEVENT; i++)
		event_fill(rd, i);
	rd->cmd_next = rd->event_next = 0;
	rd->event_want = rd->event_head = NEVENT - 1;
	udi_dma_mem_barrier(rd->page.dmah);
	wr_ring(rd, RING_CMD, rd->page.bus + CMD_RING_AT, NCMD);
	wr_ring(rd, RING_EVENT, rd->page.bus + EVENT_RING_AT, NEVENT);
	wr(rd, R_RING(RING_EVENT) + RING_HEAD, NEVENT - 1);
}

static void
port_rings(rdata_t *rd, port_t *p)
{
	unsigned i;

	tx_drop_ring(p);
	udi_memset(p->ring.va, 0, PAGE);
	for (i = 0; i < rd->nrx; i++)
		rx_fill(p, i);
	p->rx_next = 0;
	p->rx_want = p->rx_head = rd->nrx - 1;
	udi_dma_mem_barrier(p->ring.dmah);
	wr_ring(rd, RING_TX(p->i), p->ring.bus, rd->ntx);
	wr_ring(rd, RING_RX(p->i), p->ring.bus + RX_RING_AT, rd->nrx);
	wr(rd, R_RING(RING_RX(p->i)) + RING_HEAD, rd->nrx - 1);
}

/* ---- work while the switch is up ----------------------------------------- */

/* The bit of port i in one half of a 64-bit register */
static udi_ubit32_t
port_bit(udi_ubit32_t i, int half)
{
	return (i + 1) / 32 == (udi_ubit32_t)half ? 1UL << (i + 1) % 32 : 0;
}

static void
rang(rdata_t *rd)
{
	udi_ubit32_t i, link[2];
	udi_boolean_t read = rd->at != 0, up;
	port_t *p;

	link[0] = link[1] = 0;
	if (read) {
		link[0] = value(rd, rd->at);
		link[1] = value(rd, rd->at + 1);
		if (link[0] & 1) {		/* there is no such port */
			fail(rd, "the switch does not answer", UDI_STAT_HW_PROBLEM);
			return;
		}
		/* A reset that is not ours looks like links that go down, but
		 * it also disables the ports. */
		if (value(rd, rd->at + 2) != rd->enable[0] ||
		    value(rd, rd->at + 3) != rd->enable[1]) {
			udi_debug_printf("udi_rocker: the switch lost its settings\n");
			rd->want_reset = TRUE;
			return;
		}
	}
	for (i = 0; i < rd->nports; i++) {
		p = rd->port[i];
		if (p->enable_sent)
			enable_answer(p, UDI_OK);
		if (read) {
			up = p->enabled && p->enable_cb == NULL &&
			     ((link[0] & port_bit(i, 0)) || (link[1] & port_bit(i, 1)));
			if (up != p->link)
				udi_debug_printf("udi_rocker: port %u: link %s\n",
						 (unsigned)i + 1, up ? "up" : "down");
			p->link = up;
			tell_link(p);
			tx_start(p);
		}
		tx_reclaim(p);
	}
}

/* Tell the switch what has changed. FALSE: nothing has. */
static udi_boolean_t
ring_doorbells(rdata_t *rd)
{
	udi_ubit32_t i, bits[2];
	port_t *p;

	if (rd->event_head != rd->event_want) {
		udi_dma_mem_barrier(rd->page.dmah);
		rd->event_head = rd->event_want;
		wr(rd, R_RING(RING_EVENT) + RING_HEAD, rd->event_head);
	}
	if (rd->want_enable) {
		bits[0] = bits[1] = 0;
		for (i = 0; i < rd->nports; i++) {
			p = rd->port[i];
			if (!p->enabled)
				continue;
			bits[0] |= port_bit(i, 0);
			bits[1] |= port_bit(i, 1);
			if (p->enable_cb != NULL) {
				rx_poll(p);	/* drops what is old */
				p->enable_sent = TRUE;
			}
		}
		wr(rd, R_ENABLE, rd->enable[0] = bits[0]);
		wr(rd, R_ENABLE + 4, rd->enable[1] = bits[1]);
		rd->want_enable = FALSE;
		rd->want_link = TRUE;
	}
	for (i = 0; i < rd->nports; i++) {
		p = rd->port[i];
		if (p->tx_head == p->tx_prod && p->rx_head == p->rx_want)
			continue;
		udi_dma_mem_barrier(p->ring.dmah);
		if (p->tx_head != p->tx_prod) {
			p->tx_head = p->tx_prod;
			wr(rd, R_RING(RING_TX(i)) + RING_HEAD, p->tx_head);
		}
		if (p->rx_head != p->rx_want) {
			p->rx_head = p->rx_want;
			wr(rd, R_RING(RING_RX(i)) + RING_HEAD, p->rx_head);
		}
	}
	if (rd->n == 0 && !rd->want_link)
		return FALSE;
	rd->at = 0;
	if (rd->want_link) {
		/* After the events' entries went back: a change after this
		 * makes a new event. Never entry 0, which stands for none. */
		rd->want_link = FALSE;
		if (rd->n == 0)
			(void)rr(rd, R_PORT_COUNT);
		rd->at = rr(rd, R_LINK);
		(void)rr(rd, R_LINK + 4);
		(void)rr(rd, R_ENABLE);
		(void)rr(rd, R_ENABLE + 4);
	}
	return TRUE;
}

/* The only events are changes of the link. The register has the state of all
 * ports, also if there were more events than entries. */
static void
take_events(rdata_t *rd)
{
	udi_dma_mem_barrier(rd->page.dmah);
	while (get16(own(rd, EVENT_RING_AT + DESC_SIZE * rd->event_next) + D_COMP) &
	       COMP_DONE) {
		event_fill(rd, rd->event_next);
		rd->event_want = rd->event_next;
		rd->event_next = (udi_ubit8_t)((rd->event_next + 1) % NEVENT);
		rd->want_link = TRUE;
	}
}

static void
look(rdata_t *rd)
{
	udi_ubit32_t i;
	port_t *p;

	if (rd->lively > 0)
		rd->lively--;
	take_events(rd);
	for (i = 0; i < rd->nports; i++) {
		p = rd->port[i];
		rx_poll(p);
		tx_reclaim(p);
		if (p->tx_cons == p->tx_prod)
			p->tx_stalled = 0;
		else if ((p->tx_stalled += rd->interval) >= TX_STALL_MS) {
			udi_debug_printf("udi_rocker: port %u: transmit timeout\n",
					 (unsigned)i + 1);
			rd->want_reset = TRUE;
			return;
		}
	}
}

static udi_boolean_t
any_enabled(rdata_t *rd)
{
	udi_ubit32_t i;

	for (i = 0; i < rd->nports; i++)
		if (rd->port[i]->enabled)
			return TRUE;
	return FALSE;
}

static void
step_up(rdata_t *rd)
{
	if (rd->expired) {
		rd->expired = FALSE;
		look(rd);
	}
	if (rd->want_reset) {
		udi_debug_printf("udi_rocker: reset\n");
		rd->n_resets++;
		rd->state = ST_RESET;
		links_down(rd);
		rd->again = TRUE;
		return;
	}
	if (ring_doorbells(rd))
		run(rd, rang);
	if (!rd->timer_on && !rd->expired && any_enabled(rd))
		start_timer(rd, rd->lively > 0 ? BUSY_MS : IDLE_MS);
}

/* ---- the engine ---------------------------------------------------------- */

static void next_alloc(rdata_t *rd);

/* No flow of the port is left: finish the client's unbind. */
static void
nic_leaves(port_t *p)
{
	udi_nic_cb_t *cb = p->nic_unbind;
	udi_nic_rx_cb_t *rx;
	udi_nic_tx_cb_t *tx;

	/* The transmit cbs are ours, and so are the receive cbs that the
	 * client has not got back. */
	while ((rx = p->rxq_head) != NULL) {
		p->rxq_head = rx->chain;
		if (rx->rx_buf != NULL)
			udi_buf_free(rx->rx_buf);
		udi_cb_free(UDI_GCB(rx));
	}
	while ((tx = p->tx_idle) != NULL) {
		p->tx_idle = tx->chain;
		if (tx->tx_buf != NULL)
			udi_buf_free(tx->tx_buf);
		udi_cb_free(UDI_GCB(tx));
	}
	udi_channel_close(p->tx_channel);
	udi_channel_close(p->rx_channel);
	p->nic_unbind = NULL;
	p->nic_bound = FALSE;
	udi_nsr_unbind_ack(cb, UDI_OK);
}

/* Finish what waits for a copy or a status cb. TRUE: a port is in use. */
static udi_boolean_t
ports_in_use(rdata_t *rd, udi_boolean_t *copying)
{
	udi_boolean_t in_use = FALSE;
	udi_ubit32_t i;
	port_t *p;

	*copying = FALSE;
	for (i = 0; i < rd->nports; i++) {
		if ((p = rd->port[i]) == NULL)
			continue;
		if (p->nic_unbind != NULL && !p->copying && !p->status_busy)
			nic_leaves(p);
		*copying |= p->copying;
		in_use |= p->nic_bound;
	}
	return in_use;
}

static void
bound(rdata_t *rd)
{
	udi_channel_event_cb_t *cb = rd->bound_cb;
	udi_ubit32_t i;
	const udi_ubit8_t *m;

	rd->running = TRUE;
	rd->bound_cb = NULL;
	for (i = 0; i < rd->nports; i++) {
		m = rd->port[i]->factory_mac;
		udi_debug_printf("udi_rocker: port %u: %02x:%02x:%02x:%02x:%02x:%02x, "
				 "%u Mb/s\n", (unsigned)i + 1, m[0], m[1], m[2], m[3],
				 m[4], m[5], (unsigned)rd->port[i]->mbps);
	}
	udi_channel_event_complete(cb, UDI_OK);
}

static void
commanded(rdata_t *rd)
{
	rd->state = ST_COMMANDED;
	check_command(rd);
}

static void
ringed(rdata_t *rd)
{
	if (++rd->step < rd->nports)
		return;
	rd->state = ST_UP;
	rd->told = FALSE;
	rd->want_enable = any_enabled(rd);
	if (rd->bound_cb != NULL)
		bound(rd);
}

static void
reset_sent(rdata_t *rd)
{
	rd->state = rd->state == ST_QUIET ? ST_QUIETING : ST_RESETTING;
}

/* One step. It ends with something to wait for, or with `again' set if there
 * is more to do at once. */
static void
step(rdata_t *rd)
{
	udi_boolean_t copying, in_use = ports_in_use(rd, &copying);

	if (rd->waiting || rd->state == ST_BIND)
		return;
	if (rd->unbind != NULL && rd->state < ST_QUIET) {
		if (in_use || copying)
			return;			/* the children go first */
		stop_timer(rd);
		rd->running = FALSE;
		rd->state = rd->started ? ST_QUIET : ST_GONE;
	}
	switch (rd->state) {
	case ST_ALLOC:
		next_alloc(rd);
		return;
	case ST_RESET:
		if (copying)
			return;
		stop_timer(rd);
		rd->want_reset = FALSE;
		/* FALLTHROUGH */
	case ST_QUIET:
		send_reset(rd);
		run(rd, reset_sent);
		return;
	case ST_RESETTING:
	case ST_QUIETING:
		if (rd->timer_on)
			return;
		rd->expired = FALSE;
		look_for_reset(rd);
		run(rd, reset_looked);
		return;
	case ST_COMMAND:
		if (rd->step == C_PORTS + C_PER_PORT * rd->nports) {
			rd->step = 0;
			rd->state = ST_RINGS;
			rd->again = TRUE;
			return;
		}
		if (rd->step == 0)
			own_rings(rd);
		send_command(rd);
		run(rd, commanded);
		return;
	case ST_COMMANDED:
		if (!rd->expired)
			return;
		rd->expired = FALSE;
		check_command(rd);
		rd->again = rd->state == ST_COMMAND;
		return;
	case ST_RINGS:
		port_rings(rd, rd->port[rd->step]);
		run(rd, ringed);
		return;
	case ST_UP:
		step_up(rd);
		return;
	case ST_HOLD:
		if (rd->expired) {
			rd->state = ST_RESET;
			rd->n_resets++;
			rd->again = TRUE;
		}
		return;
	case ST_GONE:
		if (rd->unbind != NULL && rd->bus_gcb != NULL) {
			rd->waiting = TRUE;	/* for the end */
			udi_bus_unbind_req(UDI_MCB(rd->bus_gcb, udi_bus_bind_cb_t));
		}
		return;
	default:				/* ST_DEAD */
		return;
	}
}

/* Callbacks can arrive before the call that asks for them returns. The loop
 * keeps thousands of them from piling up on the stack. */
static void
advance(rdata_t *rd)
{
	rd->again = TRUE;
	if (rd->looping)
		return;
	rd->looping = TRUE;
	while (rd->again) {
		rd->again = FALSE;
		step(rd);
	}
	rd->looping = FALSE;
}

/* ---- bind, in the order of the functions --------------------------------- */

static void
bus_channel_event_ind(udi_channel_event_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	if (cb->event != UDI_CHANNEL_BOUND) {
		udi_channel_event_complete(cb, UDI_OK);
		return;
	}
	rd->bound_cb = cb;
	rd->regs = UDI_NULL_PIO_HANDLE;
	udi_bus_bind_req(UDI_MCB(cb->params.parent_bound.bind_cb, udi_bus_bind_cb_t));
}

/* Fill in a page. FALSE: the bind has failed. */
static udi_boolean_t
take_page(rdata_t *rd, page_t *page, udi_dma_handle_t h, void *mem,
	  udi_boolean_t single, udi_scgth_t *sg)
{
	if (mem == NULL) {
		fail(rd, "no DMA memory", UDI_STAT_RESOURCE_UNAVAIL);
		return FALSE;
	}
	page->va = mem;
	page->dmah = h;
	if (!single || sg->scgth_num_elements != 1 ||
	    !(sg->scgth_format & UDI_SCGTH_32) ||
	    sg->scgth_elements.el32p[0].block_length < PAGE) {
		fail(rd, "DMA memory in pieces", UDI_STAT_RESOURCE_UNAVAIL);
		return FALSE;
	}
	page->bus = sg->scgth_elements.el32p[0].block_busaddr;
	return TRUE;
}

static void
got_port_page(udi_cb_t *gcb, udi_dma_handle_t h, void *mem, udi_size_t gap,
	      udi_boolean_t single, udi_scgth_t *sg, udi_boolean_t must_swap)
{
	rdata_t *rd = gcb->context;
	port_t *p = rd->port[rd->step];

	(void)gap;
	(void)must_swap;
	rd->waiting = FALSE;
	if (take_page(rd, p->npages == 0 ? &p->ring : &p->buf[p->npages - 1], h, mem,
		      single, sg) && ++p->npages == 1 + (rd->nrx + rd->ntx) / 2)
		rd->step++;
	advance(rd);
}

static void
got_port_gcb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;
	port_t *p = rd->port[rd->step];

	new_cb->context = p;
	p->status_gcb = new_cb;
	rd->waiting = FALSE;
	advance(rd);
}

static void
got_port(udi_cb_t *gcb, void *mem)
{
	rdata_t *rd = gcb->context;
	port_t *p = mem;

	p->rd = rd;
	p->i = rd->step;
	rd->port[rd->step] = p;
	rd->waiting = FALSE;
	advance(rd);
}

/* Whatever port number `step' does not have yet */
static void
next_alloc(rdata_t *rd)
{
	port_t *p;

	if (rd->step == rd->nports) {
		rd->state = ST_RESET;
		rd->started = TRUE;
		rd->again = TRUE;
		return;
	}
	p = rd->port[rd->step];
	rd->waiting = TRUE;
	if (p == NULL)
		udi_mem_alloc(got_port, rd->bus_gcb, sizeof (port_t), 0);
	else if (p->status_gcb == NULL)
		udi_cb_alloc(got_port_gcb, rd->bus_gcb, CB_GCB, UDI_NULL_CHANNEL);
	else
		udi_dma_mem_alloc(got_port_page, rd->bus_gcb, rd->constraints,
				  UDI_DMA_IN | UDI_DMA_OUT | UDI_DMA_LITTLE_ENDIAN, 1,
				  PAGE, 0);
}

static void
probed(rdata_t *rd)
{
	udi_ubit32_t bogus = value(rd, rd->at), test = value(rd, rd->at + 2);
	udi_ubit32_t ports = value(rd, rd->at + 3);

	if (bogus != BOGUS_VALUE || test != 2 * TEST_VALUE) {
		udi_debug_printf("udi_rocker: registers read %08x, %08x\n",
				 (unsigned)bogus, (unsigned)test);
		fail(rd, "not a Rocker switch", UDI_STAT_CANNOT_BIND);
		return;
	}
	if (ports < 1 || ports > MAX_PORTS) {
		udi_debug_printf("udi_rocker: %u ports\n", (unsigned)ports);
		fail(rd, "no usable number of ports", UDI_STAT_CANNOT_BIND);
		return;
	}
	udi_debug_printf("udi_rocker: switch %08x%08x, %u port%s\n",
			 (unsigned)value(rd, rd->at + 5), (unsigned)value(rd, rd->at + 4),
			 (unsigned)ports, ports == 1 ? "" : "s");
	rd->nports = ports;
	rd->nrx = ports > MANY_PORTS ? NRX / 2 : NRX;
	rd->ntx = ports > MANY_PORTS ? NTX / 2 : NTX;
	rd->step = 0;
	rd->state = ST_ALLOC;
}

static void
got_page(udi_cb_t *gcb, udi_dma_handle_t h, void *mem, udi_size_t gap,
	 udi_boolean_t single, udi_scgth_t *sg, udi_boolean_t must_swap)
{
	rdata_t *rd = gcb->context;

	(void)gap;
	(void)must_swap;			/* all accesses are by byte */
	if (!take_page(rd, &rd->page, h, mem, single, sg))
		return;
	rd->at = rr(rd, R_BOGUS);
	wr(rd, R_TEST, TEST_VALUE);
	(void)rr(rd, R_TEST);
	(void)rr(rd, R_PORT_COUNT);
	(void)rr(rd, R_SWITCH_ID);
	(void)rr(rd, R_SWITCH_ID + 4);
	run(rd, probed);
}

static void
got_constraints(udi_cb_t *gcb, udi_dma_constraints_t constraints, udi_status_t st)
{
	rdata_t *rd = gcb->context;

	if (st != UDI_OK) {
		fail(rd, "DMA constraints refused", st);
		return;
	}
	rd->constraints = constraints;
	udi_dma_mem_alloc(got_page, gcb, constraints, UDI_DMA_IN | UDI_DMA_OUT |
			  UDI_DMA_LITTLE_ENDIAN, 1, PAGE, 0);
}

static void
got_path(udi_cb_t *gcb, udi_buf_path_t path)
{
	static const udi_dma_constraints_attr_spec_t attrs[] = {
		{ UDI_DMA_ADDRESSABLE_BITS, 32 },
		{ UDI_DMA_SCGTH_MAX_ELEMENTS, 1 },
		{ UDI_DMA_SCGTH_FORMAT, UDI_SCGTH_32 | UDI_SCGTH_DRIVER_MAPPED },
		{ UDI_DMA_ELEMENT_ALIGNMENT_BITS, 3 }
	};
	rdata_t *rd = gcb->context;

	rd->path = path;
	rd->have_path = TRUE;
	udi_dma_constraints_attr_set(got_constraints, gcb, rd->constraints, attrs,
				     NELEM(attrs), 0);
}

static void
got_regs(udi_cb_t *gcb, udi_pio_handle_t h)
{
	rdata_t *rd = gcb->context;

	rd->regs = h;
	udi_buf_path_alloc(got_path, gcb);
}

static void
got_mem(udi_cb_t *gcb, void *mem)
{
	rdata_t *rd = gcb->context;

	rd->mem = mem;
	udi_pio_map(got_regs, gcb, UDI_PCI_BAR_0, 0, REG_SIZE, script_list,
		    NELEM(script_list), UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER,
		    0, 0);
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
	udi_mem_alloc(got_mem, gcb, SCRIPT_SIZE, UDI_MEM_MOVABLE);
}

static void
bus_bind_ack(udi_bus_bind_cb_t *cb, udi_dma_constraints_t constraints,
	     udi_ubit8_t endianness, udi_status_t st)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	(void)endianness;
	if (st != UDI_OK) {
		udi_cb_free(UDI_GCB(cb));
		fail(rd, "no bus", st);
		return;
	}
	rd->bus_gcb = UDI_GCB(cb);
	rd->constraints = constraints;
	rd->have_constraints = TRUE;
	udi_cb_alloc(got_gcb, rd->bus_gcb, CB_GCB, UDI_NULL_CHANNEL);
}

/* ---- unbind -------------------------------------------------------------- */

static void
release(rdata_t *rd)
{
	udi_ubit32_t i;
	port_t *p;
	int k;

	if (rd->unsafe)			/* the switch may still write to it */
		udi_debug_printf("udi_rocker: no reset, DMA memory lost\n");
	for (i = 0; i < rd->nports; i++) {
		if ((p = rd->port[i]) == NULL)
			continue;
		if (!rd->unsafe && p->ring.va != NULL)
			udi_dma_free(p->ring.dmah);
		for (k = 0; k < NBUF && !rd->unsafe; k++)
			if (p->buf[k].va != NULL)
				udi_dma_free(p->buf[k].dmah);
		if (p->status_gcb != NULL)
			udi_cb_free(p->status_gcb);
		udi_mem_free(p);
		rd->port[i] = NULL;
	}
	if (rd->page.va != NULL && !rd->unsafe)
		udi_dma_free(rd->page.dmah);
	if (rd->have_path)
		udi_buf_path_free(rd->path);
	udi_pio_unmap(rd->regs);
	if (rd->mem != NULL)
		udi_mem_free(rd->mem);
	if (rd->have_constraints)
		udi_dma_constraints_free(rd->constraints);
	if (rd->io_gcb != NULL)
		udi_cb_free(rd->io_gcb);
	if (rd->timer_gcb != NULL)
		udi_cb_free(rd->timer_gcb);
}

static void
bus_unbind_ack(udi_bus_bind_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_mgmt_cb_t *mgmt = rd->unbind;

	release(rd);
	udi_cb_free(UDI_GCB(cb));
	rd->bus_gcb = NULL;
	rd->unbind = NULL;
	udi_debug_printf("udi_rocker: unbound, %u resets\n",
			 (unsigned)rd->n_resets);
	udi_devmgmt_ack(mgmt, 0, UDI_OK);
}

/* ---- udi_nic network driver ---------------------------------------------- */

static port_t *
port_of(udi_cb_t *gcb)
{
	chan_t *ch = gcb->context;
	rdata_t *rd = ch->rdata;

	udi_assert(ch->child_ID < rd->nports);
	return rd->port[ch->child_ID];
}

static void
nd_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

static void
got_tx_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	port_t *p = port_of(gcb);
	udi_nic_tx_cb_t *tx = UDI_MCB(new_cb, udi_nic_tx_cb_t);
	udi_nic_bind_cb_t *cb = UDI_MCB(gcb, udi_nic_bind_cb_t);

	new_cb->context = p;
	tx->tx_buf = NULL;
	tx->chain = p->tx_idle;
	p->tx_idle = tx;
	if (++p->ntxcb < NTXCB) {
		udi_cb_alloc(got_tx_cb, gcb, CB_NIC_TX, p->tx_channel);
		return;
	}
	cb->media_type = UDI_NIC_GIGETHER;	/* the fastest that UDI knows */
	cb->min_pdu_size = 0;			/* the usual ones */
	cb->max_pdu_size = 0;
	cb->rx_hw_threshold = 2;
	cb->capabilities = 0;
	cb->max_perfect_multicast = MAX_MCAST;
	cb->max_total_multicast = MAX_MCAST;
	cb->mac_addr_len = 6;
	udi_memcpy(cb->mac_addr, p->mac, 6);
	udi_nsr_bind_ack(cb, UDI_OK);
}

static void
got_rx_channel(udi_cb_t *gcb, udi_channel_t channel)
{
	port_t *p = port_of(gcb);

	p->rx_channel = channel;
	p->ntxcb = 0;
	udi_cb_alloc(got_tx_cb, gcb, CB_NIC_TX, p->tx_channel);
}

static void
got_tx_channel(udi_cb_t *gcb, udi_channel_t channel)
{
	port_t *p = port_of(gcb);

	p->tx_channel = channel;
	udi_channel_spawn(got_rx_channel, gcb, gcb->channel, p->rx_spawn_idx, OPS_RX, p);
}

static void
nd_bind_req(udi_nic_bind_cb_t *cb, udi_index_t tx_idx, udi_index_t rx_idx)
{
	chan_t *ch = UDI_GCB(cb)->context;
	rdata_t *rd = ch->rdata;
	port_t *p;

	if (!rd->running || rd->unbind != NULL || ch->child_ID >= rd->nports ||
	    rd->port[ch->child_ID]->nic_bound) {
		udi_nsr_bind_ack(cb, UDI_STAT_CANNOT_BIND);
		return;
	}
	p = rd->port[ch->child_ID];
	p->nic_bound = TRUE;
	/* nothing of an earlier client */
	p->promisc = p->allmulti = p->too_many = FALSE;
	p->nmcast = 0;
	udi_memcpy(p->mac, p->factory_mac, 6);
	p->nic_channel = UDI_GCB(cb)->channel;
	p->rx_spawn_idx = rx_idx;
	udi_channel_spawn(got_tx_channel, UDI_GCB(cb), p->nic_channel, tx_idx, OPS_TX,
			  p);
}

/* The client leaves or pauses. */
static void
disable(port_t *p)
{
	enable_answer(p, UDI_STAT_ABORTED);
	p->enabled = FALSE;
	p->link = p->link_told = FALSE;
	tx_drop_queue(p);
	p->rd->want_enable = TRUE;
}

static void
nd_unbind_req(udi_nic_cb_t *cb)
{
	port_t *p = port_of(UDI_GCB(cb));

	p->nic_unbind = cb;
	disable(p);
	advance(p->rd);
}

static void
nd_enable_req(udi_nic_cb_t *cb)
{
	port_t *p = port_of(UDI_GCB(cb));

	if (p->enabled || p->nic_unbind != NULL || p->rd->state == ST_HOLD) {
		udi_nsr_enable_ack(cb, p->rd->state == ST_HOLD ? UDI_STAT_HW_PROBLEM :
				   UDI_STAT_INVALID_STATE);
		return;
	}
	p->enabled = TRUE;
	p->enable_cb = cb;
	p->rd->want_enable = TRUE;
	advance(p->rd);
}

static void
nd_disable_req(udi_nic_cb_t *cb)
{
	port_t *p = port_of(UDI_GCB(cb));

	udi_cb_free(UDI_GCB(cb));	/* this request has no answer */
	disable(p);
	advance(p->rd);
}

/* The complete new set of addresses is in the buffer, from `indicator' on. */
static udi_status_t
set_multicast(port_t *p, udi_nic_ctrl_cb_t *cb)
{
	udi_size_t n = cb->data_buf != NULL ? cb->data_buf->buf_size / 6 : 0;

	if (cb->indicator > n)
		return UDI_STAT_NOT_UNDERSTOOD;
	n -= cb->indicator;
	p->too_many = n > MAX_MCAST;
	p->nmcast = p->too_many ? 0 : (udi_ubit8_t)n;
	if (p->nmcast > 0)
		udi_buf_read(cb->data_buf, cb->indicator * 6, n * 6, p->mcast);
	return UDI_OK;
}

static udi_status_t
set_mac(port_t *p, udi_nic_ctrl_cb_t *cb)
{
	udi_ubit8_t a[6];

	if (cb->data_buf == NULL || cb->data_buf->buf_size != 6)
		return UDI_STAT_NOT_UNDERSTOOD;
	udi_buf_read(cb->data_buf, 0, 6, a);
	if ((a[0] & 1) || (a[0] | a[1] | a[2] | a[3] | a[4] | a[5]) == 0)
		return UDI_STAT_NOT_UNDERSTOOD;
	udi_memcpy(p->mac, a, 6);
	return UDI_OK;
}

static void
mac_copied(udi_cb_t *gcb, udi_buf_t *buf)
{
	udi_nic_ctrl_cb_t *cb = UDI_MCB(gcb, udi_nic_ctrl_cb_t);

	cb->data_buf = buf;
	cb->indicator = 6;
	udi_nsr_ctrl_ack(cb, UDI_OK);
}

static void
nd_ctrl_req(udi_nic_ctrl_cb_t *cb)
{
	port_t *p = port_of(UDI_GCB(cb));
	udi_status_t st = UDI_OK;

	switch (cb->command) {
	case UDI_NIC_PROMISC_ON:
	case UDI_NIC_PROMISC_OFF:
		p->promisc = cb->command == UDI_NIC_PROMISC_ON;
		break;
	case UDI_NIC_ALLMULTI_ON:
	case UDI_NIC_ALLMULTI_OFF:
		p->allmulti = cb->command == UDI_NIC_ALLMULTI_ON;
		break;
	case UDI_NIC_ADD_MULTI:
	case UDI_NIC_DEL_MULTI:
		st = set_multicast(p, cb);
		break;
	case UDI_NIC_SET_CURR_MAC:
		st = set_mac(p, cb);
		break;
	case UDI_NIC_GET_CURR_MAC:
	case UDI_NIC_GET_FACT_MAC:
		udi_buf_write(mac_copied, UDI_GCB(cb),
			      cb->command == UDI_NIC_GET_CURR_MAC ? p->mac :
			      p->factory_mac, 6, cb->data_buf, 0,
			      cb->data_buf != NULL ? cb->data_buf->buf_size : 0,
			      p->rd->path);
		return;
	case UDI_NIC_HW_RESET:			/* this resets every port */
		if (p->rd->state != ST_UP)
			st = UDI_STAT_INVALID_STATE;
		else
			p->rd->want_reset = TRUE;
		break;
	default:
		st = UDI_STAT_NOT_SUPPORTED;
	}
	udi_nsr_ctrl_ack(cb, st);
	advance(p->rd);
}

static void
nd_info_req(udi_nic_info_cb_t *cb, udi_boolean_t reset_statistics)
{
	port_t *p = port_of(UDI_GCB(cb));

	cb->interface_is_active = p->enabled;
	cb->link_is_active = p->link;
	cb->is_full_duplex = p->link && p->full;
	cb->link_mbps = p->link ? p->mbps : 0;
	cb->link_bps = 0;
	cb->tx_packets = p->tx_packets;
	cb->rx_packets = p->rx_packets;
	cb->tx_errors = p->tx_errors;
	cb->rx_errors = p->rx_errors;
	cb->tx_discards = p->tx_discards;
	cb->rx_discards = 0;
	cb->tx_underrun = 0;
	cb->rx_overrun = 0;		/* the switch does not tell */
	cb->collisions = 0;
	if (reset_statistics)
		p->tx_packets = p->rx_packets = p->tx_errors = p->rx_errors =
			p->tx_discards = 0;
	udi_nsr_info_ack(cb);
}

/* ---- management ---------------------------------------------------------- */

static void
usage_ind(udi_usage_cb_t *cb, udi_ubit8_t level)
{
	(void)level;
	udi_usage_res(cb);
}

static void
string_attr(udi_instance_attr_list_t *a, const char *name, const char *v)
{
	udi_strcpy(a->attr_name, name);
	udi_strcpy((char *)a->attr_value, v);
	a->attr_length = (udi_ubit8_t)(udi_strlen(v) + 1);
	a->attr_type = UDI_ATTR_STRING;
}

static void
enumerate_req(udi_enumerate_cb_t *cb, udi_ubit8_t level)
{
	static const char hex[] = "0123456789ABCDEF";
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_instance_attr_list_t *a = cb->attr_list;
	port_t *p;
	char id[13], where[3];
	int i;

	switch (level) {
	case UDI_ENUMERATE_START:
	case UDI_ENUMERATE_START_RESCAN:
		rd->enum_pos = 0;
		/* FALLTHROUGH */
	case UDI_ENUMERATE_NEXT:
		if (!rd->running || rd->enum_pos >= rd->nports)
			break;
		p = rd->port[rd->enum_pos];
		udi_strcpy(a[0].attr_name, "if_num");
		UDI_ATTR32_SET(a[0].attr_value, rd->enum_pos);
		a[0].attr_length = sizeof (udi_ubit32_t);
		a[0].attr_type = UDI_ATTR_UBIT32;
		string_attr(&a[1], "if_media", "eth");
		for (i = 0; i < 12; i++)
			id[i] = hex[p->factory_mac[i / 2] >> (i % 2 ? 0 : 4) & 15];
		id[12] = 0;
		string_attr(&a[2], "identifier", id);
		i = 0;
		if (rd->enum_pos >= 10)
			where[i++] = hex[rd->enum_pos / 10];
		where[i++] = hex[rd->enum_pos % 10];
		where[i] = 0;
		string_attr(&a[3], "address_locator", where);
		cb->attr_valid_length = 4;
		cb->child_ID = rd->enum_pos++;
		udi_enumerate_ack(cb, UDI_ENUMERATE_OK, OPS_CTRL);
		return;
	case UDI_ENUMERATE_RELEASE:
		udi_enumerate_ack(cb, UDI_ENUMERATE_RELEASED, 0);
		return;
	default:			/* the ports never change */
		udi_enumerate_ack(cb, UDI_ENUMERATE_FAILED, 0);
		return;
	}
	udi_enumerate_ack(cb, UDI_ENUMERATE_DONE, 0);
}

static void
devmgmt_req(udi_mgmt_cb_t *cb, udi_ubit8_t mgmt_op, udi_ubit8_t parent_id)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	(void)parent_id;
	if (mgmt_op != UDI_DMGMT_UNBIND || rd->bus_gcb == NULL || rd->unbind != NULL) {
		udi_devmgmt_ack(cb, 0, UDI_OK);
		return;
	}
	rd->unbind = cb;
	advance(rd);
}

static void
final_cleanup_req(udi_mgmt_cb_t *cb)
{
	udi_final_cleanup_ack(cb);
}

/* ---- init tables --------------------------------------------------------- */

static udi_mgmt_ops_t mgmt_ops = {
	usage_ind, enumerate_req, devmgmt_req, final_cleanup_req
};
static udi_bus_device_ops_t bus_ops = {
	bus_channel_event_ind, bus_bind_ack, bus_unbind_ack,
	udi_intr_attach_ack_unused, udi_intr_detach_ack_unused
};
static udi_nd_ctrl_ops_t nd_ctrl_ops = {
	nd_channel_event_ind, nd_bind_req, nd_unbind_req, nd_enable_req,
	nd_disable_req, nd_ctrl_req, nd_info_req
};
static udi_nd_tx_ops_t nd_tx_ops = {
	nd_channel_event_ind, nd_tx_req, nd_tx_req
};
static udi_nd_rx_ops_t nd_rx_ops = {
	nd_channel_event_ind, nd_rx_rdy
};

static const udi_ubit8_t op_flags[8] = { 0 };

static udi_primary_init_t primary_init = {
	&mgmt_ops, op_flags, 0, 4, sizeof (rdata_t), 0, 0
};
static udi_ops_init_t ops_init_list[] = {
	{ OPS_BUS, META_BUS, UDI_BUS_DEVICE_OPS_NUM, 0,
	  (udi_ops_vector_t *)&bus_ops, op_flags },
	{ OPS_CTRL, META_NIC, UDI_ND_CTRL_OPS_NUM, sizeof (chan_t),
	  (udi_ops_vector_t *)&nd_ctrl_ops, op_flags },
	{ OPS_TX, META_NIC, UDI_ND_TX_OPS_NUM, 0,
	  (udi_ops_vector_t *)&nd_tx_ops, op_flags },
	{ OPS_RX, META_NIC, UDI_ND_RX_OPS_NUM, 0,
	  (udi_ops_vector_t *)&nd_rx_ops, op_flags },
	{ 0 }
};
static udi_cb_init_t cb_init_list[] = {
	{ CB_BUS_BIND, META_BUS, UDI_BUS_BIND_CB_NUM, 0, 0, NULL },
	{ CB_NIC_STATUS, META_NIC, UDI_NIC_STATUS_CB_NUM, 0, 0, NULL },
	{ CB_NIC_TX, META_NIC, UDI_NIC_TX_CB_NUM, 0, 0, NULL },
	{ 0 }
};
static udi_gcb_init_t gcb_init_list[] = {
	{ CB_GCB, 0 },
	{ 0 }
};

udi_init_t udi_init_info = {
	&primary_init, NULL, ops_init_list, cb_init_list, gcb_init_list, NULL
};
