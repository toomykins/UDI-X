/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_hme/hme.c -- UDI network driver (udi_nic) for Sun's "Happy Meal"
 * Ethernet (HME) as a PCI function. PROVENANCE.md names the sources of the
 * hardware facts. The control flow is that of udi_pcnet. One region, strict
 * C90.
 *
 * run() decides what the chip does next. Everything that happens sets flags
 * and calls it. One PIO list runs at a time:
 *   - rd->run says that the chip should be on, rd->up that it is. A change of
 *     address, filter, duplex or transceiver, and every DMA error, is a reset
 *     and a new start with new rings.
 *   - Frames that a reset leaves unsent go back to the head of the queue.
 *     Received ones are delivered before the rings are used again.
 *   - An unbind waits until nothing holds one of the client's control blocks.
 *
 * A look at the chip every second asks the PHY for the link, reads the error
 * counters and finds a MAC that is off, a stuck transmitter or a lost
 * interrupt.
 */

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_PCI_VERSION		0x101
#define UDI_NIC_VERSION		0x101
#include <udi.h>
#include <udi_physio.h>
#include <udi_pci.h>
#include <udi_nic.h>
#include "hme_hw.h"

#define META_BUS	1
#define META_NIC	2

#define OPS_BUS		1
#define OPS_CTRL	2
#define OPS_TX		3
#define OPS_RX		4
#define OPS_INTR	5

#define CB_BUS_BIND	1
#define CB_INTR_ATTACH	2
#define CB_INTR_EVENT	3
#define CB_INTR_DETACH	4
#define CB_STATUS	5
#define CB_TX		6
#define CB_GCB		7

#define EVENT_CBS	2
#define TX_CBS		24		/* more than the ring takes */
#define RX_CBS		16		/* what we ask the client for */
#define STALL_TICKS	3

#define NRX		32		/* the smallest that the chip has */
#define NTX		16
#define PAGE		4096
#define SLOT		2048		/* two buffers per page */
#define RX_BUF		1536
#define TX_RING		2048		/* in the first page. Rings start at 2 KiB. */
#define PAGES		(1 + (NRX + NTX) / 2)
#define HEADER		14		/* the shortest frame we send */
#define MIN_FRAME	60		/* without FCS */
#define MAX_FRAME	1518		/* with a VLAN tag, without FCS */
#define FCS		4

/* ---- PIO lists --------------------------------------------------------------- */

/* The causes that interrupt. TXPAR stays off, as in Linux. */
#define CAUSES		(ST_RFIFOVF | ST_TFIFOUND | ST_TXMAX | ST_RX | ST_NORXD | \
			 ST_RXERR | ST_RXLATE | ST_RXPAR | ST_RXTAG | ST_NOEOP | ST_TX | \
			 ST_TXERR | ST_TXLATE | ST_TXTAG | ST_SLAVE | ST_SLAVEPAR)
/* An interrupt result has 16 bits: the upper half of H_STAT with the causes of
 * the lower half in two of its bits. */
#define RES_OVERFLOW	0x0080		/* ST_RFIFOVF, for ST_MIF, which is off */
#define RES_TX_FAULT	0x0040		/* ST_TFIFOUND and ST_TXMAX, with ST_NOEOP */
#define RES_NORXD	0x0002
#define RES_ERRORS	0xEC7C		/* only a reset helps */

/* words of the trans memory */
#define M_ADDR0		0		/* out: the address registers */
#define M_ADDR1		1
#define M_ADDR2		2
#define M_TXMAC		3		/* the MAC's configuration */
#define M_RXMAC		4
#define M_MIF		5		/* H_MIF_CFG */
#define M_COLL		6		/* the counters */
#define M_EXCESS	7
#define M_LATE		8
#define M_LONG		9
#define M_ALIGN		10
#define M_CRC		11
#define M_MII		12		/* in, out: four management frames */
#define M_TABLE		16		/* in: register, value, ..., 0 */
#define TABLE_MAX	36
#define M_WORDS		(M_TABLE + 2 * TABLE_MAX + 1)
#define VERIFY		1		/* added to a register's offset */

#define B2	UDI_PIO_2BYTE
#define B4	UDI_PIO_4BYTE
#define R0	UDI_PIO_R0
#define R1	UDI_PIO_R1
#define R2	UDI_PIO_R2
#define R3	UDI_PIO_R3
#define R5	UDI_PIO_R5
#define R6	UDI_PIO_R6
#define IMM(r, v)	{ UDI_PIO_LOAD_IMM + (r), B2, (v) }
#define ANDI(r, v)	{ UDI_PIO_AND_IMM + (r), B4, (v) }
#define ORI(r, v)	{ UDI_PIO_OR_IMM + (r), B4, (v) }
#define ADDI(r, v)	{ UDI_PIO_ADD_IMM + (r), B4, (v) }
#define DEC(r)		ADDI(r, 0xFFFF)
#define XOR(to, from)	{ UDI_PIO_XOR + (to), B4, (from) }
#define AND(to, from)	{ UDI_PIO_AND + (to), B4, (from) }
#define SHR(r, n)	{ UDI_PIO_SHIFT_RIGHT + (r), B4, (n) }
#define COPY(to, from)	IMM(to, 0), { UDI_PIO_OR + (to), B4, (from) }
#define ONES(r)		IMM(r, 0), DEC(r)
#define DELAY(us)	{ UDI_PIO_DELAY, 0, (us) }
#define LABEL(n)	{ UDI_PIO_LABEL, 0, (n) }
#define BR(n)		{ UDI_PIO_BRANCH, 0, (n) }
#define SKIPZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_Z }
#define SKIPNZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_NZ }
#define IN(r, reg)	{ UDI_PIO_IN + UDI_PIO_DIRECT + (r), B4, (reg) }
#define OUT(r, reg)	{ UDI_PIO_OUT + UDI_PIO_DIRECT + (r), B4, (reg) }
#define IN_AT(r, at)	{ UDI_PIO_IN_IND + (r), B4, (at) }
#define OUT_AT(r, at)	{ UDI_PIO_OUT_IND + (r), B4, (at) }
#define END(v)		{ UDI_PIO_END_IMM, B2, (v) }
#define LOAD_AT(r, at)	{ UDI_PIO_LOAD + UDI_PIO_MEM + (at), B4, (r) }
#define FROM_MEM(r, w)	IMM(R6, (w) * 4), LOAD_AT(r, R6)
#define TO_MEM(w, r)	IMM(R6, (w) * 4), { UDI_PIO_STORE + UDI_PIO_MEM + R6, B4, (r) }
#define READ(w, reg)	IN(R0, reg), TO_MEM(w, R0)
#define COUNTER(w, reg)	READ(w, reg), IMM(R0, 0), OUT(R0, reg)
#define COUNTERS \
	COUNTER(M_COLL, H_COLL), COUNTER(M_EXCESS, H_COLL_EXCESS), \
	COUNTER(M_LATE, H_COLL_LATE), COUNTER(M_LONG, H_RX_LONG), \
	COUNTER(M_ALIGN, H_RX_ALIGN), COUNTER(M_CRC, H_RX_CRC)
/* Clear a register and wait until its bits have gone. The MAC first finishes
 * a frame, which takes 1.2 ms at 10 Mbit/s. */
#define SWITCH_OFF(reg, bits, loop, done) \
	IMM(R0, 0), OUT(R0, reg), IMM(R2, 150), \
	LABEL(loop), IN(R0, reg), ANDI(R0, bits), SKIPNZ(R0), BR(done), \
	DELAY(10), DEC(R2), SKIPZ(R2), BR(loop), LABEL(done)
/* One management frame, 64 bits at up to 2.5 MHz. Without an answer MIF_DONE
 * is missing in the result. */
#define MII(n, loop) \
	FROM_MEM(R0, M_MII + (n)), \
	OUT(R0, H_MIF_FRAME), IMM(R2, 20), \
	LABEL(loop), DELAY(10), IN(R0, H_MIF_FRAME), \
	COPY(R1, R0), SHR(R1, 16), ANDI(R1, 1), SKIPZ(R1), BR((loop) + 1), \
	DEC(R2), SKIPZ(R2), BR(loop), \
	LABEL((loop) + 1), TO_MEM(M_MII + (n), R0)

#define L_SETUP		1
#define L_KICK		2
#define L_CHECK		3

static udi_pio_trans_t reg_list[] = {
	/* Off, reset, and then the registers in the table. A chip that is gone
	 * reads as all ones, so that its reset does not end. */
	LABEL(L_SETUP),
	READ(M_ADDR0, H_ADDR0), READ(M_ADDR1, H_ADDR1), READ(M_ADDR2, H_ADDR2),
	READ(M_TXMAC, H_TXMAC_CFG), READ(M_RXMAC, H_RXMAC_CFG),
	ONES(R0), OUT(R0, H_IMASK),
	SWITCH_OFF(H_RXMAC_CFG, RXMAC_ON, 10, 11),
	SWITCH_OFF(H_TXMAC_CFG, TXMAC_ON, 12, 13),
	IN(R0, H_STAT),			/* or QEMU goes on interrupting */
	COUNTERS,
	IMM(R0, RESET_ALL), OUT(R0, H_RESET), IMM(R2, 100),
	LABEL(14), IN(R0, H_RESET), SKIPNZ(R0), BR(15),
	DELAY(10), DEC(R2), SKIPZ(R2), BR(14),
	END(1),
	LABEL(15),
	ONES(R0), OUT(R0, H_IMASK), OUT(R0, H_MIF_IMASK),
	READ(M_MIF, H_MIF_CFG),
	IMM(R5, M_TABLE * 4),
	LABEL(16),
	LOAD_AT(R1, R5), ADDI(R5, 4), SKIPNZ(R1), BR(17),
	LOAD_AT(R0, R5), ADDI(R5, 4),
	COPY(R2, R1), ANDI(R2, VERIFY), ANDI(R1, 0xFFFC),
	OUT_AT(R0, R1),
	SKIPNZ(R2), BR(16),
	/* Some revisions lose a write to the receive unit if the parity of the
	 * value is odd. Bit 2 has no meaning in these registers. */
	IN_AT(R3, R1), XOR(R3, R0), SKIPNZ(R3), BR(16),
	ORI(R0, 4), OUT_AT(R0, R1),
	BR(16),
	LABEL(17),
	END(0),

	LABEL(L_KICK),
	IMM(R0, 1), OUT(R0, H_TX_PENDING),
	END(0),

	LABEL(L_CHECK),
	READ(M_TXMAC, H_TXMAC_CFG), READ(M_RXMAC, H_RXMAC_CFG),
	READ(M_MIF, H_MIF_CFG),
	COUNTERS,
	MII(0, 20), MII(1, 22), MII(2, 24), MII(3, 26),
	END(0)
};

/* Interrupt preprocessing. Reading H_STAT clears it, so the result tells what
 * it was. While the chip is off, or gone, H_IMASK is all ones. */
static udi_pio_trans_t intr_list[] = {
	IMM(R0, UDI_INTR_NO_EVENT), IMM(R1, 0),		/* 0: arming */
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, UDI_PIO_1BYTE, R0 },
	END(0),
	LABEL(1), LABEL(2), LABEL(3),
	IN(R1, H_IMASK), ONES(R2), XOR(R1, R2),
	IN(R0, H_STAT), AND(R1, R0),
	SKIPNZ(R1), BR(9),
	COPY(R0, R1), SHR(R0, 16),
	COPY(R2, R1), ANDI(R2, ST_RFIFOVF), SKIPZ(R2), ORI(R0, RES_OVERFLOW),
	COPY(R2, R1), ANDI(R2, ST_TFIFOUND | ST_TXMAX), SKIPZ(R2), ORI(R0, RES_TX_FAULT),
	{ UDI_PIO_END, B2, R0 },
	LABEL(9),
	IMM(R0, UDI_INTR_UNCLAIMED), IMM(R1, 0),
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, UDI_PIO_1BYTE, R0 },
	END(0)
};

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))

/* ---- state ------------------------------------------------------------------- */

/* the trans list that is running, and why */
enum {
	IO_NONE, IO_PROBE, IO_START, IO_STOP, IO_KICK, IO_CHECK, IO_PHY, IO_NEGOTIATE,
	IO_QUIET
};

/* rd->want */
#define WANT_RESTART	1
#define WANT_KICK	2
#define WANT_CHECK	4

typedef struct {
	udi_ubit8_t	*va;
	udi_ubit32_t	bus;
	udi_dma_handle_t dmah;
} page_t;

typedef struct {
	page_t		page[PAGES];	/* the rings, then two buffers in each */
	udi_ubit8_t	rx_next;	/* the next one that the chip fills */
	udi_ubit8_t	tx_put;
	udi_ubit8_t	tx_n;		/* in use: the last ones before tx_put */
} ring_t;

typedef struct {
	udi_init_context_t init_context;

	/* bus side */
	udi_channel_event_cb_t *bound_cb;	/* until the bind completes */
	udi_cb_t	*bus_gcb;	/* the bus bind cb; NULL: not bound */
	udi_cb_t	*io_gcb, *timer_gcb, *status_gcb;
	udi_dma_constraints_t constraints;
	udi_boolean_t	have_constraints;
	udi_pio_handle_t regs;
	udi_pio_handle_t intr_regs;	/* until the interrupt is attached */
	udi_ubit32_t	*mem;
	udi_buf_path_t	path;
	udi_boolean_t	have_path;
	udi_channel_t	intr_channel;
	udi_boolean_t	intr_attached;
	udi_ubit8_t	n_event_cbs;
	udi_boolean_t	ready;		/* the bind has completed */
	udi_boolean_t	quiet;		/* unbind: the chip is off for good */
	udi_boolean_t	leaving;	/* unbind: nothing else may start */
	udi_mgmt_cb_t	*unbind;
	udi_ubit8_t	attr[4];	/* pci_unit_address */

	/* the chip */
	int		io;
	udi_ubit8_t	want;
	udi_boolean_t	run, up;
	udi_boolean_t	fresh;		/* started since the last tick */
	udi_boolean_t	hold;		/* do not start before the next one */
	udi_boolean_t	built;		/* the rings are valid */
	udi_boolean_t	failed;		/* the last start did, and we said so */
	udi_ubit8_t	n_pages;
	udi_index_t	n_table;
	ring_t		ring;
	udi_ubit16_t	found[3];	/* the address registers before us */
	udi_ubit8_t	mac[6], factory_mac[6];
	udi_ubit16_t	hash[4];
	udi_boolean_t	promisc, allmulti;
	udi_ubit32_t	mif;		/* H_MIF_CFG at the last look */
	udi_boolean_t	external;	/* the transceiver in use */
	udi_boolean_t	phy_ready;	/* it has begun to negotiate */
	udi_ubit16_t	anar;
	udi_boolean_t	full_duplex;
	udi_ubit16_t	mbps;
	udi_boolean_t	link_up, link_reported, status_busy;
	udi_ubit8_t	stall;
	udi_ubit32_t	tx_done, tx_seen;

	/* the client */
	udi_channel_t	ctrl_channel, tx_channel, rx_channel;
	udi_index_t	rx_index;
	udi_boolean_t	nsr_bound, enabled;
	udi_nic_cb_t	*enable_cb, *nsr_unbind;
	udi_index_t	n_tx_cbs;
	udi_nic_tx_cb_t	*tx_free;	/* ours while disabled */
	udi_nic_tx_cb_t	*tx_head, *tx_tail;	/* not in the ring yet */
	udi_nic_tx_cb_t	*slot_cb[NTX];
	udi_nic_rx_cb_t	*rx_head, *rx_tail;	/* empty */
	udi_boolean_t	rx_busy;	/* a frame is being copied */
	udi_boolean_t	rx_loop;	/* rx_run() is active */

	udi_ubit32_t	tx_packets, tx_errors, tx_discards, tx_underruns, collisions;
	udi_ubit32_t	rx_packets, rx_errors, rx_discards, rx_overruns;
	udi_ubit32_t	n_intr, restarts;
} rdata_t;

static void run(rdata_t *rd);
static void probed(rdata_t *rd, udi_boolean_t ok);

/* ---- the rings ----------------------------------------------------------------- */

/* The byte with OWN is written last and read first, each with one access. The
 * others are written byte by byte, which is right on any CPU. */

/* Buffers 0 to NRX - 1 receive, the others send. */
static page_t *
buffer(ring_t *r, int i, udi_ubit32_t *offset)
{
	*offset = (udi_ubit32_t)(i & 1) * SLOT;
	return &r->page[1 + i / 2];
}

static void
give(ring_t *r, udi_ubit8_t *d, int buf, udi_ubit32_t flags)
{
	udi_ubit32_t offset, bus;
	page_t *p = buffer(r, buf, &offset);
	int i;

	bus = p->bus + offset;
	for (i = 0; i < 4; i++)
		d[4 + i] = (udi_ubit8_t)((bus >> 8 * i) & 0xFF);
	for (i = 0; i < 3; i++)
		d[i] = (udi_ubit8_t)((flags >> 8 * i) & 0xFF);
	udi_dma_mem_barrier(p->dmah);
	udi_dma_mem_barrier(r->page[0].dmah);
	*(volatile udi_ubit8_t *)(d + 3) = (udi_ubit8_t)(D_OWN | flags >> 24);
}

static void
give_rx(ring_t *r, int i)
{
	give(r, r->page[0].va + i * DESC_SIZE, i, (udi_ubit32_t)RX_BUF << 16);
}

/* Forget all frames. Only while the chip is off. */
static void
ring_rebuild(ring_t *r)
{
	int i;

	udi_memset(r->page[0].va, 0, PAGE);
	for (i = 0; i < NRX; i++)
		give_rx(r, i);
	r->rx_next = r->tx_put = r->tx_n = 0;
	udi_dma_mem_barrier(r->page[0].dmah);
}

enum { RX_NONE, RX_FRAME, RX_BAD };

/* What is in the next receive descriptor? */
static int
ring_rx(ring_t *r, udi_ubit8_t **frame, udi_ubit16_t *len)
{
	udi_ubit8_t *d = r->page[0].va + r->rx_next * DESC_SIZE;
	udi_ubit8_t flags = *(const volatile udi_ubit8_t *)(d + 3);
	udi_ubit32_t offset;
	page_t *p;

	if (flags & D_OWN)
		return RX_NONE;
	udi_dma_mem_barrier(r->page[0].dmah);	/* then read the rest */
	*len = (udi_ubit16_t)((flags & D_RX_LEN) << 8 | d[2]);
	if ((flags & D_RX_OVERFLOW) || *len < HEADER || *len > MAX_FRAME)
		return RX_BAD;
	p = buffer(r, r->rx_next, &offset);
	udi_dma_mem_barrier(p->dmah);
	*frame = p->va + offset;
	return RX_FRAME;
}

static void
ring_rx_next(ring_t *r)
{
	give_rx(r, r->rx_next);
	r->rx_next = (udi_ubit8_t)((r->rx_next + 1) % NRX);
}

#define ring_tx_full(r)	((r)->tx_n == NTX - 1)	/* one always ends the chip's search */

/* Copy a frame to the ring, which must not be full. The number of the slot. */
static udi_ubit8_t
ring_tx(ring_t *r, udi_buf_t *buf, udi_size_t len)
{
	udi_ubit8_t slot = r->tx_put;
	udi_ubit32_t offset;
	page_t *p = buffer(r, NRX + slot, &offset);

	udi_assert(!ring_tx_full(r) && len <= MAX_FRAME);
	udi_buf_read(buf, 0, len, p->va + offset);
	if (len < MIN_FRAME) {		/* do not send what was here before */
		udi_memset(p->va + offset + len, 0, MIN_FRAME - len);
		len = MIN_FRAME;
	}
	give(r, r->page[0].va + TX_RING + slot * DESC_SIZE, NRX + slot,
	     (udi_ubit32_t)(D_TX_FIRST | D_TX_LAST) << 24 | (udi_ubit32_t)len);
	udi_dma_mem_barrier(r->page[0].dmah);	/* before the doorbell */
	r->tx_put = (udi_ubit8_t)((slot + 1) % NTX);
	r->tx_n++;
	return slot;
}

/* Take the oldest frame from the ring. FALSE if there is none, or if the chip
 * has not taken it and force is not set. */
static udi_boolean_t
ring_tx_done(ring_t *r, udi_boolean_t force, udi_ubit8_t *slot)
{
	if (r->tx_n == 0)
		return FALSE;
	*slot = (udi_ubit8_t)((r->tx_put + NTX - r->tx_n) % NTX);
	if (!force && (*(const volatile udi_ubit8_t *)(r->page[0].va + TX_RING +
						       *slot * DESC_SIZE + 3) & D_OWN))
		return FALSE;
	r->tx_n--;
	return TRUE;
}

/* The little-endian CRC-32 without the final inversion. */
static udi_ubit32_t
crc32(const udi_ubit8_t *p, udi_size_t n)
{
	udi_ubit32_t crc = 0xFFFFFFFFUL;
	int bit;

	while (n-- > 0) {
		crc ^= *p++;
		for (bit = 0; bit < 8; bit++)
			crc = crc >> 1 ^ (crc & 1 ? 0xEDB88320UL : 0);
	}
	return crc;
}

/* ---- chip access ------------------------------------------------------------- */

static void io_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st,
		    udi_ubit16_t result);

static void
io(rdata_t *rd, int what, udi_index_t label)
{
	udi_assert(rd->io == IO_NONE);
	rd->io = what;
	udi_pio_trans(io_done, rd->io_gcb, rd->regs, label, NULL, rd->mem);
}

/* Something went wrong. Start again, but only once in a second. */
static void
restart(rdata_t *rd, const char *why)
{
	if (!rd->up || (rd->want & WANT_RESTART))
		return;
	udi_debug_printf("udi_hme: %s, restarting\n", why);
	rd->restarts++;
	rd->hold = rd->fresh;
	rd->want |= WANT_RESTART;
}

/* The table for L_SETUP: table_begin(), table_add()..., setup(). */
static void
table_begin(rdata_t *rd)
{
	rd->n_table = 0;
}

static void
table_add(rdata_t *rd, udi_ubit32_t reg, udi_ubit32_t value)
{
	udi_assert(rd->n_table < TABLE_MAX);
	rd->mem[M_TABLE + 2 * rd->n_table] = reg;
	rd->mem[M_TABLE + 2 * rd->n_table + 1] = value;
	rd->n_table++;
}

static void
setup(rdata_t *rd, int what)
{
	rd->mem[M_TABLE + 2 * rd->n_table] = 0;
	io(rd, what, L_SETUP);
}

static void
add_address(rdata_t *rd, udi_ubit32_t a0, udi_ubit32_t a1, udi_ubit32_t a2)
{
	table_add(rd, H_ADDR2, a2);
	table_add(rd, H_ADDR1, a1);
	table_add(rd, H_ADDR0, a0);
}

/* L_CHECK with these management frames. */
static void
check(rdata_t *rd, int what, udi_ubit32_t f0, udi_ubit32_t f1, udi_ubit32_t f2,
      udi_ubit32_t f3)
{
	udi_ubit32_t phy = MIF_PHY(rd->external ? PHY_EXTERNAL : PHY_INTERNAL);

	rd->mem[M_MII] = f0 | phy;
	rd->mem[M_MII + 1] = f1 | phy;
	rd->mem[M_MII + 2] = f2 | phy;
	rd->mem[M_MII + 3] = f3 | phy;
	io(rd, what, L_CHECK);
}

#define mii_read(reg)		(MIF_READ | MIF_REG(reg))
#define mii_write(reg, v)	(MIF_WRITE | MIF_REG(reg) | (v))

static udi_boolean_t
answered(const rdata_t *rd, int n)
{
	udi_ubit32_t v = rd->mem[M_MII + n];

	return (v & MIF_DONE) != 0 && (v & 0xFFFF) != 0xFFFF;
}

/* ---- link state to the client ------------------------------------------------ */

static void link_report(rdata_t *rd);

static void
got_status(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;
	udi_nic_status_cb_t *cb = UDI_MCB(new_cb, udi_nic_status_cb_t);

	rd->status_busy = FALSE;
	if (!rd->enabled) {
		udi_cb_free(new_cb);
		run(rd);			/* an unbind may wait */
		return;
	}
	rd->link_reported = rd->link_up;
	cb->event = rd->link_up ? UDI_NIC_LINK_UP : UDI_NIC_LINK_DOWN;
	udi_nsr_status_ind(cb);
	link_report(rd);
}

static void
link_report(rdata_t *rd)
{
	if (!rd->enabled || rd->status_busy || rd->link_reported == rd->link_up)
		return;
	rd->status_busy = TRUE;
	udi_cb_alloc(got_status, rd->status_gcb, CB_STATUS, rd->ctrl_channel);
}

static void
set_link(rdata_t *rd, udi_boolean_t up)
{
	if (up != rd->link_up) {
		if (up)
			udi_debug_printf("udi_hme: link up, %u Mbit/s, %s duplex\n",
					 (unsigned)rd->mbps,
					 rd->full_duplex ? "full" : "half");
		else
			udi_debug_printf("udi_hme: link down\n");
	}
	rd->link_up = up;
	link_report(rd);
}

/* IO_CHECK has read the state (twice, as bits stay low until read), what we
 * offer and what the other side offers. */
static void
link_check(rdata_t *rd)
{
	udi_ubit32_t bmsr = rd->mem[M_MII + 1], common;
	udi_boolean_t full;

	if (!answered(rd, 1) || !answered(rd, 3)) {
		rd->phy_ready = FALSE;		/* gone: look for one again */
		set_link(rd, FALSE);
		return;
	}
	if ((bmsr & (BMSR_LINK | BMSR_DONE)) != (BMSR_LINK | BMSR_DONE)) {
		set_link(rd, FALSE);
		return;
	}
	common = rd->mem[M_MII + 2] & rd->mem[M_MII + 3];
	full = (common & AN_100_FULL) != 0 ||
		(!(common & AN_100) && (common & AN_10_FULL) != 0);
	rd->mbps = common & (AN_100_FULL | AN_100) ? 100 : 10;
	if (full != rd->full_duplex) {
		rd->full_duplex = full;
		rd->want |= WANT_RESTART;	/* the MAC has to know */
	}
	set_link(rd, TRUE);
}

/* ---- transmit ---------------------------------------------------------------- */

/* Control blocks without work belong to an enabled client, else to us. */
static void
tx_give_back(rdata_t *rd, udi_nic_tx_cb_t *head)
{
	udi_nic_tx_cb_t *t;

	if (head == NULL)
		return;
	if (rd->enabled) {
		udi_nsr_tx_rdy(head);
		return;
	}
	for (t = head; t->chain != NULL; t = t->chain)
		;
	t->chain = rd->tx_free;
	rd->tx_free = head;
}

/* Take the frames from the ring that the chip has taken. */
static void
tx_reclaim(rdata_t *rd)
{
	udi_nic_tx_cb_t *head = NULL, **end = &head, *cb;
	udi_ubit8_t slot;

	while (rd->built && ring_tx_done(&rd->ring, FALSE, &slot)) {
		rd->tx_done++;
		rd->tx_packets++;
		cb = rd->slot_cb[slot];
		rd->slot_cb[slot] = NULL;
		cb->chain = NULL;
		*end = cb;
		end = &cb->chain;
	}
	tx_give_back(rd, head);
}

/* One frame for each write to H_TX_PENDING, though the chip would take all that
 * are on the ring. QEMU joins those that it finds together: the second frame
 * has the first in front of it. */
static void
tx_start(rdata_t *rd)
{
	udi_nic_tx_cb_t *cb = rd->tx_head;

	if (cb == NULL || !rd->up || !rd->link_up || ring_tx_full(&rd->ring) ||
	    (rd->want & (WANT_RESTART | WANT_KICK)) || rd->io == IO_KICK)
		return;
	rd->tx_head = cb->chain;
	if (rd->tx_head == NULL)
		rd->tx_tail = NULL;
	cb->chain = NULL;
	rd->slot_cb[ring_tx(&rd->ring, cb->tx_buf, cb->tx_buf->buf_size)] = cb;
	rd->want |= WANT_KICK;
}

/* The chip has stopped: what it has not sent goes back to the queue. */
static void
tx_unsent(rdata_t *rd)
{
	udi_nic_tx_cb_t *head = NULL, **end = &head, *last = NULL;
	udi_ubit8_t slot;

	tx_reclaim(rd);
	while (rd->built && ring_tx_done(&rd->ring, TRUE, &slot)) {
		last = rd->slot_cb[slot];
		rd->slot_cb[slot] = NULL;
		*end = last;
		end = &last->chain;
	}
	if (last == NULL)
		return;
	last->chain = rd->tx_head;
	if (rd->tx_head == NULL)
		rd->tx_tail = last;
	rd->tx_head = head;
}

static void
tx_flush(rdata_t *rd)
{
	udi_nic_tx_cb_t *head = rd->tx_head, *t;

	rd->tx_head = rd->tx_tail = NULL;
	for (t = head; t != NULL; t = t->chain)
		rd->tx_discards++;
	tx_give_back(rd, head);
}

static void
tx_req(udi_nic_tx_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_nic_tx_cb_t *next;
	udi_size_t len;

	for (; cb != NULL; cb = next) {
		next = cb->chain;
		cb->chain = NULL;
		len = cb->tx_buf != NULL ? cb->tx_buf->buf_size : 0;
		if (!rd->enabled || len < HEADER || len > MAX_FRAME) {
			/* without a frame the client just returns it */
			if (len != 0)
				rd->tx_discards++;
			tx_give_back(rd, cb);
			continue;
		}
		if (rd->tx_tail != NULL)
			rd->tx_tail->chain = cb;
		else
			rd->tx_head = cb;
		rd->tx_tail = cb;
	}
	tx_reclaim(rd);
	tx_start(rd);
	run(rd);
}

/* ---- receive ----------------------------------------------------------------- */

static void copied(udi_cb_t *gcb, udi_buf_t *buf);

/* The chip's hash also lets frames for other stations through. */
static udi_boolean_t
for_us(const rdata_t *rd, const udi_ubit8_t *frame)
{
	return (frame[0] & 1) || rd->promisc || udi_memcmp(frame, rd->mac, 6) == 0;
}

/* Deliver what the ring holds, one frame at a time. */
static void
rx_run(rdata_t *rd)
{
	udi_nic_rx_cb_t *cb;
	udi_ubit8_t *frame;
	udi_ubit16_t len;
	int got;

	if (rd->rx_loop)
		return;			/* copied() came back at once */
	rd->rx_loop = TRUE;
	while (rd->built && rd->enabled && !rd->rx_busy &&
	       (got = ring_rx(&rd->ring, &frame, &len)) != RX_NONE) {
		if (got == RX_BAD)
			rd->rx_errors++;
		if (got == RX_BAD || !for_us(rd, frame)) {
			ring_rx_next(&rd->ring);
			continue;
		}
		cb = rd->rx_head;
		if (cb == NULL)
			break;		/* rx_rdy() goes on */
		rd->rx_head = cb->chain;
		if (rd->rx_head == NULL)
			rd->rx_tail = NULL;
		cb->chain = NULL;
		cb->rx_status = 0;
		cb->rx_valid = 0;
		cb->addr_match = !(frame[0] & 1) ?
			(udi_memcmp(frame, rd->mac, 6) == 0 ? UDI_NIC_RX_EXACT :
			 UDI_NIC_RX_UNKNOWN) :
			(frame[0] & frame[1] & frame[2] & frame[3] & frame[4] &
			 frame[5]) == 0xFF ? UDI_NIC_RX_BROADCAST : UDI_NIC_RX_HASH;
		rd->rx_busy = TRUE;
		udi_buf_write(copied, UDI_GCB(cb), frame, len, cb->rx_buf, 0,
			      cb->rx_buf != NULL ? cb->rx_buf->buf_size : 0,
			      rd->path);
	}
	rd->rx_loop = FALSE;
}

static void
copied(udi_cb_t *gcb, udi_buf_t *buf)
{
	rdata_t *rd = gcb->context;
	udi_nic_rx_cb_t *cb = UDI_MCB(gcb, udi_nic_rx_cb_t);

	cb->rx_buf = buf;
	rd->rx_busy = FALSE;
	ring_rx_next(&rd->ring);
	if (rd->enabled) {
		rd->rx_packets++;
		udi_nsr_rx_ind(cb);
	} else {			/* keep it for later, or to free it */
		rd->rx_discards++;
		cb->chain = rd->rx_head;
		if (rd->rx_head == NULL)
			rd->rx_tail = cb;
		rd->rx_head = cb;
	}
	rx_run(rd);
	run(rd);
}

static void
rx_rdy(udi_nic_rx_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	if (rd->rx_tail != NULL)
		rd->rx_tail->chain = cb;
	else
		rd->rx_head = cb;
	while (cb->chain != NULL)
		cb = cb->chain;
	rd->rx_tail = cb;
	rx_run(rd);
	run(rd);
}

/* Whatever the client did not take in time is lost with the old rings. */
static void
rx_drop(rdata_t *rd)
{
	udi_ubit8_t *frame;
	udi_ubit16_t len;
	int got;

	while (rd->built && (got = ring_rx(&rd->ring, &frame, &len)) != RX_NONE) {
		if (got == RX_FRAME)
			rd->rx_discards++;
		ring_rx_next(&rd->ring);
	}
	rd->built = FALSE;
}

/* ---- the engine -------------------------------------------------------------- */

static void teardown(rdata_t *rd);

static void
start_chip(rdata_t *rd)
{
	const udi_ubit8_t *m = rd->mac;
	udi_ubit32_t rxmac = RXMAC_NOT_OWN | RXMAC_HASH;
	udi_ubit32_t txmac = rd->full_duplex ? TXMAC_FULL : 0;
	udi_boolean_t external = (rd->mif & MIF_CFG_MDIO1) != 0;
	int i;

	if (rd->promisc)
		rxmac |= RXMAC_PROMISC;
	if (external != rd->external)
		rd->phy_ready = FALSE;
	rd->external = external;
	rx_drop(rd);
	ring_rebuild(&rd->ring);
	rd->built = TRUE;
	rd->want = 0;

	table_begin(rd);
	table_add(rd, H_MIF_CFG, external ? MIF_CFG_EXT : 0);
	table_add(rd, H_IPG1, 8);		/* as IEEE 802.3 has it */
	table_add(rd, H_IPG2, 4);
	table_add(rd, H_JAM, 4);
	table_add(rd, H_ATTEMPTS, 16);
	table_add(rd, H_TXMAX, MAX_FRAME + FCS);
	table_add(rd, H_RXMAX, MAX_FRAME + FCS);
	table_add(rd, H_SEED, ((udi_ubit32_t)m[4] << 8 | m[5]) & 0x3FF);
	add_address(rd, (udi_ubit32_t)m[0] << 8 | m[1], (udi_ubit32_t)m[2] << 8 | m[3],
		    (udi_ubit32_t)m[4] << 8 | m[5]);
	for (i = 0; i < 4; i++)
		table_add(rd, H_HASH0 - 4 * (udi_ubit32_t)i,
			  rd->allmulti ? 0xFFFF : rd->hash[i]);
	table_add(rd, H_TX_RING, rd->ring.page[0].bus + TX_RING);
	table_add(rd, H_TX_RSIZE, NTX / 16 - 1);
	table_add(rd, H_RX_RING | VERIFY, rd->ring.page[0].bus);
	table_add(rd, H_CFG, CFG_BURST64);
	table_add(rd, H_TX_CFG, TX_CFG_FIFO | TX_CFG_DMA);
	table_add(rd, H_RX_CFG | VERIFY, RX_CFG_DMA);
	table_add(rd, H_XIF, XIF_OUTPUT | (external ? XIF_NO_MII : 0));
	table_add(rd, H_IMASK, ~(udi_ubit32_t)CAUSES & 0xFFFFFFFFUL);
	table_add(rd, H_TXMAC_CFG, txmac);
	table_add(rd, H_RXMAC_CFG, rxmac);
	table_add(rd, H_TXMAC_CFG, txmac | TXMAC_ON);
	table_add(rd, H_RXMAC_CFG, rxmac | RXMAC_ON);
	setup(rd, IO_START);
}

static void
stop_chip(rdata_t *rd)
{
	rd->want = 0;
	rd->up = FALSE;
	table_begin(rd);
	setup(rd, IO_STOP);
}

/* The client has gone and the chip is off: free what we hold and say so. */
static void
nsr_gone(rdata_t *rd)
{
	udi_nic_cb_t *cb = rd->nsr_unbind;
	udi_nic_tx_cb_t *t;
	udi_nic_rx_cb_t *r;

	tx_flush(rd);
	while ((t = rd->tx_free) != NULL) {
		rd->tx_free = t->chain;
		if (t->tx_buf != NULL)
			udi_buf_free(t->tx_buf);
		udi_cb_free(UDI_GCB(t));
	}
	while ((r = rd->rx_head) != NULL) {
		rd->rx_head = r->chain;
		if (r->rx_buf != NULL)
			udi_buf_free(r->rx_buf);
		udi_cb_free(UDI_GCB(r));
	}
	rd->rx_tail = NULL;
	udi_channel_close(rd->tx_channel);
	udi_channel_close(rd->rx_channel);
	rd->nsr_unbind = NULL;
	rd->nsr_bound = FALSE;
	udi_nsr_unbind_ack(cb, UDI_OK);
}

static void
run(rdata_t *rd)
{
	if (rd->io != IO_NONE || rd->leaving)
		return;
	if (rd->up) {
		if (!rd->run || (rd->want & WANT_RESTART)) {
			stop_chip(rd);
		} else if (rd->want & WANT_KICK) {
			rd->want &= (udi_ubit8_t)~WANT_KICK;
			io(rd, IO_KICK, L_KICK);
		} else if (rd->want & WANT_CHECK) {
			rd->want &= (udi_ubit8_t)~WANT_CHECK;
			if (rd->phy_ready)
				check(rd, IO_CHECK, mii_read(MII_BMSR), mii_read(MII_BMSR),
				      mii_read(MII_ANAR), mii_read(MII_ANLPAR));
			else
				check(rd, IO_PHY, mii_read(MII_BMSR), mii_read(MII_BMSR),
				      mii_read(MII_BMSR), mii_read(MII_BMSR));
		}
		return;
	}
	if (rd->rx_busy)
		return;
	if (rd->run) {
		if (!rd->hold)
			start_chip(rd);
		return;
	}
	if (rd->status_busy)
		return;
	if (rd->nsr_unbind != NULL)
		nsr_gone(rd);
	if (rd->unbind != NULL && !rd->nsr_bound)
		teardown(rd);
}

/* IO_START is over. */
static void
started(rdata_t *rd, udi_boolean_t ok)
{
	udi_nic_cb_t *cb = rd->enable_cb;
	udi_nic_tx_cb_t *t;

	rd->up = rd->fresh = TRUE;
	rd->stall = 0;
	if (!ok) {
		if (!rd->failed)
			udi_debug_printf("udi_hme: the reset does not end\n");
		rd->want = WANT_RESTART;	/* stop it and wait */
		rd->hold = TRUE;
		if (cb != NULL)
			rd->run = FALSE;
		set_link(rd, FALSE);
	}
	rd->failed = !ok;
	rd->enable_cb = NULL;
	if (cb != NULL) {
		rd->enabled = ok;
		rd->link_reported = FALSE;
		udi_nsr_enable_ack(cb, ok ? UDI_OK : UDI_STAT_HW_PROBLEM);
		t = rd->tx_free;
		if (ok && t != NULL) {
			rd->tx_free = NULL;
			udi_nsr_tx_rdy(t);
		}
	}
	if (!ok || !rd->run)
		return;
	rd->want |= WANT_CHECK;
	link_report(rd);
	tx_start(rd);
	rx_run(rd);
}

/* A list has read and cleared the MAC's counters. A frame that the MAC could
 * not send counts as an error and, as it left memory, as sent. */
static void
count(rdata_t *rd)
{
	udi_ubit32_t lost = rd->mem[M_EXCESS] + rd->mem[M_LATE];

	rd->collisions += rd->mem[M_COLL] + lost;
	rd->tx_errors += lost;
	rd->rx_errors += rd->mem[M_LONG] + rd->mem[M_ALIGN] + rd->mem[M_CRC];
}

static udi_boolean_t
is_on(udi_ubit32_t mac_cfg)
{
	return (mac_cfg & 1) != 0 && mac_cfg != 0xFFFFFFFFUL;
}

/* L_CHECK has run: also for the PHY. */
static void
checked(rdata_t *rd, int what)
{
	udi_ubit32_t bmsr;

	if (!is_on(rd->mem[M_TXMAC]) || !is_on(rd->mem[M_RXMAC])) {
		restart(rd, "transmitter or receiver off");
		return;
	}
	count(rd);
	rd->mif = rd->mem[M_MIF];
	if (((rd->mif & MIF_CFG_MDIO1) != 0) != rd->external) {
		udi_debug_printf("udi_hme: %s transceiver\n", rd->external ?
				 "back to the internal" : "an external");
		set_link(rd, FALSE);
		rd->want |= WANT_RESTART;
		return;
	}
	switch (what) {
	case IO_PHY:
		bmsr = rd->mem[M_MII + 1];
		if (!answered(rd, 1) || (bmsr & 0xFFFF) == 0) {
			set_link(rd, FALSE);
			return;			/* the next tick tries again */
		}
		/* Bits 11 to 14 of the state are the abilities. No pause frames. */
		rd->anar = (udi_ubit16_t)(AN_CSMA | ((bmsr >> 11) & 0xF) << 5);
		check(rd, IO_NEGOTIATE, mii_write(MII_ANAR, rd->anar),
		      mii_write(MII_BMCR, BMCR_NEGOTIATE), mii_read(MII_BMSR),
		      mii_read(MII_BMSR));
		return;
	case IO_NEGOTIATE:
		rd->phy_ready = TRUE;
		rd->want |= WANT_CHECK;
		break;
	default:
		link_check(rd);
		break;
	}
	tx_reclaim(rd);
	tx_start(rd);
	rx_run(rd);
}

static void
io_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	rdata_t *rd = gcb->context;
	udi_boolean_t ok = st == UDI_OK && result == 0;
	int was = rd->io;

	(void)buf;
	rd->io = IO_NONE;
	switch (was) {
	case IO_PROBE:
		probed(rd, ok);
		return;
	case IO_START:
		started(rd, ok);
		break;
	case IO_STOP:
		if (ok) {
			count(rd);
			rd->mif = rd->mem[M_MIF];
		}
		tx_unsent(rd);
		if (!rd->enabled)
			tx_flush(rd);
		rx_run(rd);
		break;
	case IO_CHECK:
	case IO_PHY:
	case IO_NEGOTIATE:
		if (st == UDI_OK && rd->run)
			checked(rd, was);
		break;
	case IO_KICK:
		tx_start(rd);
		break;
	case IO_QUIET:
		rd->quiet = TRUE;
		teardown(rd);
		return;
	default:
		break;
	}
	run(rd);
}

static void
tick(void *context, udi_ubit32_t nmissed)
{
	rdata_t *rd = context;

	(void)nmissed;
	rd->hold = rd->fresh = FALSE;
	if (rd->up && rd->run) {
		tx_reclaim(rd);
		if (rd->ring.tx_n == 0 || rd->tx_done != rd->tx_seen || !rd->link_up)
			rd->stall = 0;
		else if (++rd->stall >= STALL_TICKS)
			restart(rd, "transmitter stuck");
		rd->tx_seen = rd->tx_done;
		rd->want |= WANT_CHECK;
	}
	run(rd);
}

/* ---- interrupts -------------------------------------------------------------- */

static void
intr_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

static void
intr_event_ind(udi_intr_event_cb_t *cb, udi_ubit8_t flags)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_ubit16_t what = cb->intr_result;

	(void)flags;
	rd->n_intr++;
	/* First return the cb. Then the rings show what came meanwhile. */
	udi_intr_event_rdy(cb);
	if (!rd->up)
		return;
	/* Only one is counted for all that were lost since the last one. */
	if (what & (RES_NORXD | RES_OVERFLOW))
		rd->rx_overruns++;
	if (what & RES_TX_FAULT)
		rd->tx_underruns++;
	if (what & RES_ERRORS) {
		udi_debug_printf("udi_hme: interrupt causes %04x\n", what);
		restart(rd, "error");
	}
	tx_reclaim(rd);
	tx_start(rd);
	rx_run(rd);
	run(rd);
}

/* ---- bind, in the order of the functions ------------------------------------- */

static void
bind_fail(rdata_t *rd, const char *why, udi_status_t st)
{
	udi_channel_event_cb_t *cb = rd->bound_cb;

	/* The management agent unbinds next, which releases everything. */
	udi_debug_printf("udi_hme: bind failed: %s\n", why);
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
	udi_bus_bind_req(UDI_MCB(cb->params.parent_bound.bind_cb, udi_bus_bind_cb_t));
}

static void
got_regs(udi_cb_t *gcb, udi_pio_handle_t h)
{
	rdata_t *rd = gcb->context;

	rd->regs = h;
	table_begin(rd);
	setup(rd, IO_PROBE);
}

static void
got_mem(udi_cb_t *gcb, void *mem)
{
	rdata_t *rd = gcb->context;

	rd->mem = mem;
	udi_pio_map(got_regs, gcb, UDI_PCI_BAR_0, 0, HME_BAR_SIZE, reg_list,
		    NELEM(reg_list), UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER, 0, 0);
}

static void
got_gcb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;

	new_cb->context = rd;
	if (rd->io_gcb == NULL)
		rd->io_gcb = new_cb;
	else if (rd->timer_gcb == NULL)
		rd->timer_gcb = new_cb;
	else {
		rd->status_gcb = new_cb;
		udi_mem_alloc(got_mem, gcb, M_WORDS * 4, UDI_MEM_MOVABLE);
		return;
	}
	udi_cb_alloc(got_gcb, gcb, CB_GCB, UDI_NULL_CHANNEL);
}

static void
bus_bind_ack(udi_bus_bind_cb_t *cb, udi_dma_constraints_t constraints,
	     udi_ubit8_t endianness, udi_status_t st)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	(void)endianness;
	if (st != UDI_OK) {
		bind_fail(rd, "no bus", st);
		return;
	}
	rd->bus_gcb = UDI_GCB(cb);
	rd->constraints = constraints;
	rd->have_constraints = TRUE;
	udi_cb_alloc(got_gcb, rd->bus_gcb, CB_GCB, UDI_NULL_CHANNEL);
}

static void intr_mapped(udi_cb_t *gcb, udi_pio_handle_t h);

static void
got_path(udi_cb_t *gcb, udi_buf_path_t path)
{
	rdata_t *rd = gcb->context;

	rd->path = path;
	rd->have_path = TRUE;
	udi_pio_map(intr_mapped, gcb, UDI_PCI_BAR_0, 0, HME_BAR_SIZE, intr_list,
		    NELEM(intr_list), UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER, 0, 0);
}

static void
got_page(udi_cb_t *gcb, udi_dma_handle_t h, void *mem, udi_size_t gap,
	 udi_boolean_t single, udi_scgth_t *sg, udi_boolean_t must_swap)
{
	rdata_t *rd = gcb->context;
	page_t *p;

	(void)gap;
	(void)must_swap;			/* the driver writes bytes */
	if (mem == NULL) {
		bind_fail(rd, "no DMA memory", UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	p = &rd->ring.page[rd->n_pages++];
	p->va = mem;
	p->dmah = h;
	if (!single || sg->scgth_num_elements != 1 ||
	    !(sg->scgth_format & UDI_SCGTH_32) ||
	    sg->scgth_elements.el32p[0].block_length < PAGE) {
		bind_fail(rd, "DMA memory in pieces", UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	p->bus = sg->scgth_elements.el32p[0].block_busaddr;
	if (rd->n_pages < PAGES)
		udi_dma_mem_alloc(got_page, gcb, rd->constraints, UDI_DMA_IN |
				  UDI_DMA_OUT | UDI_DMA_LITTLE_ENDIAN, 1, PAGE, 0);
	else
		udi_buf_path_alloc(got_path, gcb);
}

static void
got_constraints(udi_cb_t *gcb, udi_dma_constraints_t constraints, udi_status_t st)
{
	rdata_t *rd = gcb->context;

	if (st != UDI_OK) {
		bind_fail(rd, "DMA constraints refused", st);
		return;
	}
	rd->constraints = constraints;
	udi_dma_mem_alloc(got_page, gcb, constraints, UDI_DMA_IN | UDI_DMA_OUT |
			  UDI_DMA_LITTLE_ENDIAN, 1, PAGE, 0);
}

static void
set_constraints(rdata_t *rd)
{
	static const udi_dma_constraints_attr_spec_t attrs[] = {
		{ UDI_DMA_ADDRESSABLE_BITS, 32 },
		{ UDI_DMA_SCGTH_MAX_ELEMENTS, 1 },
		{ UDI_DMA_SCGTH_FORMAT, UDI_SCGTH_32 | UDI_SCGTH_DRIVER_MAPPED },
		{ UDI_DMA_ELEMENT_ALIGNMENT_BITS, 11 }
	};
	udi_ubit8_t *m = rd->factory_mac;

	udi_debug_printf("udi_hme: MAC %02x:%02x:%02x:%02x:%02x:%02x\n",
			 m[0], m[1], m[2], m[3], m[4], m[5]);
	udi_memcpy(rd->mac, m, 6);
	udi_dma_constraints_attr_set(got_constraints, rd->bus_gcb, rd->constraints,
				     attrs, NELEM(attrs), 0);
}

static udi_boolean_t
valid_address(const udi_ubit8_t *m)
{
	return !(m[0] & 1) && (m[0] | m[1] | m[2] | m[3] | m[4] | m[5]) != 0;
}

/* Nothing has told us the address. Take one that is locally administered. The
 * time makes it differ between machines and the unit between their cards. */
static void
got_unit(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t len)
{
	rdata_t *rd = gcb->context;
	udi_timestamp_t now = udi_time_current();
	udi_ubit8_t seed[sizeof now + 4], *m = rd->factory_mac;
	udi_ubit32_t crc;
	int i;

	(void)type;
	(void)len;
	udi_memcpy(seed, &now, sizeof now);
	udi_memcpy(seed + sizeof now, rd->attr, 4);
	crc = crc32(seed, sizeof seed);
	m[0] = 0x02;
	m[1] = (udi_ubit8_t)(rd->attr[0] ^ rd->attr[1] ^ rd->attr[2] ^ rd->attr[3]);
	for (i = 0; i < 4; i++)
		m[2 + i] = (udi_ubit8_t)((crc >> 8 * i) & 0xFF);
	udi_debug_printf("udi_hme: firmware has set no address, this one is made up\n");
	set_constraints(rd);
}

/* IO_PROBE is over. */
static void
probed(rdata_t *rd, udi_boolean_t ok)
{
	udi_ubit8_t *m = rd->factory_mac;
	int i;

	/* also without a reset: the unbind writes the address back */
	for (i = 0; i < 3; i++)
		rd->found[i] = (udi_ubit16_t)(rd->mem[M_ADDR0 + i] & 0xFFFF);
	if (!ok) {
		bind_fail(rd, "the reset does not end", UDI_STAT_NOT_RESPONDING);
		return;
	}
	rd->mif = rd->mem[M_MIF];
	for (i = 0; i < 3; i++) {
		m[2 * i] = (udi_ubit8_t)(rd->found[i] >> 8);
		m[2 * i + 1] = (udi_ubit8_t)(rd->found[i] & 0xFF);
	}
	if (valid_address(m))
		set_constraints(rd);
	else
		udi_instance_attr_get(got_unit, rd->bus_gcb, "pci_unit_address", 0,
				      rd->attr, sizeof rd->attr);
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

	rd->intr_regs = h;
	udi_channel_spawn(got_intr_channel, gcb, gcb->channel, 0, OPS_INTR, rd);
}

static void
got_event_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;
	udi_channel_event_cb_t *cb;
	udi_time_t t;

	new_cb->context = rd;
	udi_intr_event_rdy(UDI_MCB(new_cb, udi_intr_event_cb_t));
	if (++rd->n_event_cbs < EVENT_CBS) {
		udi_cb_alloc(got_event_cb, gcb, CB_INTR_EVENT, rd->intr_channel);
		return;
	}
	t.seconds = 1;
	t.nanoseconds = 0;
	udi_timer_start_repeating(tick, rd->timer_gcb, t);
	rd->ready = TRUE;
	cb = rd->bound_cb;
	rd->bound_cb = NULL;
	udi_channel_event_complete(cb, UDI_OK);
}

static void
intr_attach_ack(udi_intr_attach_cb_t *cb, udi_status_t st)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	udi_cb_free(UDI_GCB(cb));
	if (st != UDI_OK) {
		udi_channel_close(rd->intr_channel);
		bind_fail(rd, "no interrupt", st);
		return;
	}
	rd->intr_attached = TRUE;
	rd->intr_regs = UDI_NULL_PIO_HANDLE;	/* the bridge's from now on */
	udi_cb_alloc(got_event_cb, rd->bus_gcb, CB_INTR_EVENT, rd->intr_channel);
}

/* ---- unbind ------------------------------------------------------------------ */

static void
got_detach(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	udi_intr_detach_cb_t *d = UDI_MCB(new_cb, udi_intr_detach_cb_t);

	new_cb->context = gcb->context;
	d->interrupt_idx = 0;
	udi_intr_detach_req(d);
}

static void
leave_bus(rdata_t *rd)
{
	udi_bus_unbind_req(UDI_MCB(rd->bus_gcb, udi_bus_bind_cb_t));
}

static void
intr_detach_ack(udi_intr_detach_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	udi_cb_free(UDI_GCB(cb));
	rd->intr_attached = FALSE;
	udi_channel_close(rd->intr_channel);
	leave_bus(rd);
}

/* No client, no list running. Called again when the chip has been reset. */
static void
teardown(rdata_t *rd)
{
	rd->leaving = TRUE;
	if (rd->ready)
		udi_timer_cancel(rd->timer_gcb);
	rd->ready = FALSE;
	if (!rd->quiet && !UDI_HANDLE_IS_NULL(rd->regs, udi_pio_handle_t)) {
		/* The next driver finds the address that we have found. */
		table_begin(rd);
		add_address(rd, rd->found[0], rd->found[1], rd->found[2]);
		setup(rd, IO_QUIET);
		return;
	}
	if (rd->intr_attached)
		udi_cb_alloc(got_detach, rd->io_gcb, CB_INTR_DETACH,
			     rd->bus_gcb->channel);
	else
		leave_bus(rd);
}

static void
bus_unbind_ack(udi_bus_bind_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_mgmt_cb_t *mgmt = rd->unbind;

	while (rd->n_pages > 0)
		udi_dma_free(rd->ring.page[--rd->n_pages].dmah);
	if (rd->have_path)
		udi_buf_path_free(rd->path);
	udi_pio_unmap(rd->regs);
	udi_pio_unmap(rd->intr_regs);
	if (rd->mem != NULL)
		udi_mem_free(rd->mem);
	if (rd->have_constraints)
		udi_dma_constraints_free(rd->constraints);
	if (rd->io_gcb != NULL)
		udi_cb_free(rd->io_gcb);
	if (rd->timer_gcb != NULL)
		udi_cb_free(rd->timer_gcb);
	if (rd->status_gcb != NULL)
		udi_cb_free(rd->status_gcb);
	udi_cb_free(UDI_GCB(cb));
	rd->bus_gcb = NULL;
	rd->unbind = NULL;
	udi_debug_printf("udi_hme: unbound after %u interrupts, %u restarts\n",
			 (unsigned)rd->n_intr, (unsigned)rd->restarts);
	udi_devmgmt_ack(mgmt, 0, UDI_OK);
}

/* ---- udi_nic control --------------------------------------------------------- */

static void
channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

static void
got_tx_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;
	udi_nic_tx_cb_t *t = UDI_MCB(new_cb, udi_nic_tx_cb_t);
	udi_nic_bind_cb_t *cb;

	t->tx_buf = NULL;
	t->chain = rd->tx_free;
	rd->tx_free = t;
	if (++rd->n_tx_cbs < TX_CBS) {
		udi_cb_alloc(got_tx_cb, gcb, CB_TX, rd->tx_channel);
		return;
	}
	cb = UDI_MCB(gcb, udi_nic_bind_cb_t);
	cb->media_type = UDI_NIC_FASTETHER;
	cb->min_pdu_size = 0;		/* the usual limits */
	cb->max_pdu_size = 0;
	cb->rx_hw_threshold = RX_CBS;
	cb->capabilities = 0;
	cb->max_perfect_multicast = 0;
	cb->max_total_multicast = 255;	/* a hash takes any number */
	cb->mac_addr_len = 6;
	udi_memcpy(cb->mac_addr, rd->mac, 6);
	udi_nsr_bind_ack(cb, UDI_OK);
}

static void
got_rx_channel(udi_cb_t *gcb, udi_channel_t channel)
{
	rdata_t *rd = gcb->context;

	rd->rx_channel = channel;
	rd->n_tx_cbs = 0;
	udi_cb_alloc(got_tx_cb, gcb, CB_TX, rd->tx_channel);
}

static void
got_tx_channel(udi_cb_t *gcb, udi_channel_t channel)
{
	rdata_t *rd = gcb->context;

	rd->tx_channel = channel;
	udi_channel_spawn(got_rx_channel, gcb, gcb->channel, rd->rx_index, OPS_RX, rd);
}

static void
nic_bind_req(udi_nic_bind_cb_t *cb, udi_index_t tx_index, udi_index_t rx_index)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	if (!rd->ready || rd->nsr_bound || rd->unbind != NULL) {
		udi_nsr_bind_ack(cb, UDI_STAT_CANNOT_BIND);
		return;
	}
	rd->nsr_bound = TRUE;
	/* The next client starts afresh. */
	rd->promisc = rd->allmulti = FALSE;
	udi_memset(rd->hash, 0, sizeof rd->hash);
	udi_memcpy(rd->mac, rd->factory_mac, 6);
	rd->ctrl_channel = UDI_GCB(cb)->channel;
	rd->rx_index = rx_index;
	udi_channel_spawn(got_tx_channel, UDI_GCB(cb), rd->ctrl_channel, tx_index,
			  OPS_TX, rd);
}

static void
nic_off(rdata_t *rd)
{
	udi_nic_cb_t *cb = rd->enable_cb;

	rd->enabled = rd->run = rd->hold = FALSE;
	rd->link_up = FALSE;
	rd->enable_cb = NULL;
	if (cb != NULL)
		udi_nsr_enable_ack(cb, UDI_STAT_ABORTED);
	tx_flush(rd);
	run(rd);
}

static void
nic_unbind_req(udi_nic_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	rd->nsr_unbind = cb;
	nic_off(rd);
}

static void
nic_enable_req(udi_nic_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	if (rd->run || !rd->nsr_bound || rd->nsr_unbind != NULL) {
		udi_nsr_enable_ack(cb, UDI_STAT_INVALID_STATE);
		return;
	}
	rd->run = TRUE;
	rd->enable_cb = cb;
	rd->want |= WANT_RESTART;	/* if a disable has not stopped it yet */
	run(rd);
}

static void
nic_disable_req(udi_nic_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	udi_cb_free(UDI_GCB(cb));	/* there is no acknowledgement */
	nic_off(rd);
}

static void
mac_copied(udi_cb_t *gcb, udi_buf_t *buf)
{
	udi_nic_ctrl_cb_t *cb = UDI_MCB(gcb, udi_nic_ctrl_cb_t);

	cb->data_buf = buf;
	cb->indicator = 6;
	udi_nsr_ctrl_ack(cb, UDI_OK);
}

/* The upper 6 bits of the CRC-32 of the address select the bit. */
static void
hash_add(rdata_t *rd, const udi_ubit8_t *addr)
{
	udi_ubit32_t bit = crc32(addr, 6) >> 26;

	rd->hash[bit >> 4] |= (udi_ubit16_t)(1 << (bit & 15));
}

static void
nic_ctrl_req(udi_nic_ctrl_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_size_t len = cb->data_buf != NULL ? cb->data_buf->buf_size : 0, at;
	udi_ubit8_t a[6];

	switch (cb->command) {
	case UDI_NIC_PROMISC_ON:
	case UDI_NIC_PROMISC_OFF:
		rd->promisc = cb->command == UDI_NIC_PROMISC_ON;
		break;
	case UDI_NIC_ALLMULTI_ON:
	case UDI_NIC_ALLMULTI_OFF:
		rd->allmulti = cb->command == UDI_NIC_ALLMULTI_ON;
		break;
	case UDI_NIC_ADD_MULTI:
	case UDI_NIC_DEL_MULTI:
		/* All addresses to receive from now on start at `indicator'. The
		 * ones before it are those added or removed. */
		if (cb->indicator > len / 6) {
			udi_nsr_ctrl_ack(cb, UDI_STAT_NOT_UNDERSTOOD);
			return;
		}
		udi_memset(rd->hash, 0, sizeof rd->hash);
		for (at = (udi_size_t)cb->indicator * 6; at + 6 <= len; at += 6) {
			udi_buf_read(cb->data_buf, at, 6, a);
			if (a[0] & 1)
				hash_add(rd, a);
		}
		break;
	case UDI_NIC_SET_CURR_MAC:
		if (len >= 6)
			udi_buf_read(cb->data_buf, 0, 6, a);
		if (len < 6 || !valid_address(a)) {
			udi_nsr_ctrl_ack(cb, UDI_STAT_NOT_UNDERSTOOD);
			return;
		}
		udi_memcpy(rd->mac, a, 6);
		break;
	case UDI_NIC_GET_CURR_MAC:
	case UDI_NIC_GET_FACT_MAC:
		udi_buf_write(mac_copied, UDI_GCB(cb),
			      cb->command == UDI_NIC_GET_CURR_MAC ? rd->mac :
			      rd->factory_mac, 6, cb->data_buf, 0, len, rd->path);
		return;
	case UDI_NIC_HW_RESET:
		break;
	default:
		udi_nsr_ctrl_ack(cb, UDI_STAT_NOT_SUPPORTED);
		return;
	}
	/* The registers for all this may only be written while the MAC is off.
	 * That follows shortly after the acknowledgement. */
	rd->want |= WANT_RESTART;
	udi_nsr_ctrl_ack(cb, UDI_OK);
	run(rd);
}

static void
nic_info_req(udi_nic_info_cb_t *cb, udi_boolean_t reset)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	cb->interface_is_active = rd->enabled;
	cb->link_is_active = rd->link_up;
	cb->is_full_duplex = rd->link_up && rd->full_duplex;
	cb->link_mbps = rd->link_up ? rd->mbps : 0;
	cb->link_bps = 0;
	cb->tx_packets = rd->tx_packets;
	cb->rx_packets = rd->rx_packets;
	cb->tx_errors = rd->tx_errors;
	cb->rx_errors = rd->rx_errors;
	cb->tx_discards = rd->tx_discards;
	cb->rx_discards = rd->rx_discards;
	cb->tx_underrun = rd->tx_underruns;
	cb->rx_overrun = rd->rx_overruns;
	cb->collisions = rd->collisions;
	if (reset) {
		rd->tx_packets = rd->tx_errors = rd->tx_discards = 0;
		rd->tx_underruns = rd->collisions = 0;
		rd->rx_packets = rd->rx_errors = rd->rx_discards = 0;
		rd->rx_overruns = 0;
	}
	udi_nsr_info_ack(cb);
}

/* ---- management -------------------------------------------------------------- */

static void
usage_ind(udi_usage_cb_t *cb, udi_ubit8_t level)
{
	(void)level;
	udi_usage_res(cb);
}

static void
set_string(udi_instance_attr_list_t *a, const char *name, const char *value)
{
	udi_strcpy(a->attr_name, name);
	udi_strcpy((char *)a->attr_value, value);
	a->attr_length = (udi_ubit8_t)(udi_strlen(value) + 1);
	a->attr_type = UDI_ATTR_STRING;
}

static void
enumerate_req(udi_enumerate_cb_t *cb, udi_ubit8_t level)
{
	static const char hex[] = "0123456789ABCDEF";
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_instance_attr_list_t *a = cb->attr_list;
	char id[13];
	int i;

	switch (level) {
	case UDI_ENUMERATE_START:
	case UDI_ENUMERATE_START_RESCAN:
		if (!rd->ready)
			break;
		udi_strcpy(a[0].attr_name, "if_num");
		UDI_ATTR32_SET(a[0].attr_value, 0);
		a[0].attr_length = sizeof (udi_ubit32_t);
		a[0].attr_type = UDI_ATTR_UBIT32;
		set_string(&a[1], "if_media", "fe");
		for (i = 0; i < 6; i++) {
			id[2 * i] = hex[rd->factory_mac[i] >> 4];
			id[2 * i + 1] = hex[rd->factory_mac[i] & 15];
		}
		id[12] = 0;
		set_string(&a[2], "identifier", id);
		set_string(&a[3], "address_locator", "0");
		cb->attr_valid_length = 4;
		cb->child_ID = 0;
		udi_enumerate_ack(cb, UDI_ENUMERATE_OK, OPS_CTRL);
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
	rd->unbind = cb;		/* run() waits for the client's */
	run(rd);
}

static void
final_cleanup_req(udi_mgmt_cb_t *cb)
{
	udi_final_cleanup_ack(cb);
}

/* ---- init tables ------------------------------------------------------------- */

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
static udi_nd_ctrl_ops_t ctrl_ops = {
	channel_event_ind, nic_bind_req, nic_unbind_req, nic_enable_req,
	nic_disable_req, nic_ctrl_req, nic_info_req
};
static udi_nd_tx_ops_t tx_ops = {
	channel_event_ind, tx_req, tx_req
};
static udi_nd_rx_ops_t rx_ops = {
	channel_event_ind, rx_rdy
};

static const udi_ubit8_t op_flags[8] = { 0 };

static udi_primary_init_t primary_init = {
	&mgmt_ops, op_flags, 0, 4, sizeof (rdata_t), 0, 0
};
static udi_ops_init_t ops_init_list[] = {
	{ OPS_BUS, META_BUS, UDI_BUS_DEVICE_OPS_NUM, 0,
	  (udi_ops_vector_t *)&bus_ops, op_flags },
	{ OPS_CTRL, META_NIC, UDI_ND_CTRL_OPS_NUM, 0,
	  (udi_ops_vector_t *)&ctrl_ops, op_flags },
	{ OPS_TX, META_NIC, UDI_ND_TX_OPS_NUM, 0,
	  (udi_ops_vector_t *)&tx_ops, op_flags },
	{ OPS_RX, META_NIC, UDI_ND_RX_OPS_NUM, 0,
	  (udi_ops_vector_t *)&rx_ops, op_flags },
	{ OPS_INTR, META_BUS, UDI_BUS_INTR_HANDLER_OPS_NUM, 0,
	  (udi_ops_vector_t *)&intr_ops, op_flags },
	{ 0 }
};
static udi_cb_init_t cb_init_list[] = {
	{ CB_BUS_BIND, META_BUS, UDI_BUS_BIND_CB_NUM, 0, 0, NULL },
	{ CB_INTR_ATTACH, META_BUS, UDI_BUS_INTR_ATTACH_CB_NUM, 0, 0, NULL },
	{ CB_INTR_EVENT, META_BUS, UDI_BUS_INTR_EVENT_CB_NUM, 0, 0, NULL },
	{ CB_INTR_DETACH, META_BUS, UDI_BUS_INTR_DETACH_CB_NUM, 0, 0, NULL },
	{ CB_STATUS, META_NIC, UDI_NIC_STATUS_CB_NUM, 0, 0, NULL },
	{ CB_TX, META_NIC, UDI_NIC_TX_CB_NUM, 0, 0, NULL },
	{ 0 }
};
static udi_gcb_init_t gcb_init_list[] = {
	{ CB_GCB, 0 },
	{ 0 }
};

udi_init_t udi_init_info = {
	&primary_init, NULL, ops_init_list, cb_init_list, gcb_init_list, NULL
};
