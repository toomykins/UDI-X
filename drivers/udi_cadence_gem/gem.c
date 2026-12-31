/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_cadence_gem/gem.c -- UDI network driver (udi_nic) for the
 * Cadence Gigabit Ethernet MAC in Zynq, Zynq UltraScale+, Versal, FU540 and
 * PolarFire SoC. See PROVENANCE.md for its sources. One region, strict C90.
 *
 * run() is a state machine that has at most one PIO list, DMA sync or buffer
 * copy on its way. Everything that happens sets flags and calls it, and
 * ST_IDLE decides what comes next:
 *   - rd->run says that the MAC should be on, rd->up that it is. Errors that
 *     stop it, and another speed, are a stop and a new start.
 *   - A pass goes from ST_LOOK over finished and received frames to those that
 *     wait to be sent. It takes a limited number, so that other work gets
 *     its turn.
 *   - Frames that a stop leaves unsent are sent after the next start.
 *   - An unbind waits until nothing holds one of the client's control blocks.
 *
 * A look at the chip every second reads the PHY, which has no interrupt here,
 * and the counters, and finds a stopped MAC, a stuck transmitter or a lost
 * interrupt.
 *
 * Only queue 0 is used. The others, where they exist, get descriptors that
 * always belong to the driver.
 */

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_NIC_VERSION		0x101
#define UDI_X_PLATFORM_VERSION	0x091
#include <udi.h>
#include <udi_physio.h>
#include <udi_nic.h>
#include <udi_x_platform.h>
#include "gem_hw.h"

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
#define NRX		32
#define NTX		16
#define TX_CBS		24		/* more than the ring takes */
#define RX_CBS		16		/* what we ask the client for */
#define RX_PASS		16		/* frames in one pass */
#define STALL_TICKS	3

#define HEADER		14
#define MIN_FRAME	60		/* all without FCS */
#define MAX_FRAME	1518		/* with a VLAN tag */

/* The first page has the rings, the others two buffers each. */
#define PAGE		4096
#define SLOT		2048
#define PAGES		(1 + (NRX + NTX) / 2)
#define RX_RING		0
#define TX_RING		1024
#define IDLE_RX		2048		/* for the queues that are not used */
#define IDLE_TX		2112
#define RINGS		2176

/* ---- register access --------------------------------------------------------- */

/* words of the trans memory */
#define M_NWCFG		0		/* in */
#define M_DMACFG	1
#define M_RING		2		/* bus address of the first page */
#define M_QUEUES	3		/* bit N: queue N + 1 */
#define M_HASH		4		/* two words */
#define M_SA		6		/* two words */
#define M_ISR_WC	8		/* ISR is cleared by writing */
#define M_TOGGLE	9		/* the receiver needs a new start */
#define M_MDIO		10		/* in and out */
#define M_ID		11		/* out, as all that follow */
#define M_CFG1		12
#define M_CFG6		13
#define M_CTRL		14
#define M_COLL		15
#define M_RXERR		16
#define M_RXLOST	17
#define M_WORDS		18

#define B2	UDI_PIO_2BYTE
#define B4	UDI_PIO_4BYTE
#define R0	UDI_PIO_R0
#define R1	UDI_PIO_R1
#define R2	UDI_PIO_R2
#define R3	UDI_PIO_R3
#define R4	UDI_PIO_R4
#define R5	UDI_PIO_R5
#define R6	UDI_PIO_R6
#define IMM(r, v)	{ UDI_PIO_LOAD_IMM + (r), B2, (v) }
#define ANDI(r, v)	{ UDI_PIO_AND_IMM + (r), B4, (v) }
#define ADDI(r, v)	{ UDI_PIO_ADD_IMM + (r), B4, (v) }
#define DEC(r)		{ UDI_PIO_ADD_IMM + (r), B4, 0xFFFF }
#define ADD(to, r)	{ UDI_PIO_ADD + (to), B4, (r) }
#define SHR(r, n)	{ UDI_PIO_SHIFT_RIGHT + (r), B4, (n) }
#define COPY(to, from)	IMM(to, 0), { UDI_PIO_OR + (to), B4, (from) }
#define DELAY(us)	{ UDI_PIO_DELAY, 0, (us) }
#define LABEL(n)	{ UDI_PIO_LABEL, 0, (n) }
#define BR(n)		{ UDI_PIO_BRANCH, 0, (n) }
#define SKIPZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_Z }
#define SKIPNZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_NZ }
#define IN(r, reg)	{ UDI_PIO_IN + UDI_PIO_DIRECT + (r), B4, (reg) }
#define OUT(r, reg)	{ UDI_PIO_OUT + UDI_PIO_DIRECT + (r), B4, (reg) }
#define INAT(r, at)	{ UDI_PIO_IN_IND + (r), B4, (at) }
#define OUTAT(r, at)	{ UDI_PIO_OUT_IND + (r), B4, (at) }
#define END(v)		{ UDI_PIO_END_IMM, B2, (v) }
#define FROM_MEM(r, w)	IMM(R6, (w) * 4), { UDI_PIO_LOAD + UDI_PIO_MEM + R6, B4, (r) }
#define TO_MEM(w, r)	IMM(R6, (w) * 4), { UDI_PIO_STORE + UDI_PIO_MEM + R6, B4, (r) }
#define WRITE(reg, v)	IMM(R0, (v)), OUT(R0, reg)
#define SEND(reg, w)	FROM_MEM(R0, w), OUT(R0, reg)
#define READ(w, reg)	IN(R0, reg), TO_MEM(w, R0)

/* Address, filter, speed: all may change while the MAC runs, except for the
 * speed. SA1LO switches the address off until SA1HI is written. */
#define SEND_FILTER \
	SEND(HASHLO, M_HASH), SEND(HASHHI, M_HASH + 1), \
	SEND(SA1LO, M_SA), SEND(SA1HI, M_SA + 1), SEND(NWCFG, M_NWCFG)

/* Without descriptors the receiver waits. It looks again when a frame comes, or
 * at the latest when NWCTRL is written. The first GEM, that of the Zynq-7000,
 * can hang here under load and needs the receiver to be switched off and on. */
#define RESUME(done, on) \
	IN(R0, RXSTATUS), ANDI(R0, RXSTATUS_NOBUF), SKIPNZ(R0), BR(done), \
	OUT(R0, RXSTATUS), \
	FROM_MEM(R0, M_TOGGLE), SKIPNZ(R0), BR(on), \
	WRITE(NWCTRL, NWCTRL_MDEN | NWCTRL_TXEN), \
	LABEL(on), WRITE(NWCTRL, NWCTRL_MDEN | NWCTRL_TXEN | NWCTRL_RXEN), \
	LABEL(done)

/* The sum of n counters, which reading clears. */
#define SUM(w, reg, n, loop) \
	IMM(R1, 0), IMM(R2, (n)), IMM(R3, (reg)), \
	LABEL(loop), INAT(R0, R3), ADD(R1, R0), ADDI(R3, 4), \
	DEC(R2), SKIPZ(R2), BR(loop), TO_MEM(w, R1)

/* A management frame takes 26 us at 2.5 MHz. */
#define MDIO_WAIT(loop, done) \
	IMM(R2, 20), \
	LABEL(loop), IN(R0, NWSTATUS), ANDI(R0, NWSTATUS_IDLE), SKIPZ(R0), BR(done), \
	DELAY(10), DEC(R2), SKIPZ(R2), BR(loop), END(1), \
	LABEL(done)

#define L_PROBE		0		/* the start; 7 is the last allowed */
#define L_STOP		1
#define L_START		2
#define L_FILTER	3
#define L_KICK		4
#define L_RESUME	5
#define L_CHECK		6
#define L_MDIO		7

static udi_pio_trans_t reg_list[] = {
	READ(M_ID, MODID),
	READ(M_CFG1, DCFG1),
	READ(M_CFG6, DCFG6),
	READ(M_SA, SA1LO),
	READ(M_SA + 1, SA1HI),
	READ(M_NWCFG, NWCFG),
	END(0),

	/* Both directions stop at once and the transmitter goes back to the
	 * start of its ring. A burst on the bus still ends. All interrupts go
	 * off, those that only firmware uses as well. One that is pending
	 * stays so until ISR is cleared, and the line may be shared. */
	LABEL(L_STOP),
	WRITE(NWCTRL, NWCTRL_MDEN),
	IMM(R1, 0), DEC(R1), OUT(R1, IDR),
	FROM_MEM(R5, M_ISR_WC),
	IN(R0, ISR), SKIPZ(R5), OUT(R0, ISR),
	FROM_MEM(R3, M_QUEUES), IMM(R4, 0),
	LABEL(10),
	SKIPNZ(R3), BR(12),
	COPY(R0, R3), ANDI(R0, 1), SKIPNZ(R0), BR(11),
	COPY(R2, R4), ADDI(R2, Q1_IDR), OUTAT(R1, R2),
	COPY(R2, R4), ADDI(R2, Q1_ISR), INAT(R0, R2), SKIPZ(R5), OUTAT(R0, R2),
	LABEL(11),
	ADDI(R4, 4), SHR(R3, 1), BR(10),
	LABEL(12),
	DELAY(10),
	END(0),

	LABEL(L_START),
	WRITE(TXSTATUS, 0xFFFF),
	WRITE(RXSTATUS, 0xFFFF),
	IN(R0, ISR), FROM_MEM(R1, M_ISR_WC), SKIPZ(R1), OUT(R0, ISR),
	SEND(DMACFG, M_DMACFG),
	FROM_MEM(R1, M_RING),
	COPY(R0, R1), ADDI(R0, RX_RING), OUT(R0, RXQBASE),
	COPY(R0, R1), ADDI(R0, TX_RING), OUT(R0, TXQBASE),
	FROM_MEM(R3, M_QUEUES), IMM(R4, 0),
	LABEL(13),
	SKIPNZ(R3), BR(15),
	COPY(R0, R3), ANDI(R0, 1), SKIPNZ(R0), BR(14),
	COPY(R0, R1), ADDI(R0, IDLE_RX), COPY(R2, R4), ADDI(R2, Q1_RXQBASE), OUTAT(R0, R2),
	COPY(R0, R1), ADDI(R0, IDLE_TX), COPY(R2, R4), ADDI(R2, Q1_TXQBASE), OUTAT(R0, R2),
	LABEL(14),
	ADDI(R4, 4), SHR(R3, 1), BR(13),
	LABEL(15),
	SEND_FILTER,
	WRITE(SA2LO, 0), OUT(R0, SA3LO), OUT(R0, SA4LO),
	WRITE(NWCTRL, NWCTRL_MDEN | NWCTRL_CLRSTAT),
	WRITE(IER, INT_ALL),
	WRITE(NWCTRL, NWCTRL_MDEN | NWCTRL_TXEN | NWCTRL_RXEN),
	END(0),

	LABEL(L_FILTER),
	SEND_FILTER,
	END(0),

	LABEL(L_KICK),
	WRITE(NWCTRL, NWCTRL_MDEN | NWCTRL_TXEN | NWCTRL_RXEN | NWCTRL_TSTART),
	END(0),

	LABEL(L_RESUME),
	RESUME(16, 17),
	END(0),

	LABEL(L_CHECK),
	READ(M_CTRL, NWCTRL),
	SUM(M_COLL, STAT_COLL, STAT_COLL_N, 18),
	SUM(M_RXERR, STAT_RXERR, STAT_RXERR_N, 19),
	SUM(M_RXLOST, STAT_RXLOST, STAT_RXLOST_N, 20),
	FROM_MEM(R0, M_CTRL), ANDI(R0, NWCTRL_RXEN), SKIPNZ(R0), END(0),
	RESUME(21, 22),
	END(0),

	LABEL(L_MDIO),
	MDIO_WAIT(23, 24),
	SEND(PHYMNTNC, M_MDIO),
	MDIO_WAIT(25, 26),
	READ(M_MDIO, PHYMNTNC),
	END(0)
};

/* Interrupt preprocessing: pass on what is pending. Reading ISR clears it, or
 * in some configurations of the core writing the bits back. */
#define ARM_INTR \
	IMM(R0, UDI_INTR_NO_EVENT), IMM(R1, 0),		/* label 0 */ \
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, UDI_PIO_1BYTE, R0 }, \
	END(0), \
	LABEL(1), LABEL(2), LABEL(3), \
	IN(R0, ISR), ANDI(R0, INT_ALL), SKIPNZ(R0), BR(9)
#define END_INTR \
	{ UDI_PIO_END, B2, R0 }, \
	LABEL(9), \
	IMM(R0, UDI_INTR_UNCLAIMED), IMM(R1, 0), \
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, UDI_PIO_1BYTE, R0 }, \
	END(0)

static udi_pio_trans_t intr_rc_list[] = { ARM_INTR, END_INTR };
static udi_pio_trans_t intr_wc_list[] = { ARM_INTR, OUT(R0, ISR), END_INTR };

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))
#define ATTRIBUTES	(UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER)

/* ---- state ------------------------------------------------------------------- */

enum {
	ST_BIND,			/* resources still come in */
	ST_PROBED,
	ST_QUIET,			/* whatever firmware did has stopped */
	ST_SCAN, ST_SCANNED,		/* look for the PHY */
	ST_PHY,				/* set it up */
	ST_IDLE,
	ST_LINK,			/* read the PHY's state */
	ST_BUILT, ST_STARTED,
	ST_STOPPED, ST_CHECKED,
	ST_LOOK, ST_RX, ST_FRAME, ST_COPIED, ST_GIVEN,	/* a pass */
	ST_TX, ST_FILLED, ST_SEND,
	ST_LEAVE			/* unbind, and the MAC is off for good */
};

/* rd->want */
#define WANT_RESTART	0x01
#define WANT_FILTER	0x02
#define WANT_LOOK	0x04
#define WANT_KICK	0x08
#define WANT_CHECK	0x10
#define WANT_LINK	0x20

#define NO_PHY		0xFF

typedef struct {
	udi_ubit8_t	*va;
	udi_ubit32_t	bus;
	udi_dma_handle_t dmah;
} page_t;

typedef struct {
	udi_init_context_t init_context;

	/* bus side */
	udi_channel_event_cb_t *bound_cb;	/* until the bind completes */
	udi_cb_t	*bus_gcb;	/* the bus bind cb; NULL: not bound */
	udi_cb_t	*io_gcb, *timer_gcb, *status_gcb;
	udi_dma_constraints_t constraints;
	udi_boolean_t	have_constraints;
	udi_pio_handle_t regs;
	udi_pio_handle_t intr_regs;	/* until the bridge takes it over */
	udi_ubit32_t	*mem;
	udi_buf_path_t	path;
	udi_boolean_t	have_path;
	udi_channel_t	intr_channel;
	udi_boolean_t	intr_attached;
	udi_ubit8_t	n_event_cbs;
	udi_boolean_t	known;		/* it is a GEM */
	udi_boolean_t	ready;		/* the bind has completed */
	udi_mgmt_cb_t	*unbind;
	udi_ubit8_t	attr[4];	/* plat_clock_frequency */

	/* the state machine */
	int		st;
	udi_boolean_t	busy;		/* a call has not come back */
	udi_boolean_t	running, again;
	udi_boolean_t	ok;		/* the last PIO list has succeeded */
	udi_ubit8_t	step;		/* in ST_PHY and ST_LINK */

	/* the chip */
	udi_ubit8_t	want;
	udi_boolean_t	run, up;
	udi_boolean_t	fresh;		/* started since the last tick */
	udi_boolean_t	hold;		/* do not start before the next one */
	udi_ubit32_t	config;		/* NWCFG without speed and filter */
	udi_ubit8_t	mac[6], factory_mac[6];
	udi_ubit32_t	hash[2];
	udi_boolean_t	promisc, allmulti;
	udi_ubit8_t	phy;		/* its address */
	udi_boolean_t	phy_1000;
	udi_ubit16_t	partner;	/* ANLPAR */
	udi_ubit32_t	speed;		/* the speed bits of NWCFG */
	udi_boolean_t	link_up, link_reported, status_busy;
	udi_ubit8_t	stall;
	udi_ubit32_t	tx_done, tx_seen;

	/* memory */
	udi_ubit8_t	n_pages;
	page_t		page[PAGES];
	udi_boolean_t	built;		/* the rings are valid */
	udi_ubit8_t	rx_next, rx_left;	/* frames left in this pass */
	udi_boolean_t	rx_given;	/* descriptors, since the last sync */
	udi_ubit16_t	rx_len;
	udi_ubit32_t	rx_flags;
	udi_ubit8_t	tx_put, tx_n;	/* tx_n frames up to tx_put are the chip's */
	udi_ubit8_t	tx_new;		/* and so many after it will be */
	udi_ubit8_t	tx_synced;
	udi_boolean_t	tx_idle;	/* the transmitter found nothing to send */
	udi_boolean_t	tx_again;	/* started again for it, without effect so far */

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
	udi_nic_rx_cb_t	*rx_cb;		/* for the frame at rx_next */

	udi_ubit32_t	tx_packets, tx_errors, tx_discards, tx_underruns, collisions;
	udi_ubit32_t	rx_packets, rx_errors, rx_discards, rx_overruns;
	udi_ubit32_t	n_intr, restarts;
} rdata_t;

static void run(rdata_t *rd);
static void probed(rdata_t *rd);
static void quieted(rdata_t *rd);
static void phy_done(rdata_t *rd);
static void leave(rdata_t *rd);

/* ---- the state machine's calls ------------------------------------------------ */

static void
next(rdata_t *rd, int st)
{
	rd->st = st;
	rd->again = TRUE;
}

static void
pio_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	rdata_t *rd = gcb->context;

	(void)buf;
	rd->ok = st == UDI_OK && result == 0;
	rd->busy = FALSE;
	run(rd);
}

/* Run a PIO list, then go to state st. */
static void
pio(rdata_t *rd, udi_index_t label, int st)
{
	rd->st = st;
	rd->busy = TRUE;
	udi_pio_trans(pio_done, rd->io_gcb, rd->regs, label, NULL, rd->mem);
}

static void
sync_done(udi_cb_t *gcb)
{
	rdata_t *rd = gcb->context;

	rd->busy = FALSE;
	run(rd);
}

static void
sync(rdata_t *rd, int page, udi_size_t offset, udi_size_t len, udi_ubit8_t dir, int st)
{
	rd->st = st;
	rd->busy = TRUE;
	udi_dma_sync(sync_done, rd->io_gcb, rd->page[page].dmah, offset, len, dir);
}

static void
mdio_read(rdata_t *rd, udi_ubit8_t reg, int st)
{
	rd->mem[M_MDIO] = PHYMNTNC_READ | (udi_ubit32_t)rd->phy << 23 |
			  (udi_ubit32_t)reg << 18;
	pio(rd, L_MDIO, st);
}

static void
mdio_write(rdata_t *rd, udi_ubit8_t reg, udi_ubit16_t value, int st)
{
	rd->mem[M_MDIO] = PHYMNTNC_WRITE | (udi_ubit32_t)rd->phy << 23 |
			  (udi_ubit32_t)reg << 18 | value;
	pio(rd, L_MDIO, st);
}

/* What mdio_read() has got. All ones: nobody answered. */
static udi_ubit16_t
mdio_data(rdata_t *rd)
{
	return (udi_ubit16_t)(rd->ok ? rd->mem[M_MDIO] & 0xFFFF : 0xFFFF);
}

/* Something went wrong. Start again, but only once in a second. */
static void
restart(rdata_t *rd, const char *why)
{
	if (!rd->up || (rd->want & WANT_RESTART))
		return;
	udi_debug_printf("udi_cadence_gem: %s, restarting\n", why);
	rd->restarts++;
	rd->hold = rd->fresh;
	rd->want |= WANT_RESTART;
}

/* ---- descriptors ---------------------------------------------------------------- */

/* Bytes make them independent of the CPU's order. The byte that says whose a
 * descriptor is is written last and read first, with one access and a barrier
 * between it and the others. */

static udi_ubit32_t
get32(const udi_ubit8_t *p)
{
	return p[0] | (udi_ubit32_t)p[1] << 8 | (udi_ubit32_t)p[2] << 16 |
	       (udi_ubit32_t)p[3] << 24;
}

static udi_ubit8_t *
descriptor(rdata_t *rd, int ring, int i)
{
	return rd->page[0].va + ring + i * DESC_SIZE;
}

static void
barrier(rdata_t *rd)
{
	udi_dma_mem_barrier(rd->page[0].dmah);
}

/* Buffers 0 to NRX - 1 receive, the others send. */
#define BUF_PAGE(i)	(1 + (i) / 2)
#define BUF_OFFSET(i)	((udi_ubit32_t)((i) & 1) * SLOT)

static udi_ubit8_t *
buffer(rdata_t *rd, int i)
{
	return rd->page[BUF_PAGE(i)].va + BUF_OFFSET(i);
}

static void
put_address(rdata_t *rd, udi_ubit8_t *d, int i, udi_ubit8_t flags)
{
	udi_ubit32_t bus = rd->page[BUF_PAGE(i)].bus + BUF_OFFSET(i);

	d[1] = (udi_ubit8_t)(bus >> 8);
	d[2] = (udi_ubit8_t)(bus >> 16);
	d[3] = (udi_ubit8_t)(bus >> 24);
	barrier(rd);
	*(volatile udi_ubit8_t *)d = (udi_ubit8_t)((bus & 0xFC) | flags);
}

static void
rx_give(rdata_t *rd, int i)
{
	udi_ubit8_t *d = descriptor(rd, RX_RING, i);

	udi_memset(d + 4, 0, 4);
	put_address(rd, d, i, i == NRX - 1 ? RXD0_WRAP : 0);
}

static void
tx_give(rdata_t *rd, int i, udi_size_t len)
{
	udi_ubit8_t *d = descriptor(rd, TX_RING, i);
	udi_ubit32_t w = (udi_ubit32_t)len | TXD1_LAST;

	d[4] = (udi_ubit8_t)w;
	d[5] = (udi_ubit8_t)(w >> 8);
	d[6] = 0;
	barrier(rd);
	*(volatile udi_ubit8_t *)(d + 7) = i == NTX - 1 ? TXD1_WRAP : 0;
}

static void
build_rings(rdata_t *rd)
{
	int i;

	/* What the client did not take in time is lost with the old ring. */
	for (i = 0; rd->built && i < NRX; i++)
		if (descriptor(rd, RX_RING, i)[0] & RXD0_USED)
			rd->rx_discards++;
	udi_memset(rd->page[0].va, 0, RINGS);
	for (i = 0; i < NRX; i++)
		rx_give(rd, i);
	for (i = 0; i < NTX; i++) {
		put_address(rd, descriptor(rd, TX_RING, i), NRX + i, 0);
		descriptor(rd, TX_RING, i)[7] = TXD1_USED | (i == NTX - 1 ? TXD1_WRAP : 0);
	}
	descriptor(rd, IDLE_RX, 0)[0] = RXD0_USED | RXD0_WRAP;
	descriptor(rd, IDLE_TX, 0)[7] = TXD1_USED | TXD1_WRAP;
	rd->rx_next = rd->tx_put = rd->tx_n = rd->tx_new = 0;
	rd->rx_given = FALSE;
	rd->built = TRUE;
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

static udi_ubit32_t
link_mbps(rdata_t *rd)
{
	return rd->speed & NWCFG_1000 ? 1000 : rd->speed & NWCFG_100 ? 100 : 10;
}

static void
link_set(rdata_t *rd, udi_boolean_t up, udi_ubit32_t speed)
{
	if (up && speed != rd->speed) {
		rd->speed = speed;
		if (rd->up) {			/* not an error, start at once */
			rd->want |= WANT_RESTART;
			rd->hold = FALSE;
		}
	}
	if (up != rd->link_up) {
		rd->link_up = up;
		if (up)
			udi_debug_printf("udi_cadence_gem: link up, %u Mbit/s, %s duplex\n",
					 (unsigned)link_mbps(rd),
					 rd->speed & NWCFG_FD ? "full" : "half");
		else
			udi_debug_printf("udi_cadence_gem: link down\n");
	}
	link_report(rd);
}

/* ST_LINK: one PHY register after the other. */
static void
link_step(rdata_t *rd)
{
	udi_ubit16_t v = mdio_data(rd), common;
	udi_ubit32_t speed;

	switch (rd->step++) {
	case 0:
		mdio_read(rd, PHY_BMSR, ST_LINK);
		return;
	case 1:
		if (v == 0xFFFF || (v & (BMSR_LINK | BMSR_ANEGDONE)) !=
		    (BMSR_LINK | BMSR_ANEGDONE))
			break;
		mdio_read(rd, PHY_ANLPAR, ST_LINK);
		return;
	case 2:
		if (v == 0xFFFF)		/* the PHY did not answer */
			break;
		rd->partner = v;
		if (rd->phy_1000) {
			mdio_read(rd, PHY_GBSR, ST_LINK);
			return;
		}
		v = 0;
		/* FALLTHROUGH */
	default:
		if (v == 0xFFFF)
			break;
		common = rd->partner;
		speed = rd->phy_1000 && (v & GBSR_1000FD) ?
			NWCFG_1000 | NWCFG_FD :
			common & AN_100FD ? NWCFG_100 | NWCFG_FD :
			common & AN_100 ? NWCFG_100 :
			common & AN_10FD ? NWCFG_FD : 0;
		next(rd, ST_IDLE);
		link_set(rd, TRUE, speed);
		return;
	}
	next(rd, ST_IDLE);
	link_set(rd, FALSE, 0);
}

/* ---- PHY at bind ------------------------------------------------------------- */

static void
scanned(rdata_t *rd)
{
	udi_ubit16_t id = mdio_data(rd);

	if (id != 0 && id != 0xFFFF) {
		udi_debug_printf("udi_cadence_gem: PHY %d, ID %04x\n", (int)rd->phy,
				 (unsigned)id);
		rd->step = 0;
		next(rd, ST_PHY);
	} else if (++rd->phy < 32)
		next(rd, ST_SCAN);
	else {
		/* A switch or another MAC at the end of the wires, or a PHY on
		 * the bus of another GEM. Firmware knows the speed. */
		rd->phy = NO_PHY;
		udi_debug_printf("udi_cadence_gem: no PHY, fixed at %u Mbit/s\n",
				 (unsigned)link_mbps(rd));
		phy_done(rd);
	}
}

static void
phy_step(rdata_t *rd)
{
	switch (rd->step++) {
	case 0:
		mdio_read(rd, PHY_BMSR, ST_PHY);
		return;
	case 1:
		rd->phy_1000 = rd->ok && (mdio_data(rd) & BMSR_EXTENDED);
		mdio_write(rd, PHY_ANAR, AN_CSMA | AN_10 | AN_10FD | AN_100 | AN_100FD,
			   ST_PHY);
		return;
	case 2:
		/* The Zynq-7000 cannot do half duplex at this speed. */
		if (rd->phy_1000) {
			mdio_write(rd, PHY_GBCR, GBCR_1000FD, ST_PHY);
			return;
		}
		/* FALLTHROUGH */
	case 3:
		rd->step = 4;
		mdio_write(rd, PHY_BMCR, BMCR_ANEG, ST_PHY);
		return;
	default:
		phy_done(rd);
	}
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

/* Take the oldest frame from the ring. */
static udi_nic_tx_cb_t *
tx_take(rdata_t *rd)
{
	int i = (rd->tx_put + NTX - rd->tx_n) % NTX;
	udi_nic_tx_cb_t *cb = rd->slot_cb[i];

	rd->slot_cb[i] = NULL;
	rd->tx_n--;
	cb->chain = NULL;
	return cb;
}

/* The ring is synced: take the frames that the chip has sent. */
static void
tx_reclaim(rdata_t *rd)
{
	udi_nic_tx_cb_t *head = NULL, **end = &head;
	udi_ubit8_t flags;

	while (rd->tx_n > 0) {
		flags = *(volatile udi_ubit8_t *)
			(descriptor(rd, TX_RING, (rd->tx_put + NTX - rd->tx_n) % NTX) + 7);
		if (!(flags & TXD1_USED))
			break;
		rd->tx_done++;
		rd->tx_again = FALSE;
		if (flags & TXD1_ERRORS) {
			rd->tx_errors++;
			if (flags & TXD1_UNDERRUN)
				rd->tx_underruns++;
		} else
			rd->tx_packets++;
		*end = tx_take(rd);
		end = &(*end)->chain;
	}
	tx_give_back(rd, head);
}

/* The chip has stopped: what it has not sent goes back to the queue. */
static void
tx_unsent(rdata_t *rd)
{
	udi_nic_tx_cb_t *head = NULL, **end = &head, *last = NULL;

	while (rd->tx_n > 0) {
		last = tx_take(rd);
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

/* ST_TX: copy what waits and fits into the slots behind the ring's frames.
 * Without a link it waits, as then there may be no transmit clock. */
static void
tx_fill(rdata_t *rd)
{
	udi_nic_tx_cb_t *cb;
	udi_ubit8_t *slot;
	udi_size_t len;
	int i;

	rd->tx_new = rd->tx_synced = 0;
	while (rd->up && rd->run && !(rd->want & WANT_RESTART) && rd->link_up &&
	       (cb = rd->tx_head) != NULL && rd->tx_n + rd->tx_new < NTX) {
		rd->tx_head = cb->chain;
		if (rd->tx_head == NULL)
			rd->tx_tail = NULL;
		cb->chain = NULL;
		i = (rd->tx_put + rd->tx_new++) % NTX;
		slot = buffer(rd, NRX + i);
		len = cb->tx_buf->buf_size;
		udi_buf_read(cb->tx_buf, 0, len, slot);
		if (len < MIN_FRAME)	/* the MAC pads as well, QEMU's does not */
			udi_memset(slot + len, 0, MIN_FRAME - len);
		rd->slot_cb[i] = cb;
	}
	next(rd, rd->tx_new != 0 ? ST_FILLED : ST_IDLE);
}

/* ST_FILLED: once the frames are out, hand over their descriptors. */
static void
tx_filled(rdata_t *rd)
{
	udi_size_t len;
	int i;

	if (rd->tx_synced < rd->tx_new) {
		i = NRX + (rd->tx_put + rd->tx_synced++) % NTX;
		sync(rd, BUF_PAGE(i), BUF_OFFSET(i), SLOT, UDI_DMA_OUT, ST_FILLED);
		return;
	}
	for (; rd->tx_new > 0; rd->tx_new--) {
		len = rd->slot_cb[rd->tx_put]->tx_buf->buf_size;
		tx_give(rd, rd->tx_put, len < MIN_FRAME ? MIN_FRAME : len);
		rd->tx_put = (udi_ubit8_t)((rd->tx_put + 1) % NTX);
		rd->tx_n++;
	}
	rd->tx_again = FALSE;
	sync(rd, 0, TX_RING, NTX * DESC_SIZE, UDI_DMA_OUT, ST_SEND);
}

static void
tx_req(udi_nic_tx_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_nic_tx_cb_t *after;
	udi_size_t len;

	for (; cb != NULL; cb = after) {
		after = cb->chain;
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
	run(rd);
}

/* ---- receive ----------------------------------------------------------------- */

static void
rx_recycle(rdata_t *rd)
{
	rx_give(rd, rd->rx_next);
	rd->rx_next = (udi_ubit8_t)((rd->rx_next + 1) % NRX);
	rd->rx_left--;
	rd->rx_given = TRUE;
}

/* ST_RX: the ring is synced, look for the next frame. */
static void
rx_look(rdata_t *rd)
{
	udi_ubit8_t *d;

	while (rd->built && rd->enabled && rd->rx_left > 0) {
		d = descriptor(rd, RX_RING, rd->rx_next);
		if (!(*(volatile udi_ubit8_t *)d & RXD0_USED))
			break;
		barrier(rd);
		rd->rx_flags = get32(d + 4);
		rd->rx_len = (udi_ubit16_t)(rd->rx_flags & RXD1_LEN);
		if ((rd->rx_flags & (RXD1_SOF | RXD1_EOF)) != (RXD1_SOF | RXD1_EOF) ||
		    rd->rx_len < HEADER || rd->rx_len > MAX_FRAME) {
			rd->rx_errors++;
			rx_recycle(rd);
			continue;
		}
		rd->rx_cb = rd->rx_head;
		if (rd->rx_cb == NULL)
			break;		/* rx_rdy() goes on */
		rd->rx_head = rd->rx_cb->chain;
		if (rd->rx_head == NULL)
			rd->rx_tail = NULL;
		rd->rx_cb->chain = NULL;
		sync(rd, BUF_PAGE(rd->rx_next), BUF_OFFSET(rd->rx_next), rd->rx_len,
		     UDI_DMA_IN, ST_FRAME);
		return;
	}
	if (rd->rx_left == 0)
		rd->want |= WANT_LOOK;
	if (rd->rx_given && rd->up) {
		rd->rx_given = FALSE;
		sync(rd, 0, RX_RING, NRX * DESC_SIZE, UDI_DMA_OUT, ST_GIVEN);
	} else
		next(rd, ST_TX);
}

static void
rx_copied(udi_cb_t *gcb, udi_buf_t *buf)
{
	rdata_t *rd = gcb->context;

	rd->rx_cb->rx_buf = buf;
	rd->busy = FALSE;
	run(rd);
}

/* ST_FRAME: the frame is synced, copy it. */
static void
rx_copy(rdata_t *rd)
{
	udi_nic_rx_cb_t *cb = rd->rx_cb;

	cb->rx_status = 0;
	cb->rx_valid = 0;
	cb->addr_match = rd->rx_flags & RXD1_BROADCAST ? UDI_NIC_RX_BROADCAST :
			 rd->rx_flags & (RXD1_MULTIHASH | RXD1_UNIHASH) ? UDI_NIC_RX_HASH :
			 rd->promisc ? UDI_NIC_RX_UNKNOWN : UDI_NIC_RX_EXACT;
	rd->st = ST_COPIED;
	rd->busy = TRUE;
	udi_buf_write(rx_copied, UDI_GCB(cb), buffer(rd, rd->rx_next), rd->rx_len,
		      cb->rx_buf, 0, cb->rx_buf != NULL ? cb->rx_buf->buf_size : 0,
		      rd->path);
}

/* ST_COPIED: deliver it. */
static void
rx_deliver(rdata_t *rd)
{
	udi_nic_rx_cb_t *cb = rd->rx_cb;

	rd->rx_cb = NULL;
	rx_recycle(rd);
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
	next(rd, ST_RX);
}

static void
rx_rdy(udi_nic_rx_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	if (rd->rx_tail != NULL)
		rd->rx_tail->chain = cb;
	else {
		rd->rx_head = cb;
		rd->want |= WANT_LOOK;		/* a frame may wait for it */
	}
	while (cb->chain != NULL)
		cb = cb->chain;
	rd->rx_tail = cb;
	run(rd);
}

/* ---- the engine -------------------------------------------------------------- */

/* Address, filter and speed for the next L_START or L_FILTER. */
static void
set_filter(rdata_t *rd)
{
	rd->mem[M_NWCFG] = rd->config | rd->speed | (rd->promisc ? NWCFG_PROMISC : 0);
	rd->mem[M_HASH] = rd->allmulti ? 0xFFFFFFFFUL : rd->hash[0];
	rd->mem[M_HASH + 1] = rd->allmulti ? 0xFFFFFFFFUL : rd->hash[1];
	rd->mem[M_SA] = get32(rd->mac);
	rd->mem[M_SA + 1] = rd->mac[4] | (udi_ubit32_t)rd->mac[5] << 8;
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

/* ST_IDLE: what is next? */
static void
decide(rdata_t *rd)
{
	udi_ubit8_t want = rd->want;

	if (rd->up && (!rd->run || (want & WANT_RESTART))) {
		rd->want = 0;
		rd->up = FALSE;
		pio(rd, L_STOP, ST_STOPPED);
	} else if (rd->run && (want & WANT_LINK)) {
		rd->want &= (udi_ubit8_t)~WANT_LINK;
		rd->step = 0;
		next(rd, ST_LINK);
	} else if (rd->up && (want & WANT_FILTER)) {
		rd->want &= (udi_ubit8_t)~WANT_FILTER;
		set_filter(rd);
		pio(rd, L_FILTER, ST_IDLE);
	} else if (rd->up && (want & WANT_CHECK)) {
		rd->want &= (udi_ubit8_t)~WANT_CHECK;
		pio(rd, L_CHECK, ST_CHECKED);
	} else if (rd->up && (want & WANT_KICK)) {
		rd->want &= (udi_ubit8_t)~WANT_KICK;
		pio(rd, L_KICK, ST_IDLE);
	} else if (rd->up && (want & WANT_LOOK)) {
		rd->want &= (udi_ubit8_t)~WANT_LOOK;
		rd->rx_left = RX_PASS;
		sync(rd, 0, 0, IDLE_RX, UDI_DMA_IN, ST_LOOK);
	} else if (rd->up) {
		if (rd->tx_head != NULL && rd->link_up && rd->tx_n < NTX)
			next(rd, ST_TX);
	} else if (rd->run) {
		if (rd->hold)
			return;
		build_rings(rd);
		sync(rd, 0, 0, RINGS, UDI_DMA_OUT, ST_BUILT);
	} else if (!rd->status_busy) {
		if (rd->nsr_unbind != NULL)
			nsr_gone(rd);
		if (rd->unbind != NULL && !rd->nsr_bound) {
			if (rd->ready)
				udi_timer_cancel(rd->timer_gcb);
			rd->ready = FALSE;
			if (rd->known)
				pio(rd, L_STOP, ST_LEAVE);
			else
				next(rd, ST_LEAVE);
		}
	}
}

/* ST_STARTED */
static void
started(rdata_t *rd)
{
	udi_nic_cb_t *cb = rd->enable_cb;
	udi_nic_tx_cb_t *t;

	next(rd, ST_IDLE);
	rd->up = rd->fresh = TRUE;
	rd->stall = 0;
	/* intr_event_ind() ignores what comes before `up' is set. */
	rd->want |= WANT_LOOK;
	if (!rd->ok) {
		rd->want = WANT_RESTART;	/* stop it and wait */
		rd->hold = TRUE;
		if (cb != NULL)
			rd->run = FALSE;
	}
	rd->enable_cb = NULL;
	if (cb == NULL)
		return;
	rd->enabled = rd->ok;
	rd->link_reported = FALSE;
	udi_nsr_enable_ack(cb, rd->ok ? UDI_OK : UDI_STAT_HW_PROBLEM);
	t = rd->tx_free;
	if (rd->ok && t != NULL) {
		rd->tx_free = NULL;
		udi_nsr_tx_rdy(t);
	}
	link_report(rd);
}

/* ST_CHECKED */
static void
checked(rdata_t *rd)
{
	next(rd, ST_IDLE);
	if (!rd->ok)
		return;
	rd->collisions += rd->mem[M_COLL];
	rd->rx_errors += rd->mem[M_RXERR];
	rd->rx_overruns += rd->mem[M_RXLOST];
	if ((rd->mem[M_CTRL] & (NWCTRL_TXEN | NWCTRL_RXEN)) != (NWCTRL_TXEN | NWCTRL_RXEN))
		restart(rd, "transmitter or receiver off");
}

static void
step(rdata_t *rd)
{
	switch (rd->st) {
	case ST_PROBED:
		probed(rd);
		break;
	case ST_QUIET:
		quieted(rd);
		break;
	case ST_SCAN:
		mdio_read(rd, PHY_ID1, ST_SCANNED);
		break;
	case ST_SCANNED:
		scanned(rd);
		break;
	case ST_PHY:
		phy_step(rd);
		break;
	case ST_IDLE:
		decide(rd);
		break;
	case ST_LINK:
		link_step(rd);
		break;
	case ST_BUILT:
		set_filter(rd);
		rd->want = 0;
		pio(rd, L_START, ST_STARTED);
		break;
	case ST_STARTED:
		started(rd);
		break;
	case ST_STOPPED:
		/* What has arrived is delivered, as far as the client has room.
		 * An unsent frame has a copy with the client. */
		rd->rx_left = NRX;
		sync(rd, 0, 0, IDLE_RX, UDI_DMA_IN, ST_LOOK);
		break;
	case ST_CHECKED:
		checked(rd);
		break;
	case ST_LOOK:
		tx_reclaim(rd);
		/* It may have looked just before the last frame was there. If a
		 * second start does not help either, tick() does. */
		if (rd->tx_idle && rd->tx_n > 0 && !rd->tx_again) {
			rd->want |= WANT_KICK;
			rd->tx_again = TRUE;
		}
		rd->tx_idle = FALSE;
		if (!rd->up) {
			tx_unsent(rd);
			if (!rd->enabled)
				tx_flush(rd);
		}
		next(rd, ST_RX);
		break;
	case ST_RX:
		rx_look(rd);
		break;
	case ST_FRAME:
		rx_copy(rd);
		break;
	case ST_COPIED:
		rx_deliver(rd);
		break;
	case ST_GIVEN:
		pio(rd, L_RESUME, ST_TX);
		break;
	case ST_TX:
		tx_fill(rd);
		break;
	case ST_FILLED:
		tx_filled(rd);
		break;
	case ST_SEND:
		rd->want &= (udi_ubit8_t)~WANT_KICK;
		pio(rd, L_KICK, ST_IDLE);
		break;
	case ST_LEAVE:
		rd->busy = TRUE;		/* nothing else may start */
		leave(rd);
		break;
	default:			/* ST_BIND */
		break;
	}
}

/* Calls may come back at once, and the client may call from within. Both only
 * ask for another round, so the stack does not grow. */
static void
run(rdata_t *rd)
{
	rd->again = TRUE;
	if (rd->running)
		return;
	rd->running = TRUE;
	while (rd->again) {
		rd->again = FALSE;
		if (!rd->busy)
			step(rd);
	}
	rd->running = FALSE;
}

static void
tick(void *context, udi_ubit32_t nmissed)
{
	rdata_t *rd = context;

	(void)nmissed;
	rd->hold = rd->fresh = FALSE;
	if (rd->run && rd->phy != NO_PHY)
		rd->want |= WANT_LINK;
	if (rd->up && rd->run) {
		if (rd->tx_n == 0 || rd->tx_done != rd->tx_seen || !rd->link_up)
			rd->stall = 0;
		else if (++rd->stall >= STALL_TICKS)
			restart(rd, "transmitter stuck");
		rd->tx_seen = rd->tx_done;
		rd->want |= WANT_CHECK | WANT_LOOK;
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
	udi_ubit16_t isr = cb->intr_result;

	(void)flags;
	rd->n_intr++;
	/* First return the cb. Then the rings show what came meanwhile. */
	udi_intr_event_rdy(cb);
	if (!rd->up)
		return;
	if (isr & INT_TXFAIL)
		restart(rd, "transmit error");
	if (isr & INT_AHB)
		restart(rd, "bus error");
	if (isr & INT_TXUSED)
		rd->tx_idle = TRUE;
	rd->want |= WANT_LOOK;
	run(rd);
}

/* ---- bind, in the order of the functions ------------------------------------- */

static void
bind_fail(rdata_t *rd, const char *why, udi_status_t st)
{
	udi_channel_event_cb_t *cb = rd->bound_cb;

	/* The management agent unbinds next, which releases everything. */
	udi_debug_printf("udi_cadence_gem: bind failed: %s\n", why);
	rd->bound_cb = NULL;
	rd->st = ST_IDLE;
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
	pio(rd, L_PROBE, ST_PROBED);
}

static void
got_mem(udi_cb_t *gcb, void *mem)
{
	rdata_t *rd = gcb->context;

	rd->mem = mem;
	udi_pio_map(got_regs, gcb, 0, 0, GEM_REGS, reg_list, NELEM(reg_list),
		    ATTRIBUTES, 0, 0);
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
		udi_cb_free(UDI_GCB(cb));
		bind_fail(rd, "no bus", st);
		return;
	}
	rd->bus_gcb = UDI_GCB(cb);
	rd->constraints = constraints;
	rd->have_constraints = TRUE;
	udi_cb_alloc(got_gcb, rd->bus_gcb, CB_GCB, UDI_NULL_CHANNEL);
}

/* ST_PROBED: is this a chip that we know? */
static void
probed(rdata_t *rd)
{
	udi_ubit32_t id = rd->mem[M_ID], cfg1 = rd->mem[M_CFG1], bus;
	udi_ubit16_t type = (udi_ubit16_t)(id >> 16 & 0xFFF);
	udi_ubit8_t *m = rd->factory_mac;
	int i;

	/* Types 0 and 1 are the older 10/100 MAC with other registers. */
	if (!rd->ok || type < 2 || type == 0xFFF) {
		udi_debug_printf("udi_cadence_gem: module ID %08x\n", (unsigned)id);
		bind_fail(rd, "not a GEM", UDI_STAT_CANNOT_BIND);
		return;
	}
	rd->known = TRUE;
	for (i = 0; i < 6; i++)
		m[i] = (udi_ubit8_t)(rd->mem[M_SA + i / 4] >> 8 * (i % 4));
	udi_debug_printf("udi_cadence_gem: module ID %08x, MAC %02x:%02x:%02x:%02x:%02x:%02x\n",
			 (unsigned)id, m[0], m[1], m[2], m[3], m[4], m[5]);
	udi_memcpy(rd->mac, m, 6);

	/* The PCS bits belong to the board, and firmware has set them. */
	bus = cfg1 >> DCFG1_BUS_SHIFT & 7;
	rd->speed = rd->mem[M_NWCFG] & (NWCFG_1000 | NWCFG_100 | NWCFG_FD);
	rd->config = (rd->mem[M_NWCFG] & (NWCFG_PCS | NWCFG_SGMII)) | NWCFG_MCAST |
		     NWCFG_1536 | NWCFG_NOFCS | NWCFG_NOPAUSE |
		     (bus == 4 ? 2UL : bus == 2 ? 1UL : 0UL) << NWCFG_BUS_SHIFT;
	rd->mem[M_ISR_WC] = !(cfg1 & DCFG1_ISR_RC);
	rd->mem[M_TOGGLE] = type == 2;
	rd->mem[M_QUEUES] = rd->mem[M_CFG6] >> 1 & 0x7F;
	rd->mem[M_DMACFG] = DMACFG_RXBUF(SLOT) | DMACFG_FIFO | DMACFG_INCR16;
	pio(rd, L_STOP, ST_QUIET);
}

static void got_clock(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t len);

static void
quieted(rdata_t *rd)
{
	udi_ubit8_t *m = rd->mac;

	rd->st = ST_BIND;
	if ((m[0] & 1) || (m[0] | m[1] | m[2] | m[3] | m[4] | m[5]) == 0) {
		bind_fail(rd, "firmware has set no station address", UDI_STAT_HW_PROBLEM);
		return;
	}
	udi_instance_attr_get(got_clock, rd->bus_gcb, UDI_X_PLAT_A_CLOCK_FREQUENCY, 0,
			      rd->attr, sizeof rd->attr);
}

static void got_constraints(udi_cb_t *gcb, udi_dma_constraints_t constraints,
			    udi_status_t st);

/* The first clock is that of the register interface. It gives the management
 * clock, which may have 2.5 MHz. If it is unknown, take the slowest. */
static void
got_clock(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t len)
{
	static const udi_dma_constraints_attr_spec_t attrs[] = {
		{ UDI_DMA_ADDRESSABLE_BITS, 32 },
		{ UDI_DMA_SCGTH_MAX_ELEMENTS, 1 },
		{ UDI_DMA_SCGTH_FORMAT, UDI_SCGTH_32 | UDI_SCGTH_DRIVER_MAPPED },
		{ UDI_DMA_ELEMENT_ALIGNMENT_BITS, 6 }
	};
	static const udi_ubit16_t mhz[] = { 20, 40, 80, 120, 160, 240, 320 };
	rdata_t *rd = gcb->context;
	udi_ubit32_t hz = type == UDI_ATTR_UBIT32 && len == 4 ? UDI_ATTR32_GET(rd->attr) : 0;
	udi_ubit8_t i = 0;

	while (i < NELEM(mhz) && (hz == 0 || hz > mhz[i] * 1000000UL))
		i++;
	rd->config |= (udi_ubit32_t)i << NWCFG_MDC_SHIFT;
	udi_dma_constraints_attr_set(got_constraints, gcb, rd->constraints, attrs,
				     NELEM(attrs), 0);
}

static void got_path(udi_cb_t *gcb, udi_buf_path_t path);

static void
got_page(udi_cb_t *gcb, udi_dma_handle_t h, void *mem, udi_size_t gap,
	 udi_boolean_t single, udi_scgth_t *sg, udi_boolean_t must_swap)
{
	rdata_t *rd = gcb->context;
	page_t *p;

	(void)gap;
	(void)must_swap;			/* we write bytes */
	if (mem == NULL) {
		bind_fail(rd, "no DMA memory", UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	p = &rd->page[rd->n_pages++];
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

static void intr_mapped(udi_cb_t *gcb, udi_pio_handle_t h);

static void
got_path(udi_cb_t *gcb, udi_buf_path_t path)
{
	rdata_t *rd = gcb->context;

	rd->mem[M_RING] = rd->page[0].bus;
	rd->path = path;
	rd->have_path = TRUE;
	if (rd->mem[M_ISR_WC])
		udi_pio_map(intr_mapped, gcb, 0, 0, GEM_REGS, intr_wc_list,
			    NELEM(intr_wc_list), ATTRIBUTES, 0, 0);
	else
		udi_pio_map(intr_mapped, gcb, 0, 0, GEM_REGS, intr_rc_list,
			    NELEM(intr_rc_list), ATTRIBUTES, 0, 0);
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

	rd->intr_regs = h;
	udi_channel_spawn(got_intr_channel, gcb, gcb->channel, 0, OPS_INTR, rd);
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
	set_filter(rd);			/* for the management clock */
	rd->phy = 0;
	pio(rd, L_FILTER, ST_SCAN);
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
	udi_cb_alloc(got_event_cb, rd->bus_gcb, CB_INTR_EVENT, rd->intr_channel);
}

/* The PHY negotiates from now on, or there is none. */
static void
phy_done(rdata_t *rd)
{
	udi_channel_event_cb_t *cb = rd->bound_cb;
	udi_time_t t;

	rd->link_up = rd->phy == NO_PHY;
	t.seconds = 1;
	t.nanoseconds = 0;
	udi_timer_start_repeating(tick, rd->timer_gcb, t);
	rd->ready = TRUE;
	rd->bound_cb = NULL;
	next(rd, ST_IDLE);
	udi_channel_event_complete(cb, UDI_OK);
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

/* ST_LEAVE: no client, no list running, the MAC is off. */
static void
leave(rdata_t *rd)
{
	if (rd->intr_attached)
		udi_cb_alloc(got_detach, rd->io_gcb, CB_INTR_DETACH, rd->bus_gcb->channel);
	else
		udi_bus_unbind_req(UDI_MCB(rd->bus_gcb, udi_bus_bind_cb_t));
}

static void
intr_detach_ack(udi_intr_detach_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	udi_cb_free(UDI_GCB(cb));
	rd->intr_attached = FALSE;
	udi_channel_close(rd->intr_channel);
	leave(rd);
}

static void
bus_unbind_ack(udi_bus_bind_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_mgmt_cb_t *mgmt = rd->unbind;

	while (rd->n_pages > 0)
		udi_dma_free(rd->page[--rd->n_pages].dmah);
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
	udi_debug_printf("udi_cadence_gem: unbound after %u interrupts, %u restarts\n",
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
	cb->media_type = UDI_NIC_GIGETHER;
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
	/* What the last client has set is not for this one. */
	rd->promisc = rd->allmulti = FALSE;
	rd->hash[0] = rd->hash[1] = 0;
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

	if (!rd->nsr_bound) {
		/* A client whose bind was refused may send this too. */
		udi_nsr_unbind_ack(cb, UDI_OK);
		return;
	}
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
	if (rd->phy != NO_PHY)
		rd->want |= WANT_LINK;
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

/* Bit N of the hash is the parity of address bits N, N + 6, ... N + 42. */
static void
hash_add(udi_ubit32_t *hash, const udi_ubit8_t *a)
{
	int i, bit = 0;

	for (i = 0; i < 48; i++)
		bit ^= (a[i / 8] >> (i % 8) & 1) << (i % 6);
	hash[bit / 32] |= (udi_ubit32_t)1 << (bit % 32);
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
		rd->hash[0] = rd->hash[1] = 0;
		for (at = (udi_size_t)cb->indicator * 6; at + 6 <= len; at += 6) {
			udi_buf_read(cb->data_buf, at, 6, a);
			if (a[0] & 1)
				hash_add(rd->hash, a);
		}
		break;
	case UDI_NIC_SET_CURR_MAC:
		if (len >= 6)
			udi_buf_read(cb->data_buf, 0, 6, a);
		if (len < 6 || (a[0] & 1)) {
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
		rd->want |= WANT_RESTART;
		break;
	default:
		udi_nsr_ctrl_ack(cb, UDI_STAT_NOT_SUPPORTED);
		return;
	}
	/* The registers follow shortly after the acknowledgement. */
	rd->want |= WANT_FILTER;
	udi_nsr_ctrl_ack(cb, UDI_OK);
	run(rd);
}

static void
nic_info_req(udi_nic_info_cb_t *cb, udi_boolean_t reset)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	cb->interface_is_active = rd->enabled;
	cb->link_is_active = rd->link_up;
	cb->is_full_duplex = rd->link_up && (rd->speed & NWCFG_FD);
	cb->link_mbps = rd->link_up ? link_mbps(rd) : 0;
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
		set_string(&a[1], "if_media", "ge");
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
