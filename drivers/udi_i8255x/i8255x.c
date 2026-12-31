/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_i8255x/i8255x.c -- UDI network driver (udi_nic) for the Intel
 * 8255x, the PRO/100 family. PROVENANCE.md has the sources and the limits.
 * One region, strict C90.
 *
 * Registers. One udi_pio_trans() runs at a time. pump() picks the next one from
 * the wishes in the region data, so commands to the chip never overlap.
 * Everything that changes a wish ends with pump().
 *
 * Command unit. It works on one list at a time: either the setup list
 * (configure, station address, multicast) or all frames that wait, up to
 * NTX. The last block has the EL bit. The next list starts when this one has
 * finished, so the driver never edits a block that the chip may be reading.
 *
 * Receive unit. The frame descriptors form a ring, each with its buffer behind
 * it. EL marks the one that was given back last. When the chip fills that one it
 * stops and says so (RNR), and is started again at the first free one.
 *
 * Frames are copied both ways. A 2 KiB half page holds a descriptor and
 * its frame, which is what the chip calls the simplified mode.
 *
 * A half-second tick does whatever an interrupt should have caused, reads the
 * link state from the PHY and collects the chip's counters. If a command list
 * does not finish or the chip does not answer, the driver resets it and starts
 * again. If the reset fails as well, the link goes down and the driver
 * tries again every two seconds.
 */

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_PCI_VERSION		0x101
#define UDI_NIC_VERSION		0x101
#include <udi.h>
#include <udi_physio.h>
#include <udi_pci.h>
#include <udi_nic.h>
#include "i8255x_hw.h"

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
#define CB_NIC_STATUS	5
#define CB_NIC_TX	6
#define CB_GCB		7

#define NRX		32	/* receive buffers */
#define NTX		16	/* transmit slots, control blocks, frames in a list */
#define SLOT		2048
#define PAGE		4096
#define NPAGES		(1 + (NRX + NTX) / 2)
#define MIN_LEN		60	/* shorter frames are padded */
#define MAX_LEN		1514	/* without the CRC */
#define RX_SPACE	1536	/* so that a longer frame shows its length */
#define MAX_MULTI	64	/* more than that: receive all of them */
#define EVENT_CBS	4
#define RX_CBS		8	/* that the NSR should hand us */

/* page 0 */
#define AT_CONFIG	0x000
#define AT_IA		0x040
#define AT_MULTI	0x080
#define AT_STATS	0x300

#define TICK_NS		500000000UL
#define CU_TICKS	4	/* a list may take this long */
#define RETRY_TICKS	4	/* between resets of a dead chip */

/* ---- PIO --------------------------------------------------------------- */

/* words of the trans memory */
#define M_ARG		0	/* in: pointer, EEPROM bits or MDI command */
#define M_CMD		1	/* in: SCB command */
#define M_BUSY		2	/* in: not while one of these status bits is set */
#define M_COUNT		3	/* in: polls for M_BUSY, or EEPROM bits */
#define M_RESULT	4	/* out */
#define M_STATUS	5	/* out: SCB status word */
#define M_WORDS		6

#define ACCEPT_POLLS	1000	/* 2 us each, for the previous SCB command */

/* results */
#define RES_OK		0
#define RES_TIMEOUT	1
#define RES_BUSY	2	/* the status bits stayed on */

#define B1	UDI_PIO_1BYTE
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
#define MOV(d, s)	{ UDI_PIO_STORE + UDI_PIO_DIRECT + (d), B4, (s) }
#define AND(d, s)	{ UDI_PIO_AND + (d), B4, (s) }
#define OR(d, s)	{ UDI_PIO_OR + (d), B4, (s) }
#define ANDI(r, v)	{ UDI_PIO_AND_IMM + (r), B4, (v) }
#define ORI(r, v)	{ UDI_PIO_OR_IMM + (r), B4, (v) }
#define INC(r)		{ UDI_PIO_ADD_IMM + (r), B4, 1 }
#define DEC(r)		{ UDI_PIO_ADD_IMM + (r), B4, 0xFFFF }
#define SHL(r, n)	{ UDI_PIO_SHIFT_LEFT + (r), B4, (n) }
#define SHR(r, n)	{ UDI_PIO_SHIFT_RIGHT + (r), B4, (n) }
#define DELAY(us)	{ UDI_PIO_DELAY, 0, (us) }
#define LABEL(n)	{ UDI_PIO_LABEL, 0, (n) }
#define BR(n)		{ UDI_PIO_BRANCH, 0, (n) }
#define SKIPNZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_NZ }
#define SKIPZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_Z }
#define IN(r, size, reg)	{ UDI_PIO_IN + UDI_PIO_DIRECT + (r), size, (reg) }
#define OUT(r, size, reg)	{ UDI_PIO_OUT + UDI_PIO_DIRECT + (r), size, (reg) }
#define ENDI(v)		{ UDI_PIO_END_IMM, B2, (v) }
#define GETW(r, w)	IMM(R6, (w) * 4), { UDI_PIO_LOAD + UDI_PIO_MEM + R6, B4, (r) }
#define PUTW(r, w)	IMM(R6, (w) * 4), { UDI_PIO_STORE + UDI_PIO_MEM + R6, B4, (r) }
/* A register read that also pushes earlier writes through the bridges */
#define STATUS(r)	IMM(r, 0), IN(r, B2, SCB_STATUS)
/* The read pushes the write out before the wait starts. */
#define EE_OUT(r)	OUT(r, B2, EEPROM), IN(R0, B2, EEPROM), DELAY(4)

/* where a trans may start: 1 to 7 */
#define L_RESET		1
#define L_COMMAND	2
#define L_UNMASK	3
#define L_STATUS	4
#define L_EE_SIZE	5
#define L_EE_WORD	6
#define L_MDI		7

static udi_pio_trans_t reg_list[] = {
	/* Stop and reset. The mask is off again after a reset. */
	LABEL(L_RESET),
	IMM(R0, MASK_ALL), OUT(R0, B1, SCB_MASK),
	IMM(R0, 0xFF), OUT(R0, B1, SCB_ACK),
	IMM(R0, PORT_SELECTIVE), OUT(R0, B4, PORT), STATUS(R1), DELAY(20),
	IMM(R0, PORT_RESET), OUT(R0, B4, PORT), STATUS(R1), DELAY(20),
	IMM(R0, MASK_ALL), OUT(R0, B1, SCB_MASK),
	STATUS(R1), PUTW(R1, M_STATUS),
	IMM(R1, 0), IN(R1, B1, SCB_MASK), PUTW(R1, M_RESULT),
	ENDI(RES_OK),

	/* SCB command M_CMD with pointer M_ARG, once the previous one is
	 * accepted and the bits of M_BUSY are off. The first takes a moment
	 * whatever the command, so it has a limit of its own. */
	LABEL(L_COMMAND),
	IMM(R5, ACCEPT_POLLS),
	LABEL(10),
	IMM(R0, 0), IN(R0, B1, SCB_CMD),
	SKIPNZ(R0), BR(11),
	DEC(R5), SKIPNZ(R5), ENDI(RES_TIMEOUT),
	DELAY(2), BR(10),
	LABEL(11),
	GETW(R5, M_COUNT),
	GETW(R3, M_BUSY),
	LABEL(12),
	STATUS(R1), AND(R1, R3),
	SKIPNZ(R1), BR(13),
	DEC(R5), SKIPNZ(R5), ENDI(RES_BUSY),
	DELAY(2), BR(12),
	LABEL(13),
	GETW(R1, M_ARG), OUT(R1, B4, SCB_POINTER),
	GETW(R1, M_CMD), OUT(R1, B1, SCB_CMD),
	STATUS(R1),
	ENDI(RES_OK),

	LABEL(L_UNMASK),
	IMM(R0, 0), OUT(R0, B1, SCB_MASK),
	LABEL(L_STATUS),
	STATUS(R1), PUTW(R1, M_STATUS),
	ENDI(RES_OK),

	/* The number of EEPROM address bits: start bit, read opcode and zeros
	 * go out until the EEPROM pulls its output low. 0: it never does. */
	LABEL(L_EE_SIZE),
	IMM(R1, 0), EE_OUT(R1),
	IMM(R2, 0xC000),
	IMM(R4, 0),
	LABEL(20),
	MOV(R1, R2), SHR(R1, 13), ANDI(R1, EE_DI), ORI(R1, EE_CS),
	EE_OUT(R1), ORI(R1, EE_SK), EE_OUT(R1),
	INC(R4),
	IN(R0, B2, EEPROM), ANDI(R0, EE_DO), SKIPNZ(R0), BR(21),
	DEC(R1), EE_OUT(R1),
	SHL(R2, 1),
	MOV(R3, R4), { UDI_PIO_ADD_IMM + R3, B4, 0xFFF5 },	/* 3 + 8 clocks */
	SKIPZ(R3), BR(20),
	IMM(R4, 3),
	LABEL(21),
	{ UDI_PIO_ADD_IMM + R4, B4, 0xFFFD },
	PUTW(R4, M_RESULT),
	IMM(R1, 0), EE_OUT(R1),
	ENDI(RES_OK),

	/* One EEPROM word: M_COUNT bits of M_ARG, from bit 15 down, go out.
	 * Then 16 bits come in. */
	LABEL(L_EE_WORD),
	GETW(R2, M_ARG),
	GETW(R5, M_COUNT),
	LABEL(30),
	MOV(R1, R2), SHR(R1, 13), ANDI(R1, EE_DI), ORI(R1, EE_CS),
	EE_OUT(R1), ORI(R1, EE_SK), EE_OUT(R1), DEC(R1), EE_OUT(R1),
	SHL(R2, 1),
	DEC(R5), SKIPZ(R5), BR(30),
	IMM(R5, 16), IMM(R3, 0),
	LABEL(31),
	IMM(R1, EE_CS | EE_SK), EE_OUT(R1),
	IN(R0, B2, EEPROM), SHR(R0, 3), ANDI(R0, 1), SHL(R3, 1), OR(R3, R0),
	DEC(R1), EE_OUT(R1),
	DEC(R5), SKIPZ(R5), BR(31),
	PUTW(R3, M_RESULT),
	IMM(R1, 0), EE_OUT(R1),
	ENDI(RES_OK),

	/* One PHY register. A frame takes 26 us on the wire. */
	LABEL(L_MDI),
	GETW(R1, M_ARG), OUT(R1, B4, MDI),
	IMM(R5, 100),
	LABEL(40),
	DELAY(10),
	IN(R1, B4, MDI),
	MOV(R0, R1), SHR(R0, MDI_READY_BIT), ANDI(R0, 1),
	SKIPZ(R0), BR(41),
	DEC(R5), SKIPZ(R5), BR(40),
	ENDI(RES_TIMEOUT),
	LABEL(41),
	/* No interrupt was asked for, but the event is set all the same. Left
	 * alone it keeps the line asserted after the next real event. */
	IMM(R0, EV_MDI >> 8), OUT(R0, B1, SCB_ACK),
	SHL(R1, 16), SHR(R1, 16), PUTW(R1, M_RESULT),
	ENDI(RES_OK)
};

/* Interrupt preprocessing: acknowledge the events and return the status word.
 * All ones means that nothing answers at this address. */
static udi_pio_trans_t intr_list[] = {
	IMM(R0, UDI_INTR_NO_EVENT), IMM(R1, 0),		/* 0: arming */
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 },
	ENDI(0),
	LABEL(1), LABEL(2), LABEL(3),
	STATUS(R0),
	MOV(R1, R0), { UDI_PIO_ADD_IMM + R1, B4, 1 }, SHL(R1, 16),
	SKIPNZ(R1), BR(9),
	MOV(R1, R0), ANDI(R1, EV_ALL), SHR(R1, 8), ANDI(R1, 0xFF),
	SKIPNZ(R1), BR(9),
	OUT(R1, B1, SCB_ACK), IN(R1, B1, SCB_ACK),
	{ UDI_PIO_END, B2, R0 },
	LABEL(9),
	IMM(R0, UDI_INTR_UNCLAIMED), IMM(R1, 0),
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 },
	ENDI(0)
};

/* Configuration space: the IDs and the revision. */
static udi_pio_trans_t cfg_list[] = {
	IN(R1, B4, 0x00), PUTW(R1, M_RESULT),
	IMM(R1, 0), IN(R1, B1, 0x08), PUTW(R1, M_STATUS),
	ENDI(RES_OK)
};

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))

/* ---- state ------------------------------------------------------------- */

typedef struct {
	udi_dma_handle_t dmah;
	void		*va;
	udi_ubit32_t	bus;
} page_t;

/* the trans that is running */
enum {
	IO_NONE, IO_CONFIG_SPACE, IO_PROBE, IO_EE_SIZE, IO_EE_WORD, IO_PHY,
	IO_RESET, IO_LOAD, IO_UNMASK, IO_CU, IO_RU, IO_STATUS, IO_STATS, IO_LINK
};
/* the chip: quiet, taking its base addresses, running */
enum { HW_OFF, HW_LOAD, HW_UP };
/* what the command unit is working on */
enum { CU_IDLE, CU_SETUP, CU_TX };

typedef struct {
	udi_init_context_t init_context;

	udi_channel_event_cb_t *bound_cb;	/* until the bind completes */
	udi_cb_t	*bus_gcb;	/* the bus bind cb; NULL: not bound */
	udi_cb_t	*io_gcb, *tick_gcb, *alloc_gcb;
	udi_dma_constraints_t constraints;
	udi_boolean_t	have_constraints;
	udi_pio_handle_t cfg, regs;
	udi_pio_handle_t intr_regs;	/* until the bridge takes it over */
	udi_ubit32_t	*mem;
	page_t		page[NPAGES];
	udi_ubit8_t	n_pages;
	udi_buf_path_t	path;
	udi_boolean_t	have_path;
	udi_channel_t	intr_channel;
	udi_boolean_t	intr_attached;
	udi_ubit8_t	n_event_cbs;
	udi_boolean_t	ticking;
	udi_boolean_t	ready;		/* bound to the bus and usable */

	/* the chip */
	udi_boolean_t	is_82557;	/* the first generation */
	udi_ubit16_t	ee_at, ee_bits, ee_sum, ee_phy;
	udi_ubit8_t	phy, phy_tries;
	udi_ubit8_t	fact_mac[6], mac[6];

	/* what goes on */
	int		io, hw, cu;
	udi_ubit8_t	load;		/* step of HW_LOAD */
	udi_ubit8_t	cu_ticks;	/* age of the list */
	udi_boolean_t	fault;		/* the chip needs a reset */
	udi_ubit8_t	faults;		/* since a list was last finished */
	udi_ubit8_t	retry;		/* ticks until the next attempt */
	udi_boolean_t	want_setup, want_ru, want_status, want_stats, want_link;

	/* link */
	udi_ubit8_t	link_step;
	udi_ubit16_t	bmcr, anar;
	udi_boolean_t	link_up, link_reported, full_duplex, status_busy;
	udi_ubit16_t	mbps;

	/* receive filter */
	udi_boolean_t	promisc, allmulti, too_many;
	udi_ubit8_t	n_multi;
	udi_ubit8_t	multi[MAX_MULTI][6];

	/* the NSR */
	udi_channel_t	ctrl_channel, tx_channel, rx_channel;
	udi_index_t	rx_chan_index;
	udi_ubit8_t	n_tx_cbs;
	udi_boolean_t	nsr_bound, enabled;
	udi_nic_cb_t	*enable_cb, *unbind_cb;
	udi_mgmt_cb_t	*unbind;

	/* transmit: cu_n slots from tx_first are with the chip, then tx_wait */
	udi_nic_tx_cb_t	*tx_free;	/* ours, not with the NSR */
	udi_nic_tx_cb_t	*tx_cb[NTX];
	udi_ubit8_t	tx_first, cu_n, tx_wait;

	/* receive */
	udi_ubit8_t	rx_next;	/* the oldest descriptor */
	udi_nic_rx_cb_t	*rx_head, *rx_tail;	/* the NSR's, empty */
	udi_boolean_t	rx_busy;	/* rx_next is being copied */

	udi_ubit32_t	tx_packets, rx_packets, tx_errors, rx_errors, tx_discards,
			rx_discards, underruns, overruns, collisions;
	udi_ubit32_t	n_intr, n_resets;
} rdata_t;

static void pump(rdata_t *rd);
static void rx_kick(rdata_t *rd);
static void link_report(rdata_t *rd);
static void leave(rdata_t *rd);
static void bind_fail(rdata_t *rd, const char *why, udi_status_t st);
static void bind_pages(rdata_t *rd);

/* ---- shared memory ----------------------------------------------------- */

typedef volatile udi_ubit8_t vbyte_t;

static void
put16(vbyte_t *p, udi_ubit32_t v)
{
	p[0] = (udi_ubit8_t)(v & 0xFF);
	p[1] = (udi_ubit8_t)((v >> 8) & 0xFF);
}

static void
put32(vbyte_t *p, udi_ubit32_t v)
{
	put16(p, v);
	put16(p + 2, v >> 16);
}

static udi_ubit32_t
get16(vbyte_t *p)
{
	udi_ubit32_t v = p[0];

	return v | (udi_ubit32_t)p[1] << 8;
}

static udi_ubit32_t
get32(vbyte_t *p)
{
	udi_ubit32_t v = get16(p);

	return v | get16(p + 2) << 16;
}

/* slots 0 to NRX-1 receive, the others transmit */
#define TX_SLOT(i)	(NRX + (i))
#define SLOT_PAGE(s)	(1 + (s) / 2)

static vbyte_t *
slot_va(rdata_t *rd, int s)
{
	return (vbyte_t *)rd->page[SLOT_PAGE(s)].va + (s & 1) * SLOT;
}

static udi_ubit32_t
slot_bus(rdata_t *rd, int s)
{
	return rd->page[SLOT_PAGE(s)].bus + (udi_ubit32_t)(s & 1) * SLOT;
}

static void
slot_barrier(rdata_t *rd, int s)
{
	udi_dma_mem_barrier(rd->page[SLOT_PAGE(s)].dmah);
}

/* ---- running a trans --------------------------------------------------- */

static void io_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st,
		    udi_ubit16_t result);

static void
io(rdata_t *rd, int what, udi_index_t label)
{
	udi_assert(rd->io == IO_NONE);
	rd->io = what;
	/* may call back before it returns: nothing after this */
	udi_pio_trans(io_done, rd->io_gcb, what == IO_CONFIG_SPACE ? rd->cfg :
		      rd->regs, label, NULL, rd->mem);
}

static void
command(rdata_t *rd, int what, udi_ubit32_t cmd, udi_ubit32_t pointer,
	udi_ubit32_t busy, udi_ubit32_t polls)
{
	rd->mem[M_CMD] = cmd;
	rd->mem[M_ARG] = pointer;
	rd->mem[M_BUSY] = busy;
	rd->mem[M_COUNT] = polls;
	io(rd, what, L_COMMAND);
}

static void
read_word(rdata_t *rd)
{
	rd->mem[M_ARG] = (6UL << rd->ee_bits | rd->ee_at) << (13 - rd->ee_bits);
	rd->mem[M_COUNT] = 3UL + rd->ee_bits;
	io(rd, IO_EE_WORD, L_EE_WORD);
}

static void
read_phy(rdata_t *rd, int what, udi_ubit32_t reg)
{
	rd->mem[M_ARG] = MDI_READ | (udi_ubit32_t)rd->phy << 21 | reg << 16;
	io(rd, what, L_MDI);
}

/* ---- transmit ---------------------------------------------------------- */

/* Control blocks go back to the NSR, or stay here while it is disabled. */
static void
tx_return(rdata_t *rd, udi_nic_tx_cb_t *head)
{
	udi_nic_tx_cb_t *t;

	if (head == NULL)
		return;
	if (rd->enabled && rd->enable_cb == NULL) {
		udi_nsr_tx_rdy(head);
		return;
	}
	for (t = head; t->chain != NULL; t = t->chain)
		;
	t->chain = rd->tx_free;
	rd->tx_free = head;
}

/* Copy a frame to the next free slot. The list is linked when it starts. */
static void
tx_put(rdata_t *rd, udi_nic_tx_cb_t *cb, udi_size_t len)
{
	int i = (rd->tx_first + rd->cu_n + rd->tx_wait) % NTX;
	udi_ubit8_t *block = (udi_ubit8_t *)rd->page[SLOT_PAGE(TX_SLOT(i))].va +
			     (TX_SLOT(i) & 1) * SLOT;

	udi_buf_read(cb->tx_buf, 0, len, block + TCB_FRAME);
	if (len < MIN_LEN) {
		udi_memset(block + TCB_FRAME + len, 0, MIN_LEN - len);
		len = MIN_LEN;
	}
	put16(block + CB_STATUS, 0);
	put32(block + TCB_TBD, 0xFFFFFFFFUL);
	put16(block + TCB_COUNT, TCB_EOF | (udi_ubit32_t)len);
	block[TCB_THRESHOLD] = 0xE0;
	block[TCB_TBD_COUNT] = 0;
	rd->tx_cb[i] = cb;
	rd->tx_wait++;
}

static void
tx_req(udi_nic_tx_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_nic_tx_cb_t *next, *back = NULL;
	udi_size_t len;

	for (; cb != NULL; cb = next) {
		next = cb->chain;
		cb->chain = NULL;
		len = cb->tx_buf != NULL ? cb->tx_buf->buf_size : 0;
		if (rd->enabled && rd->link_up && len >= 14 && len <= MAX_LEN &&
		    rd->cu_n + rd->tx_wait < NTX) {
			tx_put(rd, cb, len);
			continue;
		}
		if (len != 0)		/* 0: an idle one comes home */
			rd->tx_discards++;
		cb->chain = back;
		back = cb;
	}
	tx_return(rd, back);
	pump(rd);
}

/* Take n slots from the front and return their control blocks. */
static void
tx_release(rdata_t *rd, udi_ubit8_t n)
{
	udi_nic_tx_cb_t *head = NULL, *tail = NULL, *cb;

	for (; n > 0; n--) {
		cb = rd->tx_cb[rd->tx_first];
		rd->tx_cb[rd->tx_first] = NULL;
		rd->tx_first = (udi_ubit8_t)((rd->tx_first + 1) % NTX);
		cb->chain = NULL;
		if (tail != NULL)
			tail->chain = cb;
		else
			head = cb;
		tail = cb;
	}
	tx_return(rd, head);
}

/* Drop the frames that wait: the link or the chip is gone. */
static void
tx_drop(rdata_t *rd)
{
	udi_ubit8_t n = (udi_ubit8_t)(rd->cu_n + rd->tx_wait);

	rd->tx_discards += n;
	rd->cu_n = rd->tx_wait = 0;
	tx_release(rd, n);
}

static void
start_tx(rdata_t *rd)
{
	udi_ubit8_t k, i = rd->tx_first;
	vbyte_t *block;

	for (k = 1; k <= rd->tx_wait; k++, i = (udi_ubit8_t)((i + 1) % NTX)) {
		block = slot_va(rd, TX_SLOT(i));
		put16(block + CB_COMMAND, k == rd->tx_wait ?
		      CB_TRANSMIT | CB_EL : CB_TRANSMIT);
		put32(block + CB_LINK, slot_bus(rd, TX_SLOT((i + 1) % NTX)));
		slot_barrier(rd, TX_SLOT(i));
	}
	rd->cu = CU_TX;
	rd->cu_ticks = 0;
	rd->cu_n = rd->tx_wait;
	rd->tx_wait = 0;
	command(rd, IO_CU, CMD_CU_START, slot_bus(rd, TX_SLOT(rd->tx_first)),
		CUS_ACTIVE, 100);
}

/* ---- the setup list ---------------------------------------------------- */

static void
start_setup(rdata_t *rd)
{
	vbyte_t *page = rd->page[0].va, *c = page + AT_CONFIG + CB_ARGS;
	udi_ubit32_t bus = rd->page[0].bus;
	int i, k;

	/* All chips know these 22 bytes. What is not named here has the value
	 * that the manual gives for normal operation. */
	for (i = 0; i < CONFIG_BYTES; i++)
		c[i] = 0;
	c[0] = CONFIG_BYTES;
	c[1] = 0x08;			/* receive FIFO threshold */
	c[6] = 0x32;			/* plain blocks and counters */
	c[7] = 0x03;			/* drop short frames, retry underruns */
	c[8] = 0x01;			/* MII */
	c[10] = 0x2E;			/* 7 bytes of preamble, no loopback, and
					 * the source address is in the frame */
	c[12] = 0x60;			/* interframe gap */
	c[14] = 0xF2;
	c[15] = (udi_ubit8_t)(rd->promisc ? 0x49 : 0x48);
	c[17] = 0x40;
	c[18] = 0xF2;			/* pad, and never strip */
	/* The PHY's pin tells the duplex. From the 82558: no wake-up, no pause */
	c[19] = (udi_ubit8_t)(rd->is_82557 ? 0x80 : 0x86);
	c[20] = 0x3F;
	c[21] = (udi_ubit8_t)(rd->allmulti || rd->too_many ? 0x0D : 0x05);
	put16(page + AT_CONFIG + CB_STATUS, 0);
	put16(page + AT_CONFIG + CB_COMMAND, CB_CONFIGURE);
	put32(page + AT_CONFIG + CB_LINK, bus + AT_IA);

	put16(page + AT_IA + CB_STATUS, 0);
	put16(page + AT_IA + CB_COMMAND, CB_IA);
	put32(page + AT_IA + CB_LINK, bus + AT_MULTI);
	for (i = 0; i < 6; i++)
		page[AT_IA + CB_ARGS + i] = rd->mac[i];

	put16(page + AT_MULTI + CB_STATUS, 0);
	put16(page + AT_MULTI + CB_COMMAND, CB_MULTICAST | CB_EL);
	put32(page + AT_MULTI + CB_LINK, bus + AT_CONFIG);
	put16(page + AT_MULTI + CB_ARGS, rd->n_multi * 6UL);
	for (k = 0; k < rd->n_multi; k++)
		for (i = 0; i < 6; i++)
			page[AT_MULTI + CB_ARGS + 2 + 6 * k + i] = rd->multi[k][i];

	udi_dma_mem_barrier(rd->page[0].dmah);
	rd->want_setup = FALSE;
	rd->cu = CU_SETUP;
	rd->cu_ticks = 0;
	command(rd, IO_CU, CMD_CU_START, bus + AT_CONFIG, CUS_ACTIVE, 100);
}

/* Has the command unit finished its list? Its last block says so. */
static void
cu_check(rdata_t *rd)
{
	vbyte_t *last;
	udi_ubit8_t k, n = rd->cu_n;

	if (rd->hw != HW_UP || rd->cu == CU_IDLE || rd->io == IO_CU)
		return;
	if (rd->cu == CU_SETUP) {
		udi_dma_mem_barrier(rd->page[0].dmah);
		last = (vbyte_t *)rd->page[0].va + AT_MULTI;
		if (get16(last + CB_STATUS) & CBS_DONE) {
			rd->cu = CU_IDLE;
			rd->faults = 0;
		}
		return;
	}
	k = (udi_ubit8_t)((rd->tx_first + n - 1) % NTX);
	slot_barrier(rd, TX_SLOT(k));
	if (!(get16(slot_va(rd, TX_SLOT(k)) + CB_STATUS) & CBS_DONE))
		return;
	for (k = 0; k < n; k++) {
		int s = TX_SLOT((rd->tx_first + k) % NTX);

		slot_barrier(rd, s);
		if (get16(slot_va(rd, s) + CB_STATUS) & CBS_OK)
			rd->tx_packets++;
		else
			rd->tx_errors++;
	}
	rd->cu = CU_IDLE;
	rd->cu_n = 0;
	tx_release(rd, n);
}

/* ---- receive ----------------------------------------------------------- */

/* An empty ring. Only while the chip is quiet and nothing is being copied. */
static void
rx_init(rdata_t *rd)
{
	vbyte_t *d;
	int i;

	for (i = 0; i < NRX; i++) {
		d = slot_va(rd, i);
		put16(d + RFD_STATUS, 0);
		put16(d + RFD_COMMAND, i == NRX - 1 ? RFD_EL : 0);
		put32(d + RFD_LINK, slot_bus(rd, (i + 1) % NRX));
		put32(d + RFD_RBD, 0xFFFFFFFFUL);
		put16(d + RFD_COUNT, 0);
		put16(d + RFD_SIZE, RX_SPACE);
		slot_barrier(rd, i);
	}
	rd->rx_next = 0;
}

/* Give the oldest descriptor back as the new end of the list. The old end
 * must keep its mark until this one has it. */
static void
rx_recycle(rdata_t *rd)
{
	int i = rd->rx_next, before = (i + NRX - 1) % NRX;
	vbyte_t *d = slot_va(rd, i);

	put16(d + RFD_COMMAND, RFD_EL);
	put16(d + RFD_COUNT, 0);
	put16(d + RFD_STATUS, 0);
	slot_barrier(rd, i);
	slot_va(rd, before)[RFD_COMMAND + 1] = 0;
	slot_barrier(rd, before);
	rd->rx_next = (udi_ubit8_t)((i + 1) % NRX);
}

static udi_ubit32_t
rx_status(rdata_t *rd, int i)
{
	slot_barrier(rd, i);
	return get16(slot_va(rd, i) + RFD_STATUS);
}

static void
rx_copied(udi_cb_t *gcb, udi_buf_t *buf)
{
	rdata_t *rd = gcb->context;
	udi_nic_rx_cb_t *cb = UDI_MCB(gcb, udi_nic_rx_cb_t);
	vbyte_t *f = slot_va(rd, rd->rx_next) + RFD_FRAME;

	cb->rx_buf = buf;
	cb->rx_status = 0;
	cb->rx_valid = 0;
	cb->addr_match = (f[0] & f[1] & f[2] & f[3] & f[4] & f[5]) == 0xFF ?
			 UDI_NIC_RX_BROADCAST :
			 (f[0] & 1) ? UDI_NIC_RX_HASH :
			 (get16(slot_va(rd, rd->rx_next) + RFD_STATUS) & 6) ?
			 UDI_NIC_RX_UNKNOWN : UDI_NIC_RX_EXACT;
	rd->rx_busy = FALSE;
	if (rd->hw == HW_UP)
		rx_recycle(rd);		/* else rx_init() will see to it */
	if (rd->enabled && rd->enable_cb == NULL) {
		rd->rx_packets++;
		udi_nsr_rx_ind(cb);
	} else {			/* disabled meanwhile: keep it */
		cb->chain = rd->rx_head;
		rd->rx_head = cb;
		if (rd->rx_tail == NULL)
			rd->rx_tail = cb;
	}
	rx_kick(rd);
	pump(rd);
}

/* Deliver the next frame, if there is one, a control block for it and an NSR
 * that has been told of the link. */
static void
rx_kick(rdata_t *rd)
{
	udi_nic_rx_cb_t *cb;
	udi_ubit32_t st, len;
	udi_ubit8_t *f;
	int i;

	while (rd->hw == HW_UP && rd->enabled && rd->link_reported &&
	       !rd->rx_busy && (cb = rd->rx_head) != NULL) {
		i = rd->rx_next;
		st = rx_status(rd, i);
		if (!(st & RFD_DONE))
			return;
		slot_barrier(rd, i);		/* the rest after the status */
		len = get16(slot_va(rd, i) + RFD_COUNT) & RFD_COUNT_MASK;
		if (!(st & RFD_OK) || len < 14 || len > MAX_LEN) {
			rd->rx_errors++;
			rx_recycle(rd);
			continue;
		}
		rd->rx_head = cb->chain;
		if (rd->rx_head == NULL)
			rd->rx_tail = NULL;
		cb->chain = NULL;
		rd->rx_busy = TRUE;
		f = (udi_ubit8_t *)rd->page[SLOT_PAGE(i)].va + (i & 1) * SLOT +
		    RFD_FRAME;
		/* may call back before it returns: nothing after this */
		udi_buf_write(rx_copied, UDI_GCB(cb), f, len, cb->rx_buf, 0,
			      cb->rx_buf != NULL ? cb->rx_buf->buf_size : 0,
			      rd->path);
		return;
	}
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
	rx_kick(rd);
	pump(rd);
}

/* Start the receive unit at the first free descriptor. FALSE: there is none,
 * and the next one that comes back tries again. */
static udi_boolean_t
start_ru(rdata_t *rd)
{
	int k, i;

	for (k = 0; k < NRX; k++) {
		i = (rd->rx_next + k) % NRX;
		if (rx_status(rd, i) & RFD_DONE)
			continue;
		rd->want_ru = FALSE;
		command(rd, IO_RU, CMD_RU_START, slot_bus(rd, i), RUS_READY, 1);
		return TRUE;
	}
	return FALSE;
}

/* ---- link -------------------------------------------------------------- */

static void
status_cb_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;
	udi_nic_status_cb_t *s = UDI_MCB(new_cb, udi_nic_status_cb_t);

	rd->status_busy = FALSE;
	if (!rd->enabled || rd->enable_cb != NULL) {
		udi_cb_free(new_cb);	/* enable_done() reports */
		pump(rd);
		return;
	}
	rd->link_reported = rd->link_up;
	s->event = rd->link_up ? UDI_NIC_LINK_UP : UDI_NIC_LINK_DOWN;
	udi_nsr_status_ind(s);
	link_report(rd);
	rx_kick(rd);
	pump(rd);
}

static void
link_report(rdata_t *rd)
{
	if (!rd->enabled || rd->enable_cb != NULL || rd->status_busy ||
	    rd->link_reported == rd->link_up)
		return;
	rd->status_busy = TRUE;
	udi_cb_alloc(status_cb_got, rd->alloc_gcb, CB_NIC_STATUS, rd->ctrl_channel);
}

static void
link_set(rdata_t *rd, udi_boolean_t up)
{
	if (up == rd->link_up)
		return;
	rd->link_up = up;
	if (up)
		udi_debug_printf("udi_i8255x: link up, %d Mb/s %s duplex\n",
				 (int)rd->mbps, rd->full_duplex ? "full" : "half");
	else
		udi_debug_printf("udi_i8255x: link down\n");
	if (!up && rd->cu != CU_TX)
		tx_drop(rd);		/* else they go when the list ends */
	link_report(rd);
}

/* The status register twice, as it latches a loss of link. The others only
 * when the link has come up. */
static const udi_ubit8_t link_regs[5] = {
	MII_BMSR, MII_BMSR, MII_BMCR, MII_ANAR, MII_LPAR
};

static void
link_next(rdata_t *rd, udi_ubit32_t v)
{
	udi_ubit32_t both;
	udi_boolean_t up = TRUE;

	switch (rd->link_step++) {
	case 0:
		return;
	case 1:
		if (v == 0xFFFF || !(v & BMSR_LINK)) {
			up = FALSE;
			break;
		}
		if (rd->link_up)
			break;
		return;
	case 2:
		rd->bmcr = (udi_ubit16_t)v;
		return;
	case 3:
		rd->anar = (udi_ubit16_t)v;
		return;
	default:
		both = v & rd->anar;
		if (!(rd->bmcr & BMCR_ANEG)) {
			rd->mbps = rd->bmcr & BMCR_100 ? 100 : 10;
			rd->full_duplex = (rd->bmcr & BMCR_FULL) != 0;
		} else {
			rd->mbps = both & (AN_100FULL | AN_100HALF) ? 100 : 10;
			rd->full_duplex = (both & AN_100FULL) ||
				(rd->mbps == 10 && (both & AN_10FULL));
		}
		break;
	}
	rd->want_link = FALSE;
	rd->link_step = 0;
	link_set(rd, up);		/* may get as far as pump() */
}

/* ---- counters ---------------------------------------------------------- */

#define STAT(n)		((vbyte_t *)rd->page[0].va + AT_STATS + 4 * (n))

/* Add what the last dump brought and ask for the next one. */
static void
start_stats(rdata_t *rd)
{
	int i;

	rd->want_stats = FALSE;
	udi_dma_mem_barrier(rd->page[0].dmah);
	if (get32(STAT(ST_MARK)) == ST_MARK_DONE) {
		udi_dma_mem_barrier(rd->page[0].dmah);	/* the rest after the mark */
		rd->tx_errors += get32(STAT(ST_TX_MAXCOL)) + get32(STAT(ST_TX_LATECOL));
		rd->underruns += get32(STAT(ST_TX_UNDERRUN));
		rd->collisions += get32(STAT(ST_COLLISIONS));
		rd->rx_errors += get32(STAT(ST_RX_CRC)) + get32(STAT(ST_RX_ALIGN)) +
				 get32(STAT(ST_RX_SHORT));
		rd->rx_discards += get32(STAT(ST_RX_NOBUF));
		rd->overruns += get32(STAT(ST_RX_OVERRUN));
	}
	for (i = 0; i < ST_WORDS; i++)
		put32(STAT(i), 0);
	udi_dma_mem_barrier(rd->page[0].dmah);
	command(rd, IO_STATS, CMD_STATS, 0, 0, 100);
}

/* ---- the engine -------------------------------------------------------- */

static void
want_reset(rdata_t *rd, const char *why)
{
	udi_debug_printf("udi_i8255x: %s, resetting\n", why);
	rd->fault = TRUE;
	rd->n_resets++;
}

static void
chip_fault(rdata_t *rd, const char *why)
{
	if (rd->fault)
		return;
	rd->faults++;
	want_reset(rd, why);
}

/* The chip is quiet and nobody wants it: finish an unbind that waits. */
static void
quiet(rdata_t *rd)
{
	udi_nic_cb_t *cb;
	udi_nic_rx_cb_t *r;
	udi_nic_tx_cb_t *t;

	if (rd->rx_busy || rd->status_busy)
		return;
	if ((cb = rd->unbind_cb) != NULL) {
		rd->unbind_cb = NULL;
		/* Our ends of the channels first, while the NSR can still
		 * answer. The control blocks are then ours to free. */
		udi_channel_close(rd->tx_channel);
		udi_channel_close(rd->rx_channel);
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
		rd->nsr_bound = FALSE;
		udi_nsr_unbind_ack(cb, UDI_OK);
	}
	if (rd->unbind != NULL && !rd->nsr_bound)
		leave(rd);
}

/* Start the most urgent thing that is wanted, if no trans is running. */
static void
pump(rdata_t *rd)
{
	udi_ubit32_t stats;

	if (rd->io != IO_NONE || !rd->ready)
		return;
	if (rd->hw == HW_OFF ? rd->enabled && rd->retry == 0 :
	    rd->fault || !rd->enabled) {
		io(rd, IO_RESET, L_RESET);
		return;
	}
	switch (rd->hw) {
	case HW_OFF:
		if (!rd->enabled)
			quiet(rd);
		return;
	case HW_LOAD:
		switch (rd->load) {
		case 0:
			if (rd->rx_busy)
				return;		/* rx_copied() goes on */
			rx_init(rd);
			command(rd, IO_LOAD, CMD_CU_BASE, 0, 0, 100);
			return;
		case 1:
			command(rd, IO_LOAD, CMD_RU_BASE, 0, 0, 100);
			return;
		case 2:
			stats = rd->page[0].bus + AT_STATS;
			command(rd, IO_LOAD, CMD_STATS_ADDR, stats, 0, 100);
			return;
		default:
			io(rd, IO_UNMASK, L_UNMASK);
			return;
		}
	default:
		break;
	}
	if (rd->cu == CU_IDLE && rd->want_setup)
		start_setup(rd);
	else if (rd->want_ru && !rd->want_setup && rd->cu != CU_SETUP && start_ru(rd))
		return;
	else if (rd->cu == CU_IDLE && rd->tx_wait > 0)
		start_tx(rd);
	else if (rd->want_status) {
		rd->want_status = FALSE;
		io(rd, IO_STATUS, L_STATUS);
	} else if (rd->want_stats)
		start_stats(rd);
	else if (rd->want_link)
		read_phy(rd, IO_LINK, link_regs[rd->link_step]);
}

/* The chip has been reset, or did not even answer to that. */
static void
reset_done(rdata_t *rd)
{
	/* After a second failure in a row it gets a pause as well. */
	udi_boolean_t ok = (rd->mem[M_STATUS] & 0xFF) == 0 &&
			   rd->mem[M_RESULT] == MASK_ALL && rd->faults < 2;
	udi_nic_cb_t *cb = rd->enable_cb;

	rd->hw = HW_OFF;
	rd->cu = CU_IDLE;
	rd->fault = FALSE;
	rd->want_status = rd->want_stats = rd->want_link = FALSE;
	rd->link_step = 0;
	tx_drop(rd);
	if (!rd->enabled)
		return;
	if (ok) {
		rd->hw = HW_LOAD;
		rd->load = 0;
		return;
	}
	rd->faults = 0;
	if (cb != NULL) {
		udi_debug_printf("udi_i8255x: the chip does not start\n");
		rd->enable_cb = NULL;
		rd->enabled = FALSE;
		udi_nsr_enable_ack(cb, UDI_STAT_HW_PROBLEM);
		return;
	}
	rd->retry = RETRY_TICKS;
	link_set(rd, FALSE);
}

/* The receive unit runs for the first time since enable_req(). */
static void
enable_done(rdata_t *rd)
{
	udi_nic_cb_t *cb = rd->enable_cb;
	udi_nic_tx_cb_t *t = rd->tx_free;

	rd->enable_cb = NULL;
	rd->want_link = TRUE;
	udi_nsr_enable_ack(cb, UDI_OK);
	rd->tx_free = NULL;
	tx_return(rd, t);
	link_report(rd);
}

static udi_boolean_t probed(rdata_t *rd, int what, udi_ubit16_t result);

static void
io_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	rdata_t *rd = gcb->context;
	int was = rd->io;

	(void)buf;
	if (st != UDI_OK)
		result = RES_TIMEOUT;
	rd->io = IO_NONE;
	if (!rd->ready) {
		(void)probed(rd, was, result);
		return;
	}
	switch (was) {
	case IO_RESET:
		reset_done(rd);
		break;
	case IO_LOAD:
		if (result == RES_OK)
			rd->load++;
		else
			chip_fault(rd, "a base address was not accepted");
		break;
	case IO_UNMASK:
		rd->hw = HW_UP;
		rd->want_setup = rd->want_ru = TRUE;
		put32(STAT(ST_MARK), 0);
		break;
	case IO_CU:
		if (result != RES_OK)
			chip_fault(rd, "the command unit did not start");
		else
			cu_check(rd);
		break;
	case IO_RU:			/* RES_BUSY: it was running all along */
		if (result == RES_TIMEOUT)
			chip_fault(rd, "the receive unit did not start");
		else if (rd->enable_cb != NULL && !rd->fault)
			enable_done(rd);
		break;
	case IO_STATUS:
		if (rd->mem[M_STATUS] == 0xFFFF)
			chip_fault(rd, "the chip does not answer");
		else if ((rd->mem[M_STATUS] & RUS_MASK) != RUS_READY)
			rd->want_ru = TRUE;
		break;
	case IO_STATS:
		if (result != RES_OK)
			chip_fault(rd, "the counters were not accepted");
		break;
	default:				/* IO_LINK */
		if (!rd->enabled || rd->fault)
			break;			/* what it says is out of date */
		if (result == RES_OK)
			link_next(rd, rd->mem[M_RESULT]);
		else			/* some buses read 0 for no device */
			chip_fault(rd, "the chip does not answer");
		break;
	}
	rx_kick(rd);
	pump(rd);
}

static void
tick(void *context, udi_ubit32_t missed)
{
	rdata_t *rd = context;

	(void)missed;
	if (rd->unbind != NULL)
		return;
	if (rd->retry > 0)
		rd->retry--;
	if (rd->hw == HW_UP) {
		cu_check(rd);
		if (rd->cu != CU_IDLE && ++rd->cu_ticks >= CU_TICKS)
			chip_fault(rd, rd->cu == CU_TX ? "transmit timed out" :
				   "setup timed out");
		rd->want_status = rd->want_stats = rd->want_link = TRUE;
		rx_kick(rd);
	}
	pump(rd);
}

/* ---- interrupts -------------------------------------------------------- */

static void
channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

static void
intr_event_ind(udi_intr_event_cb_t *cb, udi_ubit8_t flags)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_ubit16_t events = cb->intr_result;

	(void)flags;
	rd->n_intr++;
	udi_intr_event_rdy(cb);
	if (rd->hw != HW_UP)
		return;
	if (events & EV_RNR)
		rd->want_ru = TRUE;
	cu_check(rd);
	rx_kick(rd);
	pump(rd);
}

/* ---- bind, in the order of the functions ------------------------------- */

static void
bind_fail(rdata_t *rd, const char *why, udi_status_t st)
{
	udi_channel_event_cb_t *cb = rd->bound_cb;

	/* The management agent unbinds next, which releases everything. */
	udi_debug_printf("udi_i8255x: bind failed: %s\n", why);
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
	rd->cfg = rd->regs = rd->intr_regs = UDI_NULL_PIO_HANDLE;
	rd->intr_channel = UDI_NULL_CHANNEL;
	udi_bus_bind_req(UDI_MCB(cb->params.parent_bound.bind_cb, udi_bus_bind_cb_t));
}

static void
regs_mapped(udi_cb_t *gcb, udi_pio_handle_t h)
{
	rdata_t *rd = gcb->context;

	rd->regs = h;
	io(rd, IO_CONFIG_SPACE, 0);
}

static void
cfg_mapped(udi_cb_t *gcb, udi_pio_handle_t h)
{
	rdata_t *rd = gcb->context;

	rd->cfg = h;
	udi_pio_map(regs_mapped, gcb, UDI_PCI_BAR_0, 0, REG_SIZE, reg_list,
		    NELEM(reg_list), UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER, 0, 0);
}

static void
got_mem(udi_cb_t *gcb, void *mem)
{
	rdata_t *rd = gcb->context;

	rd->mem = mem;
	udi_pio_map(cfg_mapped, gcb, UDI_PCI_CONFIG_SPACE, 0, 0x10, cfg_list,
		    NELEM(cfg_list), UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER, 0, 0);
}

static void
got_gcb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;

	new_cb->context = rd;
	if (rd->io_gcb == NULL)
		rd->io_gcb = new_cb;
	else if (rd->tick_gcb == NULL)
		rd->tick_gcb = new_cb;
	else {
		rd->alloc_gcb = new_cb;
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

/* The whole EEPROM has been read. */
static void
eeprom_done(rdata_t *rd)
{
	const udi_ubit8_t *m = rd->fact_mac;

	if (rd->ee_sum != EE_SUM) {
		udi_debug_printf("udi_i8255x: EEPROM checksum %04x\n",
				 (unsigned)rd->ee_sum);
		bind_fail(rd, "bad EEPROM checksum", UDI_STAT_CANNOT_BIND);
		return;
	}
	if ((m[0] & 1) || (m[0] | m[1] | m[2] | m[3] | m[4] | m[5]) == 0) {
		bind_fail(rd, "bad station address", UDI_STAT_CANNOT_BIND);
		return;
	}
	if ((rd->ee_phy & EEPHY_SERIAL) || EEPHY_DEVICE(rd->ee_phy) == EEPHY_82503) {
		bind_fail(rd, "a board without an MII PHY", UDI_STAT_CANNOT_BIND);
		return;
	}
	udi_memcpy(rd->mac, m, 6);
	rd->phy = (udi_ubit8_t)(rd->ee_phy & EEPHY_ADDR);
	rd->phy_tries = 0;
	read_phy(rd, IO_PHY, MII_BMSR);
}

/* The next step after each trans of the probe. */
static udi_boolean_t
probed(rdata_t *rd, int what, udi_ubit16_t result)
{
	udi_ubit32_t v = rd->mem[M_RESULT];

	switch (what) {
	case IO_CONFIG_SPACE:
		rd->is_82557 = v >> 16 == 0x1229 && rd->mem[M_STATUS] < 4;
		udi_debug_printf("udi_i8255x: %04x:%04x revision %d\n",
				 (unsigned)(v & 0xFFFF), (unsigned)(v >> 16),
				 (int)rd->mem[M_STATUS]);
		io(rd, IO_PROBE, L_RESET);
		return TRUE;
	case IO_PROBE:
		if ((rd->mem[M_STATUS] & 0xFF) != 0 || v != MASK_ALL) {
			bind_fail(rd, "the chip does not answer", UDI_STAT_CANNOT_BIND);
			return FALSE;
		}
		io(rd, IO_EE_SIZE, L_EE_SIZE);
		return TRUE;
	case IO_EE_SIZE:
		if (v != 6 && v != 8) {
			bind_fail(rd, "no EEPROM", UDI_STAT_CANNOT_BIND);
			return FALSE;
		}
		rd->ee_bits = (udi_ubit16_t)v;
		rd->ee_at = rd->ee_sum = 0;
		read_word(rd);
		return TRUE;
	case IO_EE_WORD:
		rd->ee_sum = (udi_ubit16_t)(rd->ee_sum + v);
		if (rd->ee_at < EEW_MAC + 3) {
			rd->fact_mac[2 * rd->ee_at] = (udi_ubit8_t)(v & 0xFF);
			rd->fact_mac[2 * rd->ee_at + 1] = (udi_ubit8_t)(v >> 8);
		} else if (rd->ee_at == EEW_PHY)
			rd->ee_phy = (udi_ubit16_t)v;
		if (++rd->ee_at < 1 << rd->ee_bits)
			read_word(rd);
		else
			eeprom_done(rd);
		return TRUE;
	default:				/* IO_PHY */
		if (result == RES_OK && v != 0 && v != 0xFFFF) {
			udi_debug_printf("udi_i8255x: %02x:%02x:%02x:%02x:%02x:%02x, "
					 "PHY %d, %d word EEPROM\n",
					 rd->mac[0], rd->mac[1], rd->mac[2],
					 rd->mac[3], rd->mac[4], rd->mac[5],
					 (int)rd->phy, 1 << rd->ee_bits);
			bind_pages(rd);
			return TRUE;
		}
		if (rd->phy_tries == 32) {
			bind_fail(rd, "no PHY answers", UDI_STAT_CANNOT_BIND);
			return FALSE;
		}
		rd->phy = rd->phy_tries++;	/* then try them all */
		read_phy(rd, IO_PHY, MII_BMSR);
		return TRUE;
	}
}

static void got_page(udi_cb_t *gcb, udi_dma_handle_t h, void *mem, udi_size_t gap,
		     udi_boolean_t single, udi_scgth_t *sg, udi_boolean_t must_swap);
static void intr_mapped(udi_cb_t *gcb, udi_pio_handle_t h);

static void
next_page(rdata_t *rd)
{
	udi_dma_mem_alloc(got_page, rd->bus_gcb, rd->constraints, UDI_DMA_IN |
			  UDI_DMA_OUT | UDI_DMA_LITTLE_ENDIAN, 1, PAGE, 0);
}

static void
got_path(udi_cb_t *gcb, udi_buf_path_t path)
{
	rdata_t *rd = gcb->context;

	rd->path = path;
	rd->have_path = TRUE;
	udi_pio_map(intr_mapped, gcb, UDI_PCI_BAR_0, 0, REG_SIZE, intr_list,
		    NELEM(intr_list), UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER, 0, 0);
}

static void
got_page(udi_cb_t *gcb, udi_dma_handle_t h, void *mem, udi_size_t gap,
	 udi_boolean_t single, udi_scgth_t *sg, udi_boolean_t must_swap)
{
	rdata_t *rd = gcb->context;
	page_t *p = &rd->page[rd->n_pages];

	(void)gap;
	(void)must_swap;			/* every access is a byte */
	if (mem == NULL) {
		bind_fail(rd, "no DMA memory", UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	p->va = mem;
	p->dmah = h;
	rd->n_pages++;
	if (!single || sg->scgth_num_elements != 1 ||
	    !(sg->scgth_format & UDI_SCGTH_32) ||
	    sg->scgth_elements.el32p[0].block_length < PAGE) {
		bind_fail(rd, "DMA memory in pieces", UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	p->bus = sg->scgth_elements.el32p[0].block_busaddr;
	if (rd->n_pages < NPAGES)
		next_page(rd);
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
	next_page(rd);
}

static void
bind_pages(rdata_t *rd)
{
	static const udi_dma_constraints_attr_spec_t attrs[] = {
		{ UDI_DMA_ADDRESSABLE_BITS, 32 },
		{ UDI_DMA_SCGTH_MAX_ELEMENTS, 1 },
		{ UDI_DMA_SCGTH_FORMAT, UDI_SCGTH_32 | UDI_SCGTH_DRIVER_MAPPED }
	};

	udi_dma_constraints_attr_set(got_constraints, rd->bus_gcb, rd->constraints,
				     attrs, NELEM(attrs), 0);
}

static void
got_attach(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;
	udi_intr_attach_cb_t *a = UDI_MCB(new_cb, udi_intr_attach_cb_t);

	new_cb->context = rd;
	a->interrupt_idx = 0;
	a->min_event_pend = 2;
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
	udi_channel_event_cb_t *cb;
	udi_time_t t;

	new_cb->context = rd;
	udi_intr_event_rdy(UDI_MCB(new_cb, udi_intr_event_cb_t));
	if (++rd->n_event_cbs < EVENT_CBS) {
		udi_cb_alloc(got_event_cb, gcb, CB_INTR_EVENT, rd->intr_channel);
		return;
	}
	t.seconds = 0;
	t.nanoseconds = TICK_NS;
	udi_timer_start_repeating(tick, rd->tick_gcb, t);
	rd->ticking = TRUE;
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
		bind_fail(rd, "no interrupt", st);
		return;
	}
	rd->intr_attached = TRUE;
	udi_cb_alloc(got_event_cb, rd->bus_gcb, CB_INTR_EVENT, rd->intr_channel);
}

/* ---- unbind ------------------------------------------------------------ */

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
	leave_bus(rd);
}

/* The chip is quiet and the NSR has left. */
static void
leave(rdata_t *rd)
{
	rd->ready = FALSE;
	if (rd->ticking)
		udi_timer_cancel(rd->tick_gcb);
	rd->ticking = FALSE;
	if (rd->intr_attached)
		udi_cb_alloc(got_detach, rd->alloc_gcb, CB_INTR_DETACH,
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
		udi_dma_free(rd->page[--rd->n_pages].dmah);
	/* The environment closes only bind channels by itself. */
	if (rd->intr_channel != UDI_NULL_CHANNEL)
		udi_channel_close(rd->intr_channel);
	if (rd->have_path)
		udi_buf_path_free(rd->path);
	udi_pio_unmap(rd->cfg);
	udi_pio_unmap(rd->regs);
	udi_pio_unmap(rd->intr_regs);
	if (rd->mem != NULL)
		udi_mem_free(rd->mem);
	if (rd->have_constraints)
		udi_dma_constraints_free(rd->constraints);
	if (rd->io_gcb != NULL)
		udi_cb_free(rd->io_gcb);
	if (rd->tick_gcb != NULL)
		udi_cb_free(rd->tick_gcb);
	if (rd->alloc_gcb != NULL)
		udi_cb_free(rd->alloc_gcb);
	udi_cb_free(UDI_GCB(cb));
	rd->bus_gcb = NULL;
	rd->unbind = NULL;
	udi_debug_printf("udi_i8255x: unbound, %u frames out, %u in, %u interrupts, "
			 "%u resets\n", (unsigned)rd->tx_packets,
			 (unsigned)rd->rx_packets, (unsigned)rd->n_intr,
			 (unsigned)rd->n_resets);
	udi_devmgmt_ack(mgmt, 0, UDI_OK);
}

/* ---- udi_nic control --------------------------------------------------- */

static void
got_tx_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;
	udi_nic_tx_cb_t *t = UDI_MCB(new_cb, udi_nic_tx_cb_t);
	udi_nic_bind_cb_t *cb;

	t->chain = rd->tx_free;
	rd->tx_free = t;
	if (++rd->n_tx_cbs < NTX) {
		udi_cb_alloc(got_tx_cb, gcb, CB_NIC_TX, rd->tx_channel);
		return;
	}
	cb = UDI_MCB(gcb, udi_nic_bind_cb_t);
	cb->media_type = UDI_NIC_FASTETHER;
	cb->min_pdu_size = 0;
	cb->max_pdu_size = 0;
	cb->rx_hw_threshold = RX_CBS;
	cb->capabilities = 0;		/* no checksum offload */
	cb->max_perfect_multicast = 0;
	cb->max_total_multicast = MAX_MULTI;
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
	udi_cb_alloc(got_tx_cb, gcb, CB_NIC_TX, rd->tx_channel);
}

static void
got_tx_channel(udi_cb_t *gcb, udi_channel_t channel)
{
	rdata_t *rd = gcb->context;

	rd->tx_channel = channel;
	udi_channel_spawn(got_rx_channel, gcb, gcb->channel, rd->rx_chan_index,
			  OPS_RX, rd);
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
	rd->ctrl_channel = UDI_GCB(cb)->channel;
	rd->rx_chan_index = rx_index;
	udi_channel_spawn(got_tx_channel, UDI_GCB(cb), rd->ctrl_channel, tx_index,
			  OPS_TX, rd);
}

/* No more traffic. pump() resets the chip, which returns the frames. */
static void
stop(rdata_t *rd)
{
	udi_nic_cb_t *cb = rd->enable_cb;

	rd->enabled = FALSE;
	rd->fault = rd->hw != HW_OFF;	/* even if it is enabled again at once */
	rd->link_up = rd->link_reported = FALSE;
	rd->retry = 0;
	if (cb != NULL) {
		rd->enable_cb = NULL;
		udi_nsr_enable_ack(cb, UDI_STAT_ABORTED);
	}
}

static void
nic_unbind_req(udi_nic_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	stop(rd);
	rd->unbind_cb = cb;
	pump(rd);
}

static void
nic_enable_req(udi_nic_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	if (!rd->ready || rd->enabled || rd->unbind_cb != NULL) {
		udi_nsr_enable_ack(cb, UDI_STAT_INVALID_STATE);
		return;
	}
	rd->enabled = TRUE;
	rd->enable_cb = cb;
	pump(rd);
}

static void
nic_disable_req(udi_nic_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	udi_cb_free(UDI_GCB(cb));	/* there is no acknowledgement */
	stop(rd);
	pump(rd);
}

/* The buffer holds a list of addresses. Those from number `indicator' on are
 * the complete set to receive, for ADD_MULTI and DEL_MULTI alike. */
static udi_status_t
set_multicast(rdata_t *rd, udi_nic_ctrl_cb_t *cb)
{
	udi_size_t n = cb->data_buf != NULL ? cb->data_buf->buf_size / 6 : 0;
	udi_size_t i;

	if (cb->indicator > n)
		return UDI_STAT_NOT_UNDERSTOOD;
	rd->n_multi = 0;
	rd->too_many = n - cb->indicator > MAX_MULTI;
	for (i = cb->indicator; i < n && !rd->too_many; i++) {
		udi_buf_read(cb->data_buf, i * 6, 6, rd->multi[rd->n_multi]);
		if (rd->multi[rd->n_multi][0] & 1)
			rd->n_multi++;
	}
	return UDI_OK;
}

static udi_status_t
set_mac(rdata_t *rd, udi_nic_ctrl_cb_t *cb)
{
	udi_ubit8_t m[6];

	if (cb->data_buf == NULL || cb->data_buf->buf_size < 6)
		return UDI_STAT_NOT_UNDERSTOOD;
	udi_buf_read(cb->data_buf, 0, 6, m);
	if ((m[0] & 1) || (m[0] | m[1] | m[2] | m[3] | m[4] | m[5]) == 0)
		return UDI_STAT_NOT_UNDERSTOOD;
	udi_memcpy(rd->mac, m, 6);
	return UDI_OK;
}

static void
mac_written(udi_cb_t *gcb, udi_buf_t *buf)
{
	udi_nic_ctrl_cb_t *cb = UDI_MCB(gcb, udi_nic_ctrl_cb_t);

	cb->data_buf = buf;
	cb->indicator = 6;
	udi_nsr_ctrl_ack(cb, UDI_OK);
}

/* Filter changes are acknowledged at once. The chip has them as soon as its
 * command unit has finished what it is doing, or with the next start. */
static void
nic_ctrl_req(udi_nic_ctrl_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_status_t st = UDI_OK;

	switch (cb->command) {
	case UDI_NIC_PROMISC_ON:	rd->promisc = TRUE; break;
	case UDI_NIC_PROMISC_OFF:	rd->promisc = FALSE; break;
	case UDI_NIC_ALLMULTI_ON:	rd->allmulti = TRUE; break;
	case UDI_NIC_ALLMULTI_OFF:	rd->allmulti = FALSE; break;
	case UDI_NIC_ADD_MULTI:
	case UDI_NIC_DEL_MULTI:
		st = set_multicast(rd, cb);
		break;
	case UDI_NIC_SET_CURR_MAC:
		st = set_mac(rd, cb);
		break;
	case UDI_NIC_GET_CURR_MAC:
	case UDI_NIC_GET_FACT_MAC:
		udi_buf_write(mac_written, UDI_GCB(cb),
			      cb->command == UDI_NIC_GET_CURR_MAC ? rd->mac :
			      rd->fact_mac, 6, cb->data_buf, 0,
			      cb->data_buf != NULL ? cb->data_buf->buf_size : 0,
			      rd->path);
		return;
	case UDI_NIC_HW_RESET:
		if (rd->hw != HW_OFF && !rd->fault)
			want_reset(rd, "reset requested");
		break;
	default:
		st = UDI_STAT_NOT_SUPPORTED;
		break;
	}
	if (st == UDI_OK)
		rd->want_setup = TRUE;
	udi_nsr_ctrl_ack(cb, st);
	pump(rd);
}

static void
nic_info_req(udi_nic_info_cb_t *cb, udi_boolean_t reset_statistics)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	cb->interface_is_active = rd->enabled;
	cb->link_is_active = rd->link_up;
	cb->is_full_duplex = rd->full_duplex;
	cb->link_mbps = rd->link_up ? rd->mbps : 0;
	cb->link_bps = 0;
	cb->tx_packets = rd->tx_packets;
	cb->rx_packets = rd->rx_packets;
	cb->tx_errors = rd->tx_errors;
	cb->rx_errors = rd->rx_errors;
	cb->tx_discards = rd->tx_discards;
	cb->rx_discards = rd->rx_discards;
	cb->tx_underrun = rd->underruns;
	cb->rx_overrun = rd->overruns;
	cb->collisions = rd->collisions;
	if (reset_statistics) {
		rd->tx_packets = rd->rx_packets = rd->tx_errors = rd->rx_errors = 0;
		rd->tx_discards = rd->rx_discards = rd->underruns = 0;
		rd->overruns = rd->collisions = 0;
	}
	udi_nsr_info_ack(cb);
}

/* ---- management -------------------------------------------------------- */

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
		set_string(&a[1], "if_media", "eth");
		for (i = 0; i < 6; i++) {
			id[2 * i] = hex[rd->mac[i] >> 4];
			id[2 * i + 1] = hex[rd->mac[i] & 15];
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
	rd->unbind = cb;
	if (!rd->ready)			/* the bind had failed */
		leave(rd);
	else
		pump(rd);		/* the NSR leaves first */
}

static void
final_cleanup_req(udi_mgmt_cb_t *cb)
{
	udi_final_cleanup_ack(cb);
}

/* ---- init tables ------------------------------------------------------- */

static udi_mgmt_ops_t mgmt_ops = {
	usage_ind, enumerate_req, devmgmt_req, final_cleanup_req
};
static udi_bus_device_ops_t bus_ops = {
	bus_channel_event_ind, bus_bind_ack, bus_unbind_ack, intr_attach_ack,
	intr_detach_ack
};
static udi_intr_handler_ops_t intr_ops = { channel_event_ind, intr_event_ind };
static udi_nd_ctrl_ops_t ctrl_ops = {
	channel_event_ind, nic_bind_req, nic_unbind_req, nic_enable_req,
	nic_disable_req, nic_ctrl_req, nic_info_req
};
static udi_nd_tx_ops_t tx_ops = { channel_event_ind, tx_req, tx_req };
static udi_nd_rx_ops_t rx_ops = { channel_event_ind, rx_rdy };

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
