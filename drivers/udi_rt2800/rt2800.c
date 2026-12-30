/*	$OpenBSD: rt2860.c,v 1.104 2024/09/20 02:00:46 jsg Exp $	*/

/*-
 * Copyright (c) 2007-2010 Damien Bergamini <damien.bergamini@free.fr>
 * Copyright (c) 2026 the UDI-X port authors.
 *
 * Permission to use, copy, modify, and distribute this software for any
 * purpose with or without fee is hereby granted, provided that the above
 * copyright notice and this permission notice appear in all copies.
 *
 * THE SOFTWARE IS PROVIDED "AS IS" AND THE AUTHOR DISCLAIMS ALL WARRANTIES
 * WITH REGARD TO THIS SOFTWARE INCLUDING ALL IMPLIED WARRANTIES OF
 * MERCHANTABILITY AND FITNESS. IN NO EVENT SHALL THE AUTHOR BE LIABLE FOR
 * ANY SPECIAL, DIRECT, INDIRECT, OR CONSEQUENTIAL DAMAGES OR ANY DAMAGES
 * WHATSOEVER RESULTING FROM LOSS OF USE, DATA OR PROFITS, WHETHER IN AN
 * ACTION OF CONTRACT, NEGLIGENCE OR OTHER TORTIOUS ACTION, ARISING OUT OF
 * OR IN CONNECTION WITH THE USE OR PERFORMANCE OF THIS SOFTWARE.
 */

/*
 * drivers/udi_rt2800/rt2800.c -- UDI driver for the Ralink RT2860 family
 * of PCI 802.11 a/b/g chips (RT2860, RT2890, RT2760, RT2790: the EeePC
 * 901's 1814:0781), a udi_bridge child and a udi_x_wlan provider
 * (meta/wlan/udi_x_wlan.h: raw 802.11 frames; no 802.11 state here).
 *
 * Ported from OpenBSD sys/dev/ic/rt2860.c 1.104 (ISC, Damien Bergamini;
 * see PROVENANCE.md for what was taken, what was changed and why).
 * Function comments name the OpenBSD function a part comes from.  Only
 * the RT2860-class MAC with the RT2820/RT2850/RT2720/RT2750 RF (the
 * serial 24-bit RF interface) is ported; RT3071 and later (eFUSE, RF CSR
 * registers, RT3090/RT5390 RF init) are refused at bind.  Like the
 * source: legacy rates only (no 802.11n), one BSS.
 *
 * Structure (as drivers/udi_atl1e, whose register-script engine this
 * reuses): register access goes through one generic PIO trans list, a
 * small "register script" interpreter (vm_list), extended here with a
 * block write (dwords from the script's data area, for keys, the WCID
 * table and the beacon), a fill (to clear the on-chip tables) and a
 * microsecond delay.  Every OpenBSD DELAY() of a millisecond or more is
 * a WAIT (a UDI timer); every busy-wait loop is a POLL.  The serial
 * EEPROM and the 8 KiB MCU firmware have trans lists of their own
 * (ee_list, fw_list).
 *
 * Engines (one gcb and one script memory each): CTRL (probe, radio
 * on/off, client control ops, one at a time), SVC (read the RX and TX
 * DMA indices and the TX status FIFO), KICK (write TX CPU indices and the
 * RX CPU index).  An interrupt event, the 50 ms tick and every client
 * TX request schedule SVC/KICK; neither ever waits.
 *
 * DMA (4 KiB page grants): grant 0 holds the six TX rings (32
 * descriptors each) and the RX ring (32); grants 1-8 hold 16 TX slots of
 * 2 KiB (TXWI + the whole frame, copied: one descriptor per frame);
 * grants 9-24 hold the 32 RX buffers of 2 KiB.  Frames are copied in
 * both directions, as in drivers/udi_atl1e.
 *
 * TX status: the TXWI packet ID (1..15, 0 = no report) names the frame;
 * the TX status FIFO entry with that PID gives ACKed/failed and the rate
 * of the last try.  A frame is acked to the client once its descriptor
 * is done and (if it asked for an ACK) its report came, or after 250 ms
 * without one (UDI_X_WLAN_TXS_UNKNOWN).
 */

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_PCI_VERSION		0x101
#define UDI_X_WLAN_VERSION	0x091
#include <udi.h>
#include <udi_physio.h>
#include <udi_pci.h>
#include <udi_x_wlan.h>

#include "rt2860reg.h"

/* ---- indices (udiprops.txt) ----------------------------------------- */

#define RT_META_BUS	1
#define RT_META_WLAN	2

#define RT_OPS_DEV	1
#define RT_OPS_WLAN	2
#define RT_OPS_IRQ	3

#define RT_CB_BUS_BIND		1
#define RT_CB_INTR		2
#define RT_CB_INTR_EVENT	3
#define RT_CB_GCB		4
#define RT_CB_RX		5
#define RT_CB_EVENT		6
#define RT_CB_FW		7
#define RT_CB_INTR_DETACH	8

/* ---- sizes ------------------------------------------------------------ */

#define RT_NTXQ		6	/* 4 EDCA + HCCA + management */
#define RT_MGTQ		5
#define RT_TX_RING	32
#define RT_RX_RING	32
#define RT_GRANT	4096
#define RT_SLOT		2048	/* TX slot and RX buffer */
#define RT_NSLOT	16
#define RT_NGRANT	(1 + RT_NSLOT / 2 + RT_RX_RING / 2)
#define RT_G_TXSLOT	1
#define RT_G_RXBUF	(1 + RT_NSLOT / 2)
#define RT_RXRING_OFF	(RT_NTXQ * RT_TX_RING * RT2860_TXD_SIZE)
#define RT_MAX_FRAME	(RT_SLOT - RT2860_TXWI_SIZE)	/* 2032 */
#define RT_RX_MAXLEN	(RT_SLOT - RT2860_RXWI_SIZE - 2)
#define RT_FW_MAX	8192	/* the firmware window, 0x2000-0x3fff */
#define RT_FW_NAME	"rt2860.bin"
#define RT_NRXCB	16	/* receive window towards the client */
#define RT_NPEND	64	/* tx CBs waiting for a slot */
#define RT_NCTRLQ	8	/* ctrl CBs waiting */
#define RT_NSTAT	8	/* TX status FIFO reads per service */
#define RT_EE_WORDS	128
#define RT_TICK_MS	50
#define RT_TXS_TICKS	5	/* report wait: 5 ticks, 250 ms */
#define RT_NUM_INTR_EVENT_CBS	4
#define RT_BCN_MAX	(512 - RT2860_TXWI_SIZE)
#define RT_NWCID	255	/* slots 1..254; 0 group, 255 none */

/* ---- the register-script interpreter ---------------------------------- */

#define OP_END		0
#define OP_W32		1
#define OP_W16		2
#define OP_W8		3
#define OP_R32		4
#define OP_POLL		5
#define OP_RMW		6
#define OP_WAIT		7
#define OP_R16		8
#define OP_WBLK		9	/* [off..] = data[a..], b dwords */
#define OP_FILL		10	/* [off..] = a, b dwords */
#define OP_UDELAY	11	/* 1 microsecond */

#define VM_HDR		16	/* header: pc, (unused), poll loops, unused */
#define VM_MAXENT	240
#define VM_DATA		(VM_HDR + 16 * VM_MAXENT)
#define VM_DATASIZE	1024
#define VM_MEMSIZE	(VM_DATA + VM_DATASIZE)
#define VM_POLL_LOOPS	200	/* register reads per poll round */

#define VM_DONE		0
#define VM_WAITING	1
#define VM_POLL_OUT	2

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
#define R7	UDI_PIO_R7
#define MINUS(n)	((udi_ubit16_t)(0x10000L - (n)))
#define MOV(rd, rs)	{ UDI_PIO_STORE + UDI_PIO_DIRECT + (rd), B4, (rs) }
#define LDM(ra, rd)	{ UDI_PIO_LOAD + UDI_PIO_MEM + (ra), B4, (rd) }
#define STM(ra, rs)	{ UDI_PIO_STORE + UDI_PIO_MEM + (ra), B4, (rs) }
#define IMM(r, v)	{ UDI_PIO_LOAD_IMM + (r), B2, (v) }
#define ADDI(r, v)	{ UDI_PIO_ADD_IMM + (r), B4, (v) }
#define LABEL(n)	{ UDI_PIO_LABEL, 0, (n) }
#define BR(n)		{ UDI_PIO_BRANCH, 0, (n) }
#define SKIPNZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_NZ }
#define SKIPZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_Z }
#define ENDI(v)		{ UDI_PIO_END_IMM, B2, (v) }
#define UDELAY1		{ UDI_PIO_DELAY, 0, 1 }

/*
 * Labels 1..7 are start labels; internal branch targets use 8 and up.
 * R7 = pc (byte offset of the next entry in mem), R6 = mem address,
 * R0 op, R1 register offset, R2 a, R3 b, R4 data, R5 poll counter.
 */
static udi_pio_trans_t vm_list[] = {
	IMM(R6, 0),
	LDM(R6, R7),				/* pc = hdr[0] */
	LABEL(8),				/* fetch */
	MOV(R6, R7),
	LDM(R6, R0),
	ADDI(R6, 4), LDM(R6, R1),
	ADDI(R6, 4), LDM(R6, R2),
	ADDI(R6, 4), LDM(R6, R3),
	ADDI(R7, 16),
	ADDI(R6, MINUS(4)),			/* R6 = &entry.a */
	SKIPNZ(R0), BR(20),
	ADDI(R0, MINUS(1)), SKIPNZ(R0), BR(21),
	ADDI(R0, MINUS(1)), SKIPNZ(R0), BR(22),
	ADDI(R0, MINUS(1)), SKIPNZ(R0), BR(23),
	ADDI(R0, MINUS(1)), SKIPNZ(R0), BR(24),
	ADDI(R0, MINUS(1)), SKIPNZ(R0), BR(25),
	ADDI(R0, MINUS(1)), SKIPNZ(R0), BR(26),
	ADDI(R0, MINUS(1)), SKIPNZ(R0), BR(27),
	ADDI(R0, MINUS(1)), SKIPNZ(R0), BR(29),
	ADDI(R0, MINUS(1)), SKIPNZ(R0), BR(30),
	ADDI(R0, MINUS(1)), SKIPNZ(R0), BR(31),
	ADDI(R0, MINUS(1)), SKIPNZ(R0), BR(32),
	ENDI(3),				/* bad op */
	LABEL(21),				/* W32 */
	{ UDI_PIO_OUT_IND + R2, B4, R1 }, BR(8),
	LABEL(22),				/* W16 */
	{ UDI_PIO_OUT_IND + R2, B2, R1 }, BR(8),
	LABEL(23),				/* W8 */
	{ UDI_PIO_OUT_IND + R2, B1, R1 }, BR(8),
	LABEL(24),				/* R32: entry.a = [off] */
	{ UDI_PIO_IN_IND + R2, B4, R1 }, STM(R6, R2), BR(8),
	LABEL(29),				/* R16: entry.a = [off] */
	IMM(R2, 0), { UDI_PIO_IN_IND + R2, B2, R1 }, STM(R6, R2), BR(8),
	LABEL(25),				/* POLL: ([off] & a) == b */
	IMM(R6, 8), LDM(R6, R5),
	LABEL(28),
	{ UDI_PIO_IN_IND + R4, B4, R1 },
	{ UDI_PIO_AND + R4, B4, R2 },
	{ UDI_PIO_SUB + R4, B4, R3 },
	SKIPNZ(R4), BR(8),
	ADDI(R5, MINUS(1)), SKIPZ(R5), BR(28),
	IMM(R6, 0), STM(R6, R7), ENDI(VM_POLL_OUT),
	LABEL(26),				/* RMW: [off] = [off] & a | b */
	{ UDI_PIO_IN_IND + R4, B4, R1 },
	{ UDI_PIO_AND + R4, B4, R2 },
	{ UDI_PIO_OR + R4, B4, R3 },
	{ UDI_PIO_OUT_IND + R4, B4, R1 }, BR(8),
	LABEL(27),				/* WAIT: hand back to region */
	IMM(R6, 0), STM(R6, R7), ENDI(VM_WAITING),
	LABEL(30),				/* WBLK: from mem[a], b dwords */
	{ UDI_PIO_REP_OUT_IND, B4,
	  UDI_PIO_REP_ARGS(UDI_PIO_MEM, R2, 1, R1, 1, R3) }, BR(8),
	LABEL(31),				/* FILL: value a, b dwords */
	{ UDI_PIO_REP_OUT_IND, B4,
	  UDI_PIO_REP_ARGS(UDI_PIO_DIRECT, R2, 0, R1, 1, R3) }, BR(8),
	LABEL(32),				/* UDELAY */
	UDELAY1, BR(8),
	LABEL(20),				/* END */
	ENDI(VM_DONE)
};

/*
 * rt2860_eeprom_read_2: one 16-bit word of the 93C46/66/86 serial EEPROM
 * through PCI_EECTRL (Microwire READ).  mem[0] = word address, mem[4] =
 * 1 << (address bits - 1).  Result: the word.  Each write is followed by
 * the 1 us hold of RT2860_EEPROM_CTL.
 */
#define EE(v)	IMM(R0, (v)), \
		{ UDI_PIO_OUT + UDI_PIO_DIRECT + R0, B4, RT2860_PCI_EECTRL }, \
		UDELAY1
#define EE_S	RT2860_S
#define EE_C	RT2860_C
#define EE_D	RT2860_D

static udi_pio_trans_t ee_list[] = {
	IMM(R6, 0), LDM(R6, R1),		/* address */
	IMM(R6, 4), LDM(R6, R2),		/* top address bit */
	EE(0),					/* clock C once */
	EE(EE_S), EE(EE_S | EE_C), EE(EE_S),
	EE(EE_S | EE_D), EE(EE_S | EE_D | EE_C),	/* start bit 1 */
	EE(EE_S | EE_D), EE(EE_S | EE_D | EE_C),	/* READ: 10 */
	EE(EE_S), EE(EE_S | EE_C),
	LABEL(10),				/* address, MSB first */
	MOV(R3, R1), { UDI_PIO_AND + R3, B4, R2 },
	IMM(R0, EE_S), SKIPZ(R3), IMM(R0, EE_S | EE_D),
	{ UDI_PIO_OUT + UDI_PIO_DIRECT + R0, B4, RT2860_PCI_EECTRL },
	UDELAY1,
	{ UDI_PIO_OR_IMM + R0, B4, EE_C },
	{ UDI_PIO_OUT + UDI_PIO_DIRECT + R0, B4, RT2860_PCI_EECTRL },
	UDELAY1,
	{ UDI_PIO_SHIFT_RIGHT + R2, B4, 1 },
	SKIPZ(R2), BR(10),
	EE(EE_S),
	IMM(R4, 0), IMM(R5, 16),
	LABEL(11),				/* data Q15..Q0 */
	EE(EE_S | EE_C),
	{ UDI_PIO_IN + UDI_PIO_DIRECT + R3, B4, RT2860_PCI_EECTRL },
	{ UDI_PIO_AND_IMM + R3, B4, RT2860_Q },
	{ UDI_PIO_SHIFT_RIGHT + R3, B4, RT2860_SHIFT_Q },
	{ UDI_PIO_SHIFT_LEFT + R4, B4, 1 },
	{ UDI_PIO_OR + R4, B4, R3 },
	EE(EE_S),
	ADDI(R5, MINUS(1)), SKIPZ(R5), BR(11),
	EE(0),
	EE(EE_S), EE(0), EE(EE_C),		/* clear S, clock C */
	{ UDI_PIO_END, B2, R4 }
};

/*
 * rt2860_load_microcode, the image write: mem[0] = dwords, the image
 * from mem[16] on (host-order dwords holding the file's bytes little-
 * endian first, so a little-endian handle writes the bytes in order).
 */
static udi_pio_trans_t fw_list[] = {
	IMM(R6, 0), LDM(R6, R2),
	IMM(R0, 16), IMM(R1, RT2860_FW_BASE),
	{ UDI_PIO_REP_OUT_IND, B4,
	  UDI_PIO_REP_ARGS(UDI_PIO_MEM, R0, 1, R1, 1, R2) },
	ENDI(0)
};

/*
 * rt2860_intr, the part that must run at interrupt level: read
 * INT_STATUS, acknowledge what is set (write 1 to clear), hand the low
 * 16 bits to the region.  0 or all ones: not ours.
 */
static udi_pio_trans_t isr_list[] = {
	/* 0: arming; touches nothing, raises no event */
	IMM(R0, UDI_INTR_NO_EVENT), IMM(R1, 0),
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 },
	ENDI(0),
	LABEL(1), LABEL(2), LABEL(3),		/* normal, flow-ctl, overrun */
	{ UDI_PIO_IN + UDI_PIO_DIRECT + R0, B4, RT2860_INT_STATUS },
	SKIPNZ(R0), BR(9),
	MOV(R1, R0), { UDI_PIO_ADD_IMM + R1, B4, 1 },
	SKIPNZ(R1), BR(9),			/* 0xffffffff: gone */
	{ UDI_PIO_OUT + UDI_PIO_DIRECT + R0, B4, RT2860_INT_STATUS },
	MOV(R2, R0), { UDI_PIO_SHIFT_RIGHT + R2, B4, 16 },
	{ UDI_PIO_AND_IMM + R2, B4, 3 },
	{ UDI_PIO_OR + R2, B4, R0 },		/* bits 16-17 fold onto 0-1 */
	{ UDI_PIO_END, B2, R2 },
	LABEL(9),
	IMM(R0, UDI_INTR_UNCLAIMED), IMM(R1, 0),
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 },
	ENDI(0)
};

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))

/* ---- OpenBSD tables (rt2860reg.h) ------------------------------------- */

static const struct {
	udi_ubit32_t	reg;
	udi_ubit32_t	val;
} rt2860_def_mac[] = {
	RT2860_DEF_MAC
};

static const struct {
	udi_ubit8_t	reg;
	udi_ubit8_t	val;
} rt2860_def_bbp[] = {
	RT2860_DEF_BBP
};

static const struct rfprog {
	udi_ubit8_t	chan;
	udi_ubit32_t	r1, r2, r3, r4;
} rt2860_rf2850[] = {
	RT2860_RF2850
};

/* legacy rate codes in UDI_X_WLAN rate-mask bit order; the MAC's
 * LEGACY_BASIC_RATE register uses the same order */
#define RT_RATE_HT	0x80	/* internal rate code: HT MCS in bits 6:0 */
static const udi_ubit8_t rt_legacy[UDI_X_WLAN_N_LEGACY] = {
	2, 4, 11, 22, 12, 18, 24, 36, 48, 72, 96, 108
};

/* ---- region data ------------------------------------------------------ */

#define ENG_CTRL	0
#define ENG_SVC		1
#define ENG_KICK	2
#define ENG_TICK	3	/* the repeating timer (no scripts) */
#define ENG_N		4
#define ENG_NSCRIPT	3

struct rt_rdata;
typedef void rt_done_t(struct rt_rdata *rd, udi_status_t st);

typedef struct {
	udi_cb_t	*gcb;
	udi_ubit32_t	*mem;		/* script, movable */
	udi_ubit16_t	n;		/* entries built */
	udi_ubit16_t	dn;		/* data bytes used */
	udi_boolean_t	busy;
	udi_pio_handle_t pio;
	udi_ubit32_t	poll_ms;	/* budget left for timed-out polls */
	rt_done_t	*done;
} rt_eng_t;

typedef struct {
	void		*va;
	udi_ubit32_t	bus;
	udi_dma_handle_t dmah;
} rt_grant_t;

/* CTRL operations */
#define C_NONE		0
#define C_PROBE		1
#define C_RADIO_ON	2
#define C_RADIO_OFF	3
#define C_CLIENT	4	/* the ctrl CB at the queue's head */
#define C_SHUTDOWN	5	/* devmgmt UNBIND */

typedef struct {
	udi_x_wlan_tx_cb_t *cb;		/* NULL: free */
	udi_ubit8_t	q;		/* ring */
	udi_ubit8_t	desc;		/* descriptor index */
	udi_ubit8_t	pid;		/* 0: no report */
	udi_ubit8_t	dma_done;
	udi_ubit8_t	txs_known;
	udi_ubit8_t	age;		/* ticks since DMA done */
	udi_ubit8_t	rate;		/* the rate asked for */
} rt_slot_t;

typedef struct {
	udi_ubit8_t	cur, next, queued;
	udi_ubit8_t	slot[RT_TX_RING];	/* slot per descriptor (0xff) */
} rt_ring_t;

typedef struct rt_rdata {
	udi_cb_t	*bind_gcb;	/* parent bind flow (bus bind cb) */
	udi_cb_t	*active_cb;	/* the parent channel event */
	udi_pio_handle_t vm;		/* BAR0, register scripts */
	udi_pio_handle_t isr;		/* BAR0, interrupt preprocessing */
	udi_pio_handle_t ee;		/* BAR0, serial EEPROM */
	udi_pio_handle_t fw;		/* BAR0, firmware image */
	udi_pio_handle_t cfg;		/* PCI configuration space */
	udi_dma_constraints_t constraints;
	udi_buf_path_t	buf_path;
	udi_channel_t	intr_channel;
	udi_index_t	n_intr_event_cb;
	udi_boolean_t	intr_attached;
	udi_index_t	init_i;
	rt_eng_t	eng[ENG_N];
	rt_grant_t	g[RT_NGRANT];
	udi_ubit8_t	*fw_mem;	/* 16-byte header + image */
	udi_ubit32_t	fw_len;

	/* chip (rt2860_softc) */
	udi_ubit16_t	mac_ver, mac_rev, rf_rev;
	udi_ubit32_t	eectrl;
	udi_ubit8_t	ee_mask;
	udi_ubit16_t	eeprom[RT_EE_WORDS];
	udi_ubit8_t	myaddr[6];
	udi_ubit8_t	freq, ntxchains, nrxchains, pslevel, leds;
	udi_ubit16_t	led[3];
	udi_sbit8_t	txpow1[54], txpow2[54];
	udi_sbit8_t	rssi_2ghz[3], rssi_5ghz[3];
	udi_ubit8_t	lna[4];
	udi_ubit8_t	ext_2ghz_lna, ext_5ghz_lna, rfswitch, patch_dac;
	struct { udi_ubit8_t reg, val; } bbp[8];
	udi_ubit32_t	txpow20mhz[5];
	udi_boolean_t	advanced_ps, pcie;
	udi_ubit8_t	bbp1, bbp3;
	udi_ubit16_t	tries;

	/* CTRL engine */
	udi_ubit8_t	cop, cstep;
	udi_ubit16_t	e_tmp[4];	/* entry indices of reads */
	udi_x_wlan_ctrl_cb_t *ctrlq[RT_NCTRLQ];
	udi_ubit8_t	n_ctrlq;
	udi_status_t	cst;		/* status for the op in progress */
	udi_mgmt_cb_t	*dmgmt_cb;	/* UNBIND waiting for the stop */

	/* 802.11 state the client set */
	udi_boolean_t	radio_on;
	udi_ubit8_t	opmode;		/* UDI_X_WLAN_MODE_* */
	udi_ubit32_t	rxf;		/* UDI_X_WLAN_RXF_* */
	udi_ubit8_t	chan;		/* current channel */
	udi_ubit8_t	tsf_mode;	/* 0 off, else UDI_X_WLAN_MODE_* */
	struct { udi_ubit8_t aifsn, ecwmin, ecwmax; udi_ubit16_t txop; }
			edca[4];
	udi_ubit8_t	wcid_used[RT_NWCID];

	/* wlan channel */
	udi_channel_t	wlan_ch;
	udi_x_wlan_bind_cb_t *wbind;	/* bind_req being answered */
	udi_x_wlan_rx_cb_t *rx_free[RT_NRXCB];
	udi_ubit8_t	n_rx_free, n_rx_cbs;
	udi_x_wlan_event_cb_t *ev_cb;	/* NULL while out */
	udi_x_wlan_fw_cb_t *fw_cb;
	udi_boolean_t	bound;		/* bind_ack sent OK */
	udi_x_wlan_bind_cb_t *unbind_cb;

	/* TX */
	rt_ring_t	ring[RT_NTXQ];
	rt_slot_t	slot[RT_NSLOT];
	udi_x_wlan_tx_cb_t *pend[RT_NPEND];	/* FIFO */
	udi_ubit8_t	pend_head, n_pend;
	udi_ubit8_t	pid_slot[16];	/* slot + 1 per PID, 0 free */
	udi_ubit8_t	next_pid;
	udi_ubit8_t	kick_mask;	/* rings whose CTX_IDX to write */
	udi_boolean_t	kick_rx;	/* RX_CALC_IDX to write */
	udi_boolean_t	svc_again, kick_again;

	/* RX */
	udi_ubit8_t	rx_cur;
	udi_ubit8_t	rx_hw;		/* FS_DRX_IDX last read */
	udi_boolean_t	rx_busy;	/* a frame copy in flight */
	udi_x_wlan_rx_cb_t *rx_cb;	/* its CB */
	udi_ubit32_t	rx_gen;		/* bumped by every ring reset */
	udi_ubit32_t	rx_cb_gen;	/* rx_gen when the copy started */

	/* counters (GET_STATS) */
	udi_ubit32_t	tx_frames, tx_fails, rx_frames, rx_errors;
	udi_ubit32_t	intr_events;
} rt_rdata_t;

static void ctrl_sched(rt_rdata_t *rd);
static void wlan_unbind_finish(rt_rdata_t *rd);
static void ctrl_start(rt_rdata_t *rd, udi_ubit8_t op);
static void ctrl_step(rt_rdata_t *rd, udi_status_t st);
static void svc_kick(rt_rdata_t *rd);
static void kick_run(rt_rdata_t *rd);
static void tx_start(rt_rdata_t *rd);
static void tx_drop_all(rt_rdata_t *rd, udi_status_t st);
static void rx_next(rt_rdata_t *rd);
static void bind_continue(rt_rdata_t *rd);
static void wlan_bind_fw(rt_rdata_t *rd);

/* ---- little-endian helpers ---------------------------------------------- */

static udi_ubit32_t
get_le32(const void *p)
{
	const udi_ubit8_t *b = p;

	return (udi_ubit32_t)b[0] | ((udi_ubit32_t)b[1] << 8) |
	       ((udi_ubit32_t)b[2] << 16) | ((udi_ubit32_t)b[3] << 24);
}

static udi_ubit16_t
get_le16(const void *p)
{
	const udi_ubit8_t *b = p;

	return (udi_ubit16_t)(b[0] | (b[1] << 8));
}

static void
put_le32(void *p, udi_ubit32_t v)
{
	udi_ubit8_t *b = p;

	b[0] = v & 0xFF;
	b[1] = (v >> 8) & 0xFF;
	b[2] = (v >> 16) & 0xFF;
	b[3] = (v >> 24) & 0xFF;
}

static void
put_le16(void *p, udi_ubit16_t v)
{
	udi_ubit8_t *b = p;

	b[0] = v & 0xFF;
	b[1] = (v >> 8) & 0xFF;
}

/* ---- script building and running ---------------------------------------- */

static void
s_begin(rt_eng_t *e)
{
	e->n = 0;
	e->dn = 0;
}

static udi_ubit16_t
s_op(rt_eng_t *e, udi_ubit32_t op, udi_ubit32_t off, udi_ubit32_t a,
     udi_ubit32_t b)
{
	udi_ubit32_t *w;

	udi_assert(e->n < VM_MAXENT - 1);
	w = e->mem + VM_HDR / 4 + 4 * e->n;
	w[0] = op;
	w[1] = off;
	w[2] = a;
	w[3] = b;
	return e->n++;
}

#define W32(e, o, v)	s_op((e), OP_W32, (o), (v), 0)
#define R32(e, o)	s_op((e), OP_R32, (o), 0, 0)
#define POLL(e, o, m, x) s_op((e), OP_POLL, (o), (m), (x))
#define RMW(e, o, and, or) s_op((e), OP_RMW, (o), (udi_ubit32_t)(and), \
				   (udi_ubit32_t)(or))
#define WAIT(e, ms)	s_op((e), OP_WAIT, 0, (ms), 0)
#define FILL(e, o, v, n) s_op((e), OP_FILL, (o), (v), (n))

/* value an R32 entry read */
static udi_ubit32_t
s_val(rt_eng_t *e, udi_ubit16_t i)
{
	return e->mem[VM_HDR / 4 + 4 * i + 2];
}

/*
 * Block write of len bytes (rounded up to dwords, zero padded) at BAR
 * offset off, from the script's data area.  The bytes are packed into
 * host-order dwords, low byte first, so the little-endian handle puts
 * them on the chip in order on either host byte order.
 */
static void
s_blk(rt_eng_t *e, udi_ubit32_t off, const udi_ubit8_t *p, udi_size_t len)
{
	udi_ubit32_t n = (udi_ubit32_t)((len + 3) / 4), i, v, k;
	udi_ubit32_t *d;

	udi_assert(e->dn + 4 * n <= VM_DATASIZE);
	d = e->mem + (VM_DATA + e->dn) / 4;
	for (i = 0; i < n; i++) {
		v = 0;
		for (k = 0; k < 4; k++)
			if (4 * i + k < len)
				v |= (udi_ubit32_t)p[4 * i + k] << (8 * k);
		d[i] = v;
	}
	s_op(e, OP_WBLK, off, VM_DATA + e->dn, n);
	e->dn = (udi_ubit16_t)(e->dn + 4 * n);
}

/* rt2860_mcu_cmd, no wait: the MCU takes the mailbox when it is free */
static void
s_mcu(rt_eng_t *e, udi_ubit8_t cmd, udi_ubit16_t arg)
{
	POLL(e, RT2860_H2M_MAILBOX, RT2860_H2M_BUSY, 0);
	W32(e, RT2860_H2M_MAILBOX, RT2860_H2M_BUSY |
	    (udi_ubit32_t)RT2860_TOKEN_NO_INTR << 16 | arg);
	W32(e, RT2860_HOST_CMD, cmd);
}

/*
 * rt2860_mcu_cmd with wait: token = cmd.  The source polls the CID
 * register for the token; a script cannot search four byte slots, so
 * it waits for the mailbox to be taken, then 1 ms, and reads CID and
 * STATUS for the caller (entry indices from e_tmp) before clearing them.
 */
static void
s_mcu_wait(rt_rdata_t *rd, rt_eng_t *e, udi_ubit8_t cmd, udi_ubit16_t arg)
{
	POLL(e, RT2860_H2M_MAILBOX, RT2860_H2M_BUSY, 0);
	W32(e, RT2860_H2M_MAILBOX, RT2860_H2M_BUSY |
	    (udi_ubit32_t)cmd << 16 | arg);
	W32(e, RT2860_HOST_CMD, cmd);
	POLL(e, RT2860_H2M_MAILBOX, RT2860_H2M_BUSY, 0);
	WAIT(e, 1);
	rd->e_tmp[2] = R32(e, RT2860_H2M_MAILBOX_CID);
	rd->e_tmp[3] = R32(e, RT2860_H2M_MAILBOX_STATUS);
	W32(e, RT2860_H2M_MAILBOX_STATUS, 0xffffffffUL);
	W32(e, RT2860_H2M_MAILBOX_CID, 0xffffffffUL);
}

/*
 * rt2860_mcu_bbp_write.  The source then waits 1 ms; here the next
 * access waits for the agent's KICK to clear instead, and so does this
 * write's own last entry (the MCU clears it when the access is done).
 */
static void
s_bbp_w(rt_eng_t *e, udi_ubit8_t reg, udi_ubit8_t val)
{
	POLL(e, RT2860_H2M_BBPAGENT, RT2860_BBP_CSR_KICK, 0);
	W32(e, RT2860_H2M_BBPAGENT, RT2860_BBP_RW_PARALLEL |
	    RT2860_BBP_CSR_KICK | (udi_ubit32_t)reg << 8 | val);
	s_mcu(e, RT2860_MCU_CMD_BBP, 0);
	POLL(e, RT2860_H2M_BBPAGENT, RT2860_BBP_CSR_KICK, 0);
}

/* rt2860_mcu_bbp_read: returns the R32 entry (value & 0xff) */
static udi_ubit16_t
s_bbp_r(rt_eng_t *e, udi_ubit8_t reg)
{
	POLL(e, RT2860_H2M_BBPAGENT, RT2860_BBP_CSR_KICK, 0);
	W32(e, RT2860_H2M_BBPAGENT, RT2860_BBP_RW_PARALLEL |
	    RT2860_BBP_CSR_KICK | RT2860_BBP_CSR_READ |
	    (udi_ubit32_t)reg << 8);
	s_mcu(e, RT2860_MCU_CMD_BBP, 0);
	POLL(e, RT2860_H2M_BBPAGENT, RT2860_BBP_CSR_KICK, 0);
	return R32(e, RT2860_H2M_BBPAGENT);
}

/* rt2860_rf_write: one of the 4 programmable 24-bit RF registers */
static void
s_rf(rt_eng_t *e, udi_ubit8_t reg, udi_ubit32_t val)
{
	POLL(e, RT2860_RF_CSR_CFG0, RT2860_RF_REG_CTRL, 0);
	W32(e, RT2860_RF_CSR_CFG0, RT2860_RF_REG_CTRL |
	    (udi_ubit32_t)24 << RT2860_RF_REG_WIDTH_SHIFT |
	    (val & 0x3fffff) << 2 | (reg & 3));
}

static rt_eng_t *
eng_of(rt_rdata_t *rd, udi_cb_t *gcb)
{
	int i;

	for (i = 0; i < ENG_N; i++)
		if (rd->eng[i].gcb == gcb)
			return &rd->eng[i];
	udi_assert(0);
	return NULL;
}

static void eng_trans_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st,
			   udi_ubit16_t result);

static void
eng_resume(udi_cb_t *gcb)
{
	rt_rdata_t *rd = gcb->context;
	rt_eng_t *e = eng_of(rd, gcb);

	udi_pio_trans(eng_trans_done, gcb, e->pio, 0, NULL, e->mem);
}

static void
eng_wait(rt_eng_t *e, udi_ubit32_t ms)
{
	udi_time_t t;

	t.seconds = ms / 1000;
	t.nanoseconds = (ms % 1000) * 1000000UL;
	udi_timer_start(eng_resume, e->gcb, t);
}

static void
eng_trans_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st,
	       udi_ubit16_t result)
{
	rt_rdata_t *rd = gcb->context;
	rt_eng_t *e = eng_of(rd, gcb);
	udi_ubit32_t pc;

	(void)buf;
	if (st == UDI_OK && result == VM_WAITING) {
		pc = e->mem[0];
		eng_wait(e, e->mem[pc / 4 - 2]);	/* the WAIT entry's a */
		return;
	}
	if (st == UDI_OK && result == VM_POLL_OUT && e->poll_ms > 0) {
		e->poll_ms--;
		e->mem[0] -= 16;			/* re-run that poll */
		eng_wait(e, 1);
		return;
	}
	if (st == UDI_OK && result != VM_DONE) {
		pc = e->mem[0];
		udi_debug_printf("rt2800: script failed (%d) at entry %d "
				 "(op %d, reg 0x%04x)\n", (int)result,
				 (int)((pc - VM_HDR) / 16 - 1),
				 (int)e->mem[pc / 4 - 4],
				 (unsigned)e->mem[pc / 4 - 3]);
		st = UDI_STAT_HW_PROBLEM;
	}
	e->busy = FALSE;
	e->done(rd, st);
}

/* Run the built script; done(rd, status) when finished. */
static void
eng_run(rt_eng_t *e, udi_ubit32_t poll_ms, rt_done_t *done)
{
	udi_assert(!e->busy);
	s_op(e, OP_END, 0, 0, 0);
	e->mem[0] = VM_HDR;
	e->mem[1] = 0;
	e->mem[2] = VM_POLL_LOOPS;
	e->mem[3] = 0;
	e->busy = TRUE;
	e->poll_ms = poll_ms;
	e->done = done;
	udi_pio_trans(eng_trans_done, e->gcb, e->pio, 0, NULL, e->mem);
}

/* ---- rates ------------------------------------------------------------- */

/* rate code -> TXWI PHY word (0xffff: not a rate this chip sends) */
static udi_ubit16_t
rate_to_phy(udi_ubit8_t rate, udi_boolean_t shpre)
{
	int i;

	for (i = 0; i < 4; i++)
		if (rt_legacy[i] == rate)
			return (udi_ubit16_t)(RT2860_PHY_CCK | i |
			       (shpre && i != 0 ? RT2860_PHY_SHPRE : 0));
	for (i = 4; i < UDI_X_WLAN_N_LEGACY; i++)
		if (rt_legacy[i] == rate)
			return (udi_ubit16_t)(RT2860_PHY_OFDM | (i - 4));
	return 0xffff;
}

/* PHY word (RXWI, TX status) -> rate code */
static udi_ubit8_t
phy_to_rate(udi_ubit16_t phy)
{
	udi_ubit16_t mcs = phy & RT2860_PHY_MCS;

	switch (phy & RT2860_PHY_MODE) {
	case RT2860_PHY_CCK:
		mcs &= ~RT2860_PHY_SHPRE;
		return mcs < 4 ? rt_legacy[mcs] : 0;
	case RT2860_PHY_OFDM:
		return mcs < 8 ? rt_legacy[4 + mcs] : 0;
	default:
		return (udi_ubit8_t)(RT_RATE_HT | (mcs & 0x7f));
	}
}

/* a rate record from a legacy rate code (0: unknown), count tries */
static void
rate_set(udi_x_wlan_rate_t *r, udi_ubit8_t rate, udi_ubit8_t count)
{
	r->phy = rate == 0 ? UDI_X_WLAN_PHY_NONE :
	    (rate & RT_RATE_HT) ? UDI_X_WLAN_PHY_HT :
	    UDI_X_WLAN_PHY_LEGACY;
	r->mcs = (udi_ubit8_t)(rate & ~RT_RATE_HT);
	r->nss = 1;
	r->bw = UDI_X_WLAN_BW_20;
	r->gi = UDI_X_WLAN_GI_LONG;
	r->rflags = 0;
	r->he_ru = 0;
	r->count = count;
}

/* PHY word (RXWI) -> rate record */
static void
phy_to_rec(udi_ubit16_t phy, udi_x_wlan_rate_t *r)
{
	rate_set(r, phy_to_rate(phy), 0);
	if ((phy & RT2860_PHY_MODE) == RT2860_PHY_CCK &&
	    (phy & RT2860_PHY_SHPRE))
		r->rflags |= UDI_X_WLAN_RF_SHORT_PREAMBLE;
	if ((phy & RT2860_PHY_MODE) >= RT2860_PHY_HT) {
		if (phy & RT2860_PHY_BW40)
			r->bw = UDI_X_WLAN_BW_40;
		if (phy & RT2860_PHY_SGI)
			r->gi = UDI_X_WLAN_GI_SHORT;
	}
}

/*
 * The legacy rate code a request asks for: PHY_NONE = the lowest basic
 * rate of the band (no rate control in the chip); 0 = a rate this
 * legacy-only driver cannot send (HT and later, 40 MHz, SGI).
 */
static udi_ubit8_t
legacy_of(const udi_x_wlan_rate_t *r, rt_rdata_t *rd)
{
	if (r->phy == UDI_X_WLAN_PHY_NONE)
		return rd->chan > 14 ? 12 : 2;
	if (r->phy != UDI_X_WLAN_PHY_LEGACY || r->bw != UDI_X_WLAN_BW_20 ||
	    r->gi != UDI_X_WLAN_GI_LONG || r->nss > 1 || r->mcs == 0)
		return 0;
	return r->mcs;
}

/* IEEE channel number <-> MHz (2.4 and 5 GHz; 0: none) */
static udi_ubit16_t
chan_to_freq(udi_ubit8_t chan)
{
	if (chan == 14)
		return 2484;
	if (chan < 14)
		return (udi_ubit16_t)(2407 + 5 * chan);
	return (udi_ubit16_t)(5000 + 5 * chan);
}

static udi_ubit8_t
freq_to_chan(udi_ubit16_t freq, udi_ubit8_t band)
{
	if (band == UDI_X_WLAN_BAND_2GHZ) {
		if (freq == 2484)
			return 14;
		if (freq >= 2412 && freq <= 2472 && (freq - 2407) % 5 == 0)
			return (udi_ubit8_t)((freq - 2407) / 5);
		return 0;
	}
	if (band == UDI_X_WLAN_BAND_5GHZ && freq >= 5005 && freq <= 5895 &&
	    freq % 5 == 0)
		return (udi_ubit8_t)((freq - 5000) / 5);
	return 0;
}

/* rt2860_rssi2dbm */
static udi_sbit8_t
rssi2dbm(rt_rdata_t *rd, udi_ubit8_t rssi, int rxchain)
{
	int delta;

	if (rd->chan > 14) {
		delta = rd->rssi_5ghz[rxchain];
		if (rd->chan <= 64)
			delta -= rd->lna[1];
		else if (rd->chan <= 128)
			delta -= rd->lna[2];
		else
			delta -= rd->lna[3];
	} else
		delta = rd->rssi_2ghz[rxchain] - rd->lna[0];
	delta = -12 - delta - rssi;
	if (delta < -127)
		delta = -127;
	if (delta > 127)
		delta = 127;
	return (udi_sbit8_t)delta;
}

static int
chan_index(rt_rdata_t *rd, udi_ubit8_t chan)
{
	int i, n = (rd->rf_rev == RT2860_RF_2750 ||
		    rd->rf_rev == RT2860_RF_2850) ? NELEM(rt2860_rf2850) : 14;

	for (i = 0; i < n; i++)
		if (rt2860_rf2850[i].chan == chan)
			return i;
	return -1;
}

/* ---- EEPROM (rt2860_read_eeprom, the parse) ---------------------------- */

static udi_ubit16_t
srom(rt_rdata_t *rd, udi_ubit8_t addr)
{
	return addr < RT_EE_WORDS ? rd->eeprom[addr] : 0xffff;
}

/* b4inc: add delta to each 4-bit sub-word of a 32-bit word (unused at
 * 20 MHz with delta 0; kept with the 40 MHz values for later) */

static void
eeprom_parse(rt_rdata_t *rd)
{
	udi_ubit16_t val;
	int i, ant;

	val = srom(rd, RT2860_EEPROM_MAC01);
	rd->myaddr[0] = val & 0xff;
	rd->myaddr[1] = val >> 8;
	val = srom(rd, RT2860_EEPROM_MAC23);
	rd->myaddr[2] = val & 0xff;
	rd->myaddr[3] = val >> 8;
	val = srom(rd, RT2860_EEPROM_MAC45);
	rd->myaddr[4] = val & 0xff;
	rd->myaddr[5] = val >> 8;

	/* vendor BBP settings */
	for (i = 0; i < 8; i++) {
		val = srom(rd, RT2860_EEPROM_BBP_BASE + i);
		rd->bbp[i].val = val & 0xff;
		rd->bbp[i].reg = val >> 8;
	}

	/* RF frequency offset, LEDs */
	val = srom(rd, RT2860_EEPROM_FREQ_LEDS);
	rd->freq = ((val & 0xff) != 0xff) ? val & 0xff : 0;
	if ((val >> 8) != 0xff) {
		rd->leds = val >> 8;
		rd->led[0] = srom(rd, RT2860_EEPROM_LED1);
		rd->led[1] = srom(rd, RT2860_EEPROM_LED2);
		rd->led[2] = srom(rd, RT2860_EEPROM_LED3);
	} else {
		/* broken EEPROM, use default settings */
		rd->leds = 0x01;
		rd->led[0] = 0x5555;
		rd->led[1] = 0x2221;
		rd->led[2] = 0xa9f8;
	}

	/* RF information */
	val = srom(rd, RT2860_EEPROM_ANTENNA);
	rd->rf_rev = (val >> 8) & 0xf;
	rd->ntxchains = (val >> 4) & 0xf;
	rd->nrxchains = val & 0xf;

	val = srom(rd, RT2860_EEPROM_CONFIG);
	if ((val >> 8) != 0xff)
		rd->patch_dac = (val >> 15) & 1;
	if ((val & 0xff) != 0xff) {
		rd->ext_5ghz_lna = (val >> 3) & 1;
		rd->ext_2ghz_lna = (val >> 2) & 1;
		rd->rfswitch = val & 1;
	}
	if (rd->advanced_ps) {
		val = srom(rd, RT2860_EEPROM_PCIE_PSLEVEL);
		if ((val & 0xff) != 0xff) {
			rd->pslevel = val & 0x3;
			val = srom(rd, RT2860_EEPROM_REV);
			if ((val & 0xff80) != 0x9280 && rd->pslevel > 1)
				rd->pslevel = 1;
		}
	}

	/* power settings for 2GHz channels */
	for (i = 0; i < 14; i += 2) {
		val = srom(rd, RT2860_EEPROM_PWR2GHZ_BASE1 + i / 2);
		rd->txpow1[i + 0] = (udi_sbit8_t)(val & 0xff);
		rd->txpow1[i + 1] = (udi_sbit8_t)(val >> 8);
		val = srom(rd, RT2860_EEPROM_PWR2GHZ_BASE2 + i / 2);
		rd->txpow2[i + 0] = (udi_sbit8_t)(val & 0xff);
		rd->txpow2[i + 1] = (udi_sbit8_t)(val >> 8);
	}
	for (i = 0; i < 14; i++) {
		if (rd->txpow1[i] < 0 || rd->txpow1[i] > 31)
			rd->txpow1[i] = 5;
		if (rd->txpow2[i] < 0 || rd->txpow2[i] > 31)
			rd->txpow2[i] = 5;
	}
	/* power settings for 5GHz channels */
	for (i = 0; i < 40; i += 2) {
		val = srom(rd, RT2860_EEPROM_PWR5GHZ_BASE1 + i / 2);
		rd->txpow1[i + 14] = (udi_sbit8_t)(val & 0xff);
		rd->txpow1[i + 15] = (udi_sbit8_t)(val >> 8);
		val = srom(rd, RT2860_EEPROM_PWR5GHZ_BASE2 + i / 2);
		rd->txpow2[i + 14] = (udi_sbit8_t)(val & 0xff);
		rd->txpow2[i + 15] = (udi_sbit8_t)(val >> 8);
	}
	for (i = 0; i < 40; i++) {
		if (rd->txpow1[14 + i] < -7 || rd->txpow1[14 + i] > 15)
			rd->txpow1[14 + i] = 5;
		if (rd->txpow2[14 + i] < -7 || rd->txpow2[14 + i] > 15)
			rd->txpow2[14 + i] = 5;
	}

	/* Tx power for each Tx rate (20 MHz) */
	for (i = 0; i < 5; i++)
		rd->txpow20mhz[i] = srom(rd, RT2860_EEPROM_RPWR + i * 2) |
		    (udi_ubit32_t)srom(rd, RT2860_EEPROM_RPWR + i * 2 + 1) << 16;

	/* RSSI offsets and LNA gains */
	val = srom(rd, RT2860_EEPROM_RSSI1_2GHZ);
	rd->rssi_2ghz[0] = (udi_sbit8_t)(val & 0xff);
	rd->rssi_2ghz[1] = (udi_sbit8_t)(val >> 8);
	val = srom(rd, RT2860_EEPROM_RSSI2_2GHZ);
	rd->rssi_2ghz[2] = (udi_sbit8_t)(val & 0xff);
	rd->lna[2] = val >> 8;
	val = srom(rd, RT2860_EEPROM_RSSI1_5GHZ);
	rd->rssi_5ghz[0] = (udi_sbit8_t)(val & 0xff);
	rd->rssi_5ghz[1] = (udi_sbit8_t)(val >> 8);
	val = srom(rd, RT2860_EEPROM_RSSI2_5GHZ);
	rd->rssi_5ghz[2] = (udi_sbit8_t)(val & 0xff);
	rd->lna[3] = val >> 8;
	val = srom(rd, RT2860_EEPROM_LNA);
	rd->lna[0] = val & 0xff;
	rd->lna[1] = val >> 8;
	if (rd->lna[2] == 0 || rd->lna[2] == 0xff)
		rd->lna[2] = rd->lna[1];
	if (rd->lna[3] == 0 || rd->lna[3] == 0xff)
		rd->lna[3] = rd->lna[1];
	for (ant = 0; ant < 3; ant++) {
		if (rd->rssi_2ghz[ant] < -10 || rd->rssi_2ghz[ant] > 10)
			rd->rssi_2ghz[ant] = 0;
		if (rd->rssi_5ghz[ant] < -10 || rd->rssi_5ghz[ant] > 10)
			rd->rssi_5ghz[ant] = 0;
	}
}

static const char *
rf_name(udi_ubit16_t rev)
{
	switch (rev) {
	case RT2860_RF_2820:	return "RT2820";
	case RT2860_RF_2850:	return "RT2850";
	case RT2860_RF_2720:	return "RT2720";
	case RT2860_RF_2750:	return "RT2750";
	default:		return "unknown";
	}
}

/* ---- CTRL engine: probe (rt2860_attach) -------------------------------- */

static void
ctrl_done(rt_rdata_t *rd, udi_status_t st)
{
	ctrl_step(rd, st);
}

static void
ee_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	rt_rdata_t *rd = gcb->context;

	(void)buf;
	rd->eng[ENG_CTRL].busy = FALSE;
	if (st == UDI_OK)
		rd->eeprom[rd->tries] = result;
	ctrl_step(rd, st);
}

static void
ee_read(rt_rdata_t *rd, udi_ubit16_t addr)
{
	rt_eng_t *e = &rd->eng[ENG_CTRL];

	e->mem[0] = addr;
	e->mem[1] = rd->ee_mask;
	e->busy = TRUE;
	udi_pio_trans(ee_done, e->gcb, rd->ee, 0, NULL, e->mem);
}

static void
probe_step(rt_rdata_t *rd, udi_status_t st)
{
	rt_eng_t *e = &rd->eng[ENG_CTRL];
	udi_ubit32_t v;

	if (st != UDI_OK) {
		rd->cop = C_NONE;
		udi_channel_event_complete(UDI_MCB(rd->active_cb,
					   udi_channel_event_cb_t), st);
		return;
	}
	switch (rd->cstep++) {
	case 0:
		/* PCI command: memory space and bus master on (the
		 * status half written as 0: nothing cleared) */
		s_begin(e);
		e->pio = rd->cfg;
		RMW(e, 0x04, 0xffff, 0x0006);
		eng_run(e, 0, ctrl_done);
		return;
	case 1:
		e->pio = rd->vm;
		rd->tries = 0;
		s_begin(e);
		rd->e_tmp[0] = R32(e, RT2860_ASIC_VER_ID);
		rd->e_tmp[1] = R32(e, RT2860_PCI_EECTRL);
		eng_run(e, 0, ctrl_done);
		return;
	case 2:
		/* wait for NIC to initialize */
		v = s_val(e, rd->e_tmp[0]);
		if (v == 0 || v == 0xffffffffUL) {
			if (++rd->tries >= 100) {
				udi_debug_printf("rt2800: timeout waiting for "
						 "NIC to initialize\n");
				probe_step(rd, UDI_STAT_HW_PROBLEM);
				return;
			}
			rd->cstep = 2;
			s_begin(e);
			WAIT(e, 1);
			rd->e_tmp[0] = R32(e, RT2860_ASIC_VER_ID);
			rd->e_tmp[1] = R32(e, RT2860_PCI_EECTRL);
			eng_run(e, 0, ctrl_done);
			return;
		}
		rd->mac_ver = (udi_ubit16_t)(v >> 16);
		rd->mac_rev = (udi_ubit16_t)(v & 0xffff);
		if (rd->mac_ver >= 0x3071) {
			udi_debug_printf("rt2800: MAC RT%X is RT3071 or later "
					 "(eFUSE, RF CSR): not ported\n",
					 (unsigned)rd->mac_ver);
			probe_step(rd, UDI_STAT_NOT_SUPPORTED);
			return;
		}
		/* the PCI id is not at hand: as the source's RT2790/RT2890
		 * test, but by MAC version only */
		rd->advanced_ps = rd->mac_ver != 0x2860;
		rd->eectrl = s_val(e, rd->e_tmp[1]);
		/* address bits: A5-A0 (93C46) or A7-A0 */
		rd->ee_mask = (rd->eectrl & 0x30) == 0 ? 1 << 5 : 1 << 7;
		rd->tries = 0;
		ee_read(rd, 0);
		return;
	case 3:
		if (++rd->tries < RT_EE_WORDS) {
			rd->cstep = 3;
			ee_read(rd, rd->tries);
			return;
		}
		eeprom_parse(rd);
		udi_debug_printf("rt2800: MAC/BBP RT%X (rev 0x%04X), RF %s "
				 "(MIMO %dT%dR)\n", (unsigned)rd->mac_ver,
				 (unsigned)rd->mac_rev, rf_name(rd->rf_rev),
				 (int)rd->ntxchains, (int)rd->nrxchains);
		udi_debug_printf("rt2800: address "
				 "%02x:%02x:%02x:%02x:%02x:%02x, EEPROM "
				 "rev %d\n",
				 rd->myaddr[0], rd->myaddr[1], rd->myaddr[2],
				 rd->myaddr[3], rd->myaddr[4], rd->myaddr[5],
				 (int)(rd->eeprom[RT2860_EEPROM_VERSION] &
				       0xff));
		if (rd->rf_rev < RT2860_RF_2820 ||
		    rd->rf_rev > RT2860_RF_2750 || rd->ntxchains == 0 ||
		    rd->nrxchains == 0) {
			udi_debug_printf("rt2800: RF 0x%x not supported\n",
					 (unsigned)rd->rf_rev);
			probe_step(rd, UDI_STAT_NOT_SUPPORTED);
			return;
		}
		rd->cop = C_NONE;
		bind_continue(rd);
		return;
	}
}

/* ---- channel (rt2860_set_chan, rt2860_select_chan_group) ---------------- */

static void
s_select_chan_group(rt_rdata_t *rd, rt_eng_t *e, int group)
{
	udi_ubit32_t tmp;
	udi_ubit8_t agc;

	WAIT(e, 1);
	s_bbp_w(e, 62, (udi_ubit8_t)(0x37 - rd->lna[group]));
	s_bbp_w(e, 63, (udi_ubit8_t)(0x37 - rd->lna[group]));
	s_bbp_w(e, 64, (udi_ubit8_t)(0x37 - rd->lna[group]));
	s_bbp_w(e, 86, 0x00);
	if (group == 0) {
		if (rd->ext_2ghz_lna) {
			s_bbp_w(e, 82, 0x62);
			s_bbp_w(e, 75, 0x46);
		} else {
			s_bbp_w(e, 82, 0x84);
			s_bbp_w(e, 75, 0x50);
		}
	} else {
		s_bbp_w(e, 82, 0xf2);
		s_bbp_w(e, 75, rd->ext_5ghz_lna ? 0x46 : 0x50);
	}
	RMW(e, RT2860_TX_BAND_CFG,
	    ~(udi_ubit32_t)(RT2860_5G_BAND_SEL_N | RT2860_5G_BAND_SEL_P),
	    group == 0 ? RT2860_5G_BAND_SEL_N : RT2860_5G_BAND_SEL_P);

	/* enable appropriate Power Amplifiers and Low Noise Amplifiers */
	tmp = RT2860_RFTR_EN | RT2860_TRSW_EN | RT2860_LNA_PE0_EN;
	if (rd->nrxchains > 1)
		tmp |= RT2860_LNA_PE1_EN;
	if (group == 0) {
		tmp |= RT2860_PA_PE_G0_EN;
		if (rd->ntxchains > 1)
			tmp |= RT2860_PA_PE_G1_EN;
	} else {
		tmp |= RT2860_PA_PE_A0_EN;
		if (rd->ntxchains > 1)
			tmp |= RT2860_PA_PE_A1_EN;
	}
	W32(e, RT2860_TX_PIN_CFG, tmp);

	/* initial AGC value */
	if (group == 0)
		agc = (udi_ubit8_t)(0x2e + rd->lna[0]);
	else
		agc = (udi_ubit8_t)(0x32 + (rd->lna[group] * 5) / 3);
	s_bbp_w(e, 66, agc);
	WAIT(e, 1);
}

/* rt2860_switch_chan; the caller checked chan_index(chan) >= 0 */
static void
s_switch_chan(rt_rdata_t *rd, rt_eng_t *e, udi_ubit8_t chan)
{
	const struct rfprog *rf;
	udi_ubit32_t r2, r3, r4;
	int i = chan_index(rd, chan), group, txpow1, txpow2;

	rf = &rt2860_rf2850[i];
	r2 = rf->r2;
	if (rd->ntxchains == 1)
		r2 |= 1 << 12;		/* 1T: disable Tx chain 2 */
	if (rd->nrxchains == 1)
		r2 |= 1 << 15 | 1 << 4;	/* 1R: disable Rx chains 2 & 3 */
	else if (rd->nrxchains == 2)
		r2 |= 1 << 4;		/* 2R: disable Rx chain 3 */

	txpow1 = rd->txpow1[i];
	txpow2 = rd->txpow2[i];
	if (chan > 14) {
		txpow1 = txpow1 >= 0 ? txpow1 << 1 | 1 : (7 + txpow1) << 1;
		txpow2 = txpow2 >= 0 ? txpow2 << 1 | 1 : (7 + txpow2) << 1;
	}
	r3 = rf->r3 | (udi_ubit32_t)txpow1 << 7;
	r4 = rf->r4 | (udi_ubit32_t)rd->freq << 13 | (udi_ubit32_t)txpow2 << 4;

	s_rf(e, RT2860_RF1, rf->r1);
	s_rf(e, RT2860_RF2, r2);
	s_rf(e, RT2860_RF3, r3);
	s_rf(e, RT2860_RF4, r4);
	WAIT(e, 1);			/* DELAY(200) */
	s_rf(e, RT2860_RF1, rf->r1);
	s_rf(e, RT2860_RF2, r2);
	s_rf(e, RT2860_RF3, r3 | 1);
	s_rf(e, RT2860_RF4, r4);
	WAIT(e, 1);
	s_rf(e, RT2860_RF1, rf->r1);
	s_rf(e, RT2860_RF2, r2);
	s_rf(e, RT2860_RF3, r3);
	s_rf(e, RT2860_RF4, r4);

	if (chan <= 14)
		group = 0;
	else if (chan <= 64)
		group = 1;
	else if (chan <= 128)
		group = 2;
	else
		group = 3;
	s_select_chan_group(rd, e, group);
	rd->chan = chan;
}

/* RX filter: rt2860_txrx_enable's, widened by the client's flags */
static udi_ubit32_t
rx_filter(rt_rdata_t *rd)
{
	udi_ubit32_t tmp = RT2860_DROP_PHY_ERR, ctl;

	if (!(rd->rxf & UDI_X_WLAN_RXF_FCS_FAIL))
		tmp |= RT2860_DROP_CRC_ERR;
	if (rd->opmode != UDI_X_WLAN_MODE_MONITOR) {
		tmp |= RT2860_DROP_DUPL | RT2860_DROP_VER_ERR;
		if (!(rd->rxf & UDI_X_WLAN_RXF_PROMISC))
			tmp |= RT2860_DROP_UC_NOME;
		ctl = RT2860_DROP_CTS | RT2860_DROP_BA | RT2860_DROP_ACK |
		      RT2860_DROP_CTRL_RSV | RT2860_DROP_CFACK |
		      RT2860_DROP_CFEND;
		if (rd->opmode == UDI_X_WLAN_MODE_STA)
			ctl |= RT2860_DROP_RTS | RT2860_DROP_PSPOLL;
		if (rd->rxf & UDI_X_WLAN_RXF_PSPOLL)
			ctl &= ~(udi_ubit32_t)RT2860_DROP_PSPOLL;
		if (!(rd->rxf & UDI_X_WLAN_RXF_CONTROL))
			tmp |= ctl;
	}
	return tmp;
}

/* rt2860_updateedca */
static void
s_edca(rt_rdata_t *rd, rt_eng_t *e)
{
	int aci;

	for (aci = 0; aci < 4; aci++)
		W32(e, RT2860_EDCA_AC_CFG(aci),
		    (udi_ubit32_t)rd->edca[aci].ecwmax << 16 |
		    (udi_ubit32_t)rd->edca[aci].ecwmin << 12 |
		    (udi_ubit32_t)rd->edca[aci].aifsn << 8 |
		    rd->edca[aci].txop);
	/* AC order: 0 BE, 1 BK, 2 VI, 3 VO */
	W32(e, RT2860_WMM_AIFSN_CFG,
	    (udi_ubit32_t)rd->edca[3].aifsn << 12 |
	    (udi_ubit32_t)rd->edca[2].aifsn << 8 |
	    (udi_ubit32_t)rd->edca[1].aifsn << 4 | rd->edca[0].aifsn);
	W32(e, RT2860_WMM_CWMIN_CFG,
	    (udi_ubit32_t)rd->edca[3].ecwmin << 12 |
	    (udi_ubit32_t)rd->edca[2].ecwmin << 8 |
	    (udi_ubit32_t)rd->edca[1].ecwmin << 4 | rd->edca[0].ecwmin);
	W32(e, RT2860_WMM_CWMAX_CFG,
	    (udi_ubit32_t)rd->edca[3].ecwmax << 12 |
	    (udi_ubit32_t)rd->edca[2].ecwmax << 8 |
	    (udi_ubit32_t)rd->edca[1].ecwmax << 4 | rd->edca[0].ecwmax);
	W32(e, RT2860_WMM_TXOP0_CFG,
	    (udi_ubit32_t)rd->edca[1].txop << 16 | rd->edca[0].txop);
	W32(e, RT2860_WMM_TXOP1_CFG,
	    (udi_ubit32_t)rd->edca[3].txop << 16 | rd->edca[2].txop);
}

/* rt2860_updateprot */
static void
s_prot(rt_rdata_t *rd, rt_eng_t *e, udi_ubit8_t bssflags)
{
	udi_ubit32_t tmp;

	tmp = RT2860_RTSTH_EN | RT2860_PROT_NAV_SHORT | RT2860_TXOP_ALLOW_ALL;
	/* protection frame rate: OFDM 6 on 5 GHz, else CCK 11 */
	tmp |= rd->chan > 14 ? 0 : 3;
	W32(e, RT2860_CCK_PROT_CFG, tmp);
	if (bssflags & UDI_X_WLAN_BSS_PROT_RTS)
		tmp |= RT2860_PROT_CTRL_RTS_CTS;
	else if (bssflags & UDI_X_WLAN_BSS_PROT_CTS)
		tmp |= RT2860_PROT_CTRL_CTS;
	W32(e, RT2860_OFDM_PROT_CFG, tmp);
}

/* ---- CTRL engine: radio on (rt2860_init) and off (rt2860_stop) ---------- */

static void rings_reset(rt_rdata_t *rd);

static void
fw_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	rt_rdata_t *rd = gcb->context;

	(void)buf; (void)result;
	rd->eng[ENG_CTRL].busy = FALSE;
	ctrl_step(rd, st);
}

static void
radio_on_step(rt_rdata_t *rd, udi_status_t st)
{
	rt_eng_t *e = &rd->eng[ENG_CTRL];
	udi_ubit32_t v;
	int i, q;

	if (st != UDI_OK) {
		udi_debug_printf("rt2800: radio on failed at step %d (%d)\n",
				 (int)rd->cstep, (int)st);
		rd->cst = st;
		/* leave the chip quiet (rt2860_stop) */
		rd->cop = C_RADIO_OFF;
		rd->cstep = 0;
		ctrl_step(rd, UDI_OK);
		return;
	}
	switch (rd->cstep++) {
	case 0:
		rings_reset(rd);
		s_begin(e);
		W32(e, RT2860_PWR_PIN_CFG, RT2860_IO_RA_PE);
		RMW(e, RT2860_WPDMA_GLO_CFG, 0xff0, 0);	/* disable DMA */
		W32(e, RT2860_SYS_CTRL, 0xe1f);		/* PBF reset */
		W32(e, RT2860_SYS_CTRL, 0xe00);
		/* rt2860_load_microcode: "host program ram write" */
		W32(e, RT2860_SYS_CTRL, RT2860_HST_PM_SEL);
		eng_run(e, 0, ctrl_done);
		return;
	case 1:
		e->busy = TRUE;
		udi_pio_trans(fw_done, e->gcb, rd->fw, 0, NULL, rd->fw_mem);
		return;
	case 2:
		s_begin(e);
		W32(e, RT2860_SYS_CTRL, 0);		/* kick the MCU */
		W32(e, RT2860_SYS_CTRL, RT2860_MCU_RESET);
		W32(e, RT2860_H2M_BBPAGENT, 0);
		W32(e, RT2860_H2M_MAILBOX, 0);
		POLL(e, RT2860_SYS_CTRL, RT2860_MCU_READY, RT2860_MCU_READY);
		eng_run(e, 1000, ctrl_done);
		return;
	case 3:
		s_begin(e);
		W32(e, RT2860_MAC_ADDR_DW0, get_le32(rd->myaddr));
		W32(e, RT2860_MAC_ADDR_DW1, get_le16(rd->myaddr + 4) |
		    0xffUL << 16);
		for (i = 0; i < 5; i++)
			if (rd->txpow20mhz[i] != 0xffffffffUL)
				W32(e, RT2860_TX_PWR_CFG(i),
				    rd->txpow20mhz[i]);
		POLL(e, RT2860_WPDMA_GLO_CFG,
		     RT2860_TX_DMA_BUSY | RT2860_RX_DMA_BUSY, 0);
		RMW(e, RT2860_WPDMA_GLO_CFG, 0xff0, 0);
		W32(e, RT2860_WPDMA_RST_IDX, 0x1003f);	/* reset 6 TX + RX */
		W32(e, RT2860_SYS_CTRL, 0xe1f);
		W32(e, RT2860_SYS_CTRL, 0xe00);
		W32(e, RT2860_PWR_PIN_CFG, RT2860_IO_RA_PE | RT2860_IO_RF_PE);
		W32(e, RT2860_MAC_SYS_CTRL, RT2860_BBP_HRST | RT2860_MAC_SRST);
		W32(e, RT2860_MAC_SYS_CTRL, 0);
		for (i = 0; i < (int)NELEM(rt2860_def_mac); i++)
			W32(e, rt2860_def_mac[i].reg, rt2860_def_mac[i].val);
		rd->e_tmp[0] = R32(e, RT2860_PCI_CFG);
		rd->e_tmp[1] = R32(e, RT2860_US_CYC_CNT);
		POLL(e, RT2860_MAC_STATUS_REG,
		     RT2860_RX_STATUS_BUSY | RT2860_TX_STATUS_BUSY, 0);
		W32(e, RT2860_H2M_BBPAGENT, 0);
		W32(e, RT2860_H2M_MAILBOX, 0);
		s_mcu(e, RT2860_MCU_CMD_RFRESET, 0);
		WAIT(e, 1);
		eng_run(e, 100, ctrl_done);
		return;
	case 4:
		rd->pcie = !(s_val(e, rd->e_tmp[0]) & RT2860_PCI_CFG_PCI);
		v = s_val(e, rd->e_tmp[1]);
		rd->tries = 0;
		s_begin(e);
		if (rd->pcie)	/* PCIe has a different clock cycle count */
			W32(e, RT2860_US_CYC_CNT, (v & ~0xffUL) | 0x7d);
		/* rt2860_bbp_init: wait for BBP to wake up */
		rd->e_tmp[0] = s_bbp_r(e, 0);
		eng_run(e, 100, ctrl_done);
		return;
	case 5:
		v = s_val(e, rd->e_tmp[0]) & 0xff;
		if (v == 0 || v == 0xff) {
			if (++rd->tries >= 20) {
				udi_debug_printf("rt2800: timeout waiting for "
						 "BBP to wake up\n");
				radio_on_step(rd, UDI_STAT_HW_PROBLEM);
				return;
			}
			rd->cstep = 5;
			s_begin(e);
			rd->e_tmp[0] = s_bbp_r(e, 0);
			eng_run(e, 100, ctrl_done);
			return;
		}
		s_begin(e);
		for (i = 0; i < (int)NELEM(rt2860_def_bbp); i++)
			s_bbp_w(e, rt2860_def_bbp[i].reg,
				rt2860_def_bbp[i].val);
		if (rd->mac_ver == 0x2860 && rd->mac_rev != 0x0101)
			s_bbp_w(e, 84, 0x19);	/* fix BBP84 for RT2860E */
		if (rd->mac_ver == 0x2860 && rd->mac_rev == 0x0100) {
			s_bbp_w(e, 69, 0x16);
			s_bbp_w(e, 73, 0x12);
		}
		eng_run(e, 100, ctrl_done);
		return;
	case 6:
		s_begin(e);
		/* clear the RX WCID search, key, IV/EIV, WCID attribute and
		 * shared key tables and the shared key mode */
		FILL(e, RT2860_WCID_ENTRY(0), 0, 512);
		FILL(e, RT2860_PKEY(0), 0, 2048);
		FILL(e, RT2860_IVEIV(0), 0, 512);
		FILL(e, RT2860_WCID_ATTR(0), 0, 256);
		FILL(e, RT2860_SKEY(0, 0), 0, 8 * 32);
		FILL(e, RT2860_SKEY_MODE_0_7, 0, 4);
		/* Tx rings (4 EDCAs + HCCA + Mgt) and the Rx ring */
		for (q = 0; q < RT_NTXQ; q++) {
			W32(e, RT2860_TX_BASE_PTR(q),
			    rd->g[0].bus + q * RT_TX_RING * RT2860_TXD_SIZE);
			W32(e, RT2860_TX_MAX_CNT(q), RT_TX_RING);
			W32(e, RT2860_TX_CTX_IDX(q), 0);
		}
		W32(e, RT2860_RX_BASE_PTR, rd->g[0].bus + RT_RXRING_OFF);
		W32(e, RT2860_RX_MAX_CNT, RT_RX_RING);
		W32(e, RT2860_RX_CALC_IDX, RT_RX_RING - 1);
		W32(e, RT2860_MAX_LEN_CFG, 1 << 12 | RT_RX_MAXLEN);
		POLL(e, RT2860_WPDMA_GLO_CFG,
		     RT2860_TX_DMA_BUSY | RT2860_RX_DMA_BUSY, 0);
		RMW(e, RT2860_WPDMA_GLO_CFG, 0xff0, 0);
		W32(e, RT2860_DELAY_INT_CFG, 0);	/* no mitigation */
		/* vendor-specific BBP values (from EEPROM) */
		for (i = 0; i < 8; i++) {
			if (rd->bbp[i].reg == 0 || rd->bbp[i].reg == 0xff)
				continue;
			s_bbp_w(e, rd->bbp[i].reg, rd->bbp[i].val);
		}
		/* LEDs operating mode to the microcontroller */
		s_mcu(e, RT2860_MCU_CMD_LED1, rd->led[0]);
		s_mcu(e, RT2860_MCU_CMD_LED2, rd->led[1]);
		s_mcu(e, RT2860_MCU_CMD_LED3, rd->led[2]);
		s_mcu_wait(rd, e, RT2860_MCU_CMD_SLEEP, 0x02ff);
		eng_run(e, 100, ctrl_done);
		return;
	case 7:
		s_begin(e);
		s_mcu_wait(rd, e, RT2860_MCU_CMD_WAKEUP, 0);
		rd->e_tmp[0] = s_bbp_r(e, 3);
		rd->e_tmp[1] = s_bbp_r(e, 1);
		eng_run(e, 100, ctrl_done);
		return;
	case 8:
		/* disable non-existing Rx and Tx chains */
		rd->bbp3 = (udi_ubit8_t)(s_val(e, rd->e_tmp[0]) &
					 ~(1 << 3 | 1 << 4));
		if (rd->nrxchains == 2)
			rd->bbp3 |= 1 << 3;
		else if (rd->nrxchains == 3)
			rd->bbp3 |= 1 << 4;
		rd->bbp1 = (udi_ubit8_t)s_val(e, rd->e_tmp[1]);
		if (rd->ntxchains == 1)
			rd->bbp1 &= ~(1 << 3 | 1 << 4);
		s_begin(e);
		s_bbp_w(e, 3, rd->bbp3);
		s_bbp_w(e, 1, rd->bbp1);
		s_switch_chan(rd, e, rd->chan);
		s_mcu(e, RT2860_MCU_CMD_RFRESET, 0);
		eng_run(e, 100, ctrl_done);
		return;
	case 9:
		s_begin(e);
		/* RTS threshold off until SET_BSS (net80211's default) */
		RMW(e, RT2860_TX_RTS_CFG, ~0xffff00UL, 2347UL << 8);
		s_prot(rd, e, 0);
		s_edca(rd, e);
		/* rt2860_enable_mrr */
		W32(e, RT2860_LG_FBK_CFG0, 0xeedcba98UL);
		W32(e, RT2860_LG_FBK_CFG1, 0x00002100UL);
		/* radio LED on */
		s_mcu(e, RT2860_MCU_CMD_LEDS, RT2860_LED_RADIO |
		      (rd->leds & 0x7f));
		/* rt2860_txrx_enable */
		W32(e, RT2860_MAC_SYS_CTRL, RT2860_MAC_TX_EN);
		POLL(e, RT2860_WPDMA_GLO_CFG,
		     RT2860_TX_DMA_BUSY | RT2860_RX_DMA_BUSY, 0);
		RMW(e, RT2860_WPDMA_GLO_CFG, ~0UL, RT2860_RX_DMA_EN |
		    RT2860_TX_DMA_EN | RT2860_WPDMA_BT_SIZE64 <<
		    RT2860_WPDMA_BT_SIZE_SHIFT);
		W32(e, RT2860_RX_FILTR_CFG, rx_filter(rd));
		W32(e, RT2860_MAC_SYS_CTRL, RT2860_MAC_RX_EN |
		    RT2860_MAC_TX_EN);
		/* clear pending interrupts, enable interrupts */
		W32(e, RT2860_INT_STATUS, 0xffffffffUL);
		W32(e, RT2860_INT_MASK, 0x3fffc);
		if (rd->advanced_ps)
			s_mcu(e, RT2860_MCU_CMD_PSLEVEL, rd->pslevel);
		eng_run(e, 200, ctrl_done);
		return;
	case 10:
		rd->radio_on = TRUE;
		rd->cop = C_NONE;
		udi_debug_printf("rt2800: radio on, channel %d\n",
				 (int)rd->chan);
		ctrl_step(rd, UDI_OK);		/* ack the client's RADIO */
		return;
	}
}

/* rt2860_stop, then every queued frame is dropped */
static void
radio_off_step(rt_rdata_t *rd, udi_status_t st)
{
	rt_eng_t *e = &rd->eng[ENG_CTRL];

	switch (rd->cstep++) {
	case 0:
		rd->radio_on = FALSE;
		s_begin(e);
		s_mcu(e, RT2860_MCU_CMD_LEDS, rd->leds & 0x7f); /* LEDs off */
		/* not in the source: let the MCU take the command before
		 * the next radio on resets it mid-command */
		POLL(e, RT2860_H2M_MAILBOX, RT2860_H2M_BUSY, 0);
		W32(e, RT2860_INT_MASK, 0);
		RMW(e, RT2860_INT_TIMER_EN, ~(udi_ubit32_t)RT2860_GP_TIMER_EN,
		    0);
		RMW(e, RT2860_MAC_SYS_CTRL,
		    ~(udi_ubit32_t)(RT2860_MAC_RX_EN | RT2860_MAC_TX_EN), 0);
		W32(e, RT2860_MAC_SYS_CTRL, RT2860_BBP_HRST | RT2860_MAC_SRST);
		W32(e, RT2860_MAC_SYS_CTRL, 0);
		/* also stop the DMA engines before the rings are reused */
		RMW(e, RT2860_WPDMA_GLO_CFG, 0xff0, 0);
		eng_run(e, 50, ctrl_done);
		return;
	default:
		if (st != UDI_OK)
			udi_debug_printf("rt2800: stop: %d\n", (int)st);
		/* RADIO off by the client: ABORTED; on the way to an
		   unbind: TERMINATED (META_CATALOGUE.md 1.3, 1.5) */
		tx_drop_all(rd, rd->unbind_cb != NULL ?
			    UDI_STAT_TERMINATED : UDI_STAT_ABORTED);
		rings_reset(rd);
		rd->cop = C_NONE;
		ctrl_step(rd, UDI_OK);
		return;
	}
}

/* ---- client control ops ---------------------------------------------------- */

static void
ctrl_ack_head(rt_rdata_t *rd, udi_status_t st)
{
	udi_x_wlan_ctrl_cb_t *cb = rd->ctrlq[0];
	int i;

	for (i = 1; i < rd->n_ctrlq; i++)
		rd->ctrlq[i - 1] = rd->ctrlq[i];
	rd->ctrlq[--rd->n_ctrlq] = NULL;
	udi_x_wlan_ctrl_ack(cb, st);
}

static udi_ubit8_t
cipher_mode(udi_ubit8_t cipher)
{
	switch (cipher) {
	case UDI_X_WLAN_CIPHER_WEP40:	return RT2860_MODE_WEP40;
	case UDI_X_WLAN_CIPHER_WEP104:	return RT2860_MODE_WEP104;
	case UDI_X_WLAN_CIPHER_TKIP:	return RT2860_MODE_TKIP;
	case UDI_X_WLAN_CIPHER_CCMP:	return RT2860_MODE_AES_CCMP;
	}
	return 0;
}

/* rt2860_set_key */
static udi_status_t
s_key_set(rt_rdata_t *rd, rt_eng_t *e, udi_x_wlan_ctrl_cb_t *cb)
{
	udi_ubit8_t mode = cipher_mode(cb->cipher), wcid, iv[8];
	udi_ubit8_t kidx = cb->key_idx & 3;
	udi_ubit32_t base, klen;
	const udi_ubit8_t *s = cb->seq;

	if (mode == 0 || cb->key_idx > 3 ||
	    (cb->flags & (UDI_X_WLAN_KEY_MGMT | UDI_X_WLAN_KEY_BIGTK)))
		return UDI_STAT_NOT_SUPPORTED;	/* no BIP in the RT2860 */
	if (cb->flags & UDI_X_WLAN_KEY_GROUP) {
		wcid = 0;		/* WCID 0 holds the group IV */
		base = RT2860_SKEY(0, kidx);
	} else {
		if (cb->slot == 0 || cb->slot >= RT_NWCID)
			return UDI_STAT_NOT_UNDERSTOOD;
		if (!rd->wcid_used[cb->slot])
			return UDI_STAT_INVALID_STATE;
		wcid = cb->slot;
		base = RT2860_PKEY(wcid);
	}
	klen = mode == RT2860_MODE_WEP40 ? 5 : mode == RT2860_MODE_WEP104 ?
	    13 : 16;
	/* key, then for TKIP our TX and RX Michael keys (udi_x_wlan.h) */
	s_blk(e, base, cb->key, mode == RT2860_MODE_TKIP ? 32 : klen);

	if (!(cb->flags & UDI_X_WLAN_KEY_GROUP) ||
	    (cb->flags & UDI_X_WLAN_KEY_TX)) {
		/* initial packet number in IV+EIV */
		if (mode == RT2860_MODE_WEP40 || mode == RT2860_MODE_WEP104) {
			iv[0] = s[0];
			iv[1] = s[1];
			iv[2] = s[2];
			iv[3] = (udi_ubit8_t)(kidx << 6);
			iv[4] = iv[5] = iv[6] = iv[7] = 0;
		} else {
			if (mode == RT2860_MODE_TKIP) {
				iv[0] = s[1];
				iv[1] = (udi_ubit8_t)((iv[0] | 0x20) & 0x7f);
				iv[2] = s[0];
			} else {	/* CCMP */
				iv[0] = s[0];
				iv[1] = s[1];
				iv[2] = 0;
			}
			iv[3] = (udi_ubit8_t)(kidx << 6 | 0x20); /* ExtIV */
			iv[4] = s[2];
			iv[5] = s[3];
			iv[6] = s[4];
			iv[7] = s[5];
		}
		s_blk(e, RT2860_IVEIV(wcid), iv, 8);
	}
	if (cb->flags & UDI_X_WLAN_KEY_GROUP)
		RMW(e, RT2860_SKEY_MODE_0_7, ~(0xfUL << (kidx * 4)),
		    (udi_ubit32_t)mode << (kidx * 4));
	else
		RMW(e, RT2860_WCID_ATTR(wcid), ~0xfUL,
		    (udi_ubit32_t)mode << 1 | RT2860_RX_PKEY_EN);
	return UDI_OK;
}

/* rt2860_enable_tsf_sync / the INIT state's abort */
static void
s_tsf(rt_eng_t *e, udi_ubit8_t mode, udi_ubit32_t intval)
{
	udi_ubit32_t set;

	if (mode == 0) {
		RMW(e, RT2860_BCN_TIME_CFG,
		    ~(udi_ubit32_t)(RT2860_BCN_TX_EN | RT2860_TSF_TIMER_EN |
				    RT2860_TBTT_TIMER_EN), 0);
		return;
	}
	set = (intval * 16) & 0x1fffff;
	set |= RT2860_TSF_TIMER_EN | RT2860_TBTT_TIMER_EN;
	if (mode == UDI_X_WLAN_MODE_STA)
		set |= (udi_ubit32_t)RT2860_TSF_SYNC_MODE_STA <<
		    RT2860_TSF_SYNC_MODE_SHIFT;
	else if (mode == UDI_X_WLAN_MODE_IBSS)
		set |= RT2860_BCN_TX_EN | (udi_ubit32_t)
		    RT2860_TSF_SYNC_MODE_IBSS << RT2860_TSF_SYNC_MODE_SHIFT;
	else
		set |= RT2860_BCN_TX_EN | (udi_ubit32_t)
		    RT2860_TSF_SYNC_MODE_HOSTAP << RT2860_TSF_SYNC_MODE_SHIFT;
	RMW(e, RT2860_BCN_TIME_CFG, ~0x1fffffUL &
	    ~(udi_ubit32_t)(RT2860_BCN_TX_EN | 3UL <<
			    RT2860_TSF_SYNC_MODE_SHIFT), set);
}

/*
 * Build the script for the ctrl CB at the queue's head.  Returns UDI_OK
 * with a script built (e->n > 0) or ready to ack at once (e->n == 0),
 * or an error status to ack with.
 */
static udi_status_t
client_op(rt_rdata_t *rd, rt_eng_t *e, udi_x_wlan_ctrl_cb_t *cb)
{
	udi_ubit8_t txwi[RT2860_TXWI_SIZE + RT_BCN_MAX];
	udi_ubit32_t v;
	udi_size_t len;
	udi_ubit16_t phy;
	udi_ubit8_t ch, rate;

	s_begin(e);
	if (cb->vif_id != 0 || cb->link_id != 0)
		return UDI_STAT_NOT_SUPPORTED;	/* one interface (W4) */
	switch (cb->op) {
	case UDI_X_WLAN_CTRL_SET_CHANNEL:
		ch = freq_to_chan(cb->chan.freq, cb->chan.band);
		if (cb->chan.width != UDI_X_WLAN_BW_20 ||
		    cb->chan.center1 != cb->chan.freq || ch == 0 ||
		    chan_index(rd, ch) < 0)
			return UDI_STAT_NOT_SUPPORTED;
		if (!rd->radio_on) {
			rd->chan = ch;	/* set at radio on */
			return UDI_OK;
		}
		s_switch_chan(rd, e, ch);
		s_prot(rd, e, 0);
		return UDI_OK;
	case UDI_X_WLAN_CTRL_SET_TXPOWER:
		/* the chip runs on the EEPROM's calibrated per-channel
		 * power; a client limit is not implemented */
		cb->val[0] = 0;
		return UDI_STAT_NOT_SUPPORTED;
	case UDI_X_WLAN_CTRL_SET_MODE:
		if (cb->val[0] != UDI_X_WLAN_MODE_STA &&
		    cb->val[0] != UDI_X_WLAN_MODE_IBSS &&
		    cb->val[0] != UDI_X_WLAN_MODE_AP &&
		    cb->val[0] != UDI_X_WLAN_MODE_MONITOR)
			return UDI_STAT_NOT_SUPPORTED;
		rd->opmode = (udi_ubit8_t)cb->val[0];
		if (rd->radio_on)
			W32(e, RT2860_RX_FILTR_CFG, rx_filter(rd));
		return UDI_OK;
	case UDI_X_WLAN_CTRL_SET_MACADDR:
		udi_memcpy(rd->myaddr, cb->addr, 6);
		W32(e, RT2860_MAC_ADDR_DW0, get_le32(cb->addr));
		W32(e, RT2860_MAC_ADDR_DW1, get_le16(cb->addr + 4) |
		    0xffUL << 16);
		return UDI_OK;
	case UDI_X_WLAN_CTRL_SET_BSSID:
		W32(e, RT2860_MAC_BSSID_DW0, get_le32(cb->addr));
		W32(e, RT2860_MAC_BSSID_DW1, get_le16(cb->addr + 4));
		return UDI_OK;
	case UDI_X_WLAN_CTRL_SET_FILTER:
		rd->rxf = cb->val[0];
		W32(e, RT2860_RX_FILTR_CFG, rx_filter(rd));
		return UDI_OK;
	case UDI_X_WLAN_CTRL_SET_BSS:
		/* rt2860_updateslot, _set_txpreamble, _set_basicrates,
		 * _updateprot, the RTS threshold */
		RMW(e, RT2860_BKOFF_SLOT_CFG, ~0xffUL,
		    (cb->flags & UDI_X_WLAN_BSS_SHORT_SLOT) ? 9 : 20);
		RMW(e, RT2860_AUTO_RSP_CFG, ~(udi_ubit32_t)RT2860_CCK_SHORT_EN,
		    (cb->flags & UDI_X_WLAN_BSS_SHORT_PREAMBLE) ?
		    RT2860_CCK_SHORT_EN : 0);
		W32(e, RT2860_LEGACY_BASIC_RATE, cb->val[0] & 0xfff);
		s_prot(rd, e, cb->flags);
		v = cb->val[1] == 0 || cb->val[1] > 2347 ? 2347 : cb->val[1];
		RMW(e, RT2860_TX_RTS_CFG, ~0xffff00UL, v << 8);
		return UDI_OK;
	case UDI_X_WLAN_CTRL_SET_EDCA:
		if (cb->slot > 3 || cb->val[0] > 15 || cb->val[1] > 15 ||
		    cb->val[2] > 15 || cb->val[3] > 0xffff)
			return UDI_STAT_NOT_SUPPORTED;
		rd->edca[cb->slot].aifsn = (udi_ubit8_t)cb->val[0];
		rd->edca[cb->slot].ecwmin = (udi_ubit8_t)cb->val[1];
		rd->edca[cb->slot].ecwmax = (udi_ubit8_t)cb->val[2];
		rd->edca[cb->slot].txop = (udi_ubit16_t)cb->val[3];
		s_edca(rd, e);
		return UDI_OK;
	case UDI_X_WLAN_CTRL_STA_ADD:
		/* rt2860_newassoc: the WCID search table entry, at the
		   slot the client chose (REVIEW_COMMS X4) */
		if (cb->slot == 0 || cb->slot >= RT_NWCID)
			return UDI_STAT_NOT_UNDERSTOOD;
		if (rd->wcid_used[cb->slot])
			return UDI_STAT_INVALID_STATE;
		rd->wcid_used[cb->slot] = 1;
		s_blk(e, RT2860_WCID_ENTRY(cb->slot), cb->addr, 8); /* 6+0,0 */
		return UDI_OK;
	case UDI_X_WLAN_CTRL_STA_STATE:
		/* no station state in the chip (host rate control) */
		if (cb->slot == 0 || cb->slot >= RT_NWCID)
			return UDI_STAT_NOT_UNDERSTOOD;
		if (!rd->wcid_used[cb->slot])
			return UDI_STAT_INVALID_STATE;
		return UDI_OK;
	case UDI_X_WLAN_CTRL_STA_DEL:
		/* rt2860_node_leave, and its key: attribute cleared */
		if (cb->slot == 0 || cb->slot >= RT_NWCID)
			return UDI_STAT_NOT_UNDERSTOOD;
		if (!rd->wcid_used[cb->slot])
			return UDI_STAT_INVALID_STATE;
		rd->wcid_used[cb->slot] = 0;
		FILL(e, RT2860_WCID_ENTRY(cb->slot), 0, 2);
		W32(e, RT2860_WCID_ATTR(cb->slot), 0);
		return UDI_OK;
	case UDI_X_WLAN_CTRL_KEY_SET:
		return s_key_set(rd, e, cb);
	case UDI_X_WLAN_CTRL_KEY_DEL:
		/* rt2860_delete_key */
		if (cb->flags & UDI_X_WLAN_KEY_GROUP)
			RMW(e, RT2860_SKEY_MODE_0_7,
			    ~(0xfUL << ((cb->key_idx & 3) * 4)), 0);
		else if (cb->slot != 0 && cb->slot < RT_NWCID)
			RMW(e, RT2860_WCID_ATTR(cb->slot), ~0xfUL, 0);
		else
			return UDI_STAT_INVALID_STATE;
		return UDI_OK;
	case UDI_X_WLAN_CTRL_BEACON:
		/* rt2860_setup_beacon */
		if (cb->buf == NULL) {
			RMW(e, RT2860_BCN_TIME_CFG,
			    ~(udi_ubit32_t)RT2860_BCN_TX_EN, 0);
			return UDI_OK;
		}
		len = cb->buf->buf_size;
		if (len > RT_BCN_MAX || len < 24)
			return UDI_STAT_NOT_SUPPORTED;
		rate = legacy_of(&cb->rate, rd);
		phy = rate == 0 ? 0xffff : rate_to_phy(rate, FALSE);
		if (phy == 0xffff)
			return UDI_STAT_NOT_SUPPORTED;
		udi_memset(txwi, 0, RT2860_TXWI_SIZE);
		txwi[RT2860_TXWI_FLAGS] = RT2860_TX_TS;
		txwi[RT2860_TXWI_TXOP] = RT2860_TX_TXOP_HT;
		put_le16(txwi + RT2860_TXWI_PHY, phy);
		txwi[RT2860_TXWI_XFLAGS] = RT2860_TX_NSEQ;
		txwi[RT2860_TXWI_WCID] = 0xff;
		put_le16(txwi + RT2860_TXWI_LEN, (udi_ubit16_t)len);
		udi_buf_read(cb->buf, 0, len, txwi + RT2860_TXWI_SIZE);
		s_blk(e, RT2860_BCN_BASE(0), txwi, RT2860_TXWI_SIZE + len);
		return UDI_OK;
	case UDI_X_WLAN_CTRL_TSF_SYNC:
		if (cb->val[0] != 0 && cb->val[0] != UDI_X_WLAN_MODE_STA &&
		    cb->val[0] != UDI_X_WLAN_MODE_IBSS &&
		    cb->val[0] != UDI_X_WLAN_MODE_AP)
			return UDI_STAT_NOT_SUPPORTED;
		rd->tsf_mode = (udi_ubit8_t)cb->val[0];
		s_tsf(e, rd->tsf_mode, cb->val[1]);
		return UDI_OK;
	case UDI_X_WLAN_CTRL_GET_STATS:
		cb->val[0] = rd->tx_frames;
		cb->val[1] = rd->tx_fails;
		cb->val[2] = rd->rx_frames;
		cb->val[3] = rd->rx_errors;
		return UDI_OK;
	}
	return UDI_STAT_NOT_SUPPORTED;
}

static void
client_step(rt_rdata_t *rd, udi_status_t st)
{
	rt_eng_t *e = &rd->eng[ENG_CTRL];
	udi_x_wlan_ctrl_cb_t *cb = rd->ctrlq[0];

	if (rd->cstep++ == 0) {
		if (cb->op == UDI_X_WLAN_CTRL_RADIO) {
			if ((cb->val[0] != 0) == (rd->radio_on != 0)) {
				rd->cop = C_NONE;
				ctrl_ack_head(rd, UDI_OK);
				ctrl_sched(rd);
				return;
			}
			rd->cst = UDI_OK;
			rd->cstep = 0;
			rd->cop = cb->val[0] ? C_RADIO_ON : C_RADIO_OFF;
			ctrl_step(rd, UDI_OK);
			return;
		}
		st = client_op(rd, e, cb);
		if (st == UDI_OK && e->n > 0) {
			eng_run(e, 100, ctrl_done);
			return;
		}
	}
	rd->cop = C_NONE;
	ctrl_ack_head(rd, st);
	ctrl_sched(rd);
}

/* ---- CTRL engine dispatch ---------------------------------------------- */

static void shutdown_step(rt_rdata_t *rd, udi_status_t st);

static void
ctrl_step(rt_rdata_t *rd, udi_status_t st)
{
	switch (rd->cop) {
	case C_PROBE:
		probe_step(rd, st);
		return;
	case C_RADIO_ON:
		radio_on_step(rd, st);
		return;
	case C_RADIO_OFF:
		radio_off_step(rd, st);
		return;
	case C_CLIENT:
		client_step(rd, st);
		return;
	case C_SHUTDOWN:
		shutdown_step(rd, st);
		return;
	case C_NONE:
		/* a RADIO op finished (on or off) */
		if (rd->n_ctrlq > 0 && rd->ctrlq[0]->op ==
		    UDI_X_WLAN_CTRL_RADIO) {
			st = rd->cst;
			rd->cst = UDI_OK;
			ctrl_ack_head(rd, st);
		}
		ctrl_sched(rd);
		return;
	}
}

static void
ctrl_start(rt_rdata_t *rd, udi_ubit8_t op)
{
	rd->cop = op;
	rd->cstep = 0;
	ctrl_step(rd, UDI_OK);
}

/* start the next queued ctrl op, if the engine is idle */
static void
ctrl_sched(rt_rdata_t *rd)
{
	if (rd->cop != C_NONE || rd->eng[ENG_CTRL].busy)
		return;
	if (rd->dmgmt_cb != NULL) {
		ctrl_start(rd, C_SHUTDOWN);
		return;
	}
	if (rd->unbind_cb != NULL) {
		while (rd->n_ctrlq > 0)
			ctrl_ack_head(rd, UDI_STAT_TERMINATED);
		if (rd->radio_on) {
			ctrl_start(rd, C_RADIO_OFF);	/* back here after */
			return;
		}
		wlan_unbind_finish(rd);
		return;
	}
	if (rd->n_ctrlq > 0)
		ctrl_start(rd, C_CLIENT);
}

/* ---- TX --------------------------------------------------------------------- */

static udi_ubit8_t *
txd_va(rt_rdata_t *rd, int q, int i)
{
	return (udi_ubit8_t *)rd->g[0].va +
	    (q * RT_TX_RING + i) * RT2860_TXD_SIZE;
}

static udi_ubit8_t *
rxd_va(rt_rdata_t *rd, int i)
{
	return (udi_ubit8_t *)rd->g[0].va + RT_RXRING_OFF +
	    i * RT2860_RXD_SIZE;
}

static void
slot_mem(rt_rdata_t *rd, int s, udi_ubit8_t **va, udi_ubit32_t *bus)
{
	rt_grant_t *g = &rd->g[RT_G_TXSLOT + s / 2];

	*va = (udi_ubit8_t *)g->va + (s % 2) * RT_SLOT;
	*bus = g->bus + (s % 2) * RT_SLOT;
}

static void
rx_mem(rt_rdata_t *rd, int i, udi_ubit8_t **va, udi_ubit32_t *bus)
{
	rt_grant_t *g = &rd->g[RT_G_RXBUF + i / 2];

	*va = (udi_ubit8_t *)g->va + (i % 2) * RT_SLOT;
	*bus = g->bus + (i % 2) * RT_SLOT;
}

/* descriptors and indices back to the state after WPDMA_RST_IDX */
static void
rings_reset(rt_rdata_t *rd)
{
	udi_ubit8_t *d, *va;
	udi_ubit32_t bus;
	int q, i;

	udi_memset(rd->g[0].va, 0, RT_GRANT);
	for (q = 0; q < RT_NTXQ; q++) {
		rd->ring[q].cur = rd->ring[q].next = rd->ring[q].queued = 0;
		for (i = 0; i < RT_TX_RING; i++) {
			rd->ring[q].slot[i] = 0xff;
			/* the chip owns nothing: DDONE set */
			put_le16(txd_va(rd, q, i) + RT2860_TXD_SDL0,
				 RT2860_TX_DDONE);
		}
	}
	for (i = 0; i < RT_RX_RING; i++) {
		d = rxd_va(rd, i);
		rx_mem(rd, i, &va, &bus);
		put_le32(d + RT2860_RXD_SDP0, bus);
		put_le16(d + RT2860_RXD_SDL0, RT_SLOT);
	}
	rd->rx_cur = 0;
	rd->rx_hw = 0;
	rd->rx_gen++;
	rd->kick_mask = 0;
	rd->kick_rx = FALSE;
}

/* the frame's fate to the client; frees its slot and PID */
static void
tx_complete(rt_rdata_t *rd, int s, udi_ubit8_t txs, udi_ubit8_t final_rate,
	    udi_ubit8_t retries, udi_ubit8_t flags)
{
	rt_slot_t *sl = &rd->slot[s];
	udi_x_wlan_tx_cb_t *cb = sl->cb;

	if (sl->pid != 0 && rd->pid_slot[sl->pid] == s + 1)
		rd->pid_slot[sl->pid] = 0;
	sl->cb = NULL;
	sl->pid = 0;
	cb->txs = txs;
	rate_set(&cb->final_rate, final_rate,
		 retries == 0xff ? 0 : (udi_ubit8_t)(retries + 1));
	cb->retries = retries;
	cb->ack_flags = flags;
	if (txs == UDI_X_WLAN_TXS_FAILED)
		rd->tx_fails++;
	udi_x_wlan_tx_ack(cb, UDI_OK);
}

static void
tx_ack_now(udi_x_wlan_tx_cb_t *cb, udi_status_t st)
{
	cb->txs = UDI_X_WLAN_TXS_DROPPED;
	rate_set(&cb->final_rate, 0, 0);
	cb->retries = 0xff;
	cb->ack_flags = 0;
	udi_x_wlan_tx_ack(cb, st);
}

/* everything queued or in flight comes back DROPPED with st (radio
   off: ABORTED; unbind: TERMINATED) */
static void
tx_drop_all(rt_rdata_t *rd, udi_status_t st)
{
	udi_x_wlan_tx_cb_t *cb;
	int s;

	for (s = 0; s < RT_NSLOT; s++)
		if (rd->slot[s].cb != NULL) {
			cb = rd->slot[s].cb;
			rd->slot[s].cb = NULL;
			rd->slot[s].pid = 0;
			tx_ack_now(cb, st);
		}
	udi_memset(rd->pid_slot, 0, sizeof rd->pid_slot);
	while (rd->n_pend > 0) {
		cb = rd->pend[rd->pend_head];
		rd->pend[rd->pend_head] = NULL;
		rd->pend_head = (udi_ubit8_t)((rd->pend_head + 1) % RT_NPEND);
		rd->n_pend--;
		tx_ack_now(cb, st);
	}
}

static udi_ubit8_t
pid_alloc(rt_rdata_t *rd, int s)
{
	int i, p;

	for (i = 0; i < 15; i++) {
		p = 1 + (rd->next_pid + i) % 15;
		if (rd->pid_slot[p] == 0) {
			rd->pid_slot[p] = (udi_ubit8_t)(s + 1);
			rd->next_pid = (udi_ubit8_t)p;	/* next: p + 1 */
			return (udi_ubit8_t)p;
		}
	}
	return 0;
}

/*
 * rt2860_tx: one frame into a free slot and descriptor of its ring.
 * FALSE when the ring or the slots are full (it stays queued).
 */
static udi_boolean_t
tx_put(rt_rdata_t *rd, udi_x_wlan_tx_cb_t *cb)
{
	udi_ubit32_t flags = cb->flags, bus;
	udi_ubit16_t phy, len = (udi_ubit16_t)cb->frame->buf_size;
	udi_ubit8_t q = cb->queue == UDI_X_WLAN_Q_MGMT ? RT_MGTQ : cb->queue;
	udi_ubit8_t *va, *txwi, *txd, pid, wcid, rf, rate;
	rt_ring_t *r = &rd->ring[q];
	int s;

	if (r->queued >= RT_TX_RING - 1)
		return FALSE;
	for (s = 0; s < RT_NSLOT; s++)
		if (rd->slot[s].cb == NULL)
			break;
	if (s == RT_NSLOT)
		return FALSE;
	rf = cb->rates[0].phy == UDI_X_WLAN_PHY_NONE ? 0 : cb->rates[0].rflags;
	rate = legacy_of(&cb->rates[0], rd);
	phy = rate_to_phy(rate, (rf & UDI_X_WLAN_RF_SHORT_PREAMBLE) != 0);
	pid = (flags & UDI_X_WLAN_TX_NO_ACK) ? 0 : pid_alloc(rd, s);
	wcid = (flags & UDI_X_WLAN_TX_HWCRYPT) ? cb->sta_slot : 0xff;

	slot_mem(rd, s, &va, &bus);
	txwi = va;
	udi_memset(txwi, 0, RT2860_TXWI_SIZE);
	if (flags & UDI_X_WLAN_TX_TIMESTAMP)
		txwi[RT2860_TXWI_FLAGS] |= RT2860_TX_TS;
	txwi[RT2860_TXWI_TXOP] = (rf & (UDI_X_WLAN_RF_RTS |
	    UDI_X_WLAN_RF_CTS)) ? RT2860_TX_TXOP_HT :
	    RT2860_TX_TXOP_BACKOFF;
	put_le16(txwi + RT2860_TXWI_PHY, phy);
	if (!(flags & UDI_X_WLAN_TX_NO_ACK))
		txwi[RT2860_TXWI_XFLAGS] |= RT2860_TX_ACK;
	if (flags & UDI_X_WLAN_TX_HW_SEQ)
		txwi[RT2860_TXWI_XFLAGS] |= RT2860_TX_NSEQ;
	txwi[RT2860_TXWI_WCID] = wcid;
	put_le16(txwi + RT2860_TXWI_LEN, (udi_ubit16_t)(len |
		 (udi_ubit16_t)pid << RT2860_TX_PID_SHIFT));
	udi_buf_read(cb->frame, 0, len, va + RT2860_TXWI_SIZE);

	/* one segment: TXWI + the whole frame */
	txd = txd_va(rd, q, r->cur);
	put_le32(txd + RT2860_TXD_SDP0, bus);
	put_le16(txd + RT2860_TXD_SDL1, 0);
	put_le32(txd + RT2860_TXD_SDP1, 0);
	txd[RT2860_TXD_FLAGS] = (udi_ubit8_t)((q < 4 ? RT2860_TX_QSEL_EDCA :
	    RT2860_TX_QSEL_MGMT) | ((flags & UDI_X_WLAN_TX_HWCRYPT) ? 0 :
	    RT2860_TX_WIV));
	/* SDL0 last: it hands the descriptor to the chip (DDONE clear) */
	put_le16(txd + RT2860_TXD_SDL0, (udi_ubit16_t)((RT2860_TXWI_SIZE +
		 len) | RT2860_TX_LS0));

	rd->slot[s].cb = cb;
	rd->slot[s].q = q;
	rd->slot[s].desc = r->cur;
	rd->slot[s].pid = pid;
	rd->slot[s].dma_done = 0;
	rd->slot[s].txs_known = 0;
	rd->slot[s].age = 0;
	rd->slot[s].rate = rate;
	r->slot[r->cur] = (udi_ubit8_t)s;
	r->cur = (udi_ubit8_t)((r->cur + 1) % RT_TX_RING);
	r->queued++;
	rd->kick_mask |= (udi_ubit8_t)(1 << q);
	rd->tx_frames++;
	return TRUE;
}

/* queued frames into the rings, in order, then the doorbells */
static void
tx_start(rt_rdata_t *rd)
{
	while (rd->n_pend > 0 && rd->radio_on) {
		if (!tx_put(rd, rd->pend[rd->pend_head]))
			break;
		rd->pend[rd->pend_head] = NULL;
		rd->pend_head = (udi_ubit8_t)((rd->pend_head + 1) % RT_NPEND);
		rd->n_pend--;
	}
	if (rd->kick_mask != 0)
		kick_run(rd);
}

static void
rt_tx_req(udi_x_wlan_tx_cb_t *cb)
{
	rt_rdata_t *rd = UDI_GCB(cb)->context;
	udi_size_t len = cb->frame != NULL ? cb->frame->buf_size : 0;
	udi_ubit8_t rate = legacy_of(&cb->rates[0], rd);

	if (rd->unbind_cb != NULL || rd->dmgmt_cb != NULL) {
		tx_ack_now(cb, UDI_STAT_TERMINATED);
		return;
	}
	if (!rd->radio_on) {
		tx_ack_now(cb, UDI_STAT_INVALID_STATE);
		return;
	}
	if (len < 10 || len > RT_MAX_FRAME) {
		tx_ack_now(cb, UDI_STAT_NOT_UNDERSTOOD);
		return;
	}
	if (cb->queue > UDI_X_WLAN_Q_MGMT || rate == 0 ||
	    rate_to_phy(rate, FALSE) == 0xffff || cb->vif_id != 0 ||
	    cb->link_id != 0 || (cb->flags & UDI_X_WLAN_TX_IV_SPACE) ||
	    ((cb->flags & UDI_X_WLAN_TX_HWCRYPT) && (cb->sta_slot == 0 ||
	     cb->sta_slot >= RT_NWCID || !rd->wcid_used[cb->sta_slot]))) {
		tx_ack_now(cb, UDI_STAT_NOT_SUPPORTED);
		return;
	}
	if (rd->n_pend == RT_NPEND) {
		tx_ack_now(cb, UDI_STAT_BUSY);	/* beyond max_req */
		return;
	}
	rd->pend[(rd->pend_head + rd->n_pend) % RT_NPEND] = cb;
	rd->n_pend++;
	tx_start(rd);
}

/* rt2860_tx_intr: descriptors the chip is done with, up to DTX_IDX */
static void
tx_reclaim(rt_rdata_t *rd, int q, udi_ubit32_t hw)
{
	rt_ring_t *r = &rd->ring[q];
	rt_slot_t *sl;
	int s;

	hw %= RT_TX_RING;
	while (r->queued > 0 && r->next != hw) {
		s = r->slot[r->next];
		r->slot[r->next] = 0xff;
		r->next = (udi_ubit8_t)((r->next + 1) % RT_TX_RING);
		r->queued--;
		if (s == 0xff)
			continue;
		sl = &rd->slot[s];
		sl->dma_done = 1;
		if (sl->cb == NULL)
			continue;
		if (sl->cb->flags & UDI_X_WLAN_TX_NO_ACK)
			tx_complete(rd, s, UDI_X_WLAN_TXS_SENT, sl->rate, 0, 0);
		else if (sl->pid == 0)
			tx_complete(rd, s, UDI_X_WLAN_TXS_UNKNOWN, 0, 0xff, 0);
		else if (sl->txs_known)
			tx_complete(rd, s, sl->cb->txs,
				    sl->cb->final_rate.mcs, sl->cb->retries,
				    sl->cb->ack_flags);
	}
}

/* rt2860_drain_stats_fifo: one TX status FIFO entry */
static void
tx_status(rt_rdata_t *rd, udi_ubit32_t stat)
{
	udi_ubit8_t pid = (stat >> RT2860_TXQ_PID_SHIFT) & 0xf, rate, req;
	udi_ubit16_t phy = (udi_ubit16_t)(stat >> RT2860_TXQ_MCS_SHIFT);
	udi_x_wlan_tx_cb_t *cb;
	rt_slot_t *sl;
	int s, a, b;

	if (!(stat & RT2860_TXQ_VLD) || pid == 0 || rd->pid_slot[pid] == 0)
		return;
	s = rd->pid_slot[pid] - 1;
	sl = &rd->slot[s];
	if (sl->cb == NULL || sl->pid != pid || sl->txs_known)
		return;
	cb = sl->cb;
	rate = phy_to_rate(phy);
	req = sl->rate;
	cb->txs = (stat & RT2860_TXQ_OK) ? UDI_X_WLAN_TXS_ACKED :
	    UDI_X_WLAN_TXS_FAILED;
	rate_set(&cb->final_rate, rate, 1);
	cb->retries = 0;
	cb->ack_flags = 0;
	if (rate != req) {
		/* fell back: at least one retry per step down */
		for (a = 0; a < UDI_X_WLAN_N_LEGACY && rt_legacy[a] != req;
		     a++)
			;
		for (b = 0; b < UDI_X_WLAN_N_LEGACY && rt_legacy[b] != rate;
		     b++)
			;
		cb->retries = (udi_ubit8_t)(a > b ? a - b : 1);
		cb->ack_flags = UDI_X_WLAN_TXA_RETRIES_EST;
	} else if (!(stat & RT2860_TXQ_OK)) {
		cb->retries = 0xff;
	}
	sl->txs_known = 1;
	if (sl->dma_done)
		tx_complete(rd, s, cb->txs, cb->final_rate.mcs, cb->retries,
			    cb->ack_flags);
}

/* ---- SVC and KICK engines ------------------------------------------------- */

static void
kick_done(rt_rdata_t *rd, udi_status_t st)
{
	(void)st;
	if (rd->kick_again || rd->kick_mask != 0 || rd->kick_rx) {
		rd->kick_again = FALSE;
		kick_run(rd);
	}
}

/* write the TX CPU indices and the RX CPU index that changed */
static void
kick_run(rt_rdata_t *rd)
{
	rt_eng_t *e = &rd->eng[ENG_KICK];
	int q;

	if (e->busy) {
		rd->kick_again = TRUE;
		return;
	}
	if (!rd->radio_on || (rd->kick_mask == 0 && !rd->kick_rx))
		return;
	s_begin(e);
	for (q = 0; q < RT_NTXQ; q++)
		if (rd->kick_mask & (1 << q))
			W32(e, RT2860_TX_CTX_IDX(q), rd->ring[q].cur);
	if (rd->kick_rx)
		W32(e, RT2860_RX_CALC_IDX,
		    (rd->rx_cur + RT_RX_RING - 1) % RT_RX_RING);
	rd->kick_mask = 0;
	rd->kick_rx = FALSE;
	eng_run(e, 0, kick_done);
}

static void
svc_done(rt_rdata_t *rd, udi_status_t st)
{
	rt_eng_t *e = &rd->eng[ENG_SVC];
	int q, i;

	if (st != UDI_OK || !rd->radio_on) {
		rd->svc_again = FALSE;
		return;
	}
	/* status first: a report may arrive before its descriptor is
	 * seen done (both are kept) */
	for (i = 0; i < RT_NSTAT; i++)
		tx_status(rd, s_val(e, (udi_ubit16_t)(1 + RT_NTXQ + i)));
	for (q = 0; q < RT_NTXQ; q++)
		tx_reclaim(rd, q, s_val(e, (udi_ubit16_t)(1 + q)));
	rd->rx_hw = (udi_ubit8_t)((s_val(e, 0) & 0xfff) % RT_RX_RING);
	tx_start(rd);
	rx_next(rd);
	if (rd->svc_again) {
		rd->svc_again = FALSE;
		svc_kick(rd);
	}
}

/* read the RX and TX DMA indices and drain the TX status FIFO */
static void
svc_kick(rt_rdata_t *rd)
{
	rt_eng_t *e = &rd->eng[ENG_SVC];
	int q, i;

	if (!rd->radio_on)
		return;
	if (e->busy) {
		rd->svc_again = TRUE;
		return;
	}
	s_begin(e);
	R32(e, RT2860_FS_DRX_IDX);			/* entry 0 */
	for (q = 0; q < RT_NTXQ; q++)
		R32(e, RT2860_TX_DTX_IDX(q));		/* 1..6 */
	for (i = 0; i < RT_NSTAT; i++)
		R32(e, RT2860_TX_STAT_FIFO);		/* 7.. */
	eng_run(e, 0, svc_done);
}

/* ---- RX (rt2860_rx_intr) ----------------------------------------------------- */

/* 802.11 header length of the frame at p (len bytes available) */
static udi_size_t
hdrlen_of(const udi_ubit8_t *p, udi_size_t len)
{
	udi_ubit8_t type = p[0] & 0x0c, sub = p[0] & 0xf0;
	udi_size_t h;

	if (len < 2)
		return len;
	if (type == 0x04) {			/* control */
		if (sub == 0xc0 || sub == 0xd0)	/* CTS, ACK */
			h = 10;
		else
			h = 16;
	} else if (type == 0x08) {		/* data */
		h = (p[1] & 0x03) == 0x03 ? 30 : 24;
		if (sub & 0x80)			/* QoS */
			h += 2;
		if ((sub & 0x80) && (p[1] & 0x80))	/* +HTC */
			h += 4;
	} else
		h = 24;
	return h > len ? len : h;
}

static void rx_buf_done(udi_cb_t *gcb, udi_buf_t *new_buf);

/* the descriptor is the chip's again */
static void
rx_recycle(rt_rdata_t *rd)
{
	udi_ubit8_t *d = rxd_va(rd, rd->rx_cur);

	put_le16(d + RT2860_RXD_SDL0, RT_SLOT);	/* DDONE clear */
	put_le32(d + RT2860_RXD_FLAGS, 0);
	rd->rx_cur = (udi_ubit8_t)((rd->rx_cur + 1) % RT_RX_RING);
	rd->kick_rx = TRUE;
}

/* the next received frame, if any and if a CB is free */
static void
rx_next(rt_rdata_t *rd)
{
	udi_ubit8_t *d, *va, *rxwi, *f;
	udi_ubit32_t flags, bus;
	udi_ubit16_t phy, sdl0;
	udi_size_t len, h;
	udi_x_wlan_rx_cb_t *cb;
	int ant, i;
	udi_ubit8_t best;

	while (!rd->rx_busy && rd->radio_on && rd->rx_cur != rd->rx_hw) {
		d = rxd_va(rd, rd->rx_cur);
		sdl0 = get_le16(d + RT2860_RXD_SDL0);
		if (!(sdl0 & RT2860_RX_DDONE))
			break;		/* should not happen */
		flags = get_le32(d + RT2860_RXD_FLAGS);
		rx_mem(rd, rd->rx_cur, &va, &bus);
		rxwi = va;
		len = get_le16(rxwi + RT2860_RXWI_LEN) & 0xfff;
		if ((flags & RT2860_RX_CRCERR) &&
		    !(rd->rxf & UDI_X_WLAN_RXF_FCS_FAIL)) {
			rd->rx_errors++;
			rx_recycle(rd);
			continue;
		}
		if ((flags & RT2860_RX_ICVERR) || len < 10 ||
		    len + RT2860_RXWI_SIZE + 2 > RT_SLOT) {
			rd->rx_errors++;
			rx_recycle(rd);
			continue;
		}
		if (rd->n_rx_free == 0)
			break;		/* the client holds every CB */
		cb = rd->rx_free[--rd->n_rx_free];
		rd->rx_free[rd->n_rx_free] = NULL;

		f = rxwi + RT2860_RXWI_SIZE;
		if (flags & RT2860_RX_L2PAD) {
			/* HW inserted 2 padding bytes after the header */
			h = hdrlen_of(f, len);
			for (i = (int)h - 1; i >= 0; i--)
				f[i + 2] = f[i];
			f += 2;
		}
		/* the chain with the highest RSSI */
		ant = 0;
		if (rd->nrxchains > 1 && rxwi[RT2860_RXWI_RSSI + 1] >
		    rxwi[RT2860_RXWI_RSSI])
			ant = 1;
		if (rd->nrxchains > 2 && rxwi[RT2860_RXWI_RSSI + 2] >
		    rxwi[RT2860_RXWI_RSSI + ant])
			ant = 2;
		best = rxwi[RT2860_RXWI_RSSI + ant];
		cb->rssi = rssi2dbm(rd, best, ant);
		for (i = 0; i < 4; i++)
			cb->rssi_chain[i] = i < rd->nrxchains && i < 3 ?
			    rssi2dbm(rd, rxwi[RT2860_RXWI_RSSI + i], i) :
			    UDI_X_WLAN_RSSI_NONE;
		cb->noise = UDI_X_WLAN_RSSI_NONE;
		phy = get_le16(rxwi + RT2860_RXWI_PHY);
		phy_to_rec(phy, &cb->rate);
		cb->freq = chan_to_freq(rd->chan);
		cb->band = rd->chan > 14 ? UDI_X_WLAN_BAND_5GHZ :
		    UDI_X_WLAN_BAND_2GHZ;
		cb->tsf_lo = cb->tsf_hi = 0;	/* no RX TSF in the RXWI */
		cb->time.sec = cb->time.nsec = 0;	/* unknown (1.6) */
		cb->ampdu_ref = 0;
		cb->vif_id = 0;
		cb->link_id = 0;
		cb->reserved[0] = cb->reserved[1] = cb->reserved[2] = 0;
		cb->sta_slot = rxwi[RT2860_RXWI_WCID] < RT_NWCID ?
		    rxwi[RT2860_RXWI_WCID] : UDI_X_WLAN_NO_SLOT;
		cb->key_idx = rxwi[RT2860_RXWI_KEYIDX] & 3;
		cb->flags = 0;
		if (flags & RT2860_RX_DEC)
			cb->flags |= UDI_X_WLAN_RX_DECRYPTED;
		if (flags & RT2860_RX_MICERR)
			cb->flags |= UDI_X_WLAN_RX_MIC_FAIL;
		if (flags & RT2860_RX_CRCERR)
			cb->flags |= UDI_X_WLAN_RX_FCS_ERR;
		if (flags & RT2860_RX_AMPDU)
			cb->flags |= UDI_X_WLAN_RX_AMPDU;
		if (flags & RT2860_RX_MYBSS)
			cb->flags |= UDI_X_WLAN_RX_MYBSS;
		if (flags & RT2860_RX_UC2ME)
			cb->flags |= UDI_X_WLAN_RX_TO_ME;
		if (cb->frame != NULL) {
			udi_buf_free(cb->frame);
			cb->frame = NULL;
		}
		rd->rx_busy = TRUE;
		rd->rx_cb = cb;
		rd->rx_cb_gen = rd->rx_gen;
		UDI_BUF_ALLOC(rx_buf_done, UDI_GCB(cb), f, len, rd->buf_path);
		return;
	}
	if (rd->kick_rx)
		kick_run(rd);
}

static void
rx_buf_done(udi_cb_t *gcb, udi_buf_t *new_buf)
{
	rt_rdata_t *rd = gcb->context;
	udi_x_wlan_rx_cb_t *cb = rd->rx_cb;

	rd->rx_busy = FALSE;
	rd->rx_cb = NULL;
	if (rd->rx_cb_gen != rd->rx_gen) {
		/* the rings were reset meanwhile: the frame is stale */
		udi_buf_free(new_buf);
		cb->frame = NULL;
		rd->rx_free[rd->n_rx_free++] = cb;
		rx_next(rd);
		return;
	}
	rx_recycle(rd);
	cb->frame = new_buf;
	rd->rx_frames++;
	udi_x_wlan_rx_ind(cb);
	rx_next(rd);
}

static void
rt_rx_res(udi_x_wlan_rx_cb_t *cb)
{
	rt_rdata_t *rd = UDI_GCB(cb)->context;

	if (cb->frame != NULL) {
		udi_buf_free(cb->frame);
		cb->frame = NULL;
	}
	if (rd->unbind_cb != NULL || rd->dmgmt_cb != NULL) {
		udi_cb_free(UDI_GCB(cb));
		rd->n_rx_cbs--;
		return;
	}
	rd->rx_free[rd->n_rx_free++] = cb;
	rx_next(rd);
}

/* ---- interrupts and the tick ------------------------------------------------- */

static void
rt_intr_event_ind(udi_intr_event_cb_t *cb, udi_ubit8_t flags)
{
	rt_rdata_t *rd = UDI_GCB(cb)->context;
	udi_ubit16_t r = cb->intr_result;

	(void)flags;
	rd->intr_events++;
	if (rd->radio_on) {
		if (r & (RT2860_RX_DONE_INT | RT2860_TX_DONE_INT0 |
			 RT2860_TX_DONE_INT1 | RT2860_TX_DONE_INT2 |
			 RT2860_TX_DONE_INT3 | RT2860_TX_DONE_INT4 |
			 RT2860_TX_DONE_INT5 | RT2860_MAC_INT_2 |
			 RT2860_TX_RX_COHERENT))
			svc_kick(rd);
		if ((r & RT2860_MAC_INT_0) && rd->ev_cb != NULL &&
		    (rd->tsf_mode == UDI_X_WLAN_MODE_AP ||
		     rd->tsf_mode == UDI_X_WLAN_MODE_IBSS)) {
			udi_x_wlan_event_cb_t *ev = rd->ev_cb;

			rd->ev_cb = NULL;
			ev->event = UDI_X_WLAN_EV_TBTT;
			ev->arg0 = ev->arg1 = 0;
			ev->data = NULL;
			ev->time.sec = ev->time.nsec = 0;
			ev->flags = 0;
			ev->vif_id = 0;
			udi_memset(ev->reserved, 0, sizeof ev->reserved);
			udi_x_wlan_event_ind(ev);
		}
	}
	udi_intr_event_rdy(cb);
}

static void
rt_intr_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

/* the safety net: TX status timeouts, and a service pass */
static void
rt_tick(void *context, udi_ubit32_t nmissed)
{
	rt_rdata_t *rd = context;
	rt_slot_t *sl;
	int s;

	(void)nmissed;
	if (!rd->radio_on)
		return;
	for (s = 0; s < RT_NSLOT; s++) {
		sl = &rd->slot[s];
		if (sl->cb == NULL || !sl->dma_done || sl->txs_known)
			continue;
		if (++sl->age >= RT_TXS_TICKS)
			tx_complete(rd, s, UDI_X_WLAN_TXS_UNKNOWN, 0, 0xff, 0);
	}
	svc_kick(rd);
}

static void
rt_event_res(udi_x_wlan_event_cb_t *cb)
{
	rt_rdata_t *rd = UDI_GCB(cb)->context;

	if (rd->unbind_cb != NULL || rd->dmgmt_cb != NULL) {
		udi_cb_free(UDI_GCB(cb));
		return;
	}
	rd->ev_cb = cb;
}

/* ---- udi_x_wlan provider: bind, firmware, control ----------------------------- */

static void
rt_wlan_channel_event_ind(udi_channel_event_cb_t *cb)
{
	rt_rdata_t *rd = UDI_GCB(cb)->context;

	if (cb->event == UDI_CHANNEL_BOUND)
		rd->wlan_ch = UDI_GCB(cb)->channel;
	udi_channel_event_complete(cb, UDI_OK);
}

static void
wlan_bind_fail(rt_rdata_t *rd, udi_status_t st)
{
	udi_x_wlan_bind_cb_t *cb = rd->wbind;

	rd->wbind = NULL;
	udi_x_wlan_bind_ack(cb, st);
}

static void
wlan_bind_ack(rt_rdata_t *rd)
{
	udi_x_wlan_bind_cb_t *cb = rd->wbind;
	int i, n = 0;
	udi_boolean_t dual = rd->rf_rev == RT2860_RF_2750 ||
	    rd->rf_rev == RT2860_RF_2850;

	rd->wbind = NULL;
	cb->meta_version = UDI_X_WLAN_VERSION_CURRENT;
	cb->max_req = RT_NCTRLQ;	/* ctrl queue; tx queues RT_NPEND */
	cb->n_ind = RT_NRXCB + 1;	/* rx window + the event cb */
	cb->instance_flags = 0;		/* mini PCIe: not hot-pluggable, so
					   no GONE; no wake source */
	cb->ext = NULL;
	udi_memset(cb->chan_5ghz, 0, sizeof cb->chan_5ghz);
	if (dual)
		for (i = 14; i < (int)NELEM(rt2860_rf2850) &&
		     n < (int)sizeof cb->chan_5ghz - 1; i++)
			cb->chan_5ghz[n++] = rt2860_rf2850[i].chan;
	udi_memset(cb->mac_addr, 0, sizeof cb->mac_addr);
	udi_memcpy(cb->mac_addr, rd->myaddr, 6);
	cb->caps = UDI_X_WLAN_CAP_SHORT_PREAMBLE | UDI_X_WLAN_CAP_SHORT_SLOT |
	    (rd->rfswitch ? UDI_X_WLAN_CAP_RFKILL : 0);
	cb->offload = UDI_X_WLAN_OFF_HW_SEQ | UDI_X_WLAN_OFF_CRYPT_TX |
	    UDI_X_WLAN_OFF_CRYPT_RX | UDI_X_WLAN_OFF_TKIP_MIC |
	    UDI_X_WLAN_OFF_RATE_FALLBACK | UDI_X_WLAN_OFF_TX_STATUS |
	    UDI_X_WLAN_OFF_TIMESTAMP | UDI_X_WLAN_OFF_BEACON |
	    UDI_X_WLAN_OFF_TSF;
	cb->ciphers = 1 << UDI_X_WLAN_CIPHER_WEP40 |
	    1 << UDI_X_WLAN_CIPHER_WEP104 | 1 << UDI_X_WLAN_CIPHER_TKIP |
	    1 << UDI_X_WLAN_CIPHER_CCMP;
	cb->hw_rev = (udi_ubit32_t)rd->mac_ver << 16 | rd->mac_rev;
	cb->chan_2ghz = 0x7ffe;			/* channels 1..14 */
	cb->rates_2ghz = UDI_X_WLAN_RATES_CCK | UDI_X_WLAN_RATES_OFDM;
	cb->rates_5ghz = dual ? UDI_X_WLAN_RATES_OFDM : 0;
	cb->ht_mcs_rx = 0;
	cb->ht_mcs_tx = 0;
	cb->max_frame = RT_MAX_FRAME;
	cb->vendor_id = 0x1814;
	cb->device_id = 0;
	cb->bands = UDI_X_WLAN_BAND_2GHZ | (dual ? UDI_X_WLAN_BAND_5GHZ : 0);
	cb->modes = UDI_X_WLAN_MODE_STA | UDI_X_WLAN_MODE_IBSS |
	    UDI_X_WLAN_MODE_AP | UDI_X_WLAN_MODE_MONITOR;
	cb->n_tx_chains = rd->ntxchains;
	cb->n_rx_chains = rd->nrxchains;
	cb->n_sta_slots = RT_NWCID - 1;
	cb->n_group_keys = 4;
	cb->max_tx_power = 0;
	cb->tx_queues = 5;
	cb->max_beacon = RT_BCN_MAX;
	cb->n_vifs = 1;
	udi_memset(cb->reserved, 0, sizeof cb->reserved);
	rd->bound = TRUE;
	udi_x_wlan_bind_ack(cb, UDI_OK);
}

static void
wlan_cb_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rt_rdata_t *rd = gcb->context;

	new_cb->context = rd;
	if (rd->n_rx_cbs < RT_NRXCB) {
		udi_x_wlan_rx_cb_t *rx = UDI_MCB(new_cb, udi_x_wlan_rx_cb_t);

		rx->frame = NULL;
		rd->rx_free[rd->n_rx_free++] = rx;
		if (++rd->n_rx_cbs < RT_NRXCB) {
			udi_cb_alloc(wlan_cb_got, gcb, RT_CB_RX, rd->wlan_ch);
			return;
		}
		udi_cb_alloc(wlan_cb_got, gcb, RT_CB_EVENT, rd->wlan_ch);
		return;
	}
	if (rd->ev_cb == NULL) {
		rd->ev_cb = UDI_MCB(new_cb, udi_x_wlan_event_cb_t);
		udi_cb_alloc(wlan_cb_got, gcb, RT_CB_FW, rd->wlan_ch);
		return;
	}
	rd->fw_cb = UDI_MCB(new_cb, udi_x_wlan_fw_cb_t);
	wlan_bind_fw(rd);
}

static void
fw_mem_got(udi_cb_t *gcb, void *mem)
{
	rt_rdata_t *rd = gcb->context;
	udi_x_wlan_fw_cb_t *f = rd->fw_cb;

	rd->fw_mem = mem;
	udi_memset(f->name, 0, sizeof f->name);
	udi_strcpy((char *)f->name, RT_FW_NAME);
	f->image = NULL;
	f->max_len = RT_FW_MAX;
	udi_x_wlan_fw_req(f);
}

/* the firmware: asked for once per bind, kept until unbind */
static void
wlan_bind_fw(rt_rdata_t *rd)
{
	if (rd->fw_mem != NULL) {
		wlan_bind_ack(rd);
		return;
	}
	udi_mem_alloc(fw_mem_got, UDI_GCB(rd->fw_cb), 16 + RT_FW_MAX, 0);
}

static void
rt_fw_ack(udi_x_wlan_fw_cb_t *cb, udi_status_t status)
{
	rt_rdata_t *rd = UDI_GCB(cb)->context;
	udi_ubit32_t *w = (udi_ubit32_t *)(void *)(rd->fw_mem + 16);
	udi_size_t len = cb->image != NULL ? cb->image->buf_size : 0, i;

	rd->fw_cb = cb;
	if (status == UDI_OK && (len == 0 || len > RT_FW_MAX || len % 4)) {
		udi_debug_printf("rt2800: %s: %d bytes, want 4..%d in dwords\n",
				 RT_FW_NAME, (int)len, RT_FW_MAX);
		status = UDI_STAT_NOT_UNDERSTOOD;
	}
	if (status != UDI_OK) {
		if (cb->image != NULL)
			udi_buf_free(cb->image);
		cb->image = NULL;
		udi_mem_free(rd->fw_mem);
		rd->fw_mem = NULL;
		wlan_bind_fail(rd, status);
		return;
	}
	udi_buf_read(cb->image, 0, len, rd->fw_mem + 16);
	udi_buf_free(cb->image);
	cb->image = NULL;
	/* the file's bytes as host-order dwords, low byte first */
	for (i = 0; i < len / 4; i++)
		w[i] = get_le32(rd->fw_mem + 16 + 4 * i);
	((udi_ubit32_t *)(void *)rd->fw_mem)[0] = (udi_ubit32_t)(len / 4);
	rd->fw_len = (udi_ubit32_t)len;
	udi_debug_printf("rt2800: firmware %s, %d bytes\n", RT_FW_NAME,
			 (int)len);
	wlan_bind_ack(rd);
}

static void
rt_wlan_bind_req(udi_x_wlan_bind_cb_t *cb)
{
	rt_rdata_t *rd = UDI_GCB(cb)->context;

	if (cb->meta_version != UDI_X_WLAN_VERSION_CURRENT) {
		udi_debug_printf("rt2800: client speaks udi_x_wlan 0x%x, "
				 "not 0x%x\n", (int)cb->meta_version,
				 UDI_X_WLAN_VERSION_CURRENT);
		udi_x_wlan_bind_ack(cb, UDI_STAT_ATTR_MISMATCH);
		return;
	}
	if (rd->wbind != NULL || rd->bound) {
		udi_x_wlan_bind_ack(cb, UDI_STAT_INVALID_STATE);
		return;
	}
	rd->wbind = cb;
	rd->wlan_ch = UDI_GCB(cb)->channel;
	if (rd->n_rx_cbs == 0) {
		udi_cb_alloc(wlan_cb_got, UDI_GCB(cb), RT_CB_RX, rd->wlan_ch);
		return;
	}
	wlan_bind_fw(rd);
}

static void
wlan_unbind_finish(rt_rdata_t *rd)
{
	udi_x_wlan_bind_cb_t *cb = rd->unbind_cb;

	while (rd->n_rx_free > 0) {
		udi_cb_free(UDI_GCB(rd->rx_free[--rd->n_rx_free]));
		rd->rx_free[rd->n_rx_free] = NULL;
		rd->n_rx_cbs--;
	}
	if (rd->ev_cb != NULL) {
		udi_cb_free(UDI_GCB(rd->ev_cb));
		rd->ev_cb = NULL;
	}
	if (rd->fw_cb != NULL) {
		udi_cb_free(UDI_GCB(rd->fw_cb));
		rd->fw_cb = NULL;
	}
	if (rd->fw_mem != NULL) {
		udi_mem_free(rd->fw_mem);
		rd->fw_mem = NULL;
	}
	rd->bound = FALSE;
	rd->unbind_cb = NULL;
	udi_x_wlan_unbind_ack(cb);
}

/*
 * The client's unbind: after the op in progress, queued ctrl ops are
 * refused, the radio goes off (ctrl_sched), then the channel's CBs and
 * the firmware copy are freed and unbind_ack sent.
 */
static void
rt_wlan_unbind_req(udi_x_wlan_bind_cb_t *cb)
{
	rt_rdata_t *rd = UDI_GCB(cb)->context;

	rd->unbind_cb = cb;
	ctrl_sched(rd);
}

static void
rt_wlan_ctrl_req(udi_x_wlan_ctrl_cb_t *cb)
{
	rt_rdata_t *rd = UDI_GCB(cb)->context;

	if (!rd->bound || rd->dmgmt_cb != NULL) {
		udi_x_wlan_ctrl_ack(cb, UDI_STAT_INVALID_STATE);
		return;
	}
	if (rd->unbind_cb != NULL) {
		udi_x_wlan_ctrl_ack(cb, UDI_STAT_TERMINATED);
		return;
	}
	if (rd->n_ctrlq == RT_NCTRLQ) {
		udi_x_wlan_ctrl_ack(cb, UDI_STAT_BUSY);	/* beyond max_req */
		return;
	}
	rd->ctrlq[rd->n_ctrlq++] = cb;
	ctrl_sched(rd);
}

/* ---- management --------------------------------------------------------------- */

static void
attr32(udi_instance_attr_list_t *a, const char *name, udi_ubit32_t v)
{
	udi_strcpy(a->attr_name, name);
	UDI_ATTR32_SET(a->attr_value, v);
	a->attr_length = sizeof (udi_ubit32_t);
	a->attr_type = UDI_ATTR_UBIT32;
}

static void
attrstr(udi_instance_attr_list_t *a, const char *name, const char *v)
{
	udi_strcpy(a->attr_name, name);
	udi_strcpy((char *)a->attr_value, v);
	a->attr_length = (udi_ubit8_t)(udi_strlen(v) + 1);
	a->attr_type = UDI_ATTR_STRING;
}

static void
rt_enumerate_req(udi_enumerate_cb_t *cb, udi_ubit8_t level)
{
	rt_rdata_t *rd = UDI_GCB(cb)->context;
	udi_instance_attr_list_t *a = cb->attr_list;

	switch (level) {
	case UDI_ENUMERATE_START:
	case UDI_ENUMERATE_START_RESCAN:
		attr32(a++, "wlan_hw_rev",
		       (udi_ubit32_t)rd->mac_ver << 16 | rd->mac_rev);
		attrstr(a++, "identifier", "rt2860");
		attrstr(a++, "address_locator", "0");
		cb->attr_valid_length = (udi_ubit8_t)(a - cb->attr_list);
		cb->child_ID = 0;
		udi_enumerate_ack(cb, UDI_ENUMERATE_OK, RT_OPS_WLAN);
		return;
	case UDI_ENUMERATE_NEXT:
		udi_enumerate_ack(cb, UDI_ENUMERATE_DONE, 0);
		return;
	case UDI_ENUMERATE_RELEASE:
		udi_enumerate_ack(cb, UDI_ENUMERATE_RELEASED, 0);
		return;
	default:
		udi_enumerate_ack(cb, UDI_ENUMERATE_FAILED, 0);
		return;
	}
}

static void
rt_usage_ind(udi_usage_cb_t *cb, udi_ubit8_t resource_level)
{
	(void)resource_level;
	udi_usage_res(cb);
}

/*
 * devmgmt UNBIND (the parent goes away): radio off, interrupt detach,
 * then every resource the region holds is released before the ack.
 */
static void
shutdown_detached(rt_rdata_t *rd)
{
	udi_mgmt_cb_t *m = rd->dmgmt_cb;
	int i;

	for (i = 0; i < RT_NGRANT; i++)
		if (rd->g[i].dmah != UDI_NULL_DMA_HANDLE) {
			udi_dma_free(rd->g[i].dmah);
			rd->g[i].dmah = UDI_NULL_DMA_HANDLE;
			rd->g[i].va = NULL;
		}
	if (rd->constraints != UDI_NULL_DMA_CONSTRAINTS) {
		udi_dma_constraints_free(rd->constraints);
		rd->constraints = UDI_NULL_DMA_CONSTRAINTS;
	}
	udi_pio_unmap(rd->vm);
	udi_pio_unmap(rd->isr);
	udi_pio_unmap(rd->ee);
	udi_pio_unmap(rd->fw);
	udi_pio_unmap(rd->cfg);
	rd->vm = rd->isr = rd->ee = rd->fw = rd->cfg = UDI_NULL_PIO_HANDLE;
	for (i = 0; i < ENG_NSCRIPT; i++)
		if (rd->eng[i].mem != NULL) {
			udi_mem_free(rd->eng[i].mem);
			rd->eng[i].mem = NULL;
		}
	if (rd->fw_mem != NULL) {
		udi_mem_free(rd->fw_mem);
		rd->fw_mem = NULL;
	}
	udi_buf_path_free(rd->buf_path);
	rd->buf_path = UDI_NULL_BUF_PATH;
	rd->dmgmt_cb = NULL;
	udi_devmgmt_ack(m, 0, UDI_OK);
}

static void
rt_intr_detach_ack(udi_intr_detach_cb_t *cb)
{
	rt_rdata_t *rd = UDI_GCB(cb)->context;

	udi_cb_free(UDI_GCB(cb));
	shutdown_detached(rd);
}

static void
detach_cb_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	udi_intr_detach_cb_t *d = UDI_MCB(new_cb, udi_intr_detach_cb_t);

	(void)gcb;
	d->interrupt_idx = 0;
	udi_intr_detach_req(d);
}

static void
shutdown_step(rt_rdata_t *rd, udi_status_t st)
{
	rt_eng_t *e = &rd->eng[ENG_CTRL];

	switch (rd->cstep++) {
	case 0:
		udi_timer_cancel(rd->eng[ENG_TICK].gcb);
		/* rt2860_stop, and interrupts off */
		rd->radio_on = FALSE;
		s_begin(e);
		W32(e, RT2860_INT_MASK, 0);
		W32(e, RT2860_MAC_SYS_CTRL, RT2860_BBP_HRST | RT2860_MAC_SRST);
		W32(e, RT2860_MAC_SYS_CTRL, 0);
		RMW(e, RT2860_WPDMA_GLO_CFG, 0xff0, 0);
		eng_run(e, 50, ctrl_done);
		return;
	default:
		(void)st;
		if (rd->eng[ENG_SVC].busy || rd->eng[ENG_KICK].busy) {
			/* a service script still running: let it end */
			rd->cstep = 1;
			s_begin(e);
			WAIT(e, 1);
			eng_run(e, 0, ctrl_done);
			return;
		}
		rd->cop = C_NONE;
		tx_drop_all(rd, UDI_STAT_TERMINATED);
		while (rd->n_ctrlq > 0)
			ctrl_ack_head(rd, UDI_STAT_TERMINATED);
		if (rd->intr_attached) {
			rd->intr_attached = FALSE;
			udi_cb_alloc(detach_cb_got, e->gcb, RT_CB_INTR_DETACH,
				     rd->bind_gcb->channel);
			return;
		}
		shutdown_detached(rd);
		return;
	}
}

static void
rt_devmgmt_req(udi_mgmt_cb_t *cb, udi_ubit8_t mgmt_op, udi_ubit8_t parent_id)
{
	rt_rdata_t *rd = UDI_GCB(cb)->context;

	(void)parent_id;
	if (mgmt_op == UDI_DMGMT_PREPARE_TO_SUSPEND ||
	    mgmt_op == UDI_DMGMT_SUSPEND) {
		/* udi_x_wlan.h "Power": no suspend yet (DMA, interrupts and
		   timers would keep running); as udi_usbd and the HCs */
		udi_devmgmt_ack(cb, 0, UDI_STAT_NOT_SUPPORTED);
		return;
	}
	if (mgmt_op != UDI_DMGMT_UNBIND || rd->vm == UDI_NULL_PIO_HANDLE ||
	    rd->dmgmt_cb != NULL) {
		udi_devmgmt_ack(cb, 0, UDI_OK);
		return;
	}
	rd->dmgmt_cb = cb;
	ctrl_sched(rd);
}

static void
rt_final_cleanup_req(udi_mgmt_cb_t *cb)
{
	udi_final_cleanup_ack(cb);
}

/* ---- parent (bus) bind ------------------------------------------------------- */

static void bind_gcb_got(udi_cb_t *gcb, udi_cb_t *new_cb);
static void bind_mem_got(udi_cb_t *gcb, void *mem);
static void bind_path_got(udi_cb_t *gcb, udi_buf_path_t path);
static void bind_pio_got(udi_cb_t *gcb, udi_pio_handle_t h);
static void bind_constraints(udi_cb_t *gcb, udi_dma_constraints_t c,
			     udi_status_t st);
static void bind_dma_got(udi_cb_t *gcb, udi_dma_handle_t h, void *mem,
			 udi_size_t gap, udi_boolean_t single,
			 udi_scgth_t *sg, udi_boolean_t must_swap);
static void bind_intr_channel(udi_cb_t *gcb, udi_channel_t ch);
static void bind_intr_attach(udi_cb_t *gcb, udi_cb_t *new_cb);
static void bind_event_cb(udi_cb_t *gcb, udi_cb_t *new_cb);

static void
bind_fail(rt_rdata_t *rd, udi_status_t st)
{
	udi_channel_event_complete(UDI_MCB(rd->active_cb,
				   udi_channel_event_cb_t), st);
}

static void
rt_bus_channel_event_ind(udi_channel_event_cb_t *cb)
{
	rt_rdata_t *rd = UDI_GCB(cb)->context;

	switch (cb->event) {
	case UDI_CHANNEL_BOUND:
		rd->active_cb = UDI_GCB(cb);
		udi_bus_bind_req(UDI_MCB(cb->params.parent_bound.bind_cb,
					 udi_bus_bind_cb_t));
		break;
	default:
		udi_channel_event_complete(cb, UDI_OK);
		break;
	}
}

static void
rt_bus_bind_ack(udi_bus_bind_cb_t *cb, udi_dma_constraints_t constraints,
		udi_ubit8_t endianness, udi_status_t st)
{
	rt_rdata_t *rd = UDI_GCB(cb)->context;
	int i;

	(void)endianness;
	if (st != UDI_OK) {
		bind_fail(rd, st);
		return;
	}
	rd->bind_gcb = UDI_GCB(cb);
	rd->constraints = constraints;
	rd->opmode = UDI_X_WLAN_MODE_STA;
	rd->chan = 1;
	for (i = 0; i < 4; i++) {
		/* 802.11 defaults (BE, BK, VI, VO), as net80211 sets them
		 * for 11g before association */
		rd->edca[i].aifsn = (udi_ubit8_t)(i == 1 ? 7 : i == 0 ? 3 : 2);
		rd->edca[i].ecwmin = (udi_ubit8_t)(i == 2 ? 3 : i == 3 ? 2 : 4);
		rd->edca[i].ecwmax = (udi_ubit8_t)(i == 2 ? 4 : i == 3 ? 3 :
						   10);
		rd->edca[i].txop = (udi_ubit16_t)(i == 2 ? 94 : i == 3 ? 47 :
						  0);
	}
	rd->init_i = 0;
	udi_cb_alloc(bind_gcb_got, rd->bind_gcb, RT_CB_GCB, UDI_NULL_CHANNEL);
}

static void
bind_gcb_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rt_rdata_t *rd = gcb->context;

	new_cb->context = rd;
	rd->eng[rd->init_i].gcb = new_cb;
	if (++rd->init_i < ENG_N) {
		udi_cb_alloc(bind_gcb_got, gcb, RT_CB_GCB, UDI_NULL_CHANNEL);
		return;
	}
	udi_buf_path_alloc(bind_path_got, gcb);
}

static void
bind_path_got(udi_cb_t *gcb, udi_buf_path_t path)
{
	rt_rdata_t *rd = gcb->context;

	rd->buf_path = path;
	rd->init_i = 0;
	udi_mem_alloc(bind_mem_got, gcb, VM_MEMSIZE, UDI_MEM_MOVABLE);
}

static void
bind_mem_got(udi_cb_t *gcb, void *mem)
{
	rt_rdata_t *rd = gcb->context;

	rd->eng[rd->init_i].mem = mem;
	if (++rd->init_i < ENG_NSCRIPT) {
		udi_mem_alloc(bind_mem_got, gcb, VM_MEMSIZE, UDI_MEM_MOVABLE);
		return;
	}
	rd->init_i = 0;
	udi_pio_map(bind_pio_got, gcb, UDI_PCI_BAR_0, 0, 0x10000,
		    vm_list, NELEM(vm_list), UDI_PIO_LITTLE_ENDIAN, 0, 0);
}

static void
bind_pio_got(udi_cb_t *gcb, udi_pio_handle_t h)
{
	rt_rdata_t *rd = gcb->context;
	int i;
	static const udi_dma_constraints_attr_spec_t attrs[] = {
		{ UDI_DMA_ADDRESSABLE_BITS, 32 },
		{ UDI_DMA_SCGTH_MAX_ELEMENTS, 1 },
		{ UDI_DMA_SCGTH_FORMAT, UDI_SCGTH_32 | UDI_SCGTH_DRIVER_MAPPED },
		{ UDI_DMA_ELEMENT_ALIGNMENT_BITS, 12 },
		{ UDI_DMA_ELEMENT_LENGTH_BITS, 13 }
	};

	switch (rd->init_i++) {
	case 0:
		rd->vm = h;
		udi_pio_map(bind_pio_got, gcb, UDI_PCI_BAR_0, 0, 0x10000,
			    isr_list, NELEM(isr_list),
			    UDI_PIO_LITTLE_ENDIAN, 0, 0);
		return;
	case 1:
		rd->isr = h;
		udi_pio_map(bind_pio_got, gcb, UDI_PCI_BAR_0, 0, 0x10000,
			    ee_list, NELEM(ee_list),
			    UDI_PIO_LITTLE_ENDIAN, 0, 0);
		return;
	case 2:
		rd->ee = h;
		udi_pio_map(bind_pio_got, gcb, UDI_PCI_BAR_0, 0, 0x10000,
			    fw_list, NELEM(fw_list),
			    UDI_PIO_LITTLE_ENDIAN, 0, 0);
		return;
	case 3:
		rd->fw = h;
		udi_pio_map(bind_pio_got, gcb, UDI_PCI_CONFIG_SPACE, 0, 256,
			    vm_list, NELEM(vm_list), UDI_PIO_LITTLE_ENDIAN,
			    0, 0);
		return;
	default:
		rd->cfg = h;
		for (i = 0; i < ENG_NSCRIPT; i++)
			rd->eng[i].pio = rd->vm;
		udi_dma_constraints_attr_set(bind_constraints, gcb,
			rd->constraints, attrs, NELEM(attrs), 0);
		return;
	}
}

static void
bind_constraints(udi_cb_t *gcb, udi_dma_constraints_t c, udi_status_t st)
{
	rt_rdata_t *rd = gcb->context;

	if (st != UDI_OK) {
		bind_fail(rd, st);
		return;
	}
	rd->constraints = c;
	rd->init_i = 0;
	udi_dma_mem_alloc(bind_dma_got, gcb, c, UDI_DMA_IN | UDI_DMA_OUT |
			  UDI_DMA_LITTLE_ENDIAN, 1, RT_GRANT, 0);
}

static void
bind_dma_got(udi_cb_t *gcb, udi_dma_handle_t h, void *mem, udi_size_t gap,
	     udi_boolean_t single, udi_scgth_t *sg, udi_boolean_t must_swap)
{
	rt_rdata_t *rd = gcb->context;
	rt_grant_t *g = &rd->g[rd->init_i];

	(void)gap; (void)must_swap;
	if (mem == NULL || !single || sg->scgth_num_elements != 1 ||
	    !(sg->scgth_format & UDI_SCGTH_32) ||
	    sg->scgth_elements.el32p[0].block_length < RT_GRANT) {
		udi_debug_printf("rt2800: DMA grant %d unusable\n",
				 (int)rd->init_i);
		bind_fail(rd, UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	g->va = mem;
	g->dmah = h;
	g->bus = sg->scgth_elements.el32p[0].block_busaddr;
	if (++rd->init_i < RT_NGRANT) {
		udi_dma_mem_alloc(bind_dma_got, gcb, rd->constraints,
				  UDI_DMA_IN | UDI_DMA_OUT |
				  UDI_DMA_LITTLE_ENDIAN, 1, RT_GRANT, 0);
		return;
	}
	rings_reset(rd);
	ctrl_start(rd, C_PROBE);	/* continues in bind_continue */
}

static void
bind_continue(rt_rdata_t *rd)
{
	udi_channel_spawn(bind_intr_channel, rd->bind_gcb,
			  rd->bind_gcb->channel, 0, RT_OPS_IRQ, rd);
}

static void
bind_intr_channel(udi_cb_t *gcb, udi_channel_t ch)
{
	rt_rdata_t *rd = gcb->context;

	rd->intr_channel = ch;
	udi_cb_alloc(bind_intr_attach, gcb, RT_CB_INTR, gcb->channel);
}

static void
bind_intr_attach(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rt_rdata_t *rd = gcb->context;
	udi_intr_attach_cb_t *a = UDI_MCB(new_cb, udi_intr_attach_cb_t);

	a->interrupt_idx = 0;
	a->min_event_pend = 2;
	a->preprocessing_handle = rd->isr;
	udi_intr_attach_req(a);
}

static void
rt_intr_attach_ack(udi_intr_attach_cb_t *cb, udi_status_t st)
{
	rt_rdata_t *rd = UDI_GCB(cb)->context;

	udi_cb_free(UDI_GCB(cb));
	if (st != UDI_OK) {
		/* the tick still services the rings: run polled */
		udi_debug_printf("rt2800: no interrupt (%d), polling\n",
				 (int)st);
		bind_event_cb(rd->bind_gcb, NULL);
		return;
	}
	rd->intr_attached = TRUE;
	rd->n_intr_event_cb = 0;
	udi_cb_alloc(bind_event_cb, rd->bind_gcb, RT_CB_INTR_EVENT,
		     rd->intr_channel);
}

static void
bind_event_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rt_rdata_t *rd = gcb->context;
	udi_time_t t;

	if (new_cb != NULL) {
		udi_intr_event_rdy(UDI_MCB(new_cb, udi_intr_event_cb_t));
		if (++rd->n_intr_event_cb < RT_NUM_INTR_EVENT_CBS) {
			udi_cb_alloc(bind_event_cb, gcb, RT_CB_INTR_EVENT,
				     rd->intr_channel);
			return;
		}
	}
	t.seconds = RT_TICK_MS / 1000;
	t.nanoseconds = (RT_TICK_MS % 1000) * 1000000UL;
	udi_timer_start_repeating(rt_tick, rd->eng[ENG_TICK].gcb, t);
	udi_channel_event_complete(UDI_MCB(rd->active_cb,
				   udi_channel_event_cb_t), UDI_OK);
}

static void
rt_bus_unbind_ack(udi_bus_bind_cb_t *cb)
{
	(void)cb;
}

/* ---- init tables ------------------------------------------------------------ */

static udi_mgmt_ops_t rt_mgmt_ops = {
	rt_usage_ind,
	rt_enumerate_req,
	rt_devmgmt_req,
	rt_final_cleanup_req
};
static udi_bus_device_ops_t rt_bus_dev_ops = {
	rt_bus_channel_event_ind,
	rt_bus_bind_ack,
	rt_bus_unbind_ack,
	rt_intr_attach_ack,
	rt_intr_detach_ack
};
static udi_intr_handler_ops_t rt_intr_ops = {
	rt_intr_channel_event_ind,
	rt_intr_event_ind
};
static udi_x_wlan_provider_ops_t rt_wlan_ops = {
	rt_wlan_channel_event_ind,
	rt_wlan_bind_req,
	rt_wlan_unbind_req,
	rt_wlan_ctrl_req,
	rt_tx_req,
	rt_rx_res,
	rt_event_res,
	rt_fw_ack
};

static udi_ubit8_t rt_flags_8[8] = { 0 };

static udi_primary_init_t rt_primary_init = {
	&rt_mgmt_ops,
	rt_flags_8,		/* mgmt op flags */
	0,			/* mgmt scratch */
	4,			/* enumeration attr list length */
	sizeof (rt_rdata_t),
	0,			/* child data */
	0			/* per-parent paths */
};

static udi_ops_init_t rt_ops_init_list[] = {
	{ RT_OPS_DEV, RT_META_BUS, UDI_BUS_DEVICE_OPS_NUM, 0,
	  (udi_ops_vector_t *)&rt_bus_dev_ops, rt_flags_8 },
	{ RT_OPS_WLAN, RT_META_WLAN, UDI_X_WLAN_PROVIDER_OPS_NUM, 0,
	  (udi_ops_vector_t *)&rt_wlan_ops, rt_flags_8 },
	{ RT_OPS_IRQ, RT_META_BUS, UDI_BUS_INTR_HANDLER_OPS_NUM, 0,
	  (udi_ops_vector_t *)&rt_intr_ops, rt_flags_8 },
	{ 0 }
};

static udi_cb_init_t rt_cb_init_list[] = {
	{ RT_CB_BUS_BIND, RT_META_BUS, UDI_BUS_BIND_CB_NUM, 0, 0, NULL },
	{ RT_CB_INTR, RT_META_BUS, UDI_BUS_INTR_ATTACH_CB_NUM, 0, 0, NULL },
	{ RT_CB_INTR_EVENT, RT_META_BUS, UDI_BUS_INTR_EVENT_CB_NUM, 0, 0,
	  NULL },
	{ RT_CB_RX, RT_META_WLAN, UDI_X_WLAN_RX_CB_NUM, 0, 0, NULL },
	{ RT_CB_EVENT, RT_META_WLAN, UDI_X_WLAN_EVENT_CB_NUM, 0, 0, NULL },
	{ RT_CB_FW, RT_META_WLAN, UDI_X_WLAN_FW_CB_NUM, 0, 0, NULL },
	{ RT_CB_INTR_DETACH, RT_META_BUS, UDI_BUS_INTR_DETACH_CB_NUM, 0, 0,
	  NULL },
	{ 0 }
};

static udi_gcb_init_t rt_gcb_init_list[] = {
	{ RT_CB_GCB, 0 },
	{ 0 }
};

udi_init_t udi_init_info = {
	&rt_primary_init,
	NULL,			/* secondary regions */
	rt_ops_init_list,
	rt_cb_init_list,
	rt_gcb_init_list,
	NULL			/* cb_select_list */
};
