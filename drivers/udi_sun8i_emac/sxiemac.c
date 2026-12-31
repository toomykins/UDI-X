/*
 * drivers/udi_sun8i_emac/sxiemac.c -- UDI network driver (ND) for the
 * Allwinner sun8i EMAC (H3; also H5/A64, untested) on the platform bus
 * (udi_x_platform 0.9 draft): register set 0 = reg[0] (the MAC),
 * interrupt 0 = "macirq".  Strict ISO C90, one region, provides udi_nic
 * 0x101.
 *
 * Ported from OpenBSD's sys/dev/fdt/if_dwxe.c (revision 1.26): the
 * register model, the descriptor format, the bring-up order, the MDIO
 * access, the receive filter and its multicast hash.  That file's notice:
 *
 *   Copyright (c) 2008 Mark Kettenis
 *   Copyright (c) 2017 Patrick Wildt <patrick@blueri.se>
 *
 *   Permission to use, copy, modify, and distribute this software for
 *   any purpose with or without fee is hereby granted, provided that the
 *   above copyright notice and this permission notice appear in all
 *   copies.
 *
 *   THE SOFTWARE IS PROVIDED "AS IS" AND THE AUTHOR DISCLAIMS ALL
 *   WARRANTIES WITH REGARD TO THIS SOFTWARE INCLUDING ALL IMPLIED
 *   WARRANTIES OF MERCHANTABILITY AND FITNESS. IN NO EVENT SHALL THE
 *   AUTHOR BE LIABLE FOR ANY SPECIAL, DIRECT, INDIRECT, OR CONSEQUENTIAL
 *   DAMAGES OR ANY DAMAGES WHATSOEVER RESULTING FROM LOSS OF USE, DATA OR
 *   PROFITS, WHETHER IN AN ACTION OF CONTRACT, NEGLIGENCE OR OTHER
 *   TORTIOUS ACTION, ARISING OUT OF OR IN CONNECTION WITH THE USE OR
 *   PERFORMANCE OF THIS SOFTWARE.
 *
 * The UDI skeleton (register-script interpreter, engines, NIC channel
 * handling, teardown) is this project's own, from drivers/udi_atl1e and
 * drivers/udi_em.  The rest:
 *
 * Copyright (c) 2026 the UDI-X port authors.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in the
 *    documentation and/or other materials provided with the distribution.
 * 3. Neither the name of the copyright holder nor the names of its
 *    contributors may be used to endorse or promote products derived from
 *    this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE AUTHORS ``AS IS'' AND ANY EXPRESS OR
 * IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED
 * WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
 * DISCLAIMED.  IN NO EVENT SHALL THE AUTHORS BE LIABLE FOR ANY DIRECT,
 * INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES
 * (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
 * SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION)
 * HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT,
 * STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING
 * IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 *
 * What the node needs from the OS before binding (resources-ready mode,
 * plat_resources_ready TRUE; the driver touches none of it):
 *   clocks   0 "stmmaceth" = CCU CLK_BUS_EMAC (27) on; the internal PHY
 *            node's clock CCU CLK_BUS_EPHY (67) on
 *   resets   0 "stmmaceth" = CCU RST_BUS_EMAC (12) deasserted; the PHY's
 *            CCU RST_BUS_EPHY (39) deasserted
 *   syscon   system-control@1c00000 + 0x30 (EMAC clock register): MII,
 *            internal PHY selected, powered up, 24 MHz, PHY address 1,
 *            LED polarity (see SX_SYSCON_* in sxiemac_hw.h)
 *   pinmux   none for the internal PHY (external RGMII PHYs: PD pins)
 *   MAC      in the EMAC address registers (U-Boot writes them from the
 *            SID); else a fixed locally administered fallback is used
 * The R40's GMAC is the same block without the internal PHY.  Its bus
 * clock is CLK_BUS_GMAC (64), its reset RST_BUS_GMAC (40), and instead of
 * the syscon the CCU's GMAC clock register (0x164) selects the interface to
 * the PHY, its clock and its delays, which firmware must have set up.
 * QEMU's orangepi-pc and bpim2u need none of these (no CCU gating, no
 * syscon use).
 *
 * Structure
 *   Register access goes through the register-script interpreter of
 *   drivers/udi_atl1e (vm_list): the region builds a script of 16-byte
 *   entries {op, offset, a, b} and runs it with one udi_pio_trans.  The
 *   CTRL engine runs probe, bring-up, PHY/link, filter, reset and
 *   teardown scripts; the TX engine rings the transmit doorbell.  The
 *   receive doorbell has its own trans list (rxk_list, below).
 *
 *   DMA (all 4 KiB grants, 32-bit bus addresses): grant 0 holds both
 *   descriptor rings (TX at 0, RX at 2048), chained through their `next'
 *   words.  Then SX_NRXD / 2 grants of two 2 KiB receive buffers and
 *   SX_NTXD / 2 grants of two 2 KiB transmit slots; descriptor i always
 *   uses buffer or slot i.  Frames are copied both ways.  The H3 is not
 *   cache coherent: every descriptor and buffer access is bracketed by
 *   udi_dma_sync (UDI_DMA_IN before the CPU reads what the device wrote,
 *   UDI_DMA_OUT before the device reads what the CPU wrote), and a
 *   transmit descriptor is handed over (CTL set) only after its slot was
 *   synced.
 *
 *   Interrupts: the preprocessing list reads INT_STA, acknowledges the
 *   enabled bits (write 1 to clear) and returns them.  RX_BUF_UA is not
 *   enabled; it is left pending for the receive doorbell (below).  A
 *   500 ms tick polls the PHY (the internal PHY has no interrupt) and the
 *   rings.
 *
 *   Receive handback and doorbell: a consumed RX descriptor is not
 *   handed back to the DMA at once; it waits (pending) for the doorbell
 *   sequence, which (1) reads INT_STA: if RX_BUF_UA is pending the ring
 *   ran dry, so the DMA is stopped and (2) pointed at X, the oldest
 *   descriptor still owned by it (else the first pending one); then (3)
 *   the pending descriptors get CTL back and (4) RX_CTL1 with DMA_START
 *   (poll demand) restarts the DMA.  Without RX_BUF_UA, a batch never
 *   includes the descriptor the DMA list register points at unless it
 *   starts there (the rest waits for the next doorbell).  On real
 *   hardware the DMA suspends at the descriptor it found not owned and
 *   (1)/(2) restart it at that same place.  QEMU's model, when the ring
 *   runs dry, goes back to the head of the list and later fills the
 *   first owned descriptor it finds from there: these rules make that
 *   the right one, so frames are never reordered.
 */

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_PCI_VERSION		0x101
#define UDI_NIC_VERSION		0x101
#include <udi.h>
#include <udi_physio.h>
#include <udi_pci.h>
#include <udi_nic.h>

#include "sxiemac_hw.h"

/* ---- indices (udiprops.txt) ----------------------------------------- */

#define SX_META_BUS	1
#define SX_META_NIC	2

#define SX_OPS_DEV	1
#define SX_OPS_CTRL	2
#define SX_OPS_TX	3
#define SX_OPS_RX	4
#define SX_OPS_IRQ	5

#define SX_CB_BUS_BIND		1
#define SX_CB_INTR		2
#define SX_CB_INTR_EVENT	3
#define SX_CB_NIC_STATUS	4
#define SX_CB_NIC_TX		5
#define SX_CB_GCB		6
#define SX_CB_INTR_DETACH	7

/* register set and interrupt of the platform node (udi_x_platform.h B) */
#define SX_REGSET	0
#define SX_IRQ_IDX	0

/* ---- sizes ------------------------------------------------------------ */

#ifndef SX_NRXD
#define SX_NRXD		32	/* receive descriptors = buffers */
#endif
#ifndef SX_NTXD
#define SX_NTXD		32	/* transmit descriptors = slots */
#endif
#if (SX_NRXD % 2) != 0 || SX_NRXD < 4 || SX_NRXD > 64
#error "SX_NRXD: even, 4..64 (the region data must fit 4000 bytes)"
#endif
#if (SX_NTXD % 2) != 0 || SX_NTXD < 4 || SX_NTXD > 64
#error "SX_NTXD: even, 4..64"
#endif
#define SX_GRANT	4096
#define SX_BUFSZ	2048
#define SX_RXRING_OFF	2048
#define SX_RXBUF_LEN	2044		/* fits the 11-bit size field */
#define SX_G_RXBUF	1			/* first RX buffer grant */
#define SX_G_TXBUF	(1 + SX_NRXD / 2)	/* first TX slot grant */
#define SX_NGRANT	(1 + SX_NRXD / 2 + SX_NTXD / 2)
#define SX_NTXCB	(SX_NTXD - 1)		/* the ring keeps one free */
#define SX_MAX_FRAME	1514			/* without FCS, no VLAN */
#define SX_MAX_RX	(1518 + 4)		/* VLAN-tagged, + FCS */
#define SX_MIN_FRAME	14
#define SX_PAD_FRAME	60			/* short frames are padded */
#define SX_FCS		4
#define SX_NUM_INTR_EVENT_CBS	4
#define SX_MAX_MCAST	64	/* hashed (64 bins); more = all-multicast */
#define SX_INT_USED	(SX_INT_TX | SX_INT_TX_BUF_UA | SX_INT_RX)

#ifndef SX_TICK_MS
#define SX_TICK_MS	500
#endif
#define SX_TX_WATCHDOG	6	/* ticks without TX progress, link up */
#ifndef SX_DIAG
#define SX_DIAG		0	/* 1: log the state every tick */
#endif

/* locally administered fallback when the address registers hold none
 * (a SID-derived address is the OS's job) */
static const udi_ubit8_t sx_fallback_mac[6] = {
	0x02, 0x4b, 0x58, 0x45, 0x4d, 0x01
};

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

#define VM_HDR		16	/* header: pc, (unused), poll loops, unused */
#define VM_MAXENT	120
#define VM_MEMSIZE	(VM_HDR + 16 * VM_MAXENT)
#define VM_POLL_LOOPS	50	/* register reads per poll round */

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

/*
 * R7 = pc (byte offset of the next entry in mem), R6 = mem address,
 * R0 op, R1 register offset, R2 a, R3 b, R4 data, R5 poll counter.
 * (The interpreter of drivers/udi_atl1e, unchanged.)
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
	LABEL(20),				/* END */
	ENDI(VM_DONE)
};

/*
 * Interrupt preprocessing.  Label 0 arms (touches nothing); labels 1-3
 * (normal, flow-controlled, overrunning) read INT_STA, acknowledge the
 * enabled bits it shows (write 1 to clear: the level line drops) and
 * return them as intr_result, or say the interrupt was not ours.
 */
static udi_pio_trans_t isr_list[] = {
	IMM(R0, UDI_INTR_NO_EVENT), IMM(R1, 0),
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 },
	ENDI(0),
	LABEL(1), LABEL(2), LABEL(3),
	{ UDI_PIO_IN + UDI_PIO_DIRECT + R0, B4, SX_INT_STA },
	MOV(R1, R0), { UDI_PIO_AND_IMM + R1, B4, SX_INT_USED },
	SKIPNZ(R1), BR(9),
	{ UDI_PIO_OUT + UDI_PIO_DIRECT + R1, B4, SX_INT_STA },
	{ UDI_PIO_END, B2, R1 },
	LABEL(9),
	IMM(R0, UDI_INTR_UNCLAIMED), IMM(R1, 0),
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 },
	ENDI(0)
};

/*
 * The receive doorbell (see "Receive handback" above).  mem: [0] RX_CTL1
 * run value (DMA_EN|DMA_START), [4] RX_CTL1 stop value, [8] restart
 * descriptor (bus address).
 * Label 0: if RX_BUF_UA is pending, stop the receive DMA and end with 1;
 *          else end with 0 (touches nothing).
 * Label 2: clear RX_BUF_UA, point the DMA at mem[8].
 * Label 3: RX_CTL1 = mem[0] (run, poll demand).
 */
static udi_pio_trans_t rxk_list[] = {
	{ UDI_PIO_IN + UDI_PIO_DIRECT + R0, B4, SX_INT_STA },
	MOV(R1, R0), { UDI_PIO_AND_IMM + R1, B4, SX_INT_RX_BUF_UA },
	SKIPNZ(R1), ENDI(0),
	IMM(R6, 4), LDM(R6, R2),
	{ UDI_PIO_OUT + UDI_PIO_DIRECT + R2, B4, SX_RX_CTL1 },
	ENDI(1),
	LABEL(2),
	IMM(R2, SX_INT_RX_BUF_UA),
	{ UDI_PIO_OUT + UDI_PIO_DIRECT + R2, B4, SX_INT_STA },
	IMM(R6, 8), LDM(R6, R2),
	{ UDI_PIO_OUT + UDI_PIO_DIRECT + R2, B4, SX_RX_DESC_LIST },
	ENDI(0),
	LABEL(3),
	IMM(R6, 0), LDM(R6, R2),
	{ UDI_PIO_OUT + UDI_PIO_DIRECT + R2, B4, SX_RX_CTL1 },
	ENDI(0)
};

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))

/* ---- region data ------------------------------------------------------ */

#define ENG_CTRL	0
#define ENG_TX		1
#define ENG_RX		2	/* receive doorbell (rxk_list) */
#define ENG_STAT	3	/* status-cb and detach-cb allocation */
#define ENG_TICK	4	/* the repeating timer */
#define ENG_RXSCAN	5	/* receive ring and buffer syncs */
#define ENG_TXREC	6	/* transmit reclaim sync */
#define ENG_N		7
#define ENG_SCRIPTS	3	/* engines 0..2 have script memory */
#define ENG_VM		2	/* engines 0..1 run vm_list scripts */

struct sx_rdata;
typedef void sx_done_t(struct sx_rdata *rd, udi_status_t st);

typedef struct {
	udi_cb_t	*gcb;
	udi_ubit32_t	*mem;		/* script, movable */
	udi_ubit16_t	n;		/* entries built */
	udi_boolean_t	busy;
	udi_pio_handle_t pio;		/* handle of the running script */
	udi_ubit32_t	poll_ms;	/* budget left for timed-out polls */
	sx_done_t	*done;
} sx_eng_t;

/* CTRL engine operations (a step machine each) */
#define C_NONE		0
#define C_PROBE		1
#define C_ENABLE	2
#define C_LINK		3
#define C_FILTER	4
#define C_RESET		5
#define C_DISABLE	6
#define C_TEARDOWN	7

#define REQ_LINK	0x1
#define REQ_FILTER	0x2
#define REQ_RESET	0x4

/* teardown (UDI_DMGMT_UNBIND) */
#define TD_NONE		0
#define TD_WAIT		1
#define TD_QUIESCE	2
#define TD_DETACH	3
#define TD_UNBIND	4
#define TD_FREE		5

typedef struct {
	void		*va;
	udi_ubit32_t	bus;
	udi_dma_handle_t dmah;
} sx_grant_t;

typedef struct sx_rdata {
	udi_cb_t	*bind_gcb;	/* parent bind cb (kept until unbind) */
	udi_cb_t	*active_cb;	/* the CHANNEL_BOUND event */
	udi_pio_handle_t vm;		/* reg[0], vm_list */
	udi_pio_handle_t isr;		/* reg[0], interrupt preprocessing */
	udi_pio_handle_t rxk;		/* reg[0], receive doorbell */
	udi_dma_constraints_t constraints;
	udi_buf_path_t	buf_path;
	udi_channel_t	intr_channel;
	udi_index_t	n_intr_event_cb;
	udi_index_t	init_i;
	udi_index_t	n_grant;	/* grants allocated */
	udi_boolean_t	intr_attached, tick_on, have_path;
	udi_boolean_t	have_vm, have_isr, have_rxk;
	sx_eng_t	eng[ENG_N];
	sx_grant_t	g[SX_NGRANT];
	udi_ubit8_t	attr[8];	/* udi_instance_attr_get buffer */

	/* chip */
	udi_ubit32_t	clk_hz;		/* plat_clock_frequency, 0 unknown */
	udi_ubit32_t	reg_size;	/* plat_reg0_size */
	udi_ubit8_t	mdc_div;
	udi_ubit8_t	phy_addr;	/* 0xFF: none found */
	udi_ubit8_t	phy_try;	/* PHY scan position */
	udi_ubit32_t	phy_id;
	udi_ubit8_t	phy_giga;	/* it can do 1000BASE-T */
	udi_ubit8_t	mac[6];
	udi_boolean_t	mac_fallback;

	/* CTRL engine */
	udi_ubit8_t	cop, cstep;
	udi_ubit8_t	req;
	udi_ubit16_t	e_tmp[8];	/* entry indices of reads */
	udi_boolean_t	promisc, allmulti, mc_overflow;
	udi_ubit32_t	hash[2];	/* RX_HASH0, RX_HASH1 */
	udi_ubit32_t	ctl0;		/* BASIC_CTL0 written (speed/duplex) */

	/* NIC side */
	udi_channel_t	nic_ctrl_ch, tx_channel, rx_channel;
	udi_index_t	rx_chan_index;
	udi_nic_cb_t	*enable_cb;
	udi_nic_cb_t	*unbind_cb;	/* udi_nd_unbind_req in progress */
	udi_mgmt_cb_t	*unbind_mgmt;	/* UDI_DMGMT_UNBIND in progress */
	udi_ubit8_t	td_step;
	udi_boolean_t	nic_bound, enabled, up, link_up, link_reported;
	udi_boolean_t	status_busy, want_disable;
	udi_ubit32_t	link_mbps;
	udi_boolean_t	link_full;

	/* TX */
	udi_nic_tx_cb_t	*tx_free;	/* our cbs not handed to the NSR */
	udi_index_t	n_tx_cbs;
	udi_nic_tx_cb_t	*txq_head, *txq_tail;	/* waiting for link/room */
	udi_nic_tx_cb_t	*txd_cb[SX_NTXD];
	udi_ubit16_t	tx_prod, tx_cons, tx_own;	/* tx_own: CTL given up to */
	udi_ubit32_t	tx_dirty;	/* slot grants written, not synced */
	udi_boolean_t	tx_again, tx_kicking;
	udi_boolean_t	txrec_busy, txrec_again;
	udi_ubit16_t	tx_cons_seen;
	udi_ubit8_t	tx_stall_ticks;

	/* RX */
	udi_nic_rx_cb_t	*rx_head, *rx_tail;
	udi_nic_rx_cb_t	*rx_cur;	/* cb of the copy in flight */
	udi_ubit16_t	rx_next;	/* next descriptor to look at */
	udi_ubit16_t	rx_cur_len;
	udi_boolean_t	rx_busy, rx_more;
	udi_ubit16_t	rx_npend;	/* consumed, not handed back yet:
					 * the rx_npend before rx_next */
	udi_ubit16_t	rx_hidx;	/* descriptor RX_DESC_LIST names */
	udi_boolean_t	rxk_busy, rxk_again, rxk_force, rxk_ua;
	udi_ubit32_t	rx_gen;		/* bumped by every ring reset */
	udi_ubit32_t	rx_cb_gen;
	udi_ubit8_t	rx_cb_match;

	/* counters */
	udi_ubit32_t	tx_packets, rx_packets, rx_errors, rx_discards;
	udi_ubit32_t	tx_discards, tx_errors, resets, n_intr;
	udi_ubit32_t	rx_restarts;
} sx_rdata_t;

/* UDI_MIN_ALLOC_LIMIT: the region data must fit 4000 bytes */
typedef char sx_rdata_fits[sizeof (sx_rdata_t) <= 4000 ? 1 : -1];

static void ctrl_sched(sx_rdata_t *rd);
static void ctrl_step(sx_rdata_t *rd, udi_status_t st);
static void tx_kick(sx_rdata_t *rd);
static void tx_start_queued(sx_rdata_t *rd);
static void tx_reclaim(sx_rdata_t *rd);
static void rx_kick(sx_rdata_t *rd);
static void rx_tail_kick(sx_rdata_t *rd);
static void link_report(sx_rdata_t *rd);
static void bind_continue(sx_rdata_t *rd);
static void bind_fail(sx_rdata_t *rd, udi_status_t st);
static void teardown_step(sx_rdata_t *rd);
static void unbind_try(sx_rdata_t *rd);
static void idle_check(sx_rdata_t *rd);

/* ---- little-endian helpers ---------------------------------------------- */

static udi_ubit32_t
get_le32(const void *p)
{
	const udi_ubit8_t *b = p;

	return (udi_ubit32_t)b[0] | ((udi_ubit32_t)b[1] << 8) |
	       ((udi_ubit32_t)b[2] << 16) | ((udi_ubit32_t)b[3] << 24);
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

/* ---- script building and running ---------------------------------------- */

static void
s_begin(sx_eng_t *e)
{
	e->n = 0;
}

static udi_ubit16_t
s_op(sx_eng_t *e, udi_ubit32_t op, udi_ubit32_t off, udi_ubit32_t a,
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

/* value an R32 entry read */
static udi_ubit32_t
s_val(sx_eng_t *e, udi_ubit16_t i)
{
	return e->mem[VM_HDR / 4 + 4 * i + 2];
}

static sx_eng_t *
eng_of(sx_rdata_t *rd, udi_cb_t *gcb)
{
	int i;

	for (i = 0; i < ENG_VM; i++)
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
	sx_rdata_t *rd = gcb->context;
	sx_eng_t *e = eng_of(rd, gcb);

	udi_pio_trans(eng_trans_done, gcb, e->pio, 0, NULL, e->mem);
}

static void
eng_wait(sx_eng_t *e, udi_ubit32_t ms)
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
	sx_rdata_t *rd = gcb->context;
	sx_eng_t *e = eng_of(rd, gcb);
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
	if (st == UDI_OK && result != VM_DONE)
		st = UDI_STAT_HW_PROBLEM;	/* a poll ran out */
	e->busy = FALSE;
	e->done(rd, st);
}

/* Run the built script on handle pio; done(rd, status) when finished. */
static void
eng_run(sx_eng_t *e, udi_pio_handle_t pio, udi_ubit32_t poll_ms,
	sx_done_t *done)
{
	udi_assert(!e->busy);
	s_op(e, OP_END, 0, 0, 0);
	e->mem[0] = VM_HDR;
	e->mem[1] = 0;
	e->mem[2] = VM_POLL_LOOPS;
	e->mem[3] = 0;
	e->busy = TRUE;
	e->pio = pio;
	e->poll_ms = poll_ms;
	e->done = done;
	udi_pio_trans(eng_trans_done, e->gcb, pio, 0, NULL, e->mem);
}

/* ---- script fragments ----------------------------------------------------- */

static udi_ubit32_t
mdio_cmd(sx_rdata_t *rd, udi_ubit8_t phy, udi_ubit32_t reg)
{
	return SX_MDIO_DIV(rd->mdc_div) | SX_MDIO_PHY(phy) |
	       SX_MDIO_REG(reg) | SX_MDIO_BUSY;
}

/* MDIO write (dwxe_mii_writereg) */
static void
s_mdio_w(sx_rdata_t *rd, sx_eng_t *e, udi_ubit32_t reg, udi_ubit32_t val)
{
	W32(e, SX_MDIO_DATA, val & 0xFFFF);
	W32(e, SX_MDIO_CMD, mdio_cmd(rd, rd->phy_addr, reg) | SX_MDIO_WRITE);
	POLL(e, SX_MDIO_CMD, SX_MDIO_BUSY, 0);
}

/* MDIO read (dwxe_mii_readreg): returns the R32 entry (data 15:0) */
static udi_ubit16_t
s_mdio_r(sx_rdata_t *rd, sx_eng_t *e, udi_ubit8_t phy, udi_ubit32_t reg)
{
	W32(e, SX_MDIO_CMD, mdio_cmd(rd, phy, reg));
	POLL(e, SX_MDIO_CMD, SX_MDIO_BUSY, 0);
	return R32(e, SX_MDIO_DATA);
}

/*
 * Quiesce and reset the MAC (dwxe_down + dwxe_reset): DMA off with a TX
 * FIFO flush, transmitter and receiver off, interrupts off, soft reset,
 * wait for it to clear.  Afterwards no DMA happens.
 */
static void
s_reset(sx_eng_t *e)
{
	RMW(e, SX_TX_CTL1, ~SX_TX_CTL1_DMA_EN, SX_TX_CTL1_FIFO_FLUSH);
	RMW(e, SX_RX_CTL1, ~SX_RX_CTL1_DMA_EN, 0);
	RMW(e, SX_TX_CTL0, ~SX_TX_CTL0_TX_EN, 0);
	RMW(e, SX_RX_CTL0, ~SX_RX_CTL0_RX_EN, 0);
	W32(e, SX_INT_EN, 0);
	W32(e, SX_BASIC_CTL1, SX_CTL1_SOFT_RST);
	POLL(e, SX_BASIC_CTL1, SX_CTL1_SOFT_RST, 0);
	W32(e, SX_INT_STA, 0xFFFFFFFFUL);
}

/* RX_FRM_FLT for the current filter state (dwxe_iff) */
static udi_ubit32_t
flt_value(sx_rdata_t *rd)
{
	if (rd->promisc)
		return SX_FLT_DIS_ADDR_FILTER | SX_FLT_RX_ALL_MULTICAST;
	if (rd->allmulti || rd->mc_overflow)
		return SX_FLT_RX_ALL_MULTICAST;
	return SX_FLT_HASH_MULTICAST;
}

/* filter registers: address, hash, frame filter */
static void
s_filter(sx_rdata_t *rd, sx_eng_t *e)
{
	W32(e, SX_MACADDR_HI, (udi_ubit32_t)rd->mac[4] |
	    ((udi_ubit32_t)rd->mac[5] << 8));
	W32(e, SX_MACADDR_LO, (udi_ubit32_t)rd->mac[0] |
	    ((udi_ubit32_t)rd->mac[1] << 8) |
	    ((udi_ubit32_t)rd->mac[2] << 16) |
	    ((udi_ubit32_t)rd->mac[3] << 24));
	W32(e, SX_RX_HASH0, rd->hash[0]);
	W32(e, SX_RX_HASH1, rd->hash[1]);
	W32(e, SX_RX_FRM_FLT, flt_value(rd));
}

/* PHY status reads for link_eval: BMSR (twice: the link bit latches
 * low), BMCR, ANAR, ANLPAR into e_tmp[0..4] */
static void
s_phy_status(sx_rdata_t *rd, sx_eng_t *e)
{
	rd->e_tmp[0] = s_mdio_r(rd, e, rd->phy_addr, MII_BMSR);
	rd->e_tmp[0] = s_mdio_r(rd, e, rd->phy_addr, MII_BMSR);
	rd->e_tmp[1] = s_mdio_r(rd, e, rd->phy_addr, MII_BMCR);
	rd->e_tmp[2] = s_mdio_r(rd, e, rd->phy_addr, MII_ANAR);
	rd->e_tmp[3] = s_mdio_r(rd, e, rd->phy_addr, MII_ANLPAR);
}

/* ---- CTRL engine: probe ------------------------------------------------- */

static udi_boolean_t
mac_valid(const udi_ubit8_t *m)
{
	return (m[0] & 1) == 0 &&
	       (m[0] | m[1] | m[2] | m[3] | m[4] | m[5]) != 0;
}

/*
 * Probe steps (the case labels are rd->cstep):
 *  PS_MAC    read the address registers (U-Boot's or QEMU's MAC), then
 *            quiesce and reset the MAC: firmware may have left DMA on
 *  PS_PHY    scan for the PHY: address 1 first (the H3 internal PHY,
 *            its DT phy-handle `reg'), then 0, 2..31; PHYID1/2 must be
 *            neither 0 nor 0xFFFF
 *  PS_DONE   continue the bind
 */
#define PS_MAC		0
#define PS_MACGOT	1
#define PS_PHY		2
#define PS_DONE		3

static void
probe_phy_try(sx_rdata_t *rd)
{
	sx_eng_t *e = &rd->eng[ENG_CTRL];
	udi_ubit8_t a;

	/* order: 1, 0, 2, 3, ... 31 */
	a = rd->phy_try == 0 ? 1 : rd->phy_try == 1 ? 0 : rd->phy_try;
	s_begin(e);
	rd->e_tmp[0] = s_mdio_r(rd, e, a, MII_PHYID1);
	rd->e_tmp[1] = s_mdio_r(rd, e, a, MII_PHYID2);
	rd->e_tmp[2] = a;
	rd->e_tmp[3] = s_mdio_r(rd, e, a, MII_BMSR);
	eng_run(e, rd->vm, 20, ctrl_step);
}

static void
probe_step(sx_rdata_t *rd, udi_status_t st)
{
	sx_eng_t *e = &rd->eng[ENG_CTRL];
	udi_ubit32_t lo, hi, id1, id2;
	int i;

	switch (rd->cstep) {
	case PS_MAC:
		s_begin(e);
		rd->e_tmp[0] = R32(e, SX_MACADDR_HI);
		rd->e_tmp[1] = R32(e, SX_MACADDR_LO);
		s_reset(e);
		rd->cstep = PS_MACGOT;
		eng_run(e, rd->vm, 100, ctrl_step);
		return;

	case PS_MACGOT:
		if (st != UDI_OK) {
			udi_debug_printf("sxiemac: probe failed: soft reset "
					 "did not complete (clocks/resets "
					 "on?)\n");
			rd->cop = C_NONE;
			bind_fail(rd, UDI_STAT_HW_PROBLEM);
			return;
		}
		hi = s_val(e, rd->e_tmp[0]);
		lo = s_val(e, rd->e_tmp[1]);
		for (i = 0; i < 4; i++)
			rd->mac[i] = (udi_ubit8_t)(lo >> (8 * i));
		rd->mac[4] = (udi_ubit8_t)hi;
		rd->mac[5] = (udi_ubit8_t)(hi >> 8);
		/* reset value of the registers is all ones: also invalid */
		if (!mac_valid(rd->mac) || ((lo & hi & 0xFFFF) == 0xFFFF &&
		    lo == 0xFFFFFFFFUL)) {
			udi_memcpy(rd->mac, sx_fallback_mac, 6);
			rd->mac_fallback = TRUE;
			udi_debug_printf("sxiemac: no MAC address in the EMAC "
					 "registers (%08x %08x): using the "
					 "locally administered fallback\n",
					 (unsigned)hi, (unsigned)lo);
		}
		rd->phy_try = 0;
		rd->cstep = PS_PHY;
		probe_phy_try(rd);
		return;

	case PS_PHY:
		id1 = s_val(e, rd->e_tmp[0]) & 0xFFFF;
		id2 = s_val(e, rd->e_tmp[1]) & 0xFFFF;
		if (st == UDI_OK && id1 != 0 && id1 != 0xFFFF &&
		    !(id2 == 0xFFFF && id1 == 0xFFFF)) {
			rd->phy_addr = (udi_ubit8_t)rd->e_tmp[2];
			rd->phy_id = (id1 << 16) | id2;
			rd->phy_giga = (s_val(e, rd->e_tmp[3]) &
					BMSR_ESTATEN) != 0;
			udi_debug_printf("sxiemac: PHY %08x at MDIO address "
					 "%d\n", (unsigned)rd->phy_id,
					 (int)rd->phy_addr);
		} else if (++rd->phy_try < 32) {
			probe_phy_try(rd);
			return;
		} else {
			rd->phy_addr = 0xFF;
			udi_debug_printf("sxiemac: no PHY answers on MDIO "
					 "(internal PHY: syscon 0x30 select/"
					 "power, CLK/RST_BUS_EPHY are the "
					 "OS's): link stays down\n");
		}
		/* FALLTHROUGH */
	default:
		udi_debug_printf("sxiemac: mac %02x:%02x:%02x:%02x:%02x:%02x"
				 "%s\n", rd->mac[0], rd->mac[1], rd->mac[2],
				 rd->mac[3], rd->mac[4], rd->mac[5],
				 rd->mac_fallback ? " (fallback)" : "");
		rd->cop = C_NONE;
		bind_continue(rd);
		ctrl_sched(rd);
		return;
	}
}

/* ---- CTRL engine: bring-up ---------------------------------------------- */

static udi_ubit8_t *
txd(sx_rdata_t *rd, int i)
{
	return (udi_ubit8_t *)rd->g[0].va + SX_DESC_SIZE * i;
}

static udi_ubit8_t *
rxd(sx_rdata_t *rd, int i)
{
	return (udi_ubit8_t *)rd->g[0].va + SX_RXRING_OFF + SX_DESC_SIZE * i;
}

static udi_ubit32_t
rxd_bus(sx_rdata_t *rd, int i)
{
	return rd->g[0].bus + SX_RXRING_OFF + SX_DESC_SIZE * i;
}

static sx_grant_t *
rx_grant(sx_rdata_t *rd, int i)
{
	return &rd->g[SX_G_RXBUF + i / 2];
}

static sx_grant_t *
tx_grant(sx_rdata_t *rd, int i)
{
	return &rd->g[SX_G_TXBUF + i / 2];
}

/* RX descriptor i: buffer i, interrupt on receive; owned by the DMA if
 * `give' (else CTL clear: pending, see "Receive handback") */
static void
rxd_prep(sx_rdata_t *rd, int i, udi_boolean_t give)
{
	udi_ubit8_t *d = rxd(rd, i);

	put_le32(d + SX_D_LEN, SX_RXBUF_LEN);
	put_le32(d + SX_D_ADDR, rx_grant(rd, i)->bus + (i & 1) * SX_BUFSZ);
	put_le32(d + SX_D_STATUS, give ? SX_DESC_CTL : 0);
}

/*
 * Both rings, chained (dwxe_up); every RX descriptor owned by the DMA.
 * The caller syncs grant 0 out before the DMA is pointed at it.
 */
static void
rings_reset(sx_rdata_t *rd)
{
	udi_ubit8_t *d;
	int i;

	udi_memset(rd->g[0].va, 0, SX_GRANT);
	for (i = 0; i < SX_NTXD; i++) {
		d = txd(rd, i);
		put_le32(d + SX_D_NEXT, rd->g[0].bus +
			 SX_DESC_SIZE * ((i + 1) % SX_NTXD));
	}
	for (i = 0; i < SX_NRXD; i++) {
		d = rxd(rd, i);
		put_le32(d + SX_D_NEXT, rxd_bus(rd, (i + 1) % SX_NRXD));
		rxd_prep(rd, i, TRUE);
	}
	rd->tx_prod = rd->tx_cons = rd->tx_own = rd->tx_cons_seen = 0;
	rd->tx_dirty = 0;
	rd->tx_stall_ticks = 0;
	rd->rx_next = 0;
	rd->rx_npend = 0;
	rd->rx_hidx = 0;		/* s_bringup: RX_DESC_LIST = descriptor 0 */
	rd->rx_gen++;		/* a copy in flight is from the old ring */
}

static udi_ubit32_t
anar_value(void)
{
	return ANAR_SEL_8023 | ANAR_10 | ANAR_10_FD | ANAR_TX | ANAR_TX_FD;
}

/*
 * dwxe_up, as one script: reset, burst length 8 (as Linux), MAC address
 * and filters, both ring addresses, interrupts, the PHY (reset,
 * advertise 10/100 half/full, restart autonegotiation: a MAC reset
 * resets QEMU's PHY too), DMA and transmitter/receiver on, then the PHY
 * status for the first link evaluation.
 */
static void
s_bringup(sx_rdata_t *rd, sx_eng_t *e)
{
	s_reset(e);
	W32(e, SX_BASIC_CTL1, SX_CTL1_BURST_LEN(8));
	rd->ctl0 = SX_CTL0_SPEED_100 | SX_CTL0_DUPLEX;
	W32(e, SX_BASIC_CTL0, rd->ctl0);
	s_filter(rd, e);
	W32(e, SX_TX_DESC_LIST, rd->g[0].bus);
	W32(e, SX_RX_DESC_LIST, rxd_bus(rd, 0));
	W32(e, SX_TX_FLOW_CTL, 0);
	W32(e, SX_INT_STA, 0xFFFFFFFFUL);
	W32(e, SX_INT_EN, SX_INT_USED);
	if (rd->phy_addr != 0xFF) {
		s_mdio_w(rd, e, MII_BMCR, BMCR_RESET);
		WAIT(e, 5);
		s_mdio_w(rd, e, MII_ANAR, anar_value());
		/* This driver does 10/100: a gigabit PHY (R40 boards) must
		 * not agree on 1000 with its partner. */
		if (rd->phy_giga)
			s_mdio_w(rd, e, MII_CTRL1000, 0);
		s_mdio_w(rd, e, MII_BMCR, BMCR_ANEN | BMCR_ANRESTART);
	}
	W32(e, SX_TX_CTL1, SX_TX_CTL1_TX_MD | SX_TX_CTL1_NEXT_FRM |
	    SX_TX_CTL1_DMA_EN);
	W32(e, SX_RX_CTL1, SX_RX_CTL1_RX_MD | SX_RX_CTL1_DMA_EN |
	    SX_RX_CTL1_DMA_START);
	W32(e, SX_TX_CTL0, SX_TX_CTL0_TX_EN);
	W32(e, SX_RX_CTL0, SX_RX_CTL0_RX_EN);
	if (rd->phy_addr != 0xFF)
		s_phy_status(rd, e);
}

static void tx_release_all(sx_rdata_t *rd);
static udi_boolean_t link_eval(sx_rdata_t *rd);

static void
enable_synced(udi_cb_t *gcb)
{
	sx_rdata_t *rd = gcb->context;
	sx_eng_t *e = &rd->eng[ENG_CTRL];

	s_begin(e);
	s_bringup(rd, e);
	eng_run(e, rd->vm, 100, ctrl_step);
}

static void
enable_step(sx_rdata_t *rd, udi_status_t st)
{
	sx_eng_t *e = &rd->eng[ENG_CTRL];
	udi_nic_cb_t *cb;
	udi_nic_tx_cb_t *t;
	udi_boolean_t set_ctl0;

	if (rd->cstep == 0) {
		rd->cstep = 1;
		rings_reset(rd);
		udi_dma_sync(enable_synced, e->gcb, rd->g[0].dmah, 0,
			     SX_GRANT, UDI_DMA_OUT);
		return;
	}
	set_ctl0 = FALSE;
	if (rd->cstep == 1) {
		if (st == UDI_OK && rd->phy_addr != 0xFF)
			set_ctl0 = link_eval(rd);
		if (set_ctl0) {
			rd->cstep = 2;
			s_begin(e);
			W32(e, SX_BASIC_CTL0, rd->ctl0);
			eng_run(e, rd->vm, 0, ctrl_step);
			return;
		}
	}
	rd->cop = C_NONE;
	cb = rd->enable_cb;
	/* not up if a disable or an unbind came in meanwhile */
	rd->up = st == UDI_OK && (cb != NULL || rd->enabled) &&
		 !rd->want_disable && rd->unbind_cb == NULL;
	if (st != UDI_OK)
		udi_debug_printf("sxiemac: bring-up failed\n");
	rd->enable_cb = NULL;
	if (cb != NULL) {
		/*
		 * A disable that came in meanwhile wins: the enable is
		 * acknowledged (it did complete), but the instance is not
		 * enabled and keeps its TX cbs; the disable runs next
		 * (want_disable, ctrl_sched below).
		 */
		t = rd->want_disable ? NULL : rd->tx_free;
		rd->enabled = st == UDI_OK && !rd->want_disable &&
			      rd->unbind_cb == NULL;
		udi_nsr_enable_ack(cb, st);
		if (st == UDI_OK && t != NULL) {
			rd->tx_free = NULL;	/* the NSR's now */
			udi_nsr_tx_rdy(t);
		}
	}
	if (rd->up) {
		rx_kick(rd);
		tx_start_queued(rd);
	}
	link_report(rd);
	ctrl_sched(rd);
}

/* Full reset: quiesce, release TX, bring up again. */
static void
reset_step(sx_rdata_t *rd, udi_status_t st)
{
	sx_eng_t *e = &rd->eng[ENG_CTRL];

	(void)st;
	if (rd->cstep == 0) {
		rd->cstep = 1;
		rd->resets++;
		rd->up = FALSE;
		udi_debug_printf("sxiemac: full reset\n");
		s_begin(e);
		s_reset(e);
		eng_run(e, rd->vm, 100, ctrl_step);
		return;
	}
	/* an RX copy still in flight finishes on its own (rx_gen) */
	tx_release_all(rd);
	if (!rd->enabled || rd->want_disable || rd->unbind_cb != NULL) {
		rd->cop = C_NONE;	/* a disable/unbind came in */
		ctrl_sched(rd);
		return;
	}
	rd->cop = C_ENABLE;
	rd->cstep = 0;
	enable_step(rd, UDI_OK);
}

/* ---- CTRL engine: link ------------------------------------------------ */

/*
 * The PHY status read by s_phy_status (generic MII, as mii_phy_auto and
 * ukphy_status resolve it): link from BMSR, speed and duplex from the
 * best common ability of ANAR and ANLPAR once autonegotiation is
 * complete, else from BMCR.  Returns TRUE if BASIC_CTL0 must be
 * rewritten (dwxe_mii_statchg).
 */
static udi_boolean_t
link_eval(sx_rdata_t *rd)
{
	sx_eng_t *e = &rd->eng[ENG_CTRL];
	udi_ubit32_t bmsr = s_val(e, rd->e_tmp[0]) & 0xFFFF;
	udi_ubit32_t bmcr = s_val(e, rd->e_tmp[1]) & 0xFFFF;
	udi_ubit32_t ab = s_val(e, rd->e_tmp[2]) & s_val(e, rd->e_tmp[3]);
	udi_boolean_t up = (bmsr & BMSR_LINK) != 0, full;
	udi_ubit32_t mbps, ctl0;

	if (bmcr & BMCR_ANEN) {
		if (!(bmsr & BMSR_ACOMP))
			up = FALSE;
		if (ab & ANAR_TX_FD) {
			mbps = 100; full = TRUE;
		} else if (ab & ANAR_TX) {
			mbps = 100; full = FALSE;
		} else if (ab & ANAR_10_FD) {
			mbps = 10; full = TRUE;
		} else if (ab & ANAR_10) {
			mbps = 10; full = FALSE;
		} else {
			mbps = 0; full = FALSE;
			up = FALSE;	/* no common ability */
		}
	} else {
		mbps = (bmcr & BMCR_S1000) ? 1000 : (bmcr & BMCR_S100) ?
		       100 : 10;
		full = (bmcr & BMCR_FDX) != 0;
	}
	if (up) {
		rd->link_mbps = mbps;
		rd->link_full = full;
	}
	if (up && !rd->link_up)
		udi_debug_printf("sxiemac: link up %d Mb/s %s duplex\n",
				 (int)mbps, full ? "full" : "half");
	else if (!up && rd->link_up)
		udi_debug_printf("sxiemac: link down\n");
	rd->link_up = up;
	if (!up)
		return FALSE;
	ctl0 = rd->ctl0 & ~(SX_CTL0_SPEED_MASK | SX_CTL0_DUPLEX);
	ctl0 |= mbps == 1000 ? SX_CTL0_SPEED_1000 : mbps == 100 ?
		SX_CTL0_SPEED_100 : SX_CTL0_SPEED_10;
	if (full)
		ctl0 |= SX_CTL0_DUPLEX;
	if (ctl0 == rd->ctl0)
		return FALSE;
	rd->ctl0 = ctl0;
	return TRUE;
}

static void
link_step(sx_rdata_t *rd, udi_status_t st)
{
	sx_eng_t *e = &rd->eng[ENG_CTRL];

	switch (rd->cstep++) {
	case 0:
		s_begin(e);
		s_phy_status(rd, e);
		eng_run(e, rd->vm, 20, ctrl_step);
		return;
	case 1:
		if (st == UDI_OK && rd->up && link_eval(rd)) {
			s_begin(e);
			W32(e, SX_BASIC_CTL0, rd->ctl0);
			eng_run(e, rd->vm, 0, ctrl_step);
			return;
		}
		/* FALLTHROUGH */
	default:
		rd->cop = C_NONE;
		link_report(rd);
		if (rd->link_up)
			tx_start_queued(rd);
		ctrl_sched(rd);
		return;
	}
}

static void
filter_step(sx_rdata_t *rd, udi_status_t st)
{
	sx_eng_t *e = &rd->eng[ENG_CTRL];

	(void)st;
	if (rd->cstep++ == 0) {
		s_begin(e);
		s_filter(rd, e);
		eng_run(e, rd->vm, 0, ctrl_step);
		return;
	}
	rd->cop = C_NONE;
	ctrl_sched(rd);
}

/* disable, and the quiesce of udi_nd_unbind_req: reset the MAC */
static void
disable_step(sx_rdata_t *rd, udi_status_t st)
{
	sx_eng_t *e = &rd->eng[ENG_CTRL];

	(void)st;
	if (rd->cstep++ == 0) {
		s_begin(e);
		s_reset(e);
		eng_run(e, rd->vm, 100, ctrl_step);
		return;
	}
	rd->link_up = FALSE;
	rd->up = FALSE;
	/* disabled until the next enable: no reset re-enables it */
	if (rd->enable_cb == NULL)
		rd->enabled = FALSE;
	tx_release_all(rd);
	rd->cop = C_NONE;
	ctrl_sched(rd);
}

/* teardown: the same reset, for an unbind with no NSR in front */
static void
teardown_quiesce_step(sx_rdata_t *rd, udi_status_t st)
{
	sx_eng_t *e = &rd->eng[ENG_CTRL];

	if (rd->cstep++ == 0) {
		s_begin(e);
		s_reset(e);
		eng_run(e, rd->vm, 100, ctrl_step);
		return;
	}
	if (st != UDI_OK)
		udi_debug_printf("sxiemac: quiesce at unbind timed out\n");
	rd->cop = C_NONE;
	rd->td_step = TD_DETACH;
	teardown_step(rd);
}

static void
ctrl_step(sx_rdata_t *rd, udi_status_t st)
{
	switch (rd->cop) {
	case C_PROBE:		probe_step(rd, st); break;
	case C_ENABLE:		enable_step(rd, st); break;
	case C_LINK:		link_step(rd, st); break;
	case C_FILTER:		filter_step(rd, st); break;
	case C_RESET:		reset_step(rd, st); break;
	case C_DISABLE:		disable_step(rd, st); break;
	case C_TEARDOWN:	teardown_quiesce_step(rd, st); break;
	default:		udi_assert(0);
	}
}

static void
ctrl_start(sx_rdata_t *rd, udi_ubit8_t op)
{
	rd->cop = op;
	rd->cstep = 0;
	ctrl_step(rd, UDI_OK);
}

/* Start the next pending CTRL request, if the engine is free. */
static void
ctrl_sched(sx_rdata_t *rd)
{
	if (rd->cop != C_NONE || rd->eng[ENG_CTRL].busy)
		return;
	if (rd->td_step != TD_NONE) {
		idle_check(rd);
		return;
	}
	if (rd->want_disable) {
		rd->want_disable = FALSE;
		rd->req = 0;
		ctrl_start(rd, C_DISABLE);
	} else if (rd->unbind_cb != NULL) {
		idle_check(rd);
	} else if (rd->enable_cb != NULL) {
		rd->req &= ~REQ_RESET;
		ctrl_start(rd, C_ENABLE);
	} else if (!rd->enabled) {
		rd->req = 0;
	} else if (rd->req & REQ_RESET) {
		rd->req &= ~(REQ_RESET | REQ_LINK);
		ctrl_start(rd, C_RESET);
	} else if (rd->req & REQ_FILTER) {
		rd->req &= ~REQ_FILTER;
		ctrl_start(rd, C_FILTER);
	} else if (rd->req & REQ_LINK) {
		rd->req &= ~REQ_LINK;
		if (rd->up && rd->phy_addr != 0xFF)
			ctrl_start(rd, C_LINK);
	}
}

static void
ctrl_request(sx_rdata_t *rd, udi_ubit8_t req)
{
	rd->req |= req;
	ctrl_sched(rd);
}

/* ---- link status to the NSR ------------------------------------------ */

static void
status_cb_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	sx_rdata_t *rd = gcb->context;
	udi_nic_status_cb_t *s = UDI_MCB(new_cb, udi_nic_status_cb_t);

	rd->status_busy = FALSE;
	if (!rd->enabled || rd->unbind_cb != NULL || rd->td_step != TD_NONE) {
		udi_cb_free(new_cb);
		idle_check(rd);
		return;
	}
	rd->link_reported = rd->link_up;
	s->event = rd->link_up ? UDI_NIC_LINK_UP : UDI_NIC_LINK_DOWN;
	udi_nsr_status_ind(s);
	link_report(rd);
}

static void
link_report(sx_rdata_t *rd)
{
	if (!rd->enabled || rd->status_busy || rd->unbind_cb != NULL ||
	    rd->link_reported == rd->link_up)
		return;
	rd->status_busy = TRUE;
	udi_cb_alloc(status_cb_got, rd->eng[ENG_STAT].gcb, SX_CB_NIC_STATUS,
		     rd->nic_ctrl_ch);
}

/* ---- TX ------------------------------------------------------------------ */

static void tx_kick_done(sx_rdata_t *rd, udi_status_t st);
static void tx_kick_slots(udi_cb_t *gcb);

/*
 * The doorbell: sync the slots written since the last kick (OUT), hand
 * their descriptors to the DMA (CTL), sync the ring (OUT), then poll
 * demand (TX_CTL1 with DMA_START).
 */
static void
tx_kick(sx_rdata_t *rd)
{
	sx_eng_t *e = &rd->eng[ENG_TX];

	if (e->busy || rd->tx_kicking || !rd->up) {
		rd->tx_again = TRUE;
		return;
	}
	rd->tx_again = FALSE;
	if (rd->tx_own == rd->tx_prod)
		return;
	rd->tx_kicking = TRUE;
	tx_kick_slots(e->gcb);
}

static void
tx_kick_ring(udi_cb_t *gcb)
{
	sx_rdata_t *rd = gcb->context;
	sx_eng_t *e = &rd->eng[ENG_TX];

	rd->tx_kicking = FALSE;
	if (!rd->up || rd->unbind_cb != NULL || rd->td_step != TD_NONE) {
		idle_check(rd);
		return;
	}
	s_begin(e);
	W32(e, SX_TX_CTL1, SX_TX_CTL1_TX_MD | SX_TX_CTL1_NEXT_FRM |
	    SX_TX_CTL1_DMA_EN | SX_TX_CTL1_DMA_START);
	eng_run(e, rd->vm, 0, tx_kick_done);
}

static void
tx_kick_slots(udi_cb_t *gcb)
{
	sx_rdata_t *rd = gcb->context;
	int i;

	for (i = 0; i < SX_NTXD / 2; i++)
		if (rd->tx_dirty & (1UL << i)) {
			rd->tx_dirty &= ~(1UL << i);
			udi_dma_sync(tx_kick_slots, gcb,
				     rd->g[SX_G_TXBUF + i].dmah, 0, SX_GRANT,
				     UDI_DMA_OUT);
			return;
		}
	/* slots are out: now the descriptors may be handed over */
	if (rd->up && rd->unbind_cb == NULL)
		while (rd->tx_own != rd->tx_prod) {
			put_le32(txd(rd, rd->tx_own) + SX_D_STATUS,
				 SX_DESC_CTL);
			rd->tx_own = (udi_ubit16_t)((rd->tx_own + 1) %
						    SX_NTXD);
		}
	udi_dma_sync(tx_kick_ring, gcb, rd->g[0].dmah, 0,
		     SX_NTXD * SX_DESC_SIZE, UDI_DMA_OUT);
}

static void
tx_kick_done(sx_rdata_t *rd, udi_status_t st)
{
	(void)st;
	if (rd->unbind_cb != NULL || rd->td_step != TD_NONE) {
		idle_check(rd);
		return;
	}
	/* frames queued while the doorbell ran go on the ring now */
	tx_start_queued(rd);
	if (rd->tx_again)
		tx_kick(rd);
}

/* Return completed TX cbs (CTL clear again) to the NSR. */
static void
tx_reclaim_synced(udi_cb_t *gcb)
{
	sx_rdata_t *rd = gcb->context;
	udi_nic_tx_cb_t *head = NULL, *tail = NULL, *cb;
	udi_ubit32_t s;

	rd->txrec_busy = FALSE;
	while (rd->tx_cons != rd->tx_own) {
		s = get_le32(txd(rd, rd->tx_cons) + SX_D_STATUS);
		if (s & SX_DESC_CTL)
			break;
		if (s & SX_TXS_ERRORS)
			rd->tx_errors++;
		cb = rd->txd_cb[rd->tx_cons];
		rd->txd_cb[rd->tx_cons] = NULL;
		if (cb != NULL) {
			cb->chain = NULL;
			if (tail)
				tail->chain = cb;
			else
				head = cb;
			tail = cb;
			rd->tx_packets++;
		}
		rd->tx_cons = (udi_ubit16_t)((rd->tx_cons + 1) % SX_NTXD);
	}
	if (head != NULL) {
		if (rd->enabled && rd->unbind_cb == NULL)
			udi_nsr_tx_rdy(head);
		else {
			tail->chain = rd->tx_free;
			rd->tx_free = head;
		}
	}
	if (rd->unbind_cb != NULL || rd->td_step != TD_NONE) {
		idle_check(rd);
		return;
	}
	tx_start_queued(rd);
	if (rd->txrec_again) {
		rd->txrec_again = FALSE;
		tx_reclaim(rd);
	}
}

static void
tx_reclaim(sx_rdata_t *rd)
{
	if (rd->txrec_busy) {
		rd->txrec_again = TRUE;
		return;
	}
	if (rd->tx_cons == rd->tx_own)
		return;
	rd->txrec_busy = TRUE;
	udi_dma_sync(tx_reclaim_synced, rd->eng[ENG_TXREC].gcb,
		     rd->g[0].dmah, 0, SX_NTXD * SX_DESC_SIZE, UDI_DMA_IN);
}

/* Put one frame on the ring (not yet handed over); FALSE if no room. */
static udi_boolean_t
tx_put(sx_rdata_t *rd, udi_nic_tx_cb_t *cb)
{
	udi_ubit8_t *d, *slot;
	udi_size_t len = cb->tx_buf != NULL ? cb->tx_buf->buf_size : 0;
	udi_ubit16_t next = (udi_ubit16_t)((rd->tx_prod + 1) % SX_NTXD);
	sx_grant_t *g;
	int i = rd->tx_prod;

	if (next == rd->tx_cons)
		return FALSE;
	if (len < SX_MIN_FRAME || len > SX_MAX_FRAME) {
		/* not sendable: hand the cb straight back */
		rd->tx_discards++;
		cb->chain = NULL;
		udi_nsr_tx_rdy(cb);
		return TRUE;
	}
	g = tx_grant(rd, i);
	slot = (udi_ubit8_t *)g->va + (i & 1) * SX_BUFSZ;
	udi_buf_read(cb->tx_buf, 0, len, slot);
	if (len < SX_PAD_FRAME) {
		/* the MAC would pad too; QEMU's model does not */
		udi_memset(slot + len, 0, SX_PAD_FRAME - len);
		len = SX_PAD_FRAME;
	}
	rd->tx_dirty |= 1UL << (i / 2);
	d = txd(rd, i);
	put_le32(d + SX_D_STATUS, 0);
	put_le32(d + SX_D_LEN, (udi_ubit32_t)len | SX_TXL_FIR_DESC |
		 SX_TXL_LAST_DESC | SX_TXL_INT_CTL);
	put_le32(d + SX_D_ADDR, g->bus + (i & 1) * SX_BUFSZ);
	rd->txd_cb[i] = cb;
	rd->tx_prod = next;
	return TRUE;
}

static void
tx_start_queued(sx_rdata_t *rd)
{
	udi_boolean_t any = FALSE;
	udi_nic_tx_cb_t *cb;

	/* nothing goes on the ring while the link is down */
	while (rd->up && rd->link_up && !rd->tx_kicking &&
	       (cb = rd->txq_head) != NULL) {
		rd->txq_head = cb->chain;
		if (rd->txq_head == NULL)
			rd->txq_tail = NULL;
		cb->chain = NULL;
		if (!tx_put(rd, cb)) {
			cb->chain = rd->txq_head;
			rd->txq_head = cb;
			if (rd->txq_tail == NULL)
				rd->txq_tail = cb;
			break;
		}
		any = TRUE;
	}
	if (any || rd->tx_own != rd->tx_prod)
		tx_kick(rd);
}

/* Release every TX cb (reset/disable/unbind): on the ring and queued. */
static void
tx_release_all(sx_rdata_t *rd)
{
	udi_nic_tx_cb_t *cb, *head = NULL;
	int i;

	for (i = 0; i < SX_NTXD; i++)
		if ((cb = rd->txd_cb[i]) != NULL) {
			rd->txd_cb[i] = NULL;
			cb->chain = head;
			head = cb;
			rd->tx_discards++;
		}
	while ((cb = rd->txq_head) != NULL) {
		rd->txq_head = cb->chain;
		cb->chain = head;
		head = cb;
		rd->tx_discards++;
	}
	rd->txq_tail = NULL;
	rd->tx_cons = rd->tx_prod = rd->tx_own = 0;
	rd->tx_dirty = 0;
	if (head != NULL) {
		if (rd->enabled && rd->unbind_cb == NULL)
			udi_nsr_tx_rdy(head);
		else {
			cb = head;
			while (cb->chain)
				cb = cb->chain;
			cb->chain = rd->tx_free;
			rd->tx_free = head;
		}
	}
}

static void
sx_nd_tx_req(udi_nic_tx_cb_t *cb)
{
	sx_rdata_t *rd = UDI_GCB(cb)->context;
	udi_nic_tx_cb_t *next;

	for (; cb != NULL; cb = next) {
		next = cb->chain;
		cb->chain = NULL;
		if (rd->unbind_cb != NULL || !rd->nic_bound) {
			/* the NSR is going: keep it, freed at unbind */
			cb->chain = rd->tx_free;
			rd->tx_free = cb;
			continue;
		}
		if (rd->txq_tail)
			rd->txq_tail->chain = cb;
		else
			rd->txq_head = cb;
		rd->txq_tail = cb;
	}
	tx_start_queued(rd);
}

static void
sx_nd_exp_tx_req(udi_nic_tx_cb_t *cb)
{
	sx_nd_tx_req(cb);
}

static void
sx_nd_tx_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

/* ---- RX ------------------------------------------------------------------ */

static void rx_buf_done(udi_cb_t *gcb, udi_buf_t *new_buf);

static udi_ubit8_t *
rx_buf_va(sx_rdata_t *rd, int i)
{
	return (udi_ubit8_t *)rx_grant(rd, i)->va + (i & 1) * SX_BUFSZ;
}

/* Descriptor rx_next is consumed: pending until the next doorbell. */
static void
rx_recycle(sx_rdata_t *rd)
{
	rxd_prep(rd, rd->rx_next, FALSE);
	rd->rx_npend++;
	rd->rx_next = (udi_ubit16_t)((rd->rx_next + 1) % SX_NRXD);
}

static void rxk_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st,
		     udi_ubit16_t result);
static void rxk_k1_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st,
			udi_ubit16_t result);
static void rxk_handback(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st,
			 udi_ubit16_t result);

/* first pending descriptor */
static int
rx_pend_first(sx_rdata_t *rd)
{
	return (rd->rx_next + SX_NRXD - rd->rx_npend) % SX_NRXD;
}

/*
 * (2) The DMA is stopped (RX_BUF_UA was pending): X = the first
 * descriptor from rx_next on that the DMA still owns, looking only at the
 * ones not pending; the first pending one if there is none.  Then
 * RX_DESC_LIST = X (rxk_list label 2).
 */
static void
rxk_x_synced(udi_cb_t *gcb)
{
	sx_rdata_t *rd = gcb->context;
	udi_ubit32_t *m = rd->eng[ENG_RX].mem;
	int i, n, x = rx_pend_first(rd);

	for (n = 0, i = rd->rx_next; n < SX_NRXD - rd->rx_npend;
	     n++, i = (i + 1) % SX_NRXD)
		if (get_le32(rxd(rd, i) + SX_D_STATUS) & SX_DESC_CTL) {
			x = i;
			break;
		}
	rd->rx_restarts++;
	rd->rx_hidx = (udi_ubit16_t)x;
	m[2] = rxd_bus(rd, x);
	udi_pio_trans(rxk_handback, gcb, rd->rxk, 2, NULL, m);
}

/* (1) done: RX_BUF_UA was pending (result 1) or not */
static void
rxk_k1_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st,
	    udi_ubit16_t result)
{
	sx_rdata_t *rd = gcb->context;

	(void)buf;
	rd->rxk_ua = st == UDI_OK && result == 1;
	if (rd->rxk_ua) {
		udi_dma_sync(rxk_x_synced, gcb, rd->g[0].dmah,
			     SX_RXRING_OFF, SX_NRXD * SX_DESC_SIZE,
			     UDI_DMA_IN);
		return;
	}
	rxk_handback(gcb, NULL, st, 0);
}

static void
rxk_k3(udi_cb_t *gcb)
{
	sx_rdata_t *rd = gcb->context;

	udi_pio_trans(rxk_done, gcb, rd->rxk, 3, NULL,
		      rd->eng[ENG_RX].mem);
}

/* (3) hand the pending descriptors back, sync the ring out, (4) run */
static void
rxk_handback(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st,
	     udi_ubit16_t result)
{
	sx_rdata_t *rd = gcb->context;
	int q = rx_pend_first(rd), n = rd->rx_npend, h, i;

	(void)buf; (void)st; (void)result;
	if (!rd->up || rd->unbind_cb != NULL || rd->td_step != TD_NONE) {
		rd->rxk_busy = FALSE;
		idle_check(rd);
		return;
	}
	if (!rd->rxk_ua) {
		/* the DMA may run dry under us and go back to rx_hidx:
		 * a batch must not hold rx_hidx unless it starts there */
		h = (rd->rx_hidx + SX_NRXD - q) % SX_NRXD;
		if (h != 0 && h < n)
			n = h;
	}
	for (i = 0; i < n; i++)
		put_le32(rxd(rd, (q + i) % SX_NRXD) + SX_D_STATUS,
			 SX_DESC_CTL);
	rd->rx_npend = (udi_ubit16_t)(rd->rx_npend - n);
	udi_dma_sync(rxk_k3, gcb, rd->g[0].dmah, SX_RXRING_OFF,
		     SX_NRXD * SX_DESC_SIZE, UDI_DMA_OUT);
}

static void
rxk_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st,
	 udi_ubit16_t result)
{
	sx_rdata_t *rd = gcb->context;

	(void)buf; (void)st; (void)result;
	rd->rxk_busy = FALSE;
	if (rd->unbind_cb != NULL || rd->td_step != TD_NONE) {
		idle_check(rd);
		return;
	}
	if (rd->rxk_again || rd->rx_npend > 0)
		rx_tail_kick(rd);
}

/* the receive doorbell sequence, when anything is pending (or forced) */
static void
rx_tail_kick(sx_rdata_t *rd)
{
	udi_ubit32_t *m = rd->eng[ENG_RX].mem;

	if (rd->rxk_busy) {
		rd->rxk_again = TRUE;
		return;
	}
	rd->rxk_again = FALSE;
	if (!rd->up || rd->unbind_cb != NULL || rd->td_step != TD_NONE ||
	    (rd->rx_npend == 0 && !rd->rxk_force))
		return;
	rd->rxk_force = FALSE;
	rd->rxk_busy = TRUE;
	m[0] = SX_RX_CTL1_RX_MD | SX_RX_CTL1_DMA_EN | SX_RX_CTL1_DMA_START;
	m[1] = SX_RX_CTL1_RX_MD;
	udi_pio_trans(rxk_k1_done, rd->eng[ENG_RX].gcb, rd->rxk, 0, NULL, m);
}

static void
rx_scan_end(sx_rdata_t *rd)
{
	rd->rx_busy = FALSE;
	if (rd->unbind_cb != NULL || rd->td_step != TD_NONE || !rd->up) {
		idle_check(rd);
		return;
	}
	rx_tail_kick(rd);
	if (rd->rx_more)
		rx_kick(rd);
}

/* the buffer of rx_next is synced in: copy it into the cb's buffer */
static void
rx_buf_synced(udi_cb_t *gcb)
{
	sx_rdata_t *rd = gcb->context;
	udi_nic_rx_cb_t *cb = rd->rx_cur;
	udi_ubit8_t *p = rx_buf_va(rd, rd->rx_next);

	rd->rx_cb_match = (p[0] & p[1] & p[2] & p[3] & p[4] & p[5]) == 0xFF ?
			  UDI_NIC_RX_BROADCAST : (p[0] & 1) ?
			  UDI_NIC_RX_HASH : UDI_NIC_RX_EXACT;
	/* may call back before it returns */
	udi_buf_write(rx_buf_done, UDI_GCB(cb), p, rd->rx_cur_len,
		      cb->rx_buf, 0, cb->rx_buf != NULL ?
		      cb->rx_buf->buf_size : 0, rd->buf_path);
}

/* the RX ring is synced in: look at descriptors from rx_next on */
static void
rx_scan_synced(udi_cb_t *gcb)
{
	sx_rdata_t *rd = gcb->context;
	udi_nic_rx_cb_t *cb;
	udi_ubit32_t s, len;
	int i;

	for (;;) {
		if (!rd->up || rd->unbind_cb != NULL || rd->td_step != TD_NONE)
			break;
		if (rd->rx_npend >= SX_NRXD)
			break;		/* all consumed: rx_next is pending */
		i = rd->rx_next;
		s = get_le32(rxd(rd, i) + SX_D_STATUS);
		if (s & SX_DESC_CTL)
			break;
		len = SX_RXS_FRM_LEN(s);
		if ((s & SX_RXS_DROP) || !(s & SX_RXS_FIR_DESC) ||
		    !(s & SX_RXS_LAST_DESC) || len < SX_MIN_FRAME + SX_FCS ||
		    len > SX_MAX_RX) {
			/* errored, or a frame spanning descriptors */
			rd->rx_errors++;
			rx_recycle(rd);
			continue;
		}
		if ((cb = rd->rx_head) == NULL)
			break;			/* rx_rdy will kick */
		rd->rx_head = cb->chain;
		if (rd->rx_head == NULL)
			rd->rx_tail = NULL;
		cb->chain = NULL;
		rd->rx_cur = cb;
		rd->rx_cur_len = (udi_ubit16_t)(len - SX_FCS);
		rd->rx_cb_gen = rd->rx_gen;
		udi_dma_sync(rx_buf_synced, gcb, rx_grant(rd, i)->dmah,
			     (i & 1) * SX_BUFSZ, SX_BUFSZ, UDI_DMA_IN);
		return;
	}
	rx_scan_end(rd);
}

static void
rx_kick(sx_rdata_t *rd)
{
	if (rd->rx_busy) {
		rd->rx_more = TRUE;
		return;
	}
	rd->rx_more = FALSE;
	if (!rd->up || rd->unbind_cb != NULL || rd->td_step != TD_NONE)
		return;
	rd->rx_busy = TRUE;
	udi_dma_sync(rx_scan_synced, rd->eng[ENG_RXSCAN].gcb, rd->g[0].dmah,
		     SX_RXRING_OFF, SX_NRXD * SX_DESC_SIZE, UDI_DMA_IN);
}

static void
rx_buf_done(udi_cb_t *gcb, udi_buf_t *new_buf)
{
	sx_rdata_t *rd = gcb->context;
	udi_nic_rx_cb_t *cb = UDI_MCB(gcb, udi_nic_rx_cb_t);

	cb->rx_buf = new_buf;
	cb->rx_status = 0;
	cb->rx_valid = 0;
	cb->addr_match = rd->rx_cb_match;
	rd->rx_cur = NULL;
	if (rd->rx_cb_gen != rd->rx_gen)	/* the ring was reset under the
						 * copy: the data may be torn */
		cb->rx_status = UDI_NIC_RX_OTHER_ERR;
	if (rd->unbind_cb != NULL || !rd->nic_bound) {
		/* the NSR is going: the cb is ours to free (netmap.c) */
		if (new_buf != NULL)
			udi_buf_free(new_buf);
		udi_cb_free(gcb);
		rx_scan_end(rd);
		return;
	}
	rd->rx_packets++;
	if (rd->rx_cb_gen == rd->rx_gen)
		rx_recycle(rd);
	/* (else the rings were reset meanwhile: deliver it marked) */
	udi_nsr_rx_ind(cb);
	if (rd->td_step != TD_NONE || !rd->up) {
		rx_scan_end(rd);
		return;
	}
	/* on to the next descriptor: sync the ring in again */
	udi_dma_sync(rx_scan_synced, rd->eng[ENG_RXSCAN].gcb, rd->g[0].dmah,
		     SX_RXRING_OFF, SX_NRXD * SX_DESC_SIZE, UDI_DMA_IN);
}

static void
sx_nd_rx_rdy(udi_nic_rx_cb_t *cb)
{
	sx_rdata_t *rd = UDI_GCB(cb)->context;
	udi_nic_rx_cb_t *next;

	if (rd->unbind_cb != NULL || !rd->nic_bound) {
		/* late (the NSR is going): free them */
		for (; cb != NULL; cb = next) {
			next = cb->chain;
			if (cb->rx_buf != NULL)
				udi_buf_free(cb->rx_buf);
			udi_cb_free(UDI_GCB(cb));
		}
		return;
	}
	if (rd->rx_tail)
		rd->rx_tail->chain = cb;
	else
		rd->rx_head = cb;
	while (cb->chain)
		cb = cb->chain;
	rd->rx_tail = cb;
	rx_kick(rd);
}

static void
sx_nd_rx_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

/* ---- interrupts --------------------------------------------------------- */

static void
sx_intr_event_ind(udi_intr_event_cb_t *cb, udi_ubit8_t flags)
{
	sx_rdata_t *rd = UDI_GCB(cb)->context;
	udi_ubit16_t r = cb->intr_result;

	(void)flags;
	rd->n_intr++;
	if (rd->up) {
		if (r & SX_INT_RX)
			rx_kick(rd);
		if (r & (SX_INT_TX | SX_INT_TX_BUF_UA))
			tx_reclaim(rd);
	}
	udi_intr_event_rdy(cb);
}

static void
sx_intr_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

/* SX_TICK_MS: link poll, RX/TX safety net, TX watchdog. */
static void
sx_tick(void *context, udi_ubit32_t nmissed)
{
	sx_rdata_t *rd = context;

	(void)nmissed;
#if SX_DIAG
	udi_debug_printf("sxiemac: diag up %d en %d link %d cop %d req %x "
			 "rx_next %d busy %d/%d tx %d/%d/%d intr %u "
			 "restarts %u\n", rd->up, rd->enabled, rd->link_up,
			 rd->cop, rd->req, rd->rx_next, rd->rx_busy,
			 rd->rxk_busy, rd->tx_cons, rd->tx_own, rd->tx_prod,
			 (unsigned)rd->n_intr, (unsigned)rd->rx_restarts);
#endif
	if (!rd->up || rd->unbind_cb != NULL)
		return;
	ctrl_request(rd, REQ_LINK);
	rx_kick(rd);
	rd->rxk_force = TRUE;		/* a poll demand per tick */
	rx_tail_kick(rd);
	tx_reclaim(rd);
	tx_start_queued(rd);
	if (rd->tx_cons != rd->tx_own && rd->link_up) {
		if (rd->tx_cons == rd->tx_cons_seen) {
			if (++rd->tx_stall_ticks >= SX_TX_WATCHDOG) {
				udi_debug_printf("sxiemac: transmit "
						 "stalled\n");
				rd->tx_stall_ticks = 0;
				rd->up = FALSE;
				ctrl_request(rd, REQ_RESET);
				return;
			}
		} else
			rd->tx_stall_ticks = 0;
		rd->tx_cons_seen = rd->tx_cons;
	} else
		rd->tx_stall_ticks = 0;
}

/* ---- management --------------------------------------------------------- */

static void
sx_usage_ind(udi_usage_cb_t *cb, udi_ubit8_t resource_level)
{
	(void)resource_level;
	udi_usage_res(cb);
}

static void
set_attr_str(udi_instance_attr_list_t *a, const char *name, const char *v)
{
	udi_strcpy(a->attr_name, name);
	udi_strcpy((char *)a->attr_value, v);
	a->attr_length = udi_strlen(v) + 1;
	a->attr_type = UDI_ATTR_STRING;
}

static void
sx_enumerate_req(udi_enumerate_cb_t *cb, udi_ubit8_t level)
{
	sx_rdata_t *rd = UDI_GCB(cb)->context;
	udi_instance_attr_list_t *a = cb->attr_list;
	static const char hex[] = "0123456789ABCDEF";
	char id[13];
	int i;

	switch (level) {
	case UDI_ENUMERATE_START:
	case UDI_ENUMERATE_START_RESCAN:
		udi_strcpy(a->attr_name, "if_num");
		UDI_ATTR32_SET(a->attr_value, 0);
		a->attr_length = sizeof (udi_ubit32_t);
		a->attr_type = UDI_ATTR_UBIT32;
		a++;
		set_attr_str(a, "if_media", "eth");
		a++;
		for (i = 0; i < 6; i++) {
			id[2 * i] = hex[rd->mac[i] >> 4];
			id[2 * i + 1] = hex[rd->mac[i] & 15];
		}
		id[12] = 0;
		set_attr_str(a, "identifier", id);
		a++;
		set_attr_str(a, "address_locator", "0");
		a++;
		cb->attr_valid_length = (udi_ubit8_t)(a - cb->attr_list);
		udi_enumerate_ack(cb, UDI_ENUMERATE_OK, SX_OPS_CTRL);
		break;
	case UDI_ENUMERATE_NEXT:
		udi_enumerate_ack(cb, UDI_ENUMERATE_DONE, 0);
		break;
	case UDI_ENUMERATE_RELEASE:
		udi_enumerate_ack(cb, UDI_ENUMERATE_RELEASED, 0);
		break;
	default:
		udi_enumerate_ack(cb, UDI_ENUMERATE_FAILED, 0);
		break;
	}
}

/*
 * UDI_DMGMT_UNBIND (the NSR is gone): wait for every flow, quiesce the
 * MAC (reset), stop the tick, detach the interrupt, unbind from the bus,
 * free everything, ack.
 */
static void td_detach_cb(udi_cb_t *gcb, udi_cb_t *new_cb);

static udi_boolean_t
engines_idle(sx_rdata_t *rd)
{
	int i;

	for (i = 0; i < ENG_VM; i++)
		if (rd->eng[i].busy)
			return FALSE;
	return rd->cop == C_NONE && !rd->status_busy && !rd->rx_busy &&
	       !rd->rxk_busy && !rd->tx_kicking && !rd->txrec_busy;
}

/* A flow finished: an unbind or a teardown may be waiting for that. */
static void
idle_check(sx_rdata_t *rd)
{
	if (rd->unbind_cb != NULL)
		unbind_try(rd);
	else if (rd->td_step == TD_WAIT)
		teardown_step(rd);
}

static void
free_all(sx_rdata_t *rd)
{
	udi_nic_tx_cb_t *t;
	udi_nic_rx_cb_t *r;
	int i;

	/*
	 * TX cbs still on the ring or queued (an UDI_DMGMT_UNBIND with no
	 * udi_nd_unbind_req before it): onto tx_free, freed below.  The
	 * MAC is reset by now (or never started: bind_fail).
	 */
	rd->enabled = FALSE;
	tx_release_all(rd);
	for (i = 0; i < rd->n_grant; i++)
		udi_dma_free(rd->g[i].dmah);
	rd->n_grant = 0;
	if (rd->have_path)
		udi_buf_path_free(rd->buf_path);
	rd->have_path = FALSE;
	/* (the preprocessing handle went to the bridge with
	 * udi_intr_attach_req once attached: not ours to unmap then) */
	if (rd->have_isr && !rd->intr_attached)
		udi_pio_unmap(rd->isr);
	if (rd->have_vm)
		udi_pio_unmap(rd->vm);
	if (rd->have_rxk)
		udi_pio_unmap(rd->rxk);
	rd->have_isr = rd->have_vm = rd->have_rxk = FALSE;
	udi_dma_constraints_free(rd->constraints);
	rd->constraints = UDI_NULL_DMA_CONSTRAINTS;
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
	for (i = 0; i < ENG_N; i++) {
		if (rd->eng[i].mem != NULL)
			udi_mem_free(rd->eng[i].mem);
		rd->eng[i].mem = NULL;
		if (rd->eng[i].gcb != NULL)
			udi_cb_free(rd->eng[i].gcb);
		rd->eng[i].gcb = NULL;
	}
}

static void
teardown_step(sx_rdata_t *rd)
{
	udi_mgmt_cb_t *m;

	switch (rd->td_step) {
	case TD_WAIT:
		if (rd->tick_on) {
			udi_timer_cancel(rd->eng[ENG_TICK].gcb);
			rd->tick_on = FALSE;
		}
		rd->up = FALSE;
		rd->enabled = FALSE;
		if (!engines_idle(rd) || rd->unbind_cb != NULL)
			return;		/* idle_check calls again */
		rd->td_step = TD_QUIESCE;
		ctrl_start(rd, C_TEARDOWN);
		return;
	case TD_DETACH:
		if (rd->intr_attached) {
			udi_cb_alloc(td_detach_cb, rd->eng[ENG_STAT].gcb,
				     SX_CB_INTR_DETACH, rd->bind_gcb->channel);
			return;
		}
		rd->td_step = TD_UNBIND;
		/* FALLTHROUGH */
	case TD_UNBIND:
		rd->td_step = TD_FREE;
		udi_bus_unbind_req(UDI_MCB(rd->bind_gcb, udi_bus_bind_cb_t));
		return;
	case TD_FREE:
		free_all(rd);
		m = rd->unbind_mgmt;
		rd->unbind_mgmt = NULL;
		rd->td_step = TD_NONE;
		udi_debug_printf("sxiemac: unbound: %u tx, %u rx, %u/%u "
				 "errors\n", (unsigned)rd->tx_packets,
				 (unsigned)rd->rx_packets,
				 (unsigned)rd->tx_errors,
				 (unsigned)rd->rx_errors);
		udi_debug_printf("sxiemac: %u interrupts, %u resets, %u RX "
				 "restarts\n", (unsigned)rd->n_intr,
				 (unsigned)rd->resets,
				 (unsigned)rd->rx_restarts);
		udi_devmgmt_ack(m, 0, UDI_OK);
		return;
	default:
		return;
	}
}

static void
td_detach_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	udi_intr_detach_cb_t *d = UDI_MCB(new_cb, udi_intr_detach_cb_t);

	new_cb->context = gcb->context;
	d->interrupt_idx = SX_IRQ_IDX;
	udi_intr_detach_req(d);
}

static void
sx_intr_detach_ack(udi_intr_detach_cb_t *cb)
{
	sx_rdata_t *rd = UDI_GCB(cb)->context;

	udi_cb_free(UDI_GCB(cb));
	rd->intr_attached = FALSE;
	udi_channel_close(rd->intr_channel);
	rd->intr_channel = UDI_NULL_CHANNEL;
	rd->have_isr = FALSE;		/* the bridge released it */
	rd->td_step = TD_UNBIND;
	teardown_step(rd);
}

static void
sx_bus_unbind_ack(udi_bus_bind_cb_t *cb)
{
	sx_rdata_t *rd = UDI_GCB(cb)->context;

	if (rd->unbind_mgmt != NULL) {
		rd->bind_gcb = NULL;
		udi_cb_free(UDI_GCB(cb));
		teardown_step(rd);
	}
}

static void
sx_devmgmt_req(udi_mgmt_cb_t *cb, udi_ubit8_t mgmt_op, udi_ubit8_t parent_id)
{
	sx_rdata_t *rd = UDI_GCB(cb)->context;

	(void)parent_id;
	if (mgmt_op != UDI_DMGMT_UNBIND || rd->unbind_mgmt != NULL ||
	    rd->bind_gcb == NULL) {
		udi_devmgmt_ack(cb, 0, UDI_OK);
		return;
	}
	udi_debug_printf("sxiemac: unbind\n");
	rd->unbind_mgmt = cb;
	rd->want_disable = FALSE;
	rd->enable_cb = NULL;
	rd->req = 0;
	rd->td_step = TD_WAIT;
	teardown_step(rd);
}

static void
sx_final_cleanup_req(udi_mgmt_cb_t *cb)
{
	udi_final_cleanup_ack(cb);
}

/* ---- parent (bus) bind ------------------------------------------------- */

static void bind_gcb_got(udi_cb_t *gcb, udi_cb_t *new_cb);
static void bind_mem_got(udi_cb_t *gcb, void *mem);
static void bind_path_got(udi_cb_t *gcb, udi_buf_path_t path);
static void bind_attr_got(udi_cb_t *gcb, udi_instance_attr_type_t type,
			  udi_size_t len);
static void bind_pio_got(udi_cb_t *gcb, udi_pio_handle_t h);
static void bind_constraints(udi_cb_t *gcb, udi_dma_constraints_t c,
			     udi_status_t st);
static void bind_dma_got(udi_cb_t *gcb, udi_dma_handle_t h, void *mem,
			 udi_size_t gap, udi_boolean_t single,
			 udi_scgth_t *sg, udi_boolean_t must_swap);
static void bind_intr_channel(udi_cb_t *gcb, udi_channel_t ch);
static void bind_intr_attach(udi_cb_t *gcb, udi_cb_t *new_cb);
static void bind_event_cb(udi_cb_t *gcb, udi_cb_t *new_cb);

/*
 * A failed bind frees what it allocated (except the bus bind, which the
 * MA tears down with the channel) and fails the CHANNEL_BOUND event.
 */
static void
bind_fail(sx_rdata_t *rd, udi_status_t st)
{
	udi_cb_t *ev = rd->active_cb;

	if (rd->tick_on) {
		udi_timer_cancel(rd->eng[ENG_TICK].gcb);
		rd->tick_on = FALSE;
	}
	if (!rd->intr_attached)
		free_all(rd);
	rd->active_cb = NULL;
	udi_channel_event_complete(UDI_MCB(ev, udi_channel_event_cb_t), st);
}

static void
sx_bus_channel_event_ind(udi_channel_event_cb_t *cb)
{
	sx_rdata_t *rd = UDI_GCB(cb)->context;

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
sx_bus_bind_ack(udi_bus_bind_cb_t *cb, udi_dma_constraints_t constraints,
		udi_ubit8_t endianness, udi_status_t st)
{
	sx_rdata_t *rd = UDI_GCB(cb)->context;

	(void)endianness;
	if (st != UDI_OK) {
		udi_channel_event_complete(UDI_MCB(rd->active_cb,
					   udi_channel_event_cb_t), st);
		return;
	}
	rd->bind_gcb = UDI_GCB(cb);
	rd->constraints = constraints;
	rd->phy_addr = 0xFF;
	rd->mdc_div = SX_MDIO_DIV_128;
	rd->init_i = 0;
	udi_cb_alloc(bind_gcb_got, rd->bind_gcb, SX_CB_GCB, UDI_NULL_CHANNEL);
}

static void
bind_gcb_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	sx_rdata_t *rd = gcb->context;

	new_cb->context = rd;
	rd->eng[rd->init_i].gcb = new_cb;
	if (++rd->init_i < ENG_N) {
		udi_cb_alloc(bind_gcb_got, gcb, SX_CB_GCB, UDI_NULL_CHANNEL);
		return;
	}
	udi_buf_path_alloc(bind_path_got, gcb);
}

static void
bind_path_got(udi_cb_t *gcb, udi_buf_path_t path)
{
	sx_rdata_t *rd = gcb->context;

	rd->buf_path = path;
	rd->have_path = TRUE;
	rd->init_i = 0;
	udi_mem_alloc(bind_mem_got, gcb, VM_MEMSIZE, UDI_MEM_MOVABLE);
}

/* the platform attributes the driver reads (udi_x_platform.h) */
static const char *const plat_attr_names[] = {
	"plat_clock_frequency", "plat_reg0_size"
};

static void
bind_mem_got(udi_cb_t *gcb, void *mem)
{
	sx_rdata_t *rd = gcb->context;

	rd->eng[rd->init_i].mem = mem;
	if (++rd->init_i < ENG_SCRIPTS) {
		udi_mem_alloc(bind_mem_got, gcb, VM_MEMSIZE, UDI_MEM_MOVABLE);
		return;
	}
	rd->init_i = 0;
	udi_instance_attr_get(bind_attr_got, gcb, plat_attr_names[0], 0,
			      rd->attr, sizeof (rd->attr));
}

static void
bind_attr_got(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t len)
{
	sx_rdata_t *rd = gcb->context;
	udi_ubit32_t v = (type == UDI_ATTR_UBIT32 && len == 4) ?
		UDI_ATTR32_GET(rd->attr) : 0;

	if (rd->init_i == 0)
		rd->clk_hz = v;
	else
		rd->reg_size = v;
	if (++rd->init_i < (int)NELEM(plat_attr_names)) {
		udi_instance_attr_get(bind_attr_got, gcb,
				      plat_attr_names[rd->init_i], 0,
				      rd->attr, sizeof (rd->attr));
		return;
	}
	if (rd->reg_size != 0 && rd->reg_size < SX_REGS_LEN) {
		udi_debug_printf("sxiemac: reg[0] is only 0x%x bytes\n",
				 (unsigned)rd->reg_size);
		bind_fail(rd, UDI_STAT_CANNOT_BIND);
		return;
	}
	/* MDC = bus clock / ratio, at most 2.5 MHz (dwxe_attach) */
	rd->mdc_div = rd->clk_hz == 0 || rd->clk_hz > 160000000UL ?
		SX_MDIO_DIV_128 : rd->clk_hz > 80000000UL ? SX_MDIO_DIV_64 :
		rd->clk_hz > 40000000UL ? SX_MDIO_DIV_32 : SX_MDIO_DIV_16;
	udi_debug_printf("sxiemac: reg[0] 0x%x bytes, bus clock %u Hz%s, MDC "
			 "ratio %u\n", (unsigned)rd->reg_size,
			 (unsigned)rd->clk_hz, rd->clk_hz ? "" : " (unknown)",
			 16U << rd->mdc_div);
	rd->init_i = 0;
	udi_pio_map(bind_pio_got, gcb, SX_REGSET, 0, SX_REGS_LEN, vm_list,
		    NELEM(vm_list), UDI_PIO_LITTLE_ENDIAN, 0, 0);
}

static void
bind_pio_got(udi_cb_t *gcb, udi_pio_handle_t h)
{
	sx_rdata_t *rd = gcb->context;
	static const udi_dma_constraints_attr_spec_t attrs[] = {
		{ UDI_DMA_ADDRESSABLE_BITS, 32 },
		{ UDI_DMA_SCGTH_MAX_ELEMENTS, 1 },
		{ UDI_DMA_SCGTH_FORMAT, UDI_SCGTH_32 | UDI_SCGTH_DRIVER_MAPPED },
		{ UDI_DMA_ELEMENT_ALIGNMENT_BITS, 6 },
		{ UDI_DMA_ELEMENT_LENGTH_BITS, 13 }
	};

	switch (rd->init_i++) {
	case 0:
		rd->vm = h;
		rd->have_vm = TRUE;
		udi_pio_map(bind_pio_got, gcb, SX_REGSET, 0, SX_REGS_LEN,
			    isr_list, NELEM(isr_list), UDI_PIO_LITTLE_ENDIAN,
			    0, 0);
		return;
	case 1:
		rd->isr = h;
		rd->have_isr = TRUE;
		udi_pio_map(bind_pio_got, gcb, SX_REGSET, 0, SX_REGS_LEN,
			    rxk_list, NELEM(rxk_list), UDI_PIO_LITTLE_ENDIAN,
			    0, 0);
		return;
	default:
		rd->rxk = h;
		rd->have_rxk = TRUE;
		udi_dma_constraints_attr_set(bind_constraints, gcb,
			rd->constraints, attrs, NELEM(attrs), 0);
		return;
	}
}

static void
bind_constraints(udi_cb_t *gcb, udi_dma_constraints_t c, udi_status_t st)
{
	sx_rdata_t *rd = gcb->context;

	rd->constraints = c;
	if (st != UDI_OK) {
		bind_fail(rd, st);
		return;
	}
	rd->n_grant = 0;
	udi_dma_mem_alloc(bind_dma_got, gcb, c, UDI_DMA_IN | UDI_DMA_OUT |
			  UDI_DMA_LITTLE_ENDIAN, 1, SX_GRANT, 0);
}

static void
bind_dma_got(udi_cb_t *gcb, udi_dma_handle_t h, void *mem, udi_size_t gap,
	     udi_boolean_t single, udi_scgth_t *sg, udi_boolean_t must_swap)
{
	sx_rdata_t *rd = gcb->context;
	sx_grant_t *g = &rd->g[rd->n_grant];

	(void)gap; (void)must_swap;
	if (mem == NULL || !single || sg->scgth_num_elements != 1 ||
	    !(sg->scgth_format & UDI_SCGTH_32) ||
	    sg->scgth_elements.el32p[0].block_length < SX_GRANT) {
		udi_debug_printf("sxiemac: DMA grant %d unusable\n",
				 (int)rd->n_grant);
		if (mem != NULL)
			udi_dma_free(h);
		bind_fail(rd, UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	g->va = mem;
	g->dmah = h;
	g->bus = sg->scgth_elements.el32p[0].block_busaddr;
	if (++rd->n_grant < SX_NGRANT) {
		udi_dma_mem_alloc(bind_dma_got, gcb, rd->constraints,
				  UDI_DMA_IN | UDI_DMA_OUT |
				  UDI_DMA_LITTLE_ENDIAN, 1, SX_GRANT, 0);
		return;
	}
	/* MAC probe on the CTRL engine; continues in bind_continue */
	ctrl_start(rd, C_PROBE);
}

static void
bind_continue(sx_rdata_t *rd)
{
	udi_channel_spawn(bind_intr_channel, rd->bind_gcb,
			  rd->bind_gcb->channel, 0, SX_OPS_IRQ, rd);
}

static void
bind_intr_channel(udi_cb_t *gcb, udi_channel_t ch)
{
	sx_rdata_t *rd = gcb->context;

	rd->intr_channel = ch;
	udi_cb_alloc(bind_intr_attach, gcb, SX_CB_INTR, gcb->channel);
}

static void
bind_intr_attach(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	sx_rdata_t *rd = gcb->context;
	udi_intr_attach_cb_t *a = UDI_MCB(new_cb, udi_intr_attach_cb_t);

	a->interrupt_idx = SX_IRQ_IDX;
	a->min_event_pend = 2;
	a->preprocessing_handle = rd->isr;
	udi_intr_attach_req(a);
}

static void
sx_intr_attach_ack(udi_intr_attach_cb_t *cb, udi_status_t st)
{
	sx_rdata_t *rd = UDI_GCB(cb)->context;

	udi_cb_free(UDI_GCB(cb));
	if (st != UDI_OK) {
		udi_channel_close(rd->intr_channel);
		bind_fail(rd, st);
		return;
	}
	rd->intr_attached = TRUE;
	rd->n_intr_event_cb = 0;
	udi_cb_alloc(bind_event_cb, rd->bind_gcb, SX_CB_INTR_EVENT,
		     rd->intr_channel);
}

static void
bind_event_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	sx_rdata_t *rd = gcb->context;
	udi_time_t t;

	udi_intr_event_rdy(UDI_MCB(new_cb, udi_intr_event_cb_t));
	if (++rd->n_intr_event_cb < SX_NUM_INTR_EVENT_CBS) {
		udi_cb_alloc(bind_event_cb, gcb, SX_CB_INTR_EVENT,
			     rd->intr_channel);
		return;
	}
	t.seconds = SX_TICK_MS / 1000;
	t.nanoseconds = (SX_TICK_MS % 1000) * 1000000UL;
	udi_timer_start_repeating(sx_tick, rd->eng[ENG_TICK].gcb, t);
	rd->tick_on = TRUE;
	udi_channel_event_complete(UDI_MCB(rd->active_cb,
				   udi_channel_event_cb_t), UDI_OK);
	rd->active_cb = NULL;
}

/* ---- NIC control ---------------------------------------------------------- */

static void nic_bind_tx_ch(udi_cb_t *gcb, udi_channel_t ch);
static void nic_bind_rx_ch(udi_cb_t *gcb, udi_channel_t ch);
static void nic_bind_tx_cb(udi_cb_t *gcb, udi_cb_t *new_cb);

static void
sx_nd_ctrl_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

static void
sx_nd_bind_req(udi_nic_bind_cb_t *cb, udi_index_t tx_idx, udi_index_t rx_idx)
{
	udi_cb_t *gcb = UDI_GCB(cb);
	sx_rdata_t *rd = gcb->context;

	rd->nic_ctrl_ch = gcb->channel;
	rd->rx_chan_index = rx_idx;
	udi_channel_spawn(nic_bind_tx_ch, gcb, gcb->channel, tx_idx,
			  SX_OPS_TX, rd);
}

static void
nic_bind_tx_ch(udi_cb_t *gcb, udi_channel_t ch)
{
	sx_rdata_t *rd = gcb->context;

	rd->tx_channel = ch;
	udi_channel_spawn(nic_bind_rx_ch, gcb, gcb->channel, rd->rx_chan_index,
			  SX_OPS_RX, rd);
}

static void
nic_bind_rx_ch(udi_cb_t *gcb, udi_channel_t ch)
{
	sx_rdata_t *rd = gcb->context;

	rd->rx_channel = ch;
	rd->n_tx_cbs = 0;
	udi_cb_alloc(nic_bind_tx_cb, gcb, SX_CB_NIC_TX, rd->tx_channel);
}

static void
nic_bind_tx_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	sx_rdata_t *rd = gcb->context;
	udi_nic_tx_cb_t *t = UDI_MCB(new_cb, udi_nic_tx_cb_t);
	udi_nic_bind_cb_t *cb;

	t->chain = rd->tx_free;
	rd->tx_free = t;
	if (++rd->n_tx_cbs < SX_NTXCB) {
		udi_cb_alloc(nic_bind_tx_cb, gcb, SX_CB_NIC_TX,
			     rd->tx_channel);
		return;
	}
	cb = UDI_MCB(gcb, udi_nic_bind_cb_t);
	cb->media_type = UDI_NIC_FASTETHER;	/* internal PHY: 10/100 */
	cb->min_pdu_size = 0;
	cb->max_pdu_size = 0;
	cb->rx_hw_threshold = 2;
	cb->capabilities = 0;		/* no checksum offload */
	cb->max_perfect_multicast = 0;
	cb->max_total_multicast = SX_MAX_MCAST;
	cb->mac_addr_len = 6;
	udi_memcpy(cb->mac_addr, rd->mac, 6);
	rd->nic_bound = TRUE;
	udi_nsr_bind_ack(cb, UDI_OK);
}

/*
 * udi_nd_unbind_req: the NSR goes away.  Stop the MAC (a reset: no DMA
 * after it), wait for every flow that holds one of the NSR's cbs, then
 * free the receive cbs we hold (theirs, handed to us: netmap.c expects
 * the ND to free them) and the transmit cbs we hold (ours).
 */
static void
unbind_try(sx_rdata_t *rd)
{
	udi_nic_rx_cb_t *r;
	udi_nic_tx_cb_t *t;
	udi_nic_cb_t *cb;

	if (rd->unbind_cb == NULL || !engines_idle(rd) || rd->want_disable)
		return;
	while ((r = rd->rx_head) != NULL) {
		rd->rx_head = r->chain;
		if (r->rx_buf != NULL)
			udi_buf_free(r->rx_buf);
		udi_cb_free(UDI_GCB(r));
	}
	rd->rx_tail = NULL;
	while ((t = rd->tx_free) != NULL) {
		rd->tx_free = t->chain;
		if (t->tx_buf != NULL)
			udi_buf_free(t->tx_buf);
		udi_cb_free(UDI_GCB(t));
	}
	cb = rd->unbind_cb;
	rd->unbind_cb = NULL;
	rd->nic_bound = FALSE;
	/* a region's end destroys its bind channels only */
	if (rd->tx_channel != UDI_NULL_CHANNEL)
		udi_channel_close(rd->tx_channel);
	if (rd->rx_channel != UDI_NULL_CHANNEL)
		udi_channel_close(rd->rx_channel);
	rd->tx_channel = rd->rx_channel = UDI_NULL_CHANNEL;
	udi_nsr_unbind_ack(cb, UDI_OK);
	if (rd->unbind_mgmt != NULL)
		teardown_step(rd);
}

static void
sx_nd_unbind_req(udi_nic_cb_t *cb)
{
	sx_rdata_t *rd = UDI_GCB(cb)->context;

	rd->unbind_cb = cb;
	rd->enabled = FALSE;
	rd->up = FALSE;
	rd->link_up = rd->link_reported = FALSE;
	rd->req = 0;
	if (rd->enable_cb != NULL) {
		/* an enable not finished: refuse it (netmap frees the cb) */
		udi_nic_cb_t *e = rd->enable_cb;

		rd->enable_cb = NULL;
		udi_nsr_enable_ack(e, UDI_STAT_ABORTED);
	}
	rd->want_disable = TRUE;
	ctrl_sched(rd);
	unbind_try(rd);
}

static void
sx_nd_enable_req(udi_nic_cb_t *cb)
{
	sx_rdata_t *rd = UDI_GCB(cb)->context;

	rd->enable_cb = cb;
	ctrl_sched(rd);
}

static void sx_disable(sx_rdata_t *rd);

static void
sx_nd_disable_req(udi_nic_cb_t *cb)
{
	sx_rdata_t *rd = UDI_GCB(cb)->context;

	/* udi_nd_disable_req has no ack: the cb is ours to free (as
	 * shrkudi and pseudond do) */
	udi_cb_free(UDI_GCB(cb));
	sx_disable(rd);
}

/*
 * The disable wins over an enable still pending: one not started yet is
 * acknowledged now (and never runs); one running is acknowledged by
 * enable_step without enabling.  Either way the disable runs after it
 * and the instance ends disabled (enabled FALSE).
 */
static void
sx_disable(sx_rdata_t *rd)
{
	udi_nic_cb_t *e = rd->enable_cb;

	if (e != NULL && rd->cop != C_ENABLE) {
		rd->enable_cb = NULL;
		udi_nsr_enable_ack(e, UDI_OK);
	}
	rd->enabled = FALSE;
	rd->up = FALSE;
	rd->link_up = rd->link_reported = FALSE;
	rd->req = 0;
	rd->want_disable = TRUE;
	ctrl_sched(rd);
}

/*
 * The multicast hash (dwxe_iff): the bit-reversed complement of the
 * little-endian CRC-32 of the address, top 6 bits; bins 0-31 in
 * RX_HASH1, 32-63 in RX_HASH0.
 */
static udi_ubit32_t
crc32_le(const udi_ubit8_t *a, int n)
{
	udi_ubit32_t crc = 0xFFFFFFFFUL;
	int i, b;

	for (i = 0; i < n; i++) {
		crc ^= a[i];
		for (b = 0; b < 8; b++)
			crc = (crc >> 1) ^ ((crc & 1) ? 0xEDB88320UL : 0);
	}
	return crc;
}

static void
hash_add(sx_rdata_t *rd, const udi_ubit8_t *a)
{
	udi_ubit32_t c = ~crc32_le(a, 6), h = 0;
	int b;

	for (b = 0; b < 6; b++)		/* bitrev32(~crc) >> 26 */
		if (c & (1UL << b))
			h |= 1UL << (5 - b);
	rd->hash[(h >> 5) ? 0 : 1] |= 1UL << (h & 31);
}

/*
 * ADD_MULTI/DEL_MULTI: data_buf holds addresses; the ones from index
 * `indicator` on are the complete set to enable (shrkudi's reading of
 * the NIC spec; the original mapper sends the whole set with indicator 0).
 */
static udi_status_t
mcast_set(sx_rdata_t *rd, udi_nic_ctrl_cb_t *cb)
{
	udi_ubit8_t a[6];
	udi_size_t n, i;

	n = cb->data_buf != NULL ? cb->data_buf->buf_size / 6 : 0;
	rd->hash[0] = rd->hash[1] = 0;
	rd->mc_overflow = FALSE;
	if (cb->indicator > n)
		return UDI_STAT_INVALID_STATE;
	if (n - cb->indicator > SX_MAX_MCAST) {
		rd->mc_overflow = TRUE;
		return UDI_OK;
	}
	for (i = cb->indicator; i < n; i++) {
		udi_buf_read(cb->data_buf, i * 6, 6, a);
		if (!(a[0] & 1))
			continue;		/* not a group address */
		hash_add(rd, a);
	}
	return UDI_OK;
}

static void
ctrl_mac_done(udi_cb_t *gcb, udi_buf_t *new_buf)
{
	udi_nic_ctrl_cb_t *cb = UDI_MCB(gcb, udi_nic_ctrl_cb_t);

	cb->data_buf = new_buf;
	cb->indicator = 6;
	udi_nsr_ctrl_ack(cb, UDI_OK);
}

static void
sx_nd_ctrl_req(udi_nic_ctrl_cb_t *cb)
{
	sx_rdata_t *rd = UDI_GCB(cb)->context;
	udi_status_t st = UDI_OK;

	switch (cb->command) {
	case UDI_NIC_PROMISC_ON:	rd->promisc = TRUE; break;
	case UDI_NIC_PROMISC_OFF:	rd->promisc = FALSE; break;
	case UDI_NIC_ALLMULTI_ON:	rd->allmulti = TRUE; break;
	case UDI_NIC_ALLMULTI_OFF:	rd->allmulti = FALSE; break;
	case UDI_NIC_ADD_MULTI:
	case UDI_NIC_DEL_MULTI:
		st = mcast_set(rd, cb);
		break;
	case UDI_NIC_GET_CURR_MAC:
	case UDI_NIC_GET_FACT_MAC:
		udi_buf_write(ctrl_mac_done, UDI_GCB(cb), rd->mac, 6,
			      cb->data_buf, 0, cb->data_buf != NULL ?
			      cb->data_buf->buf_size : 0, rd->buf_path);
		return;
	case UDI_NIC_HW_RESET:
		if (rd->enabled)
			ctrl_request(rd, REQ_RESET);
		udi_nsr_ctrl_ack(cb, UDI_OK);
		return;
#ifdef SX_TEST_HOOKS
	case 0xF0:	/* test only: a disable while HW_RESET's bring-up runs */
		if (rd->enabled)
			ctrl_request(rd, REQ_RESET);
		sx_disable(rd);
		udi_nsr_ctrl_ack(cb, UDI_OK);
		return;
#endif
	default:
		st = UDI_STAT_NOT_SUPPORTED;
		break;
	}
	if (st == UDI_OK && rd->enabled)
		ctrl_request(rd, REQ_FILTER);
	udi_nsr_ctrl_ack(cb, st);
}

static void
sx_nd_info_req(udi_nic_info_cb_t *cb, udi_boolean_t reset_statistics)
{
	sx_rdata_t *rd = UDI_GCB(cb)->context;

	cb->interface_is_active = rd->enabled;
	cb->link_is_active = rd->link_up;
	cb->is_full_duplex = rd->link_full;
	cb->link_mbps = rd->link_up ? rd->link_mbps : 0;
	cb->link_bps = 0;
	cb->tx_packets = rd->tx_packets;
	cb->rx_packets = rd->rx_packets;
	cb->tx_errors = rd->tx_errors;
	cb->rx_errors = rd->rx_errors;
	cb->tx_discards = rd->tx_discards;
	cb->rx_discards = rd->rx_discards;
	cb->tx_underrun = 0;
	cb->rx_overrun = 0;
	cb->collisions = 0;
	if (reset_statistics) {
		rd->tx_packets = rd->rx_packets = rd->rx_errors = 0;
		rd->tx_discards = rd->rx_discards = rd->tx_errors = 0;
	}
	udi_nsr_info_ack(cb);
}

/* ---- init tables -------------------------------------------------------- */

static udi_mgmt_ops_t sx_mgmt_ops = {
	sx_usage_ind,
	sx_enumerate_req,
	sx_devmgmt_req,
	sx_final_cleanup_req
};
static udi_bus_device_ops_t sx_bus_dev_ops = {
	sx_bus_channel_event_ind,
	sx_bus_bind_ack,
	sx_bus_unbind_ack,
	sx_intr_attach_ack,
	sx_intr_detach_ack
};
static udi_intr_handler_ops_t sx_intr_ops = {
	sx_intr_channel_event_ind,
	sx_intr_event_ind
};
static udi_nd_ctrl_ops_t sx_nd_ctrl_ops = {
	sx_nd_ctrl_channel_event_ind,
	sx_nd_bind_req,
	sx_nd_unbind_req,
	sx_nd_enable_req,
	sx_nd_disable_req,
	sx_nd_ctrl_req,
	sx_nd_info_req
};
static udi_nd_tx_ops_t sx_nd_tx_ops = {
	sx_nd_tx_channel_event_ind,
	sx_nd_tx_req,
	sx_nd_exp_tx_req
};
static udi_nd_rx_ops_t sx_nd_rx_ops = {
	sx_nd_rx_channel_event_ind,
	sx_nd_rx_rdy
};

static udi_ubit8_t sx_flags_8[8] = { 0 };

static udi_primary_init_t sx_primary_init = {
	&sx_mgmt_ops,
	sx_flags_8,		/* mgmt op flags */
	0,			/* mgmt scratch */
	4,			/* enumeration attr list length */
	sizeof (sx_rdata_t),
	0,			/* child data */
	0			/* per-parent paths */
};

static udi_ops_init_t sx_ops_init_list[] = {
	{ SX_OPS_DEV, SX_META_BUS, UDI_BUS_DEVICE_OPS_NUM, 0,
	  (udi_ops_vector_t *)&sx_bus_dev_ops, sx_flags_8 },
	{ SX_OPS_CTRL, SX_META_NIC, UDI_ND_CTRL_OPS_NUM, 0,
	  (udi_ops_vector_t *)&sx_nd_ctrl_ops, sx_flags_8 },
	{ SX_OPS_TX, SX_META_NIC, UDI_ND_TX_OPS_NUM, 0,
	  (udi_ops_vector_t *)&sx_nd_tx_ops, sx_flags_8 },
	{ SX_OPS_RX, SX_META_NIC, UDI_ND_RX_OPS_NUM, 0,
	  (udi_ops_vector_t *)&sx_nd_rx_ops, sx_flags_8 },
	{ SX_OPS_IRQ, SX_META_BUS, UDI_BUS_INTR_HANDLER_OPS_NUM, 0,
	  (udi_ops_vector_t *)&sx_intr_ops, sx_flags_8 },
	{ 0 }
};

static udi_cb_init_t sx_cb_init_list[] = {
	{ SX_CB_BUS_BIND, SX_META_BUS, UDI_BUS_BIND_CB_NUM, 0, 0, NULL },
	{ SX_CB_INTR, SX_META_BUS, UDI_BUS_INTR_ATTACH_CB_NUM, 0, 0, NULL },
	{ SX_CB_INTR_EVENT, SX_META_BUS, UDI_BUS_INTR_EVENT_CB_NUM, 0, 0,
	  NULL },
	{ SX_CB_NIC_STATUS, SX_META_NIC, UDI_NIC_STATUS_CB_NUM, 0, 0, NULL },
	{ SX_CB_NIC_TX, SX_META_NIC, UDI_NIC_TX_CB_NUM, 0, 0, NULL },
	{ SX_CB_INTR_DETACH, SX_META_BUS, UDI_BUS_INTR_DETACH_CB_NUM, 0, 0,
	  NULL },
	{ 0 }
};

static udi_gcb_init_t sx_gcb_init_list[] = {
	{ SX_CB_GCB, 0 },
	{ 0 }
};

udi_init_t udi_init_info = {
	&sx_primary_init,
	NULL,			/* secondary regions */
	sx_ops_init_list,
	sx_cb_init_list,
	sx_gcb_init_list,
	NULL			/* cb_select_list */
};
