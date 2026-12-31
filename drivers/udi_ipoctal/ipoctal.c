/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_ipoctal/ipoctal.c -- UDI driver for IP-Octal 232 modules on a
 * TEWS TPCI200 carrier, as a udi_x_serial provider.
 *
 * Parent: udi_bridge (PCI). BAR 0 is the PCI9030 bridge chip of the carrier,
 *         BAR 2 the carrier's own registers, BAR 3 the I/O, ID and INT spaces
 *         of its four IndustryPack slots.
 * Child:  one per serial channel, up to four modules with eight each.
 *
 * A module holds one SCC2698B octal UART: four blocks of two channels. A block
 * has one interrupt mask (IMR) for both, and it cannot be read back.
 *
 * Structure: one region for the carrier and one state block per channel. Each
 * channel has at most one trans in flight, on its io_gcb. The interrupt
 * preprocessing list reads the interrupt status of every block, masks those
 * with something pending and reports them as a bit mask. The service of a
 * channel then empties its receiver, refills its transmitter and restores the
 * mask. A 20 ms timer runs the same service, in case an interrupt is lost or
 * there is none, and checks that the carrier still answers.
 *
 * The status of a block is not affected by its mask, so a transmitter that
 * is enabled but has nothing to send would look like an interrupt of ours to
 * the preprocessing list. The driver therefore enables a transmitter only
 * while it has data. The datasheet allows disabling it once TxEMT is set.
 *
 * PROVENANCE.md has the sources and the limits.
 */

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_PCI_VERSION		0x101
#define UDI_X_SERIAL_VERSION	0x091
#include <udi.h>
#include <udi_physio.h>
#include <udi_pci.h>
#include <udi_x_serial.h>

#define O_META_BUS	1	/* udi_bridge: parent */
#define O_META_SER	2	/* udi_x_serial: children (we provide) */

#define O_OPS_BUS	1
#define O_OPS_SER	2
#define O_OPS_IRQ	3

#define O_CB_GCB	1
#define O_CB_RX		2
#define O_CB_INTR	3
#define O_CB_INTR_EVENT	4
#define O_CB_DETACH	5

#define N_SLOT		4
#define N_CH		8	/* per module */
#define N_PORT		(N_SLOT * N_CH)
#define N_RX		4	/* rx cbs we own, per channel */
#define N_EVENT		8	/* interrupt event cbs */
#define N_TXQ		32	/* tx_reqs queued, per channel */
#define N_CTRLQ		UDI_X_SERIAL_CTRL_MAX
#define N_ABORTQ	8	/* op_aborts waiting for the 1 ms timer */
#define RING		512	/* receive buffer */
#define RING_HIGH	(RING * 3 / 4)
#define RING_LOW	(RING / 4)
#define RXMAX		16	/* characters drained per service */
#define TXMAX		32	/* characters offered per service */
#define TICK_MS		20
#define LINE_WAIT	100	/* ticks SET_LINE waits for the transmitter */

/* ---- the carrier ---------------------------------------------------------- */

/* BAR 0: the PCI9030's bus region descriptors of local spaces 0 and 1 */
#define LAS0BRD		0x28
#define LAS1BRD		0x2C
#define BRIDGE_LEN	0x80
#define BRD_BIG_HI	0x100	/* bit 24, big endian, in the upper half */
#define BRD_BIG		0x01000000UL

/* BAR 2: the carrier's registers, little endian words */
#define IP_CTRL(slot)	(0x02 + 2 * (slot))
#define IP_STATUS	0x0C
#define CTL_LEN		0x10
#define CTRL_INT_EN	0x00C0	/* INT0 and INT1, both level sensitive */
#define STATUS_TIMEOUT	0xF000	/* a slot did not answer. Write 1 to clear */

/* BAR 3: 0x100 bytes per slot */
#define SLOT_SIZE	0x100
#define IP_ID		0x80	/* the module's PROM, a byte per word */
#define IP_INT		0xC0	/* interrupt acknowledge, INT0 and INT1 */
#define MOD_LEN		(N_SLOT * SLOT_SIZE)

/* ID PROM, format 1 (VITA 4) */
#define ID_BYTES	32
#define ID_MAKER	4
#define ID_MODEL	5
#define ID_COUNT	10	/* bytes covered by the CRC */
#define ID_CRC		11
#define MAKER_SBS	0xF0	/* GreenSpring, later SBS and GE */
#define MODEL_OCTAL232	0x22

/* ---- the SCC2698B --------------------------------------------------------- */

/* Local space 1 is set to big endian, so a module's bytes are at the odd
 * addresses that its manual gives. Per channel, 0x10 apart: */
#define CH_SIZE		0x10
#define R_MR		0x01	/* MR1, then MR2 */
#define R_SR		0x03	/* read */
#define R_CSR		0x03	/* write */
#define R_CR		0x05
#define R_HR		0x07	/* RHR and THR */
/* per block, 0x20 apart */
#define BLK_SIZE	0x20
#define R_ACR		0x09
#define R_ISR		0x0B	/* read */
#define R_IMR		0x0B	/* write */
#define R_IPR		0x1B	/* read */
#define R_OPCR		0x1B	/* write */

#define MR1_ODD		0x04	/* or force to 1 */
#define MR1_FORCE	0x08
#define MR1_NOPARITY	0x10
#define MR2_CTS		0x10	/* transmit only while CTSN is low */
#define MR2_STOP1	0x07
#define MR2_STOP2	0x0F

#define SR_RXRDY	0x01
#define SR_TXRDY	0x04
#define SR_TXEMT	0x08
#define SR_OVERRUN	0x10
#define SR_PARITY	0x20
#define SR_FRAMING	0x40
#define SR_BREAK	0x80

#define CR_RX_ON	0x01
#define CR_RX_OFF	0x02
#define CR_TX_ON	0x04
#define CR_TX_OFF	0x08
#define CR_RESET_MR	0x10
#define CR_RESET_RX	0x20
#define CR_RESET_TX	0x30
#define CR_RESET_ERR	0x40
#define CR_RESET_BRK	0x50
#define CR_BREAK_ON	0x60
#define CR_BREAK_OFF	0x70
#define CR_RTS_ON	0x80
#define CR_RTS_OFF	0x90

/* ISR and IMR, for channel a. Channel b's bits are 4 higher. */
#define INT_TX		0x01
#define INT_RX		0x02
#define INT_BOTH	0x33

#define ACR_SET2	0x80	/* the rates in baud_table[] */
#define OPCR_RTS	0x80	/* MPOa and MPOb are RTSN */
#define IPR_CTSN_A	0x01	/* MPI0a, low when asserted */
#define IPR_CTSN_B	0x04

#define XON		0x11
#define XOFF		0x13

/* CSR nibbles in rate set 2, with the 3.6864 MHz crystal */
static const struct {
	udi_ubit16_t	baud;
	udi_ubit8_t	code;
} baud_table[] = {
	{ 75, 0x0 }, { 110, 0x1 }, { 150, 0x3 }, { 300, 0x4 }, { 600, 0x5 },
	{ 1200, 0x6 }, { 1800, 0xA }, { 2000, 0x7 }, { 2400, 0x8 },
	{ 4800, 0x9 }, { 9600, 0xB }, { 19200, 0xC }, { 38400, 0x2 }
};
#define BAUD_MIN	75
#define BAUD_MAX	38400

/* ---- PIO ------------------------------------------------------------------ */

/* A channel's trans memory: words in native order, then bytes */
#define M_BASE		0	/* the channel in BAR 3 */
#define M_BLK		4	/* its block */
#define M_IMR		8	/* the mask to leave, with more to send */
#define M_IMR0		12	/* ... with nothing more to send */
#define M_TXN		16
#define M_TXEN		20	/* the transmitter is off: enable it */
#define M_LAST		24	/* nothing to send after these bytes */
#define M_HOLD		28	/* leave the transmitter on (break) */
#define M_TXDONE	32
#define M_TXOFF		36	/* it was empty and is disabled now */
#define M_RXN		40
#define M_GONE		44
#define M_IPR		48
#define M_MR1		52
#define M_MR2		56
#define M_CSR		60
#define M_NCMD		64
#define M_CMD		68	/* 8 bytes for CR */
#define M_TX		76	/* TXMAX bytes */
#define M_RX		108	/* RXMAX pairs of SR and RHR */
#define M_SIZE		140

/* The carrier's trans memory */
#define C_CTRL		0	/* a word per slot, to write */
#define C_CTRL_RD	16	/* ... as read back */
#define C_STATUS	32
#define C_LAS0		36
#define C_LAS1		40
#define C_ID		44	/* ID_BYTES per slot */
#define C_SIZE		(C_ID + N_SLOT * ID_BYTES)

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
#define IMM(r, v)	{ UDI_PIO_LOAD_IMM + (r), B2, (v) }
#define LABEL(n)	{ UDI_PIO_LABEL, 0, (n) }
#define BR(n)		{ UDI_PIO_BRANCH, 0, (n) }
#define SKIPZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_Z }
#define SKIPNZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_NZ }
#define ANDI(r, v)	{ UDI_PIO_AND_IMM + (r), B4, (v) }
#define ORI(r, v)	{ UDI_PIO_OR_IMM + (r), B4, (v) }
#define ADDI(r, v)	{ UDI_PIO_ADD_IMM + (r), B4, (v) }
#define SHR(r, n)	{ UDI_PIO_SHIFT_RIGHT + (r), B4, (n) }
#define SHL(r, n)	{ UDI_PIO_SHIFT_LEFT + (r), B4, (n) }
#define USEC(n)		{ UDI_PIO_DELAY, 0, (n) }
#define ENDI(v)		{ UDI_PIO_END_IMM, B2, (v) }
#define IN(r, reg, sz)	{ UDI_PIO_IN + UDI_PIO_DIRECT + (r), (sz), (reg) }
#define OUT(r, reg, sz)	{ UDI_PIO_OUT + UDI_PIO_DIRECT + (r), (sz), (reg) }
/* r = mem word at off, mem word at off = r, through R6 */
#define LDM(r, off)	IMM(R6, (off)), { UDI_PIO_LOAD + UDI_PIO_MEM + R6, B4, (r) }
#define STM(r, off)	IMM(R6, (off)), { UDI_PIO_STORE + UDI_PIO_MEM + R6, B4, (r) }
/* the byte that R0 points to, and R0 to the next */
#define LDB(r)		{ UDI_PIO_LOAD + UDI_PIO_MEM + R0, B1, (r) }, ADDI(R0, 1)
#define STB(r)		{ UDI_PIO_STORE + UDI_PIO_MEM + R0, B1, (r) }, ADDI(R0, 1)
/* the channel's register, R7 holding M_BASE. Through R6. */
#define INC(r, reg)	MOV(R6, R7), ADDI(R6, (reg)), \
			{ UDI_PIO_IN_IND + (r), B1, R6 }
#define OUTC(r, reg)	MOV(R6, R7), ADDI(R6, (reg)), \
			{ UDI_PIO_OUT_IND + (r), B1, R6 }
/* the block's register, through R6 */
#define INB(r, reg)	LDM(R6, M_BLK), ADDI(R6, (reg)), \
			{ UDI_PIO_IN_IND + (r), B1, R6 }
#define OUTB(r, reg)	LDM(R6, M_BLK), ADDI(R6, (reg)), \
			{ UDI_PIO_OUT_IND + (r), B1, R6 }
/* A command. The chip needs three edges of its crystal, 0.5 us, between
 * them. */
#define CMD(v)		IMM(R3, (v)), OUTC(R3, R_CR), USEC(1)

#define L_SERVICE	1
#define L_LINE		2
#define L_CMD		3
#define L_PROBE		4
#define L_ID		5

/*
 * BAR 3:
 *   L_SERVICE  drain the receiver into M_RX, write up to M_TXN bytes from
 *              M_TX, disable an empty transmitter, set the interrupt mask
 *   L_LINE     reset the channel, program MR1, MR2, CSR, then as L_CMD
 *   L_CMD      M_NCMD commands from M_CMD, set the interrupt mask
 *   L_PROBE    reset the channel and see whether MR1 and MR2 hold values
 *   L_ID       every slot's ID PROM to C_ID (on the carrier's memory)
 */
static udi_pio_trans_t mod_list[] = {
	LABEL(L_SERVICE),
	LDM(R7, M_BASE),
	/* No channel has every status bit set, as the counter/timer behind
	 * ISR bit 3 never runs: all ones means that nothing answers. */
	INB(R1, R_ISR),
	ADDI(R1, 1), SHR(R1, 8),
	SKIPZ(R1), BR(19),
	IMM(R4, 0),				/* characters */
	IMM(R0, M_RX),
	LABEL(10),
	INC(R1, R_SR),
	MOV(R2, R1), ANDI(R2, SR_RXRDY),
	SKIPNZ(R2), BR(12),
	STB(R1),
	INC(R3, R_HR),
	STB(R3),
	ANDI(R1, SR_OVERRUN | SR_BREAK),
	SKIPNZ(R1), BR(11),
	CMD(CR_RESET_ERR), CMD(CR_RESET_BRK),
	LABEL(11),
	ADDI(R4, 1),
	MOV(R2, R4), ADDI(R2, MINUS(RXMAX)),
	SKIPZ(R2), BR(10),
	LABEL(12),
	STM(R4, M_RXN),

	LDM(R1, M_TXEN),
	SKIPNZ(R1), BR(13),
	CMD(CR_TX_ON),
	LABEL(13),
	IMM(R4, 0),
	LDM(R5, M_TXN),
	IMM(R0, M_TX),
	LABEL(14),
	SKIPNZ(R5), BR(15),
	INC(R1, R_SR), ANDI(R1, SR_TXRDY),
	SKIPNZ(R1), BR(15),
	LDB(R3),
	OUTC(R3, R_HR),
	ADDI(R4, 1),
	ADDI(R5, MINUS(1)),
	BR(14),
	LABEL(15),
	STM(R4, M_TXDONE),
	LDM(R4, M_IMR),
	LDM(R1, M_LAST),
	SKIPNZ(R1), BR(16),
	SKIPZ(R5), BR(16),
	LDM(R4, M_IMR0),
	LDM(R1, M_HOLD),
	SKIPZ(R1), BR(16),
	INC(R1, R_SR), ANDI(R1, SR_TXEMT),
	SKIPNZ(R1), BR(16),
	STM(R1, M_TXOFF),
	CMD(CR_TX_OFF),
	LABEL(16),
	INB(R1, R_IPR), STM(R1, M_IPR),
	OUTB(R4, R_IMR),
	ENDI(0),
	LABEL(19),
	IMM(R1, 1), STM(R1, M_GONE),
	ENDI(0),

	LABEL(L_LINE),
	LDM(R7, M_BASE),
	CMD(CR_RX_OFF | CR_TX_OFF),
	CMD(CR_RESET_RX), CMD(CR_RESET_TX), CMD(CR_RESET_ERR),
	CMD(CR_RESET_BRK),
	/* the same values in every channel */
	IMM(R1, ACR_SET2), OUTB(R1, R_ACR),
	IMM(R1, OPCR_RTS), OUTB(R1, R_OPCR),
	CMD(CR_RESET_MR),
	LDM(R1, M_MR1), OUTC(R1, R_MR),
	LDM(R1, M_MR2), OUTC(R1, R_MR),
	LDM(R1, M_CSR), OUTC(R1, R_CSR),
	BR(30),

	LABEL(L_CMD),
	LDM(R7, M_BASE),
	LABEL(30),
	LDM(R5, M_NCMD),
	IMM(R0, M_CMD),
	LABEL(31),
	SKIPNZ(R5), BR(32),
	LDB(R3), OUTC(R3, R_CR), USEC(1),
	ADDI(R5, MINUS(1)),
	BR(31),
	LABEL(32),
	LDM(R1, M_IMR), OUTB(R1, R_IMR),
	ENDI(0),

	LABEL(L_PROBE),
	LDM(R7, M_BASE),
	IMM(R1, 0), OUTB(R1, R_IMR),
	CMD(CR_RX_OFF | CR_TX_OFF),
	CMD(CR_RESET_RX), CMD(CR_RESET_TX), CMD(CR_RESET_MR),
	LDM(R1, M_MR1), OUTC(R1, R_MR),
	LDM(R1, M_MR2), OUTC(R1, R_MR),
	CMD(CR_RESET_MR),
	INC(R1, R_MR), STM(R1, M_MR1),
	INC(R1, R_MR), STM(R1, M_MR2),
	ENDI(0),

	LABEL(L_ID),
	IMM(R7, IP_ID + 1),
	IMM(R0, C_ID),
	LABEL(50),
	MOV(R3, R7),
	IMM(R5, ID_BYTES),
	LABEL(51),
	{ UDI_PIO_IN_IND + R1, B1, R3 },
	STB(R1),
	ADDI(R3, 2),
	ADDI(R5, MINUS(1)),
	SKIPZ(R5), BR(51),
	ADDI(R7, SLOT_SIZE),
	MOV(R2, R7), ADDI(R2, MINUS(IP_ID + 1 + N_SLOT * SLOT_SIZE)),
	SKIPZ(R2), BR(50),
	ENDI(0)
};

/* BAR 0: words in local space 0 little endian, in space 1 (the modules) big
 * endian. The values are read back. */
static udi_pio_trans_t bridge_list[] = {
	IMM(R2, BRD_BIG_HI), SHL(R2, 16),
	IN(R1, LAS0BRD, B4),
	{ UDI_PIO_OR + R1, B4, R2 }, { UDI_PIO_XOR + R1, B4, R2 },
	OUT(R1, LAS0BRD, B4),
	IN(R1, LAS1BRD, B4),
	{ UDI_PIO_OR + R1, B4, R2 },
	OUT(R1, LAS1BRD, B4),
	IN(R1, LAS0BRD, B4), STM(R1, C_LAS0),
	IN(R1, LAS1BRD, B4), STM(R1, C_LAS1),
	ENDI(0)
};

#define L_CTL_SET	1
#define L_CTL_CHECK	2

#define CTL_WR(n)	LDM(R1, C_CTRL + 4 * (n)), OUT(R1, IP_CTRL(n), B2)
#define CTL_RD(n)	IN(R1, IP_CTRL(n), B2), STM(R1, C_CTRL_RD + 4 * (n))

/* BAR 2: set the slots' control registers, and read them back */
static udi_pio_trans_t ctl_list[] = {
	LABEL(L_CTL_SET),
	CTL_WR(0), CTL_WR(1), CTL_WR(2), CTL_WR(3),
	LABEL(L_CTL_CHECK),
	CTL_RD(0), CTL_RD(1), CTL_RD(2), CTL_RD(3),
	IN(R1, IP_STATUS, B2), STM(R1, C_STATUS),
	ANDI(R1, STATUS_TIMEOUT),
	SKIPZ(R1), OUT(R1, IP_STATUS, B2),
	ENDI(0)
};

/*
 * Interrupt preprocessing, BAR 3. The list is put together at bind from the
 * parts for the slots that have a module: the others would time out. Bit
 * 4 * slot + block of the result is set for a block with something pending,
 * whose mask is now 0. Label 10 + that number ends the block's part.
 */
static udi_pio_trans_t isr_head[] = {
	IMM(R0, UDI_INTR_NO_EVENT), IMM(R1, 0),
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 },
	ENDI(0),
	LABEL(1), LABEL(2), LABEL(3),
	IMM(R0, 0), IMM(R2, 0)
};
#define ISR_REG(s, b)	((s) * SLOT_SIZE + (b) * BLK_SIZE + R_ISR)
#define ISR_BLOCK(s, b) \
	IN(R1, ISR_REG(s, b), B1), \
	ANDI(R1, INT_BOTH), \
	SKIPNZ(R1), BR(10 + 4 * (s) + (b)), \
	OUT(R2, ISR_REG(s, b), B1), \
	ORI(R0, 1U << (4 * (s) + (b))), \
	LABEL(10 + 4 * (s) + (b))
/* all ones: the carrier is gone, and the timer will find out. Then the
 * acknowledge reads, as the module may latch its request. */
#define ISR_SLOT(s) { \
	IN(R1, ISR_REG(s, 0), B1), \
	ADDI(R1, MINUS(0xFF)), \
	SKIPNZ(R1), BR(9), \
	ISR_BLOCK(s, 0), ISR_BLOCK(s, 1), ISR_BLOCK(s, 2), ISR_BLOCK(s, 3), \
	MOV(R3, R0), ANDI(R3, 0xFU << (4 * (s))), \
	SKIPNZ(R3), BR(30 + (s)), \
	IN(R1, (s) * SLOT_SIZE + IP_INT, B2), \
	IN(R1, (s) * SLOT_SIZE + IP_INT + 2, B2), \
	LABEL(30 + (s)) }
#define ISR_SLOT_OPS	39
static udi_pio_trans_t isr_slot[N_SLOT][ISR_SLOT_OPS] = {
	ISR_SLOT(0), ISR_SLOT(1), ISR_SLOT(2), ISR_SLOT(3)
};
static udi_pio_trans_t isr_tail[] = {
	SKIPNZ(R0), BR(9),
	{ UDI_PIO_END, B2, R0 },
	LABEL(9),
	IMM(R0, UDI_INTR_UNCLAIMED), IMM(R1, 0),
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 },
	ENDI(0)
};

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))

/* ---- state ---------------------------------------------------------------- */

struct card;

/* A child's channel context. child_ID is 8 * slot + channel. */
typedef struct {
	struct card	*card;
	udi_ubit32_t	child_ID;
} o_chan_t;

/* C_CLOSED: gone while it was binding, and an allocation is still out */
enum { C_NONE, C_BINDING, C_BOUND, C_UNBINDING, C_CLOSED };
/* control request in progress */
enum { K_NONE, K_LINE_DRAIN, K_LINE, K_DRAIN, K_BREAK_DRAIN, K_BREAK_ON,
       K_BREAK_WAIT, K_BREAK_OFF, K_DONE };

/* pending: writes to run before the next service, in this order */
#define P_LINE		0x01	/* everything, from our copy */
#define P_FLUSH_TX	0x02
#define P_FLUSH_RX	0x04
#define P_CTL		0x08	/* RTS and the receiver */

typedef struct port {
	struct card	*card;
	int		index;
	udi_ubit8_t	*mem;
	udi_cb_t	*io_gcb, *brk_gcb, *abort_gcb;
	int		n_gcb;
	udi_boolean_t	busy;		/* a trans is in flight */

	/* hardware */
	udi_ubit8_t	mr1, mr2, csr;
	udi_ubit16_t	baud;
	udi_ubit8_t	irq;		/* our INT_* bits in the block's mask */
	udi_boolean_t	rts, rts_hw;	/* wanted, and as last written */
	udi_boolean_t	rx_hw, tx_hw;	/* receiver, transmitter enabled */
	udi_boolean_t	cts;
	udi_ubit8_t	flow;		/* UDI_X_SERIAL_FLOW_* */
	udi_ubit8_t	xon_c, xoff_c;
	unsigned	r_high, r_low;	/* ring levels for flow control */

	/* the engine */
	int		pending;
	udi_boolean_t	svc_due;
	udi_boolean_t	tx_wait;	/* the transmitter took what it could:
					 * wait for its interrupt or the tick */
	udi_ubit32_t	t0;		/* ticks when a drain began */

	/* transmit */
	udi_x_serial_data_cb_t *txq[N_TXQ];
	int		tx_head, tx_len;
	unsigned	tx_off;		/* bytes of the first one sent */
	unsigned	tx_prio;	/* 0x100 | a character to send first */
	udi_boolean_t	peer_xoff;	/* the far end said XOFF */
	unsigned	b_prio;		/* tx_prio, if it is in the batch */
	unsigned	b_q, b_n;	/* the batch in mem */
	udi_boolean_t	b_last;
	udi_boolean_t	breaking;

	/* receive */
	udi_ubit8_t	ring[RING], ringf[RING];
	unsigned	r_head, r_len;
	udi_boolean_t	pend_sw, pend_modem, pend_gone, pend_lost;
	udi_boolean_t	throttled;
	udi_x_serial_data_cb_t *rx_free[N_RX];
	int		n_rx, n_rx_free;

	/* control */
	udi_x_serial_ctrl_cb_t *ctrlq[N_CTRLQ];
	int		c_head, c_len;
	udi_x_serial_ctrl_cb_t *cur;
	int		k;		/* K_* */
	udi_status_t	cur_st;
	udi_boolean_t	brk_timing;
	udi_cb_t	*abort_orig[N_ABORTQ];
	int		n_abort;
	udi_boolean_t	abort_timing;

	/* counters */
	udi_ubit32_t	st_rx, st_tx, st_oe, st_sw, st_pe, st_fe, st_brk, st_cts;

	/* child */
	int		child;
	udi_channel_t	chan;
	udi_x_serial_bind_cb_t *unbind_cb;
} port_t;

typedef struct card {
	udi_init_context_t init_context;

	udi_cb_t	*active_cb;	/* the parent's channel event */
	udi_bus_bind_cb_t *bind_cb;
	udi_pio_handle_t bridge, ctl, mod, isr;
	udi_ubit8_t	*mem;
	void		*isr_list;
	udi_cb_t	*io_gcb, *tick_gcb;
	udi_boolean_t	busy;		/* a trans on io_gcb is in flight */
	udi_channel_t	intr_chan;
	udi_boolean_t	intr_attached;
	int		n_event;
	udi_boolean_t	bound, gone;
	udi_boolean_t	timed_out;	/* reported */

	udi_ubit8_t	slots;		/* bit per slot with a module */
	int		at;		/* the port that bind is working on */
	port_t		*port[N_PORT];

	udi_boolean_t	tick_on;
	udi_ubit32_t	ticks;

	udi_boolean_t	suspended;
	udi_mgmt_cb_t	*suspend_mgmt, *resume_mgmt, *unbind_mgmt;
	int		teardown;	/* T_* */
	int		enum_pos;
} card_t;

enum { T_NONE, T_QUIET, T_DETACH, T_FREE };

static void eng_kick(port_t *p);
static void ctrl_next(port_t *p);
static void ctrl_ack(port_t *p, udi_status_t st);
static void rx_flush(port_t *p);
static void child_unbind_try(port_t *p);
static void teardown_try(card_t *c);

static udi_ubit32_t
mget(const udi_ubit8_t *mem, unsigned off)
{
	return *(const udi_ubit32_t *)(const void *)(mem + off);
}

static void
mset(udi_ubit8_t *mem, unsigned off, udi_ubit32_t v)
{
	*(udi_ubit32_t *)(void *)(mem + off) = v;
}

#define SLOT_OF(p)	((p)->index / N_CH)
#define CH_OF(p)	((p)->index % N_CH)

/* ---- the engine ----------------------------------------------------------- */

static void trans_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st,
		       udi_ubit16_t result);
static void svc_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st,
		     udi_ubit16_t result);

/* The block's mask with irq for our half. While the other channel still has
 * its service to do the mask stays 0, and that service sets it. */
static udi_ubit8_t
block_mask(port_t *p, udi_ubit8_t irq)
{
	port_t *other = p->card->port[p->index ^ 1];
	udi_ubit8_t theirs;

	if (other == NULL)
		return 0;		/* still binding */
	if (other->svc_due)
		return 0;
	theirs = other->irq;
	return (udi_ubit8_t)(p->index & 1 ? irq << 4 | theirs :
			     irq | theirs << 4);
}

static void
run(port_t *p, udi_index_t label)
{
	udi_ubit8_t *m = p->mem;

	mset(m, M_BASE, (udi_ubit32_t)(SLOT_OF(p) * SLOT_SIZE +
				       CH_OF(p) * CH_SIZE));
	mset(m, M_BLK, (udi_ubit32_t)(SLOT_OF(p) * SLOT_SIZE +
				      CH_OF(p) / 2 * BLK_SIZE));
	mset(m, M_IMR, block_mask(p, p->irq));
	mset(m, M_IMR0, block_mask(p, (udi_ubit8_t)(p->irq & ~INT_TX)));
	p->busy = TRUE;
	udi_pio_trans(label == L_SERVICE ? svc_done : trans_done, p->io_gcb,
		      p->card->mod, label, NULL, m);
}

static void
cmd(port_t *p, udi_ubit8_t v)
{
	udi_ubit32_t n = mget(p->mem, M_NCMD);

	p->mem[M_CMD + n] = v;
	mset(p->mem, M_NCMD, n + 1);
}

/* the commands that bring RTS and the receiver to the wanted state */
static void
ctl_cmds(port_t *p, udi_boolean_t all)
{
	udi_boolean_t rx = p->child == C_BOUND;

	if (all || p->rts != p->rts_hw)
		cmd(p, p->rts ? CR_RTS_ON : CR_RTS_OFF);
	/* Enabling it again would lose a character that is arriving. */
	if (all || rx != p->rx_hw) {
		if (rx) {
			cmd(p, CR_RX_ON);
		} else {
			cmd(p, CR_RX_OFF);
			cmd(p, CR_RESET_RX);
		}
	}
	p->rts_hw = p->rts;
	p->rx_hw = rx;
}

/* Could queued data go out now? */
static udi_boolean_t
tx_allowed(port_t *p)
{
	return p->child == C_BOUND && !p->breaking && p->k != K_BREAK_ON &&
		p->k != K_LINE_DRAIN && p->k != K_LINE &&
		!((p->flow & UDI_X_SERIAL_FLOW_XON_OUT) && p->peer_xoff);
}

static udi_boolean_t
prio_allowed(port_t *p)
{
	return p->tx_prio != 0 && p->child == C_BOUND && !p->breaking &&
		p->k != K_BREAK_ON;
}

/* the next bytes to send, and what to do after them */
static void
build_batch(port_t *p)
{
	udi_ubit8_t *m = p->mem;
	unsigned n = 0, off;
	int i;

	p->b_prio = p->b_q = 0;
	p->b_last = TRUE;
	if (prio_allowed(p)) {
		m[M_TX + n++] = (udi_ubit8_t)p->tx_prio;
		p->b_prio = p->tx_prio;
		p->tx_prio = 0;
	}
	if (tx_allowed(p)) {
		off = p->tx_off;
		for (i = 0; i < p->tx_len; i++) {
			udi_x_serial_data_cb_t *cb =
				p->txq[(p->tx_head + i) % N_TXQ];

			while (off < cb->count && n < TXMAX) {
				m[M_TX + n++] = cb->data[off++];
				p->b_q++;
			}
			if (off < cb->count) {
				p->b_last = FALSE;
				break;
			}
			off = 0;
		}
	}
	p->b_n = n;
	/* the service drops INT_TX if it gets rid of the last byte */
	p->irq = p->child != C_BOUND ? 0 : n > 0 ? INT_RX | INT_TX : INT_RX;
	mset(m, M_TXN, n);
	mset(m, M_TXEN, n > 0 && !p->tx_hw);
	mset(m, M_LAST, p->b_last);
	mset(m, M_HOLD, p->breaking);
	mset(m, M_TXOFF, 0);
	mset(m, M_GONE, 0);
	if (n > 0)
		p->tx_hw = TRUE;
}

/*
 * Every ctrl and tx ack goes through these: a deferred op_abort must not act
 * on a cb that is back with the client, which may use it again.
 */
static void
abort_forget(port_t *p, udi_cb_t *gcb)
{
	int i;

	for (i = 0; i < p->n_abort; i++)
		if (p->abort_orig[i] == gcb) {
			p->abort_orig[i] = p->abort_orig[--p->n_abort];
			return;
		}
}

static udi_ubit8_t
modem_now(port_t *p)
{
	return (udi_ubit8_t)((p->rts ? UDI_X_SERIAL_RTS : 0) |
			     (p->cts ? UDI_X_SERIAL_CTS : 0));
}

static void
ser_ctrl_ack(port_t *p, udi_x_serial_ctrl_cb_t *cb, udi_status_t st)
{
	abort_forget(p, UDI_GCB(cb));
	cb->modem = modem_now(p);
	udi_x_serial_ctrl_ack(cb, st);
}

static void
ser_tx_ack(port_t *p, udi_x_serial_data_cb_t *cb, udi_status_t st)
{
	abort_forget(p, UDI_GCB(cb));
	udi_x_serial_tx_ack(cb, st);
}

/* take the first tx_req off the queue */
static udi_x_serial_data_cb_t *
tx_pop(port_t *p)
{
	udi_x_serial_data_cb_t *cb = p->txq[p->tx_head];

	p->tx_head = (p->tx_head + 1) % N_TXQ;
	p->tx_len--;
	p->tx_off = 0;
	return cb;
}

/* the service wrote n bytes of the batch */
static void
tx_sent(port_t *p, unsigned n)
{
	if (p->b_prio != 0) {
		if (n > 0)
			n--;
		else if (p->tx_prio == 0)	/* else a newer one */
			p->tx_prio = p->b_prio;
	}
	if (n > p->b_q)
		n = p->b_q;		/* flushed meanwhile */
	p->b_prio = p->b_q = 0;
	p->st_tx += n;
	/* also completes requests without data at the head */
	while (p->tx_len > 0) {
		unsigned left = p->txq[p->tx_head]->count - p->tx_off;

		if (n < left) {
			p->tx_off += n;
			return;
		}
		n -= left;
		ser_tx_ack(p, tx_pop(p), UDI_OK);
	}
}

/* answer every queued tx_req with st. count: the bytes sent */
static void
tx_abort_all(port_t *p, udi_status_t st)
{
	p->b_q = 0;
	while (p->tx_len > 0) {
		udi_ubit8_t sent = (udi_ubit8_t)p->tx_off;
		udi_x_serial_data_cb_t *cb = tx_pop(p);

		cb->count = sent;
		ser_tx_ack(p, cb, st);
	}
}

/* ---- receive -------------------------------------------------------------- */

static void
ring_put(port_t *p, udi_ubit8_t ch, udi_ubit8_t f)
{
	unsigned i;

	if (p->r_len == RING) {
		p->pend_sw = TRUE;
		p->st_sw++;
		return;
	}
	if (p->pend_sw) {
		f |= UDI_X_SERIAL_RX_SW_OVERRUN;
		p->pend_sw = FALSE;
	}
	i = (p->r_head + p->r_len++) % RING;
	p->ring[i] = ch;
	p->ringf[i] = f;
	p->st_rx++;
}

/* RTS and XOFF, from the ring's level */
static void
throttle_check(port_t *p)
{
	if (!p->throttled && p->r_len >= p->r_high) {
		p->throttled = TRUE;
		if (p->flow & UDI_X_SERIAL_FLOW_XON_IN)
			p->tx_prio = 0x100U | p->xoff_c;
	} else if (p->throttled && p->r_len <= p->r_low) {
		p->throttled = FALSE;
		if (p->flow & UDI_X_SERIAL_FLOW_XON_IN)
			p->tx_prio = 0x100U | p->xon_c;
	} else {
		return;
	}
	if (p->flow & UDI_X_SERIAL_FLOW_RTS_CTS) {
		p->rts = !p->throttled;
		p->pending |= P_CTL;
	}
}

#define RX_ENDS		(UDI_X_SERIAL_RX_PARITY | UDI_X_SERIAL_RX_FRAMING | \
			 UDI_X_SERIAL_RX_BREAK | UDI_X_SERIAL_RX_OVERRUN)

/* hand buffered bytes and pending flags to the client */
static void
rx_flush(port_t *p)
{
	udi_x_serial_data_cb_t *cb;
	unsigned n;
	udi_ubit16_t f;

	while (p->child == C_BOUND && p->n_rx_free > 0 &&
	       !p->card->suspended && (p->r_len > 0 || p->pend_modem ||
				       p->pend_gone || p->pend_lost)) {
		cb = p->rx_free[--p->n_rx_free];
		n = 0;
		f = 0;
		while (p->r_len > 0 && n < UDI_X_SERIAL_DATA_MAX) {
			udi_ubit8_t ef = p->ringf[p->r_head];

			/* SW_OVERRUN belongs to a batch's first byte */
			if (n > 0 && (ef & UDI_X_SERIAL_RX_SW_OVERRUN))
				break;
			cb->data[n++] = p->ring[p->r_head];
			f |= ef;
			p->r_head = (p->r_head + 1) % RING;
			p->r_len--;
			if (ef & RX_ENDS)
				break;
		}
		if (p->pend_modem)
			f |= UDI_X_SERIAL_RX_MODEM;
		if (p->pend_lost)
			f |= UDI_X_SERIAL_RX_STATE_LOST;
		cb->modem_delta = p->pend_modem ? UDI_X_SERIAL_CTS : 0;
		p->pend_modem = p->pend_lost = FALSE;
		if (n == 0 && p->pend_gone) {
			f |= UDI_X_SERIAL_RX_GONE;	/* the last one */
			p->pend_gone = FALSE;
		}
		cb->count = (udi_ubit8_t)n;
		cb->flags = f;
		cb->modem = modem_now(p);
		cb->reserved[0] = cb->reserved[1] = cb->reserved[2] = 0;
		cb->time.sec = cb->time.nsec = 0;
		udi_x_serial_rx_ind(cb);
	}
	if (!p->card->gone)
		throttle_check(p);
}

/* Nothing answers any more: no register access from now on. */
static void
card_gone(card_t *c)
{
	int i;

	if (c->gone)
		return;
	c->gone = TRUE;
	udi_debug_printf("udi_ipoctal: the carrier has gone\n");
	for (i = 0; i < N_PORT; i++) {
		port_t *p = c->port[i];

		if (p == NULL)
			continue;
		p->pending = 0;
		p->svc_due = FALSE;
		if (p->child != C_BOUND)
			continue;
		tx_abort_all(p, UDI_STAT_NOT_RESPONDING);
		p->pend_gone = TRUE;
		rx_flush(p);
		ctrl_next(p);
	}
}

static void
service_done(port_t *p)
{
	udi_ubit8_t *m = p->mem;
	unsigned n = mget(m, M_RXN), done = mget(m, M_TXDONE), i;
	udi_boolean_t cts;

	if (mget(m, M_GONE) || p->card->gone) {
		p->b_prio = p->b_q = 0;
		card_gone(p->card);
		return;
	}
	if (p->b_last && done == p->b_n)
		p->irq &= (udi_ubit8_t)~INT_TX;
	else
		p->tx_wait = TRUE;
	if (mget(m, M_TXOFF))
		p->tx_hw = FALSE;
	for (i = 0; i < n && i < RXMAX; i++) {
		udi_ubit8_t sr = m[M_RX + 2 * i], ch = m[M_RX + 2 * i + 1];
		udi_ubit8_t f = 0;

		if (p->child != C_BOUND)
			continue;	/* nobody wants it */
		if (sr & SR_BREAK) {
			f = UDI_X_SERIAL_RX_BREAK;
			ch = 0;
			p->st_brk++;
		} else if (sr & SR_FRAMING) {
			f = UDI_X_SERIAL_RX_FRAMING;
			p->st_fe++;
		} else if (sr & SR_PARITY) {
			f = UDI_X_SERIAL_RX_PARITY;
			p->st_pe++;
		}
		if (sr & SR_OVERRUN) {
			f |= UDI_X_SERIAL_RX_OVERRUN;
			p->st_oe++;
		}
		if (f == 0 && (p->flow & UDI_X_SERIAL_FLOW_XON_OUT) &&
		    (ch == p->xon_c || ch == p->xoff_c)) {
			p->peer_xoff = ch == p->xoff_c;
			continue;
		}
		if (!(p->pending & P_FLUSH_RX))	/* flushed meanwhile */
			ring_put(p, ch, f);
	}
	/* the pin is low while CTS is asserted */
	cts = !(mget(m, M_IPR) & (p->index & 1 ? IPR_CTSN_B : IPR_CTSN_A));
	if (cts != p->cts) {
		p->cts = cts;
		p->st_cts++;
		p->pend_modem = p->child == C_BOUND;
	}
	tx_sent(p, done);
	rx_flush(p);
}

/* what L_LINE programs, from our copy */
static void
line_run(port_t *p)
{
	mset(p->mem, M_MR1, p->mr1);
	mset(p->mem, M_MR2, p->mr2);
	mset(p->mem, M_CSR, p->csr);
	mset(p->mem, M_NCMD, 0);
	ctl_cmds(p, TRUE);
	p->tx_hw = p->breaking;
	if (p->breaking) {		/* a break is on across a RESUME */
		cmd(p, CR_TX_ON);
		cmd(p, CR_BREAK_ON);
	}
	p->irq = p->child == C_BOUND ? INT_RX : 0;
	run(p, L_LINE);
}

static void
suspend_try(card_t *c)
{
	udi_mgmt_cb_t *m = c->suspend_mgmt;
	int i;

	if (m == NULL || c->busy)
		return;
	for (i = 0; i < N_PORT; i++)
		if (c->port[i] != NULL && c->port[i]->busy)
			return;
	c->suspend_mgmt = NULL;
	udi_devmgmt_ack(m, 0, UDI_OK);
}

static void
eng_kick(port_t *p)
{
	card_t *c = p->card;

	if (p->busy)
		return;
	if (c->suspended) {
		suspend_try(c);
		/* a client that leaves meanwhile need not wait: RESUME writes
		 * everything */
		if (p->child == C_UNBINDING) {
			p->pending = 0;
			p->breaking = FALSE;
			if (p->cur != NULL)
				ctrl_ack(p, UDI_STAT_TERMINATED);
			child_unbind_try(p);
		}
		return;
	}
	if (c->gone) {
		p->pending = 0;
		p->svc_due = FALSE;
	}
	if (p->pending & P_LINE) {
		p->pending = 0;
		line_run(p);
		return;
	}
	if (p->pending != 0) {
		mset(p->mem, M_NCMD, 0);
		if (p->pending & P_FLUSH_TX) {
			cmd(p, CR_RESET_TX);
			p->tx_hw = p->breaking;
			if (p->breaking) {
				cmd(p, CR_TX_ON);
				cmd(p, CR_BREAK_ON);
			}
			p->irq &= (udi_ubit8_t)~INT_TX;
			p->tx_wait = FALSE;
		}
		if (p->pending & P_FLUSH_RX) {
			cmd(p, CR_RESET_RX);	/* disables it as well */
			p->rx_hw = FALSE;
		}
		if (p->child != C_BOUND)
			p->irq = 0;
		ctl_cmds(p, FALSE);
		p->pending = 0;
		run(p, L_CMD);
		return;
	}
	if (p->k == K_LINE || p->k == K_BREAK_ON || p->k == K_BREAK_OFF) {
		ctrl_next(p);
		if (p->busy)
			return;
	}
	if (!c->gone && (p->svc_due || (!p->tx_wait && (prio_allowed(p) ||
	    (p->tx_len > 0 && tx_allowed(p)))))) {
		p->svc_due = FALSE;
		build_batch(p);
		run(p, L_SERVICE);
		return;
	}
	if (p->child == C_UNBINDING)
		child_unbind_try(p);
	if (c->unbind_mgmt != NULL)
		teardown_try(c);
}

/* ---- the carrier's timer -------------------------------------------------- */

/* what the control registers have to hold */
static udi_ubit32_t
slot_ctrl(card_t *c, int slot)
{
	return c->slots & 1 << slot && c->teardown == T_NONE ? CTRL_INT_EN : 0;
}

static void
check_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	card_t *c = gcb->context;
	udi_ubit32_t late;
	int i;

	(void)buf; (void)result;
	c->busy = FALSE;
	for (i = 0; i < N_SLOT; i++)
		if (st != UDI_OK || mget(c->mem, C_CTRL_RD + 4 * (unsigned)i) !=
		    slot_ctrl(c, i))
			card_gone(c);
	late = mget(c->mem, C_STATUS) >> 12 & c->slots;
	if (!c->gone && late != 0 && !c->timed_out) {
		c->timed_out = TRUE;
		udi_debug_printf("udi_ipoctal: no answer from slots %x\n",
				 (unsigned)late);
	}
	suspend_try(c);
	if (c->unbind_mgmt != NULL)
		teardown_try(c);
}

static void
tick(void *context, udi_ubit32_t nmissed)
{
	card_t *c = context;
	int i;

	c->ticks += 1 + nmissed;
	if (!c->busy && !c->gone) {
		c->busy = TRUE;
		udi_pio_trans(check_done, c->io_gcb, c->ctl, L_CTL_CHECK, NULL,
			      c->mem);
	}
	for (i = 0; i < N_PORT; i++) {
		port_t *p = c->port[i];

		if (p == NULL || (p->child == C_NONE && !p->tx_hw))
			continue;
		p->svc_due = TRUE;
		p->tx_wait = FALSE;
		eng_kick(p);
		if (p->k == K_LINE_DRAIN || p->k == K_DRAIN ||
		    p->k == K_BREAK_DRAIN) {
			ctrl_next(p);
			eng_kick(p);
		}
	}
}

static void
tick_start(card_t *c)
{
	udi_time_t t;

	t.seconds = 0;
	t.nanoseconds = TICK_MS * 1000000UL;
	c->tick_on = TRUE;
	udi_timer_start_repeating(tick, c->tick_gcb, t);
}

static void
tick_stop(card_t *c)
{
	if (c->tick_on)
		udi_timer_cancel(c->tick_gcb);
	c->tick_on = FALSE;
}

/* ---- control requests ----------------------------------------------------- */

static void
ctrl_ack(port_t *p, udi_status_t st)
{
	udi_x_serial_ctrl_cb_t *cb = p->cur;

	p->cur = NULL;
	p->k = K_NONE;
	p->cur_st = UDI_OK;
	ser_ctrl_ack(p, cb, st);
}

static void
brk_timer(udi_cb_t *gcb)
{
	port_t *p = gcb->context;

	p->brk_timing = FALSE;
	if (p->k == K_BREAK_WAIT)
		p->k = K_BREAK_OFF;
	eng_kick(p);
}

/* SET_LINE's settings into p, or why the chip cannot do them. */
static udi_status_t
line_from(port_t *p, const udi_x_serial_ctrl_cb_t *cb)
{
	static const udi_ubit8_t parity[] = {	/* by UDI_X_SERIAL_PARITY_* */
		MR1_NOPARITY, MR1_ODD, 0, MR1_FORCE | MR1_ODD, MR1_FORCE
	};
	unsigned i;
	udi_ubit8_t stop;

	if (cb->data_bits == 9 || (cb->flow & ~(UDI_X_SERIAL_FLOW_RTS_CTS |
						UDI_X_SERIAL_FLOW_XON_XOFF)))
		return UDI_STAT_NOT_SUPPORTED;
	for (i = 0; i < NELEM(baud_table) && baud_table[i].baud != cb->baud; i++)
		;
	if (i == NELEM(baud_table) || cb->data_bits < 5 || cb->data_bits > 8 ||
	    cb->parity >= NELEM(parity) ||
	    cb->xoff_limit > RING || cb->xon_limit > RING ||
	    (cb->xoff_limit != 0 && cb->xon_limit >= cb->xoff_limit))
		return UDI_STAT_INVALID_STATE;
	/* With 5 data bits the chip adds half a bit to the codes 0 to 7, and
	 * 0 is 1.06 bits. */
	if (cb->stop_bits == UDI_X_SERIAL_STOP_2)
		stop = MR2_STOP2;
	else if (cb->stop_bits == UDI_X_SERIAL_STOP_1)
		stop = cb->data_bits == 5 ? 0 : MR2_STOP1;
	else if (cb->stop_bits == UDI_X_SERIAL_STOP_1_5 && cb->data_bits == 5)
		stop = MR2_STOP1;
	else
		return UDI_STAT_INVALID_STATE;

	p->baud = baud_table[i].baud;
	p->csr = (udi_ubit8_t)(baud_table[i].code << 4 | baud_table[i].code);
	p->mr1 = (udi_ubit8_t)(parity[cb->parity] | (cb->data_bits - 5));
	p->mr2 = (udi_ubit8_t)(stop |
		(cb->flow & UDI_X_SERIAL_FLOW_RTS_CTS ? MR2_CTS : 0));
	if (cb->flow != p->flow) {
		/* leaving a flow mode releases what it held */
		p->peer_xoff = FALSE;
		if (p->throttled && (p->flow & UDI_X_SERIAL_FLOW_XON_IN))
			p->tx_prio = 0x100U | p->xon_c;
		if (p->flow & UDI_X_SERIAL_FLOW_RTS_CTS)
			p->rts = TRUE;
		p->throttled = FALSE;
		p->flow = cb->flow;
	}
	p->xon_c = cb->xon_char != 0 ? cb->xon_char : XON;
	p->xoff_c = cb->xoff_char != 0 ? cb->xoff_char : XOFF;
	p->r_high = cb->xoff_limit != 0 ? cb->xoff_limit : RING_HIGH;
	p->r_low = cb->xon_limit != 0 ? cb->xon_limit : RING_LOW;
	if (p->r_low >= p->r_high)
		p->r_low = p->r_high / 2;
	return UDI_OK;
}

/* everything queued has left the wire */
static udi_boolean_t
tx_drained(port_t *p)
{
	return p->tx_len == 0 && p->tx_prio == 0 && !p->tx_hw && !p->busy;
}

/* Start the next queued request, or move the current one along. */
static void
ctrl_next(port_t *p)
{
	udi_x_serial_ctrl_cb_t *cb;
	udi_ubit32_t limit;
	udi_time_t t;
	udi_status_t st;

	for (;;) {
		if (p->card->suspended)
			return;
		if (p->cur == NULL) {
			if (p->c_len == 0)
				return;
			p->cur = p->ctrlq[p->c_head];
			p->c_head = (p->c_head + 1) % N_CTRLQ;
			p->c_len--;
			p->k = K_NONE;
			p->cur_st = UDI_OK;
		}
		cb = p->cur;
		if (p->card->gone) {
			if (p->brk_timing)
				udi_timer_cancel(p->brk_gcb);
			p->brk_timing = p->breaking = FALSE;
			ctrl_ack(p, UDI_STAT_NOT_RESPONDING);
			continue;
		}
		switch (p->k) {
		case K_NONE:
			switch (cb->op) {
			case UDI_X_SERIAL_CTRL_SET_LINE:
				st = line_from(p, cb);
				if (st != UDI_OK) {
					ctrl_ack(p, st);
					continue;
				}
				p->k = K_LINE_DRAIN;
				break;
			case UDI_X_SERIAL_CTRL_BREAK:
				if (cb->arg < 1 || cb->arg > 10000) {
					ctrl_ack(p, UDI_STAT_INVALID_STATE);
					continue;
				}
				p->k = K_BREAK_DRAIN;
				break;
			case UDI_X_SERIAL_CTRL_DRAIN:
				p->k = K_DRAIN;
				break;
			default:
				ctrl_ack(p, UDI_STAT_NOT_SUPPORTED);
				continue;
			}
			p->t0 = p->card->ticks;
			p->svc_due = TRUE;
			continue;
		case K_LINE_DRAIN:
			/* new settings must not hit a character on its way:
			 * the transmitter stops first, the queue waits. And
			 * L_LINE resets the receiver, so the service that is
			 * due empties it. */
			if ((p->tx_hw || p->svc_due || p->busy) &&
			    p->card->ticks - p->t0 < LINE_WAIT)
				return;
			p->k = K_LINE;
			/* FALLTHROUGH */
		case K_LINE:
			if (p->busy)
				return;
			p->k = K_DONE;
			line_run(p);
			return;
		case K_DRAIN:
		case K_BREAK_DRAIN:
			if (!tx_drained(p)) {
				limit = p->k == K_DRAIN ? cb->arg :
					UDI_X_SERIAL_BREAK_DRAIN_MS;
				if (limit == 0 || (p->card->ticks - p->t0) *
				    TICK_MS < limit)
					return;
				ctrl_ack(p, UDI_STAT_TIMEOUT);
				continue;
			}
			if (p->k == K_DRAIN) {
				ctrl_ack(p, UDI_OK);
				continue;
			}
			p->k = K_BREAK_ON;
			/* FALLTHROUGH */
		case K_BREAK_ON:
			if (p->busy)
				return;
			p->breaking = p->tx_hw = TRUE;
			p->k = K_BREAK_WAIT;
			t.seconds = cb->arg / 1000;
			t.nanoseconds = (cb->arg % 1000) * 1000000UL;
			p->brk_timing = TRUE;
			udi_timer_start(brk_timer, p->brk_gcb, t);
			mset(p->mem, M_NCMD, 0);
			cmd(p, CR_TX_ON);
			cmd(p, CR_BREAK_ON);
			run(p, L_CMD);
			return;
		case K_BREAK_WAIT:
			return;
		case K_BREAK_OFF:
			if (p->busy)
				return;
			p->breaking = FALSE;	/* a service disables Tx */
			p->k = K_DONE;
			mset(p->mem, M_NCMD, 0);
			cmd(p, CR_BREAK_OFF);
			run(p, L_CMD);
			return;
		default:		/* K_DONE */
			if (cb->op == UDI_X_SERIAL_CTRL_SET_LINE)
				cb->baud = p->baud;
			ctrl_ack(p, p->cur_st);
			continue;
		}
	}
}

/* The requests that never wait behind a DRAIN or a BREAK. TRUE if cb was one. */
static udi_boolean_t
ctrl_immediate(port_t *p, udi_x_serial_ctrl_cb_t *cb)
{
	switch (cb->op) {
	case UDI_X_SERIAL_CTRL_SET_MODEM:
		/* there is no DTR. With RTS/CTS flow control RTS is ours. */
		if ((cb->modem_mask & UDI_X_SERIAL_RTS) &&
		    !(p->flow & UDI_X_SERIAL_FLOW_RTS_CTS)) {
			p->rts = (cb->modem & UDI_X_SERIAL_RTS) != 0;
			p->pending |= P_CTL;
		}
		break;
	case UDI_X_SERIAL_CTRL_GET_MODEM:
		break;
	case UDI_X_SERIAL_CTRL_SEND_XCHAR:
		p->tx_prio = 0x100U | (cb->arg & 0xFF);
		break;
	case UDI_X_SERIAL_CTRL_FLUSH:
		if (cb->arg & UDI_X_SERIAL_FLUSH_RX) {
			p->r_head = p->r_len = 0;
			p->pend_sw = FALSE;
			p->pending |= P_FLUSH_RX;
		}
		if (cb->arg & UDI_X_SERIAL_FLUSH_TX) {
			tx_abort_all(p, UDI_STAT_ABORTED);
			/* An XON or XOFF of ours has to go out, or the far end
			 * waits for ever or does not stop. It may be one of the
			 * two characters in the chip, so these stay as well. */
			if (!(p->flow & UDI_X_SERIAL_FLOW_XON_IN)) {
				p->tx_prio = p->b_prio = 0;
				p->pending |= P_FLUSH_TX;
			}
			if (p->k == K_DRAIN || p->k == K_BREAK_DRAIN)
				ctrl_ack(p, UDI_STAT_ABORTED);
		}
		throttle_check(p);
		break;
	default:
		return FALSE;
	}
	eng_kick(p);
	ser_ctrl_ack(p, cb, UDI_OK);
	return TRUE;
}

/*
 * udi_channel_op_abort on a ctrl_req or tx_req: a drain ends, a running break
 * is cut short, a queued request is taken out, all ABORTED. What the chip is
 * already working on finishes.
 */
static void
op_abort(port_t *p, udi_cb_t *orig)
{
	int i, j;
	unsigned before;

	if (p->cur != NULL && UDI_GCB(p->cur) == orig) {
		if (p->k == K_DRAIN || p->k == K_BREAK_DRAIN ||
		    p->k == K_BREAK_ON) {
			ctrl_ack(p, UDI_STAT_ABORTED);
			ctrl_next(p);
		} else if (p->k == K_BREAK_WAIT) {
			if (p->brk_timing)
				udi_timer_cancel(p->brk_gcb);
			p->brk_timing = FALSE;
			p->cur_st = UDI_STAT_ABORTED;
			p->k = K_BREAK_OFF;
		}
		eng_kick(p);
		return;
	}
	for (i = 0; i < p->c_len; i++) {
		udi_x_serial_ctrl_cb_t *cb = p->ctrlq[(p->c_head + i) % N_CTRLQ];

		if (UDI_GCB(cb) != orig)
			continue;
		for (j = i; j + 1 < p->c_len; j++)
			p->ctrlq[(p->c_head + j) % N_CTRLQ] =
				p->ctrlq[(p->c_head + j + 1) % N_CTRLQ];
		p->c_len--;
		ser_ctrl_ack(p, cb, UDI_STAT_ABORTED);
		return;
	}
	for (i = 0, before = 0; i < p->tx_len; i++) {
		udi_x_serial_data_cb_t *cb = p->txq[(p->tx_head + i) % N_TXQ];

		if (UDI_GCB(cb) != orig) {
			before += cb->count - (i == 0 ? p->tx_off : 0);
			continue;
		}
		/* partly sent, or in the batch being written */
		if ((i == 0 && p->tx_off > 0) || before < p->b_q)
			return;
		for (j = i; j + 1 < p->tx_len; j++)
			p->txq[(p->tx_head + j) % N_TXQ] =
				p->txq[(p->tx_head + j + 1) % N_TXQ];
		p->tx_len--;
		cb->count = 0;
		ser_tx_ack(p, cb, UDI_STAT_ABORTED);
		return;
	}
}

/* ---- trans completion ----------------------------------------------------- */

static void
trans_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	port_t *p = gcb->context;

	(void)buf; (void)result;
	p->busy = FALSE;
	if (st != UDI_OK)
		card_gone(p->card);
	ctrl_next(p);
	eng_kick(p);
}

static void
svc_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	port_t *p = gcb->context;

	(void)buf; (void)result;
	p->busy = FALSE;
	if (st != UDI_OK)
		mset(p->mem, M_GONE, 1);	/* the rest is from before */
	service_done(p);
	ctrl_next(p);
	eng_kick(p);
}

/* ---- interrupts ----------------------------------------------------------- */

static void
o_intr_event_ind(udi_intr_event_cb_t *cb, udi_ubit8_t flags)
{
	card_t *c = UDI_GCB(cb)->context;
	unsigned due = cb->intr_result, blk, i;

	(void)flags;
	udi_intr_event_rdy(cb);
	for (blk = 0; blk < N_PORT / 2; blk++) {
		port_t **pair = &c->port[2 * blk];

		if (!(due & 1U << blk) || pair[0] == NULL || c->gone)
			continue;
		/* Both, before either runs: see block_mask(). */
		for (i = 0; i < 2; i++) {
			pair[i]->svc_due = TRUE;
			pair[i]->tx_wait = FALSE;
		}
		eng_kick(pair[0]);
		eng_kick(pair[1]);
	}
}

static void
o_intr_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

/* ---- udi_x_serial provider ops -------------------------------------------- */

/* the port a child's channel belongs to */
static port_t *
port_of(udi_cb_t *gcb)
{
	o_chan_t *ch = gcb->context;

	return ch->card->port[ch->child_ID];
}

static void
abort_stop(port_t *p)
{
	if (p->abort_timing)
		udi_timer_cancel(p->abort_gcb);
	p->abort_timing = FALSE;
	p->n_abort = 0;
}

static void
abort_timer(udi_cb_t *gcb)
{
	port_t *p = gcb->context;

	p->abort_timing = FALSE;
	while (p->n_abort > 0 && p->child == C_BOUND)
		op_abort(p, p->abort_orig[--p->n_abort]);
	p->n_abort = 0;
}

/* The client has gone without an unbind_req. Its cbs are freed, as there is
 * nobody to answer. */
static void
child_closed(port_t *p)
{
	if (p->child == C_NONE || p->child == C_CLOSED)
		return;
	abort_stop(p);
	while (p->tx_len > 0)
		udi_cb_free(UDI_GCB(tx_pop(p)));
	p->b_q = p->b_prio = 0;
	p->tx_prio = 0;
	while (p->c_len > 0) {
		udi_cb_free(UDI_GCB(p->ctrlq[p->c_head]));
		p->c_head = (p->c_head + 1) % N_CTRLQ;
		p->c_len--;
	}
	if (p->cur != NULL)
		udi_cb_free(UDI_GCB(p->cur));
	p->cur = NULL;
	p->k = K_NONE;
	if (p->brk_timing)
		udi_timer_cancel(p->brk_gcb);
	p->brk_timing = p->breaking = FALSE;
	if (p->child == C_BINDING) {
		p->child = C_CLOSED;	/* rx_got finishes the job */
		return;
	}
	while (p->n_rx_free > 0)
		udi_cb_free(UDI_GCB(p->rx_free[--p->n_rx_free]));
	p->n_rx = 0;
	if (p->unbind_cb != NULL)
		udi_cb_free(UDI_GCB(p->unbind_cb));
	p->unbind_cb = NULL;
	p->child = C_NONE;
	p->rts = FALSE;
	p->pending = p->card->gone ? 0 : P_LINE;	/* also ends a break */
	eng_kick(p);
}

static void
o_ser_channel_event_ind(udi_channel_event_cb_t *cb)
{
	port_t *p = UDI_GCB(cb)->context != NULL ? port_of(UDI_GCB(cb)) : NULL;
	udi_time_t t;

	if (cb->event == UDI_CHANNEL_CLOSED && p != NULL &&
	    UDI_GCB(cb)->channel == p->chan) {
		child_closed(p);
		if (p->card->unbind_mgmt != NULL)
			teardown_try(p->card);
	} else if (cb->event == UDI_CHANNEL_OP_ABORTED && p != NULL &&
		   p->child == C_BOUND) {
		/* Complete the event first and act a moment later: env/common
		 * cannot take the answer to the aborted request from inside
		 * this handler. */
		if (p->n_abort < N_ABORTQ)
			p->abort_orig[p->n_abort++] = cb->params.orig_cb;
		if (!p->abort_timing) {
			t.seconds = 0;
			t.nanoseconds = 1000000UL;
			p->abort_timing = TRUE;
			udi_timer_start(abort_timer, p->abort_gcb, t);
		}
	}
	udi_channel_event_complete(cb, UDI_OK);
}

static void
line_default(port_t *p)
{
	p->mr1 = MR1_NOPARITY | 3;	/* 9600 8N1 */
	p->mr2 = MR2_STOP1;
	p->csr = 0xBB;
	p->baud = 9600;
	p->flow = UDI_X_SERIAL_FLOW_NONE;
	p->xon_c = XON;
	p->xoff_c = XOFF;
	p->r_high = RING_HIGH;
	p->r_low = RING_LOW;
}

static void
rx_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	port_t *p = port_of(gcb);
	udi_x_serial_bind_cb_t *b = UDI_MCB(gcb, udi_x_serial_bind_cb_t);

	if (new_cb != NULL) {
		new_cb->context = gcb->context;
		p->rx_free[p->n_rx_free++] =
			UDI_MCB(new_cb, udi_x_serial_data_cb_t);
		p->n_rx++;
	}
	if (p->child == C_CLOSED) {	/* the client went meanwhile */
		while (p->n_rx_free > 0)
			udi_cb_free(UDI_GCB(p->rx_free[--p->n_rx_free]));
		p->n_rx = 0;
		p->child = C_NONE;
		udi_cb_free(gcb);
		if (p->card->unbind_mgmt != NULL)
			teardown_try(p->card);
		return;
	}
	if (p->n_rx < N_RX) {
		udi_cb_alloc(rx_got, gcb, O_CB_RX, p->chan);
		return;
	}
	line_default(p);
	p->peer_xoff = p->throttled = FALSE;
	p->tx_prio = 0;
	p->r_head = p->r_len = 0;
	p->pend_sw = p->pend_modem = p->pend_lost = p->pend_gone = FALSE;
	p->st_rx = p->st_tx = p->st_oe = p->st_sw = 0;
	p->st_pe = p->st_fe = p->st_brk = p->st_cts = 0;
	p->rts = TRUE;
	p->child = C_BOUND;
	b->meta_version = UDI_X_SERIAL_VERSION_CURRENT;
	b->max_req = N_TXQ;
	b->n_ind = N_RX;
	b->instance_flags = 0;
	b->kind = UDI_X_SERIAL_KIND_UART;
	b->type = UDI_X_SERIAL_TYPE_OTHER;
	b->caps = UDI_X_SERIAL_CAP_RTS_CTS | UDI_X_SERIAL_CAP_XON_XOFF |
		UDI_X_SERIAL_CAP_MODEM | UDI_X_SERIAL_CAP_BREAK |
		UDI_X_SERIAL_CAP_ERR_PRECISE;
	b->fifo_size = 1;		/* one holding register */
	b->max_xfer = UDI_X_SERIAL_DATA_MAX;
	b->max_baud = BAUD_MAX;
	b->min_baud = BAUD_MIN;
	udi_x_serial_bind_ack(b, UDI_OK);
	p->pending |= P_LINE;
	p->svc_due = TRUE;		/* and pick up CTS */
	eng_kick(p);
}

static void
o_ser_bind_req(udi_x_serial_bind_cb_t *cb)
{
	port_t *p = port_of(UDI_GCB(cb));

	if (cb->meta_version != UDI_X_SERIAL_VERSION_CURRENT) {
		cb->meta_version = UDI_X_SERIAL_VERSION_CURRENT;
		udi_x_serial_bind_ack(cb, UDI_STAT_ATTR_MISMATCH);
		return;
	}
	if (p->child != C_NONE || !p->card->bound || p->card->gone ||
	    p->card->unbind_mgmt != NULL) {
		udi_x_serial_bind_ack(cb, UDI_STAT_CANNOT_BIND);
		return;
	}
	p->child = C_BINDING;
	p->chan = UDI_GCB(cb)->channel;
	p->n_rx = p->n_rx_free = 0;
	rx_got(UDI_GCB(cb), NULL);
}

static void
child_unbind_try(port_t *p)
{
	udi_x_serial_bind_cb_t *cb = p->unbind_cb;

	if (cb == NULL || p->n_rx_free < p->n_rx || p->cur != NULL ||
	    p->busy || p->pending != 0)
		return;
	p->unbind_cb = NULL;
	while (p->n_rx_free > 0)
		udi_cb_free(UDI_GCB(p->rx_free[--p->n_rx_free]));
	p->n_rx = 0;
	p->child = C_NONE;
	udi_x_serial_unbind_ack(cb);
	if (p->card->unbind_mgmt != NULL)
		teardown_try(p->card);
}

static void
o_ser_unbind_req(udi_x_serial_bind_cb_t *cb)
{
	port_t *p = port_of(UDI_GCB(cb));

	if (p->child != C_BOUND) {
		udi_x_serial_unbind_ack(cb);
		return;
	}
	p->child = C_UNBINDING;
	p->unbind_cb = cb;
	abort_stop(p);
	p->tx_prio = 0;
	tx_abort_all(p, UDI_STAT_TERMINATED);
	while (p->c_len > 0) {
		udi_x_serial_ctrl_cb_t *ctrl = p->ctrlq[p->c_head];

		p->c_head = (p->c_head + 1) % N_CTRLQ;
		p->c_len--;
		ser_ctrl_ack(p, ctrl, UDI_STAT_TERMINATED);
	}
	/* A break ends now. What the chip is working on finishes. */
	if (p->k == K_DRAIN || p->k == K_BREAK_DRAIN || p->k == K_BREAK_ON ||
	    p->k == K_LINE_DRAIN) {
		ctrl_ack(p, UDI_STAT_TERMINATED);
	} else if (p->k == K_BREAK_WAIT) {
		if (p->brk_timing)
			udi_timer_cancel(p->brk_gcb);
		p->brk_timing = FALSE;
		p->cur_st = UDI_STAT_TERMINATED;
		p->k = K_BREAK_OFF;
	}
	/* RTS down, receiver and interrupts off. The transmitter finishes its
	 * last characters, and the timer then turns it off. */
	p->rts = FALSE;
	if (!p->card->gone) {
		p->pending |= P_CTL;
		p->svc_due = TRUE;
	}
	eng_kick(p);
	child_unbind_try(p);
}

static void
o_ser_ctrl_req(udi_x_serial_ctrl_cb_t *cb)
{
	port_t *p = port_of(UDI_GCB(cb));

	if (p->child != C_BOUND) {
		ser_ctrl_ack(p, cb, UDI_STAT_INVALID_STATE);
		return;
	}
	if (p->card->gone) {
		ser_ctrl_ack(p, cb, UDI_STAT_NOT_RESPONDING);
		return;
	}
	if (ctrl_immediate(p, cb))
		return;
	if (p->c_len == N_CTRLQ) {
		ser_ctrl_ack(p, cb, UDI_STAT_BUSY);
		return;
	}
	p->ctrlq[(p->c_head + p->c_len) % N_CTRLQ] = cb;
	p->c_len++;
	if (p->cur == NULL)
		ctrl_next(p);
	eng_kick(p);
}

static void
o_ser_tx_req(udi_x_serial_data_cb_t *cb)
{
	port_t *p = port_of(UDI_GCB(cb));
	udi_status_t st = p->child != C_BOUND ||
		cb->count > UDI_X_SERIAL_DATA_MAX ? UDI_STAT_INVALID_STATE :
		p->card->gone ? UDI_STAT_NOT_RESPONDING :
		p->tx_len == N_TXQ ? UDI_STAT_BUSY : UDI_OK;

	if (st != UDI_OK) {
		cb->count = 0;
		ser_tx_ack(p, cb, st);
		return;
	}
	p->txq[(p->tx_head + p->tx_len) % N_TXQ] = cb;
	p->tx_len++;
	eng_kick(p);
}

static void
o_ser_rx_res(udi_x_serial_data_cb_t *cb)
{
	port_t *p = port_of(UDI_GCB(cb));

	if (p->n_rx_free < N_RX)
		p->rx_free[p->n_rx_free++] = cb;
	else
		udi_cb_free(UDI_GCB(cb));
	if (p->child == C_UNBINDING) {
		child_unbind_try(p);
		return;
	}
	rx_flush(p);
	eng_kick(p);
}

static void
o_ser_info_req(udi_x_serial_info_cb_t *cb)
{
	port_t *p = port_of(UDI_GCB(cb));

	cb->rx_bytes = p->st_rx;
	cb->tx_bytes = p->st_tx;
	cb->overruns = p->st_oe;
	cb->sw_overruns = p->st_sw;
	cb->parity_errs = p->st_pe;
	cb->framing_errs = p->st_fe;
	cb->breaks = p->st_brk;
	cb->cts = p->st_cts;
	cb->dsr = cb->rng = cb->dcd = 0;
	udi_x_serial_info_ack(cb, p->child == C_BOUND ? UDI_OK :
			      UDI_STAT_INVALID_STATE);
}

/* ---- parent (bridge) bind ------------------------------------------------- */

static void bind_port_gcb(udi_cb_t *gcb, udi_cb_t *new_cb);
static void bind_port_next(card_t *c);
static void bind_intr_attach(udi_cb_t *gcb, udi_cb_t *new_cb);
static void bind_enabled(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st,
			 udi_ubit16_t result);
static void ctl_set(card_t *c, udi_pio_trans_call_t *done);

/* The management agent unbinds next, and teardown_try frees what there is. */
static void
bind_end(card_t *c, udi_status_t st)
{
	udi_cb_t *cb = c->active_cb;

	c->active_cb = NULL;
	udi_channel_event_complete(UDI_MCB(cb, udi_channel_event_cb_t), st);
}

static void
o_bus_channel_event_ind(udi_channel_event_cb_t *cb)
{
	card_t *c = UDI_GCB(cb)->context;

	if (cb->event != UDI_CHANNEL_BOUND) {
		udi_channel_event_complete(cb, UDI_OK);
		return;
	}
	c->active_cb = UDI_GCB(cb);
	udi_bus_bind_req(UDI_MCB(cb->params.parent_bound.bind_cb,
				 udi_bus_bind_cb_t));
}

/* CRC-16/CCITT over the bytes that the PROM counts, its own one as 0 */
static udi_boolean_t
id_crc_ok(const udi_ubit8_t *id)
{
	unsigned n = id[ID_COUNT], i, bit;
	udi_ubit16_t crc = 0xFFFF;

	if (n <= ID_CRC || n > ID_BYTES)
		return FALSE;
	for (i = 0; i < n; i++) {
		crc ^= (udi_ubit16_t)((i == ID_CRC ? 0U : id[i]) << 8);
		for (bit = 0; bit < 8; bit++)
			crc = (udi_ubit16_t)(crc & 0x8000 ?
					     (crc << 1) ^ 0x1021 : crc << 1);
	}
	return (~crc & 0xFF) == id[ID_CRC];
}

/* which slots have a module that we know */
static void
bind_id_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st,
	     udi_ubit16_t result)
{
	card_t *c = gcb->context;
	int slot;

	(void)buf; (void)result;
	c->busy = FALSE;
	if (st != UDI_OK) {
		udi_debug_printf("udi_ipoctal: the ID PROMs do not answer\n");
		c->gone = TRUE;
		bind_end(c, UDI_STAT_CANNOT_BIND);
		return;
	}
	for (slot = 0; slot < N_SLOT; slot++) {
		const udi_ubit8_t *id = c->mem + C_ID + slot * ID_BYTES;

		if (id[0] != 'I' || id[1] != 'P' || id[2] != 'A' ||
		    (id[3] != 'C' && id[3] != 'H'))
			continue;	/* empty, or not format 1 */
		if (!id_crc_ok(id) || id[ID_MAKER] != MAKER_SBS ||
		    id[ID_MODEL] != MODEL_OCTAL232) {
			udi_debug_printf("udi_ipoctal: slot %d: module %02x:%02x "
					 "is not supported\n", slot,
					 id[ID_MAKER], id[ID_MODEL]);
			continue;
		}
		c->slots |= (udi_ubit8_t)(1 << slot);
		udi_debug_printf("udi_ipoctal: slot %d: IP-Octal 232\n", slot);
	}
	c->at = -1;
	bind_port_next(c);
}

static void
bind_ctl_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st,
	      udi_ubit16_t result)
{
	card_t *c = gcb->context;
	int i;

	(void)buf; (void)result;
	c->busy = FALSE;
	for (i = 0; i < N_SLOT && st == UDI_OK; i++)
		if (mget(c->mem, C_CTRL_RD + 4 * (unsigned)i) != 0)
			st = UDI_STAT_CANNOT_BIND;
	if (st != UDI_OK) {
		udi_debug_printf("udi_ipoctal: the carrier does not answer\n");
		c->gone = TRUE;
		bind_end(c, UDI_STAT_CANNOT_BIND);
		return;
	}
	c->busy = TRUE;
	udi_pio_trans(bind_id_done, gcb, c->mod, L_ID, NULL, c->mem);
}

static void
bind_bridge_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st,
		 udi_ubit16_t result)
{
	card_t *c = gcb->context;
	unsigned i;

	(void)buf; (void)result;
	c->busy = FALSE;
	if (st != UDI_OK || (mget(c->mem, C_LAS0) & BRD_BIG) ||
	    !(mget(c->mem, C_LAS1) & BRD_BIG)) {
		udi_debug_printf("udi_ipoctal: the bridge does not answer\n");
		c->gone = TRUE;
		bind_end(c, UDI_STAT_CANNOT_BIND);
		return;
	}
	for (i = 0; i < N_SLOT; i++)
		mset(c->mem, C_CTRL + 4 * i, 0);
	c->busy = TRUE;
	udi_pio_trans(bind_ctl_done, gcb, c->ctl, L_CTL_SET, NULL, c->mem);
}

static void
bind_tick_gcb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	card_t *c = gcb->context;

	new_cb->context = c;
	c->tick_gcb = new_cb;
	c->busy = TRUE;
	udi_pio_trans(bind_bridge_done, c->io_gcb, c->bridge, 0, NULL, c->mem);
}

static void
bind_io_gcb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	card_t *c = gcb->context;

	new_cb->context = c;
	c->io_gcb = new_cb;
	udi_cb_alloc(bind_tick_gcb, gcb, O_CB_GCB, UDI_NULL_CHANNEL);
}

static void
bind_mem_got(udi_cb_t *gcb, void *mem)
{
	card_t *c = gcb->context;

	c->mem = mem;
	udi_cb_alloc(bind_io_gcb, gcb, O_CB_GCB, UDI_NULL_CHANNEL);
}

#define PIO_LE		(UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER)

static void
bind_mod_got(udi_cb_t *gcb, udi_pio_handle_t h)
{
	card_t *c = gcb->context;

	c->mod = h;
	udi_mem_alloc(bind_mem_got, gcb, C_SIZE, UDI_MEM_MOVABLE);
}

static void
bind_ctl_got(udi_cb_t *gcb, udi_pio_handle_t h)
{
	card_t *c = gcb->context;

	c->ctl = h;
	udi_pio_map(bind_mod_got, gcb, UDI_PCI_BAR_3, 0, MOD_LEN, mod_list,
		    NELEM(mod_list), PIO_LE, 0, 0);
}

static void
bind_bridge_got(udi_cb_t *gcb, udi_pio_handle_t h)
{
	card_t *c = gcb->context;

	c->bridge = h;
	udi_pio_map(bind_ctl_got, gcb, UDI_PCI_BAR_2, 0, CTL_LEN, ctl_list,
		    NELEM(ctl_list), PIO_LE, 0, 0);
}

static void
o_bus_bind_ack(udi_bus_bind_cb_t *cb, udi_dma_constraints_t constraints,
	       udi_ubit8_t endianness, udi_status_t st)
{
	card_t *c = UDI_GCB(cb)->context;

	(void)endianness;
	udi_dma_constraints_free(constraints);
	if (st != UDI_OK) {
		udi_cb_free(UDI_GCB(cb));
		bind_end(c, st);
		return;
	}
	c->bind_cb = cb;
	c->bridge = c->ctl = c->mod = c->isr = UDI_NULL_PIO_HANDLE;
	udi_pio_map(bind_bridge_got, UDI_GCB(cb), UDI_PCI_BAR_0, 0, BRIDGE_LEN,
		    bridge_list, NELEM(bridge_list), PIO_LE, 0, 0);
}

/* Port by port, on the bus bind cb: state, trans memory, cbs, probe. */
static void
bind_probe_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st,
		udi_ubit16_t result)
{
	port_t *p = gcb->context;
	card_t *c = p->card;

	(void)buf; (void)result;
	p->busy = FALSE;
	if (st != UDI_OK || mget(p->mem, M_MR1) != p->mr1 ||
	    mget(p->mem, M_MR2) != p->mr2) {
		udi_debug_printf("udi_ipoctal: port %d.%d does not answer\n",
				 SLOT_OF(p), CH_OF(p));
		bind_end(c, UDI_STAT_CANNOT_BIND);
		return;
	}
	bind_port_next(c);
}

static void
bind_port_gcb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	card_t *c = gcb->context;
	port_t *p = c->port[c->at];

	new_cb->context = p;
	if (p->io_gcb == NULL)
		p->io_gcb = new_cb;
	else if (p->brk_gcb == NULL)
		p->brk_gcb = new_cb;
	else
		p->abort_gcb = new_cb;
	if (p->abort_gcb == NULL) {
		udi_cb_alloc(bind_port_gcb, gcb, O_CB_GCB, UDI_NULL_CHANNEL);
		return;
	}
	mset(p->mem, M_BASE, (udi_ubit32_t)(SLOT_OF(p) * SLOT_SIZE +
					    CH_OF(p) * CH_SIZE));
	mset(p->mem, M_BLK, (udi_ubit32_t)(SLOT_OF(p) * SLOT_SIZE +
					   CH_OF(p) / 2 * BLK_SIZE));
	mset(p->mem, M_MR1, p->mr1);
	mset(p->mem, M_MR2, p->mr2);
	p->busy = TRUE;
	udi_pio_trans(bind_probe_done, p->io_gcb, c->mod, L_PROBE, NULL,
		      p->mem);
}

static void
bind_port_mem(udi_cb_t *gcb, void *mem)
{
	card_t *c = gcb->context;

	c->port[c->at]->mem = mem;
	udi_cb_alloc(bind_port_gcb, gcb, O_CB_GCB, UDI_NULL_CHANNEL);
}

/* mem: zeroed state for port c->at */
static void
bind_port(udi_cb_t *gcb, void *mem)
{
	card_t *c = gcb->context;
	port_t *p = mem;

	p->card = c;
	p->index = c->at;
	p->cts = TRUE;
	line_default(p);
	c->port[c->at] = p;
	udi_mem_alloc(bind_port_mem, gcb, M_SIZE, UDI_MEM_MOVABLE);
}

static void
bind_intr_chan(udi_cb_t *gcb, udi_channel_t ch)
{
	card_t *c = gcb->context;

	c->intr_chan = ch;
	udi_cb_alloc(bind_intr_attach, gcb, O_CB_INTR,
		     UDI_GCB(c->bind_cb)->channel);
}

static void
bind_isr_got(udi_cb_t *gcb, udi_pio_handle_t h)
{
	card_t *c = gcb->context;

	c->isr = h;
	udi_channel_spawn(bind_intr_chan, c->active_cb, c->active_cb->channel,
			  0, O_OPS_IRQ, c);
}

static void
bind_isr_mem(udi_cb_t *gcb, void *mem)
{
	card_t *c = gcb->context;
	udi_ubit8_t *to = mem;
	int slot;

	c->isr_list = mem;
	udi_memcpy(to, isr_head, sizeof isr_head);
	to += sizeof isr_head;
	for (slot = 0; slot < N_SLOT; slot++)
		if (c->slots & 1 << slot) {
			udi_memcpy(to, isr_slot[slot], sizeof isr_slot[slot]);
			to += sizeof isr_slot[slot];
		}
	udi_memcpy(to, isr_tail, sizeof isr_tail);
	to += sizeof isr_tail;
	udi_pio_map(bind_isr_got, gcb, UDI_PCI_BAR_3, 0, MOD_LEN,
		    (udi_pio_trans_t *)mem,
		    (udi_ubit16_t)((udi_size_t)(to - (udi_ubit8_t *)mem) /
				   sizeof (udi_pio_trans_t)), PIO_LE, 0, 0);
}

static void
bind_port_next(card_t *c)
{
	udi_cb_t *gcb = UDI_GCB(c->bind_cb);

	do
		c->at++;
	while (c->at < N_PORT && !(c->slots & 1 << c->at / N_CH));
	if (c->at < N_PORT) {
		udi_mem_alloc(bind_port, gcb, sizeof (port_t), 0);
		return;
	}
	if (c->slots == 0) {
		/* Not an error: the carrier works. It has no children and
		 * needs no interrupt. */
		udi_debug_printf("udi_ipoctal: no IP-Octal 232 on the carrier\n");
		ctl_set(c, bind_enabled);
		return;
	}
	udi_mem_alloc(bind_isr_mem, gcb, sizeof isr_head + sizeof isr_slot +
		      sizeof isr_tail, 0);
}

static void
bind_intr_attach(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	card_t *c = gcb->context;
	udi_intr_attach_cb_t *a = UDI_MCB(new_cb, udi_intr_attach_cb_t);

	new_cb->context = c;
	a->interrupt_idx = 0;
	a->min_event_pend = 2;
	a->preprocessing_handle = c->isr;
	udi_intr_attach_req(a);
}

static void
bind_enabled(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st,
	     udi_ubit16_t result)
{
	card_t *c = gcb->context;

	check_done(gcb, buf, st, result);
	if (c->gone) {
		bind_end(c, UDI_STAT_CANNOT_BIND);
		return;
	}
	c->bound = TRUE;
	tick_start(c);
	bind_end(c, UDI_OK);
}

/* the slots' interrupts as they have to be */
static void
ctl_set(card_t *c, udi_pio_trans_call_t *done)
{
	int i;

	for (i = 0; i < N_SLOT; i++)
		mset(c->mem, C_CTRL + 4 * (unsigned)i, slot_ctrl(c, i));
	c->busy = TRUE;
	udi_pio_trans(done, c->io_gcb, c->ctl, L_CTL_SET, NULL, c->mem);
}

static void
bind_event_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	card_t *c = gcb->context;

	new_cb->context = c;
	udi_intr_event_rdy(UDI_MCB(new_cb, udi_intr_event_cb_t));
	if (++c->n_event < N_EVENT)
		udi_cb_alloc(bind_event_cb, gcb, O_CB_INTR_EVENT, c->intr_chan);
	else
		ctl_set(c, bind_enabled);
}

static void
o_intr_attach_ack(udi_intr_attach_cb_t *cb, udi_status_t st)
{
	card_t *c = UDI_GCB(cb)->context;

	udi_cb_free(UDI_GCB(cb));
	if (st != UDI_OK) {
		/* the timer has to do. The channel and the list stay ours. */
		udi_debug_printf("udi_ipoctal: no interrupt (status %x), "
				 "polling\n", (unsigned)st);
		udi_channel_close(c->intr_chan);
		c->intr_chan = UDI_NULL_CHANNEL;
		ctl_set(c, bind_enabled);
		return;
	}
	c->intr_attached = TRUE;
	c->isr = UDI_NULL_PIO_HANDLE;	/* the bridge unmaps it at detach */
	udi_cb_alloc(bind_event_cb, c->active_cb, O_CB_INTR_EVENT, c->intr_chan);
}

/* ---- teardown ------------------------------------------------------------- */

static void
o_bus_unbind_ack(udi_bus_bind_cb_t *cb)
{
	card_t *c = UDI_GCB(cb)->context;
	udi_mgmt_cb_t *m = c->unbind_mgmt;
	int i;

	udi_cb_free(UDI_GCB(cb));
	/* not before: callers up the stack may still look at a port */
	for (i = 0; i < N_PORT; i++)
		if (c->port[i] != NULL)
			udi_mem_free(c->port[i]);
	c->unbind_mgmt = NULL;
	udi_devmgmt_ack(m, 0, UDI_OK);
}

static void
o_intr_detach_ack(udi_intr_detach_cb_t *cb)
{
	card_t *c = UDI_GCB(cb)->context;

	udi_cb_free(UDI_GCB(cb));
	c->intr_attached = FALSE;
	udi_channel_close(c->intr_chan);
	c->intr_chan = UDI_NULL_CHANNEL;
	c->teardown = T_FREE;
	teardown_try(c);
}

static void
detach_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	new_cb->context = gcb->context;
	UDI_MCB(new_cb, udi_intr_detach_cb_t)->interrupt_idx = 0;
	udi_intr_detach_req(UDI_MCB(new_cb, udi_intr_detach_cb_t));
}

static void
quiet_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	card_t *c = gcb->context;

	(void)buf; (void)st; (void)result;
	c->busy = FALSE;
	c->teardown = c->intr_attached ? T_DETACH : T_FREE;
	if (c->teardown == T_DETACH)	/* the tick cb is idle by now */
		udi_cb_alloc(detach_got, c->tick_gcb, O_CB_DETACH,
			     UDI_GCB(c->bind_cb)->channel);
	else
		teardown_try(c);
}

static void
free_gcb(udi_cb_t **gcb)
{
	if (*gcb != NULL)
		udi_cb_free(*gcb);
	*gcb = NULL;
}

static void
unmap(udi_pio_handle_t *h)
{
	if (*h != UDI_NULL_PIO_HANDLE)
		udi_pio_unmap(*h);
	*h = UDI_NULL_PIO_HANDLE;
}

/*
 * UDI_DMGMT_UNBIND, also after a failed bind. Once the children have gone and
 * nothing is in flight: the carrier's interrupts off, detach (the bridge
 * frees the event cbs), free everything, unbind from the bridge.
 */
static void
teardown_try(card_t *c)
{
	int i;

	if (c->unbind_mgmt == NULL || c->bind_cb == NULL || c->busy ||
	    c->teardown == T_QUIET || c->teardown == T_DETACH)
		return;
	for (i = 0; i < N_PORT; i++) {
		port_t *p = c->port[i];

		if (p != NULL && (p->child != C_NONE || p->busy ||
				  p->pending != 0))
			return;
	}
	if (c->teardown == T_NONE) {
		tick_stop(c);
		c->teardown = T_QUIET;
		if (c->ctl != UDI_NULL_PIO_HANDLE && c->io_gcb != NULL &&
		    !c->gone)
			ctl_set(c, quiet_done);
		else if (c->intr_attached)
			quiet_done(c->io_gcb, NULL, UDI_OK, 0);
		else
			c->teardown = T_FREE;
		if (c->teardown != T_FREE || c->bind_cb == NULL)
			return;
	}
	free_gcb(&c->io_gcb);
	free_gcb(&c->tick_gcb);
	for (i = 0; i < N_PORT; i++) {
		port_t *p = c->port[i];

		if (p == NULL)
			continue;
		abort_stop(p);
		free_gcb(&p->io_gcb);
		free_gcb(&p->brk_gcb);
		free_gcb(&p->abort_gcb);
		if (p->mem != NULL)
			udi_mem_free(p->mem);
		p->mem = NULL;
	}
	unmap(&c->bridge);
	unmap(&c->ctl);
	unmap(&c->mod);
	unmap(&c->isr);
	if (c->isr_list != NULL)
		udi_mem_free(c->isr_list);
	c->isr_list = NULL;
	if (c->mem != NULL)
		udi_mem_free(c->mem);
	c->mem = NULL;
	c->bound = FALSE;
	{
		udi_bus_bind_cb_t *cb = c->bind_cb;

		c->bind_cb = NULL;
		udi_bus_unbind_req(cb);
	}
}

/* ---- management ----------------------------------------------------------- */

static void
o_usage_ind(udi_usage_cb_t *cb, udi_ubit8_t level)
{
	(void)level;
	udi_usage_res(cb);
}

static void
attrstr(udi_instance_attr_list_t *a, const char *name, const char *s)
{
	udi_strcpy(a->attr_name, name);
	udi_strcpy((char *)a->attr_value, s);
	a->attr_length = (udi_ubit8_t)(udi_strlen(s) + 1);
	a->attr_type = UDI_ATTR_STRING;
}

static void
o_enumerate_req(udi_enumerate_cb_t *cb, udi_ubit8_t level)
{
	card_t *c = UDI_GCB(cb)->context;
	udi_instance_attr_list_t *a = cb->attr_list;
	char locator[4] = "0.0";

	switch (level) {
	case UDI_ENUMERATE_START:
	case UDI_ENUMERATE_START_RESCAN:
		c->enum_pos = 0;
		/* FALLTHROUGH */
	case UDI_ENUMERATE_NEXT:
		while (c->bound && c->enum_pos < N_PORT) {
			port_t *p = c->port[c->enum_pos++];

			if (p == NULL)
				continue;
			locator[0] = (char)('0' + SLOT_OF(p));
			locator[2] = (char)('0' + CH_OF(p));
			attrstr(a++, "identifier", "ipoctal232");
			attrstr(a++, "address_locator", locator);
			cb->attr_valid_length = (udi_ubit8_t)(a - cb->attr_list);
			cb->child_ID = (udi_ubit32_t)p->index;
			udi_enumerate_ack(cb, UDI_ENUMERATE_OK, O_OPS_SER);
			return;
		}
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

/* The carrier is set up again: every port from our copy, then go on. */
static void
resume_ctl_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st,
		udi_ubit16_t result)
{
	card_t *c = gcb->context;
	udi_mgmt_cb_t *m = c->resume_mgmt;
	int i;

	check_done(gcb, buf, st, result);
	c->suspended = FALSE;
	c->resume_mgmt = NULL;
	tick_start(c);
	udi_devmgmt_ack(m, 0, UDI_OK);
	for (i = 0; i < N_PORT; i++) {
		port_t *p = c->port[i];

		if (p == NULL)
			continue;
		p->pend_lost = p->child == C_BOUND;
		p->t0 = c->ticks;	/* a drain's limit starts again */
		if (!c->gone) {
			p->pending |= P_LINE;
			p->svc_due = TRUE;
			p->tx_wait = FALSE;
		}
		eng_kick(p);
		ctrl_next(p);
		rx_flush(p);
		eng_kick(p);
	}
}

static void
resume_bridge_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st,
		   udi_ubit16_t result)
{
	(void)buf; (void)st; (void)result;
	ctl_set(gcb->context, resume_ctl_done);	/* finds a dead carrier */
}

static void
o_devmgmt_req(udi_mgmt_cb_t *cb, udi_ubit8_t op, udi_ubit8_t parent_id)
{
	card_t *c = UDI_GCB(cb)->context;
	int i;

	(void)parent_id;
	switch (op) {
	case UDI_DMGMT_SUSPEND:
		/* Hold everything. A break's time runs on, and it ends at
		 * RESUME. */
		if (!c->bound || c->suspended)
			break;
		c->suspended = TRUE;
		c->suspend_mgmt = cb;
		tick_stop(c);
		suspend_try(c);
		return;
	case UDI_DMGMT_RESUME:
		if (!c->suspended)
			break;
		c->resume_mgmt = cb;
		c->busy = TRUE;
		udi_pio_trans(resume_bridge_done, c->io_gcb, c->bridge, 0,
			      NULL, c->mem);
		return;
	case UDI_DMGMT_UNBIND:
		if (c->unbind_mgmt != NULL || c->bind_cb == NULL)
			break;
		c->suspended = FALSE;
		for (i = 0; i < N_PORT; i++)
			if (c->port[i] != NULL) {
				child_closed(c->port[i]); /* normally unbound */
				/* what a SUSPEND held back */
				eng_kick(c->port[i]);
			}
		c->unbind_mgmt = cb;
		teardown_try(c);
		return;
	default:		/* PREPARE_TO_SUSPEND, SHUTDOWN, ... */
		break;
	}
	udi_devmgmt_ack(cb, 0, UDI_OK);
}

static void
o_final_cleanup_req(udi_mgmt_cb_t *cb)
{
	udi_final_cleanup_ack(cb);
}

/* ---- init tables ---------------------------------------------------------- */

static udi_mgmt_ops_t o_mgmt_ops = {
	o_usage_ind,
	o_enumerate_req,
	o_devmgmt_req,
	o_final_cleanup_req
};

static udi_bus_device_ops_t o_bus_ops = {
	o_bus_channel_event_ind,
	o_bus_bind_ack,
	o_bus_unbind_ack,
	o_intr_attach_ack,
	o_intr_detach_ack
};

static udi_intr_handler_ops_t o_intr_ops = {
	o_intr_channel_event_ind,
	o_intr_event_ind
};

static udi_x_serial_provider_ops_t o_ser_ops = {
	o_ser_channel_event_ind,
	o_ser_bind_req,
	o_ser_unbind_req,
	o_ser_ctrl_req,
	o_ser_tx_req,
	o_ser_rx_res,
	o_ser_info_req
};

static udi_ubit8_t o_flags[8] = { 0 };

static udi_primary_init_t o_primary_init = {
	&o_mgmt_ops,
	o_flags,
	0,
	2,			/* enumeration attributes */
	sizeof (card_t),
	0,
	0
};

static udi_ops_init_t o_ops_init_list[] = {
	{ O_OPS_BUS, O_META_BUS, UDI_BUS_DEVICE_OPS_NUM, 0,
	  (udi_ops_vector_t *)&o_bus_ops, o_flags },
	{ O_OPS_SER, O_META_SER, UDI_X_SERIAL_PROVIDER_OPS_NUM,
	  sizeof (o_chan_t), (udi_ops_vector_t *)&o_ser_ops, o_flags },
	{ O_OPS_IRQ, O_META_BUS, UDI_BUS_INTR_HANDLER_OPS_NUM, 0,
	  (udi_ops_vector_t *)&o_intr_ops, o_flags },
	{ 0 }
};

static udi_cb_init_t o_cb_init_list[] = {
	{ O_CB_GCB, 0, 0, 0, 0, NULL },
	{ O_CB_RX, O_META_SER, UDI_X_SERIAL_DATA_CB_NUM, 0, 0, NULL },
	{ O_CB_INTR, O_META_BUS, UDI_BUS_INTR_ATTACH_CB_NUM, 0, 0, NULL },
	{ O_CB_INTR_EVENT, O_META_BUS, UDI_BUS_INTR_EVENT_CB_NUM, 0, 0, NULL },
	{ O_CB_DETACH, O_META_BUS, UDI_BUS_INTR_DETACH_CB_NUM, 0, 0, NULL },
	{ 0 }
};

udi_init_t udi_init_info = {
	&o_primary_init,
	NULL,
	o_ops_init_list,
	o_cb_init_list,
	NULL,
	NULL
};
