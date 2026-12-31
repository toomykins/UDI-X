/*
 * drivers/udi_uart16550/uart.c -- UDI driver for PC serial ports: the
 * 8250, 16450, 16550, 16550A and 16750 UARTs, as a udi_x_serial provider
 * (meta/serial/udi_x_serial.h).
 *
 * Parent: the bus bridge (udi_bridge): register set UDI_PCI_BAR_0 is the
 *         UART's 8 registers (an ISA port such as 0x3F8, or a PCI I/O
 *         BAR); interrupt 0 is its interrupt line.  A COM port has no
 *         PCI function: the OS presents it with the fake identity in
 *         udiprops.txt (as the reference bridges do for the PC CMOS).
 *         Or a platform bus (meta/platform/udi_x_platform.h, 0.9 draft):
 *         a device-tree or ACPI node (ns16550a, snps,dw-apb-uart, ...)
 *         whose register set 0 is its first `reg' entry, usually MMIO.
 *         Its attributes give the register stride (plat_reg_shift), the
 *         access width (plat_reg_io_width), the endianness and the input
 *         clock (plat_clock_frequency); the trans lists are copied and
 *         rewritten for them at bind (plat_rewrite), the divisors are
 *         computed from the clock.
 *         Or a PCI card with several 16550s one after the other in I/O BAR 0
 *         and one interrupt for all (multi_cards[], pci-multi.txt).
 * Child:  one per port, through udi_x_serial.
 *
 * Written from the National Semiconductor PC16550D, INS8250A/NS16450
 * and TI TL16C550C / TL16C750 datasheets: the register map and DLAB,
 * IER/IIR/FCR/LCR/MCR/LSR/MSR bits, the interrupt priorities and how each
 * source is cleared, FIFO enable and trigger levels (the 16750's 64-byte
 * mode, FCR bit 5, written only while LCR bit 7 is set), the loopback
 * mode (MCR bit 4: MSR mirrors DTR/RTS/OUT1/OUT2), and the PC wiring
 * (OUT2 gates the interrupt line).  The type is told from: loopback MSR
 * mirror (is there a UART at all), FCR 0xE7 then IIR bits 7:6 (11 FIFO,
 * 10 broken FIFO) and bit 5 (64-byte FIFO), else the scratch register
 * (16450 has one, 8250 not).  No code was taken from any other driver.
 *
 * Interrupts: the preprocessing list reads IIR; if the UART has
 * something pending it writes IER = 0, which drops the line, and the
 * region services the chip with one trans (drain the receiver with each
 * character's LSR, read MSR, refill the transmitter if THRE, restore
 * IER).  ETBEI is set only while there is data the flow control lets
 * out, since enabling it with THR empty raises an interrupt at once.  A
 * 20 ms timer runs the same service as a safety net (lost interrupts,
 * DRAIN waiting for TEMT, environments that poll).  On a card with several
 * ports one preprocessing list looks at each IIR, masks every port that
 * has something pending and reports them as a bit mask, so that one pass
 * drops the shared line.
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
 */

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_PCI_VERSION		0x101
#ifndef UDI_X_SERIAL_VERSION
#define UDI_X_SERIAL_VERSION	0x091
#endif
#include <udi.h>
#include <udi_physio.h>
#include <udi_pci.h>
#include <udi_x_serial.h>

#define U_META_BUS	1	/* udi_bridge: parent */
#define U_META_SER	2	/* udi_x_serial: child (we provide) */

#define U_OPS_BUS	1
#define U_OPS_SER	2
#define U_OPS_IRQ	3

#define U_CB_BIND	1	/* named by parent_bind_ops */
#define U_CB_RX		2
#define U_CB_INTR	3
#define U_CB_INTR_EVENT	4
#define U_CB_DETACH	5
#define U_CB_GCB	6

#define U_REGSET	UDI_PCI_BAR_0
#define U_MAXPORTS	4	/* on one card */
#define U_PORT_REGS	8	/* register spacing of a card's ports */
#define U_CLOCK_DIV16	115200UL	/* 1.8432 MHz / 16: the PC default */
#define U_N_RX		4	/* rx cbs we own */
#define U_N_EVENT	4	/* interrupt event cbs: a port raises no second
				 * event before its service, so U_MAXPORTS */
#define U_TXQ		32	/* tx_reqs queued */
#define U_ABORTQ	16	/* op_aborts waiting for the 1 ms timer */
#define U_CTRLQ		8	/* ctrl_reqs queued */
#define U_RING		1024	/* receive buffer */
#define U_HIGH		(U_RING * 3 / 4)
#define U_LOW		(U_RING / 4)
#define U_RXMAX		80	/* characters drained per service */
#define U_TICK_MS	20
#define U_MEMSIZE	256

/* registers */
#define REG_RBR		0	/* THR on write; DLL with DLAB */
#define REG_IER		1	/* DLM with DLAB */
#define REG_IIR		2	/* FCR on write */
#define REG_LCR		3
#define REG_MCR		4
#define REG_LSR		5
#define REG_MSR		6
#define REG_SCR		7
#define REG_USR		31	/* DesignWare APB UART only: status */

#define IER_RDA		0x01
#define IER_THRE	0x02
#define IER_RLS		0x04
#define IER_MSI		0x08
#define IER_BASE	(IER_RDA | IER_RLS | IER_MSI)

#define IIR_NOINT	0x01
#define IIR_BUSY	0x07	/* DesignWare busy detect (IIR 3:0) */
#define FCR_ENABLE	0x01
#define FCR_CLR_RX	0x02
#define FCR_CLR_TX	0x04
#define FCR_64		0x20	/* 16750, written with DLAB set */
#define FCR_TRIG8	0x80	/* 16-byte: 8; 64-byte: 32 */
#define LCR_DLAB	0x80
#define LCR_BREAK	0x40
#define MCR_DTR		0x01
#define MCR_RTS		0x02
#define MCR_OUT2	0x08
#define MCR_LOOP	0x10
#define LSR_DR		0x01
#define LSR_OE		0x02
#define LSR_PE		0x04
#define LSR_FE		0x08
#define LSR_BI		0x10
#define LSR_THRE	0x20
#define LSR_TEMT	0x40
#define MSR_DELTAS	0x0F
#define MSR_CTS		0x10

#define XON		0x11
#define XOFF		0x13
#define MSR_DCTS	0x01
#define MSR_DDSR	0x02
#define MSR_TERI	0x04
#define MSR_DDCD	0x08

/* trans memory */
#define M_IER		0
#define M_LCR		1
#define M_DLL		2
#define M_DLM		3
#define M_FCR		4
#define M_MCR		5
#define M_TXN		6
#define M_TXDONE	7
#define M_RXN		8
#define M_LSR		9
#define M_MSR		10
#define M_P_MSR1	11	/* probe results */
#define M_P_MSR2	12
#define M_P_SCR1	13
#define M_P_SCR2	14
#define M_P_IIR		15
#define M_TX		16	/* 64 bytes */
#define M_RX		80	/* U_RXMAX pairs (LSR, char) */

/* ---- PIO -------------------------------------------------------------- */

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
#define MINUS(n)	((udi_ubit16_t)(0x10000L - (n)))
#define MOV(rd, rs)	{ UDI_PIO_STORE + UDI_PIO_DIRECT + (rd), B4, (rs) }
#define IMM(r, v)	{ UDI_PIO_LOAD_IMM + (r), B2, (v) }
#define LABEL(n)	{ UDI_PIO_LABEL, 0, (n) }
#define BR(n)		{ UDI_PIO_BRANCH, 0, (n) }
#define SKIPZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_Z }
#define SKIPNZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_NZ }
#define ENDI(v)		{ UDI_PIO_END_IMM, B2, (v) }
#define IN(r, reg)	{ UDI_PIO_IN + UDI_PIO_DIRECT + (r), B1, (reg) }
#define OUT(r, reg)	{ UDI_PIO_OUT + UDI_PIO_DIRECT + (r), B1, (reg) }
/* r = mem[off] / mem[off] = r, through R6 */
#define LDM(r, off)	IMM(R6, (off)), { UDI_PIO_LOAD + UDI_PIO_MEM + R6, B1, (r) }
#define STM(r, off)	IMM(R6, (off)), { UDI_PIO_STORE + UDI_PIO_MEM + R6, B1, (r) }
/* chip register = mem[off] */
#define WRM(reg, off)	LDM(R3, off), OUT(R3, reg)
/* chip register = v */
#define WRI(reg, v)	IMM(R3, (v)), OUT(R3, reg)

/*
 * Entry labels:
 *   0  read-only Tegra handoff check before any register writes
 *   1  service: drain RX (pairs at M_RX, count M_RXN, last LSR M_LSR),
 *      MSR to M_MSR, if THRE write M_TXN bytes from M_TX (M_TXDONE says
 *      how many), IER = M_IER
 *   2  line: LCR|DLAB, DLL, DLM, FCR (with DLAB, for the 16750), LCR,
 *      MCR, IER from mem
 *   3  MCR = M_MCR
 *   4  LCR = M_LCR
 *   5  probe (see uart_type())
 *   6  FCR = M_FCR
 *   7  quiet: IER = 0, MCR = M_MCR
 */
static udi_pio_trans_t uart_list[] = {
	IN(R1, REG_LCR), STM(R1, M_LCR),
	IN(R1, REG_LSR), STM(R1, M_LSR),
	ENDI(0),

	LABEL(1),
	IMM(R4, 0),				/* characters */
	IMM(R5, U_RXMAX),
	IMM(R0, M_RX),				/* pair pointer */
	LABEL(10),
	IN(R1, REG_LSR),
	MOV(R2, R1), { UDI_PIO_AND_IMM + R2, B4, LSR_DR },
	SKIPNZ(R2), BR(11),
	{ UDI_PIO_STORE + UDI_PIO_MEM + R0, B1, R1 },
	{ UDI_PIO_ADD_IMM + R0, B4, 1 },
	IN(R3, REG_RBR),
	{ UDI_PIO_STORE + UDI_PIO_MEM + R0, B1, R3 },
	{ UDI_PIO_ADD_IMM + R0, B4, 1 },
	{ UDI_PIO_ADD_IMM + R4, B4, 1 },
	{ UDI_PIO_ADD_IMM + R5, B4, MINUS(1) },
	SKIPZ(R5), BR(10),
	LABEL(11),
	STM(R4, M_RXN),
	STM(R1, M_LSR),
	IN(R2, REG_MSR),
	STM(R2, M_MSR),
	IMM(R2, 0), STM(R2, M_TXDONE),
	MOV(R2, R1), { UDI_PIO_AND_IMM + R2, B4, LSR_THRE },
	SKIPNZ(R2), BR(13),			/* transmitter busy */
	LDM(R5, M_TXN),
	STM(R5, M_TXDONE),
	IMM(R0, M_TX),
	LABEL(12),
	SKIPNZ(R5), BR(13),
	{ UDI_PIO_LOAD + UDI_PIO_MEM + R0, B1, R3 },
	OUT(R3, REG_RBR),
	{ UDI_PIO_ADD_IMM + R0, B4, 1 },
	{ UDI_PIO_ADD_IMM + R5, B4, MINUS(1) },
	BR(12),
	LABEL(13),
	WRM(REG_IER, M_IER),
	ENDI(0),

	LABEL(2),
	LDM(R3, M_LCR), { UDI_PIO_OR_IMM + R3, B1, LCR_DLAB },
	OUT(R3, REG_LCR),
	WRM(REG_RBR, M_DLL),
	WRM(REG_IER, M_DLM),
	WRM(REG_IIR, M_FCR),
	WRM(REG_LCR, M_LCR),
	WRM(REG_MCR, M_MCR),
	WRM(REG_IER, M_IER),
	ENDI(0),

	LABEL(3),
	WRM(REG_MCR, M_MCR),
	ENDI(0),

	LABEL(4),
	WRM(REG_LCR, M_LCR),
	ENDI(0),

	LABEL(5),
	WRI(REG_IER, 0),
	WRI(REG_MCR, MCR_LOOP),
	IN(R1, REG_MSR), STM(R1, M_P_MSR1),
	WRI(REG_MCR, MCR_LOOP | 0x0F),
	IN(R1, REG_MSR), STM(R1, M_P_MSR2),
	WRI(REG_MCR, 0),
	IN(R1, REG_MSR),			/* clear the deltas */
	WRI(REG_SCR, 0x55), IN(R1, REG_SCR), STM(R1, M_P_SCR1),
	WRI(REG_SCR, 0xAA), IN(R1, REG_SCR), STM(R1, M_P_SCR2),
	WRI(REG_LCR, LCR_DLAB),
	WRI(REG_IIR, 0xE7),			/* FIFO on, clear, 64 */
	WRI(REG_LCR, 0x03),
	IN(R1, REG_IIR), STM(R1, M_P_IIR),
	WRI(REG_IIR, 0),			/* FIFO off again */
	IN(R1, REG_LSR), IN(R1, REG_RBR),	/* stale status */
	ENDI(0),

	LABEL(6),
	WRM(REG_IIR, M_FCR),
	ENDI(0),

	LABEL(7),
	WRI(REG_IER, 0),
	WRM(REG_MCR, M_MCR),
	ENDI(0)
};

#define L_SERVICE	1
#define L_LINE		2
#define L_MCR		3
#define L_LCR		4
#define L_PROBE		5
#define L_FCR		6
#define L_QUIET		7

/* rd->pending bits, run in this order (L_LINE writes MCR too) */
#define P_LINE		0x01
#define P_QUIET		0x02
#define P_MCR		0x04
#define P_FCR		0x08	/* an immediate FLUSH's FIFO clear */

/*
 * Interrupt preprocessing: anything pending -> mask (IER = 0) and hand
 * IIR to the region; nothing -> not ours.
 */
static udi_pio_trans_t isr_list[] = {
	IMM(R0, UDI_INTR_NO_EVENT), IMM(R1, 0),
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 },
	ENDI(0),
	LABEL(1), LABEL(2), LABEL(3),
	IN(R0, REG_IIR),
	MOV(R1, R0), { UDI_PIO_AND_IMM + R1, B4, 0x0F },
	{ UDI_PIO_ADD_IMM + R1, B4, MINUS(IIR_BUSY) },
	SKIPNZ(R1), BR(8),
	MOV(R1, R0), { UDI_PIO_AND_IMM + R1, B4, IIR_NOINT },
	SKIPZ(R1), BR(9),
	IMM(R2, 0), OUT(R2, REG_IER),
	{ UDI_PIO_END, B2, R0 },
	/*
	 * IIR 0x7, DesignWare "busy detect" (LCR written while busy; no
	 * 16550 ever shows it): reading USR clears it.  Claimed, no event.
	 */
	LABEL(8),
	IN(R2, REG_USR),
	IMM(R0, UDI_INTR_NO_EVENT), IMM(R1, 0),
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 },
	ENDI(0),
	LABEL(9),
	IMM(R0, UDI_INTR_UNCLAIMED), IMM(R1, 0),
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 },
	ENDI(0)
};

/*
 * The same for a card with several ports on its interrupt: the event's
 * result has bit n set for port n.  Label 10 + n ends port n's part.
 */
#define ISR_START \
	IMM(R0, UDI_INTR_NO_EVENT), IMM(R1, 0), \
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 }, \
	ENDI(0), \
	LABEL(1), LABEL(2), LABEL(3), \
	IMM(R0, 0), IMM(R2, 0)
#define ISR_PORT(n) \
	IN(R1, (n) * U_PORT_REGS + REG_IIR), \
	{ UDI_PIO_AND_IMM + R1, B4, IIR_NOINT }, \
	SKIPZ(R1), BR(10 + (n)), \
	OUT(R2, (n) * U_PORT_REGS + REG_IER), \
	{ UDI_PIO_OR_IMM + R0, B4, 1 << (n) }, \
	LABEL(10 + (n))
#define ISR_END \
	SKIPNZ(R0), BR(9), \
	{ UDI_PIO_END, B2, R0 }, \
	LABEL(9), \
	IMM(R0, UDI_INTR_UNCLAIMED), IMM(R1, 0), \
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 }, \
	ENDI(0)

static udi_pio_trans_t isr2_list[] = {
	ISR_START, ISR_PORT(0), ISR_PORT(1), ISR_END
};
static udi_pio_trans_t isr4_list[] = {
	ISR_START, ISR_PORT(0), ISR_PORT(1), ISR_PORT(2), ISR_PORT(3), ISR_END
};

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))

/* the platform copies: uart_list then isr_list, in one allocation */
#define U_LISTS_SIZE	((NELEM(uart_list) + NELEM(isr_list)) * sizeof (u_trans_t))

/* ---- state -------------------------------------------------------------- */

struct u_rdata;

/* udi_pio_trans_t is a const type; the platform copies are built in one
 * of the same layout */
typedef struct {
	udi_ubit8_t	pio_op;
	udi_ubit8_t	tran_size;
	udi_ubit16_t	operand;
} u_trans_t;
typedef char u_trans_fits[sizeof (u_trans_t) == sizeof (udi_pio_trans_t) ?
			  1 : -1];

/* A child's channel context.  child_ID is the port number. */
typedef struct {
	struct u_rdata	*rd;
	udi_ubit32_t	child_ID;
} u_chan_t;

/* PCI cards with several ports */
static const struct {
	udi_ubit16_t	vendor, device;
	udi_ubit8_t	n_port;
} multi_cards[] = {
	{ 0x1B36, 0x0003, 2 },		/* QEMU pci-serial-2x */
	{ 0x1B36, 0x0004, 4 }		/* QEMU pci-serial-4x */
};

enum { C_NONE, C_BOUND, C_UNBINDING };
enum { E_IDLE, E_PROBE, E_RUN };	/* what the trans on io_gcb is */
/* ctrl request in progress */
enum { K_NONE, K_WRITE, K_DRAIN, K_BREAK_DRAIN, K_BREAK_ON, K_BREAK_WAIT,
       K_BREAK_OFF, K_DONE };

/*
 * One port.  The region data is port 0 and also stands for the whole card:
 * only there are the bus, interrupt, tick, platform and management fields
 * used (clk16 is copied).  The other ports are allocated at bind.
 */
typedef struct u_rdata {
	udi_init_context_t init_context;

	/* the card */
	struct u_rdata	*card;		/* port 0, from every port */
	struct u_rdata	*port[U_MAXPORTS];
	int		n_port;
	int		at;		/* the port that bind is working on */
	udi_ubit16_t	vendor;
	udi_ubit32_t	n_intr;		/* interrupts claimed */

	/* this port */
	int		index;
	udi_boolean_t	present;	/* a UART answered */

	/* parent */
	udi_cb_t	*active_cb;
	udi_bus_bind_cb_t *bind_cb;
	udi_pio_handle_t isr;
	udi_cb_t	*tick_gcb;
	udi_pio_handle_t pio;
	udi_ubit8_t	*mem;
	udi_cb_t	*io_gcb, *brk_gcb;
	udi_cb_t	*abort_gcb;	/* deferred op_abort timer */
	udi_cb_t	*abort_orig[U_ABORTQ]; /* cbs udi_channel_op_abort
					 * named, waiting for the timer */
	int		n_abort;
	udi_boolean_t	abort_timing;
	udi_channel_t	intr_chan;
	udi_boolean_t	intr_attached;
	int		init_i;
	udi_boolean_t	bound;

	/* platform bus (udi_x_platform.h): register layout and clock */
	udi_boolean_t	platform, tegra, clock_known;
	udi_ubit32_t	clk16;		/* input clock / 16: baud at divisor 1 */
	udi_ubit8_t	reg_shift;	/* register N at offset N << shift */
	udi_ubit8_t	io_width;	/* bytes per register access */
	udi_ubit32_t	reg_size;	/* register set 0's size (platform) */
	udi_boolean_t	big_endian;
	u_trans_t	*lists;		/* rewritten uart_list + isr_list */
	udi_ubit8_t	attr[64];	/* udi_instance_attr_get buffer */

	/* hardware */
	int		type;		/* UDI_X_SERIAL_TYPE_* */
	unsigned	fifo;		/* transmit FIFO bytes */
	udi_ubit8_t	fcr;		/* FCR value without clear bits */
	udi_ubit8_t	lcr, mcr, ier;
	udi_ubit16_t	divisor;
	udi_ubit8_t	flush_fcr;
	udi_ubit8_t	line_fcr;	/* FCR for a pending P_LINE */
	udi_ubit8_t	flow;		/* UDI_X_SERIAL_FLOW_* bits */
	udi_ubit8_t	xon_c, xoff_c;	/* flow characters */
	unsigned	r_high, r_low;	/* ring levels for XOFF/XON, RTS */
	udi_ubit8_t	msr;		/* last MSR (inputs in 7:4) */
	udi_ubit8_t	msr_delta;	/* inputs changed since last rx_ind */
	udi_ubit8_t	lsr;		/* last LSR */

	/* the io engine */
	int		eng;
	int		pending;	/* P_* writes to run before service */
	udi_boolean_t	svc_due;
	udi_boolean_t	tick_on;

	/* transmit */
	udi_x_serial_data_cb_t *txq[U_TXQ];
	int		tx_head, tx_len;
	unsigned	tx_off;		/* bytes of txq[tx_head] sent */
	udi_ubit8_t	tx_prio;	/* XON/XOFF to send, 0 if none */
	udi_boolean_t	peer_xoff;	/* the far end said XOFF */
	unsigned	b_prio, b_q;	/* the batch in mem */
	udi_boolean_t	breaking;

	/* receive */
	udi_ubit8_t	ring[U_RING];
	udi_ubit8_t	ringf[U_RING];
	unsigned	r_head, r_len;
	udi_boolean_t	pend_oe, pend_sw, pend_modem, pend_lost;
	udi_boolean_t	throttled;	/* RTS dropped / XOFF sent */
	udi_x_serial_data_cb_t *rx_free[U_N_RX];
	int		n_rx, n_rx_free;

	/* control */
	udi_x_serial_ctrl_cb_t *ctrlq[U_CTRLQ];
	int		c_head, c_len;
	udi_x_serial_ctrl_cb_t *cur;
	int		k;		/* K_* */
	udi_boolean_t	brk_timing;	/* brk_gcb runs (break or drain) */
	udi_status_t	cur_st;		/* BREAK: ABORTED if cut short */

	/* stats */
	udi_ubit32_t	st_rx, st_tx, st_oe, st_sw, st_pe, st_fe, st_brk;
	udi_ubit32_t	st_cts, st_dsr, st_rng, st_dcd;

	/* power */
	udi_boolean_t	suspended;
	udi_boolean_t	tick_held;	/* tick stopped by SUSPEND */
	udi_boolean_t	drain_held;	/* a DRAIN's bound, restarted at
					   RESUME */
	udi_mgmt_cb_t	*suspend_mgmt;	/* acked once the engine is idle */

	/* child */
	int		child;
	udi_channel_t	child_chan;
	udi_x_serial_bind_cb_t *child_bind;
	udi_x_serial_bind_cb_t *child_unbind;

	/* management */
	udi_mgmt_cb_t	*unbind_mgmt;
	int		enum_pos;
	int		n_event;
	udi_boolean_t	detaching;
} u_rdata_t;

static void eng_kick(u_rdata_t *rd);
static void trans_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st,
		       udi_ubit16_t result);
static void ctrl_next(u_rdata_t *rd);
static void child_unbind_try(u_rdata_t *rd);
static void teardown_try(u_rdata_t *rd);

/* the port a child's channel belongs to */
static u_rdata_t *
port_of(u_chan_t *ch)
{
	return ch->rd->port[ch->child_ID];
}

static const char *
type_name(int t)
{
	switch (t) {
	case UDI_X_SERIAL_TYPE_8250:	return "8250";
	case UDI_X_SERIAL_TYPE_16450:	return "16450";
	case UDI_X_SERIAL_TYPE_16550:	return "16550 (FIFO unusable)";
	case UDI_X_SERIAL_TYPE_16550A:	return "16550A";
	case UDI_X_SERIAL_TYPE_16750:	return "16750";
	default:			return "?";
	}
}

/* the divisor for 9600 baud, the line a bind starts with */
static udi_ubit16_t
div9600(u_rdata_t *rd)
{
	udi_ubit32_t d = (rd->clk16 + 4800) / 9600;

	return (udi_ubit16_t)(d == 0 ? 1 : d > 0xFFFF ? 0xFFFF : d);
}

/* ---- the io engine ----------------------------------------------------------- */

static void svc_trans_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st,
			   udi_ubit16_t result);

static void
run(u_rdata_t *rd, udi_index_t label)
{
	rd->eng = E_RUN;
	udi_pio_trans(label == L_SERVICE ? svc_trans_done : trans_done,
		      rd->io_gcb, rd->pio, label, NULL, rd->mem);
}

/* may the transmitter send queued client data now? */
static udi_boolean_t
tx_allowed(u_rdata_t *rd)
{
	if (rd->breaking || rd->k == K_BREAK_ON || rd->k == K_BREAK_WAIT ||
	    rd->k == K_BREAK_OFF)
		return FALSE;
	if ((rd->flow & UDI_X_SERIAL_FLOW_XON_OUT) && rd->peer_xoff)
		return FALSE;
	if ((rd->flow & UDI_X_SERIAL_FLOW_RTS_CTS) && !(rd->msr & MSR_CTS))
		return FALSE;
	return TRUE;
}

/* put the next transmit batch and IER in mem */
static void
build_batch(u_rdata_t *rd)
{
	udi_ubit8_t *m = rd->mem;
	unsigned n = 0, room = rd->fifo, off;
	int i, q;

	rd->b_prio = rd->b_q = 0;
	if (rd->child == C_BOUND && rd->tx_prio != 0 && !rd->breaking &&
	    rd->k != K_BREAK_ON && rd->k != K_BREAK_WAIT) {
		m[M_TX + n++] = rd->tx_prio;
		rd->b_prio = 1;
	}
	if (rd->child == C_BOUND && tx_allowed(rd)) {
		off = rd->tx_off;
		for (i = 0; i < rd->tx_len && n < room; i++) {
			udi_x_serial_data_cb_t *cb =
				rd->txq[(rd->tx_head + i) % U_TXQ];

			while (off < cb->count && n < room) {
				m[M_TX + n++] = cb->data[off++];
				rd->b_q++;
			}
			off = 0;
		}
	}
	m[M_TXN] = (udi_ubit8_t)n;
	q = n > 0 || (rd->child == C_BOUND && rd->tx_len > 0 &&
		      tx_allowed(rd));
	rd->ier = rd->child == C_BOUND ? (udi_ubit8_t)(IER_BASE |
		(q ? IER_THRE : 0)) : 0;
	m[M_IER] = rd->ier;
}

/*
 * Every ctrl/tx ack goes through these: a deferred op_abort (abort_orig,
 * see u_ser_channel_event_ind) must not act on the cb once it is back
 * with the client, which may already have reused it for a new request.
 */
static void
abort_forget(u_rdata_t *rd, udi_cb_t *gcb)
{
	int i;

	for (i = 0; i < rd->n_abort; i++)
		if (rd->abort_orig[i] == gcb) {
			rd->abort_orig[i] = rd->abort_orig[--rd->n_abort];
			return;
		}
}

static void
ser_ctrl_ack(u_rdata_t *rd, udi_x_serial_ctrl_cb_t *cb, udi_status_t st)
{
	abort_forget(rd, UDI_GCB(cb));
	udi_x_serial_ctrl_ack(cb, st);
}

static void
ser_tx_ack(u_rdata_t *rd, udi_x_serial_data_cb_t *cb, udi_status_t st)
{
	abort_forget(rd, UDI_GCB(cb));
	udi_x_serial_tx_ack(cb, st);
}

/* the service wrote n bytes of the batch build_batch made */
static void
tx_sent(u_rdata_t *rd, unsigned n)
{
	if (rd->b_prio && n > 0) {
		rd->tx_prio = 0;
		n--;
	}
	if (n > rd->b_q)
		n = rd->b_q;	/* the queue was flushed meanwhile */
	rd->b_prio = rd->b_q = 0;
	rd->st_tx += n;
	while (n > 0 && rd->tx_len > 0) {
		udi_x_serial_data_cb_t *cb = rd->txq[rd->tx_head];
		unsigned left = cb->count - rd->tx_off;

		if (n < left) {
			rd->tx_off += n;
			return;
		}
		n -= left;
		rd->tx_off = 0;
		rd->tx_head = (rd->tx_head + 1) % U_TXQ;
		rd->tx_len--;
		ser_tx_ack(rd, cb, UDI_OK);
	}
	/* zero-length requests at the head are done too */
	while (rd->tx_len > 0 && rd->txq[rd->tx_head]->count == 0) {
		udi_x_serial_data_cb_t *cb = rd->txq[rd->tx_head];

		rd->tx_head = (rd->tx_head + 1) % U_TXQ;
		rd->tx_len--;
		ser_tx_ack(rd, cb, UDI_OK);
	}
}

/* every queued tx_req answered st (count: bytes sent) */
static void
tx_abort_all(u_rdata_t *rd, udi_status_t st)
{
	rd->b_q = 0;
	while (rd->tx_len > 0) {
		udi_x_serial_data_cb_t *cb = rd->txq[rd->tx_head];

		cb->count = (udi_ubit8_t)rd->tx_off;
		rd->tx_off = 0;
		rd->tx_head = (rd->tx_head + 1) % U_TXQ;
		rd->tx_len--;
		ser_tx_ack(rd, cb, st);
	}
}

/* ---- receive ---------------------------------------------------------------- */

static void
ring_put(u_rdata_t *rd, udi_ubit8_t c, udi_ubit8_t f)
{
	unsigned i;

	if (rd->r_len == U_RING) {
		rd->pend_sw = TRUE;
		rd->st_sw++;
		return;
	}
	i = (rd->r_head + rd->r_len) % U_RING;
	if (rd->pend_sw) {
		f |= UDI_X_SERIAL_RX_SW_OVERRUN;
		rd->pend_sw = FALSE;
	}
	rd->ring[i] = c;
	rd->ringf[i] = f;
	rd->r_len++;
	rd->st_rx++;
}

/* flow control from the ring's level; returns TRUE if MCR must change */
static udi_boolean_t
throttle_check(u_rdata_t *rd)
{
	udi_boolean_t mcr = FALSE;

	if (!rd->throttled && rd->r_len >= rd->r_high) {
		rd->throttled = TRUE;
		if (rd->flow & UDI_X_SERIAL_FLOW_RTS_CTS) {
			rd->mcr &= ~MCR_RTS;
			mcr = TRUE;
		}
		if (rd->flow & UDI_X_SERIAL_FLOW_XON_IN)
			rd->tx_prio = rd->xoff_c;
	} else if (rd->throttled && rd->r_len <= rd->r_low) {
		rd->throttled = FALSE;
		if (rd->flow & UDI_X_SERIAL_FLOW_RTS_CTS) {
			rd->mcr |= MCR_RTS;
			mcr = TRUE;
		}
		if (rd->flow & UDI_X_SERIAL_FLOW_XON_IN)
			rd->tx_prio = rd->xon_c;
	}
	return mcr;
}

/* hand buffered bytes (and pending flags) to the client */
static void
rx_flush(u_rdata_t *rd)
{
	udi_x_serial_data_cb_t *cb;
	unsigned n;
	udi_ubit16_t f;

	while (rd->child == C_BOUND && rd->n_rx_free > 0 && !rd->suspended &&
	       (rd->r_len > 0 || rd->pend_modem || rd->pend_lost)) {
		cb = rd->rx_free[--rd->n_rx_free];
		n = 0;
		f = 0;
		while (rd->r_len > 0 && n < UDI_X_SERIAL_DATA_MAX) {
			udi_ubit8_t ef = rd->ringf[rd->r_head];

			/* a byte flagged SW_OVERRUN starts a batch */
			if (n > 0 && (ef & UDI_X_SERIAL_RX_SW_OVERRUN))
				break;
			cb->data[n++] = rd->ring[rd->r_head];
			f |= ef;
			rd->r_head = (rd->r_head + 1) % U_RING;
			rd->r_len--;
			if (ef & (UDI_X_SERIAL_RX_PARITY |
				  UDI_X_SERIAL_RX_FRAMING |
				  UDI_X_SERIAL_RX_BREAK |
				  UDI_X_SERIAL_RX_OVERRUN))
				break;	/* errors end a batch */
		}
		if (rd->pend_modem) {
			f |= UDI_X_SERIAL_RX_MODEM;
			rd->pend_modem = FALSE;
		}
		if (rd->pend_lost) {
			f |= UDI_X_SERIAL_RX_STATE_LOST;
			rd->pend_lost = FALSE;
		}
		cb->count = (udi_ubit8_t)n;
		cb->flags = f;
		cb->modem = (udi_ubit8_t)((rd->msr & 0xF0) |
			    (rd->mcr & (MCR_DTR | MCR_RTS)));
		cb->modem_delta = rd->msr_delta;
		rd->msr_delta = 0;
		cb->reserved[0] = cb->reserved[1] = cb->reserved[2] = 0;
		cb->time.sec = cb->time.nsec = 0;	/* no env clock yet */
		udi_x_serial_rx_ind(cb);
	}
	if (throttle_check(rd))
		rd->pending |= P_MCR;
}

/* the service trans finished: account for what it found */
static void
service_done(u_rdata_t *rd)
{
	udi_ubit8_t *m = rd->mem;
	unsigned n = m[M_RXN], i;
	udi_ubit8_t msr = m[M_MSR];

	for (i = 0; i < n && i < U_RXMAX; i++) {
		udi_ubit8_t lsr = m[M_RX + 2 * i], c = m[M_RX + 2 * i + 1];
		udi_ubit16_t f = 0;

		if (lsr & LSR_OE) {
			rd->pend_oe = TRUE;
			rd->st_oe++;
		}
		if (lsr & LSR_BI) {
			f = UDI_X_SERIAL_RX_BREAK;
			c = 0;
			rd->st_brk++;
		} else if (lsr & LSR_FE) {
			f = UDI_X_SERIAL_RX_FRAMING;
			rd->st_fe++;
		} else if (lsr & LSR_PE) {
			f = UDI_X_SERIAL_RX_PARITY;
			rd->st_pe++;
		}
		if (rd->child != C_BOUND)
			continue;	/* nobody to give it to */
		if (f == 0 && (rd->flow & UDI_X_SERIAL_FLOW_XON_OUT) &&
		    (c == rd->xon_c || c == rd->xoff_c)) {
			rd->peer_xoff = c == rd->xoff_c;
			continue;
		}
		if (rd->pend_oe) {
			f |= UDI_X_SERIAL_RX_OVERRUN;
			rd->pend_oe = FALSE;
		}
		ring_put(rd, c, f);
	}
	rd->lsr = m[M_LSR];
	if (rd->lsr & LSR_OE) {
		rd->pend_oe = TRUE;
		rd->st_oe++;
	}
	if (m[M_TXDONE] != 0)
		rd->lsr &= ~(LSR_THRE | LSR_TEMT);	/* just filled */
	tx_sent(rd, m[M_TXDONE]);
	if (((msr ^ rd->msr) & 0xF0) || (msr & MSR_DELTAS)) {
		/* edges: the MSR delta bits catch a pulse shorter than the
		   service period (TERI: RI's trailing edge) */
		udi_ubit8_t d = (udi_ubit8_t)(((msr ^ rd->msr) & 0xF0) |
			((msr & MSR_DCTS) ? MSR_CTS : 0) |
			((msr & MSR_DDSR) ? 0x20 : 0) |
			((msr & MSR_TERI) ? 0x40 : 0) |
			((msr & MSR_DDCD) ? 0x80 : 0));

		rd->st_cts += (d & MSR_CTS) != 0;
		rd->st_dsr += (d & 0x20) != 0;
		rd->st_rng += (d & 0x40) != 0;
		rd->st_dcd += (d & 0x80) != 0;
		if (rd->child == C_BOUND) {
			rd->pend_modem = TRUE;
			rd->msr_delta |= d;
		}
	}
	rd->msr = msr;
	rx_flush(rd);
}

static void
tick(void *context, udi_ubit32_t nmissed)
{
	u_rdata_t *rd = context;
	int i;

	(void)nmissed;
	for (i = 0; i < rd->n_port; i++) {
		rd->port[i]->svc_due = TRUE;
		eng_kick(rd->port[i]);
	}
}

/* SUSPEND is answered once no port has an access in flight */
static void
suspend_try(u_rdata_t *card)
{
	udi_mgmt_cb_t *m = card->suspend_mgmt;
	int i;

	for (i = 0; i < card->n_port; i++)
		if (card->port[i]->eng != E_IDLE)
			return;
	card->suspend_mgmt = NULL;
	udi_devmgmt_ack(m, 0, UDI_OK);
}

static void
eng_kick(u_rdata_t *rd)
{
	if (rd->eng != E_IDLE || rd->mem == NULL)
		return;
	if (rd->card->suspend_mgmt != NULL)
		suspend_try(rd->card);
	if (rd->suspended)
		return;
	if (rd->pending != 0) {
		/* the mem values are taken from rd now, not when queued */
		if (rd->pending & P_LINE) {
			rd->pending &= ~(P_LINE | P_MCR);
			rd->mem[M_LCR] = rd->lcr;
			rd->mem[M_DLL] = (udi_ubit8_t)(rd->divisor & 0xFF);
			rd->mem[M_DLM] = (udi_ubit8_t)(rd->divisor >> 8);
			rd->mem[M_FCR] = rd->line_fcr;
			rd->mem[M_MCR] = rd->mcr;
			rd->mem[M_IER] = rd->ier;
			run(rd, L_LINE);
		} else if (rd->pending & P_FCR) {
			rd->pending &= ~P_FCR;
			rd->mem[M_FCR] = rd->flush_fcr;
			run(rd, L_FCR);
		} else if (rd->pending & P_QUIET) {
			rd->pending &= ~(P_QUIET | P_MCR);
			rd->mem[M_MCR] = rd->mcr;
			run(rd, L_QUIET);
		} else {
			rd->pending &= ~P_MCR;
			rd->mem[M_MCR] = rd->mcr;
			run(rd, L_MCR);
		}
		return;
	}
	if (rd->k == K_WRITE || rd->k == K_BREAK_ON || rd->k == K_BREAK_OFF) {
		/* ctrl_next set up mem for its write */
		ctrl_next(rd);
		return;
	}
	/*
	 * Transmit work runs a service only while the transmitter was last
	 * seen empty; otherwise the THRE interrupt (or the tick) brings us
	 * back.  (A trans may complete synchronously: kicking on "data
	 * pending" alone would spin while the FIFO drains.)
	 */
	if (rd->svc_due || (rd->child == C_BOUND && (rd->lsr & LSR_THRE) &&
	    (rd->tx_prio != 0 || (rd->tx_len > 0 && tx_allowed(rd))))) {
		rd->svc_due = FALSE;
		build_batch(rd);
		run(rd, L_SERVICE);
		return;
	}
	if (rd->child == C_UNBINDING)
		child_unbind_try(rd);
	if (rd->card->unbind_mgmt != NULL)
		teardown_try(rd->card);
}

/* ---- control requests --------------------------------------------------------- */

/* the drain-timeout / break-length timer on brk_gcb */
static void
brk_stop(u_rdata_t *rd)
{
	if (rd->brk_timing) {
		rd->brk_timing = FALSE;
		udi_timer_cancel(rd->brk_gcb);
	}
}

static void brk_timer(udi_cb_t *gcb);

static void
brk_start(u_rdata_t *rd, udi_ubit32_t ms)
{
	udi_time_t t;

	brk_stop(rd);
	t.seconds = ms / 1000;
	t.nanoseconds = (ms % 1000) * 1000000UL;
	rd->brk_timing = TRUE;
	udi_timer_start(brk_timer, rd->brk_gcb, t);
}

static void
ctrl_ack(u_rdata_t *rd, udi_status_t st)
{
	udi_x_serial_ctrl_cb_t *cb = rd->cur;

	rd->cur = NULL;
	rd->k = K_NONE;
	brk_stop(rd);
	rd->drain_held = FALSE;
	ser_ctrl_ack(rd, cb, st);
}

static udi_ubit8_t
modem_now(u_rdata_t *rd)
{
	return (udi_ubit8_t)((rd->msr & 0xF0) |
			     (rd->mcr & (MCR_DTR | MCR_RTS)));
}

/*
 * brk_gcb's timer: the break is over, or a DRAIN (or a BREAK's drain)
 * ran out of time.  REVIEW_SMALL S1: nothing in the control queue
 * waits forever on the far end's flow control.
 */
static void
brk_timer(udi_cb_t *gcb)
{
	u_rdata_t *rd = gcb->context;

	rd->brk_timing = FALSE;
	switch (rd->k) {
	case K_DRAIN:
	case K_BREAK_DRAIN:
		if (rd->suspended) {	/* no time out while suspended */
			rd->drain_held = TRUE;
			return;
		}
		rd->cur->modem = modem_now(rd);
		ctrl_ack(rd, UDI_STAT_TIMEOUT);
		ctrl_next(rd);
		break;
	case K_BREAK_WAIT:
		rd->k = K_BREAK_OFF;
		break;
	default:
		break;
	}
	eng_kick(rd);
}

/* FLUSH (immediate): arg UDI_X_SERIAL_FLUSH_* */
static void
do_flush(u_rdata_t *rd, udi_ubit32_t arg)
{
	if (arg & UDI_X_SERIAL_FLUSH_RX) {
		rd->r_head = rd->r_len = 0;
		rd->pend_oe = rd->pend_sw = FALSE;
	}
	if (arg & UDI_X_SERIAL_FLUSH_TX) {
		tx_abort_all(rd, UDI_STAT_ABORTED);
		/* a DRAIN, or a BREAK still waiting for the drain, is
		   flushed with the data it waited for */
		if (rd->cur != NULL &&
		    (rd->k == K_DRAIN || rd->k == K_BREAK_DRAIN)) {
			rd->cur->modem = modem_now(rd);
			ctrl_ack(rd, UDI_STAT_ABORTED);
		}
	}
	if (rd->fifo > 1 && (arg & 3)) {
		rd->flush_fcr = (udi_ubit8_t)(rd->fcr |
		    ((arg & UDI_X_SERIAL_FLUSH_RX) ? FCR_CLR_RX : 0) |
		    ((arg & UDI_X_SERIAL_FLUSH_TX) ? FCR_CLR_TX : 0));
		rd->pending |= P_FCR;
	}
}

/*
 * The immediate requests (FLUSH, SET_MODEM, GET_MODEM, SEND_XCHAR):
 * answered at once, never queued behind a DRAIN or BREAK.  TRUE if cb
 * was one of them (and is answered).
 */
static udi_boolean_t
ctrl_immediate(u_rdata_t *rd, udi_x_serial_ctrl_cb_t *cb)
{
	udi_ubit8_t mask;

	switch (cb->op) {
	case UDI_X_SERIAL_CTRL_FLUSH:
		do_flush(rd, cb->arg);
		break;
	case UDI_X_SERIAL_CTRL_SET_MODEM:
		mask = (udi_ubit8_t)(cb->modem_mask & (MCR_DTR | MCR_RTS));
		if (rd->flow & UDI_X_SERIAL_FLOW_RTS_CTS)
			mask &= ~MCR_RTS;	/* ours */
		rd->mcr = (udi_ubit8_t)((rd->mcr & ~mask) | (cb->modem & mask));
		rd->pending |= P_MCR;
		break;
	case UDI_X_SERIAL_CTRL_GET_MODEM:
		break;
	case UDI_X_SERIAL_CTRL_SEND_XCHAR:
		rd->tx_prio = (udi_ubit8_t)cb->arg;
		rd->svc_due = TRUE;
		break;
	default:
		return FALSE;
	}
	cb->modem = modem_now(rd);
	ser_ctrl_ack(rd, cb, UDI_OK);
	return TRUE;
}

/* SET_LINE: check and take the settings; a udi_status_t */
static udi_status_t
set_line(u_rdata_t *rd, udi_x_serial_ctrl_cb_t *cb)
{
	unsigned long div;
	unsigned hi, lo;
	udi_ubit8_t lcr;

	if (cb->flow & ~(UDI_X_SERIAL_FLOW_RTS_CTS | UDI_X_SERIAL_FLOW_XON_OUT |
			 UDI_X_SERIAL_FLOW_XON_IN))
		return UDI_STAT_NOT_SUPPORTED;	/* DTR/DSR, unknown */
	if (cb->data_bits < 5 || cb->data_bits > 8 ||
	    cb->parity > UDI_X_SERIAL_PARITY_SPACE ||
	    cb->stop_bits > UDI_X_SERIAL_STOP_2 ||
	    /* LCR bit 2 is 1.5 stop bits with 5 data bits, else 2 */
	    (cb->stop_bits == UDI_X_SERIAL_STOP_1_5 && cb->data_bits != 5) ||
	    (cb->stop_bits == UDI_X_SERIAL_STOP_2 && cb->data_bits == 5) ||
	    /* Divisor rounding can hide a request above the advertised maximum. */
	    cb->baud == 0 || cb->baud > rd->clk16)
		return UDI_STAT_INVALID_STATE;
	hi = cb->xoff_limit ? cb->xoff_limit : U_HIGH;
	lo = cb->xon_limit ? cb->xon_limit : U_LOW;
	if (hi > U_RING || lo >= hi)
		return UDI_STAT_INVALID_STATE;
	div = (rd->clk16 + cb->baud / 2) / cb->baud;
	if (div == 0 || div > 0xFFFF)
		return UDI_STAT_INVALID_STATE;
	lcr = (udi_ubit8_t)(cb->data_bits - 5);
	if (cb->stop_bits != UDI_X_SERIAL_STOP_1)
		lcr |= 0x04;
	switch (cb->parity) {
	case UDI_X_SERIAL_PARITY_ODD:	lcr |= 0x08; break;
	case UDI_X_SERIAL_PARITY_EVEN:	lcr |= 0x18; break;
	case UDI_X_SERIAL_PARITY_MARK:	lcr |= 0x28; break;
	case UDI_X_SERIAL_PARITY_SPACE:	lcr |= 0x38; break;
	default:			break;
	}
	rd->divisor = (udi_ubit16_t)div;
	rd->lcr = lcr;
	if (cb->flow != rd->flow) {
		/* leaving a flow mode releases its holds */
		rd->peer_xoff = FALSE;
		if (rd->throttled && (rd->flow & UDI_X_SERIAL_FLOW_XON_IN))
			rd->tx_prio = rd->xon_c;
		rd->throttled = FALSE;
		rd->flow = cb->flow;
		rd->mcr |= MCR_RTS;
	}
	rd->xon_c = cb->xon_char ? cb->xon_char : XON;
	rd->xoff_c = cb->xoff_char ? cb->xoff_char : XOFF;
	rd->r_high = hi;
	rd->r_low = lo;
	return UDI_OK;
}

/*
 * Start the next queued request, or move the current one along.  Called
 * with the engine idle when cur needs the engine (K_WRITE, K_BREAK_ON,
 * K_BREAK_OFF), and after each trans and service.
 */
static void
ctrl_next(u_rdata_t *rd)
{
	udi_x_serial_ctrl_cb_t *cb;
	udi_status_t st;

	for (;;) {
		if (rd->cur == NULL) {
			if (rd->c_len == 0 || rd->suspended)
				return;
			rd->cur = rd->ctrlq[rd->c_head];
			rd->c_head = (rd->c_head + 1) % U_CTRLQ;
			rd->c_len--;
			rd->k = K_NONE;
			rd->cur_st = UDI_OK;
		}
		cb = rd->cur;
		switch (rd->k) {
		case K_NONE:
			break;
		case K_WRITE:
			if (rd->eng != E_IDLE)
				return;
			rd->k = K_DONE;
			/* SET_LINE */
			rd->mem[M_LCR] = rd->lcr;
			rd->mem[M_DLL] = (udi_ubit8_t)(rd->divisor & 0xFF);
			rd->mem[M_DLM] = (udi_ubit8_t)(rd->divisor >> 8);
			rd->mem[M_FCR] = rd->fcr;
			rd->mem[M_MCR] = rd->mcr;
			rd->mem[M_IER] = rd->ier;
			run(rd, L_LINE);
			return;
		case K_DONE:
			if (cb->op == UDI_X_SERIAL_CTRL_SET_LINE)
				cb->baud = (udi_ubit32_t)(rd->clk16 /
							  rd->divisor);
			cb->modem = modem_now(rd);
			ctrl_ack(rd, rd->cur_st);
			continue;
		case K_DRAIN:
		case K_BREAK_DRAIN:
			if (rd->tx_len > 0 || rd->tx_prio != 0 ||
			    !(rd->lsr & LSR_TEMT))
				return;	/* the service and tick move it */
			if (rd->k == K_DRAIN) {
				cb->modem = modem_now(rd);
				ctrl_ack(rd, UDI_OK);
				continue;
			}
			brk_stop(rd);	/* the drain's bound */
			rd->k = K_BREAK_ON;
			/* FALLTHROUGH */
		case K_BREAK_ON:
			if (rd->eng != E_IDLE)
				return;
			rd->breaking = TRUE;
			rd->mem[M_LCR] = (udi_ubit8_t)(rd->lcr | LCR_BREAK);
			rd->k = K_BREAK_WAIT;
			run(rd, L_LCR);
			brk_start(rd, cb->arg);
			return;
		case K_BREAK_WAIT:
			return;
		case K_BREAK_OFF:
			if (rd->eng != E_IDLE)
				return;
			rd->mem[M_LCR] = rd->lcr;
			rd->breaking = FALSE;
			rd->k = K_DONE;
			run(rd, L_LCR);
			return;
		}
		/* K_NONE: a new request */
		switch (cb->op) {
		case UDI_X_SERIAL_CTRL_SET_LINE:
			st = set_line(rd, cb);
			if (st != UDI_OK) {
				ctrl_ack(rd, st);
				continue;
			}
			rd->k = K_WRITE;
			continue;
		case UDI_X_SERIAL_CTRL_BREAK:
			if (cb->arg < 1 || cb->arg > 10000) {
				ctrl_ack(rd, UDI_STAT_INVALID_STATE);
				continue;
			}
			rd->k = K_BREAK_DRAIN;
			rd->svc_due = TRUE;
			brk_start(rd, UDI_X_SERIAL_BREAK_DRAIN_MS);
			continue;
		case UDI_X_SERIAL_CTRL_DRAIN:
			rd->k = K_DRAIN;
			rd->svc_due = TRUE;
			if (cb->arg != 0)
				brk_start(rd, cb->arg);
			continue;
		default:
			/* SET_RS485, BREAK_ON/OFF, SET_WAKE, CONSOLE_HANDOFF,
			   the old GET_STATS, unknown */
			ctrl_ack(rd, UDI_STAT_NOT_SUPPORTED);
			continue;
		}
	}
}

/*
 * udi_channel_op_abort on a ctrl_req or tx_req (C6, S1): a DRAIN or a
 * BREAK's drain ends ABORTED, a running break is cut short (ABORTED
 * when it is over), a queued request is taken out and answered ABORTED.
 * A tx_req already partly handed to the hardware is left to finish.
 */
static void
op_abort(u_rdata_t *rd, udi_cb_t *orig)
{
	int i, j;
	unsigned before;

	if (rd->cur != NULL && UDI_GCB(rd->cur) == orig) {
		switch (rd->k) {
		case K_DRAIN:
		case K_BREAK_DRAIN:
			rd->cur->modem = modem_now(rd);
			ctrl_ack(rd, UDI_STAT_ABORTED);
			ctrl_next(rd);
			break;
		case K_BREAK_WAIT:
			brk_stop(rd);
			rd->cur_st = UDI_STAT_ABORTED;
			rd->k = K_BREAK_OFF;
			break;
		default:
			break;	/* finishing anyway */
		}
		eng_kick(rd);
		return;
	}
	for (i = 0; i < rd->c_len; i++) {
		udi_x_serial_ctrl_cb_t *c =
			rd->ctrlq[(rd->c_head + i) % U_CTRLQ];

		if (UDI_GCB(c) != orig)
			continue;
		for (j = i; j + 1 < rd->c_len; j++)
			rd->ctrlq[(rd->c_head + j) % U_CTRLQ] =
				rd->ctrlq[(rd->c_head + j + 1) % U_CTRLQ];
		rd->c_len--;
		c->modem = modem_now(rd);
		ser_ctrl_ack(rd, c, UDI_STAT_ABORTED);
		return;
	}
	for (i = 0, before = 0; i < rd->tx_len; i++) {
		udi_x_serial_data_cb_t *d = rd->txq[(rd->tx_head + i) % U_TXQ];

		if (UDI_GCB(d) != orig) {
			/* bytes of the queue ahead of entry i+1 not sent */
			before += d->count - (i == 0 ? rd->tx_off : 0);
			continue;
		}
		/* partly sent, or (part of) the batch the service is
		 * writing now (build_batch takes bytes from several
		 * entries): it finishes */
		if ((i == 0 && rd->tx_off > 0) || before < rd->b_q)
			return;
		for (j = i; j + 1 < rd->tx_len; j++)
			rd->txq[(rd->tx_head + j) % U_TXQ] =
				rd->txq[(rd->tx_head + j + 1) % U_TXQ];
		rd->tx_len--;
		d->count = 0;
		ser_tx_ack(rd, d, UDI_STAT_ABORTED);
		return;
	}
}

/* ---- trans completion ------------------------------------------------------------ */

static void bind_probe_done(u_rdata_t *rd);
static void bind_fail(u_rdata_t *rd, udi_status_t st);

static void
trans_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st,
	   udi_ubit16_t result)
{
	u_rdata_t *rd = gcb->context;
	int was = rd->eng;

	(void)buf; (void)st; (void)result;
	rd->eng = E_IDLE;
	if (was == E_PROBE) {
		if (st != UDI_OK) {
			bind_fail(rd->card, st);
			return;
		}
		if (rd->tegra && ((rd->mem[M_LCR] & LCR_DLAB) ||
		    !(rd->mem[M_LSR] & LSR_TEMT) || rd->mem[M_LSR] == 0xff)) {
			udi_debug_printf("uart: Tegra handoff not idle, defer bind\n");
			bind_fail(rd, UDI_STAT_CANNOT_BIND);
			return;
		}
		bind_probe_done(rd);
		return;
	}
	ctrl_next(rd);
	eng_kick(rd);
}

/* the service entry finishes through here (distinct from writes) */
static void
svc_trans_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st,
	       udi_ubit16_t result)
{
	u_rdata_t *rd = gcb->context;

	(void)buf; (void)st; (void)result;
	rd->eng = E_IDLE;
	service_done(rd);
	ctrl_next(rd);
	eng_kick(rd);
}

/* ---- interrupts ------------------------------------------------------------------ */

static void
u_intr_event_ind(udi_intr_event_cb_t *cb, udi_ubit8_t flags)
{
	u_rdata_t *rd = UDI_GCB(cb)->context;
	/* IIR for a single port, else one bit per port */
	unsigned due = rd->n_port == 1 ? 1 : cb->intr_result;
	int i;

	(void)flags;
	udi_intr_event_rdy(cb);		/* IER is 0 until the service */
	rd->n_intr++;
	for (i = 0; i < rd->n_port; i++)
		if (due & (1U << i)) {
			rd->port[i]->svc_due = TRUE;
			eng_kick(rd->port[i]);
		}
}

static void
u_intr_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

/* ---- udi_x_serial provider ops ------------------------------------------------------ */

static void
abort_timer(udi_cb_t *gcb)
{
	u_rdata_t *rd = gcb->context;

	rd->abort_timing = FALSE;
	/* each op_abort acks (and so forgets) its cb or leaves it to
	 * finish: take them one by one */
	while (rd->n_abort > 0 && rd->child == C_BOUND) {
		udi_cb_t *orig = rd->abort_orig[--rd->n_abort];

		op_abort(rd, orig);
	}
	rd->n_abort = 0;
}

/*
 * UDI_CHANNEL_OP_ABORTED: complete the event first and act a moment
 * later.  env/common's op-abort bookkeeping (_udi_op_abort_q_remove)
 * breaks if the aborted op is completed from inside the event handler,
 * before the management agent has taken the event back.  Every abort is
 * remembered (env/common sends the OP_ABORTED events of several aborts
 * back to back, and each is gone once completed), up to U_ABORTQ; one
 * named while the timer runs rides on that timer.
 */
static void
u_ser_channel_event_ind(udi_channel_event_cb_t *cb)
{
	u_chan_t *ch = UDI_GCB(cb)->context;
	u_rdata_t *rd = ch != NULL ? port_of(ch) : NULL;
	udi_time_t t;

	if (cb->event == UDI_CHANNEL_OP_ABORTED && rd != NULL &&
	    rd->child == C_BOUND && rd->abort_gcb != NULL) {
		if (rd->n_abort < U_ABORTQ)
			rd->abort_orig[rd->n_abort++] = cb->params.orig_cb;
		else
			udi_debug_printf("uart16550: op_abort dropped (%d "
					 "waiting)\n", rd->n_abort);
		if (!rd->abort_timing) {
			t.seconds = 0;
			t.nanoseconds = 1000000UL;
			rd->abort_timing = TRUE;
			udi_timer_start(abort_timer, rd->abort_gcb, t);
		}
	}
	udi_channel_event_complete(cb, UDI_OK);
}

static void
rx_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	u_chan_t *ch = gcb->context;
	u_rdata_t *rd = port_of(ch);
	udi_x_serial_bind_cb_t *b = UDI_MCB(gcb, udi_x_serial_bind_cb_t);
	if (new_cb != NULL) {
		new_cb->context = ch;
		rd->rx_free[rd->n_rx_free++] =
			UDI_MCB(new_cb, udi_x_serial_data_cb_t);
		rd->n_rx++;
	}
	if (rd->n_rx < U_N_RX) {
		udi_cb_alloc(rx_got, gcb, U_CB_RX, rd->child_chan);
		return;
	}
	rd->child_bind = NULL;
	/* 9600 8N1, no flow control, DTR and RTS up, interrupts on */
	rd->flow = UDI_X_SERIAL_FLOW_NONE;
	rd->xon_c = XON;
	rd->xoff_c = XOFF;
	rd->r_high = U_HIGH;
	rd->r_low = U_LOW;
	rd->peer_xoff = rd->throttled = FALSE;
	rd->tx_prio = 0;
	rd->r_head = rd->r_len = 0;
	rd->pend_oe = rd->pend_sw = rd->pend_modem = rd->pend_lost = FALSE;
	rd->msr_delta = 0;
	rd->st_rx = rd->st_tx = rd->st_oe = rd->st_sw = 0;
	rd->st_pe = rd->st_fe = rd->st_brk = 0;
	rd->st_cts = rd->st_dsr = rd->st_rng = rd->st_dcd = 0;
	rd->divisor = div9600(rd);
	rd->lcr = 0x03;
	rd->mcr = MCR_DTR | MCR_RTS | MCR_OUT2;
	rd->child = C_BOUND;
	build_batch(rd);	/* IER for a bound child */
	rd->line_fcr = (udi_ubit8_t)(rd->fcr | (rd->fifo > 1 ?
				     FCR_CLR_RX | FCR_CLR_TX : 0));
	rd->mem[M_TXN] = 0;
	rd->pending = 0;
	b->meta_version = UDI_X_SERIAL_VERSION;
	b->max_req = U_TXQ;
	b->n_ind = U_N_RX;
	b->instance_flags = 0;
	b->kind = UDI_X_SERIAL_KIND_UART;
	b->type = (udi_ubit8_t)rd->type;
	b->caps = UDI_X_SERIAL_CAP_RTS_CTS | UDI_X_SERIAL_CAP_XON_XOFF |
		UDI_X_SERIAL_CAP_MODEM | UDI_X_SERIAL_CAP_BREAK |
		UDI_X_SERIAL_CAP_ERR_PRECISE;
	b->fifo_size = (udi_ubit16_t)rd->fifo;
	b->max_xfer = UDI_X_SERIAL_DATA_MAX;
	b->max_baud = rd->clk16;
	b->min_baud = (rd->clk16 + 0xFFFE) / 0xFFFF;
	udi_debug_printf("uart: port %d (%s) bound to its client\n", rd->index,
			 type_name(rd->type));
	udi_x_serial_bind_ack(b, UDI_OK);
	rd->pending |= P_LINE;
	eng_kick(rd);
	rd->svc_due = TRUE;	/* pick up the modem lines */
}

static void
u_ser_bind_req(udi_x_serial_bind_cb_t *cb)
{
	u_chan_t *ch = UDI_GCB(cb)->context;
	u_rdata_t *rd = port_of(ch);

	if (cb->meta_version != UDI_X_SERIAL_VERSION) {
		cb->meta_version = UDI_X_SERIAL_VERSION;
		udi_x_serial_bind_ack(cb, UDI_STAT_ATTR_MISMATCH);
		return;
	}
	if (rd->child != C_NONE || !rd->card->bound ||
	    rd->card->unbind_mgmt != NULL) {
		udi_x_serial_bind_ack(cb, UDI_STAT_CANNOT_BIND);
		return;
	}
	rd->child_chan = UDI_GCB(cb)->channel;
	rd->child_bind = cb;
	rd->n_rx = rd->n_rx_free = 0;
	rx_got(UDI_GCB(cb), NULL);
}

static void
child_unbind_try(u_rdata_t *rd)
{
	udi_x_serial_bind_cb_t *cb = rd->child_unbind;

	if (rd->abort_timing && cb != NULL) {
		udi_timer_cancel(rd->abort_gcb);
		rd->abort_timing = FALSE;
		rd->n_abort = 0;
	}
	if (cb == NULL || rd->n_rx_free < rd->n_rx || rd->cur != NULL ||
	    rd->c_len > 0 || rd->eng != E_IDLE || rd->pending != 0 ||
	    rd->k != K_NONE)
		return;
	rd->child_unbind = NULL;
	while (rd->n_rx_free > 0)
		udi_cb_free(UDI_GCB(rd->rx_free[--rd->n_rx_free]));
	rd->n_rx = 0;
	rd->child = C_NONE;
	udi_x_serial_unbind_ack(cb);
	if (rd->card->unbind_mgmt != NULL)
		teardown_try(rd->card);
}

static void
u_ser_unbind_req(udi_x_serial_bind_cb_t *cb)
{
	u_chan_t *ch = UDI_GCB(cb)->context;
	u_rdata_t *rd = port_of(ch);

	if (rd->child != C_BOUND) {
		udi_x_serial_unbind_ack(cb);
		return;
	}
	rd->child = C_UNBINDING;
	rd->child_unbind = cb;
	/* META_CATALOGUE.md 1.5: TERMINATED for what is still queued */
	tx_abort_all(rd, UDI_STAT_TERMINATED);
	/* queued ctrl requests end; a running one finishes */
	while (rd->c_len > 0) {
		udi_x_serial_ctrl_cb_t *c = rd->ctrlq[rd->c_head];

		rd->c_head = (rd->c_head + 1) % U_CTRLQ;
		rd->c_len--;
		ser_ctrl_ack(rd, c, UDI_STAT_TERMINATED);
	}
	if (rd->k == K_DRAIN || rd->k == K_BREAK_DRAIN) {
		ctrl_ack(rd, UDI_STAT_TERMINATED);
	}
	/* DTR and RTS down, interrupts off */
	rd->mcr = MCR_OUT2;
	rd->ier = 0;
	rd->pending = (rd->pending & ~(P_LINE | P_MCR)) | P_QUIET;
	eng_kick(rd);
	child_unbind_try(rd);
}

static void
u_ser_ctrl_req(udi_x_serial_ctrl_cb_t *cb)
{
	u_chan_t *ch = UDI_GCB(cb)->context;
	u_rdata_t *rd = port_of(ch);

	if (rd->child != C_BOUND) {
		ser_ctrl_ack(rd, cb, UDI_STAT_INVALID_STATE);
		return;
	}
	if (ctrl_immediate(rd, cb)) {
		eng_kick(rd);
		return;
	}
	if (rd->c_len == U_CTRLQ) {
		ser_ctrl_ack(rd, cb, UDI_STAT_BUSY);
		return;
	}
	rd->ctrlq[(rd->c_head + rd->c_len) % U_CTRLQ] = cb;
	rd->c_len++;
	if (rd->cur == NULL)
		ctrl_next(rd);
	eng_kick(rd);
}

static void
u_ser_tx_req(udi_x_serial_data_cb_t *cb)
{
	u_chan_t *ch = UDI_GCB(cb)->context;
	u_rdata_t *rd = port_of(ch);

	if (rd->child != C_BOUND || cb->count > UDI_X_SERIAL_DATA_MAX) {
		cb->count = 0;
		ser_tx_ack(rd, cb, UDI_STAT_INVALID_STATE);
		return;
	}
	if (rd->tx_len == U_TXQ) {
		cb->count = 0;
		ser_tx_ack(rd, cb, UDI_STAT_BUSY);
		return;
	}
	rd->txq[(rd->tx_head + rd->tx_len) % U_TXQ] = cb;
	rd->tx_len++;
	if (cb->count == 0 && rd->tx_len == 1 && rd->b_q == 0) {
		tx_sent(rd, 0);
		return;
	}
	eng_kick(rd);
}

static void
u_ser_info_req(udi_x_serial_info_cb_t *cb)
{
	u_chan_t *ch = UDI_GCB(cb)->context;
	u_rdata_t *rd = port_of(ch);

	cb->rx_bytes = rd->st_rx;
	cb->tx_bytes = rd->st_tx;
	cb->overruns = rd->st_oe;
	cb->sw_overruns = rd->st_sw;
	cb->parity_errs = rd->st_pe;
	cb->framing_errs = rd->st_fe;
	cb->breaks = rd->st_brk;
	cb->cts = rd->st_cts;
	cb->dsr = rd->st_dsr;
	cb->rng = rd->st_rng;
	cb->dcd = rd->st_dcd;
	udi_x_serial_info_ack(cb, rd->child == C_BOUND ? UDI_OK :
			      UDI_STAT_INVALID_STATE);
}

static void
u_ser_rx_res(udi_x_serial_data_cb_t *cb)
{
	u_chan_t *ch = UDI_GCB(cb)->context;
	u_rdata_t *rd = port_of(ch);

	if (rd->n_rx_free < U_N_RX)
		rd->rx_free[rd->n_rx_free++] = cb;
	else
		udi_cb_free(UDI_GCB(cb));
	if (rd->child == C_UNBINDING) {
		child_unbind_try(rd);
		return;
	}
	rx_flush(rd);
	eng_kick(rd);
}

/* ---- parent (bridge) bind ------------------------------------------------------- */

static void bind_isr_got(udi_cb_t *gcb, udi_pio_handle_t h);
static void bind_intr_chan(udi_cb_t *gcb, udi_channel_t ch);
static void bind_intr_attach(udi_cb_t *gcb, udi_cb_t *new_cb);
static void bind_event_cb(udi_cb_t *gcb, udi_cb_t *new_cb);

static void
bind_fail(u_rdata_t *rd, udi_status_t st)
{
	/* the management agent unbinds next: teardown_try frees it all */
	udi_channel_event_complete(UDI_MCB(rd->active_cb,
				   udi_channel_event_cb_t), st);
	rd->active_cb = NULL;
}

static void
u_bus_channel_event_ind(udi_channel_event_cb_t *cb)
{
	u_rdata_t *rd = UDI_GCB(cb)->context;

	switch (cb->event) {
	case UDI_CHANNEL_BOUND:
		rd->active_cb = UDI_GCB(cb);
		rd->bind_cb = UDI_MCB(cb->params.parent_bound.bind_cb,
				      udi_bus_bind_cb_t);
		udi_bus_bind_req(rd->bind_cb);
		return;
	default:
		udi_channel_event_complete(cb, UDI_OK);
		return;
	}
}

/*
 * Platform bus: copy a trans list, moving every register access to
 * offset N << reg_shift with reg_io_width-byte accesses.  Only IN/OUT
 * carry device offsets.  0 if the list cannot be expressed so.
 */
static int
plat_rewrite(u_rdata_t *rd, u_trans_t *dst, udi_pio_trans_t *src, udi_size_t n)
{
	udi_size_t i;
	udi_ubit8_t sz = rd->io_width == 4 ? UDI_PIO_4BYTE :
			 rd->io_width == 2 ? UDI_PIO_2BYTE : UDI_PIO_1BYTE;

	for (i = 0; i < n; i++) {
		udi_ubit8_t op = src[i].pio_op;

		dst[i].pio_op = op;
		dst[i].tran_size = src[i].tran_size;
		dst[i].operand = src[i].operand;
		if ((op & 0xE0) != UDI_PIO_IN && (op & 0xE0) != UDI_PIO_OUT)
			continue;
		if ((op & 0x18) != UDI_PIO_DIRECT || src[i].tran_size != B1)
			return 0;	/* uart.c has only 1-byte register ops */
		/* DesignWare USR is outside UARTA. A Tegra IIR never needs
		 * the DesignWare busy acknowledgement. */
		if (rd->tegra && src[i].operand == REG_USR) {
			dst[i].pio_op = UDI_PIO_BRANCH;
			dst[i].tran_size = 0;
			dst[i].operand = 9;
			continue;
		}
		dst[i].operand = (udi_ubit16_t)(src[i].operand << rd->reg_shift);
		dst[i].tran_size = sz;
	}
	return 1;
}

/* register-set length that holds 8 registers in this layout */
static udi_ubit32_t
regs_len(u_rdata_t *rd)
{
	return ((udi_ubit32_t)7 << rd->reg_shift) + rd->io_width;
}

/*
 * The interrupt list's mapping also covers a DesignWare UART's USR
 * (register 31) when the platform node is that big; it reads USR only
 * after IIR 0x7, which a real 16550 never shows.
 */
static udi_ubit32_t
isr_len(u_rdata_t *rd)
{
	udi_ubit32_t usr = ((udi_ubit32_t)REG_USR << rd->reg_shift) +
		rd->io_width;

	if (rd->n_port > 1)
		return (udi_ubit32_t)rd->n_port * U_PORT_REGS;
	return rd->platform && !rd->tegra && rd->reg_size >= usr ? usr : regs_len(rd);
}

static udi_ubit32_t
pio_attrs(u_rdata_t *rd)
{
	return (rd->big_endian ? UDI_PIO_BIG_ENDIAN : UDI_PIO_LITTLE_ENDIAN) |
		UDI_PIO_STRICTORDER;
}

/*
 * Bind, port by port: state (the region data for port 0), registers, trans
 * memory, control blocks, probe.  gcb is the bus bind cb all along.
 */
static void
bind_gcb_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	u_rdata_t *card = gcb->context, *rd = card->port[card->at];

	new_cb->context = rd;
	if (rd->io_gcb == NULL)
		rd->io_gcb = new_cb;
	else if (rd->brk_gcb == NULL)
		rd->brk_gcb = new_cb;
	else if (rd->abort_gcb == NULL)
		rd->abort_gcb = new_cb;
	else
		rd->tick_gcb = new_cb;
	if (rd->abort_gcb == NULL || (rd == card && rd->tick_gcb == NULL)) {
		udi_cb_alloc(bind_gcb_got, gcb, U_CB_GCB, UDI_NULL_CHANNEL);
		return;
	}
	rd->eng = E_PROBE;
	udi_pio_trans(trans_done, rd->io_gcb, rd->pio,
		      rd->tegra ? 0 : L_PROBE, NULL, rd->mem);
}

static void
bind_mem_got(udi_cb_t *gcb, void *mem)
{
	u_rdata_t *card = gcb->context;

	card->port[card->at]->mem = mem;
	udi_cb_alloc(bind_gcb_got, gcb, U_CB_GCB, UDI_NULL_CHANNEL);
}

static void
bind_pio_got(udi_cb_t *gcb, udi_pio_handle_t h)
{
	u_rdata_t *card = gcb->context;

	card->port[card->at]->pio = h;
	udi_mem_alloc(bind_mem_got, gcb, U_MEMSIZE, UDI_MEM_MOVABLE);
}

/* mem: zeroed state for port card->at */
static void
bind_port(udi_cb_t *gcb, void *mem)
{
	u_rdata_t *card = gcb->context, *rd = mem;

	rd->card = card;
	rd->index = card->at;
	rd->clk16 = card->clk16;
	rd->pio = UDI_NULL_PIO_HANDLE;
	card->port[card->at] = rd;
	udi_pio_map(bind_pio_got, gcb, U_REGSET,
		    (udi_ubit32_t)rd->index * U_PORT_REGS, regs_len(card),
		    card->lists != NULL ? (udi_pio_trans_t *)card->lists :
		    uart_list, NELEM(uart_list), pio_attrs(card), 0, 0);
}

static void
bind_map(udi_cb_t *gcb)
{
	u_rdata_t *card = gcb->context;

	card->at = 0;
	bind_port(gcb, card);
}

/* card->at is probed: the next port, or the interrupt */
static void
bind_next(u_rdata_t *card)
{
	udi_cb_t *gcb = UDI_GCB(card->bind_cb);
	udi_pio_trans_t *list = isr_list;
	udi_ubit16_t len = NELEM(isr_list);
	int i;

	if (card->at + 1 < card->n_port) {
		card->at++;
		udi_mem_alloc(bind_port, gcb, sizeof (u_rdata_t), 0);
		return;
	}
	for (i = 0; i < card->n_port && !card->port[i]->present; i++)
		;
	if (i == card->n_port) {
		bind_fail(card, UDI_STAT_CANNOT_BIND);
		return;
	}
	if (card->n_port == 2) {
		list = isr2_list;
		len = NELEM(isr2_list);
	} else if (card->n_port > 2) {
		list = isr4_list;
		len = NELEM(isr4_list);
	} else if (card->lists != NULL)
		list = (udi_pio_trans_t *)(card->lists + NELEM(uart_list));
	udi_pio_map(bind_isr_got, gcb, U_REGSET, 0, isr_len(card), list, len,
		    pio_attrs(card), 0, 0);
}

static void
bind_isr_got(udi_cb_t *gcb, udi_pio_handle_t h)
{
	u_rdata_t *card = gcb->context;

	card->isr = h;
	udi_channel_spawn(bind_intr_chan, card->active_cb,
			  card->active_cb->channel, 0, U_OPS_IRQ, card);
}

static void
bind_lists_got(udi_cb_t *gcb, void *mem)
{
	u_rdata_t *rd = gcb->context;

	rd->lists = mem;
	if (!plat_rewrite(rd, rd->lists, uart_list, NELEM(uart_list)) ||
	    !plat_rewrite(rd, rd->lists + NELEM(uart_list), isr_list,
			  NELEM(isr_list))) {
		udi_mem_free(rd->lists);
		rd->lists = NULL;
		bind_fail(rd, UDI_STAT_CANNOT_BIND);
		return;
	}
	bind_map(gcb);
}

/* the platform attributes the driver reads, in order (udi_x_platform.h) */
static const char *const plat_attr_names[] = {
	"bus_type", "plat_reg_shift", "plat_reg_io_width",
	"plat_clock_frequency", "plat_big_endian", "plat_reg0_size",
	"compatible", "compatible1"
};

static void bind_attr_got(udi_cb_t *gcb, udi_instance_attr_type_t type,
			  udi_size_t len);

static void
bind_attr_next(udi_cb_t *gcb)
{
	u_rdata_t *rd = gcb->context;

	udi_instance_attr_get(bind_attr_got, gcb, plat_attr_names[rd->init_i],
			      0, rd->attr, sizeof (rd->attr));
}

/* The PCI IDs say how many ports there are.  Without them (a PC port): one. */
static void
bind_device_got(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t len)
{
	u_rdata_t *rd = gcb->context;
	udi_ubit32_t v = (type == UDI_ATTR_UBIT32 && len == 4) ?
		UDI_ATTR32_GET(rd->attr) : 0;
	udi_size_t i;

	for (i = 0; i < NELEM(multi_cards); i++)
		if (multi_cards[i].vendor == rd->vendor &&
		    multi_cards[i].device == v)
			rd->n_port = multi_cards[i].n_port;
	bind_map(gcb);
}

static void
bind_vendor_got(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t len)
{
	u_rdata_t *rd = gcb->context;

	rd->vendor = (type == UDI_ATTR_UBIT32 && len == 4) ?
		(udi_ubit16_t)UDI_ATTR32_GET(rd->attr) : 0;
	udi_instance_attr_get(bind_device_got, gcb, "pci_device_id", 0,
			      rd->attr, sizeof (rd->attr));
}

static void
bind_attr_got(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t len)
{
	u_rdata_t *rd = gcb->context;
	udi_ubit32_t v = (type == UDI_ATTR_UBIT32 && len == 4) ?
		UDI_ATTR32_GET(rd->attr) : 0;

	switch (rd->init_i) {
	case 0:
		rd->platform = type == UDI_ATTR_STRING &&
			udi_strcmp((char *)rd->attr, "platform") == 0;
		if (!rd->platform) {
			/* PC / PCI: the classic layout */
			udi_instance_attr_get(bind_vendor_got, gcb,
					      "pci_vendor_id", 0, rd->attr,
					      sizeof (rd->attr));
			return;
		}
		break;
	case 1:
		if (type == UDI_ATTR_UBIT32)
			rd->reg_shift = (udi_ubit8_t)(v > 4 ? 0xFF : v);
		break;
	case 2:
		if (type == UDI_ATTR_UBIT32)
			rd->io_width = (udi_ubit8_t)(v > 4 ? 0xFF : v);
		break;
	case 3:
		if (type == UDI_ATTR_UBIT32 && v >= 16) {
			rd->clk16 = v / 16;
			rd->clock_known = TRUE;
		}
		break;
	case 4:
		rd->big_endian = type == UDI_ATTR_BOOLEAN && len >= 1 &&
			rd->attr[0] != 0;
		break;
	case 5:
		if (type == UDI_ATTR_UBIT32)
			rd->reg_size = v;
		break;
	default:
		if (type == UDI_ATTR_STRING && len == sizeof "nvidia,tegra20-uart" &&
		    !udi_strcmp((char *)rd->attr, "nvidia,tegra20-uart"))
			rd->tegra = TRUE;
		break;
	}
	if (++rd->init_i < (int)NELEM(plat_attr_names)) {
		bind_attr_next(gcb);
		return;
	}
	if (rd->tegra) {
		if (!rd->clock_known || rd->reg_shift != 2 || rd->big_endian ||
		    rd->reg_size < 0x20) {
			udi_debug_printf("uart: missing Tegra clock or invalid layout\n");
			bind_fail(rd, UDI_STAT_CANNOT_BIND);
			return;
		}
		rd->io_width = 4;
	}
	if (rd->reg_shift > 4 ||
	    (rd->io_width != 1 && rd->io_width != 2 && rd->io_width != 4) ||
	    rd->io_width > (1U << rd->reg_shift)) {
		udi_debug_printf("uart: unusable register layout (reg-shift "
				 "%u, reg-io-width %u)\n", rd->reg_shift,
				 rd->io_width);
		bind_fail(rd, UDI_STAT_CANNOT_BIND);
		return;
	}
	udi_debug_printf("uart: platform node: stride %u, %u-byte access, "
			 "%s-endian, clock %u Hz\n", 1U << rd->reg_shift,
			 rd->io_width, rd->big_endian ? "big" : "little",
			 (udi_ubit32_t)(rd->clk16 * 16));
	udi_mem_alloc(bind_lists_got, gcb, U_LISTS_SIZE, 0);
}

static void
u_bus_bind_ack(udi_bus_bind_cb_t *cb, udi_dma_constraints_t constraints,
	       udi_ubit8_t endianness, udi_status_t st)
{
	u_rdata_t *rd = UDI_GCB(cb)->context;

	(void)endianness;
	udi_dma_constraints_free(constraints);
	if (st != UDI_OK) {
		rd->bind_cb = NULL;	/* there is no bus to unbind from */
		udi_cb_free(UDI_GCB(cb));
		bind_fail(rd, st);
		return;
	}
	rd->platform = rd->tegra = rd->clock_known = FALSE;
	rd->clk16 = U_CLOCK_DIV16;
	rd->reg_shift = 0;
	rd->io_width = 1;
	rd->big_endian = FALSE;
	rd->reg_size = 0;
	rd->lists = NULL;
	rd->pio = rd->isr = UDI_NULL_PIO_HANDLE;
	rd->n_port = 1;
	rd->n_intr = 0;
	rd->port[0] = rd->card = rd;
	rd->init_i = 0;
	bind_attr_next(UDI_GCB(cb));
}

/* what the probe found (label 5) */
static int
uart_type(u_rdata_t *rd)
{
	udi_ubit8_t *m = rd->mem;
	udi_ubit8_t iir = m[M_P_IIR];

	/* loopback: MSR 7:4 mirror OUT2, OUT1, DTR, RTS */
	if ((m[M_P_MSR1] & 0xF0) != 0 || (m[M_P_MSR2] & 0xF0) != 0xF0)
		return -1;
	switch (iir & 0xC0) {
	case 0xC0:
		return (iir & 0x20) ? UDI_X_SERIAL_TYPE_16750 :
			UDI_X_SERIAL_TYPE_16550A;
	case 0x80:
		return UDI_X_SERIAL_TYPE_16550;
	default:
		return (m[M_P_SCR1] == 0x55 && m[M_P_SCR2] == 0xAA) ?
			UDI_X_SERIAL_TYPE_16450 : UDI_X_SERIAL_TYPE_8250;
	}
}

static void
bind_probe_done(u_rdata_t *rd)
{
	/* Fixed 16550-compatible port. Avoid destructive loopback and
	 * scratch probes. Limit TX bursts to the standard FIFO depth. */
	int t = rd->tegra ? UDI_X_SERIAL_TYPE_16550A : uart_type(rd);

	if (t < 0) {
		udi_debug_printf("uart: port %d: no UART answers (loopback MSR "
				 "0x%02x/0x%02x)\n", rd->index,
				 rd->mem[M_P_MSR1], rd->mem[M_P_MSR2]);
		/*
		 * The interrupt list still reads this port's IIR.  If that
		 * looks like a pending interrupt, it would claim the shared
		 * line for ever.
		 */
		if (!(rd->mem[M_P_IIR] & IIR_NOINT)) {
			bind_fail(rd->card, UDI_STAT_CANNOT_BIND);
			return;
		}
		/* the region leaves it alone: eng_kick needs mem */
		udi_mem_free(rd->mem);
		rd->mem = NULL;
		bind_next(rd->card);
		return;
	}
	rd->present = TRUE;
	rd->type = t;
	switch (t) {
	case UDI_X_SERIAL_TYPE_16750:
		rd->fifo = 64;
		rd->fcr = FCR_ENABLE | FCR_64 | FCR_TRIG8;
		break;
	case UDI_X_SERIAL_TYPE_16550A:
		rd->fifo = 16;
		rd->fcr = FCR_ENABLE | FCR_TRIG8;
		break;
	default:
		rd->fifo = 1;
		rd->fcr = 0;
		break;
	}
	rd->mcr = MCR_OUT2;
	rd->divisor = div9600(rd);
	rd->lcr = 0x03;
	udi_debug_printf("uart: port %d: %s, %u-byte transmit FIFO\n",
			 rd->index, type_name(t), rd->fifo);
	bind_next(rd->card);
}

static void
bind_intr_chan(udi_cb_t *gcb, udi_channel_t ch)
{
	u_rdata_t *rd = gcb->context;

	rd->intr_chan = ch;
	udi_cb_alloc(bind_intr_attach, gcb, U_CB_INTR,
		     UDI_GCB(rd->bind_cb)->channel);
}

static void
bind_intr_attach(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	u_rdata_t *rd = gcb->context;
	udi_intr_attach_cb_t *a = UDI_MCB(new_cb, udi_intr_attach_cb_t);

	new_cb->context = rd;
	a->interrupt_idx = 0;
	a->min_event_pend = 2;
	a->preprocessing_handle = rd->isr;
	udi_intr_attach_req(a);
}

static void
u_intr_attach_ack(udi_intr_attach_cb_t *cb, udi_status_t st)
{
	u_rdata_t *rd = UDI_GCB(cb)->context;

	udi_cb_free(UDI_GCB(cb));
	if (st != UDI_OK) {
		/* run polled: the tick services the chip */
		udi_debug_printf("uart: interrupt attach failed (%d): "
				 "polling\n", (int)st);
		udi_channel_close(rd->intr_chan);
		rd->intr_chan = UDI_NULL_CHANNEL;
		bind_event_cb(rd->active_cb, NULL);
		return;
	}
	rd->intr_attached = TRUE;
	/* the bridge owns the preprocessing handle now (unmaps it at
	   detach); after a failed attach it stays ours */
	rd->isr = UDI_NULL_PIO_HANDLE;
	rd->n_event = 0;
	udi_cb_alloc(bind_event_cb, rd->active_cb, U_CB_INTR_EVENT,
		     rd->intr_chan);
}

static void
bind_event_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	u_rdata_t *rd = gcb->context;
	udi_time_t t;

	if (new_cb != NULL) {
		new_cb->context = rd;
		udi_intr_event_rdy(UDI_MCB(new_cb, udi_intr_event_cb_t));
		if (++rd->n_event < U_N_EVENT) {
			udi_cb_alloc(bind_event_cb, gcb, U_CB_INTR_EVENT,
				     rd->intr_chan);
			return;
		}
	}
	t.seconds = 0;
	t.nanoseconds = U_TICK_MS * 1000000UL;
	rd->tick_on = TRUE;
	udi_timer_start_repeating(tick, rd->tick_gcb, t);
	rd->bound = TRUE;
	udi_channel_event_complete(UDI_MCB(rd->active_cb,
				   udi_channel_event_cb_t), UDI_OK);
	rd->active_cb = NULL;
}

static void
u_bus_unbind_ack(udi_bus_bind_cb_t *cb)
{
	u_rdata_t *rd = UDI_GCB(cb)->context;
	udi_mgmt_cb_t *m = rd->unbind_mgmt;

	udi_cb_free(UDI_GCB(cb));
	udi_debug_printf("uart: %d-port card unbound after %u interrupts\n",
			 rd->n_port, rd->n_intr);
	while (rd->n_port > 1) {
		rd->n_port--;
		if (rd->port[rd->n_port] != NULL)	/* a failed bind */
			udi_mem_free(rd->port[rd->n_port]);
		/* for a late event on the child's channel (port_of) */
		rd->port[rd->n_port] = NULL;
	}
	rd->unbind_mgmt = NULL;
	if (m != NULL)
		udi_devmgmt_ack(m, 0, UDI_OK);
}

static void
u_intr_detach_ack(udi_intr_detach_cb_t *cb)
{
	u_rdata_t *rd = UDI_GCB(cb)->context;

	udi_cb_free(UDI_GCB(cb));
	rd->intr_attached = FALSE;
	rd->detaching = FALSE;
	teardown_try(rd);
}

/* ---- management ------------------------------------------------------------------ */

static void
detach_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	u_rdata_t *rd = gcb->context;
	udi_intr_detach_cb_t *d = UDI_MCB(new_cb, udi_intr_detach_cb_t);

	new_cb->context = rd;
	d->interrupt_idx = 0;
	udi_intr_detach_req(d);
}

/* what bind made for one port */
static void
free_port(u_rdata_t *rd)
{
	if (rd->io_gcb != NULL)
		udi_cb_free(rd->io_gcb);
	if (rd->brk_gcb != NULL)
		udi_cb_free(rd->brk_gcb);
	if (rd->abort_timing)
		udi_timer_cancel(rd->abort_gcb);
	rd->abort_timing = FALSE;
	if (rd->abort_gcb != NULL)
		udi_cb_free(rd->abort_gcb);
	rd->io_gcb = rd->brk_gcb = rd->abort_gcb = NULL;
	if (rd->mem != NULL)
		udi_mem_free(rd->mem);
	rd->mem = NULL;
	udi_pio_unmap(rd->pio);
	rd->pio = UDI_NULL_PIO_HANDLE;
}

/*
 * UDI_DMGMT_UNBIND, also after a failed bind: the children gone and every
 * port idle, detach the interrupt (the bridge closes its channel and frees
 * the event cbs), free ours and unbind from the bridge; devmgmt_ack at
 * bus_unbind_ack, which also frees the ports' state, as callers up the
 * stack may still look at it.
 */
static void
teardown_try(u_rdata_t *rd)
{
	int i;

	if (rd->unbind_mgmt == NULL || rd->bind_cb == NULL)
		return;
	for (i = 0; i < rd->n_port; i++) {
		u_rdata_t *p = rd->port[i];

		if (p != NULL && (p->child != C_NONE || p->eng != E_IDLE ||
		    p->pending != 0))
			return;
	}
	if (rd->tick_on) {
		rd->tick_on = FALSE;
		udi_timer_cancel(rd->tick_gcb);
	}
	if (rd->detaching)
		return;
	if (rd->intr_attached) {
		/* the tick gcb is free now: it carries the allocation */
		rd->detaching = TRUE;
		udi_cb_alloc(detach_got, rd->tick_gcb, U_CB_DETACH,
			     UDI_GCB(rd->bind_cb)->channel);
		return;
	}
	if (rd->tick_gcb != NULL)
		udi_cb_free(rd->tick_gcb);
	rd->tick_gcb = NULL;
	for (i = 0; i < rd->n_port; i++)
		if (rd->port[i] != NULL)
			free_port(rd->port[i]);
	udi_pio_unmap(rd->isr);
	rd->isr = UDI_NULL_PIO_HANDLE;
	if (rd->lists != NULL) {
		/* after both unmaps (the bridge unmapped its isr copy at
		   detach): no handle refers to the lists any more */
		udi_mem_free(rd->lists);
		rd->lists = NULL;
	}
	rd->bound = FALSE;
	udi_bus_unbind_req(rd->bind_cb);
	rd->bind_cb = NULL;
}

static void
u_usage_ind(udi_usage_cb_t *cb, udi_ubit8_t level)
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
u_enumerate_req(udi_enumerate_cb_t *cb, udi_ubit8_t level)
{
	u_rdata_t *rd = UDI_GCB(cb)->context;
	udi_instance_attr_list_t *a = cb->attr_list;
	char locator[2] = "0";

	switch (level) {
	case UDI_ENUMERATE_START:
	case UDI_ENUMERATE_START_RESCAN:
		rd->enum_pos = 0;
		/* FALLTHROUGH */
	case UDI_ENUMERATE_NEXT:
		while (rd->bound && rd->enum_pos < rd->n_port) {
			u_rdata_t *p = rd->port[rd->enum_pos++];

			if (!p->present)
				continue;
			locator[0] = (char)('0' + p->index);
			attrstr(a++, "identifier", type_name(p->type));
			attrstr(a++, "address_locator", locator);
			cb->attr_valid_length = (udi_ubit8_t)(a - cb->attr_list);
			cb->child_ID = (udi_ubit32_t)p->index;
			udi_enumerate_ack(cb, UDI_ENUMERATE_OK, U_OPS_SER);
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

/* RESUME (or UNBIND while suspended): what SUSPEND stopped runs again */
static void
resume_timers(u_rdata_t *rd)
{
	udi_time_t t;
	int i;

	if (rd->tick_held) {
		rd->tick_held = FALSE;
		t.seconds = 0;
		t.nanoseconds = U_TICK_MS * 1000000UL;
		rd->tick_on = TRUE;
		udi_timer_start_repeating(tick, rd->tick_gcb, t);
	}
	for (i = 0; i < rd->n_port; i++) {
		u_rdata_t *p = rd->port[i];

		if (p == NULL || !p->drain_held)
			continue;
		p->drain_held = FALSE;
		if (p->k == K_DRAIN && p->cur != NULL && p->cur->arg != 0)
			brk_start(p, p->cur->arg);
		else if (p->k == K_BREAK_DRAIN)
			brk_start(p, UDI_X_SERIAL_BREAK_DRAIN_MS);
	}
}

/* a port's part of SUSPEND */
static void
port_suspend(u_rdata_t *rd)
{
	rd->suspended = TRUE;
	/* a DRAIN's bound starts over at RESUME (a BREAK's length runs on;
	   the break ends at RESUME) */
	if (rd->brk_timing && (rd->k == K_DRAIN || rd->k == K_BREAK_DRAIN)) {
		brk_stop(rd);
		rd->drain_held = TRUE;
	}
}

/* a port's part of RESUME */
static void
port_resume(u_rdata_t *rd)
{
	if (!rd->suspended)
		return;
	/* the chip may have lost everything: re-program the line from our
	   copy, FIFOs cleared */
	rd->suspended = FALSE;
	rd->line_fcr = (udi_ubit8_t)(rd->fcr | (rd->fifo > 1 ?
		FCR_CLR_RX | FCR_CLR_TX : 0));
	if (rd->child == C_BOUND) {
		rd->pending |= P_LINE;
		rd->pend_lost = TRUE;
	} else {
		rd->pending |= P_QUIET;
	}
	rd->svc_due = TRUE;
}

static void
u_devmgmt_req(udi_mgmt_cb_t *cb, udi_ubit8_t op, udi_ubit8_t parent_id)
{
	u_rdata_t *rd = UDI_GCB(cb)->context;
	int i;

	(void)parent_id;
	switch (op) {
	case UDI_DMGMT_SUSPEND:
		/* hold everything; ack once the access in flight is over */
		if (!rd->bound || rd->suspended) {
			udi_devmgmt_ack(cb, 0, UDI_OK);
			return;
		}
		/* nothing runs on until RESUME: the tick stops too */
		if (rd->tick_on) {
			rd->tick_on = FALSE;
			rd->tick_held = TRUE;
			udi_timer_cancel(rd->tick_gcb);
		}
		for (i = 0; i < rd->n_port; i++)
			if (rd->port[i]->present)
				port_suspend(rd->port[i]);
		rd->suspended = TRUE;		/* the card, port 0 or not */
		rd->suspend_mgmt = cb;
		suspend_try(rd);
		return;
	case UDI_DMGMT_RESUME:
		for (i = 0; i < rd->n_port; i++)
			if (rd->port[i] != NULL && rd->port[i]->present)
				port_resume(rd->port[i]);
		rd->suspended = FALSE;
		resume_timers(rd);
		udi_devmgmt_ack(cb, 0, UDI_OK);
		for (i = 0; i < rd->n_port; i++)
			if (rd->port[i] != NULL && rd->port[i]->present) {
				ctrl_next(rd->port[i]);
				eng_kick(rd->port[i]);
			}
		return;
	case UDI_DMGMT_UNBIND:
		break;
	default:
		udi_devmgmt_ack(cb, 0, UDI_OK);
		return;
	}
	if (rd->unbind_mgmt != NULL || rd->bind_cb == NULL) {
		udi_devmgmt_ack(cb, 0, UDI_OK);
		return;
	}
	for (i = 0; i < rd->n_port; i++)
		if (rd->port[i] != NULL)
			rd->port[i]->suspended = FALSE;
	resume_timers(rd);
	rd->unbind_mgmt = cb;
	teardown_try(rd);
}

static void
u_final_cleanup_req(udi_mgmt_cb_t *cb)
{
	udi_final_cleanup_ack(cb);
}

/* ---- init tables ------------------------------------------------------------------ */

static udi_mgmt_ops_t u_mgmt_ops = {
	u_usage_ind,
	u_enumerate_req,
	u_devmgmt_req,
	u_final_cleanup_req
};

static udi_bus_device_ops_t u_bus_ops = {
	u_bus_channel_event_ind,
	u_bus_bind_ack,
	u_bus_unbind_ack,
	u_intr_attach_ack,
	u_intr_detach_ack
};

static udi_intr_handler_ops_t u_intr_ops = {
	u_intr_channel_event_ind,
	u_intr_event_ind
};

static udi_x_serial_provider_ops_t u_ser_ops = {
	u_ser_channel_event_ind,
	u_ser_bind_req,
	u_ser_unbind_req,
	u_ser_ctrl_req,
	u_ser_tx_req,
	u_ser_rx_res,
	u_ser_info_req
};

static udi_ubit8_t u_flags[8] = { 0 };

static udi_primary_init_t u_primary_init = {
	&u_mgmt_ops,
	u_flags,
	0,
	2,			/* enumeration attrs */
	sizeof (u_rdata_t),
	0,
	0
};

static udi_ops_init_t u_ops_init_list[] = {
	{ U_OPS_BUS, U_META_BUS, UDI_BUS_DEVICE_OPS_NUM, 0,
	  (udi_ops_vector_t *)&u_bus_ops, u_flags },
	{ U_OPS_SER, U_META_SER, UDI_X_SERIAL_PROVIDER_OPS_NUM,
	  sizeof (u_chan_t), (udi_ops_vector_t *)&u_ser_ops, u_flags },
	{ U_OPS_IRQ, U_META_BUS, UDI_BUS_INTR_HANDLER_OPS_NUM, 0,
	  (udi_ops_vector_t *)&u_intr_ops, u_flags },
	{ 0 }
};

static udi_cb_init_t u_cb_init_list[] = {
	{ U_CB_BIND, U_META_BUS, UDI_BUS_BIND_CB_NUM, 0, 0, NULL },
	{ U_CB_GCB, 0, 0, 0, 0, NULL },
	{ U_CB_RX, U_META_SER, UDI_X_SERIAL_DATA_CB_NUM, 0, 0, NULL },
	{ U_CB_INTR, U_META_BUS, UDI_BUS_INTR_ATTACH_CB_NUM, 0, 0, NULL },
	{ U_CB_INTR_EVENT, U_META_BUS, UDI_BUS_INTR_EVENT_CB_NUM, 0, 0, NULL },
	{ U_CB_DETACH, U_META_BUS, UDI_BUS_INTR_DETACH_CB_NUM, 0, 0, NULL },
	{ 0 }
};

udi_init_t udi_init_info = {
	&u_primary_init,
	NULL,
	u_ops_init_list,
	u_cb_init_list,
	NULL,
	NULL
};
