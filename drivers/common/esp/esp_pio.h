/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/common/esp/esp_pio.h -- the 53C9x registers and the PIO trans lists
 * that the core (esp.c) runs. A front end includes this once. It defines
 * these first, each a sequence of trans list elements separated by commas:
 *
 *   ESP_REG(n)     the PIO offset of chip register n (an expression)
 *   ESP_MHZ        the chip's clock input
 *   FE_CHIP_INIT   load the registers that only this chip version has
 *   FE_DMA_STOP    stop the DMA engine, whatever it does
 *   FE_DMA_SETUP   load address ESP_M_ADDR, length ESP_M_COUNT and direction
 *                  ESP_M_IN (1: to memory), with the engine stopped
 *   FE_DMA_GO      start it. The chip already has its command
 *   FE_DMA_END     after the chip's interrupt: get everything it received into
 *                  memory and stop the engine. Leave the number of bytes that
 *                  the engine did not move in ESP_M_LEFT and its error bits,
 *                  or 0, in ESP_M_DMA. R2 holds the chip's transfer counter
 *
 * With ESP_ENGINE_LIST defined it leaves the FE_DMA_ ones out: another list does
 * that work (esp.h).
 *
 * They may use R0 to R6 and labels from 32 on. R4 keeps its value from
 * FE_DMA_SETUP to FE_DMA_GO. The two lists are then
 *
 *   static udi_pio_trans_t regs[] = { ESP_PIO_REGS };
 *   static udi_pio_trans_t intr[] = { ESP_PIO_INTR };
 */
#ifndef ESP_PIO_H
#define ESP_PIO_H

/* ---- registers ------------------------------------------------------------ */

#define ESP_TCL		0x0		/* transfer counter, low byte */
#define ESP_TCM		0x1
#define ESP_FIFO	0x2
#define ESP_CMD		0x3
#define ESP_STAT	0x4		/* read */
#define ESP_DESTID	0x4		/* write */
#define ESP_INTR	0x5		/* read: also clears it and ESP_STAT */
#define ESP_TIMEOUT	0x5		/* write */
#define ESP_FFLAGS	0x7		/* read: bytes in the FIFO, bits 0-4 */
#define ESP_CFG1	0x8
#define ESP_CLOCK	0x9		/* write */
#define ESP_CFG2	0xB
#define ESP_CFG3	0xC
#define ESP_CFG4	0xD
#define ESP_TCH		0xE		/* with ESP_CFG2_FE, else reserved */

/* commands */
#define ESP_C_NOP	0x00
#define ESP_C_FLUSH	0x01		/* empty the FIFO */
#define ESP_C_RESET	0x02
#define ESP_C_BUSRESET	0x03
#define ESP_C_XFER	0x10		/* transfer information */
#define ESP_C_COMPLETE	0x11		/* receive status and message */
#define ESP_C_ACCEPT	0x12		/* release ACK after a message */
#define ESP_C_SELECT	0x42		/* with ATN: 1 message byte, then the CDB */
#define ESP_C_DMA	0x80

/* ESP_STAT */
#define ESP_S_PHASE	0x07
#define ESP_S_PARITY	0x20
#define ESP_S_GROSS	0x40
#define ESP_S_INT	0x80

/* ESP_INTR */
#define ESP_I_DONE	0x08		/* function complete */
#define ESP_I_SERVICE	0x10		/* the target wants another phase */
#define ESP_I_DISC	0x20		/* bus free, or nobody was selected */
#define ESP_I_ILLEGAL	0x40
#define ESP_I_RESET	0x80		/* the SCSI bus was reset */

#define ESP_CFG1_PARITY	0x10		/* check it */
#define ESP_CFG1_NORST	0x40		/* no interrupt after a bus reset */
#define ESP_CFG2_FE	0x40		/* features: 24-bit counter, latched phase */

#define ESP_OWN_ID	7

/* The clock factor is the clock in units of 5 MHz, rounded up, modulo 8. The
 * selection timeout counts units of 8192 * factor clocks: here 250 ms. */
#define ESP_FACTOR	((ESP_MHZ + 4) / 5)
#define ESP_SELTIME	((250000UL * ESP_MHZ + 8192UL * ESP_FACTOR - 1) / \
			 (8192UL * ESP_FACTOR))

/* ---- the memory block of the trans lists, in 32-bit words ----------------- */

#define ESP_M_CMD	0		/* in */
#define ESP_M_TARGET	1
#define ESP_M_COUNT	2
#define ESP_M_ADDR	3
#define ESP_M_IN	4
#define ESP_M_TC	5		/* out */
#define ESP_M_FIFO	6		/* bytes left in the FIFO */
#define ESP_M_ODD	7		/* the one byte that ESP_M_FIFO counts */
#define ESP_M_LEFT	8
#define ESP_M_DMA	9
#define ESP_M_STATUS	10
#define ESP_M_MESSAGE	11
#define ESP_M_ID	12
#define ESP_M_CFG1	13
#define ESP_M_MORE	14		/* ESP_E_MOVE has to run again */
#define ESP_M_WORDS	16		/* even, for what follows it */

/* ---- entry points: no start label above 7 ----------------------------------- */

#define ESP_L_INIT	0	/* stop everything, reset and set up the chip */
#define ESP_L_COMMAND	1	/* a chip command without data */
#define ESP_L_SELECT	2	/* name the target, go on: */
#define ESP_L_XFER	3	/* flush the FIFO, DMA of the CDB or of data */
#define ESP_L_RESULT	4	/* what the last DMA did */
#define ESP_L_COMPLETE	5	/* fetch status and message ... */
#define ESP_L_STATUS	6	/* ... read them */
#define ESP_L_QUIET	7	/* off the bus, no interrupts any more */

/* ---- elements ------------------------------------------------------------------ */

#define P_IMM(r, v)	{ UDI_PIO_LOAD_IMM + (r), UDI_PIO_2BYTE, (v) }
#define P_NOP		P_IMM(UDI_PIO_R0, 0)
#define P_AND(r, v)	{ UDI_PIO_AND_IMM + (r), UDI_PIO_4BYTE, (v) }
#define P_OR(r, v)	{ UDI_PIO_OR_IMM + (r), UDI_PIO_4BYTE, (v) }
#define P_ORR(r, r2)	{ UDI_PIO_OR + (r), UDI_PIO_4BYTE, (r2) }
#define P_SHL(r, n)	{ UDI_PIO_SHIFT_LEFT + (r), UDI_PIO_4BYTE, (n) }
#define P_DEC(r)	{ UDI_PIO_ADD_IMM + (r), UDI_PIO_4BYTE, 0xFFFF }
#define P_SKIPZ(r)	{ UDI_PIO_CSKIP + (r), UDI_PIO_4BYTE, UDI_PIO_Z }
#define P_SKIPNZ(r)	{ UDI_PIO_CSKIP + (r), UDI_PIO_4BYTE, UDI_PIO_NZ }
#define P_LABEL(n)	{ UDI_PIO_LABEL, 0, (n) }
#define P_BR(n)		{ UDI_PIO_BRANCH, 0, (n) }
#define P_USEC(n)	{ UDI_PIO_DELAY, 0, (n) }
#define P_END(v)	{ UDI_PIO_END_IMM, UDI_PIO_2BYTE, (v) }
/* register r from and to word w of the memory block */
#define P_LOAD(r, w)	P_IMM(UDI_PIO_R6, (w) * 4), \
	{ UDI_PIO_LOAD + UDI_PIO_MEM + UDI_PIO_R6, UDI_PIO_4BYTE, (r) }
#define P_STORE(w, r)	P_IMM(UDI_PIO_R6, (w) * 4), \
	{ UDI_PIO_STORE + UDI_PIO_MEM + UDI_PIO_R6, UDI_PIO_4BYTE, (r) }
/* chip registers */
#define P_IN(r, reg)	{ UDI_PIO_IN + UDI_PIO_DIRECT + (r), UDI_PIO_1BYTE, ESP_REG(reg) }
#define P_OUT(reg, r)	{ UDI_PIO_OUT + UDI_PIO_DIRECT + (r), UDI_PIO_1BYTE, ESP_REG(reg) }
#define P_SET(reg, v)	P_IMM(UDI_PIO_R0, (v)), P_OUT(reg, UDI_PIO_R0)

#ifdef ESP_ENGINE_LIST
#define FE_DMA_STOP	P_NOP
#define FE_DMA_SETUP	P_NOP
#define FE_DMA_GO	P_NOP
#define FE_DMA_END	P_NOP
#endif

/* After a reset the chip wants a NOP first. */
#define ESP_CHIP_RESET \
	P_SET(ESP_CMD, ESP_C_RESET), P_USEC(10), P_SET(ESP_CMD, ESP_C_NOP), \
	P_SET(ESP_CLOCK, ESP_FACTOR & 7)

/* Before each transfer the FIFO is flushed: a target need not have taken all of
 * the CDB, or of the data before, and the rest would mix with the new data.
 *
 * ESP_TCH reads as the chip's ID between a reset with a DMA NOP and the first
 * write. Transfers here fit into 16 bits, so it is 0 from then on. */
#define ESP_PIO_REGS \
	FE_DMA_STOP, \
	ESP_CHIP_RESET, \
	P_SET(ESP_CFG2, ESP_CFG2_FE), \
	P_SET(ESP_CMD, ESP_C_NOP | ESP_C_DMA), \
	P_IN(UDI_PIO_R1, ESP_TCH), P_STORE(ESP_M_ID, UDI_PIO_R1), \
	P_SET(ESP_TCH, 0), \
	P_SET(ESP_CFG1, ESP_CFG1_PARITY | ESP_OWN_ID), \
	P_SET(ESP_TIMEOUT, ESP_SELTIME), \
	FE_CHIP_INIT, \
	P_IN(UDI_PIO_R1, ESP_CFG1), P_STORE(ESP_M_CFG1, UDI_PIO_R1), \
	P_END(0), \
	\
	P_LABEL(ESP_L_COMMAND), \
	P_LOAD(UDI_PIO_R0, ESP_M_CMD), P_OUT(ESP_CMD, UDI_PIO_R0), \
	P_END(0), \
	\
	P_LABEL(ESP_L_SELECT), \
	P_LOAD(UDI_PIO_R0, ESP_M_TARGET), P_OUT(ESP_DESTID, UDI_PIO_R0), \
	P_LABEL(ESP_L_XFER), \
	P_SET(ESP_CMD, ESP_C_FLUSH), \
	FE_DMA_SETUP, \
	P_LOAD(UDI_PIO_R0, ESP_M_COUNT), P_OUT(ESP_TCL, UDI_PIO_R0), \
	{ UDI_PIO_SHIFT_RIGHT + UDI_PIO_R0, UDI_PIO_4BYTE, 8 }, \
	P_OUT(ESP_TCM, UDI_PIO_R0), \
	P_LOAD(UDI_PIO_R0, ESP_M_CMD), P_OUT(ESP_CMD, UDI_PIO_R0), \
	FE_DMA_GO, \
	P_END(0), \
	\
	P_LABEL(ESP_L_RESULT), \
	P_IN(UDI_PIO_R2, ESP_TCM), P_SHL(UDI_PIO_R2, 8), \
	P_IN(UDI_PIO_R0, ESP_TCL), P_ORR(UDI_PIO_R2, UDI_PIO_R0), \
	P_STORE(ESP_M_TC, UDI_PIO_R2), \
	FE_DMA_END, \
	P_IN(UDI_PIO_R1, ESP_FFLAGS), P_AND(UDI_PIO_R1, 0x1F), \
	P_STORE(ESP_M_FIFO, UDI_PIO_R1), \
	/* an odd last byte does not leave the FIFO by DMA */ \
	P_LOAD(UDI_PIO_R0, ESP_M_IN), P_SKIPNZ(UDI_PIO_R0), P_BR(20), \
	P_SKIPNZ(UDI_PIO_R1), P_BR(20), \
	P_IN(UDI_PIO_R0, ESP_FIFO), P_STORE(ESP_M_ODD, UDI_PIO_R0), \
	P_LABEL(20), \
	P_END(0), \
	\
	P_LABEL(ESP_L_COMPLETE), \
	P_SET(ESP_CMD, ESP_C_FLUSH), \
	P_SET(ESP_CMD, ESP_C_COMPLETE), \
	P_END(0), \
	\
	P_LABEL(ESP_L_STATUS), \
	P_IN(UDI_PIO_R0, ESP_FFLAGS), P_AND(UDI_PIO_R0, 0x1F), \
	P_STORE(ESP_M_FIFO, UDI_PIO_R0), \
	P_IN(UDI_PIO_R0, ESP_FIFO), P_STORE(ESP_M_STATUS, UDI_PIO_R0), \
	P_IN(UDI_PIO_R0, ESP_FIFO), P_STORE(ESP_M_MESSAGE, UDI_PIO_R0), \
	P_END(0), \
	\
	P_LABEL(ESP_L_QUIET), \
	FE_DMA_STOP, \
	ESP_CHIP_RESET, \
	P_SET(ESP_CFG1, ESP_CFG1_NORST | ESP_OWN_ID), \
	P_SET(ESP_CMD, ESP_C_BUSRESET), \
	P_IN(UDI_PIO_R0, ESP_INTR), \
	P_END(0)

/* Interrupt preprocessing. The result is ESP_STAT << 8 | ESP_INTR, in this
 * order: reading ESP_INTR clears both. Nothing pending: not ours. The oldest
 * chips do not have ESP_S_INT. */
#define ESP_PIO_INTR \
	P_IMM(UDI_PIO_R0, UDI_INTR_NO_EVENT), P_IMM(UDI_PIO_R1, 0), /* arming */ \
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + UDI_PIO_R1, UDI_PIO_1BYTE, UDI_PIO_R0 }, \
	P_END(0), \
	P_LABEL(1), P_LABEL(2), P_LABEL(3), \
	P_IN(UDI_PIO_R2, ESP_STAT), \
	P_IMM(UDI_PIO_R0, 0), P_ORR(UDI_PIO_R0, UDI_PIO_R2), \
	P_AND(UDI_PIO_R0, ESP_S_INT), \
	P_SKIPNZ(UDI_PIO_R0), P_BR(9), \
	P_IN(UDI_PIO_R1, ESP_INTR), \
	P_SHL(UDI_PIO_R2, 8), P_ORR(UDI_PIO_R2, UDI_PIO_R1), \
	{ UDI_PIO_END, UDI_PIO_2BYTE, UDI_PIO_R2 }, \
	P_LABEL(9), \
	P_IMM(UDI_PIO_R0, UDI_INTR_UNCLAIMED), P_IMM(UDI_PIO_R1, 0), \
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + UDI_PIO_R1, UDI_PIO_1BYTE, UDI_PIO_R0 }, \
	P_END(0)

#endif /* ESP_PIO_H */
