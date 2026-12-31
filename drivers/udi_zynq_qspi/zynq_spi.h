/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_zynq_qspi/zynq_spi.h -- what the parts of the driver share.
 *
 * zynq_spi.c has everything that does not depend on the controller: binding,
 * the udi_gio children, their queues and holds, timers and copying. It gives
 * one request at a time to spips.c, gqspi.c or ospi.c. These build a script of
 * register accesses, run it, wait for the interrupt and look at the result, as
 * a chain of step_t functions that ends in zq_finish() or zq_fail().
 */
#ifndef ZYNQ_SPI_H
#define ZYNQ_SPI_H

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_GIO_VERSION		0x101
#include <udi.h>
#include <udi_physio.h>
#include "../common/spi/spi_command_gio.h"

#define MAX_CS		4
#define XFER_MAX	65536UL
#define DMA_SIZE	16384UL
#define MAX_SAVED	12
#define COMPAT_SIZE	64
#define COMMAND_MAX	(1 + 4 + 256)	/* a page program */
#define ALL_ONES	0xFFFFFFFFUL
#define STRIKES		6	/* looks of the timer before we give up */
#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))

/* ---- the trans memory, in 32-bit words ---------------------------------------- */

#define SCRIPT_MAX	48
#define M_COUNT		0
#define M_SCRIPT	1			/* (what, value) pairs */
#define M_OFFSET	(M_SCRIPT + 2 * SCRIPT_MAX)	/* in the window */
#define M_WORDS		(M_OFFSET + 1)
#define M_DATA		(M_OFFSET + 2)
#define DATA_WORDS	256
#define MEM_SIZE	((M_DATA + DATA_WORDS) * 4)

/* What an entry of a script does. The low 16 bits are the register. */
#define DO_WRITE	0x00000UL	/* value */
#define DO_READ		0x10000UL	/* into value */
#define DO_FIFO_OUT	0x20000UL	/* value words from M_DATA on */
#define DO_FIFO_IN	0x30000UL
#define DO_DRAIN	0x40000UL	/* spips.c: read RXD while it has data,
					 * value times at most */
#define DO_BANK		0x50000UL	/* ospi.c: bytes of the STIG's memory
					 * bank, into M_DATA, one in each word.
					 * Value is how many */

/* ---- macros for trans lists ------------------------------------------------------ */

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
#define IMM(r, v)	{ UDI_PIO_LOAD_IMM + (r), B2, (v) }
#define ADDI(r, v)	{ UDI_PIO_ADD_IMM + (r), B4, (v) }
#define ANDI(r, v)	{ UDI_PIO_AND_IMM + (r), B4, (v) }
#define AND(rd, rs)	{ UDI_PIO_AND + (rd), B4, (rs) }
#define OR(rd, rs)	{ UDI_PIO_OR + (rd), B4, (rs) }
#define XOR(rd, rs)	{ UDI_PIO_XOR + (rd), B4, (rs) }
#define SHR(r, n)	{ UDI_PIO_SHIFT_RIGHT + (r), B4, (n) }
#define MOV(rd, rs)	{ UDI_PIO_STORE + UDI_PIO_DIRECT + (rd), B4, (rs) }
#define LABEL(n)	{ UDI_PIO_LABEL, 0, (n) }
#define BR(n)		{ UDI_PIO_BRANCH, 0, (n) }
#define SKIPNZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_NZ }
#define SKIPZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_Z }
#define ENDI(v)		{ UDI_PIO_END_IMM, B2, (v) }
#define IN(r, reg)	{ UDI_PIO_IN + UDI_PIO_DIRECT + (r), B4, (reg) }
#define OUT(r, reg)	{ UDI_PIO_OUT + UDI_PIO_DIRECT + (r), B4, (reg) }
/* CPU register <- memory at the address in ra, and back */
#define LDM(ra, r)	{ UDI_PIO_LOAD + UDI_PIO_MEM + (ra), B4, (r) }
#define STM(ra, r)	{ UDI_PIO_STORE + UDI_PIO_MEM + (ra), B4, (r) }
#define LOAD(r, w)	IMM(R6, (w) * 4), LDM(R6, r)
/* R3 words between the memory at R1 and the registers at rp */
#define REP(op, rp, stride) \
	{ (op), B4, UDI_PIO_REP_ARGS(UDI_PIO_MEM, R1, 1, rp, (stride), R3) }

/* Interrupt preprocessing starts with the arming at label 0, and ends at
 * label 9 if the interrupt is not ours. */
#define INTR_BEGIN \
	IMM(R0, UDI_INTR_NO_EVENT), IMM(R1, 0), \
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 }, \
	ENDI(0), \
	LABEL(1), LABEL(2), LABEL(3)
#define INTR_END \
	LABEL(9), \
	IMM(R0, UDI_INTR_UNCLAIMED), IMM(R1, 0), \
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 }, \
	ENDI(0)

/* The DMA engine that some of the controllers have for data to memory. These
 * are offsets from its first register. */
#define DMA_ADDR	0x00
#define DMA_SIZE_REG	0x04		/* starts it */
#define DMA_CTRL	0x0C
#define DMA_INT		0x14		/* write 1 to clear */
#define  DMA_INT_DONE	0x02
#define  DMA_INT_ERRORS	0x9CUL		/* overflow, two timeouts, bus error */
#define  DMA_INT_ALL	0xFF
#define DMA_INT_EN	0x18
#define DMA_INT_DIS	0x1C
#define DMA_INT_MASK	0x20		/* a bit is set if the interrupt is off */
#define DMA_ADDR_HIGH	0x28

/* ---- state ----------------------------------------------------------------------- */

typedef struct rdata rdata_t;
typedef void step_t(rdata_t *rd);

/* A kind of controller */
typedef struct {
	const char	*compatible;
	udi_ubit32_t	flags;		/* K_xxx */
	udi_ubit32_t	min_window;
	udi_ubit32_t	can;		/* SPI_LIM_FLAGS, without F_FLASH */
	udi_ubit8_t	max_cs;
	udi_ubit16_t	reg_size;
	udi_ubit16_t	min_div, max_div;	/* the clock's */
	udi_ubit32_t	max_hz;
	udi_ubit16_t	id_reg;
	udi_ubit32_t	id_mask, id;
	const udi_ubit16_t *saved;	/* registers to read at bind */
	udi_ubit8_t	n_saved;
	udi_pio_trans_t	*intr_list;
	udi_ubit16_t	intr_size;
	/* Refuse what the common part cannot know about. Nothing reaches the
	 * bus yet. May be NULL */
	udi_status_t	(*check)(rdata_t *rd);
	/* Do the request, see "the request" below. Ends in zq_finish() */
	step_t		*start;
	/* Stop everything and make all chip selects idle, then call
	 * rd->after_reset. If rd->final, leave the registers for others */
	step_t		*reset;
} kind_t;

#define K_FLASH_OPS	0x01	/* SEND and RECEIVE */
#define K_DMA		0x02
#define K_WINDOW	0x04	/* uses register set 1, and where it is */
#define K_LINEAR_DIV	0x08	/* the clock's divisor is any even number, not
				 * a power of two */
#define K_MUX		0x10	/* may have register set 2, see ospi.c */
#define K_NO_WINDOW	0x20	/* works without it, but not READ_FLASH */

extern const kind_t zq_spi, zq_qspi, zq_gqspi, zq_ospi;

typedef struct {
	udi_ubit32_t	max_hz;		/* 0: unknown */
	char		compatible[COMPAT_SIZE];
	udi_ubit8_t	compat_len;	/* 0: unknown */
	udi_boolean_t	bound;
	udi_gio_xfer_cb_t *q[SPI_GIO_QUEUE];
	udi_ubit8_t	q_head, q_n;
} cs_t;

struct rdata {
	udi_init_context_t init_context;

	const kind_t	*kind;
	udi_channel_event_cb_t *bound_cb;	/* until the bind completes */
	udi_cb_t	*bus_gcb;	/* the bus bind cb; NULL: not bound */
	udi_cb_t	*io_gcb, *timer_gcb;
	udi_dma_constraints_t constraints;
	udi_boolean_t	have_constraints;
	udi_dma_handle_t dma_handle;
	udi_boolean_t	have_dma;
	udi_ubit8_t	*dma_mem;
	udi_ubit32_t	dma_address;
	udi_pio_handle_t regs, window, mux;
	udi_pio_handle_t intr_regs;	/* until the interrupt is attached */
	udi_ubit32_t	*mem;
	udi_buf_path_t	path;
	udi_boolean_t	have_path;
	udi_channel_t	intr_channel;
	udi_boolean_t	intr_attached;
	udi_ubit8_t	n_event_cbs;
	udi_boolean_t	touched, running;

	int		attr;		/* A_xxx */
	udi_ubit32_t	attr_n;
	udi_ubit32_t	attr_value[COMPAT_SIZE / 4];
	char		attr_name[32];

	udi_ubit32_t	clock;
	udi_ubit32_t	window_size;
	udi_boolean_t	has_window;
	udi_boolean_t	has_mux;
	udi_ubit32_t	saved_mux;
	udi_ubit32_t	trigger;	/* ospi.c: the window's address */
	udi_ubit32_t	n_cs;
	cs_t		cs[MAX_CS];
	udi_ubit32_t	saved[MAX_SAVED];

	int		hw;		/* HW_xxx */
	udi_boolean_t	busy;		/* a trans list or DMA sync runs */
	step_t		*then;		/* what follows */
	udi_boolean_t	timer_on;
	step_t		*look;		/* what it calls */
	step_t		*waits_for;	/* the look of zq_wait() */
	udi_boolean_t	delaying;	/* no interrupt ends this */
	udi_boolean_t	event;		/* the interrupt came already */
	udi_ubit16_t	event_bits;	/* its result */
	udi_ubit32_t	wait_us, strikes;
	step_t		*after_reset;
	udi_boolean_t	final;

	/* the request */
	udi_gio_xfer_cb_t *cur;
	udi_gio_op_t	op;
	udi_ubit32_t	cur_cs;		/* also the last one served */
	udi_boolean_t	active;		/* a request, or stopping it */
	udi_boolean_t	stopping;	/* in kind->reset() */
	udi_boolean_t	cancel;		/* cur is gone, stop its transfer */
	udi_boolean_t	dma_runs;	/* but not before this ends */
	udi_boolean_t	copying;	/* cur is in udi_buf_write() */
	step_t		*after_copy;
	udi_boolean_t	was_held;	/* no settings, no chip select */
	udi_boolean_t	keep;		/* leave the chip select active */
	udi_boolean_t	no_cs;
	udi_boolean_t	send, receive;	/* data_buf goes out, comes back */
	udi_ubit32_t	mode;		/* SPI_GIO_CPHA and CPOL */
	udi_ubit32_t	div, hz;
	udi_ubit32_t	flash_at, flash_how;	/* READ_FLASH */
	udi_ubit32_t	len, done, part;	/* bytes, part: this step */

	udi_boolean_t	held;		/* cur_cs has the bus */
	udi_ubit32_t	held_lo, held_hz;	/* with these settings */
	udi_status_t	result;
	udi_ubit8_t	bytes[DATA_WORDS * 4];

	/* the controllers' own */
	udi_ubit32_t	config;		/* of this request */
	udi_ubit32_t	words;		/* in the FIFO */
	udi_boolean_t	selected, flash_sent, by_dma;	/* gqspi.c */
	udi_ubit8_t	command[COMMAND_MAX];		/* ospi.c */
	udi_ubit32_t	command_len;
	int		way;
	udi_ubit32_t	n_address, skip;
	udi_boolean_t	no_dma;		/* it has failed before */
	udi_boolean_t	waited;		/* for this data */

	udi_gio_bind_cb_t *child_unbind;	/* waits for copying */
	udi_mgmt_cb_t	*unbind;
	udi_ubit32_t	n_intr, n_dma;
};

/* Scripts */
void zq_script(rdata_t *rd);
void zq_do(rdata_t *rd, udi_ubit32_t what, udi_ubit32_t value);
void zq_run(rdata_t *rd, step_t *then);
/* The same with rd->mux, whose only register is 0 */
void zq_run_mux(rdata_t *rd, step_t *then);
#define WRITE(rd, reg, v)	zq_do(rd, DO_WRITE | (reg), v)
#define READ(rd, reg)		zq_do(rd, DO_READ | (reg), 0)
/* What the nth entry of the last script read */
#define GOT(rd, n)		((rd)->mem[M_SCRIPT + 2 * (n) + 1])
/* M_WORDS words of the window, from M_OFFSET on or all to M_OFFSET */
void zq_window_in(rdata_t *rd, step_t *then);
void zq_window_out(rdata_t *rd, step_t *then);
/* All from M_OFFSET */
void zq_window_fifo(rdata_t *rd, step_t *then);

/* Call look at the interrupt, or when bytes should long have been through. If
 * it is not over yet, look calls zq_look_again(), until that gives up. */
void zq_wait(rdata_t *rd, udi_ubit32_t bytes, step_t *look);
void zq_look_again(rdata_t *rd);
void zq_delay(rdata_t *rd, udi_ubit32_t us, step_t *then);

/* The next n bytes of the client's data, into bytes[] and M_DATA */
void zq_fetch(rdata_t *rd, udi_ubit32_t n);
/* n bytes for the client, if it wants any. Then n more are done */
void zq_store(rdata_t *rd, udi_ubit8_t *from, udi_ubit32_t n, step_t *then);
/* Make DMA data visible */
void zq_sync(rdata_t *rd, step_t *then);

void zq_finish(rdata_t *rd);
void zq_fail(rdata_t *rd, udi_status_t st, const char *why);

#endif
