/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_i801/i801.c -- UDI driver for the SMBus host controllers in
 * Intel's PIIX4 and ICH9 south bridges, a udi_gio provider with the shared
 * I2C operation (common/i2c/i2c_gio.h). See PROVENANCE.md. One region,
 * strict C90.
 *
 * Both chips have the same registers for the basic protocols. The software
 * loads address, command and data, sets START and waits until HOST_BUSY is
 * clear and a result bit is set. Block data goes through a 32-byte buffer
 * behind one register. The differences:
 *   - ICH9 has INTx. PIIX4 can only raise SMI or ISA interrupt 9, which
 *     belong to the firmware and ACPI, so the driver polls it.
 *   - ICH9 uses the block buffer only while AUX_E32B is set.
 *   - ICH9 can read a plain I2C stream. It stops after every byte until the
 *     software has taken it and acknowledged BYTE_DONE. LAST_BYTE has to be
 *     set before the last byte but one is acknowledged. An interrupt handler
 *     cannot know which byte that is, so these reads are polled.
 *   - ICH9 has a semaphore bit, INUSE, that reading the status register
 *     takes and writing a one gives back.
 *
 * A transfer that has started is never cut short except by the timeout: a
 * slave could be left with half a command. At unbind the client gets its
 * requests back at once and the driver waits for the wire.
 */

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_PCI_VERSION		0x101
#define UDI_GIO_VERSION		0x101
#include <udi.h>
#include <udi_physio.h>
#include <udi_pci.h>
#include "../common/i2c/i2c_gio.h"

#define META_BUS	1
#define META_GIO	2

#define OPS_BUS		1
#define OPS_GIO		2
#define OPS_INTR	3

#define CB_BUS_BIND	1
#define CB_INTR_ATTACH	2
#define CB_INTR_EVENT	3
#define CB_INTR_DETACH	4
#define CB_GCB		5

/* configuration space */
#define C_DEVICE_HI	0x03	/* upper byte of the device ID */
#define  ID_PIIX4	0x71
#define  ID_ICH9	0x29
#define C_HOSTC		0x40	/* ICH9 */
#define  HOSTC_ENABLE	0x01
#define  HOSTC_SMI	0x02	/* interrupts go to the firmware */
#define  HOSTC_I2C	0x04	/* block commands without a count byte */
#define C_SMBBA		0x90	/* PIIX4: I/O base, bit 0 always set */
#define C_SMBHSTCFG	0xD2	/* PIIX4: bit 0 as in HOSTC */
#define CONFIG_SIZE	0x100

/* I/O registers, a byte each */
#define R_STS		0x00
#define  STS_BUSY	0x01
#define  STS_DONE	0x02
#define  STS_DEV_ERR	0x04	/* no acknowledge, or a slave's timeout */
#define  STS_BUS_ERR	0x08	/* lost arbitration */
#define  STS_FAILED	0x10	/* after CNT_KILL */
#define  STS_ALERT	0x20	/* ICH9: the SMBALERT# pin */
#define  STS_INUSE	0x40	/* ICH9 */
#define  STS_BYTE_DONE	0x80	/* ICH9 */
#define  STS_ERRORS	(STS_DEV_ERR | STS_BUS_ERR | STS_FAILED)
#define  STS_GONE	0xFF	/* nobody decodes the port */
#define R_CNT		0x02
#define  CNT_INTREN	0x01
#define  CNT_KILL	0x02
#define  CNT_QUICK	0x00
#define  CNT_BYTE	0x04
#define  CNT_BYTE_DATA	0x08
#define  CNT_WORD_DATA	0x0C
#define  CNT_BLOCK	0x14
#define  CNT_I2C_READ	0x18	/* ICH9 */
#define  CNT_LAST_BYTE	0x20	/* ICH9 */
#define  CNT_START	0x40
#define R_CMD		0x03
#define R_ADD		0x04	/* address << 1 | read */
#define R_D0		0x05	/* data, or the block count */
#define R_D1		0x06	/* data, or the I2C read's first byte */
#define R_BLOCK		0x07
#define R_AUX		0x0D	/* ICH9 */
#define  AUX_E32B	0x02
#define REG_SIZE	0x10

/*
 * A transfer without a sign of life for this long is killed. The slowest
 * legal one, a block at 10 kHz, takes 33 ms, and a slave may stretch the
 * clock for 25 ms in all. A test builds the driver with 1 to see the
 * recovery.
 */
#ifndef I801_TIMEOUT_MS
#define I801_TIMEOUT_MS	200
#endif
#define POLL_MS		1

#define READ_MAX	256			/* of one I2C read: a small EEPROM */
#define MSG_BLOCK	(2 + I2C_GIO_BLOCK_MAX)	/* command, count, data */
#define EVENT_CBS	2

/* ---- PIO ------------------------------------------------------------------- */

/* words of the trans memory, then DATA_SIZE bytes of data */
#define M_STS		0	/* out */
#define M_CNT		1
#define M_CMD		2
#define M_ADD		3
#define M_D0		4	/* in and out */
#define M_D1		5	/* in and out */
#define M_AUX		6
#define M_CLEAR		7	/* status bits to reset */
#define M_ICH9		8	/* 0: no R_AUX */
#define M_N		9	/* bytes to move through R_BLOCK */
#define M_POS		10	/* offset in this memory for the next byte */
#define M_LEFT		11	/* bytes still to come in an I2C read */
#define M_LAST		12	/* R_CNT with CNT_LAST_BYTE */
#define M_CONFIG	13
#define M_WORDS		14
#define DATA_AT		(M_WORDS * 4)
#define DATA_SIZE	READ_MAX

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
#define ANDI(r, v)	{ UDI_PIO_AND_IMM + (r), B4, (v) }
#define LABEL(n)	{ UDI_PIO_LABEL, 0, (n) }
#define BR(n)		{ UDI_PIO_BRANCH, 0, (n) }
#define SKIPNZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_NZ }
#define SKIPZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_Z }
#define ENDI(v)		{ UDI_PIO_END_IMM, B2, (v) }
#define IN(r, reg)	IMM(r, 0), { UDI_PIO_IN + UDI_PIO_DIRECT + (r), B1, (reg) }
#define OUT(r, reg)	{ UDI_PIO_OUT + UDI_PIO_DIRECT + (r), B1, (reg) }
/* CPU register <- word, word <- CPU register. R6 is the address. */
#define LOAD(r, w)	IMM(R6, (w) * 4), { UDI_PIO_LOAD + UDI_PIO_MEM + R6, B4, (r) }
#define STORE(w, r)	IMM(R6, (w) * 4), { UDI_PIO_STORE + UDI_PIO_MEM + R6, B4, (r) }
/* device register <- word, word <- device register, through R1 */
#define PUT(reg, w)	LOAD(R1, w), OUT(R1, reg)
#define GET(w, reg)	IN(R1, reg), STORE(w, R1)
/* R3 bytes between R_BLOCK and memory at R2 */
#define MOVE(op)	{ (op), B1, UDI_PIO_REP_ARGS(UDI_PIO_MEM, R2, 1, R4, 0, R3) }

#define L_START		1	/* unless busy, reset the status and start */
#define L_CHECK		2	/* read the status, and I2C data as it comes */
#define L_RESULT	3
#define L_READ		4	/* M_N bytes from R_BLOCK */
#define L_KILL		5
#define L_RELEASE	6	/* leave the controller as others expect it */
#define L_LOOK		7	/* read the status and change nothing */

static udi_pio_trans_t reg_list[] = {
	LABEL(L_START),
	GET(M_STS, R_STS),
	ANDI(R1, STS_BUSY), SKIPNZ(R1), BR(10),
	BR(13),

	LABEL(L_LOOK),
	GET(M_STS, R_STS),
	LABEL(13),
	/* If INUSE was clear, this read has set it: give it back. */
	LOAD(R0, M_ICH9), SKIPNZ(R0), BR(14),
	LOAD(R1, M_STS), ANDI(R1, STS_INUSE), SKIPZ(R1), BR(14),
	IMM(R1, STS_INUSE), OUT(R1, R_STS),
	LABEL(14),
	ENDI(0),

	LABEL(10),
	PUT(R_STS, M_CLEAR),
	LOAD(R0, M_ICH9), SKIPNZ(R0), BR(11),
	PUT(R_AUX, M_AUX),
	LABEL(11),
	PUT(R_ADD, M_ADD),
	PUT(R_CMD, M_CMD),
	PUT(R_D0, M_D0),
	PUT(R_D1, M_D1),
	LOAD(R3, M_N), SKIPNZ(R3), BR(12),
	IN(R1, R_CNT),				/* rewinds the block buffer */
	IMM(R2, DATA_AT), IMM(R4, R_BLOCK), MOVE(UDI_PIO_REP_OUT_IND),
	LABEL(12),
	PUT(R_CNT, M_CNT),
	ENDI(0),

	LABEL(L_CHECK),
	LOAD(R2, M_POS), LOAD(R3, M_LEFT), IMM(R4, 1),
	LABEL(20),
	GET(M_STS, R_STS),
	SKIPNZ(R3), BR(29),
	/* With an error, or all bits because the ports are gone, no data. */
	ANDI(R1, STS_BYTE_DONE | STS_ERRORS),
	IMM(R5, STS_BYTE_DONE), { UDI_PIO_XOR + R5, B4, R1 },
	SKIPZ(R5), BR(29),
	IN(R1, R_BLOCK), { UDI_PIO_STORE + UDI_PIO_MEM + R2, B1, R1 },
	{ UDI_PIO_ADD_IMM + R2, B4, 1 }, { UDI_PIO_SUB + R3, B4, R4 },
	IMM(R5, 1), { UDI_PIO_XOR + R5, B4, R3 },
	SKIPZ(R5), BR(21),
	PUT(R_CNT, M_LAST),			/* one more: announce it */
	LABEL(21),
	IMM(R1, STS_BYTE_DONE), OUT(R1, R_STS),
	BR(20),
	LABEL(29),
	STORE(M_POS, R2), STORE(M_LEFT, R3),
	ENDI(0),

	LABEL(L_RESULT),
	GET(M_D0, R_D0), GET(M_D1, R_D1),
	ENDI(0),

	LABEL(L_READ),
	IN(R1, R_CNT),				/* rewinds the block buffer */
	LOAD(R2, M_POS), LOAD(R3, M_N), IMM(R4, R_BLOCK), MOVE(UDI_PIO_REP_IN_IND),
	ENDI(0),

	LABEL(L_KILL),
	IMM(R1, CNT_KILL), OUT(R1, R_CNT),
	ENDI(0),

	LABEL(L_RELEASE),
	IMM(R1, 0), OUT(R1, R_CNT),		/* KILL and INTREN off */
	LOAD(R0, M_ICH9), SKIPNZ(R0), BR(70),
	IMM(R1, 0), OUT(R1, R_AUX),
	LABEL(70),
	PUT(R_STS, M_CLEAR),
	ENDI(0)
};

#define L_PROBE		1
#define L_GET_ICH9	2
#define L_SET_ICH9	3
#define L_GET_PIIX4	4

static udi_pio_trans_t config_list[] = {
	LABEL(L_PROBE),
	GET(M_CONFIG, C_DEVICE_HI),
	ENDI(0),
	LABEL(L_GET_ICH9),
	GET(M_CONFIG, C_HOSTC),
	ENDI(0),
	LABEL(L_SET_ICH9),
	PUT(C_HOSTC, M_CONFIG),
	ENDI(0),
	LABEL(L_GET_PIIX4),
	/* both bits 0 */
	GET(M_CONFIG, C_SMBBA), IN(R0, C_SMBHSTCFG), { UDI_PIO_AND + R1, B4, R0 },
	STORE(M_CONFIG, R1),
	ENDI(0)
};

/*
 * Interrupt preprocessing on ICH9: reset the bits that raise INTx and pass
 * them on. While INTREN is clear the controller raises nothing and the bits
 * belong to the polling driver. BYTE_DONE should mean nothing with the block
 * buffer, but the 6300ESB datasheet also says that it is set and interrupts.
 */
static udi_pio_trans_t intr_list[] = {
	IMM(R0, UDI_INTR_NO_EVENT), IMM(R1, 0),		/* 0: arming */
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 },
	ENDI(0),
	LABEL(1), LABEL(2), LABEL(3),
	IN(R0, R_STS),
	IMM(R1, STS_GONE), { UDI_PIO_XOR + R1, B4, R0 },
	SKIPNZ(R1), BR(9),
	/* On a shared line this runs while others own the controller, or
	 * nobody. If INUSE was clear, this read has set it: give it back. */
	IMM(R1, STS_INUSE), { UDI_PIO_AND + R1, B4, R0 },
	SKIPZ(R1), BR(8),
	IMM(R1, STS_INUSE), OUT(R1, R_STS),
	LABEL(8),
	ANDI(R0, STS_ALERT | STS_ERRORS | STS_DONE | STS_BYTE_DONE),
	SKIPNZ(R0), BR(9),
	/* only now, as it rewinds the block buffer */
	IN(R1, R_CNT), ANDI(R1, CNT_INTREN),
	SKIPNZ(R1), BR(9),
	OUT(R0, R_STS),
	{ UDI_PIO_END, B2, R0 },
	LABEL(9),
	IMM(R0, UDI_INTR_UNCLAIMED), IMM(R1, 0),
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 },
	ENDI(0)
};

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))

/* ---- state ------------------------------------------------------------------- */

typedef struct {
	void		*rdata;		/* udi_child_chan_context_t */
	udi_ubit32_t	child_ID;
} chan_t;

/* the trans list that is running */
enum { IO_NONE, IO_PROBE, IO_CONFIG, IO_ENABLE, IO_LOOK, IO_START, IO_CHECK,
       IO_RESULT, IO_READ, IO_KILL, IO_RELEASE, IO_RESTORE };
/* what the controller is doing */
enum { HW_IDLE, HW_RUN, HW_KILLED, HW_SETTLE };
/* where the bytes to read come from */
enum { IN_NOTHING, IN_REGISTERS, IN_BLOCK, IN_STREAM };

typedef struct {
	udi_init_context_t init_context;

	udi_channel_event_cb_t *bound_cb;	/* until the bind completes */
	udi_cb_t	*bus_gcb;	/* the bus bind cb; NULL: not bound */
	udi_cb_t	*io_gcb, *timer_gcb;
	udi_dma_constraints_t constraints;
	udi_boolean_t	have_constraints;
	udi_pio_handle_t config, regs;
	udi_pio_handle_t intr_regs;	/* until the bridge takes it over */
	udi_ubit32_t	*mem;
	udi_buf_path_t	path;
	udi_boolean_t	have_path;
	udi_channel_t	intr_channel;
	udi_boolean_t	intr_attached;
	udi_ubit8_t	n_event_cbs;
	udi_boolean_t	running;

	udi_boolean_t	ich9;
	udi_ubit32_t	hostc;		/* ICH9: as found */
	udi_boolean_t	changed;	/* hostc has to be restored */
	udi_boolean_t	use_intr;

	int		io, hw;
	udi_boolean_t	timer_on;
	udi_boolean_t	event, expired;	/* reasons to look at the status */
	udi_boolean_t	interrupted;	/* during this transfer */
	udi_boolean_t	polled;		/* this transfer has no interrupt */
	udi_ubit32_t	flags;		/* status bits seen in this transfer */
	udi_ubit32_t	waited;		/* ms without progress */
	udi_ubit32_t	left;		/* M_LEFT the last time */

	udi_boolean_t	child_bound;
	udi_gio_xfer_cb_t *cur;
	int		source;		/* IN_xxx */
	udi_ubit32_t	n_out, n_in;	/* n_in: bytes for the client */
	udi_status_t	result;
	udi_boolean_t	copying;	/* cur is in udi_buf_write() */
	udi_gio_xfer_cb_t *q[I2C_GIO_QUEUE];
	udi_ubit8_t	q_head, q_n;

	udi_gio_bind_cb_t *child_unbind;	/* waits for copying */
	udi_mgmt_cb_t	*unbind;
	udi_ubit32_t	n_intr;
} rdata_t;

#define DATA(rd)	((udi_ubit8_t *)((rd)->mem + M_WORDS))

static void next(rdata_t *rd);
static void teardown(rdata_t *rd);
static void bind_step(rdata_t *rd, int was, udi_status_t st);

/* ---- requests ------------------------------------------------------------------ */

/* Answer the current request, if its client still waits for it. */
static void
answer(rdata_t *rd, udi_status_t st)
{
	udi_gio_xfer_cb_t *cb = rd->cur;

	rd->cur = NULL;
	if (cb == NULL)
		return;
	if (st == UDI_OK)
		udi_gio_xfer_ack(cb);
	else
		udi_gio_xfer_nak(cb, st);
}

static void
flush(rdata_t *rd, udi_status_t st)
{
	udi_gio_xfer_cb_t *cb;

	while (rd->q_n > 0) {
		cb = rd->q[rd->q_head];
		rd->q_head = (udi_ubit8_t)((rd->q_head + 1) % I2C_GIO_QUEUE);
		rd->q_n--;
		udi_gio_xfer_nak(cb, st);
	}
}

static void
copied(udi_cb_t *gcb, udi_buf_t *buf)
{
	rdata_t *rd = ((chan_t *)gcb->context)->rdata;
	udi_gio_bind_cb_t *u = rd->child_unbind;

	rd->copying = FALSE;
	rd->cur->data_buf = buf;
	answer(rd, u == NULL ? UDI_OK : UDI_STAT_TERMINATED);
	if (u != NULL) {
		rd->child_unbind = NULL;
		udi_gio_unbind_ack(u);
	}
	next(rd);
}

/*
 * Translate a request into register values. The controllers know a few SMBus
 * protocols, so the numbers of bytes decide which one puts the wanted bytes
 * on the wire.
 */
static udi_status_t
prepare(rdata_t *rd)
{
	udi_gio_xfer_cb_t *cb = rd->cur;
	udi_gio_rw_params_t *params = cb->tr_params;
	udi_ubit32_t size = cb->data_buf != NULL ?
			    (udi_ubit32_t)cb->data_buf->buf_size : 0;
	udi_ubit32_t out = params->offset_hi, in = size - out;
	udi_boolean_t counted = (params->offset_lo & I2C_GIO_COUNTED) != 0;
	udi_ubit32_t *m = rd->mem;
	udi_ubit8_t head[MSG_BLOCK];
	udi_ubit32_t protocol, read = in != 0;

	if (out > MSG_BLOCK)
		return UDI_STAT_NOT_SUPPORTED;
	head[0] = head[1] = head[2] = 0;
	if (out != 0)
		udi_buf_read(cb->data_buf, 0, out, head);
	rd->n_out = out;
	rd->n_in = in;
	rd->source = in != 0 ? IN_REGISTERS : IN_NOTHING;
	m[M_CMD] = head[0];
	m[M_D0] = head[1];
	m[M_D1] = head[2];
	m[M_AUX] = m[M_N] = m[M_LEFT] = 0;
	m[M_POS] = DATA_AT;

	if (counted) {
		if (out != 1)
			return UDI_STAT_NOT_SUPPORTED;
		protocol = CNT_BLOCK;
		rd->source = IN_BLOCK;
		m[M_AUX] = AUX_E32B;
	} else if (in == 0 && out <= 3) {
		protocol = out == 0 ? CNT_QUICK : out == 1 ? CNT_BYTE :
			   out == 2 ? CNT_BYTE_DATA : CNT_WORD_DATA;
	} else if (in == 0) {
		/* only the block protocol writes more, with its count */
		if (head[1] != out - 2)
			return UDI_STAT_NOT_SUPPORTED;
		protocol = CNT_BLOCK;
		m[M_AUX] = AUX_E32B;
		m[M_N] = out - 2;
		udi_memcpy(DATA(rd), head + 2, out - 2);
	} else if (out == 0 && in == 1) {
		protocol = CNT_BYTE;
	} else if (out == 1 && in <= 2) {
		protocol = in == 1 ? CNT_BYTE_DATA : CNT_WORD_DATA;
	} else if (out == 1 && in <= READ_MAX && rd->ich9) {
		protocol = CNT_I2C_READ;
		rd->source = IN_STREAM;
		read = 0;		/* the chip turns the bus around */
		m[M_D1] = head[0];
		m[M_LEFT] = in;
	} else
		return UDI_STAT_NOT_SUPPORTED;

	rd->polled = !rd->use_intr || rd->source == IN_STREAM;
	m[M_ADD] = (params->offset_lo & I2C_GIO_ADDR) << 1 | read;
	m[M_CNT] = protocol | CNT_START | (rd->polled ? 0 : CNT_INTREN);
	rd->left = m[M_LEFT];
	m[M_LAST] = protocol | CNT_LAST_BYTE;
	m[M_CLEAR] = STS_ERRORS | STS_DONE | (rd->ich9 ? STS_BYTE_DONE | STS_ALERT : 0);
	return UDI_OK;
}

/* ---- the engine ------------------------------------------------------------------ */

static void io_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st,
		    udi_ubit16_t result);

static void
io_on(rdata_t *rd, udi_pio_handle_t h, int what, udi_index_t label)
{
	udi_assert(rd->io == IO_NONE);
	rd->io = what;
	udi_pio_trans(io_done, rd->io_gcb, h, label, NULL, rd->mem);
}

static void
io(rdata_t *rd, int what, udi_index_t label)
{
	io_on(rd, rd->regs, what, label);
}

static void
check(rdata_t *rd)
{
	rd->event = rd->expired = FALSE;
	io(rd, IO_CHECK, L_CHECK);
}

static void transfer_over(rdata_t *rd);
static void finish(rdata_t *rd, udi_status_t st);

static void
expired(udi_cb_t *gcb)
{
	rdata_t *rd = gcb->context;

	rd->timer_on = FALSE;
	if (rd->hw == HW_KILLED) {
		finish(rd, rd->result);
		return;
	}
	if (rd->hw == HW_SETTLE) {
		transfer_over(rd);
		return;
	}
	rd->waited += rd->polled ? POLL_MS : I801_TIMEOUT_MS;
	rd->expired = TRUE;
	if (rd->io == IO_NONE)
		check(rd);
}

static void
start_timer(rdata_t *rd, udi_ubit32_t ms)
{
	udi_time_t t;

	t.seconds = 0;
	t.nanoseconds = ms * 1000000UL;
	rd->timer_on = TRUE;
	udi_timer_start(expired, rd->timer_gcb, t);
}

static void
stop_timer(rdata_t *rd)
{
	if (rd->timer_on)
		udi_timer_cancel(rd->timer_gcb);
	rd->timer_on = FALSE;
}

/* Start the next request if the controller and the driver are free. */
static void
next(rdata_t *rd)
{
	udi_status_t st;

	if (rd->unbind != NULL) {
		teardown(rd);
		return;
	}
	while (rd->running && rd->io == IO_NONE && rd->hw == HW_IDLE &&
	       !rd->copying && rd->cur == NULL && rd->q_n > 0) {
		rd->cur = rd->q[rd->q_head];
		rd->q_head = (udi_ubit8_t)((rd->q_head + 1) % I2C_GIO_QUEUE);
		rd->q_n--;
		st = prepare(rd);
		if (st != UDI_OK) {
			answer(rd, st);
			continue;
		}
		rd->event = rd->expired = rd->interrupted = FALSE;
		rd->flags = rd->waited = 0;
		rd->hw = HW_RUN;
		io(rd, IO_START, L_START);
	}
}

/* The controller is ready for the next transfer. */
static void
transfer_over(rdata_t *rd)
{
	rd->hw = HW_IDLE;
	if (rd->cur == NULL || rd->result != UDI_OK || rd->source == IN_NOTHING) {
		answer(rd, rd->result);
		next(rd);
		return;
	}
	rd->copying = TRUE;
	/* A counted read shortens the buffer. This may call back before it
	 * returns: nothing after it. */
	udi_buf_write(copied, UDI_GCB(rd->cur), DATA(rd), rd->n_in,
		      rd->cur->data_buf, rd->n_out,
		      rd->cur->data_buf->buf_size - rd->n_out, rd->path);
}

static void
finish(rdata_t *rd, udi_status_t st)
{
	stop_timer(rd);
	rd->result = st;
	rd->mem[M_CLEAR] = STS_ERRORS | STS_DONE |
			   (rd->ich9 ? STS_BYTE_DONE | STS_INUSE : 0);
	io(rd, IO_RELEASE, L_RELEASE);
}

/* Stop the transfer. This also resets the block buffer. */
static void
kill_transfer(rdata_t *rd, udi_status_t st)
{
	stop_timer(rd);
	rd->result = st;
	rd->hw = HW_KILLED;
	io(rd, IO_KILL, L_KILL);
}

/* L_CHECK has read the status. */
static void
checked(rdata_t *rd)
{
	udi_ubit32_t sts = rd->mem[M_STS];
	udi_ubit32_t left = rd->mem[M_LEFT];

	if (sts == STS_GONE) {
		udi_debug_printf("udi_i801: the registers are gone\n");
		finish(rd, UDI_STAT_HW_PROBLEM);
		return;
	}
	rd->flags |= sts;
	if (!(sts & STS_BUSY) && (rd->flags & (STS_ERRORS | STS_DONE))) {
		if (!rd->polled && !rd->interrupted)
			udi_debug_printf("udi_i801: finished without an interrupt\n");
		if (rd->flags & STS_BUS_ERR)
			finish(rd, UDI_STAT_ABORTED);
		else if (rd->flags & STS_DEV_ERR)
			finish(rd, UDI_STAT_NOT_RESPONDING);
		else if (rd->flags & STS_FAILED)
			finish(rd, UDI_STAT_HW_PROBLEM);
		else if (rd->source != IN_STREAM)
			io(rd, IO_RESULT, L_RESULT);
		else if (left == 1) {
			/* QEMU ends an I2C read without BYTE_DONE for the
			 * last byte. Hardware sets it before STS_DONE. */
			rd->mem[M_N] = 1;
			io(rd, IO_READ, L_READ);
		} else
			finish(rd, left == 0 ? UDI_OK : UDI_STAT_HW_PROBLEM);
		return;
	}
	if (rd->left != left) {
		rd->left = left;			/* progress */
		rd->waited = 0;
	}
	if (rd->interrupted && !rd->polled) {
		/* It has interrupted but has yet to become idle. */
		stop_timer(rd);
		rd->polled = TRUE;
	}
	if (rd->timer_on)
		return;
	if (rd->waited >= I801_TIMEOUT_MS) {
		udi_debug_printf("udi_i801: transfer to %02x timed out, status %02x\n",
				 (unsigned)(rd->mem[M_ADD] >> 1), (unsigned)sts);
		kill_transfer(rd, UDI_STAT_TIMEOUT);
		return;
	}
	start_timer(rd, POLL_MS);
}

/* Collect what the slave has sent. */
static void
got_result(rdata_t *rd)
{
	udi_ubit32_t n = rd->mem[M_D0];

	if (rd->source == IN_BLOCK) {
		if (n == 0 || n > I2C_GIO_BLOCK_MAX) {
			udi_debug_printf("udi_i801: block of %u bytes from %02x\n",
					 (unsigned)n, (unsigned)(rd->mem[M_ADD] >> 1));
			kill_transfer(rd, UDI_STAT_DATA_ERROR);
			return;
		}
		rd->n_in = 1 + n;
		DATA(rd)[0] = (udi_ubit8_t)n;
		rd->mem[M_POS] = DATA_AT + 1;
		rd->mem[M_N] = n;
		io(rd, IO_READ, L_READ);
		return;
	}
	if (rd->source == IN_REGISTERS) {
		DATA(rd)[0] = (udi_ubit8_t)n;
		DATA(rd)[1] = (udi_ubit8_t)rd->mem[M_D1];
	}
	finish(rd, UDI_OK);
}

static void
io_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	rdata_t *rd = gcb->context;
	udi_ubit32_t sts;
	int was = rd->io;

	(void)buf;
	(void)result;
	rd->io = IO_NONE;
	switch (was) {
	case IO_START:
		sts = rd->mem[M_STS];
		if (st != UDI_OK || (sts & STS_BUSY)) {
			/* Not ours to touch: the firmware may be using it. */
			if (sts == STS_GONE)
				udi_debug_printf("udi_i801: the registers are gone\n");
			else
				udi_debug_printf("udi_i801: controller busy, status %02x\n",
						 (unsigned)sts);
			rd->hw = HW_IDLE;
			answer(rd, st != UDI_OK || sts == STS_GONE ?
				   UDI_STAT_HW_PROBLEM : UDI_STAT_BUSY);
			next(rd);
			return;
		}
		if (rd->event)		/* it was that quick */
			check(rd);
		else
			start_timer(rd, rd->polled ? POLL_MS : I801_TIMEOUT_MS);
		return;
	case IO_CHECK:
		checked(rd);
		/* another interrupt or the timer may have come meanwhile */
		if (rd->hw == HW_RUN && rd->io == IO_NONE &&
		    (rd->event || rd->expired))
			check(rd);
		return;
	case IO_RESULT:
		got_result(rd);
		return;
	case IO_READ:
		finish(rd, UDI_OK);
		return;
	case IO_KILL:
		start_timer(rd, POLL_MS);
		return;
	case IO_RELEASE:
		if (rd->hw == HW_RUN && !rd->polled && !rd->interrupted) {
			/* Its interrupt may still be on the way. It must not
			 * count for the next transfer. */
			rd->hw = HW_SETTLE;
			start_timer(rd, POLL_MS);
			return;
		}
		transfer_over(rd);
		return;
	case IO_RESTORE:
		rd->changed = FALSE;
		teardown(rd);
		return;
	default:
		bind_step(rd, was, st);
		return;
	}
}

/* ---- interrupts ---------------------------------------------------------------------- */

static void
intr_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

static void
intr_event_ind(udi_intr_event_cb_t *cb, udi_ubit8_t flags)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_ubit32_t sts = cb->intr_result & (STS_ERRORS | STS_DONE);

	(void)flags;
	udi_intr_event_rdy(cb);
	if (sts == 0 || rd->hw != HW_RUN)	/* only SMBALERT#, or too late */
		return;
	rd->n_intr++;
	rd->flags |= sts;
	rd->event = rd->interrupted = TRUE;
	if (rd->io == IO_NONE)
		check(rd);
}

/* ---- bind, in the order of the functions ------------------------------------------------ */

static void
bind_fail(rdata_t *rd, const char *why, udi_status_t st)
{
	udi_channel_event_cb_t *cb = rd->bound_cb;

	/* The management agent unbinds next, which releases everything. */
	udi_debug_printf("udi_i801: bind failed: %s\n", why);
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
	rd->config = rd->regs = rd->intr_regs = UDI_NULL_PIO_HANDLE;
	rd->intr_channel = UDI_NULL_CHANNEL;
	udi_bus_bind_req(UDI_MCB(cb->params.parent_bound.bind_cb, udi_bus_bind_cb_t));
}

static void
config_mapped(udi_cb_t *gcb, udi_pio_handle_t h)
{
	rdata_t *rd = gcb->context;

	if (UDI_HANDLE_IS_NULL(h, udi_pio_handle_t)) {
		bind_fail(rd, "no configuration space", UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	rd->config = h;
	io_on(rd, rd->config, IO_PROBE, L_PROBE);
}

static void
got_mem(udi_cb_t *gcb, void *mem)
{
	rdata_t *rd = gcb->context;

	rd->mem = mem;
	udi_pio_map(config_mapped, gcb, UDI_PCI_CONFIG_SPACE, 0, CONFIG_SIZE,
		    config_list, NELEM(config_list),
		    UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER, 0, 0);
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
	udi_mem_alloc(got_mem, gcb, DATA_AT + DATA_SIZE, UDI_MEM_MOVABLE);
}

static void
bus_bind_ack(udi_bus_bind_cb_t *cb, udi_dma_constraints_t constraints,
	     udi_ubit8_t endianness, udi_status_t st)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	(void)endianness;
	if (st != UDI_OK) {
		udi_cb_free(UDI_GCB(cb));	/* an unbind will not see it */
		bind_fail(rd, "no bus", st);
		return;
	}
	rd->bus_gcb = UDI_GCB(cb);
	rd->constraints = constraints;
	rd->have_constraints = TRUE;
	udi_cb_alloc(got_gcb, rd->bus_gcb, CB_GCB, UDI_NULL_CHANNEL);
}

static void
regs_mapped(udi_cb_t *gcb, udi_pio_handle_t h)
{
	rdata_t *rd = gcb->context;

	if (UDI_HANDLE_IS_NULL(h, udi_pio_handle_t)) {
		bind_fail(rd, "no registers", UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	rd->regs = h;
	io(rd, IO_LOOK, L_LOOK);
}

static void
map_regs(rdata_t *rd)
{
	udi_pio_map(regs_mapped, rd->bus_gcb, UDI_PCI_BAR_4, 0, REG_SIZE, reg_list,
		    NELEM(reg_list), UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER, 0, 0);
}

static void
bind_done(rdata_t *rd)
{
	udi_channel_event_cb_t *cb = rd->bound_cb;

	udi_debug_printf("udi_i801: %s, %s\n", rd->ich9 ? "ICH9" : "PIIX4",
			 rd->use_intr ? "interrupts" : "polled");
	rd->running = TRUE;
	rd->bound_cb = NULL;
	udi_channel_event_complete(cb, UDI_OK);
}

static void
got_path(udi_cb_t *gcb, udi_buf_path_t path)
{
	rdata_t *rd = gcb->context;

	rd->path = path;
	rd->have_path = TRUE;
	bind_done(rd);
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
	udi_buf_path_alloc(got_path, gcb);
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
	rd->intr_regs = UDI_NULL_PIO_HANDLE;	/* the bridge's now */
	udi_cb_alloc(got_event_cb, rd->bus_gcb, CB_INTR_EVENT, rd->intr_channel);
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

	if (UDI_HANDLE_IS_NULL(h, udi_pio_handle_t)) {
		bind_fail(rd, "no registers", UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	rd->intr_regs = h;
	udi_channel_spawn(got_intr_channel, gcb, gcb->channel, 0, OPS_INTR, rd);
}

/* A trans list of the bind has ended. */
static void
bind_step(rdata_t *rd, int was, udi_status_t st)
{
	udi_ubit32_t value = rd->mem[M_CONFIG];

	if (st != UDI_OK) {
		bind_fail(rd, "access failed", UDI_STAT_CANNOT_BIND);
		return;
	}
	switch (was) {
	case IO_PROBE:
		rd->ich9 = value == ID_ICH9;
		rd->mem[M_ICH9] = rd->ich9;
		if (!rd->ich9 && value != ID_PIIX4) {
			bind_fail(rd, "not a PIIX4 or ICH9", UDI_STAT_CANNOT_BIND);
			return;
		}
		io_on(rd, rd->config, IO_CONFIG, rd->ich9 ? L_GET_ICH9 : L_GET_PIIX4);
		return;
	case IO_CONFIG:
		if (!(value & HOSTC_ENABLE) && !rd->ich9) {
			/* only the firmware knows a free address */
			bind_fail(rd, "not set up by the firmware",
				  UDI_STAT_CANNOT_BIND);
			return;
		}
		if (!rd->ich9) {
			map_regs(rd);
			return;
		}
		rd->hostc = value;
		rd->use_intr = !(value & HOSTC_SMI);
		rd->changed = TRUE;
		rd->mem[M_CONFIG] = (value | HOSTC_ENABLE) & ~(udi_ubit32_t)HOSTC_I2C;
		io_on(rd, rd->config, IO_ENABLE, L_SET_ICH9);
		return;
	case IO_ENABLE:
		map_regs(rd);
		return;
	default:				/* IO_LOOK */
		if (rd->mem[M_STS] == STS_GONE) {
			bind_fail(rd, "no controller at its address",
				  UDI_STAT_CANNOT_BIND);
			return;
		}
		if (rd->use_intr)
			udi_pio_map(intr_mapped, rd->bus_gcb, UDI_PCI_BAR_4, 0,
				    REG_SIZE, intr_list, NELEM(intr_list),
				    UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER, 0, 0);
		else
			udi_buf_path_alloc(got_path, rd->bus_gcb);
		return;
	}
}

/* ---- unbind ---------------------------------------------------------------------------------- */

static void
got_detach(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	udi_intr_detach_cb_t *d = UDI_MCB(new_cb, udi_intr_detach_cb_t);

	new_cb->context = gcb->context;
	d->interrupt_idx = 0;
	udi_intr_detach_req(d);
}

static void
intr_detach_ack(udi_intr_detach_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	udi_cb_free(UDI_GCB(cb));
	rd->intr_attached = FALSE;
	teardown(rd);
}

/* Called whenever something ends while an unbind waits. */
static void
teardown(rdata_t *rd)
{
	/* A transfer always ends: the timeout sees to that. */
	if (rd->io != IO_NONE || rd->copying || rd->hw != HW_IDLE)
		return;
	rd->running = FALSE;
	if (rd->intr_attached) {
		udi_cb_alloc(got_detach, rd->io_gcb, CB_INTR_DETACH,
			     rd->bus_gcb->channel);
		return;
	}
	if (rd->changed) {
		rd->mem[M_CONFIG] = rd->hostc;
		io_on(rd, rd->config, IO_RESTORE, L_SET_ICH9);
		return;
	}
	udi_bus_unbind_req(UDI_MCB(rd->bus_gcb, udi_bus_bind_cb_t));
}

static void
bus_unbind_ack(udi_bus_bind_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_mgmt_cb_t *mgmt = rd->unbind;

	/* The environment closes only bind channels by itself. */
	if (!UDI_HANDLE_IS_NULL(rd->intr_channel, udi_channel_t))
		udi_channel_close(rd->intr_channel);
	if (rd->have_path)
		udi_buf_path_free(rd->path);
	udi_pio_unmap(rd->config);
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
	udi_cb_free(UDI_GCB(cb));
	rd->bus_gcb = NULL;
	rd->unbind = NULL;
	udi_debug_printf("udi_i801: unbound after %u interrupts\n",
			 (unsigned)rd->n_intr);
	udi_devmgmt_ack(mgmt, 0, UDI_OK);
}

/* ---- udi_gio provider -------------------------------------------------------------------------- */

static void
gio_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

static udi_ubit32_t
longest(rdata_t *rd)
{
	return rd->ich9 ? 1 + READ_MAX : MSG_BLOCK;
}

static void
gio_bind_req(udi_gio_bind_cb_t *cb)
{
	rdata_t *rd = ((chan_t *)UDI_GCB(cb)->context)->rdata;

	if (!rd->running || rd->child_bound || rd->unbind != NULL) {
		udi_gio_bind_ack(cb, 0, 0, UDI_STAT_CANNOT_BIND);
		return;
	}
	rd->child_bound = TRUE;
	udi_gio_bind_ack(cb, longest(rd), 0, UDI_OK);
}

static void
gio_unbind_req(udi_gio_bind_cb_t *cb)
{
	rdata_t *rd = ((chan_t *)UDI_GCB(cb)->context)->rdata;

	rd->child_bound = FALSE;
	flush(rd, UDI_STAT_TERMINATED);
	if (rd->copying) {
		rd->child_unbind = cb;		/* copied() ends both */
		return;
	}
	answer(rd, UDI_STAT_TERMINATED);
	udi_gio_unbind_ack(cb);
}

static void
gio_xfer_req(udi_gio_xfer_cb_t *cb)
{
	rdata_t *rd = ((chan_t *)UDI_GCB(cb)->context)->rdata;
	udi_gio_rw_params_t *params = cb->tr_params;
	udi_size_t len = cb->data_buf != NULL ? cb->data_buf->buf_size : 0;
	udi_status_t st = UDI_OK;

	if (cb->op != I2C_GIO_OP_XFER)
		st = UDI_STAT_NOT_SUPPORTED;
	else if ((params->offset_lo & ~(I2C_GIO_ADDR | I2C_GIO_COUNTED)) != 0 ||
		 len > longest(rd) || params->offset_hi > len ||
		 ((params->offset_lo & I2C_GIO_COUNTED) &&
		  len - params->offset_hi != 1 + I2C_GIO_BLOCK_MAX))
		st = UDI_STAT_NOT_UNDERSTOOD;
	else if (!rd->child_bound)
		st = UDI_STAT_TERMINATED;
	else if (rd->q_n == I2C_GIO_QUEUE)
		st = UDI_STAT_BUSY;
	if (st != UDI_OK) {
		udi_gio_xfer_nak(cb, st);
		return;
	}
	rd->q[(rd->q_head + rd->q_n) % I2C_GIO_QUEUE] = cb;
	rd->q_n++;
	next(rd);
}

/* ---- management -------------------------------------------------------------------------------- */

static void
usage_ind(udi_usage_cb_t *cb, udi_ubit8_t level)
{
	(void)level;
	udi_usage_res(cb);
}

static void
enumerate_req(udi_enumerate_cb_t *cb, udi_ubit8_t level)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_instance_attr_list_t *a = cb->attr_list;

	switch (level) {
	case UDI_ENUMERATE_START:
	case UDI_ENUMERATE_START_RESCAN:
		if (!rd->running)
			break;
		udi_strcpy(a[0].attr_name, "gio_type");
		udi_strcpy((char *)a[0].attr_value, I2C_GIO_TYPE);
		a[0].attr_length = sizeof I2C_GIO_TYPE;
		a[0].attr_type = UDI_ATTR_STRING;
		udi_strcpy(a[1].attr_name, "address_locator");
		udi_strcpy((char *)a[1].attr_value, "0");
		a[1].attr_length = 2;
		a[1].attr_type = UDI_ATTR_STRING;
		cb->attr_valid_length = 2;
		cb->child_ID = 0;
		udi_enumerate_ack(cb, UDI_ENUMERATE_OK, OPS_GIO);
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
	teardown(rd);
}

static void
final_cleanup_req(udi_mgmt_cb_t *cb)
{
	udi_final_cleanup_ack(cb);
}

/* ---- init tables ------------------------------------------------------------------------------- */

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
static udi_gio_provider_ops_t gio_ops = {
	gio_channel_event_ind, gio_bind_req, gio_unbind_req, gio_xfer_req,
	udi_gio_event_res_unused
};

static const udi_ubit8_t op_flags[8] = { 0 };

static udi_primary_init_t primary_init = {
	&mgmt_ops, op_flags, 0, 2, sizeof (rdata_t), 0, 0
};
static udi_ops_init_t ops_init_list[] = {
	{ OPS_BUS, META_BUS, UDI_BUS_DEVICE_OPS_NUM, 0,
	  (udi_ops_vector_t *)&bus_ops, op_flags },
	{ OPS_GIO, META_GIO, UDI_GIO_PROVIDER_OPS_NUM, sizeof (chan_t),
	  (udi_ops_vector_t *)&gio_ops, op_flags },
	{ OPS_INTR, META_BUS, UDI_BUS_INTR_HANDLER_OPS_NUM, 0,
	  (udi_ops_vector_t *)&intr_ops, op_flags },
	{ 0 }
};
static udi_cb_init_t cb_init_list[] = {
	{ CB_BUS_BIND, META_BUS, UDI_BUS_BIND_CB_NUM, 0, 0, NULL },
	{ CB_INTR_ATTACH, META_BUS, UDI_BUS_INTR_ATTACH_CB_NUM, 0, 0, NULL },
	{ CB_INTR_EVENT, META_BUS, UDI_BUS_INTR_EVENT_CB_NUM, 0, 0, NULL },
	{ CB_INTR_DETACH, META_BUS, UDI_BUS_INTR_DETACH_CB_NUM, 0, 0, NULL },
	{ 0 }
};
static udi_gcb_init_t gcb_init_list[] = {
	{ CB_GCB, 0 },
	{ 0 }
};

udi_init_t udi_init_info = {
	&primary_init, NULL, ops_init_list, cb_init_list, gcb_init_list, NULL
};
