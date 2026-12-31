/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * An SD card slot whose card is on an SPI bus, as a udi_x_mmc provider.
 *
 * Parent: the chip select of an SPI controller, ../common/spi/spi_gio.h.
 * Child:  one slot (mmc_kind "slot"). drivers/udi_sdmmc drives the card.
 *
 * udi_x_mmc describes the native SD bus. In SPI mode a card takes nearly the
 * same commands, and frames answers and data in another way. This driver
 * translates, so that the driver of the card does not have to know:
 *
 * - CMD0 goes out until the card says that it is idle, now in SPI mode.
 * - The answer to ACMD41 lacks the OCR. CMD58 reads it when the card is ready.
 *   The card then gets to check CRCs too, which SPI mode leaves off.
 * - CID and CSD come as a block of data and are returned as an R2.
 * - There is no relative address and nothing to select. CMD3 and CMD7 are
 *   answered here.
 * - The short answers R1 and R2 are converted to the card status.
 * - A command that the card calls illegal gets UDI_X_MMC_STAT_CMD_TIMEOUT: on
 *   the native bus it would not answer.
 * - Several blocks end with CMD12 when read and with a token when written.
 *
 * go() runs one step after another, so that callbacks that come at once do not
 * nest. A command that needs more than one transfer holds the chip select.
 */
#ifndef UDI_VERSION
#define UDI_VERSION		0x101
#endif
#ifndef UDI_GIO_VERSION
#define UDI_GIO_VERSION		0x101
#endif
#ifndef UDI_X_MMC_VERSION
#define UDI_X_MMC_VERSION	0x091
#endif
#include <udi.h>
#include <udi_x_mmc.h>
#include "../common/spi/spi_gio.h"
#include "spisd.h"

#define META_GIO	1
#define META_MMC	2
#define OPS_GIO		1
#define OPS_MMC		2
#define CB_BIND		1
#define CB_XFER		2

#define BLOCK_MAX	512U
#define BLOCKS_MAX	64U
#define XFER_MAX	2048U		/* bytes in one transfer */
#define QD		4		/* cmd_reqs accepted (max_req) */
#define QLEN		8		/* these and ios_reqs */
#define F_MAX		25000000UL	/* default speed */
#define F_IDENT		400000UL	/* until the card is ready */
#define POWER_BYTES	10U		/* 80 clocks. The card needs 74 */
#define IDLE_TRIES	10		/* CMD0, 1 ms apart */
#define POLL_BYTES	16U
#define POLLS_NOW	8U		/* without a pause */
#define READ_MS		1000UL
#define WRITE_MS	3000UL
#define RCA		1UL		/* what the client is told */

/* Enough to end what a transfer that was cut short left behind: the rest of a
 * command, its response, a block in either direction and the answer to it. */
#define FLUSH_BYTES	544U
/* A block to write: a gap, the token, the CRC, the answer and some busy. */
#define FRAME_EXTRA	12U

typedef struct sp sp_t;
typedef void sp_fn_t(sp_t *sp);

enum { CHILD_NONE, CHILD_BOUND, CHILD_UNBINDING };

/* What an earlier command may have left the card doing */
enum { CLEAN, FLUSH, READING, WRITING };

typedef struct {
	udi_x_mmc_cmd_cb_t *cmd;	/* one of these */
	udi_x_mmc_ios_cb_t *ios;
} req_t;

struct sp {
	udi_init_context_t init;

	/* the parent and management */
	udi_channel_event_cb_t *bound_cb;	/* until the bind is settled */
	udi_gio_bind_cb_t *bind_cb;
	int		gio_bound, gone;
	udi_gio_xfer_cb_t *x;		/* for transfers, buffers and timers */
	udi_buf_path_t	path;
	udi_mgmt_cb_t	*mgmt;
	int		enumerated;
	udi_ubit32_t	f_min, f_max;

	/* the engine */
	sp_fn_t		*next, *after;
	int		running;
	udi_ubit8_t	*tx, *rx;	/* XFER_MAX. tx is all ones between transfers */
	udi_buf_t	*buf;		/* NULL while the controller has it */
	udi_gio_op_t	op;
	udi_ubit32_t	size, flags;
	udi_status_t	io;		/* of the last transfer */

	/* one command on the bus */
	sp_fn_t		*sent;
	udi_ubit8_t	sent_op;
	unsigned	r_size;		/* of its response */
	udi_ubit8_t	r1;		/* R1_NONE: there was none */
	udi_ubit8_t	r_more[4];
	udi_ubit32_t	pos;		/* what rx has after it */

	/* waiting while the card is busy */
	sp_fn_t		*waited;
	udi_ubit32_t	wait_flags;
	udi_ubit32_t	left;		/* ms */
	unsigned	polls;
	udi_status_t	wait;		/* the result */

	/* the slot */
	int		child;
	udi_x_mmc_info_cb_t *unbind_cb;
	udi_ubit32_t	slot_gen;
	int		power;
	udi_ubit32_t	hz;
	int		ready;		/* the card has left the idle state */
	int		selected;
	int		crc_on;
	udi_ubit32_t	rca;
	int		dirty;
	req_t		queue[QLEN];
	unsigned	q_head, q_count, n_cmds;

	/* the request */
	int		busy;
	req_t		cur;
	udi_status_t	status;		/* the first error */
	udi_ubit32_t	data_ms;
	int		tries;
	int		reg;		/* the block is a register for resp */
	int		multiple;
	udi_ubit32_t	blksz, blocks;
	udi_ubit32_t	n;		/* blocks seen */
	udi_ubit32_t	done;		/* good ones before the first error */
	int		in_block, rejected;
	udi_ubit32_t	got;
	udi_ubit8_t	block[BLOCK_MAX + 2];	/* with its CRC */
};

static void next_request(sp_t *sp);

/* ---- the engine --------------------------------------------------------- */

static void
go(sp_t *sp, sp_fn_t *fn)
{
	sp->next = fn;
	if (sp->running)
		return;
	sp->running = 1;
	while ((fn = sp->next) != NULL) {
		sp->next = NULL;
		fn(sp);
	}
	sp->running = 0;
}

static udi_ubit32_t
least(udi_ubit32_t a, udi_ubit32_t b)
{
	return a < b ? a : b;
}

static void
transfer_done(udi_gio_xfer_cb_t *cb, udi_status_t status)
{
	sp_t *sp = UDI_GCB(cb)->context;

	sp->buf = cb->data_buf;
	cb->data_buf = NULL;
	if (status == UDI_STAT_NOT_RESPONDING)
		sp->gone = 1;
	else if (status != UDI_OK || sp->buf == NULL || sp->buf->buf_size != sp->size)
		status = UDI_STAT_HW_PROBLEM;	/* the others mean something else to our client */
	if (status == UDI_OK)
		udi_buf_read(sp->buf, 0, sp->size, sp->rx);
	udi_memset(sp->tx, 0xff, sp->size);
	sp->io = status;
	go(sp, sp->after);
}

static void
gio_xfer_ack(udi_gio_xfer_cb_t *cb)
{
	transfer_done(cb, UDI_OK);
}

static void
gio_xfer_nak(udi_gio_xfer_cb_t *cb, udi_status_t status)
{
	transfer_done(cb, status != UDI_OK ? status : UDI_STAT_HW_PROBLEM);
}

static void
got_buffer(udi_cb_t *gcb, udi_buf_t *buf)
{
	sp_t *sp = gcb->context;
	udi_gio_rw_params_t *params = sp->x->tr_params;

	sp->x->op = sp->op;
	sp->x->data_buf = buf;
	params->offset_lo = sp->flags;
	params->offset_hi = sp->hz;
	udi_gio_xfer_req(sp->x);
}

static void
request(sp_t *sp, udi_gio_op_t op, udi_ubit32_t size, udi_ubit32_t flags, sp_fn_t *then)
{
	udi_buf_t *buf = sp->buf;

	sp->op = op;
	sp->size = size;
	sp->flags = flags;
	sp->after = then;
	sp->buf = NULL;
	udi_buf_write(got_buffer, UDI_GCB(sp->x), sp->tx, size, buf, 0,
		      buf != NULL ? buf->buf_size : 0, sp->path);
}

/* Send so many bytes of tx. What arrives is in rx. An error ends a hold. */
static void
transfer(sp_t *sp, udi_ubit32_t size, udi_ubit32_t flags, sp_fn_t *then)
{
	request(sp, SPI_GIO_OP_XFER, size, flags, then);
}

static void
timer_expired(udi_cb_t *gcb)
{
	sp_t *sp = gcb->context;

	go(sp, sp->after);
}

static void
pause(sp_t *sp, udi_ubit32_t ms, sp_fn_t *then)
{
	udi_time_t t;

	t.seconds = 0;
	t.nanoseconds = ms * 1000000UL;
	sp->after = then;
	udi_timer_start(timer_expired, UDI_GCB(sp->x), t);
}

/* ---- checksums ---------------------------------------------------------- */

static udi_ubit8_t
crc7(const udi_ubit8_t *p, unsigned n)
{
	unsigned crc = 0;
	int i;

	while (n-- > 0) {
		crc ^= *p++;
		for (i = 0; i < 8; i++)
			crc = crc & 0x80 ? (crc << 1 ^ 0x12) & 0xff : crc << 1;
	}
	return (udi_ubit8_t)crc;	/* in bits 7 to 1 */
}

/* CCITT, x^16 + x^12 + x^5 + 1. Over data with its CRC it is 0. */
static udi_ubit16_t
crc16(const udi_ubit8_t *p, udi_ubit32_t n)
{
	udi_ubit32_t crc = 0;

	while (n-- > 0) {
		crc = (crc >> 8 | crc << 8) & 0xffff;
		crc ^= *p++;
		crc ^= (crc & 0xff) >> 4;
		crc ^= crc << 12 & 0xffff;
		crc ^= (crc & 0xff) << 5;
	}
	return (udi_ubit16_t)crc;
}

/* ---- one command on the bus --------------------------------------------- */

static void
command_sent(sp_t *sp)
{
	unsigned i, at = 7, k;

	sp->r1 = R1_NONE;
	sp->pos = sp->size;
	if (sp->io == UDI_OK) {
		/* What follows CMD12 may still be data. */
		if (sp->sent_op == CMD_STOP)
			at++;
		for (i = at; i <= at + MAX_NCR && sp->rx[i] & 0x80; i++)
			;
		if (i <= at + MAX_NCR) {
			sp->r1 = sp->rx[i++];
			for (k = 0; k + 1 < sp->r_size; k++)
				sp->r_more[k] = sp->rx[i++];
			sp->pos = i;
		}
	}
	go(sp, sp->sent);
}

/*
 * Send a command and clock until its response must be there: r_size bytes, the
 * first of which goes to r1. At least one byte follows it, which shows whether
 * the card is busy.
 */
static void
command(sp_t *sp, unsigned op, udi_ubit32_t arg, unsigned r_size, udi_ubit32_t flags,
	sp_fn_t *then)
{
	udi_ubit8_t *p = sp->tx + 1;

	p[0] = (udi_ubit8_t)(0x40 | op);
	p[1] = (udi_ubit8_t)(arg >> 24);
	p[2] = (udi_ubit8_t)(arg >> 16);
	p[3] = (udi_ubit8_t)(arg >> 8);
	p[4] = (udi_ubit8_t)arg;
	p[5] = crc7(p, 5) | 1;
	sp->sent = then;
	sp->sent_op = (udi_ubit8_t)op;
	sp->r_size = r_size;
	transfer(sp, 7 + (op == CMD_STOP) + MAX_NCR + r_size + 1, flags, command_sent);
}

static udi_ubit32_t
be32(const udi_ubit8_t *p)
{
	return (udi_ubit32_t)p[0] << 24 | (udi_ubit32_t)p[1] << 16 | (udi_ubit32_t)p[2] << 8 | p[3];
}

/* The udi_x_mmc status that r1 stands for. */
static udi_status_t
r1_status(const sp_t *sp)
{
	if (sp->io != UDI_OK)
		return sp->io;
	if (sp->r1 & R1_NONE)
		return UDI_X_MMC_STAT_CMD_TIMEOUT;
	if (sp->r1 & R1_CRC)
		return UDI_X_MMC_STAT_CMD_CRC;
	if (sp->r1 & R1_ILLEGAL)
		return UDI_X_MMC_STAT_CMD_TIMEOUT;
	return UDI_OK;
}

static udi_ubit32_t
card_status(const sp_t *sp, unsigned r1, unsigned r2)
{
	udi_ubit32_t s = CS_READY_FOR_DATA;

	s |= CS_STATE(r1 & R1_IDLE ? ST_IDLE : sp->selected ? ST_TRANSFER : ST_STANDBY);
	if (r1 & R1_ERASE_RESET)
		s |= CS_ERASE_RESET;
	if (r1 & R1_ERASE_SEQUENCE)
		s |= CS_ERASE_SEQUENCE;
	if (r1 & R1_ADDRESS)
		s |= CS_ADDRESS_ERROR;
	if (r1 & R1_PARAMETER)
		s |= CS_OUT_OF_RANGE;
	if (r2 & R2_LOCKED)
		s |= CS_LOCKED;
	if (r2 & R2_ERASE_SKIP)		/* it does not say which */
		s |= CS_WP_ERASE_SKIP | CS_LOCK_FAILED;
	if (r2 & R2_ERROR)
		s |= CS_ERROR;
	if (r2 & R2_CONTROLLER)
		s |= CS_CC_ERROR;
	if (r2 & R2_ECC)
		s |= CS_ECC_FAILED;
	if (r2 & R2_PROTECTED)
		s |= CS_WP_VIOLATION;
	if (r2 & R2_ERASE_PARAMETER)
		s |= CS_ERASE_PARAMETER;
	if (r2 & R2_RANGE)
		s |= CS_OUT_OF_RANGE;
	return s;
}

/* ---- waiting while the card is busy ------------------------------------- */

static void wait_poll(sp_t *sp);

static int
card_busy(const sp_t *sp)
{
	return sp->rx[sp->size - 1] != 0xff;
}

static void
wait_answer(sp_t *sp)
{
	udi_ubit32_t ms;

	if (sp->io != UDI_OK || !card_busy(sp)) {
		sp->wait = sp->io;
		go(sp, sp->waited);
		return;
	}
	if (++sp->polls < POLLS_NOW) {
		go(sp, wait_poll);
		return;
	}
	if (sp->left == 0 || sp->child == CHILD_UNBINDING) {
		sp->wait = sp->left == 0 ? UDI_X_MMC_STAT_DATA_TIMEOUT : UDI_STAT_TERMINATED;
		go(sp, sp->waited);
		return;
	}
	ms = least(sp->polls < 64 ? 1 : 10, sp->left);
	sp->left -= ms;
	pause(sp, ms, wait_poll);
}

static void
wait_poll(sp_t *sp)
{
	transfer(sp, POLL_BYTES, sp->wait_flags, wait_answer);
}

/*
 * Go on when the last byte of the previous transfer or of a later one is not
 * busy any more. sp->wait is UDI_OK, or why not. Without SPI_GIO_HOLD other
 * devices can use the bus between the looks.
 */
static void
wait_ready(sp_t *sp, udi_ubit32_t flags, sp_fn_t *then)
{
	sp->wait_flags = flags;
	sp->waited = then;
	sp->left = sp->data_ms;
	sp->polls = 0;
	go(sp, wait_answer);
}

/* ---- the end of a request ----------------------------------------------- */

static void
cmd_ack(sp_t *sp, udi_x_mmc_cmd_cb_t *cb, udi_status_t status)
{
	sp->n_cmds--;
	udi_x_mmc_cmd_ack(cb, status);
}

static void
cmd_clear(udi_x_mmc_cmd_cb_t *cb)
{
	cb->resp[0] = cb->resp[1] = cb->resp[2] = cb->resp[3] = 0;
	cb->done = cb->stop_resp = cb->detail = 0;
}

static void
finish(sp_t *sp)
{
	udi_x_mmc_cmd_cb_t *cb = sp->cur.cmd;

	cb->done = sp->reg ? 0 : sp->done;	/* a register is a response */
	sp->cur.cmd = NULL;
	sp->busy = 0;
	cmd_ack(sp, cb, sp->status);
	go(sp, next_request);
}

static void
finish_with(sp_t *sp, udi_status_t status)
{
	if (sp->status == UDI_OK)
		sp->status = status;
	finish(sp);
}

/* Let go of the card. It gets 8 more clocks to finish. */
static void
release(sp_t *sp)
{
	transfer(sp, 1, 0, finish);
}

/* Has the card lost what it was told since CMD0? It was changed then, or
 * without power. */
static int
card_changed(sp_t *sp)
{
	if (!sp->ready || (sp->r1 & ~R1_ILLEGAL) != R1_IDLE)
		return 0;
	udi_debug_printf("spisd: the card was reset or changed\n");
	sp->ready = sp->selected = sp->crc_on = 0;
	if (++sp->slot_gen == 0)
		sp->slot_gen = 1;
	return 1;
}

/* The response as a card status */
static udi_ubit32_t
response_status(const sp_t *sp)
{
	/* CMD13 has no argument to be wrong. QEMU's card sets the bit when
	 * anything is set in the second byte. */
	if (sp->sent_op == CMD_SEND_STATUS)
		return card_status(sp, sp->r1 & ~R1_ERRORS, sp->r_more[0]);
	return card_status(sp, sp->r1, 0);
}

/* ---- commands without data ---------------------------------------------- */

static void
plain_ready(sp_t *sp)
{
	if (sp->wait != UDI_OK)
		sp->dirty = FLUSH;	/* which waits again */
	finish_with(sp, sp->wait);
}

/*
 * A card that has left the idle state knows CMD13. One that refuses it twice is
 * in the idle state again without saying so, or gone. That is how QEMU's card
 * behaves.
 */
static void
plain_doubted(sp_t *sp)
{
	finish_with(sp, card_changed(sp) ? UDI_X_MMC_STAT_CARD_CHANGED : UDI_X_MMC_STAT_CMD_TIMEOUT);
}

static void
plain_sent(sp_t *sp)
{
	udi_x_mmc_cmd_cb_t *cb = sp->cur.cmd;
	udi_status_t status = r1_status(sp);

	if (status != UDI_OK && sp->io != UDI_OK)
		sp->dirty = FLUSH;
	/* CMD8 is for idle cards. QEMU's card always calls itself idle there. */
	if (cb->opcode != CMD_SEND_IF_COND && card_changed(sp))
		status = UDI_X_MMC_STAT_CARD_CHANGED;
	/* QEMU's card may mean the command before this one, as native cards do. */
	if (status == UDI_X_MMC_STAT_CMD_TIMEOUT && !(sp->r1 & R1_NONE) && sp->tries++ == 0 &&
	    (cb->opcode == CMD_SEND_STATUS || cb->opcode == CMD_APP)) {
		command(sp, cb->opcode, 0, cb->opcode == CMD_APP ? 1 : 2, 0, plain_sent);
		return;
	}
	if (status == UDI_X_MMC_STAT_CMD_TIMEOUT && !(sp->r1 & R1_NONE) && sp->ready &&
	    cb->opcode == CMD_SEND_STATUS) {
		command(sp, CMD_READ_OCR, 0, 5, 0, plain_doubted);
		return;
	}
	if (status != UDI_OK) {
		finish_with(sp, status);
		return;
	}
	if (cb->resp_type == UDI_X_MMC_RSP_R7) {
		cb->resp[0] = be32(sp->r_more);
	} else {
		cb->resp[0] = response_status(sp);
		if (cb->opcode == CMD_APP)
			cb->resp[0] |= CS_APP_CMD;
	}
	if (cb->resp_type == UDI_X_MMC_RSP_R1B)
		wait_ready(sp, 0, plain_ready);
	else
		finish(sp);
}

static void idle_try(sp_t *sp);

static void
idle_later(sp_t *sp)
{
	pause(sp, 1, idle_try);
}

static void
idle_sent(sp_t *sp)
{
	if (sp->io != UDI_OK) {
		sp->dirty = FLUSH;
		finish_with(sp, sp->io);
	} else if (sp->r1 == R1_IDLE) {
		finish(sp);
	} else if (++sp->tries < IDLE_TRIES) {
		/* Whoever used the card before may have left it sending data.
		 * Then it only listens to CMD12. */
		if (sp->tries > 1)
			command(sp, CMD_STOP, 0, 1, 0, idle_later);
		else
			go(sp, idle_later);
	} else {
		finish_with(sp, UDI_X_MMC_STAT_CMD_TIMEOUT);
	}
}

/* A card that was in use may need more than one CMD0. */
static void
idle_try(sp_t *sp)
{
	command(sp, CMD_GO_IDLE, 0, 1, 0, idle_sent);
}

static void
ocr_read(sp_t *sp)
{
	udi_status_t status = r1_status(sp);

	if (status == UDI_OK) {
		sp->cur.cmd->resp[0] = be32(sp->r_more);
		sp->ready = 1;
	} else if (sp->io != UDI_OK) {
		sp->dirty = FLUSH;
	}
	finish_with(sp, status);
}

static void
crc_sent(sp_t *sp)
{
	if (sp->io != UDI_OK) {
		sp->dirty = FLUSH;
		finish_with(sp, sp->io);
		return;
	}
	/* Without this command the card ignores CRCs, and so do we. */
	sp->crc_on = (sp->r1 & ~R1_IDLE) == 0;
	command(sp, CMD_READ_OCR, 0, 5, 0, ocr_read);
}

static void
op_cond_sent(sp_t *sp)
{
	udi_status_t status = r1_status(sp);

	if (status != UDI_OK) {
		if (sp->io != UDI_OK)
			sp->dirty = FLUSH;
		finish_with(sp, status);
	} else if (sp->r1 & R1_IDLE) {
		sp->cur.cmd->resp[0] = OCR_WINDOW;	/* not ready yet */
		finish(sp);
	} else {
		command(sp, CMD_CRC_ON_OFF, 1, 1, 0, crc_sent);
	}
}

/* CMD3 and CMD7, which a card does not have in SPI mode. */
static void
answer_here(sp_t *sp)
{
	udi_x_mmc_cmd_cb_t *cb = sp->cur.cmd;
	int mine;

	if (cb->opcode == CMD_RELATIVE_ADDR) {
		cb->resp[0] = CS_READY_FOR_DATA | CS_STATE(ST_IDENT);
		if (cb->resp_type == UDI_X_MMC_RSP_R6) {
			sp->rca = RCA;
			cb->resp[0] |= RCA << 16;
		} else {
			sp->rca = cb->arg >> 16;	/* MMC */
		}
		finish_with(sp, sp->ready ? UDI_OK : UDI_X_MMC_STAT_CMD_TIMEOUT);
		return;
	}
	mine = sp->ready && cb->arg >> 16 == sp->rca;
	if (mine)
		cb->resp[0] = card_status(sp, 0, 0);
	sp->selected = mine;
	finish_with(sp, mine ? UDI_OK : UDI_X_MMC_STAT_CMD_TIMEOUT);
}

/* ---- reading ------------------------------------------------------------ */

static void read_parse(sp_t *sp);

/* The register went out with its highest byte first. */
static void
return_register(sp_t *sp)
{
	int i;

	for (i = 0; i < 4; i++)
		sp->cur.cmd->resp[i] = be32(sp->block + 4 * i);
	sp->cur.cmd->resp[3] &= 0xffffff00UL;	/* its CRC */
}

static void
data_dirty(sp_t *sp)
{
	sp->dirty = sp->cur.cmd->data == UDI_X_MMC_DATA_WRITE ? WRITING : READING;
}

static void
stop_ready(sp_t *sp)
{
	if (sp->wait != UDI_OK)
		data_dirty(sp);
	finish_with(sp, sp->wait);
}

static void
stop_sent(sp_t *sp)
{
	udi_status_t status = r1_status(sp);

	if (status != UDI_OK) {
		data_dirty(sp);
		finish_with(sp, status);
		return;
	}
	sp->cur.cmd->stop_resp = response_status(sp);
	wait_ready(sp, 0, stop_ready);
}

/* No more data is wanted, or there is none. */
static void
read_end(sp_t *sp)
{
	if (sp->multiple) {
		command(sp, CMD_STOP, 0, 1, 0, stop_sent);
		return;
	}
	if (sp->status != UDI_OK)
		sp->dirty = READING;
	else if (sp->reg)
		return_register(sp);
	release(sp);
}

static void
read_fail(sp_t *sp, udi_status_t status)
{
	if (sp->status == UDI_OK)
		sp->status = status;
	go(sp, read_end);
}

static void
read_got(sp_t *sp)
{
	if (sp->io != UDI_OK) {
		sp->dirty = READING;
		finish_with(sp, sp->io);
		return;
	}
	sp->pos = 0;
	go(sp, read_parse);
}

/*
 * Ask for what is at least still to come: each block has a gap of a byte, a
 * token and a CRC. So nothing arrives after the last block and CMD12 comes in
 * time.
 */
static void
read_ask(sp_t *sp)
{
	udi_ubit32_t each = sp->blksz + 4, more = sp->blocks - sp->n, size;

	if (sp->in_block)
		size = sp->blksz + 2 - sp->got + (more - 1) * each;
	else
		size = more * each - 1;	/* the gap may have passed */
	size = least(size, XFER_MAX);
	if (!sp->in_block && sp->polls > 1)
		size = least(size, POLL_BYTES);
	transfer(sp, size, SPI_GIO_HOLD, read_got);
}

static void
read_more(sp_t *sp)
{
	if (sp->n == sp->blocks) {
		go(sp, read_end);
		return;
	}
	if (!sp->in_block && sp->polls++ >= POLLS_NOW) {
		if (sp->child == CHILD_UNBINDING) {
			read_fail(sp, UDI_STAT_TERMINATED);
			return;
		}
		if (sp->left == 0) {
			read_fail(sp, UDI_X_MMC_STAT_DATA_TIMEOUT);
			return;
		}
		sp->left--;
		pause(sp, 1, read_ask);
		return;
	}
	go(sp, read_ask);
}

static void
stored(udi_cb_t *gcb, udi_buf_t *buf)
{
	sp_t *sp = gcb->context;

	sp->cur.cmd->data_buf = buf;
	go(sp, read_parse);
}

/* A wrong CRC does not end the transfer: it would be hard to tell where the
 * next block starts. */
static void
read_parse(sp_t *sp)
{
	udi_x_mmc_cmd_cb_t *cb = sp->cur.cmd;
	udi_ubit32_t n, whole = sp->blksz + 2;
	udi_ubit8_t b;

	while (sp->pos < sp->size && sp->n < sp->blocks) {
		if (!sp->in_block) {
			b = sp->rx[sp->pos++];
			if (b == 0xff)
				continue;
			if (b != TOKEN_START) {
				cb->detail = b;
				read_fail(sp, UDI_X_MMC_STAT_DATA_ERROR);
				return;
			}
			sp->in_block = 1;
			sp->got = 0;
			sp->polls = 0;
			sp->left = sp->data_ms;
			continue;
		}
		n = least(sp->size - sp->pos, whole - sp->got);
		udi_memcpy(sp->block + sp->got, sp->rx + sp->pos, n);
		sp->pos += n;
		sp->got += n;
		if (sp->got < whole)
			break;
		sp->in_block = 0;
		sp->n++;
		if (sp->crc_on && crc16(sp->block, whole) != 0 && sp->status == UDI_OK)
			sp->status = UDI_X_MMC_STAT_DATA_CRC;
		if (sp->status != UDI_OK)
			continue;
		sp->done++;
		if (!sp->reg) {
			udi_buf_write(stored, UDI_GCB(sp->x), sp->block, sp->blksz, cb->data_buf,
				      (sp->done - 1) * sp->blksz, sp->blksz, sp->path);
			return;
		}
	}
	go(sp, read_more);
}

/* ---- writing ------------------------------------------------------------ */

static void
write_stopped(sp_t *sp)
{
	if (sp->wait != UDI_OK)
		sp->dirty = WRITING;
	finish_with(sp, sp->wait);
}

static void
write_stop_sent(sp_t *sp)
{
	if (sp->io != UDI_OK) {
		sp->dirty = WRITING;
		finish_with(sp, sp->io);
		return;
	}
	wait_ready(sp, 0, write_stopped);
}

/* Blocks end with a token, but with CMD12 if the card refused one. */
static void
write_end(sp_t *sp)
{
	if (!sp->multiple) {
		release(sp);
	} else if (sp->rejected) {
		command(sp, CMD_STOP, 0, 1, 0, stop_sent);
	} else {
		sp->tx[1] = TOKEN_STOP;
		transfer(sp, 8, 0, write_stop_sent);	/* busy comes a byte later */
	}
}

static void write_block(sp_t *sp);

static void
write_ready(sp_t *sp)
{
	if (sp->wait != UDI_OK) {
		if (sp->status == UDI_OK)
			sp->status = sp->wait;
		sp->dirty = WRITING;
		if (sp->io != UDI_OK)
			finish(sp);
		else
			release(sp);
		return;
	}
	if (!sp->rejected && ++sp->done < sp->blocks) {
		if (sp->child != CHILD_UNBINDING) {
			go(sp, write_block);
			return;
		}
		sp->status = UDI_STAT_TERMINATED;
	}
	go(sp, write_end);
}

static void
write_sent(sp_t *sp)
{
	udi_ubit32_t i, at = sp->blksz + 4;
	udi_ubit8_t code;

	if (sp->io != UDI_OK) {
		sp->dirty = WRITING;
		finish_with(sp, sp->io);
		return;
	}
	for (i = at; i < sp->size && !ANSWER(sp->rx[i]); i++)
		;
	if (i == sp->size) {
		sp->status = UDI_X_MMC_STAT_DATA_ERROR;
		sp->dirty = WRITING;
		release(sp);
		return;
	}
	code = ANSWER_CODE(sp->rx[i]);
	if (code != ANSWER_ACCEPTED) {
		sp->cur.cmd->detail = code;
		sp->status = code == ANSWER_CRC ? UDI_X_MMC_STAT_DATA_CRC : UDI_X_MMC_STAT_DATA_ERROR;
		sp->rejected = 1;
	}
	wait_ready(sp, SPI_GIO_HOLD, write_ready);
}

static void
write_block(sp_t *sp)
{
	udi_ubit8_t *p = sp->tx + 1;
	udi_ubit16_t crc;

	*p++ = sp->multiple ? TOKEN_START_MULTIPLE : TOKEN_START;
	udi_buf_read(sp->cur.cmd->data_buf, sp->done * sp->blksz, sp->blksz, p);
	crc = crc16(p, sp->blksz);
	p[sp->blksz] = (udi_ubit8_t)(crc >> 8);
	p[sp->blksz + 1] = (udi_ubit8_t)crc;
	transfer(sp, sp->blksz + FRAME_EXTRA, SPI_GIO_HOLD, write_sent);
}

/* ---- commands with data ------------------------------------------------- */

static void
data_sent(sp_t *sp)
{
	udi_x_mmc_cmd_cb_t *cb = sp->cur.cmd;
	int writing = cb->data == UDI_X_MMC_DATA_WRITE;
	udi_status_t status = r1_status(sp);

	if (sp->io != UDI_OK) {
		data_dirty(sp);
		finish_with(sp, sp->io);
		return;
	}
	if (card_changed(sp))
		status = UDI_X_MMC_STAT_CARD_CHANGED;
	if (status == UDI_OK && !sp->reg)
		cb->resp[0] = response_status(sp);
	/* The card does not go on to the data after an error. */
	if (status == UDI_OK && sp->sent_op != CMD_SEND_STATUS && sp->r1 & R1_ERRORS)
		status = UDI_X_MMC_STAT_DATA_ERROR;
	if (status != UDI_OK) {
		cb->detail = sp->r1;
		sp->status = status;
		/* The response may have been garbled, and the card go on. */
		if (status != UDI_X_MMC_STAT_CARD_CHANGED)
			data_dirty(sp);
		release(sp);
		return;
	}
	sp->polls = 0;
	sp->left = sp->data_ms;
	go(sp, writing ? write_block : read_parse);
}

static void
data_command(sp_t *sp)
{
	udi_x_mmc_cmd_cb_t *cb = sp->cur.cmd;
	unsigned op = cb->opcode;

	if (op == CMD_ALL_SEND_CID)
		op = CMD_SEND_CID;
	command(sp, op, sp->reg ? 0 : cb->arg, op == CMD_SEND_STATUS ? 2 : 1, SPI_GIO_HOLD,
		data_sent);
}

static void
got_data_buffer(udi_cb_t *gcb, udi_buf_t *buf)
{
	sp_t *sp = gcb->context;

	sp->cur.cmd->data_buf = buf;
	go(sp, data_command);
}

/* ---- running a command -------------------------------------------------- */

static void
issue(sp_t *sp)
{
	udi_x_mmc_cmd_cb_t *cb = sp->cur.cmd;
	udi_size_t size = (udi_size_t)sp->blocks * sp->blksz;
	udi_buf_t *buf = cb->data_buf;

	if (cb->data == UDI_X_MMC_DATA_READ && (buf == NULL || buf->buf_size != size)) {
		cb->data_buf = NULL;
		udi_buf_write(got_data_buffer, UDI_GCB(sp->x), NULL, size, buf, 0,
			      buf != NULL ? buf->buf_size : 0, sp->path);
		return;
	}
	if (sp->reg || cb->data != UDI_X_MMC_DATA_NONE) {
		go(sp, data_command);
		return;
	}
	switch (cb->opcode) {
	case CMD_GO_IDLE:
		sp->ready = sp->selected = sp->crc_on = 0;
		go(sp, idle_try);
		return;
	case CMD_SEND_OP_COND:
	case ACMD_SEND_OP_COND:
		if (cb->resp_type == UDI_X_MMC_RSP_R3) {
			command(sp, cb->opcode, cb->arg & OCR_HIGH_CAPACITY, 1, 0, op_cond_sent);
			return;
		}
		break;
	case CMD_RELATIVE_ADDR:
	case CMD_SELECT:
		go(sp, answer_here);
		return;
	default:
		break;
	}
	command(sp, cb->opcode,
		cb->opcode == CMD_SEND_STATUS || cb->opcode == CMD_APP ? 0 : cb->arg,
		cb->resp_type == UDI_X_MMC_RSP_R7 ? 5 : cb->opcode == CMD_SEND_STATUS ? 2 : 1, 0,
		plain_sent);
}

/*
 * Something went wrong before. End what the card may still be doing: clock out
 * the rest of a block, wait while it is busy, and send CMD12 in case it has
 * more to say or expects more. A card that has nothing to stop calls CMD12
 * illegal. CMD13 then clears its status.
 */
static void
recovered(sp_t *sp)
{
	if (sp->wait != UDI_OK && sp->cur.cmd->opcode != CMD_GO_IDLE) {
		finish_with(sp, sp->wait);
		return;
	}
	sp->dirty = CLEAN;
	go(sp, issue);
}

static void
recover_cleared(sp_t *sp)
{
	sp->wait = sp->io;
	go(sp, recovered);
}

/* The errors in the card's status are those of the command that failed. */
static void
recover_clear(sp_t *sp)
{
	if (sp->wait != UDI_OK)
		go(sp, recovered);
	else
		command(sp, CMD_SEND_STATUS, 0, 2, 0, recover_cleared);
}

static void
recover_stopped(sp_t *sp)
{
	if (sp->io != UDI_OK)
		finish_with(sp, sp->io);
	else
		wait_ready(sp, 0, recover_clear);
}

static void
recover_stop(sp_t *sp)
{
	if (sp->dirty == WRITING && sp->wait != UDI_OK && sp->cur.cmd->opcode != CMD_GO_IDLE)
		finish_with(sp, sp->wait);
	else
		command(sp, CMD_STOP, 0, 1, 0, recover_stopped);
}

static void
recover_flushed(sp_t *sp)
{
	if (sp->io != UDI_OK)
		finish_with(sp, sp->io);
	else if (sp->dirty == READING)
		go(sp, recover_stop);	/* data looks like busy */
	else
		wait_ready(sp, 0, sp->dirty == WRITING ? recover_stop : recovered);
}

static udi_status_t
cmd_check(const sp_t *sp, const udi_x_mmc_cmd_cb_t *cb)
{
	int multiple = cb->opcode == CMD_READ_MULTIPLE || cb->opcode == CMD_WRITE_MULTIPLE;

	if (sp->gone)
		return UDI_STAT_NOT_RESPONDING;
	if (cb->slot_gen != 0 && cb->slot_gen != sp->slot_gen)
		return UDI_X_MMC_STAT_CARD_CHANGED;
	if (!sp->power || sp->hz == 0)
		return UDI_STAT_INVALID_STATE;
	if (cb->opcode > 63 || cb->data > UDI_X_MMC_DATA_WRITE)
		return UDI_STAT_NOT_UNDERSTOOD;
	if (cb->data != UDI_X_MMC_DATA_NONE) {
		if (cb->blksz == 0 || cb->blksz > BLOCK_MAX || cb->blocks == 0 ||
		    cb->blocks > BLOCKS_MAX || cb->resp_type == UDI_X_MMC_RSP_NONE)
			return UDI_STAT_NOT_UNDERSTOOD;
		if (cb->data == UDI_X_MMC_DATA_WRITE && (cb->data_buf == NULL ||
		    cb->data_buf->buf_size != (udi_size_t)cb->blocks * cb->blksz))
			return UDI_STAT_NOT_UNDERSTOOD;
		/* The ends of blocks differ in SPI mode, so the driver has to
		 * know them: a single block, or CMD18 and CMD25 with a stop. */
		if (cb->resp_type != UDI_X_MMC_RSP_R1 ||
		    (cb->data_flags & ~UDI_X_MMC_DATA_F_STOP) != 0 ||
		    multiple != ((cb->data_flags & UDI_X_MMC_DATA_F_STOP) != 0) ||
		    (!multiple && cb->blocks != 1))
			return UDI_STAT_NOT_SUPPORTED;
		return UDI_OK;
	}
	/* These would change the mode of the card behind our back. */
	if (cb->opcode == CMD_READ_OCR || cb->opcode == CMD_CRC_ON_OFF)
		return UDI_STAT_NOT_SUPPORTED;
	switch (cb->resp_type) {
	case UDI_X_MMC_RSP_NONE:
		return cb->opcode == CMD_GO_IDLE ? UDI_OK : UDI_STAT_NOT_SUPPORTED;
	case UDI_X_MMC_RSP_R1:
	case UDI_X_MMC_RSP_R1B:
		return cb->opcode != CMD_GO_IDLE && !multiple ? UDI_OK : UDI_STAT_NOT_SUPPORTED;
	case UDI_X_MMC_RSP_R2:
		return cb->opcode == CMD_ALL_SEND_CID || cb->opcode == CMD_SEND_CSD ||
		       cb->opcode == CMD_SEND_CID ? UDI_OK : UDI_STAT_NOT_SUPPORTED;
	case UDI_X_MMC_RSP_R3:
		return cb->opcode == CMD_SEND_OP_COND || cb->opcode == ACMD_SEND_OP_COND ?
		       UDI_OK : UDI_STAT_NOT_SUPPORTED;
	case UDI_X_MMC_RSP_R6:
		return cb->opcode == CMD_RELATIVE_ADDR ? UDI_OK : UDI_STAT_NOT_SUPPORTED;
	case UDI_X_MMC_RSP_R7:
		return cb->opcode == CMD_SEND_IF_COND ? UDI_OK : UDI_STAT_NOT_SUPPORTED;
	default:
		return UDI_STAT_NOT_SUPPORTED;		/* SDIO */
	}
}

static void
cmd_begin(sp_t *sp)
{
	udi_x_mmc_cmd_cb_t *cb = sp->cur.cmd;
	udi_status_t status = cmd_check(sp, cb);

	cmd_clear(cb);
	sp->status = status;
	sp->done = sp->n = 0;
	if (status != UDI_OK) {
		finish(sp);
		return;
	}
	sp->tries = 0;
	sp->in_block = sp->rejected = 0;
	sp->got = 0;
	sp->multiple = cb->data != UDI_X_MMC_DATA_NONE && (cb->data_flags & UDI_X_MMC_DATA_F_STOP) != 0;
	sp->reg = cb->resp_type == UDI_X_MMC_RSP_R2;
	sp->blksz = sp->reg ? 16 : cb->blksz;
	sp->blocks = sp->reg ? 1 : cb->blocks;
	sp->data_ms = cb->timeout_ms != 0 ? cb->timeout_ms :
		cb->data == UDI_X_MMC_DATA_WRITE || cb->resp_type == UDI_X_MMC_RSP_R1B ? WRITE_MS : READ_MS;
	if (sp->dirty != CLEAN)
		transfer(sp, FLUSH_BYTES, 0, recover_flushed);
	else
		go(sp, issue);
}

/* ---- bus settings ------------------------------------------------------- */

static udi_ubit8_t
slot_state(const sp_t *sp)
{
	return (udi_ubit8_t)(UDI_X_MMC_ST_PRESENT | (sp->power ? UDI_X_MMC_ST_POWERED : 0));
}

static void
ios_answer(sp_t *sp, udi_x_mmc_ios_cb_t *cb, udi_status_t status)
{
	cb->clock = sp->hz;
	cb->state = slot_state(sp);
	cb->slot_gen = sp->slot_gen;
	udi_x_mmc_ios_ack(cb, status);
}

static void
power_off(sp_t *sp)
{
	sp->power = 0;
	sp->hz = 0;
	sp->ready = sp->selected = sp->crc_on = 0;
}

static void
ios_done(sp_t *sp)
{
	udi_x_mmc_ios_cb_t *cb = sp->cur.ios;

	if (sp->io != UDI_OK)
		power_off(sp);
	sp->cur.ios = NULL;
	sp->busy = 0;
	ios_answer(sp, cb, sp->io);
	go(sp, next_request);
}

/* The supply of the slot is not ours. A card starts with 74 clocks that no
 * chip select goes with. */
static void
ios_begin(sp_t *sp)
{
	udi_x_mmc_ios_cb_t *cb = sp->cur.ios;
	int was_on = sp->power && sp->hz != 0;

	sp->io = UDI_OK;
	if (sp->gone) {
		sp->io = UDI_STAT_NOT_RESPONDING;
	} else if (cb->power == UDI_X_MMC_POWER_OFF) {
		power_off(sp);
	} else if (cb->power != UDI_X_MMC_POWER_ON || cb->vdd > 31 || !(OCR_WINDOW >> cb->vdd & 1) ||
		   cb->bus_width != 1 || cb->timing != UDI_X_MMC_TIMING_LEGACY ||
		   cb->signal != UDI_X_MMC_SIGNAL_330 || (cb->clock != 0 && cb->clock < sp->f_min)) {
		sp->cur.ios = NULL;
		sp->busy = 0;
		ios_answer(sp, cb, UDI_STAT_NOT_SUPPORTED);
		go(sp, next_request);
		return;
	} else {
		sp->power = 1;
		sp->hz = least(cb->clock, sp->f_max);
		if (!was_on && sp->hz != 0 && !sp->ready) {
			sp->dirty = FLUSH;
			transfer(sp, POWER_BYTES, SPI_GIO_NO_CS, ios_done);
			return;
		}
	}
	go(sp, ios_done);
}

/* ---- requests ----------------------------------------------------------- */

static req_t
dequeue(sp_t *sp)
{
	req_t r = sp->queue[sp->q_head];

	sp->q_head = (sp->q_head + 1) % QLEN;
	sp->q_count--;
	return r;
}

static void
next_request(sp_t *sp)
{
	udi_x_mmc_info_cb_t *cb = sp->unbind_cb;

	if (sp->busy)
		return;
	if (sp->q_count != 0) {
		sp->cur = dequeue(sp);
		sp->busy = 1;
		go(sp, sp->cur.cmd != NULL ? cmd_begin : ios_begin);
		return;
	}
	if (cb != NULL) {
		sp->unbind_cb = NULL;
		sp->child = CHILD_NONE;
		power_off(sp);
		udi_x_mmc_unbind_ack(cb);
	}
}

static int
enqueue(sp_t *sp, udi_x_mmc_cmd_cb_t *cmd, udi_x_mmc_ios_cb_t *ios)
{
	req_t *r;

	if (sp->q_count == QLEN)
		return 0;
	r = &sp->queue[(sp->q_head + sp->q_count++) % QLEN];
	r->cmd = cmd;
	r->ios = ios;
	return 1;
}

/* ---- udi_x_mmc provider ------------------------------------------------- */

static sp_t *
sp_of(udi_cb_t *gcb)
{
	udi_child_chan_context_t *channel = gcb->context;

	return channel->rdata;
}

static void
mmc_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

static void
mmc_bind_req(udi_x_mmc_info_cb_t *cb)
{
	sp_t *sp = sp_of(UDI_GCB(cb));
	udi_ubit16_t version = cb->meta_version;

	cb->meta_version = UDI_X_MMC_VERSION;
	if (version != UDI_X_MMC_VERSION || sp->child != CHILD_NONE) {
		udi_x_mmc_bind_ack(cb, version != UDI_X_MMC_VERSION ? UDI_STAT_ATTR_MISMATCH :
				   UDI_STAT_CANNOT_BIND);
		return;
	}
	sp->child = CHILD_BOUND;
	cb->max_req = QD;
	cb->n_ind = 0;
	cb->instance_flags = UDI_X_INST_REMOVABLE;
	cb->slot = 0;
	cb->state = slot_state(sp);
	cb->caps = UDI_X_MMC_CAP_BUSY_DETECT;
	cb->ocr_avail = OCR_WINDOW;
	cb->f_min = sp->f_min;
	cb->f_max = sp->f_max;
	cb->max_blocks = BLOCKS_MAX;
	cb->max_blk_len = BLOCK_MAX;
	cb->slot_gen = sp->slot_gen;
	cb->reserved = cb->reserved2 = 0;
	udi_x_mmc_bind_ack(cb, UDI_OK);
}

static void
mmc_unbind_req(udi_x_mmc_info_cb_t *cb)
{
	sp_t *sp = sp_of(UDI_GCB(cb));
	req_t r;

	/* The command on the bus ends at its next pause or block. */
	sp->child = CHILD_UNBINDING;
	sp->unbind_cb = cb;
	while (sp->q_count != 0) {
		r = dequeue(sp);
		if (r.cmd != NULL) {
			cmd_clear(r.cmd);
			cmd_ack(sp, r.cmd, UDI_STAT_TERMINATED);
		} else {
			ios_answer(sp, r.ios, UDI_STAT_TERMINATED);
		}
	}
	if (!sp->busy)
		go(sp, next_request);
}

static void
mmc_cmd_req(udi_x_mmc_cmd_cb_t *cb)
{
	sp_t *sp = sp_of(UDI_GCB(cb));

	if (sp->child != CHILD_BOUND) {
		cmd_clear(cb);
		udi_x_mmc_cmd_ack(cb, UDI_STAT_TERMINATED);
	} else if (sp->n_cmds == QD || !enqueue(sp, cb, NULL)) {
		cmd_clear(cb);
		udi_x_mmc_cmd_ack(cb, UDI_STAT_BUSY);
	} else {
		sp->n_cmds++;
		if (!sp->busy)
			go(sp, next_request);
	}
}

static void
mmc_ios_req(udi_x_mmc_ios_cb_t *cb)
{
	sp_t *sp = sp_of(UDI_GCB(cb));

	if (sp->child != CHILD_BOUND)
		ios_answer(sp, cb, UDI_STAT_TERMINATED);
	else if (!enqueue(sp, NULL, cb))
		ios_answer(sp, cb, UDI_STAT_BUSY);
	else if (!sp->busy)
		go(sp, next_request);
}

static void
mmc_event_res(udi_x_mmc_event_cb_t *cb)
{
	udi_cb_free(UDI_GCB(cb));	/* we never send one */
}

/* ---- binding to the SPI controller -------------------------------------- */

/* On failure the management agent unbinds next, which releases everything. */
static void
settle(sp_t *sp, const char *why, udi_status_t status)
{
	udi_channel_event_cb_t *cb = sp->bound_cb;

	sp->bound_cb = NULL;
	if (status != UDI_OK)
		udi_debug_printf("spisd: bind failed: %s\n", why);
	udi_channel_event_complete(cb, status);
}

static udi_ubit32_t
limit(const sp_t *sp, unsigned which)
{
	const udi_ubit8_t *b = sp->rx + which;

	return b[0] | (udi_ubit32_t)b[1] << 8 | (udi_ubit32_t)b[2] << 16 | (udi_ubit32_t)b[3] << 24;
}

static void
got_limits(sp_t *sp)
{
	udi_ubit32_t flags;

	if (sp->io != UDI_OK) {
		settle(sp, "the controller has no limits", UDI_STAT_CANNOT_BIND);
		return;
	}
	flags = limit(sp, SPI_LIM_FLAGS);
	if ((flags & SPI_LIM_F_GAPS) || !(flags & SPI_GIO_HOLD) || !(flags & SPI_GIO_NO_CS)) {
		settle(sp, "the controller cannot hold the chip select, or clock without it",
		       UDI_STAT_CANNOT_BIND);
		return;
	}
	if (limit(sp, SPI_LIM_LENGTH) < XFER_MAX) {
		settle(sp, "the controller's transfers are too short", UDI_STAT_CANNOT_BIND);
		return;
	}
	sp->f_min = limit(sp, SPI_LIM_MIN_HZ);
	sp->f_max = limit(sp, SPI_LIM_MAX_HZ);
	if (sp->f_max == 0 || sp->f_max > F_MAX)
		sp->f_max = F_MAX;
	if (sp->f_min == 0)
		sp->f_min = 1;
	if (sp->f_min > F_IDENT || sp->f_max < sp->f_min) {
		settle(sp, "no clock that is slow enough", UDI_STAT_CANNOT_BIND);
		return;
	}
	udi_debug_printf("spisd: SD card slot on SPI, up to %u Hz\n", (unsigned)sp->f_max);
	settle(sp, NULL, UDI_OK);
}

static void
got_memory(udi_cb_t *gcb, void *mem)
{
	sp_t *sp = gcb->context;

	if (sp->tx == NULL) {
		sp->tx = mem;
		udi_memset(sp->tx, 0xff, XFER_MAX);
		udi_mem_alloc(got_memory, gcb, XFER_MAX, UDI_MEM_NOZERO);
		return;
	}
	sp->rx = mem;
	request(sp, SPI_GIO_OP_LIMITS, SPI_LIMITS_SIZE, 0, got_limits);
}

static void
got_path(udi_cb_t *gcb, udi_buf_path_t path)
{
	sp_t *sp = gcb->context;

	sp->path = path;
	udi_mem_alloc(got_memory, gcb, XFER_MAX, UDI_MEM_NOZERO);
}

static void
got_xfer_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	sp_t *sp = gcb->context;

	new_cb->context = sp;
	sp->x = UDI_MCB(new_cb, udi_gio_xfer_cb_t);
	sp->x->data_buf = NULL;
	udi_buf_path_alloc(got_path, new_cb);
}

static void
gio_bind_ack(udi_gio_bind_cb_t *cb, udi_ubit32_t size_lo, udi_ubit32_t size_hi, udi_status_t status)
{
	sp_t *sp = UDI_GCB(cb)->context;

	(void)size_lo;			/* in the limits as well */
	(void)size_hi;
	sp->bind_cb = cb;
	if (status != UDI_OK) {
		settle(sp, "the controller refused", status);
		return;
	}
	sp->gio_bound = 1;
	udi_cb_alloc(got_xfer_cb, UDI_GCB(cb), CB_XFER, UDI_GCB(cb)->channel);
}

static void
gio_channel_event_ind(udi_channel_event_cb_t *cb)
{
	sp_t *sp = UDI_GCB(cb)->context;

	if (cb->event != UDI_CHANNEL_BOUND) {
		if (cb->event == UDI_CHANNEL_CLOSED)
			sp->gone = 1;
		udi_channel_event_complete(cb, UDI_OK);
		return;
	}
	sp->bound_cb = cb;
	sp->path = UDI_NULL_BUF_PATH;
	sp->slot_gen = 1;
	udi_gio_bind_req(UDI_MCB(cb->params.parent_bound.bind_cb, udi_gio_bind_cb_t));
}

static void
gio_unbind_ack(udi_gio_bind_cb_t *cb)
{
	sp_t *sp = UDI_GCB(cb)->context;
	udi_mgmt_cb_t *mgmt = sp->mgmt;

	sp->bind_cb = cb;
	sp->gio_bound = 0;
	sp->mgmt = NULL;
	udi_devmgmt_ack(mgmt, 0, UDI_OK);
}

static void
gio_event_ind(udi_gio_event_cb_t *cb)
{
	udi_gio_event_res(cb);
}

/* ---- management --------------------------------------------------------- */

static void
usage_ind(udi_usage_cb_t *cb, udi_ubit8_t level)
{
	(void)level;
	udi_usage_res(cb);
}

static udi_instance_attr_list_t *
attr_string(udi_instance_attr_list_t *a, const char *name, const char *value)
{
	udi_strcpy(a->attr_name, name);
	udi_strcpy((char *)a->attr_value, value);
	a->attr_length = (udi_ubit8_t)(udi_strlen(value) + 1);
	a->attr_type = UDI_ATTR_STRING;
	return a + 1;
}

static void
enumerate_req(udi_enumerate_cb_t *cb, udi_ubit8_t level)
{
	sp_t *sp = UDI_GCB(cb)->context;
	udi_instance_attr_list_t *a = cb->attr_list;

	switch (level) {
	case UDI_ENUMERATE_START:
	case UDI_ENUMERATE_START_RESCAN:
		sp->enumerated = 0;
		/* FALLTHROUGH */
	case UDI_ENUMERATE_NEXT:
		if (sp->enumerated || !sp->gio_bound) {
			udi_enumerate_ack(cb, UDI_ENUMERATE_DONE, 0);
			return;
		}
		sp->enumerated = 1;
		a = attr_string(a, UDI_X_MMC_A_KIND, UDI_X_MMC_KIND_SLOT);
		udi_strcpy(a->attr_name, UDI_X_MMC_A_SLOT);
		UDI_ATTR32_SET(a->attr_value, 0);
		a->attr_length = 4;
		a->attr_type = UDI_ATTR_UBIT32;
		a++;
		udi_strcpy(a->attr_name, UDI_X_MMC_A_REMOVABLE);
		a->attr_value[0] = TRUE;
		a->attr_length = 1;
		a->attr_type = UDI_ATTR_BOOLEAN;
		a++;
		a = attr_string(a, "identifier", "mmc-slot");
		a = attr_string(a, "address_locator", "0");
		cb->attr_valid_length = (udi_ubit8_t)(a - cb->attr_list);
		cb->child_ID = 0;
		udi_enumerate_ack(cb, UDI_ENUMERATE_OK, OPS_MMC);
		return;
	case UDI_ENUMERATE_RELEASE:
		udi_enumerate_ack(cb, UDI_ENUMERATE_RELEASED, 0);
		return;
	default:
		udi_enumerate_ack(cb, UDI_ENUMERATE_FAILED, 0);
	}
}

/* The child has gone by now, and with it every request. */
static void
devmgmt_req(udi_mgmt_cb_t *cb, udi_ubit8_t op, udi_ubit8_t parent)
{
	sp_t *sp = UDI_GCB(cb)->context;

	(void)parent;
	if (op != UDI_DMGMT_UNBIND || !sp->gio_bound) {
		udi_devmgmt_ack(cb, 0, UDI_OK);
		return;
	}
	sp->mgmt = cb;
	udi_gio_unbind_req(sp->bind_cb);
}

static void
final_cleanup_req(udi_mgmt_cb_t *cb)
{
	sp_t *sp = UDI_GCB(cb)->context;

	if (sp->buf != NULL)
		udi_buf_free(sp->buf);
	if (sp->tx != NULL)
		udi_mem_free(sp->tx);
	if (sp->rx != NULL)
		udi_mem_free(sp->rx);
	if (sp->path != UDI_NULL_BUF_PATH)
		udi_buf_path_free(sp->path);
	if (sp->x != NULL)
		udi_cb_free(UDI_GCB(sp->x));
	if (sp->bind_cb != NULL)
		udi_cb_free(UDI_GCB(sp->bind_cb));
	udi_final_cleanup_ack(cb);
}

/* ---- tables ------------------------------------------------------------- */

static udi_mgmt_ops_t mgmt_ops = { usage_ind, enumerate_req, devmgmt_req, final_cleanup_req };

static udi_gio_client_ops_t gio_ops = {
	gio_channel_event_ind, gio_bind_ack, gio_unbind_ack, gio_xfer_ack, gio_xfer_nak,
	gio_event_ind
};

static udi_x_mmc_provider_ops_t mmc_ops = {
	mmc_channel_event_ind, mmc_bind_req, mmc_unbind_req, mmc_cmd_req, mmc_ios_req,
	mmc_event_res
};

static const udi_ubit8_t op_flags[6] = { 0 };

static udi_primary_init_t primary = {
	&mgmt_ops, op_flags,
	0,				/* scratch */
	5,				/* enumeration attributes */
	sizeof(sp_t), 0, 0
};

static udi_ops_init_t ops[] = {
	{ OPS_GIO, META_GIO, UDI_GIO_CLIENT_OPS_NUM, 0, (udi_ops_vector_t *)&gio_ops, op_flags },
	{ OPS_MMC, META_MMC, UDI_X_MMC_PROVIDER_OPS_NUM, sizeof(udi_child_chan_context_t),
	  (udi_ops_vector_t *)&mmc_ops, op_flags },
	{ 0 }
};

static udi_layout_t rw_params_layout[] = { UDI_DL_UBIT32_T, UDI_DL_UBIT32_T, UDI_DL_END };

static udi_cb_init_t cbs[] = {
	{ CB_BIND, META_GIO, UDI_GIO_BIND_CB_NUM, 0, 0, NULL },
	{ CB_XFER, META_GIO, UDI_GIO_XFER_CB_NUM, 0, sizeof(udi_gio_rw_params_t), rw_params_layout },
	{ 0 }
};

udi_init_t udi_init_info = { &primary, NULL, ops, cbs, NULL, NULL };
