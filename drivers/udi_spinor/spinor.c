/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * Serial NOR flash behind any SPI controller, as a disk with 512-byte blocks.
 *
 * Flash is erased in units of 4 KiB and more. A write that would have to turn
 * a 0 into a 1 keeps the rest of the unit in memory, erases it and programs it
 * again. Every write is read back, since most chips say nothing when they
 * refuse one.
 *
 * One SPI transfer is under way at a time. What happens after it is a function
 * that go() runs, so that a sequence of transfers reads from top to bottom and
 * callbacks that come at once do not nest.
 */
#define UDI_VERSION 0x101
#define UDI_GIO_VERSION 0x101
#ifndef UDI_X_BLK_VERSION
#define UDI_X_BLK_VERSION 0x091
#endif
#include <udi.h>
#include <udi_x_blk.h>
#include "../common/spi/spi_flash_gio.h"
#include "spinor.h"

#define META_GIO	1
#define META_BLK	2
#define OPS_GIO		1
#define OPS_BLK		2
#define CB_BIND		1
#define CB_XFER		2
#define CB_EVENT	3

#define BLOCK		512UL
#define MAX_XFER	0x10000UL	/* bytes in a read or write */
#define MAX_DISCARD	0x8000UL	/* blocks: 16 MiB */
#define QUEUE		8
#define PIECE		2048U		/* of the memory for one erase unit */
#define PIECES		(MAX_ERASE / PIECE)
#define READ_CHUNK	16384UL
#define HEADER		5		/* a command and 4 address bytes */
#define DIE		0x2000000UL	/* stacked chips do not read across one */
#define PAGES		(MAX_XFER / 64)

/* The plain read command allows no more on the slowest chips (M25P80). */
#define FLASH_HZ	20000000UL
#define EEPROM_HZ	5000000UL

/* Limits in us, above the worst case of the data sheets. */
#define PROGRAM_US	100000UL
#define ERASE_4K_US	2000000UL
#define ERASE_64K_US	6000000UL
#define ERASE_US	20000000UL	/* an M25P128 may take 6 s for 256 KiB */

typedef struct sn sn_t;
typedef void sn_fn_t(sn_t *sn);

struct sn {
	udi_init_context_t init;
	sn_chip_t	chip;
	udi_ubit8_t	id[ID_SIZE];
	udi_ubit32_t	hz;
	udi_ubit32_t	max_length;	/* of a transfer */
	int		half;		/* the controller sends or receives */
	int		flash;		/* it has SPI_GIO_OP_READ_FLASH */

	/* the parent */
	udi_channel_event_cb_t *bound_cb;	/* until the bind is settled */
	udi_gio_bind_cb_t *bind_cb;
	int		gio_bound, gone;
	udi_gio_xfer_cb_t *x;		/* for transfers, buffers and timers */
	udi_buf_path_t	path;
	udi_mgmt_cb_t	*mgmt;		/* unbind, suspend or resume */
	const char	*why;		/* the bind fails */

	/* the engine */
	sn_fn_t		*next, *after;
	int		running;
	udi_ubit8_t	tx[HEADER + 256];
	udi_ubit32_t	tx_size, rx_size;
	udi_gio_op_t	op;
	udi_ubit32_t	params_lo, params_hi;
	udi_status_t	status;		/* of the last transfer or wait */
	udi_buf_t	*rx;		/* what it returned */
	udi_ubit32_t	rx_at;		/* the answer starts here */

	/* waiting for the chip */
	sn_fn_t		*wait_then;
	udi_ubit32_t	wait_left, wait_step;
	int		wait_fsr;

	/* starting the chip */
	sn_fn_t		*start_then;
	sn_sfdp_t	sfdp;
	udi_ubit8_t	basic[SFDP_BASIC];
	char		compatible[24];
	int		woken, identified, unlocked, cleared;
	udi_ubit8_t	sr;

	/* the child */
	int		child_bound;
	int		read_only;	/* something in it is protected */
	int		restart;	/* the chip's state is not known */
	int		suspended;
	int		resuming;	/* the chip is being started for it */
	udi_x_blk_info_cb_t *unbind_cb;
	udi_x_blk_event_cb_t *ev_cb;	/* NULL while it is out */
	udi_x_blk_io_cb_t *queue[QUEUE];
	unsigned	q_head, q_count;
	udi_ubit32_t	media_gen;
	int		told_gone, told_read_only, changed_info;

	/* the request */
	udi_x_blk_io_cb_t *io;
	udi_ubit32_t	start, pos, end;	/* bytes */
	udi_buf_t	*data;			/* what was read so far */
	udi_ubit32_t	chunk, seg;

	/* an erase unit of a write or discard */
	udi_ubit32_t	base, size;
	udi_ubit8_t	erase_op;
	udi_ubit32_t	to;		/* the request covers pos to here */
	udi_ubit32_t	at;		/* progress */
	udi_ubit32_t	word;		/* AAI: progress in the page */
	int		erased, kept, tries;
	udi_ubit8_t	changed[PAGES / 8];
	udi_ubit8_t	*keep[PIECES];
	udi_ubit32_t	n_keep;
	udi_ubit8_t	*work, *work2;	/* PIECE bytes each */
};

/* ---- the engine ------------------------------------------------------------- */

static void
go(sn_t *sn, sn_fn_t *fn)
{
	sn->next = fn;
	if (sn->running)
		return;
	sn->running = 1;
	while ((fn = sn->next) != NULL) {
		sn->next = NULL;
		fn(sn);
	}
	sn->running = 0;
}

static void send_buffer(sn_t *sn, udi_ubit32_t size);

static void
drop(sn_t *sn)
{
	if (sn->rx != NULL) {
		udi_buf_free(sn->rx);
		sn->rx = NULL;
	}
}

static void
transfer_done(udi_gio_xfer_cb_t *cb, udi_status_t status)
{
	sn_t *sn = UDI_GCB(cb)->context;

	sn->x = cb;
	sn->rx = cb->data_buf;
	cb->data_buf = NULL;
	if (status == UDI_OK &&
	    (sn->rx == NULL || sn->rx->buf_size != (udi_size_t)sn->tx_size + sn->rx_size))
		status = UDI_STAT_HW_PROBLEM;
	switch (status) {
	case UDI_STAT_NOT_RESPONDING:
		sn->gone = 1;
		break;
	case UDI_OK:
	case UDI_STAT_TIMEOUT:
		break;
	default:			/* means something else to our client */
		status = UDI_STAT_HW_PROBLEM;
	}
	sn->status = status;
	if (status == UDI_OK && sn->op == SPI_GIO_OP_SEND && sn->params_lo & SPI_GIO_HOLD) {
		/* the answer to what was sent */
		drop(sn);
		sn->op = SPI_GIO_OP_RECEIVE;
		sn->params_lo = 0;
		sn->tx_size = 0;
		sn->rx_size = sn->rx_at;
		sn->rx_at = 0;
		send_buffer(sn, sn->rx_size);
		return;
	}
	go(sn, sn->after);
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
got_header(udi_cb_t *gcb, udi_buf_t *buf)
{
	sn_t *sn = gcb->context;
	udi_gio_xfer_cb_t *x = sn->x;
	udi_gio_rw_params_t *params = x->tr_params;

	x->op = sn->op;
	x->data_buf = buf;
	params->offset_lo = sn->params_lo;
	params->offset_hi = sn->params_hi;
	udi_gio_xfer_req(x);
}

static void
got_buffer(udi_cb_t *gcb, udi_buf_t *buf)
{
	sn_t *sn = gcb->context;

	if (sn->tx_size == 0)
		got_header(gcb, buf);
	else
		udi_buf_write(got_header, gcb, sn->tx, sn->tx_size, buf, 0, sn->tx_size,
			      UDI_NULL_BUF_PATH);
}

/* What goes out while the chip answers does not matter. */
static void
send_buffer(sn_t *sn, udi_ubit32_t size)
{
	UDI_BUF_ALLOC(got_buffer, UDI_GCB(sn->x), NULL, size, sn->path);
}

/*
 * Send tx_size bytes of tx and receive rx_size more, in mode 0 and with the
 * chip selected all the time. The answer is in sn->rx from sn->rx_at on, until
 * the next transfer or drop().
 *
 * A controller with separate lines for both does it at once. For the others
 * these are two requests, and rx_at keeps the size of the second.
 */
static void
transfer(sn_t *sn, udi_ubit32_t tx_size, udi_ubit32_t rx_size, sn_fn_t *then)
{
	drop(sn);
	sn->after = then;
	sn->params_lo = 0;
	sn->params_hi = sn->hz;
	sn->tx_size = tx_size;
	if (sn->half) {
		sn->op = SPI_GIO_OP_SEND;
		if (rx_size != 0)
			sn->params_lo = SPI_GIO_HOLD;
		sn->rx_size = 0;
		sn->rx_at = rx_size;
		send_buffer(sn, tx_size);
		return;
	}
	sn->op = SPI_GIO_OP_XFER;
	sn->rx_size = rx_size;
	sn->rx_at = tx_size;
	send_buffer(sn, tx_size + rx_size);
}

/* The other requests of the controller, which only return something. */
static void
request(sn_t *sn, udi_gio_op_t op, udi_ubit32_t lo, udi_ubit32_t hi, udi_ubit32_t size,
	sn_fn_t *then)
{
	drop(sn);
	sn->after = then;
	sn->op = op;
	sn->params_lo = lo;
	sn->params_hi = hi;
	sn->tx_size = 0;
	sn->rx_size = size;
	sn->rx_at = 0;
	send_buffer(sn, size);
}

static void
command(sn_t *sn, udi_ubit8_t op, udi_ubit32_t rx_size, sn_fn_t *then)
{
	sn->tx[0] = op;
	transfer(sn, 1, rx_size, then);
}

/* Put a command and an address into tx. The value is their length. */
static udi_ubit32_t
address(sn_t *sn, udi_ubit8_t op, udi_ubit32_t at)
{
	udi_ubit32_t n = sn->chip.address, i;

	sn->tx[0] = op;
	for (i = 0; i < n; i++)
		sn->tx[1 + i] = (udi_ubit8_t)(at >> 8 * (n - 1 - i));
	return 1 + n;
}

static void
received(sn_t *sn, udi_ubit32_t offset, udi_ubit32_t size, void *to)
{
	udi_buf_read(sn->rx, sn->rx_at + offset, size, to);
}

static void
timer_expired(udi_cb_t *gcb)
{
	sn_t *sn = gcb->context;

	go(sn, sn->after);
}

static void
delay(sn_t *sn, udi_ubit32_t us, sn_fn_t *then)
{
	udi_time_t t;

	sn->after = then;
	t.seconds = us / 1000000UL;
	t.nanoseconds = us % 1000000UL * 1000UL;
	udi_timer_start(timer_expired, UDI_GCB(sn->x), t);
}

/* ---- waiting for a program or erase to end ----------------------------------- */

static void wait_poll(sn_t *sn);

static void
wait_cleared(sn_t *sn)
{
	sn->status = UDI_X_BLK_STAT_MEDIUM;
	go(sn, sn->wait_then);
}

static void
wait_answer(sn_t *sn)
{
	udi_ubit8_t s;
	int ready, failed;

	if (sn->status != UDI_OK) {
		go(sn, sn->wait_then);
		return;
	}
	received(sn, 0, 1, &s);
	if (sn->wait_fsr) {
		ready = (s & FSR_READY) != 0;
		/* All ones is nobody. */
		failed = s != 0xff && ready && (s & FSR_ERRORS) != 0;
		if (s == 0xff)
			ready = 0;
	} else {
		/* These chips stay busy after an error. */
		failed = (sn->chip.flags & CHIP_SRERR) && s != 0xff &&
			 (s & (SR_E_ERR | SR_P_ERR)) != 0;
		ready = !(s & SR_BUSY);
	}
	if (failed) {
		command(sn, sn->wait_fsr ? C_CLFSR : C_CLSR, 0, wait_cleared);
		return;
	}
	if (ready) {
		if (!sn->wait_fsr && (sn->chip.flags & CHIP_FSR)) {
			sn->wait_fsr = 1;
			go(sn, wait_poll);
			return;
		}
		sn->sr = s;
		go(sn, sn->wait_then);
		return;
	}
	if (sn->wait_left == 0) {
		sn->status = UDI_STAT_TIMEOUT;
		go(sn, sn->wait_then);
		return;
	}
	if (sn->wait_step > sn->wait_left)
		sn->wait_step = sn->wait_left;
	sn->wait_left -= sn->wait_step;
	delay(sn, sn->wait_step, wait_poll);
	if (sn->wait_step < 10000)
		sn->wait_step *= 2;
}

static void
wait_poll(sn_t *sn)
{
	command(sn, sn->wait_fsr ? C_RDFSR : C_RDSR, 1, wait_answer);
}

/* The status is UDI_OK, TIMEOUT, MEDIUM if the chip reports a failure, or the
 * controller's. */
static void
wait(sn_t *sn, udi_ubit32_t us, sn_fn_t *then)
{
	sn->wait_then = then;
	sn->wait_left = us;
	sn->wait_step = 50;
	sn->wait_fsr = 0;
	go(sn, wait_poll);
}

/* The longest that an erase of so many bytes takes. */
static udi_ubit32_t
erase_time(udi_ubit32_t size)
{
	return size <= 0x1000 ? ERASE_4K_US : size <= 0x10000UL ? ERASE_64K_US : ERASE_US;
}

/* ---- starting the chip: at bind, after a resume and after an error ------------ */

static void
start_end(sn_t *sn, const char *why, udi_status_t status)
{
	drop(sn);
	sn->why = why;
	sn->status = status;
	go(sn, sn->start_then);
}

static void start_ready(sn_t *sn);

/* The chip may still do what it was told before. */
static udi_ubit32_t
start_time(sn_t *sn)
{
	if (sn->chip.flags & CHIP_EEPROM)
		return PROGRAM_US;
	return erase_time(sn->chip.block_op != 0 ? sn->chip.block : sn->chip.unit);
}

static void
start_done(sn_t *sn)
{
	udi_ubit8_t s;

	if (sn->status != UDI_OK) {
		start_end(sn, "the controller failed", sn->status);
		return;
	}
	if (sn->chip.flags & CHIP_FSR && sn->chip.flags & CHIP_4MODE) {
		received(sn, 0, 1, &s);
		if (!(s & FSR_4BYTE)) {
			start_end(sn, "no 4-byte addresses", UDI_STAT_HW_PROBLEM);
			return;
		}
	}
	sn->restart = 0;
	start_end(sn, NULL, UDI_OK);
}

static void
start_check_mode(sn_t *sn)
{
	if (sn->status == UDI_OK && sn->chip.flags & CHIP_FSR)
		command(sn, C_RDFSR, 1, start_done);
	else
		go(sn, start_done);
}

static void
start_wrdi(sn_t *sn)
{
	if (sn->status == UDI_OK)
		command(sn, C_WRDI, 0, start_check_mode);
	else
		go(sn, start_done);
}

static void
start_en4b(sn_t *sn)
{
	if (sn->status == UDI_OK)
		command(sn, C_EN4B, 0, start_wrdi);
	else
		go(sn, start_done);
}

static void
start_unlocked(sn_t *sn)
{
	sn->unlocked = 1;
	if (sn->status == UDI_OK)
		wait(sn, PROGRAM_US, start_ready);
	else
		go(sn, start_ready);
}

static void
start_unlock(sn_t *sn)
{
	if (sn->status != UDI_OK) {
		go(sn, start_ready);
		return;
	}
	sn->tx[0] = C_WRSR;
	sn->tx[1] = 0;
	transfer(sn, 2, 0, start_unlocked);
}

/* The chip answers and is not busy. sn->sr is its status, unless it has a
 * flag status, which took its place: read it for the protection bits. */
static void
start_status(sn_t *sn)
{
	udi_ubit8_t s;

	if (sn->status != UDI_OK) {
		start_end(sn, "the controller failed", sn->status);
		return;
	}
	received(sn, 0, 1, &s);
	sn->sr = s;
	/* Some chips protect themselves at each power-up. If the status is
	 * locked as well, somebody did it on purpose. */
	if (sn->chip.flags & CHIP_VOLATILE && s & sn->chip.protect && !(s & SR_LOCK) &&
	    !sn->unlocked) {
		command(sn, C_WREN, 0, start_unlock);
		return;
	}
	/* Which part is protected differs from chip to chip. Take all. */
	sn->read_only = (s & sn->chip.protect) != 0;
	if (sn->chip.flags & CHIP_EEPROM && (s == 0xff || !(s & SR_WEL)))
		start_end(sn, "no chip answers", UDI_STAT_HW_PROBLEM);
	else if (sn->chip.flags & CHIP_EEPROM)
		go(sn, start_wrdi);
	else if (sn->chip.flags & CHIP_4MODE)
		command(sn, C_WREN, 0, start_en4b);
	else
		go(sn, start_done);
}

static void
start_sr(sn_t *sn)
{
	if (sn->status == UDI_OK)
		command(sn, C_RDSR, 1, start_status);
	else
		go(sn, start_status);
}

static void
start_ready(sn_t *sn)
{
	if (sn->status == UDI_X_BLK_STAT_MEDIUM && !sn->cleared) {
		/* The error of whoever used the chip before. It is cleared now. */
		sn->cleared = 1;
		wait(sn, start_time(sn), start_ready);
		return;
	}
	if (sn->status != UDI_OK) {
		start_end(sn, sn->status == UDI_STAT_TIMEOUT ? "the chip stays busy or is absent" :
			  "the controller failed", sn->status);
		return;
	}
	/* An EEPROM has no ID. That it takes this shows that it is there. */
	if (sn->chip.flags & CHIP_EEPROM)
		command(sn, C_WREN, 0, start_sr);
	else
		go(sn, start_sr);
}

static void
start_wait(sn_t *sn)
{
	if (sn->status != UDI_OK) {
		start_end(sn, "the controller failed", sn->status);
		return;
	}
	sn->unlocked = sn->cleared = 0;
	wait(sn, start_time(sn), start_ready);
}

static void
start_known(sn_t *sn)
{
	sn->identified = 1;
	/* Also ends an AAI sequence that an error left behind. */
	command(sn, C_WRDI, 0, start_wait);
}

static void
got_dataflash(sn_t *sn)
{
	udi_ubit8_t s = 0xff;

	if (sn->status == UDI_OK)
		received(sn, 0, 1, &s);
	/* A real AT45DB081D has its size in here. It has pages of 264 bytes
	 * and other commands. Do not touch it. */
	if (s != 0) {
		start_end(sn, "a DataFlash, which this driver does not support",
			  sn->status == UDI_OK ? UDI_STAT_CANNOT_BIND : sn->status);
		return;
	}
	go(sn, start_known);
}

static void
use_sfdp(sn_t *sn, const udi_ubit8_t *four)
{
	if (!sn_chip_from_sfdp(sn->id, sn->basic, sn->sfdp.basic_size, four, &sn->chip)) {
		start_end(sn, "unusable SFDP tables", UDI_STAT_CANNOT_BIND);
		return;
	}
	go(sn, start_known);
}

static void
got_four(sn_t *sn)
{
	udi_ubit8_t four[SFDP_FOUR];

	if (sn->status != UDI_OK) {
		start_end(sn, "the controller failed", sn->status);
		return;
	}
	received(sn, 0, SFDP_FOUR, four);
	use_sfdp(sn, four);
}

/* Always 3 address bytes, and one byte before the answer. */
static void
read_sfdp(sn_t *sn, udi_ubit32_t at, udi_ubit32_t size, sn_fn_t *then)
{
	sn->tx[0] = C_RDSFDP;
	sn->tx[1] = (udi_ubit8_t)(at >> 16);
	sn->tx[2] = (udi_ubit8_t)(at >> 8);
	sn->tx[3] = (udi_ubit8_t)at;
	sn->tx[4] = 0;
	transfer(sn, 5, size, then);
}

static void
got_basic(sn_t *sn)
{
	if (sn->status != UDI_OK) {
		start_end(sn, "the controller failed", sn->status);
		return;
	}
	received(sn, 0, sn->sfdp.basic_size, sn->basic);
	if (sn->sfdp.four != 0)
		read_sfdp(sn, sn->sfdp.four, SFDP_FOUR, got_four);
	else
		use_sfdp(sn, NULL);
}

static void
got_sfdp(sn_t *sn)
{
	udi_ubit8_t head[SFDP_HEAD];

	if (sn->status != UDI_OK) {
		start_end(sn, "the controller failed", sn->status);
		return;
	}
	received(sn, 0, SFDP_HEAD, head);
	if (!sn_sfdp_head(head, &sn->sfdp)) {
		start_end(sn, "an unknown chip without SFDP", UDI_STAT_CANNOT_BIND);
		return;
	}
	read_sfdp(sn, sn->sfdp.basic, sn->sfdp.basic_size, got_basic);
}

static void start_id(sn_t *sn);

static void
got_id(sn_t *sn)
{
	udi_ubit8_t id[ID_SIZE];

	if (sn->status != UDI_OK) {
		start_end(sn, "the controller failed", sn->status);
		return;
	}
	received(sn, 0, ID_SIZE, id);
	if (sn->identified) {
		if (udi_memcmp(id, sn->id, ID_SIZE) != 0)
			start_end(sn, "another chip or none", UDI_STAT_HW_PROBLEM);
		else
			go(sn, start_known);
		return;
	}
	if ((id[0] == 0 || id[0] == 0xff) && id[1] == id[0] && id[2] == id[0]) {
		if (sn->woken) {
			start_end(sn, "no chip answers", UDI_STAT_CANNOT_BIND);
			return;
		}
		/* It may be in deep power-down, where it ignores all else. */
		sn->woken = 1;
		command(sn, C_RES, 0, start_id);
		return;
	}
	udi_memcpy(sn->id, id, ID_SIZE);
	if (!sn_chip_from_id(id, &sn->chip))
		read_sfdp(sn, 0, SFDP_HEAD, got_sfdp);
	else if (id[0] == 0x1f && id[1] == 0x25)
		command(sn, C_AT45SR, 1, got_dataflash);
	else
		go(sn, start_known);
}

static void
start_read_id(sn_t *sn)
{
	command(sn, C_RDID, ID_SIZE, got_id);
}

static void
start_id(sn_t *sn)
{
	if (sn->status != UDI_OK)
		start_end(sn, "the controller failed", sn->status);
	else if (sn->woken)
		delay(sn, 100, start_read_id);
	else
		go(sn, start_read_id);
}

/* Identify the chip, wait until it is ready, look at its protection and set
 * the address mode. Then sn->status tells the result, and sn->why. */
static void
start_chip(sn_t *sn, sn_fn_t *then)
{
	sn->start_then = then;
	sn->restart = 1;
	sn->woken = 0;
	sn->status = UDI_OK;
	if (sn->chip.flags & CHIP_EEPROM)
		go(sn, start_known);
	else
		go(sn, start_id);
}

/* ---- requests: the end ------------------------------------------------------- */

static void next_request(sn_t *sn);
static void try_unbind_child(sn_t *sn);

static void
finish(sn_t *sn, udi_status_t status)
{
	udi_x_blk_io_cb_t *io = sn->io;

	drop(sn);
	if (sn->data != NULL) {
		if (status == UDI_OK)
			io->data_buf = sn->data;
		else
			udi_buf_free(sn->data);
		sn->data = NULL;
	}
	if (status != UDI_OK && status != UDI_STAT_TERMINATED)
		sn->restart = 1;	/* look at the chip before the next one */
	if (sn->gone && status != UDI_STAT_TERMINATED)
		status = UDI_STAT_NOT_RESPONDING;
	io->done = status == UDI_OK ? io->count : (sn->pos - sn->start) / BLOCK;
	if (io->op == UDI_X_BLK_OP_READ && status != UDI_OK)
		io->done = 0;		/* the data is not returned */
	io->detail = sn->sr;
	sn->io = NULL;
	udi_x_blk_io_ack(io, status);
	go(sn, next_request);
}

/* ---- read ---------------------------------------------------------------------- */

static udi_ubit32_t
least(udi_ubit32_t a, udi_ubit32_t b)
{
	return a < b ? a : b;
}

/* Read up to limit bytes, or fewer if the controller or the chip wants so. */
static void
read_flash(sn_t *sn, udi_ubit32_t at, udi_ubit32_t limit, sn_fn_t *then)
{
	udi_ubit32_t n = least(limit, sn->chunk);

	sn->seg = least(n, DIE - at % DIE);
	if (sn->flash && sn->chip.address > 2)
		request(sn, SPI_GIO_OP_READ_FLASH, at,
			SPI_FLASH_READ(sn->chip.read_op, 0, sn->hz / 1000) |
			(sn->chip.address == 4 ? SPI_FLASH_ADDR4 : 0), sn->seg, then);
	else
		transfer(sn, address(sn, sn->chip.read_op, at), sn->seg, then);
}

static void read_next(sn_t *sn);

static void
read_appended(udi_cb_t *gcb, udi_buf_t *buf)
{
	sn_t *sn = gcb->context;

	sn->data = buf;
	sn->pos += sn->seg;
	go(sn, read_next);
}

static void
read_got(sn_t *sn)
{
	if (sn->status != UDI_OK) {
		finish(sn, sn->status);
		return;
	}
	udi_buf_copy(read_appended, UDI_GCB(sn->x), sn->rx, sn->rx_at, sn->seg, sn->data,
		     sn->data != NULL ? sn->pos - sn->start : 0, 0, sn->path);
}

static void
read_next(sn_t *sn)
{
	if (sn->pos == sn->end)
		finish(sn, UDI_OK);
	else if (sn->unbind_cb != NULL)
		finish(sn, UDI_STAT_TERMINATED);
	else
		read_flash(sn, sn->pos, sn->end - sn->pos, read_got);
}

/* ---- write and discard: one erase unit after the other --------------------------- */

static void unit_next(sn_t *sn);
static void unit_keep(sn_t *sn);
static void unit_program(sn_t *sn);
static void unit_verify(sn_t *sn);

/* What the chip shall hold afterwards, from the request or as it was before. */
static void
wanted(sn_t *sn, udi_ubit32_t at, udi_ubit32_t size, udi_ubit8_t *to)
{
	udi_ubit32_t n, off;

	for (; size != 0; at += n, to += n, size -= n) {
		if (sn->io->op == UDI_X_BLK_OP_DISCARD) {
			n = size;
			udi_memset(to, 0xff, n);
		} else if (at >= sn->pos && at < sn->to) {
			n = least(size, sn->to - at);
			udi_buf_read(sn->io->data_buf, at - sn->start, n, to);
		} else {
			off = at - sn->base;
			n = least(size, PIECE - off % PIECE);
			if (at < sn->pos)
				n = least(n, sn->pos - at);
			udi_memcpy(to, sn->keep[off / PIECE] + off % PIECE, n);
		}
	}
}

static int
blank(const udi_ubit8_t *p, udi_ubit32_t n)
{
	while (n != 0 && *p == 0xff)
		p++, n--;
	return n == 0;
}

/* One more attempt is worth it: if the unit was erased, what it held is still
 * in memory. */
static void
unit_failed(sn_t *sn)
{
	if (!sn->gone && sn->tries++ == 0) {
		sn->at = sn->base;
		start_chip(sn, sn->chip.flags & CHIP_EEPROM ? unit_program : unit_keep);
		return;
	}
	if (sn->erased)
		udi_debug_printf("spinor: the erase unit at 0x%x is damaged\n",
				 (unsigned)sn->base);
	finish(sn, sn->status);
}

/* -- read it back */

static void
verify_got(sn_t *sn)
{
	if (sn->status != UDI_OK) {
		unit_failed(sn);
		return;
	}
	received(sn, 0, sn->seg, sn->work);
	wanted(sn, sn->at, sn->seg, sn->work2);
	if (udi_memcmp(sn->work, sn->work2, sn->seg) != 0) {
		sn->status = UDI_X_BLK_STAT_MEDIUM;
		unit_failed(sn);
		return;
	}
	sn->at += sn->seg;
	go(sn, unit_verify);
}

static void
unit_verify(sn_t *sn)
{
	udi_ubit32_t end = sn->erased ? sn->base + sn->size : sn->to;

	if (sn->at == end) {
		sn->pos = sn->to;
		go(sn, unit_next);
		return;
	}
	read_flash(sn, sn->at, least(end - sn->at, PIECE), verify_got);
}

/* -- program */

static void
page_programmed(sn_t *sn)
{
	if (sn->status == UDI_OK)
		sn->at += sn->chip.page;
	go(sn, unit_program);
}

static void
page_wait(sn_t *sn)
{
	if (sn->status == UDI_OK)
		wait(sn, PROGRAM_US, page_programmed);
	else
		unit_failed(sn);
}

static void
page_send(sn_t *sn)
{
	udi_ubit32_t n = address(sn, sn->chip.prog_op, sn->at);

	if (sn->status != UDI_OK) {
		unit_failed(sn);
		return;
	}
	udi_memcpy(sn->tx + n, sn->work2, sn->chip.page);
	transfer(sn, n + sn->chip.page, 0, page_wait);
}

/* SST's older chips take two bytes with the address and then two at a time.
 * Write disable ends it. */
static void aai_word(sn_t *sn);

static void
aai_wait(sn_t *sn)
{
	if (sn->status == UDI_OK)
		wait(sn, PROGRAM_US, aai_word);
	else
		unit_failed(sn);
}

static void
aai_word(sn_t *sn)
{
	udi_ubit32_t n = 1;

	if (sn->status != UDI_OK) {
		unit_failed(sn);
		return;
	}
	if (sn->word == sn->chip.page) {
		command(sn, C_WRDI, 0, page_programmed);
		return;
	}
	if (sn->word == 0)
		n = address(sn, C_AAI, sn->at);
	sn->tx[0] = C_AAI;
	sn->tx[n] = sn->work2[sn->word];
	sn->tx[n + 1] = sn->work2[sn->word + 1];
	sn->word += 2;
	transfer(sn, n + 2, 0, aai_wait);
}

/* Go on to the next page that needs it, up to the end of the unit, or of what
 * the request covers if nothing was erased. */
static void
unit_program(sn_t *sn)
{
	udi_ubit32_t end = sn->erased ? sn->base + sn->size : sn->to, page = sn->chip.page, n;

	if (sn->status != UDI_OK) {
		unit_failed(sn);
		return;
	}
	for (; sn->at < end; sn->at += page) {
		if (!sn->erased) {
			n = (sn->at - sn->pos) / page;
			if (!(sn->changed[n / 8] >> n % 8 & 1))
				continue;
		}
		wanted(sn, sn->at, page, sn->work2);
		if (!sn->erased || !blank(sn->work2, page)) {
			sn->word = 0;
			command(sn, C_WREN, 0, sn->chip.flags & CHIP_AAI ? aai_word : page_send);
			return;
		}
	}
	sn->at = sn->erased ? sn->base : sn->pos;
	go(sn, unit_verify);
}

/* -- erase */

static void
erase_wait(sn_t *sn)
{
	sn->at = sn->base;
	if (sn->status == UDI_OK)
		wait(sn, erase_time(sn->size), unit_program);
	else
		unit_failed(sn);
}

static void
erase_send(sn_t *sn)
{
	if (sn->status != UDI_OK) {
		unit_failed(sn);
		return;
	}
	sn->erased = 1;
	transfer(sn, address(sn, sn->erase_op, sn->base), 0, erase_wait);
}

/* -- keep what the request does not cover */

static void
keep_got(sn_t *sn)
{
	udi_ubit32_t off = sn->at - sn->base;

	if (sn->status == UDI_OK) {
		received(sn, 0, sn->seg, sn->keep[off / PIECE] + off % PIECE);
		sn->at += sn->seg;
	}
	go(sn, unit_keep);
}

/* sn->at runs from sn->base. */
static void
unit_keep(sn_t *sn)
{
	udi_ubit32_t off;

	if (sn->status != UDI_OK) {
		unit_failed(sn);
		return;
	}
	if (sn->read_only) {		/* found out in a new start */
		finish(sn, UDI_X_BLK_STAT_READ_ONLY);
		return;
	}
	if (sn->at == sn->pos)
		sn->at = sn->to;
	off = sn->at - sn->base;
	if (sn->kept || off == sn->size) {
		sn->kept = 1;
		command(sn, C_WREN, 0, erase_send);
		return;
	}
	off = PIECE - off % PIECE;
	if (sn->at < sn->pos)
		off = least(off, sn->pos - sn->at);
	else
		off = least(off, sn->base + sn->size - sn->at);
	read_flash(sn, sn->at, off, keep_got);
}

/* -- compare: is there anything to do, and does it need an erase? */

static void unit_compare(sn_t *sn);

static void
compare_got(sn_t *sn)
{
	udi_ubit32_t i, n;
	int erase = 0;

	if (sn->status != UDI_OK) {
		unit_failed(sn);
		return;
	}
	received(sn, 0, sn->seg, sn->work);
	wanted(sn, sn->at, sn->seg, sn->work2);
	for (i = 0; i < sn->seg; i++) {
		if (sn->work[i] == sn->work2[i])
			continue;
		if (sn->work2[i] & ~sn->work[i])
			erase = 1;
		n = (sn->at + i - sn->pos) / sn->chip.page;
		sn->changed[n / 8] |= (udi_ubit8_t)(1U << n % 8);
	}
	sn->at += sn->seg;
	if (erase && !(sn->chip.flags & CHIP_EEPROM)) {
		sn->at = sn->base;
		go(sn, unit_keep);
		return;
	}
	go(sn, unit_compare);
}

static void
unit_compare(sn_t *sn)
{
	if (sn->at != sn->to) {
		read_flash(sn, sn->at, least(sn->to - sn->at, PIECE), compare_got);
		return;
	}
	sn->at = sn->pos;
	sn->status = UDI_OK;
	go(sn, unit_program);		/* only what changed */
}

static void
unit_next(sn_t *sn)
{
	udi_ubit32_t left = sn->end - sn->pos;

	if (left == 0) {
		finish(sn, UDI_OK);
		return;
	}
	if (sn->unbind_cb != NULL) {
		finish(sn, UDI_STAT_TERMINATED);
		return;
	}
	if (sn->chip.flags & CHIP_EEPROM) {
		sn->size = left;
	} else if (sn->chip.block_op != 0 && sn->pos % sn->chip.block == 0 &&
		   left >= sn->chip.block) {
		sn->size = sn->chip.block;
		sn->erase_op = sn->chip.block_op;
	} else {
		sn->size = sn->chip.unit;
		sn->erase_op = sn->chip.unit_op;
	}
	sn->base = sn->chip.flags & CHIP_EEPROM ? sn->pos : sn->pos - sn->pos % sn->size;
	sn->to = least(sn->end, sn->base + sn->size);
	sn->erased = sn->kept = sn->tries = 0;
	udi_memset(sn->changed, 0, sizeof sn->changed);
	sn->at = sn->pos;
	go(sn, sn->io->op == UDI_X_BLK_OP_DISCARD ? unit_keep : unit_compare);
}

/* ---- the queue ------------------------------------------------------------------ */

static void
send_event(sn_t *sn)
{
	udi_x_blk_event_cb_t *cb = sn->ev_cb;

	if (cb == NULL || !sn->child_bound || sn->unbind_cb != NULL)
		return;			/* event_res looks again */
	if (sn->gone && !sn->told_gone) {
		sn->told_gone = 1;
		cb->event = UDI_X_BLK_EV_GONE;
	} else if (sn->changed_info && !sn->gone) {
		sn->changed_info = 0;
		cb->event = UDI_X_BLK_EV_CHANGED;
	} else {
		return;
	}
	udi_memset(cb->reserved, 0, sizeof cb->reserved);
	cb->media_gen = sn->media_gen;
	udi_x_mono_now(&cb->when);
	sn->ev_cb = NULL;
	udi_x_blk_event_ind(cb);
}

/* The chip was started again. Its protection may be another one. */
static void
note_protection(sn_t *sn)
{
	if (sn->read_only == sn->told_read_only)
		return;
	sn->told_read_only = sn->read_only;
	sn->media_gen++;
	sn->changed_info = 1;
	send_event(sn);
}

static void
refuse(udi_x_blk_io_cb_t *io, udi_status_t status)
{
	io->done = 0;
	io->detail = 0;
	udi_x_blk_io_ack(io, status);
}

static udi_x_blk_io_cb_t *
dequeue(sn_t *sn)
{
	udi_x_blk_io_cb_t *io = sn->queue[sn->q_head];

	sn->q_head = (sn->q_head + 1) % QUEUE;
	sn->q_count--;
	return io;
}

static void
run_request(sn_t *sn)
{
	udi_x_blk_io_cb_t *io = sn->io;
	udi_ubit32_t unit = sn->chip.unit;

	if (sn->status != UDI_OK) {		/* the chip did not start */
		finish(sn, sn->status);
		return;
	}
	note_protection(sn);
	switch (io->op) {
	case UDI_X_BLK_OP_READ:
		go(sn, read_next);
		return;
	case UDI_X_BLK_OP_DISCARD:
		/* The units that lie in the range as a whole. The rest stays
		 * as it is: a discard is a hint. */
		sn->pos += (unit - sn->pos % unit) % unit;
		sn->end -= sn->end % unit;
		if (sn->pos >= sn->end)
			sn->pos = sn->end = sn->start;
		/* FALLTHROUGH */
	case UDI_X_BLK_OP_WRITE:
		if (sn->read_only)
			finish(sn, UDI_X_BLK_STAT_READ_ONLY);
		else
			go(sn, unit_next);
		return;
	default:				/* FLUSH: nothing is held back */
		finish(sn, UDI_OK);
	}
}

static void
suspend_ack(sn_t *sn)
{
	udi_mgmt_cb_t *cb = sn->mgmt;

	sn->mgmt = NULL;
	udi_devmgmt_ack(cb, 0, UDI_OK);
}

static void
next_request(sn_t *sn)
{
	udi_x_blk_io_cb_t *io;

	if (sn->io != NULL || sn->resuming)
		return;			/* finish() or resumed() looks again */
	if (sn->suspended) {
		if (sn->mgmt != NULL)
			suspend_ack(sn);
	} else {
		while (sn->gone && sn->q_count != 0)
			refuse(dequeue(sn), UDI_STAT_NOT_RESPONDING);
		if (sn->q_count != 0) {
			sn->io = io = dequeue(sn);
			sn->start = sn->pos = io->lba_lo * BLOCK;
			sn->end = sn->start + io->count * BLOCK;
			sn->status = UDI_OK;
			if (io->op == UDI_X_BLK_OP_READ && io->data_buf != NULL) {
				udi_buf_free(io->data_buf);
				io->data_buf = NULL;
			}
			if (sn->restart)
				start_chip(sn, run_request);
			else
				go(sn, run_request);
			return;
		}
	}
	send_event(sn);
	try_unbind_child(sn);
}

/* ---- udi_x_blk provider ------------------------------------------------------------ */

static void
fill_info(sn_t *sn, udi_x_blk_info_cb_t *cb)
{
	static const char hex[] = "0123456789ABCDEF";
	const sn_chip_t *chip = &sn->chip;
	char *p = (char *)cb->ident;
	unsigned i;

	cb->meta_version = UDI_X_BLK_VERSION;
	cb->max_req = QUEUE;
	cb->n_ind = 1;
	cb->instance_flags = 0;
	cb->flags = sn->read_only ? UDI_X_BLK_F_READ_ONLY : 0;
	if (sn->gone)
		cb->flags |= UDI_X_BLK_F_GONE;
	cb->block_size = BLOCK;
	cb->blocks_lo = chip->size / BLOCK;
	cb->blocks_hi = 0;
	cb->media_gen = sn->media_gen;
	cb->max_transfer = least(MAX_XFER / BLOCK, cb->blocks_lo);
	cb->opt_transfer = 0;
	cb->max_discard = cb->discard_gran = 0;
	cb->align_offset = 0;
	cb->phys_shift = 0;
	cb->reserved = 0;
	if (chip->unit != 0) {
		cb->flags |= UDI_X_BLK_F_DISCARD;
		cb->opt_transfer = least(chip->unit / BLOCK, cb->max_transfer);
		cb->max_discard = least(MAX_DISCARD, cb->blocks_lo);
		cb->discard_gran = chip->unit / BLOCK;
		while ((BLOCK << cb->phys_shift) < chip->unit)
			cb->phys_shift++;
	}
	udi_memset(p, 0, sizeof cb->ident);
	if (chip->name != NULL) {
		udi_strcpy(p, chip->name);
	} else {
		udi_strcpy(p, "SPI NOR ");
		for (i = 0; i < 6; i++)
			p[8 + i] = hex[sn->id[i / 2] >> (i % 2 ? 0 : 4) & 15];
	}
}

static void
blk_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

static void
got_event_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	udi_x_blk_info_cb_t *cb = UDI_MCB(gcb, udi_x_blk_info_cb_t);
	udi_child_chan_context_t *channel = gcb->context;
	sn_t *sn = channel->rdata;

	new_cb->context = channel;
	sn->ev_cb = UDI_MCB(new_cb, udi_x_blk_event_cb_t);
	sn->child_bound = 1;
	fill_info(sn, cb);
	udi_x_blk_bind_ack(cb, UDI_OK);
	send_event(sn);
}

static sn_t *
sn_of(udi_cb_t *gcb)
{
	udi_child_chan_context_t *channel = gcb->context;

	return channel->rdata;
}

static void
blk_bind_req(udi_x_blk_info_cb_t *cb)
{
	sn_t *sn = sn_of(UDI_GCB(cb));

	if (cb->meta_version != UDI_X_BLK_VERSION || sn->child_bound) {
		udi_status_t status = sn->child_bound ? UDI_STAT_CANNOT_BIND : UDI_STAT_ATTR_MISMATCH;

		cb->meta_version = UDI_X_BLK_VERSION;
		udi_x_blk_bind_ack(cb, status);
		return;
	}
	udi_cb_alloc(got_event_cb, UDI_GCB(cb), CB_EVENT, UDI_GCB(cb)->channel);
}

static void
try_unbind_child(sn_t *sn)
{
	udi_x_blk_info_cb_t *cb = sn->unbind_cb;

	if (cb == NULL || sn->io != NULL || sn->ev_cb == NULL)
		return;
	sn->unbind_cb = NULL;
	udi_cb_free(UDI_GCB(sn->ev_cb));
	sn->ev_cb = NULL;
	sn->child_bound = 0;
	udi_x_blk_unbind_ack(cb);
}

/* A read under way ends soon, a write after the erase unit it is in. Stopping
 * there would lose what the unit held. */
static void
blk_unbind_req(udi_x_blk_info_cb_t *cb)
{
	sn_t *sn = sn_of(UDI_GCB(cb));

	sn->unbind_cb = cb;
	while (sn->q_count != 0)
		refuse(dequeue(sn), UDI_STAT_TERMINATED);
	try_unbind_child(sn);
}

static void
blk_info_req(udi_x_blk_info_cb_t *cb)
{
	fill_info(sn_of(UDI_GCB(cb)), cb);
	udi_x_blk_info_ack(cb, UDI_OK);
}

static udi_status_t
check(sn_t *sn, const udi_x_blk_io_cb_t *io)
{
	udi_ubit32_t blocks = sn->chip.size / BLOCK, limit = least(MAX_XFER / BLOCK, blocks);

	if (sn->unbind_cb != NULL)
		return UDI_STAT_TERMINATED;
	if (sn->gone)
		return UDI_STAT_NOT_RESPONDING;
	if (sn->q_count + (sn->io != NULL) >= QUEUE)
		return UDI_STAT_BUSY;
	switch (io->op) {
	case UDI_X_BLK_OP_FLUSH:
		if (io->flags || io->lba_lo || io->lba_hi || io->count)
			return UDI_STAT_NOT_UNDERSTOOD;
		return UDI_OK;
	case UDI_X_BLK_OP_DISCARD:
		if (sn->chip.unit == 0)
			return UDI_STAT_NOT_SUPPORTED;
		limit = least(MAX_DISCARD, blocks);
		/* FALLTHROUGH */
	case UDI_X_BLK_OP_READ:
		if (io->flags)
			return UDI_STAT_NOT_UNDERSTOOD;
		break;
	case UDI_X_BLK_OP_WRITE:
		if (io->flags & ~UDI_X_BLK_IO_FUA)
			return UDI_STAT_NOT_UNDERSTOOD;
		break;
	default:
		return UDI_STAT_NOT_SUPPORTED;
	}
	if (io->media_gen != 0 && io->media_gen != sn->media_gen)
		return UDI_X_BLK_STAT_MEDIA_CHANGED;
	if (io->lba_hi != 0 || io->count == 0 || io->lba_lo >= blocks ||
	    io->count > blocks - io->lba_lo)
		return UDI_X_BLK_STAT_RANGE;
	if (io->count > limit)
		return UDI_STAT_NOT_UNDERSTOOD;
	if (io->op == UDI_X_BLK_OP_READ)
		return UDI_OK;
	if (io->op == UDI_X_BLK_OP_WRITE &&
	    (io->data_buf == NULL || io->data_buf->buf_size != (udi_size_t)io->count * BLOCK))
		return UDI_STAT_NOT_UNDERSTOOD;
	return sn->read_only ? UDI_X_BLK_STAT_READ_ONLY : UDI_OK;
}

static void
blk_io_req(udi_x_blk_io_cb_t *io)
{
	sn_t *sn = sn_of(UDI_GCB(io));
	udi_status_t status = check(sn, io);

	if (status != UDI_OK) {
		refuse(io, status);
		return;
	}
	sn->queue[(sn->q_head + sn->q_count) % QUEUE] = io;
	sn->q_count++;
	if (sn->io == NULL)
		go(sn, next_request);
}

static void
blk_event_res(udi_x_blk_event_cb_t *cb)
{
	sn_t *sn = sn_of(UDI_GCB(cb));

	sn->ev_cb = cb;
	send_event(sn);
	try_unbind_child(sn);
}

/* ---- binding to the SPI controller ---------------------------------------------------- */

/* On failure the management agent unbinds next, which releases everything. */
static void
settle(sn_t *sn, const char *why, udi_status_t status)
{
	udi_channel_event_cb_t *cb = sn->bound_cb;

	sn->bound_cb = NULL;
	if (status != UDI_OK)
		udi_debug_printf("spinor: bind failed: %s\n", why);
	udi_channel_event_complete(cb, status);
}

static void
got_keep(udi_cb_t *gcb, void *mem)
{
	sn_t *sn = gcb->context;

	if (mem != NULL)
		sn->keep[sn->n_keep++] = mem;
	if (sn->n_keep < sn->chip.unit / PIECE) {
		udi_mem_alloc(got_keep, gcb, PIECE, UDI_MEM_NOZERO);
		return;
	}
	udi_debug_printf("spinor: %s%02x%02x%02x, %u KiB, erases %u KiB%s\n",
			 sn->chip.name == NULL ? "unnamed " : "", sn->id[0], sn->id[1], sn->id[2],
			 (unsigned)(sn->chip.size >> 10), (unsigned)(sn->chip.unit >> 10),
			 sn->read_only ? ", write-protected" : "");
	settle(sn, NULL, UDI_OK);
}

static void
chip_started(sn_t *sn)
{
	if (sn->status != UDI_OK) {
		settle(sn, sn->why, sn->status);
		return;
	}
	sn->told_read_only = sn->read_only;
	if (sn->max_length - HEADER < sn->chip.page) {
		settle(sn, "the controller's transfers are too short", UDI_STAT_CANNOT_BIND);
		return;
	}
	sn->chunk = least(READ_CHUNK, sn->max_length - HEADER);
	sn->chunk -= sn->chunk % sn->chip.page;
	got_keep(UDI_GCB(sn->x), NULL);
}

static udi_ubit32_t
limit(sn_t *sn, udi_ubit32_t which)
{
	udi_ubit8_t b[4];

	received(sn, which, 4, b);
	return b[0] | (udi_ubit32_t)b[1] << 8 | (udi_ubit32_t)b[2] << 16 | (udi_ubit32_t)b[3] << 24;
}

static void
got_limits(sn_t *sn)
{
	udi_ubit32_t most, flags;

	if (sn->status != UDI_OK) {
		settle(sn, "the controller has no limits", UDI_STAT_CANNOT_BIND);
		return;
	}
	/* The chip select frames each command. */
	flags = limit(sn, SPI_LIM_FLAGS);
	sn->half = (flags & SPI_LIM_F_HALF) != 0;
	sn->flash = (flags & SPI_LIM_F_FLASH) != 0;
	if (flags & SPI_LIM_F_GAPS) {
		settle(sn, "the chip select may go away between bytes", UDI_STAT_CANNOT_BIND);
		return;
	}
	sn->hz = sn->chip.flags & CHIP_EEPROM ? EEPROM_HZ : FLASH_HZ;
	most = limit(sn, SPI_LIM_MAX_HZ);
	if (most != 0)
		sn->hz = least(sn->hz, most);
	if (sn->hz < 1000 || sn->hz < limit(sn, SPI_LIM_MIN_HZ)) {
		settle(sn, "no suitable clock", UDI_STAT_CANNOT_BIND);
		return;
	}
	if (sn->max_length < 128) {
		settle(sn, "the controller's transfers are too short", UDI_STAT_CANNOT_BIND);
		return;
	}
	start_chip(sn, chip_started);
}

static void
got_compatible(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t size)
{
	sn_t *sn = gcb->context;

	if (type != UDI_ATTR_STRING || size > sizeof sn->compatible)
		size = 0;
	sn->compatible[size != 0 ? size - 1 : 0] = '\0';
	(void)sn_chip_from_name(sn->compatible, &sn->chip);
	request(sn, SPI_GIO_OP_LIMITS, 0, 0, SPI_LIMITS_SIZE, got_limits);
}

static void
got_work(udi_cb_t *gcb, void *mem)
{
	sn_t *sn = gcb->context;

	if (sn->work == NULL) {
		sn->work = mem;
		udi_mem_alloc(got_work, gcb, PIECE, UDI_MEM_NOZERO);
		return;
	}
	sn->work2 = mem;
	udi_instance_attr_get(got_compatible, gcb, "compatible", 0, sn->compatible,
			      sizeof sn->compatible);
}

static void
got_path(udi_cb_t *gcb, udi_buf_path_t path)
{
	sn_t *sn = gcb->context;

	sn->path = path;
	udi_mem_alloc(got_work, gcb, PIECE, UDI_MEM_NOZERO);
}

static void
got_xfer_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	sn_t *sn = gcb->context;

	new_cb->context = sn;
	sn->x = UDI_MCB(new_cb, udi_gio_xfer_cb_t);
	sn->x->data_buf = NULL;
	udi_buf_path_alloc(got_path, new_cb);
}

static void
gio_bind_ack(udi_gio_bind_cb_t *cb, udi_ubit32_t size_lo, udi_ubit32_t size_hi, udi_status_t status)
{
	sn_t *sn = UDI_GCB(cb)->context;

	sn->bind_cb = cb;
	if (status != UDI_OK) {
		settle(sn, "the controller refused", status);
		return;
	}
	sn->gio_bound = 1;
	sn->max_length = size_hi != 0 ? 0xffffffffUL : size_lo;
	udi_cb_alloc(got_xfer_cb, UDI_GCB(cb), CB_XFER, UDI_GCB(cb)->channel);
}

static void
gio_channel_event_ind(udi_channel_event_cb_t *cb)
{
	sn_t *sn = UDI_GCB(cb)->context;

	if (cb->event != UDI_CHANNEL_BOUND) {
		if (cb->event == UDI_CHANNEL_CLOSED)
			sn->gone = 1;
		udi_channel_event_complete(cb, UDI_OK);
		if (sn->gone && sn->child_bound && sn->io == NULL)
			go(sn, next_request);	/* which tells the child */
		return;
	}
	sn->bound_cb = cb;
	sn->path = UDI_NULL_BUF_PATH;
	sn->media_gen = 1;
	udi_gio_bind_req(UDI_MCB(cb->params.parent_bound.bind_cb, udi_gio_bind_cb_t));
}

static void
gio_unbind_ack(udi_gio_bind_cb_t *cb)
{
	sn_t *sn = UDI_GCB(cb)->context;

	sn->bind_cb = cb;
	sn->gio_bound = 0;
	suspend_ack(sn);
}

static void
gio_event_ind(udi_gio_event_cb_t *cb)
{
	udi_gio_event_res(cb);
}

/* ---- management ------------------------------------------------------------------------- */

static void
usage_ind(udi_usage_cb_t *cb, udi_ubit8_t level)
{
	(void)level;
	udi_usage_res(cb);
}

static void
attr_string(udi_instance_attr_list_t *a, const char *name, const char *value)
{
	udi_strcpy(a->attr_name, name);
	udi_strcpy((char *)a->attr_value, value);
	a->attr_length = (udi_ubit8_t)(udi_strlen(value) + 1);
	a->attr_type = UDI_ATTR_STRING;
}

static void
enumerate_req(udi_enumerate_cb_t *cb, udi_ubit8_t level)
{
	sn_t *sn = UDI_GCB(cb)->context;
	udi_instance_attr_list_t *a = cb->attr_list;

	switch (level) {
	case UDI_ENUMERATE_START:
	case UDI_ENUMERATE_START_RESCAN:
		attr_string(a++, "blk_kind", "disk");
		attr_string(a++, "identifier", sn->chip.name != NULL ? sn->chip.name : "SPI NOR");
		attr_string(a++, "address_locator", "0");
		cb->attr_valid_length = (udi_ubit8_t)(a - cb->attr_list);
		cb->child_ID = 0;
		udi_enumerate_ack(cb, UDI_ENUMERATE_OK, OPS_BLK);
		return;
	case UDI_ENUMERATE_NEXT:
		udi_enumerate_ack(cb, UDI_ENUMERATE_DONE, 0);
		return;
	case UDI_ENUMERATE_RELEASE:
		udi_enumerate_ack(cb, UDI_ENUMERATE_RELEASED, 0);
		return;
	default:
		udi_enumerate_ack(cb, UDI_ENUMERATE_FAILED, 0);
	}
}

/* Back to 3 address bytes, which a boot ROM expects. Winbond's chips would
 * keep the high address bits of the last command. */
static void
leave_done(sn_t *sn)
{
	drop(sn);
	udi_gio_unbind_req(sn->bind_cb);
}

static void
leave_wrdi(sn_t *sn)
{
	command(sn, C_WRDI, 0, leave_done);
}

static void
leave_high(sn_t *sn)
{
	sn->tx[0] = C_WREAR;
	sn->tx[1] = 0;
	transfer(sn, 2, 0, leave_wrdi);
}

static void
leave_wren(sn_t *sn)
{
	if (sn->id[0] == 0xef)
		command(sn, C_WREN, 0, leave_high);
	else
		go(sn, leave_wrdi);
}

static void
leave_mode(sn_t *sn)
{
	command(sn, C_EX4B, 0, leave_wren);
}

static void
resumed(sn_t *sn)
{
	/* If the chip did not start, the next request tries again. */
	drop(sn);
	sn->suspended = sn->resuming = 0;
	if (sn->status == UDI_OK)
		note_protection(sn);
	suspend_ack(sn);
	go(sn, next_request);
}

static void
devmgmt_req(udi_mgmt_cb_t *cb, udi_ubit8_t op, udi_ubit8_t parent)
{
	sn_t *sn = UDI_GCB(cb)->context;

	(void)parent;
	switch (op) {
	case UDI_DMGMT_UNBIND:
		if (!sn->gio_bound)
			break;
		sn->mgmt = cb;
		if (sn->identified && !sn->gone && sn->chip.flags & CHIP_4MODE)
			command(sn, C_WREN, 0, leave_mode);
		else
			udi_gio_unbind_req(sn->bind_cb);
		return;
	case UDI_DMGMT_SUSPEND:
		if (!sn->identified)
			break;
		sn->suspended = 1;
		sn->mgmt = cb;
		if (sn->io == NULL)
			go(sn, next_request);
		return;
	case UDI_DMGMT_RESUME:
		if (!sn->suspended)
			break;
		sn->mgmt = cb;
		sn->resuming = 1;
		start_chip(sn, resumed);	/* it may have lost its power */
		return;
	default:
		break;
	}
	udi_devmgmt_ack(cb, 0, UDI_OK);
}

static void
final_cleanup_req(udi_mgmt_cb_t *cb)
{
	sn_t *sn = UDI_GCB(cb)->context;

	drop(sn);
	while (sn->n_keep != 0)
		udi_mem_free(sn->keep[--sn->n_keep]);
	if (sn->work != NULL)
		udi_mem_free(sn->work);
	if (sn->work2 != NULL)
		udi_mem_free(sn->work2);
	if (sn->path != UDI_NULL_BUF_PATH)
		udi_buf_path_free(sn->path);
	if (sn->ev_cb != NULL)
		udi_cb_free(UDI_GCB(sn->ev_cb));
	if (sn->x != NULL)
		udi_cb_free(UDI_GCB(sn->x));
	if (sn->bind_cb != NULL)
		udi_cb_free(UDI_GCB(sn->bind_cb));
	udi_final_cleanup_ack(cb);
}

/* ---- tables ------------------------------------------------------------------------------- */

static udi_mgmt_ops_t mgmt_ops = { usage_ind, enumerate_req, devmgmt_req, final_cleanup_req };

static udi_gio_client_ops_t gio_ops = {
	gio_channel_event_ind, gio_bind_ack, gio_unbind_ack, gio_xfer_ack, gio_xfer_nak,
	gio_event_ind
};

static udi_x_blk_provider_ops_t blk_ops = {
	blk_channel_event_ind, blk_bind_req, blk_unbind_req, blk_info_req, blk_io_req,
	blk_event_res
};

static const udi_ubit8_t op_flags[6] = { 0 };

static udi_primary_init_t primary = {
	&mgmt_ops, op_flags,
	0,				/* scratch */
	3,				/* enumeration attributes */
	sizeof(sn_t), 0, 0
};

static udi_ops_init_t ops[] = {
	{ OPS_GIO, META_GIO, UDI_GIO_CLIENT_OPS_NUM, 0, (udi_ops_vector_t *)&gio_ops, op_flags },
	{ OPS_BLK, META_BLK, UDI_X_BLK_PROVIDER_OPS_NUM, sizeof(udi_child_chan_context_t),
	  (udi_ops_vector_t *)&blk_ops, op_flags },
	{ 0 }
};

static udi_layout_t rw_params_layout[] = { UDI_DL_UBIT32_T, UDI_DL_UBIT32_T, UDI_DL_END };

static udi_cb_init_t cbs[] = {
	{ CB_BIND, META_GIO, UDI_GIO_BIND_CB_NUM, 0, 0, NULL },
	{ CB_XFER, META_GIO, UDI_GIO_XFER_CB_NUM, 0, sizeof(udi_gio_rw_params_t), rw_params_layout },
	{ CB_EVENT, META_BLK, UDI_X_BLK_EVENT_CB_NUM, 0, 0, NULL },
	{ 0 }
};

udi_init_t udi_init_info = { &primary, NULL, ops, cbs, NULL, NULL };
