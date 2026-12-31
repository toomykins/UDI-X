/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_at24/at24.c -- UDI driver for serial EEPROMs of the AT24C kind
 * on an I2C bus. See PROVENANCE.md. One region, strict C90.
 *
 * The chips take an address of one or two bytes and then data. A chip with
 * more cells than that can count has the upper address bits in its I2C
 * address, so it looks like several chips. Here that is a block.
 *
 * A write must stay within a page, or it wraps around in it. When it ends
 * the chip is busy for up to 20 ms and answers to nothing, so each transfer
 * that nobody answers is repeated for a while. A chip whose write protect pin
 * is high takes the data like any other and forgets it. So each page is read
 * back.
 */

#define UDI_VERSION		0x101
#define UDI_GIO_VERSION		0x101
#include <udi.h>
#include "../common/i2c/i2c_client.h"

#define OPS_PROVIDER	(I2C_OPS + 1)
#define CB_GCB		(I2C_CB_XFER + 1)

#define PAGE_MAX	256
#define CHUNK		256	/* the most to read at once */
#define POINTER_MAX	2

#define RETRY_MS	1
#define RETRIES		25
#define QUEUE		8

typedef struct {
	const char	*compatible;
	udi_ubit32_t	size;
	udi_ubit16_t	page;
	udi_ubit8_t	pointer;	/* address bytes */
} chip_t;

static const chip_t chips[] = {
	{ "atmel,24c01", 128, 8, 1 },
	{ "atmel,24c02", 256, 8, 1 },
	{ "atmel,24c04", 512, 16, 1 },
	{ "atmel,24c08", 1024, 16, 1 },
	{ "atmel,24c16", 2048, 16, 1 },
	{ "atmel,24c32", 4096, 32, 2 },
	{ "atmel,24c64", 8192, 32, 2 },
	{ "atmel,24c128", 16384, 64, 2 },
	{ "atmel,24c256", 32768UL, 64, 2 },
	{ "atmel,24c512", 65536UL, 128, 2 },
	{ "atmel,24c1024", 131072UL, 256, 2 },
	{ "atmel,24c2048", 262144UL, 256, 2 }
};
#define N_CHIPS		(sizeof chips / sizeof chips[0])

typedef struct {
	void		*rdata;		/* udi_child_chan_context_t */
	udi_ubit32_t	child_ID;
} chan_t;

/* what the I2C transfer is for */
enum { S_IDLE, S_PROBE, S_READ, S_WRITE, S_VERIFY };

typedef struct {
	i2c_client_t	i2c;		/* first */

	const chip_t	*chip;
	udi_ubit32_t	block;		/* bytes behind one I2C address */
	udi_cb_t	*timer_gcb;
	udi_boolean_t	timer_on;
	udi_boolean_t	running;
	udi_mgmt_cb_t	*unbind;

	int		state;
	udi_ubit32_t	at;		/* the part that is being moved */
	udi_ubit32_t	n;
	udi_ubit32_t	done;		/* bytes of the request before it */
	udi_ubit8_t	tries;
	udi_ubit8_t	bytes[POINTER_MAX + PAGE_MAX];
	udi_ubit8_t	page[PAGE_MAX];	/* what it should contain */

	udi_boolean_t	child_bound;
	udi_gio_bind_cb_t *child_unbind;
	udi_gio_xfer_cb_t *cur;
	udi_gio_xfer_cb_t *q[QUEUE];
	udi_ubit8_t	q_head, q_n;
} rdata_t;

static void next(rdata_t *rd);
static void proceed(rdata_t *rd);

static udi_ubit32_t
least(udi_ubit32_t a, udi_ubit32_t b)
{
	return a < b ? a : b;
}

/* ---- transfers ------------------------------------------------------------------ */

static void
transfer(rdata_t *rd)
{
	udi_ubit32_t pointer = rd->at % rd->block, k = rd->chip->pointer;
	udi_ubit32_t address = rd->i2c.address + rd->at / rd->block;

	rd->bytes[0] = (udi_ubit8_t)(k == 2 ? pointer >> 8 : pointer);
	if (k == 2)
		rd->bytes[1] = (udi_ubit8_t)pointer;
	if (rd->state == S_WRITE) {
		udi_memcpy(rd->bytes + k, rd->page, rd->n);
		i2c_client_start(&rd->i2c, address, k + rd->n, 0);
	} else
		i2c_client_start(&rd->i2c, address, k, rd->n);
}

static void
start(rdata_t *rd, int state)
{
	rd->state = state;
	rd->tries = 0;
	transfer(rd);
}

static void
wait_over(udi_cb_t *gcb)
{
	rdata_t *rd = gcb->context;

	rd->timer_on = FALSE;
	transfer(rd);
}

/* The current request has ended. */
static void
answer(rdata_t *rd, udi_status_t st)
{
	udi_gio_xfer_cb_t *cb = rd->cur;
	udi_gio_bind_cb_t *unbind = rd->child_unbind;

	rd->cur = NULL;
	rd->state = S_IDLE;
	if (st == UDI_OK)
		udi_gio_xfer_ack(cb);
	else
		udi_gio_xfer_nak(cb, st);
	if (unbind != NULL) {
		rd->child_unbind = NULL;
		udi_gio_unbind_ack(unbind);
	}
	next(rd);
}

/* Part of the request is done. Unless its client has gone, do the next. */
static void
advance(rdata_t *rd)
{
	rd->done += rd->n;
	if (rd->child_unbind != NULL)
		answer(rd, UDI_STAT_TERMINATED);
	else if (rd->done == rd->cur->data_buf->buf_size)
		answer(rd, UDI_OK);
	else
		proceed(rd);
}

static void
copied(udi_cb_t *gcb, udi_buf_t *buf)
{
	rdata_t *rd = ((chan_t *)gcb->context)->rdata;

	rd->cur->data_buf = buf;
	advance(rd);
}

/* Move as much of the request as one transfer can. */
static void
proceed(rdata_t *rd)
{
	udi_gio_xfer_cb_t *cb = rd->cur;
	udi_gio_rw_params_t *params = cb->tr_params;
	udi_ubit32_t left = (udi_ubit32_t)cb->data_buf->buf_size - rd->done;
	udi_ubit32_t page = rd->chip->page;

	rd->at = params->offset_lo + rd->done;
	rd->n = least(left, rd->i2c.max - rd->chip->pointer);
	if (cb->op == UDI_GIO_OP_READ) {
		rd->n = least(rd->n, least(CHUNK, rd->block - rd->at % rd->block));
		start(rd, S_READ);
	} else {
		rd->n = least(rd->n, page - rd->at % page);
		udi_buf_read(cb->data_buf, rd->done, rd->n, rd->page);
		start(rd, S_WRITE);
	}
}

static void
next(rdata_t *rd)
{
	udi_gio_xfer_cb_t *cb;

	if (!rd->running || rd->cur != NULL || rd->state != S_IDLE || rd->q_n == 0)
		return;
	rd->cur = cb = rd->q[rd->q_head];
	rd->q_head = (udi_ubit8_t)((rd->q_head + 1) % QUEUE);
	rd->q_n--;
	rd->done = 0;
	if (cb->data_buf == NULL || cb->data_buf->buf_size == 0)
		answer(rd, UDI_OK);
	else
		proceed(rd);
}

static void probed(rdata_t *rd, udi_status_t st);

void
i2c_client_done(i2c_client_t *c, udi_status_t st)
{
	rdata_t *rd = (rdata_t *)c;
	udi_time_t t;

	if (rd->child_unbind != NULL) {
		answer(rd, UDI_STAT_TERMINATED);
		return;
	}
	if ((st == UDI_STAT_NOT_RESPONDING || st == UDI_STAT_ABORTED) &&
	    rd->tries < RETRIES) {
		/* In its write cycle, or other masters were faster. */
		rd->tries++;
		t.seconds = 0;
		t.nanoseconds = RETRY_MS * 1000000UL;
		rd->timer_on = TRUE;
		udi_timer_start(wait_over, rd->timer_gcb, t);
		return;
	}
	if (rd->state == S_PROBE) {
		probed(rd, st);
	} else if (st != UDI_OK) {
		answer(rd, st);
	} else if (rd->state == S_WRITE) {
		start(rd, S_VERIFY);
	} else if (rd->state == S_VERIFY) {
		if (udi_memcmp(rd->bytes + rd->chip->pointer, rd->page, rd->n) == 0) {
			advance(rd);
			return;
		}
		udi_debug_printf("udi_at24: 0x%x keeps its old data, write protected?\n",
				 (unsigned)rd->at);
		answer(rd, UDI_STAT_DATA_ERROR);
	} else {
		/* This may call back before it returns: nothing after it. */
		udi_buf_write(copied, UDI_GCB(rd->cur), rd->bytes + rd->chip->pointer,
			      rd->n, rd->cur->data_buf, rd->done, rd->n, rd->i2c.path);
	}
}

/* ---- bind --------------------------------------------------------------------------- */

/* Read a byte of every block, to see that the chip is there and as large as
 * its name says. */
static void
probed(rdata_t *rd, udi_status_t st)
{
	rd->at += rd->block;
	if (st == UDI_OK && rd->at < rd->chip->size) {
		start(rd, S_PROBE);
		return;
	}
	rd->state = S_IDLE;
	if (st != UDI_OK) {
		udi_debug_printf("udi_at24: no answer from %s at 0x%x, status %u\n",
				 rd->chip->compatible,
				 (unsigned)(rd->i2c.address + rd->at / rd->block - 1),
				 (unsigned)st);
		st = UDI_STAT_CANNOT_BIND;
	}
	rd->running = st == UDI_OK;
	i2c_client_bound(&rd->i2c, st);
}

static void
got_timer(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;

	new_cb->context = rd;
	rd->timer_gcb = new_cb;
	rd->at = 0;
	rd->n = 1;
	start(rd, S_PROBE);
}

void
i2c_client_ready(i2c_client_t *c)
{
	rdata_t *rd = (rdata_t *)c;
	const chip_t *chip = chips;

	while (chip < chips + N_CHIPS && udi_strcmp(chip->compatible, c->compatible) != 0)
		chip++;
	if (chip == chips + N_CHIPS) {
		i2c_client_bound(c, UDI_STAT_CANNOT_BIND);
		return;
	}
	rd->chip = chip;
	rd->block = least(chip->size, chip->pointer == 1 ? 0x100UL : 0x10000UL);
	/* The blocks count in the lowest address bits. A transfer has to have
	 * room for the pointer and a byte. */
	if (c->address > I2C_GIO_ADDR ||
	    (c->address & (chip->size / rd->block - 1)) != 0 ||
	    c->max <= chip->pointer) {
		udi_debug_printf("udi_at24: %s cannot work at 0x%x, or on this bus\n",
				 chip->compatible, (unsigned)c->address);
		i2c_client_bound(c, UDI_STAT_CANNOT_BIND);
		return;
	}
	c->bytes = rd->bytes;
	udi_cb_alloc(got_timer, UDI_GCB(c->bind), CB_GCB, UDI_NULL_CHANNEL);
}

/* ---- udi_gio provider ------------------------------------------------------------------ */

static void
gio_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

static void
gio_bind_req(udi_gio_bind_cb_t *cb)
{
	rdata_t *rd = ((chan_t *)UDI_GCB(cb)->context)->rdata;

	if (!rd->running || rd->child_bound) {
		udi_gio_bind_ack(cb, 0, 0, UDI_STAT_CANNOT_BIND);
		return;
	}
	rd->child_bound = TRUE;
	udi_gio_bind_ack(cb, rd->chip->size, 0, UDI_OK);
}

static void
gio_unbind_req(udi_gio_bind_cb_t *cb)
{
	rdata_t *rd = ((chan_t *)UDI_GCB(cb)->context)->rdata;
	udi_gio_xfer_cb_t *x;

	rd->child_bound = FALSE;
	while (rd->q_n > 0) {
		x = rd->q[rd->q_head];
		rd->q_head = (udi_ubit8_t)((rd->q_head + 1) % QUEUE);
		rd->q_n--;
		udi_gio_xfer_nak(x, UDI_STAT_TERMINATED);
	}
	if (rd->cur == NULL) {
		udi_gio_unbind_ack(cb);
		return;
	}
	/* A transfer that has started ends in its own time. */
	rd->child_unbind = cb;
	if (rd->timer_on) {
		udi_timer_cancel(rd->timer_gcb);
		rd->timer_on = FALSE;
		answer(rd, UDI_STAT_TERMINATED);
	}
}

static void
gio_xfer_req(udi_gio_xfer_cb_t *cb)
{
	rdata_t *rd = ((chan_t *)UDI_GCB(cb)->context)->rdata;
	udi_gio_rw_params_t *params = cb->tr_params;
	udi_size_t length = cb->data_buf != NULL ? cb->data_buf->buf_size : 0;
	udi_status_t st = UDI_OK;

	if (cb->op != UDI_GIO_OP_READ &&
	    (cb->op != UDI_GIO_OP_WRITE || rd->i2c.read_only))
		st = UDI_STAT_NOT_SUPPORTED;
	else if (params->offset_hi != 0 || params->offset_lo > rd->chip->size ||
		 length > rd->chip->size - params->offset_lo)
		st = UDI_STAT_NOT_UNDERSTOOD;
	else if (!rd->child_bound)
		st = UDI_STAT_TERMINATED;
	else if (rd->q_n == QUEUE)
		st = UDI_STAT_BUSY;
	if (st != UDI_OK) {
		udi_gio_xfer_nak(cb, st);
		return;
	}
	rd->q[(rd->q_head + rd->q_n) % QUEUE] = cb;
	rd->q_n++;
	next(rd);
}

/* ---- management --------------------------------------------------------------------------- */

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
		udi_strcpy((char *)a[0].attr_value, "eeprom");
		a[0].attr_length = 7;
		a[0].attr_type = UDI_ATTR_STRING;
		udi_strcpy(a[1].attr_name, "identifier");
		udi_strcpy((char *)a[1].attr_value, rd->chip->compatible);
		a[1].attr_length = (udi_ubit8_t)(udi_strlen(rd->chip->compatible) + 1);
		a[1].attr_type = UDI_ATTR_STRING;
		udi_strcpy(a[2].attr_name, "address_locator");
		udi_strcpy((char *)a[2].attr_value, "0");
		a[2].attr_length = 2;
		a[2].attr_type = UDI_ATTR_STRING;
		cb->attr_valid_length = 3;
		cb->child_ID = 0;
		udi_enumerate_ack(cb, UDI_ENUMERATE_OK, OPS_PROVIDER);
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
	if (op != UDI_DMGMT_UNBIND) {
		udi_devmgmt_ack(cb, 0, UDI_OK);
		return;
	}
	/* The child has gone, and each of its requests has been answered. */
	rd->running = FALSE;
	if (rd->timer_gcb != NULL)
		udi_cb_free(rd->timer_gcb);
	rd->timer_gcb = NULL;
	i2c_client_release(&rd->i2c, cb);
}

static void
final_cleanup_req(udi_mgmt_cb_t *cb)
{
	udi_final_cleanup_ack(cb);
}

/* ---- init tables --------------------------------------------------------------------------- */

static udi_mgmt_ops_t mgmt_ops = {
	usage_ind, enumerate_req, devmgmt_req, final_cleanup_req
};
static udi_gio_provider_ops_t gio_ops = {
	gio_channel_event_ind, gio_bind_req, gio_unbind_req, gio_xfer_req,
	udi_gio_event_res_unused
};

static const udi_ubit8_t op_flags[8] = { 0 };

static udi_primary_init_t primary_init = {
	&mgmt_ops, op_flags, 0, 3, sizeof (rdata_t), 0, 0
};
static udi_ops_init_t ops_init_list[] = {
	I2C_CLIENT_OPS(op_flags),
	{ OPS_PROVIDER, I2C_META, UDI_GIO_PROVIDER_OPS_NUM, sizeof (chan_t),
	  (udi_ops_vector_t *)&gio_ops, op_flags },
	{ 0 }
};
static udi_cb_init_t cb_init_list[] = {
	I2C_CLIENT_CBS,
	{ 0 }
};
static udi_gcb_init_t gcb_init_list[] = {
	{ CB_GCB, 0 },
	{ 0 }
};

udi_init_t udi_init_info = {
	&primary_init, NULL, ops_init_list, cb_init_list, gcb_init_list, NULL
};
