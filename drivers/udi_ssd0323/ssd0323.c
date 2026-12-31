/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_ssd0323/ssd0323.c -- UDI driver for a 128x64 OLED panel in 16
 * shades of grey with the controller SSD0323 on an SPI bus. It provides
 * udi_x_display with ../common/oled/oled.h. See PROVENANCE.md. One region,
 * strict C90.
 *
 * The controller cannot be read and does not answer: a panel that is absent goes
 * unnoticed. A byte of its memory has two pixels, the left one in the high half.
 * The pin D/C tells commands from pixels, so the SPI controller has to know
 * SPI_GIO_DATA.
 */

#define UDI_VERSION		0x101
#define UDI_GIO_VERSION		0x101
#define UDI_X_DISPLAY_VERSION	0x091
#include <udi.h>
#include <udi_x_display.h>
#include "../common/spi/spi_gio.h"
#include "../common/oled/oled.h"

#define META_GIO	1
#define OPS_GIO		1
#define CB_GIO_BIND	1
#define CB_GIO_XFER	2

#define WIDTH		128
#define HEIGHT		64
#define MAX_HZ		4000000UL
#define PART		512		/* bytes of pixels at once */
#define MIN_TRANSFER	10		/* the commands of the setup */

/* commands */
#define COLUMNS		0x15	/* then the first and the last, in bytes */
#define ROWS		0x75	/* then the first and the last */
#define REMAP		0xA0	/* then the way from the memory to the panel */
#define  LEFT_IS_HIGH	0x02
#define  LINES_BACK	0x10
#define  LINES_SPLIT	0x40	/* odd ones on one side */
#define START_LINE	0xA1
#define LINE_OFFSET	0xA2
#define SHOW_MEMORY	0xA4
#define LINES		0xA8	/* then their number - 1 */
#define OFF		0xAE
#define ON		0xAF

typedef struct {
	udi_init_context_t init_context;
	oled_t		o;
	udi_channel_event_cb_t *bound_cb;	/* the bind in progress */
	udi_mgmt_cb_t	*unbind;
	udi_gio_bind_cb_t *parent;	/* NULL: not bound */
	udi_gio_xfer_cb_t *xfer;	/* NULL while it is on its way */
	udi_buf_path_t	path;
	udi_boolean_t	have_path;
	udi_ubit32_t	max;		/* the longest transfer, at most PART */
	int		doing;
	udi_boolean_t	usable;
	udi_ubit32_t	y, byte;	/* of the pixels sent next */
	udi_ubit32_t	first, last;	/* bytes of each line */
	udi_ubit32_t	n;
	udi_ubit8_t	bytes[PART];
} rdata_t;

enum { LIMITS, COMMANDS, PIXELS };

static void got_limits(rdata_t *rd, udi_buf_t *buf, udi_status_t st);
static void bind_done(rdata_t *rd, udi_status_t st);

/* ---- transfers -------------------------------------------------------------------- */

static void
got_buf(udi_cb_t *gcb, udi_buf_t *buf)
{
	rdata_t *rd = gcb->context;
	udi_gio_xfer_cb_t *cb = rd->xfer;

	rd->xfer = NULL;
	cb->data_buf = buf;
	udi_gio_xfer_req(cb);
}

/* Send rd->n of rd->bytes. */
static void
send(rdata_t *rd, udi_gio_op_t op, udi_ubit32_t flags)
{
	udi_gio_rw_params_t *params = rd->xfer->tr_params;

	rd->xfer->op = op;
	params->offset_lo = flags;
	params->offset_hi = MAX_HZ;
	UDI_BUF_ALLOC(got_buf, UDI_GCB(rd->xfer), rd->bytes, rd->n, rd->path);
}

/* What comes after them has to be known before: the bus may answer at once. */
static void
send_commands(rdata_t *rd, int doing, const udi_ubit8_t *list, udi_ubit32_t n)
{
	rd->doing = doing;
	udi_memcpy(rd->bytes, list, n);
	rd->n = n;
	send(rd, SPI_GIO_OP_XFER, 0);
}

/* The controller's address counts through the window by itself. */
static void
send_pixels(rdata_t *rd)
{
	const udi_ubit8_t *grey;
	udi_ubit32_t end = (udi_ubit32_t)rd->o.area.y + rd->o.area.h;

	for (rd->n = 0; rd->n < rd->max && rd->y < end; rd->n++) {
		grey = OLED_LINE(&rd->o, rd->y) + rd->byte * 2;
		rd->bytes[rd->n] = (udi_ubit8_t)((grey[0] & 0xF0) | grey[1] >> 4);
		if (rd->byte++ == rd->last) {
			rd->byte = rd->first;
			rd->y++;
		}
	}
	if (rd->n == 0)
		oled_done(&rd->o, UDI_OK);
	else
		send(rd, SPI_GIO_OP_XFER, SPI_GIO_DATA);
}

static void
ended(udi_gio_xfer_cb_t *cb, udi_status_t st)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	if (rd->doing == LIMITS)
		got_limits(rd, cb->data_buf, st);
	if (cb->data_buf != NULL)
		udi_buf_free(cb->data_buf);
	cb->data_buf = NULL;
	rd->xfer = cb;
	if (rd->doing == LIMITS && !rd->usable) {
		udi_debug_printf("udi_ssd0323: the bus has no pin for data or command, or too short transfers\n");
		bind_done(rd, UDI_STAT_CANNOT_BIND);
	} else if (rd->doing == LIMITS)
		oled_start(&rd->o, UDI_GCB(rd->parent));
	else if (st == UDI_OK && rd->doing == PIXELS)
		send_pixels(rd);
	else
		oled_done(&rd->o, st);
}

static void
gio_xfer_ack(udi_gio_xfer_cb_t *cb)
{
	ended(cb, UDI_OK);
}

static void
gio_xfer_nak(udi_gio_xfer_cb_t *cb, udi_status_t st)
{
	udi_debug_printf("udi_ssd0323: the bus refused with status %x\n", (unsigned)st);
	ended(cb, st);
}

/* ---- the panel, for oled.c ------------------------------------------------------------ */

oled_t *
oled_of(void *rdata)
{
	return &((rdata_t *)rdata)->o;
}

void
oled_setup(void *rdata)
{
	static const udi_ubit8_t list[] = {
		OFF,
		REMAP, LEFT_IS_HIGH | LINES_BACK | LINES_SPLIT,
		START_LINE, 0,
		LINE_OFFSET, 0x4C,
		LINES, HEIGHT - 1,
		SHOW_MEMORY
	};

	send_commands(rdata, COMMANDS, list, sizeof list);
}

void
oled_draw(void *rdata)
{
	rdata_t *rd = rdata;
	const udi_x_display_rect_t *a = &rd->o.area;
	udi_ubit8_t list[6];

	rd->first = rd->byte = a->x / 2U;
	rd->last = ((udi_ubit32_t)a->x + a->w - 1) / 2;
	rd->y = a->y;
	list[0] = COLUMNS;
	list[1] = (udi_ubit8_t)rd->first;
	list[2] = (udi_ubit8_t)rd->last;
	list[3] = ROWS;
	list[4] = (udi_ubit8_t)a->y;
	list[5] = (udi_ubit8_t)(a->y + a->h - 1);
	send_commands(rd, PIXELS, list, sizeof list);
}

void
oled_switch(void *rdata, udi_boolean_t on)
{
	static const udi_ubit8_t list[2] = { OFF, ON };

	send_commands(rdata, COMMANDS, &list[on ? 1 : 0], 1);
}

/* ---- bind, in the order of the functions ------------------------------------------------ */

static void
bind_done(rdata_t *rd, udi_status_t st)
{
	udi_channel_event_cb_t *cb = rd->bound_cb;

	/* After a failure the management agent unbinds, which frees the rest. */
	rd->bound_cb = NULL;
	udi_channel_event_complete(cb, st);
}

static void
gio_channel_event_ind(udi_channel_event_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	if (cb->event != UDI_CHANNEL_BOUND) {
		udi_channel_event_complete(cb, UDI_OK);
		return;
	}
	rd->bound_cb = cb;
	udi_gio_bind_req(UDI_MCB(cb->params.parent_bound.bind_cb, udi_gio_bind_cb_t));
}

void
oled_started(void *rdata, udi_status_t st)
{
	bind_done(rdata, st == UDI_OK ? UDI_OK : UDI_STAT_CANNOT_BIND);
}

/* What the controller can do for this device. */
static void
got_limits(rdata_t *rd, udi_buf_t *buf, udi_status_t st)
{
	udi_ubit8_t b[4];
	udi_ubit32_t flags = 0;

	if (st == UDI_OK && buf != NULL && buf->buf_size == SPI_LIMITS_SIZE) {
		udi_buf_read(buf, SPI_LIM_FLAGS, 4, b);
		flags = (udi_ubit32_t)b[3] << 24 | (udi_ubit32_t)b[2] << 16 |
			(udi_ubit32_t)b[1] << 8 | b[0];
	}
	rd->usable = (flags & SPI_GIO_DATA) != 0 && rd->max >= MIN_TRANSFER;
}

static void
got_xfer(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;

	new_cb->context = rd;
	rd->xfer = UDI_MCB(new_cb, udi_gio_xfer_cb_t);
	rd->xfer->data_buf = NULL;
	rd->doing = LIMITS;
	rd->n = SPI_LIMITS_SIZE;
	send(rd, SPI_GIO_OP_LIMITS, 0);
}

static void
got_path(udi_cb_t *gcb, udi_buf_path_t path)
{
	rdata_t *rd = gcb->context;

	rd->path = path;
	rd->have_path = TRUE;
	udi_cb_alloc(got_xfer, gcb, CB_GIO_XFER, gcb->channel);
}

static void
gio_bind_ack(udi_gio_bind_cb_t *cb, udi_ubit32_t size_lo, udi_ubit32_t size_hi,
	     udi_status_t st)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	if (st != UDI_OK) {
		udi_cb_free(UDI_GCB(cb));
		bind_done(rd, st);
		return;
	}
	rd->parent = cb;
	rd->max = size_hi != 0 || size_lo > PART ? PART : size_lo;
	rd->o.rdata = rd;
	rd->o.w = WIDTH;
	rd->o.h = HEIGHT;
	udi_buf_path_alloc(got_path, UDI_GCB(cb));
}

/* ---- unbind ------------------------------------------------------------------------------ */

void
oled_release(void *rdata, udi_mgmt_cb_t *cb)
{
	rdata_t *rd = rdata;

	if (rd->parent == NULL) {		/* the bus refused the bind */
		udi_devmgmt_ack(cb, 0, UDI_OK);
		return;
	}
	rd->unbind = cb;
	if (rd->xfer != NULL)
		udi_cb_free(UDI_GCB(rd->xfer));
	rd->xfer = NULL;
	if (rd->have_path)
		udi_buf_path_free(rd->path);
	rd->have_path = FALSE;
	udi_gio_unbind_req(rd->parent);
}

static void
gio_unbind_ack(udi_gio_bind_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_mgmt_cb_t *mgmt = rd->unbind;

	udi_cb_free(UDI_GCB(cb));
	rd->parent = NULL;
	rd->unbind = NULL;
	udi_devmgmt_ack(mgmt, 0, UDI_OK);
}

/* ---- init tables ------------------------------------------------------------------------- */

static udi_gio_client_ops_t gio_ops = {
	gio_channel_event_ind, gio_bind_ack, gio_unbind_ack, gio_xfer_ack, gio_xfer_nak,
	udi_gio_event_ind_unused
};
static const udi_ubit8_t op_flags[10] = { 0 };
static udi_layout_t rw_params_layout[] = {
	UDI_DL_UBIT32_T, UDI_DL_UBIT32_T, UDI_DL_END
};

static udi_primary_init_t primary_init = {
	&oled_mgmt_ops, op_flags, 0, 0, sizeof (rdata_t), 0, 0
};
static udi_ops_init_t ops_init_list[] = {
	{ OPS_GIO, META_GIO, UDI_GIO_CLIENT_OPS_NUM, 0,
	  (udi_ops_vector_t *)&gio_ops, op_flags },
	OLED_OPS_INIT(op_flags),
	{ 0 }
};
static udi_cb_init_t cb_init_list[] = {
	{ CB_GIO_BIND, META_GIO, UDI_GIO_BIND_CB_NUM, 0, 0, NULL },
	{ CB_GIO_XFER, META_GIO, UDI_GIO_XFER_CB_NUM, 0,
	  sizeof (udi_gio_rw_params_t), rw_params_layout },
	OLED_CB_INIT,
	{ 0 }
};

udi_init_t udi_init_info = {
	&primary_init, NULL, ops_init_list, cb_init_list, NULL, NULL
};
