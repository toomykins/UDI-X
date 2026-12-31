/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_ssd0303/ssd0303.c -- UDI driver for a 96x16 OLED panel with the
 * controller SSD0303 as a slave on an I2C bus. It provides udi_x_display with
 * ../common/oled/oled.h. See PROVENANCE.md. One region, strict C90.
 *
 * The controller's memory has a bit for each pixel, in pages of 8 lines. A byte
 * is 8 pixels below each other, the lowest bit on top. Each byte of a transfer
 * comes after a control byte that says what it is, except that after "data" the
 * rest of the transfer is data.
 */

#define UDI_VERSION		0x101
#define UDI_GIO_VERSION		0x101
#define UDI_X_DISPLAY_VERSION	0x091
#include <udi.h>
#include <udi_x_display.h>
#include "../common/i2c/i2c_client.h"
#include "../common/oled/oled.h"

#define WIDTH		96
#define HEIGHT		16
/* The controller has 132 columns. The panel is wired to those in the middle. */
#define FIRST_COLUMN	36

/* control bytes */
#define COMMAND		0x80
#define DATA		0x40

/* commands */
#define COLUMN_LOW	0x00	/* plus the low half */
#define COLUMN_HIGH	0x10
#define START_LINE	0x40	/* plus the line of the memory that is on top */
#define NOT_MIRRORED	0xA0
#define SHOW_MEMORY	0xA4	/* not all pixels on */
#define NOT_INVERTED	0xA6
#define LINES		0xA8	/* then their number - 1 */
#define OFF		0xAE
#define ON		0xAF
#define PAGE		0xB0	/* plus the page */
#define SCAN_DOWN	0xC0
#define LINE_OFFSET	0xD3	/* then the offset */

#define MIN_TRANSFER	9	/* a control byte and 8 pixels wide */
#define BRIGHT		128	/* from here on a pixel is on */

typedef struct {
	i2c_client_t	c;		/* first: i2c_client.h */
	oled_t		o;
	int		doing;
	udi_ubit8_t	n;		/* step of the setup */
	udi_ubit32_t	page, x;	/* of what is sent next */
	udi_ubit32_t	part;
	udi_ubit8_t	bytes[1 + WIDTH];
} rdata_t;

enum { SETUP, ADDRESS, PIXELS, SWITCH };

/* An argument has to be the last of its transfer, or the model takes the next
 * control byte for a command. */
static const udi_ubit8_t setup_list[][4] = {
	{ COMMAND, OFF, COMMAND, SHOW_MEMORY },
	{ COMMAND, NOT_INVERTED, COMMAND, START_LINE },
	{ COMMAND, NOT_MIRRORED, COMMAND, SCAN_DOWN },
	{ COMMAND, LINES, COMMAND, HEIGHT - 1 },
	{ COMMAND, LINE_OFFSET, COMMAND, 0 }
};
#define N_SETUP		(sizeof setup_list / sizeof setup_list[0])

static void
send(rdata_t *rd, int doing, udi_ubit32_t n)
{
	rd->doing = doing;
	i2c_client_start(&rd->c, rd->c.address, n, 0);
}

/* ---- the panel, for oled.c ------------------------------------------------------ */

oled_t *
oled_of(void *rdata)
{
	return &((rdata_t *)rdata)->o;
}

static void
set_up(rdata_t *rd)
{
	udi_memcpy(rd->bytes, setup_list[rd->n++], sizeof setup_list[0]);
	send(rd, SETUP, sizeof setup_list[0]);
}

void
oled_setup(void *rdata)
{
	rdata_t *rd = rdata;

	rd->n = 0;
	set_up(rd);
}

static void
send_address(rdata_t *rd)
{
	udi_ubit32_t column = FIRST_COLUMN + rd->x;

	rd->bytes[0] = rd->bytes[2] = rd->bytes[4] = COMMAND;
	rd->bytes[1] = (udi_ubit8_t)(PAGE | rd->page);
	rd->bytes[3] = (udi_ubit8_t)(COLUMN_LOW | (column & 0xF));
	rd->bytes[5] = (udi_ubit8_t)(COLUMN_HIGH | column >> 4);
	send(rd, ADDRESS, 6);
}

/* From column x to the end of the area, or as much as the bus takes. */
static void
send_pixels(rdata_t *rd)
{
	const udi_x_display_rect_t *a = &rd->o.area;
	const udi_ubit8_t *line;
	udi_ubit32_t n = (udi_ubit32_t)a->x + a->w - rd->x, i, bit;

	if (n > rd->c.max - 1)
		n = rd->c.max - 1;
	rd->bytes[0] = DATA;
	udi_memset(rd->bytes + 1, 0, n);
	for (bit = 0; bit < 8; bit++) {
		line = OLED_LINE(&rd->o, rd->page * 8 + bit) + rd->x;
		for (i = 0; i < n; i++)
			if (line[i] >= BRIGHT)
				rd->bytes[1 + i] |= (udi_ubit8_t)(1U << bit);
	}
	rd->part = n;
	send(rd, PIXELS, 1 + n);
}

void
oled_draw(void *rdata)
{
	rdata_t *rd = rdata;

	rd->page = rd->o.area.y / 8U;
	rd->x = rd->o.area.x;
	send_address(rd);
}

void
oled_switch(void *rdata, udi_boolean_t on)
{
	rdata_t *rd = rdata;

	rd->bytes[0] = COMMAND;
	rd->bytes[1] = on ? ON : OFF;
	send(rd, SWITCH, 2);
}

void
i2c_client_done(i2c_client_t *c, udi_status_t st)
{
	rdata_t *rd = (rdata_t *)c;
	const udi_x_display_rect_t *a = &rd->o.area;

	if (st != UDI_OK) {
		udi_debug_printf("udi_ssd0303: the bus refused with status %x\n",
				 (unsigned)st);
		oled_done(&rd->o, st);
		return;
	}
	switch (rd->doing) {
	case SETUP:
		if (rd->n < N_SETUP) {
			set_up(rd);
			return;
		}
		break;
	case ADDRESS:
		send_pixels(rd);
		return;
	case PIXELS:
		rd->x += rd->part;
		if (rd->x < (udi_ubit32_t)a->x + a->w) {
			send_pixels(rd);	/* the address goes on counting */
			return;
		}
		if (++rd->page <= ((udi_ubit32_t)a->y + a->h - 1) / 8) {
			rd->x = a->x;
			send_address(rd);
			return;
		}
		break;
	default:
		break;
	}
	oled_done(&rd->o, UDI_OK);
}

/* ---- bind and unbind --------------------------------------------------------------- */

void
i2c_client_ready(i2c_client_t *c)
{
	rdata_t *rd = (rdata_t *)c;

	c->bytes = rd->bytes;
	rd->o.rdata = rd;
	rd->o.w = WIDTH;
	rd->o.h = HEIGHT;
	if (c->max < MIN_TRANSFER) {
		i2c_client_bound(c, UDI_STAT_CANNOT_BIND);
		return;
	}
	oled_start(&rd->o, UDI_GCB(c->bind));
}

void
oled_started(void *rdata, udi_status_t st)
{
	rdata_t *rd = rdata;

	i2c_client_bound(&rd->c, st == UDI_OK ? UDI_OK : UDI_STAT_CANNOT_BIND);
}

void
oled_release(void *rdata, udi_mgmt_cb_t *cb)
{
	i2c_client_release(&((rdata_t *)rdata)->c, cb);
}

/* ---- init tables --------------------------------------------------------------------- */

static const udi_ubit8_t op_flags[10] = { 0 };
static udi_primary_init_t primary_init = {
	&oled_mgmt_ops, op_flags, 0, 0, sizeof (rdata_t), 0, 0
};
static udi_ops_init_t ops_init_list[] = {
	I2C_CLIENT_OPS(op_flags),
	OLED_OPS_INIT(op_flags),
	{ 0 }
};
static udi_cb_init_t cb_init_list[] = {
	I2C_CLIENT_CBS,
	OLED_CB_INIT,
	{ 0 }
};

udi_init_t udi_init_info = {
	&primary_init, NULL, ops_init_list, cb_init_list, NULL, NULL
};
