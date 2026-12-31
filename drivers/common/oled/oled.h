/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * The upper half of a driver for a small panel on a serial bus whose controller
 * keeps the picture in a memory of its own: a udi_x_display provider with one
 * connector, one mode and no framebuffer to map. Pixels come with flush_req and
 * are kept here as shades of grey. The driver only sends commands and parts of
 * this picture. Compiled into each driver that uses it.
 *
 * The driver has one region. Its udiprops.txt names the metalanguage as OLED_META
 * and its init tables have OLED_OPS_INIT, OLED_CB_INIT and oled_mgmt_ops, which
 * has all of the management operations. The child has no attributes.
 */
#ifndef OLED_H
#define OLED_H

/* Of the driver's indices these are taken here. */
#define OLED_META	2
#define OLED_OPS	10
#define OLED_CB_EVENT	10

#define OLED_QUEUE	8		/* requests accepted at once */
#define OLED_MAX_WIDTH	128
/* The picture is in blocks of memory that every environment can give. */
#define OLED_BLOCK_LINES 16
#define OLED_BLOCKS	4
#define OLED_LINE(o, y)	((o)->block[(y) / OLED_BLOCK_LINES] + \
			 (udi_size_t)((y) % OLED_BLOCK_LINES) * (o)->w)

struct oled;
typedef void oled_step_t(struct oled *o, udi_status_t st);

typedef struct oled {
	/* Set by the driver before oled_start(). */
	void		*rdata;
	udi_ubit16_t	w, h;		/* at most OLED_MAX_WIDTH, 64 */

	/* The picture: OLED_LINE(o, y)[x] is from 0, dark, to 255. */
	udi_ubit8_t	*block[OLED_BLOCKS];
	/* For oled_draw(): what has changed. */
	udi_x_display_rect_t area;

	/* private */
	oled_step_t	*step;		/* after the driver's part. NULL: none */
	udi_boolean_t	running;	/* bound, not yet unbinding */
	udi_boolean_t	busy;		/* power management or leaving */
	udi_boolean_t	lit, dpms_off;
	udi_boolean_t	suspended, state_lost;
	udi_ubit8_t	format, rect;
	udi_ubit32_t	at;		/* in the flush's buffer */

	udi_cb_t	*q[OLED_QUEUE];	/* q[0] is being served if `serving' */
	udi_ubit8_t	qk[OLED_QUEUE];
	udi_ubit8_t	qn;
	udi_boolean_t	serving;

	udi_boolean_t	child_bound;
	udi_x_display_bind_cb_t *child_unbind;
	udi_x_display_event_cb_t *event;	/* NULL: the client has it */
	udi_mgmt_cb_t	*pm_cb;
	udi_ubit8_t	pm_op;
	udi_mgmt_cb_t	*unbind;
	udi_ubit8_t	line[OLED_MAX_WIDTH * 4];
} oled_t;

/* ---- the driver calls ------------------------------------------------------- */

/* The bus is there: allocate memory with gcb, whose context is rdata, and set up
 * the panel. Then oled_started() is called. */
void oled_start(oled_t *o, udi_cb_t *gcb);

/* oled_setup(), oled_draw() or oled_switch() has ended. */
void oled_done(oled_t *o, udi_status_t st);

/* ---- the driver provides ------------------------------------------------------ */

oled_t *oled_of(void *rdata);

/* The panel is set up and dark, or it is not there. After a failure an unbind
 * follows. */
void oled_started(void *rdata, udi_status_t st);

/* One of these at a time. Each ends with oled_done(), later or at once. */
void oled_setup(void *rdata);			/* dark, and ready for the rest */
void oled_draw(void *rdata);			/* send o->area of the picture */
void oled_switch(void *rdata, udi_boolean_t on);

/* Nothing runs, and the panel is dark unless it does not answer. Leave the bus and
 * acknowledge cb. */
void oled_release(void *rdata, udi_mgmt_cb_t *cb);

/* ---- init tables ---------------------------------------------------------------- */

extern udi_mgmt_ops_t oled_mgmt_ops;
extern udi_x_display_provider_ops_t oled_display_ops;

#define OLED_OPS_INIT(flags) \
	{ OLED_OPS, OLED_META, UDI_X_DISPLAY_PROVIDER_OPS_NUM, 0, \
	  (udi_ops_vector_t *)&oled_display_ops, flags }
#define OLED_CB_INIT \
	{ OLED_CB_EVENT, OLED_META, UDI_X_DISPLAY_EVENT_CB_NUM, 0, 0, NULL }

#endif
