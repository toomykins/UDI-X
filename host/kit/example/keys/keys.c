/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * The second example of an adapter, for a driver that sends by itself: a keyboard. Compare it
 * with ../rtc/rtc.c, which asks and waits for the answer.
 *
 * Here the driver owns the control blocks. It sends one with each change, to event_ind().
 * That puts what is in it into a queue, and gives the block back at once with
 * udi_x_input_event_res(). A driver has only a few of them: if they do not come back, it can
 * send nothing more. kit_key_read() takes from the queue, so it asks for nothing and waits
 * for nothing.
 */
#define UDI_X_INPUT_VERSION 0x091
#include "kit.h"
#include <udi_x_input.h>
#include "kit_keys.h"

#define META		1	/* "meta 1" in udiprops.txt */
#define OPS		1	/* "parent_bind_ops 1 0 1 1" there: these ops, ... */
#define CB_BIND		1	/* ... and this control block */

struct region {				/* the memory of this module. UDI clears it */
	udi_init_context_t init;
	udi_channel_event_cb_t *event;
	udi_x_input_bind_cb_t *bind;
	udi_mgmt_cb_t *unbind;
};

static struct region *keyboard;		/* the first keyboard with a driver, or NULL */

/* ---- the queue ---- */

#define PAGE_KEYS	7		/* HID usage page: keyboard */
#define LEFT_SHIFT	0xE1
#define RIGHT_SHIFT	0xE5
#define ROOM		64U

static struct kit_key queue[ROOM];
static unsigned head, tail;		/* both only count up */
static int shift;

/* The usages from 4 on, without and with Shift. They are in this order on every keyboard. */
static const char plain[] = "abcdefghijklmnopqrstuvwxyz1234567890\n\033\b\t -=[]\\\\;'`,./";
static const char shifted[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZ!@#$%^&*()\n\033\b\t _+{}||:\"~<>?";

static void
put(unsigned usage, int down)
{
	struct kit_key *k = &queue[head % ROOM];

	if (usage == LEFT_SHIFT || usage == RIGHT_SHIFT)
		shift = down ? shift | (usage == LEFT_SHIFT ? 1 : 2) : shift & (usage == LEFT_SHIFT ? 2 : 1);
	if (head - tail == ROOM)
		return;				/* nobody reads: the new ones are lost */
	k->usage = usage;
	k->down = down;
	k->text = usage >= 4 && usage - 4 < sizeof plain - 1 ? (shift ? shifted : plain)[usage - 4] : 0;
	head++;
}

/* ---- for the kernel ---- */

int
kit_key_read(struct kit_key *key)
{
	int result = keyboard != NULL ? 0 : KIT_NONE;

	kit_enter("kit_key_read");
	if (tail != head) {
		*key = queue[tail++ % ROOM];
		result = 1;
	}
	kit_leave();
	return result;
}

/* ---- what the driver calls ---- */

static void
event_ind(udi_x_input_event_cb_t *cb)
{
	unsigned i;

	for (i = 0; i < cb->count; i++)
		if (cb->ev[i].page == PAGE_KEYS)
			put(cb->ev[i].usage, cb->ev[i].value != 0);
	udi_x_input_event_res(cb);		/* never forget this */
}

/* The answer to a request, as for the lights on the keyboard. This module sends none. */
static void
ctrl_ack(udi_x_input_ctrl_cb_t *cb, udi_status_t status)
{
	(void)status;
	udi_cb_free(UDI_GCB(cb));
}

/* The start: the channel to the driver is there, so say hello. */
static void
channel_event(udi_channel_event_cb_t *cb)
{
	struct region *r = UDI_GCB(cb)->context;

	if (cb->event != UDI_CHANNEL_BOUND) {
		udi_channel_event_complete(cb, UDI_OK);
		return;
	}
	r->event = cb;
	r->bind = UDI_MCB(cb->params.parent_bound.bind_cb, udi_x_input_bind_cb_t);
	r->bind->meta_version = UDI_X_INPUT_VERSION;
	udi_x_input_bind_req(r->bind);
}

static void
bind_ack(udi_x_input_bind_cb_t *cb, udi_status_t status)
{
	struct region *r = UDI_GCB(cb)->context;

	if (status == UDI_OK && keyboard != NULL)
		status = UDI_STAT_CANNOT_BIND;		/* one is enough here */
	if (status == UDI_OK)
		keyboard = r;
	udi_channel_event_complete(r->event, status);
}

static void
unbind_ack(udi_x_input_bind_cb_t *cb)
{
	struct region *r = UDI_GCB(cb)->context;

	udi_devmgmt_ack(r->unbind, 0, UDI_OK);
}

/* ---- what the environment calls ---- */

static void
usage(udi_usage_cb_t *cb, udi_ubit8_t level)
{
	(void)level;
	udi_usage_res(cb);
}

static void
enumerate(udi_enumerate_cb_t *cb, udi_ubit8_t level)
{
	(void)level;
	udi_enumerate_ack(cb, UDI_ENUMERATE_LEAF, 0);	/* nothing is behind this module */
}

static void
management(udi_mgmt_cb_t *cb, udi_ubit8_t op, udi_ubit8_t parent)
{
	struct region *r = UDI_GCB(cb)->context;

	(void)parent;
	if (op == UDI_DMGMT_UNBIND && keyboard == r) {
		keyboard = NULL;
		r->unbind = cb;
		udi_x_input_unbind_req(r->bind);
	} else
		udi_devmgmt_ack(cb, 0, UDI_OK);
}

static void
cleanup(udi_mgmt_cb_t *cb)
{
	struct region *r = UDI_GCB(cb)->context;

	if (r->bind != NULL)
		udi_cb_free(UDI_GCB(r->bind));
	udi_final_cleanup_ack(cb);
}

/* ---- the tables that UDI starts a module with ---- */

static udi_mgmt_ops_t mgmt = { usage, enumerate, management, cleanup };
static udi_x_input_client_ops_t client = { channel_event, bind_ack, unbind_ack, ctrl_ack, event_ind };
/* At least one for each function in either table. 0: nothing special. */
static udi_ubit8_t flags[(sizeof mgmt + sizeof client) / sizeof client.channel_event_ind_op];
static udi_primary_init_t primary = { &mgmt, flags, 0, 0, sizeof(struct region), 0, 0 };
static udi_ops_init_t ops[] = {
	{ OPS, META, UDI_X_INPUT_CLIENT_OPS_NUM, 0, (udi_ops_vector_t *)&client, flags },
	{ 0 }
};
/* Only the control blocks that this module makes itself. The driver makes those of events. */
static udi_cb_init_t cbs[] = {
	{ CB_BIND, META, UDI_X_INPUT_BIND_CB_NUM, 0, 0, NULL },
	{ 0 }
};
udi_init_t udi_init_info = { &primary, NULL, ops, cbs, NULL, NULL };
