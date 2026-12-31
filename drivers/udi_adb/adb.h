/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_adb/adb.h -- what the parts of the driver share.
 *
 *   adb.c    the 6522 VIA, bind and unbind, the ADB bus, all children
 *   keys.c   keys and motion, from ADB codes to udi_x_input events
 *   date.c   the clock's seconds as a date
 *   cuda.c   Cuda: packets over the VIA's shift register
 *   pmu.c    PMU: commands over the shift register
 *   macii.c  Quadra: the ADB transceiver and the clock chip on VIA1
 *
 * One request at a time is under way. The controller's part ("ctl") serves it
 * in steps. Each ends in a register access, an interrupt or the timer.
 */
#ifndef ADB_H
#define ADB_H

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_X_INPUT_VERSION	0x091
#define UDI_X_RTC_VERSION	0x091
#define UDI_GIO_VERSION		0x101
#include <udi.h>
#include <udi_physio.h>
#include <udi_x_input.h>
#include <udi_x_rtc.h>
#include "../common/gio/gio_children.h"

/* ---- ADB ---------------------------------------------------------------------- */

#define ADB_RESET		0x00
#define ADB_LISTEN(a, r)	((a) << 4 | 0x08 | (r))
#define ADB_TALK(a, r)		((a) << 4 | 0x0C | (r))
#define ADB_IS_TALK(cmd)	(((cmd) & 0x0C) == 0x0C)
#define ADB_IS_POLL(cmd)	(((cmd) & 0x0F) == 0x0C)	/* Talk R0 */
#define ADB_ADDR(cmd)		((cmd) >> 4)

#define ADB_KEYBOARD		2	/* addresses after a reset */
#define ADB_MOUSE		3

#define ADB_DATA		8	/* bytes in a register, at most */

/* ---- keys and motion ------------------------------------------------------------- */

#define ADB_KEY_BYTES		33	/* a usage of the keyboard page, or 256: power */

typedef struct {
	udi_boolean_t	mouse;
	udi_ubit8_t	cur[ADB_KEY_BYTES];	/* keys that are down */
	udi_ubit8_t	seen[ADB_KEY_BYTES];	/* as the client knows */
	udi_ubit8_t	cur_btn, seen_btn;
	udi_sbit32_t	x, y;			/* motion since the last event */
} adb_state_t;

/* All released, no motion. */
void adb_state_reset(adb_state_t *s);
/* A new client, which assumes that nothing is down. */
void adb_state_new_client(adb_state_t *s);
udi_boolean_t adb_state_pending(const adb_state_t *s);
/* Up to UDI_X_INPUT_MAX_EVENTS changes, releases first. */
int adb_state_events(adb_state_t *s, udi_x_input_event_t *ev);
/* One of the two bytes in a keyboard's register 0 */
void adb_state_key(adb_state_t *s, udi_ubit8_t b);
/* The power key has a code of two bytes. */
void adb_state_power_key(adb_state_t *s, udi_boolean_t down);
/* Register 0 of a mouse */
void adb_state_motion(adb_state_t *s, const udi_ubit8_t *b);

/* ---- the clock ------------------------------------------------------------------- */

/* The clocks count seconds of local time from 1904 and wrap in February 2040.
 * One that lost its power begins at 0. No such machine is older than 1984. */
#define ADB_MIN_YEAR		1984
#define ADB_MAX_YEAR		2039

void adb_date_of(udi_ubit32_t seconds, udi_x_rtc_time_t *t);
/* FALSE: no valid date in these years */
udi_boolean_t adb_seconds_of(const udi_x_rtc_time_t *t, udi_ubit32_t *seconds);

/* ---- registers ------------------------------------------------------------------- */

#define VIA_B		0x0000
#define VIA_DIRB	0x0400
#define VIA_SR		0x1400
#define VIA_ACR		0x1600
#define VIA_IFR		0x1A00
#define VIA_IER		0x1C00
#define VIA_LEN		0x2000

#define ACR_SR		0x1C		/* what the shift register does: */
#define ACR_SR_IN	0x0C		/* in, external clock */
#define ACR_SR_OUT	0x1C		/* out, external clock */
#define INT_SR		0x04
#define IER_SET		0x80

/*
 * One step: the shift register's direction, a byte into it, the lines of
 * port B, in this order. The result is port B, and the shift register above
 * it if the step read that. With a guard the step does nothing if the line is
 * low, and the result says so.
 */
typedef struct {
	udi_ubit8_t	guard;		/* a line of port B, or 0 */
	udi_ubit8_t	acr;		/* ACR_SR_*, or 0: as it is */
	udi_ubit8_t	write;		/* put sr into the shift register */
	udi_ubit8_t	sr;
	udi_ubit8_t	keep;		/* port B: these bits stay */
	udi_ubit8_t	set;		/* and these go high */
	udi_ubit8_t	read;		/* STEP_READ_*: this clears its interrupt */
	udi_ubit8_t	pad;
} adb_step_t;
#define STEP_READ_FIRST	1		/* before port B changes */
#define STEP_READ_LAST	2

/* trans labels */
#define L_STEP		0
#define L_INIT		1		/* mem: dirb_keep, dirb_set, b_set, ier */
#define L_OFF		2
#define L_PMU_ACK	3
#define L_RTC		4
#define L_POWER_OFF	5

typedef struct {
	adb_step_t	step;		/* L_STEP */
	/* L_INIT */
	udi_ubit8_t	dirb_keep, dirb_set, b_set, ier_off;
	/* L_RTC */
	udi_ubit8_t	rtc_n;		/* bytes to send, 1 to 3 */
	udi_ubit8_t	rtc[3];
	udi_ubit8_t	rtc_read;	/* then take one */
	udi_ubit8_t	pad[3];
} adb_mem_t;

/* ---- requests to the controller ----------------------------------------------------- */

enum {
	REQ_NONE,
	REQ_SYNC,		/* set the controller up, whatever it did */
	REQ_ADB,		/* cmd, data */
	REQ_POLL_ON,		/* value: a bit for each address to poll */
	REQ_POLL_OFF,
	REQ_CLOCK_GET,		/* the reply is value */
	REQ_CLOCK_SET,		/* value: seconds since 1904 */
	REQ_OFF,		/* the machine */
	REQ_RESET,
	REQ_RAM_READ,		/* value: address. The reply is one byte */
	REQ_RAM_WRITE		/* data[0] */
};

struct adb_rdata;
typedef struct adb_rdata adb_rdata_t;

typedef void adb_done_t(adb_rdata_t *rd, udi_status_t st);

typedef struct {
	int		op;		/* REQ_* */
	udi_ubit8_t	cmd;
	udi_ubit8_t	n;
	udi_ubit8_t	data[ADB_DATA];
	udi_ubit32_t	value;
	adb_done_t	*done;
} adb_req_t;

/*
 * A controller's part. It ends a request with adb_complete(). For what it
 * starts it calls adb_step(), adb_trans() or adb_wait(), one at a time, though
 * a register access may run with the timer.
 */
typedef struct {
	const char	*compatible;
	const char	*name;
	/* what it offers */
	udi_boolean_t	adb, clock;
	const char	*gio_type;	/* "power", "nvram" */
	udi_ubit32_t	gio_size;
	int		n_intr;
	/* for L_INIT */
	udi_ubit8_t	dirb_keep, dirb_set, b_set, ier_off;

	void	(*begin)(adb_rdata_t *rd);	/* rd->req */
	void	(*access)(adb_rdata_t *rd, unsigned b, unsigned sr);
	void	(*event)(adb_rdata_t *rd, unsigned b, unsigned sr);
	void	(*timeout)(adb_rdata_t *rd);
	/* Quadra: the driver has to ask when a device wants to be polled. */
	udi_boolean_t	host_polls;
	/* Something to do that no request asks for? TRUE: it began. */
	udi_boolean_t	(*more)(adb_rdata_t *rd);
} adb_ctl_t;

extern const adb_ctl_t adb_cuda, adb_pmu, adb_macii, adb_via2;

/* ---- state ----------------------------------------------------------------------------- */

#define N_DEV		6	/* keyboards and mice */
#define N_EV		4	/* event cbs for each */
#define N_LED		8	/* SET_LEDS requests queued */
#define N_CLOCK		8	/* requests to the clock */
#define ADB_RAM		256	/* bytes of parameter RAM */
#define N_PACKET	32	/* longer replies are cut off */

/* child IDs: 0 is that of gio_children */
#define CHILD_GIO	0
#define CHILD_CLOCK	1
#define CHILD_DEV	2

typedef struct {
	void		*rdata;		/* udi_child_chan_context_t */
	udi_ubit32_t	child_ID;
} adb_chan_t;

enum { C_NONE, C_BINDING, C_BOUND, C_UNBINDING };

/* a keyboard or mouse, and its child */
typedef struct {
	udi_ubit8_t	addr;		/* now, or 0: it does not answer */
	udi_ubit8_t	orig;		/* after a reset */
	udi_ubit8_t	rank;		/* among those with the same orig */
	udi_ubit8_t	leds;		/* as the client set them */
	adb_state_t	state;

	int		child;		/* C_* */
	udi_channel_t	chan;
	udi_x_input_bind_cb_t *unbind_cb;
	udi_x_input_event_cb_t *ev_free[N_EV];
	int		n_ev, n_ev_free;
	udi_boolean_t	held;		/* changes wait for an event cb */
	udi_boolean_t	dropped;	/* the next batch says so */
	udi_boolean_t	state_lost;
	udi_ubit16_t	frame;
	udi_x_input_ctrl_cb_t *ledq[N_LED];
	int		led_head, led_len;
	udi_boolean_t	led_busy;	/* the first of ledq is under way */
} adb_dev_t;

struct adb_rdata {
	udi_init_context_t init_context;

	const adb_ctl_t	*ctl;

	/* parent */
	udi_cb_t	*bound_ev;	/* the bind in progress */
	udi_bus_bind_cb_t *bind_cb;
	udi_pio_handle_t pio, isr[2];
	adb_mem_t	*mem;
	udi_cb_t	*io_gcb, *tmo_gcb, *pause_gcb;
	udi_channel_t	intr_chan[2];
	int		n_chan, n_attached, n_intr_ev;
	udi_ubit8_t	attr[UDI_MAX_ATTR_SIZE];

	/* management */
	udi_boolean_t	up;		/* bound, the children may bind */
	udi_boolean_t	leaving;	/* unbind, or a bind that failed */
	udi_boolean_t	quiet;		/* leaving: the ADB polling is off */
	udi_boolean_t	down;		/* leaving: the last steps */
	udi_boolean_t	touched;	/* the VIA, since the last L_OFF */
	udi_boolean_t	on_bus;
	udi_status_t	bind_status;	/* a bind that failed: why */
	udi_mgmt_cb_t	*unbind_mgmt;
	udi_mgmt_cb_t	*power_mgmt;	/* SUSPEND or RESUME in progress */
	udi_boolean_t	suspended;
	udi_ubit32_t	enum_next;

	/* what has happened, for the loop in adb_run() */
	udi_boolean_t	running;	/* in the loop */
	udi_boolean_t	io_busy, io_done;
	udi_status_t	io_status;
	udi_ubit16_t	io_result;
	void		(*io_then)(adb_rdata_t *rd); /* NULL: ctl->access */
	udi_boolean_t	tmo_busy, tmo_done;
	udi_boolean_t	kicked;		/* one more wait, see adb_wait() */
	unsigned	tmo_ms;
	udi_boolean_t	event;
	udi_ubit16_t	event_result;
	udi_boolean_t	pausing;	/* no new request until pause_then */
	void		(*pause_then)(adb_rdata_t *rd);

	/* the request */
	adb_req_t	req;
	udi_boolean_t	resync;		/* the controller is out of step */
	udi_boolean_t	retry;		/* and nobody has tried to help it */
	udi_boolean_t	poll_lost;	/* after that, REQ_POLL_ON again */
	udi_ubit32_t	poll_mask;	/* of the last REQ_POLL_ON */
	udi_ubit8_t	reply[N_PACKET];	/* of ADB: the register */
	int		n_reply;
	udi_ubit32_t	value;		/* the clock's reply */

	/* the controller's part */
	int		state, sub;	/* state 0: it is idle */
	udi_ubit8_t	out[16];
	int		n_out, at;
	udi_ubit8_t	in[N_PACKET];
	int		n_in, want;
	udi_boolean_t	attention;	/* PMU: it has a message */
	udi_boolean_t	asked;		/* PMU: also without its interrupt */
	udi_boolean_t	sent;		/* Cuda: the request, PMU: the ADB command */
	int		looks, messages; /* PMU: how many in a row */
	udi_boolean_t	no_bus;		/* there is no ADB on this one */
	udi_boolean_t	timed_out;	/* Quadra: no device answers */
	udi_boolean_t	srq;		/* Quadra: another device has data */
	udi_ubit8_t	last_talk;	/* Quadra: what the transceiver repeats */
	udi_ubit32_t	first;		/* Quadra: the first of two readings */

	/* the ADB bus */
	int		setup;		/* S_* */
	unsigned	scan;		/* the address in question */
	unsigned	moved;		/* where its last device went, or 0 */
	unsigned	next_free;	/* where the next one may go, up to 15 */
	int		rank;
	int		dev_i;
	int		led_dev;	/* whose LEDs are being set */
	adb_dev_t	dev[N_DEV];
	int		n_dev;
	int		turn;		/* who is served next */
	int		poll_dev;	/* Quadra: the device polled last */

	/* the clock */
	udi_boolean_t	clock_bound;
	udi_x_rtc_bind_cb_t *clock_unbind;
	udi_x_rtc_time_cb_t *clock_q[N_CLOCK];	/* [0] may be under way */
	int		clock_n;
	udi_boolean_t	clock_busy;
	udi_boolean_t	written;	/* SET_TIME: reading it back */
	udi_ubit32_t	set_to;

	/* power control, or parameter RAM */
	gio_children_t	gio;
	gio_child_t	gio_child[1];
	udi_boolean_t	gio_waits;	/* gio.req has another step to do */
	udi_boolean_t	gio_check;	/* a write: reading it back */
	udi_ubit32_t	gio_at, gio_n, gio_done;	/* bytes */
	udi_ubit8_t	ram[ADB_RAM];
	udi_buf_path_t	path;
	udi_boolean_t	have_path;
};

/* ---- adb.c, for the controllers -------------------------------------------------------- */

void adb_step(adb_rdata_t *rd, unsigned guard, unsigned acr, int sr,
	      unsigned low, unsigned high, unsigned read);
void adb_trans(adb_rdata_t *rd, unsigned label);
/* Start the timer again. When it ends the interrupt is enabled afresh, in case
 * it got lost, and there is one more such wait before ctl->timeout. */
void adb_wait(adb_rdata_t *rd, unsigned ms);
/* The same without a second chance */
void adb_wait_once(adb_rdata_t *rd, unsigned ms);
void adb_wait_end(adb_rdata_t *rd);
void adb_complete(adb_rdata_t *rd, udi_status_t st);
void adb_run(adb_rdata_t *rd);
/* A device sent this without a request: register 0. */
void adb_input(adb_rdata_t *rd, unsigned cmd, const udi_ubit8_t *data, int n);

#endif
