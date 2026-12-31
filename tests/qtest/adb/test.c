/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * udi_adb with the Cuda and PMU of three Power Macintoshes and the VIAs of a
 * Quadra 800. QMP presses the keys, moves the mouse and tells what became of
 * the machine. The models' traces show what arrived there.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#define UDI_X_INPUT_VERSION 0x091
#include <udi.h>
#include <udi_x_input.h>
#include "../udi_syscon_power/syscon_power_gio.h"
#include "osdep/host.h"
#include "mk_gio.h"
#include "mk_rtc.h"
#include "qt_input.h"
#include "boards.h"

#define VIA_B		0x0000
#define VIA_DIRB	0x0400
#define VIA_SR		0x1400
#define VIA_ACR		0x1600
#define VIA_IFR		0x1a00
#define VIA_IER		0x1c00
#define SR_INT		0x04

static uint64_t via(unsigned reg) { return qt_case->devices[0]->regs[0].base + reg; }
static unsigned get(unsigned reg) { return (unsigned)qt_read(via(reg), 1, QT_LITTLE); }
static void put(unsigned reg, unsigned v) { qt_write(via(reg), 1, QT_LITTLE, v); }
static const char *name(void) { return qt_case->devices[0]->name; }
static bool quadra(void) { return qt_case->board == &q800; }

/* ---- the user -------------------------------------------------------------------- */

static void send(const char *events)
{
	qt_qmp("{\"execute\": \"input-send-event\", \"arguments\": {\"events\": [%s]}}", events);
}

static void key(const char *code, bool down)
{
	char event[160];

	snprintf(event, sizeof event, "{\"type\": \"key\", \"data\": {\"down\": %s, "
		 "\"key\": {\"type\": \"qcode\", \"data\": \"%s\"}}}", down ? "true" : "false", code);
	send(event);
}

static void button(const char *which, bool down)
{
	char event[160];

	snprintf(event, sizeof event, "{\"type\": \"btn\", \"data\": {\"down\": %s, \"button\": \"%s\"}}",
		 down ? "true" : "false", which);
	send(event);
}

static void move(int x, int y)
{
	char events[256];

	snprintf(events, sizeof events, "{\"type\": \"rel\", \"data\": {\"axis\": \"x\", \"value\": %d}}, "
		 "{\"type\": \"rel\", \"data\": {\"axis\": \"y\", \"value\": %d}}", x, y);
	send(events);
}

/* The next event is a key or button at this level. */
static bool next_is(enum qt_input_device device, unsigned page, unsigned usage, int value)
{
	struct qt_input e;

	return QT_WAIT(qt_input_read(device, &e), 200) && e.page == page && e.usage == usage &&
	       e.value == value && e.flags == 0;
}

static bool nothing_more(enum qt_input_device device, unsigned ms)
{
	struct qt_input e;

	return !QT_WAIT(qt_input_read(device, &e), ms);
}

static bool press(const char *code, unsigned page, unsigned usage)
{
	bool ok;

	key(code, true);
	ok = next_is(QT_KEYBOARD, page, usage, 1);
	key(code, false);
	return next_is(QT_KEYBOARD, page, usage, 0) && ok;
}

/* ---- keyboard ----------------------------------------------------------------------- */

/* Written from the HID Usage Tables, by the names of the keys. The model has
 * Help and Insert, Print Screen and F13 and so on as one key each, and only one
 * Command key. */
static const struct { const char *name; unsigned page, usage; } keys[] = {
	{ "a", 7, 0x04 }, { "b", 7, 0x05 }, { "c", 7, 0x06 }, { "d", 7, 0x07 }, { "e", 7, 0x08 },
	{ "f", 7, 0x09 }, { "g", 7, 0x0a }, { "h", 7, 0x0b }, { "i", 7, 0x0c }, { "j", 7, 0x0d },
	{ "k", 7, 0x0e }, { "l", 7, 0x0f }, { "m", 7, 0x10 }, { "n", 7, 0x11 }, { "o", 7, 0x12 },
	{ "p", 7, 0x13 }, { "q", 7, 0x14 }, { "r", 7, 0x15 }, { "s", 7, 0x16 }, { "t", 7, 0x17 },
	{ "u", 7, 0x18 }, { "v", 7, 0x19 }, { "w", 7, 0x1a }, { "x", 7, 0x1b }, { "y", 7, 0x1c },
	{ "z", 7, 0x1d }, { "1", 7, 0x1e }, { "2", 7, 0x1f }, { "3", 7, 0x20 }, { "4", 7, 0x21 },
	{ "5", 7, 0x22 }, { "6", 7, 0x23 }, { "7", 7, 0x24 }, { "8", 7, 0x25 }, { "9", 7, 0x26 },
	{ "0", 7, 0x27 }, { "ret", 7, 0x28 }, { "esc", 7, 0x29 }, { "backspace", 7, 0x2a },
	{ "tab", 7, 0x2b }, { "spc", 7, 0x2c }, { "minus", 7, 0x2d }, { "equal", 7, 0x2e },
	{ "bracket_left", 7, 0x2f }, { "bracket_right", 7, 0x30 }, { "backslash", 7, 0x31 },
	{ "semicolon", 7, 0x33 }, { "apostrophe", 7, 0x34 }, { "grave_accent", 7, 0x35 },
	{ "comma", 7, 0x36 }, { "dot", 7, 0x37 }, { "slash", 7, 0x38 }, { "caps_lock", 7, 0x39 },
	{ "f1", 7, 0x3a }, { "f2", 7, 0x3b }, { "f3", 7, 0x3c }, { "f4", 7, 0x3d }, { "f5", 7, 0x3e },
	{ "f6", 7, 0x3f }, { "f7", 7, 0x40 }, { "f8", 7, 0x41 }, { "f9", 7, 0x42 }, { "f10", 7, 0x43 },
	{ "f11", 7, 0x44 }, { "f12", 7, 0x45 }, { "print", 7, 0x46 }, { "scroll_lock", 7, 0x47 },
	{ "pause", 7, 0x48 }, { "insert", 7, 0x49 }, { "home", 7, 0x4a }, { "pgup", 7, 0x4b },
	{ "delete", 7, 0x4c }, { "end", 7, 0x4d }, { "pgdn", 7, 0x4e }, { "right", 7, 0x4f },
	{ "left", 7, 0x50 }, { "down", 7, 0x51 }, { "up", 7, 0x52 }, { "num_lock", 7, 0x53 },
	{ "kp_divide", 7, 0x54 }, { "kp_multiply", 7, 0x55 }, { "kp_subtract", 7, 0x56 },
	{ "kp_add", 7, 0x57 }, { "kp_enter", 7, 0x58 }, { "kp_1", 7, 0x59 }, { "kp_2", 7, 0x5a },
	{ "kp_3", 7, 0x5b }, { "kp_4", 7, 0x5c }, { "kp_5", 7, 0x5d }, { "kp_6", 7, 0x5e },
	{ "kp_7", 7, 0x5f }, { "kp_8", 7, 0x60 }, { "kp_9", 7, 0x61 }, { "kp_0", 7, 0x62 },
	{ "kp_decimal", 7, 0x63 }, { "kp_equals", 7, 0x67 }, { "ctrl", 7, 0xe0 }, { "shift", 7, 0xe1 },
	{ "alt", 7, 0xe2 }, { "meta_l", 7, 0xe3 }, { "ctrl_r", 7, 0xe4 }, { "shift_r", 7, 0xe5 },
	{ "alt_r", 7, 0xe6 }, { "power", 1, 0x81 },
};
#define N_KEYS (sizeof keys / sizeof *keys)

#define EVENT(k, down) "{\"type\": \"key\", \"data\": {\"down\": " down ", \"key\": {\"type\": \"qcode\", \"data\": \"" k "\"}}}"
#define DOWN(k)	EVENT(k, "true")
#define UP(k)	EVENT(k, "false")

static void drain(void);

static void keyboard(void)
{
	struct qt_input e;
	unsigned i, good = 0, seen, batch;
	unsigned long interrupts = qt_interrupts(name());
	bool ok = true;

	for (i = 0; i < N_KEYS; i++) {
		if (press(qt_fault("other-key") && !strcmp(keys[i].name, "k") ? "j" : keys[i].name, keys[i].page,
			  keys[i].usage))
			good++;
		else
			qt_check(false, "key %s is usage 0x%x of page %u", keys[i].name, keys[i].usage, keys[i].page);
	}
	interrupts = qt_interrupts(name()) - interrupts;
	qt_check(good == N_KEYS, "%u of %u keys report the usage of their name, down and up, in %lu interrupts", good,
		 (unsigned)N_KEYS, interrupts);
	/* one for each byte at least, and a packet has two and more */
	qt_check(interrupts >= 4 * N_KEYS, "each byte came with one");

	for (i = 0; i < 10; i++) {
		key(keys[i].name, true);
		ok &= next_is(QT_KEYBOARD, 7, keys[i].usage, 1);
	}
	for (i = 10; i-- > 0; ) {
		key(keys[i].name, false);
		ok &= next_is(QT_KEYBOARD, 7, keys[i].usage, 0);
	}
	qt_check(ok, "ten keys at once");

	/* The keyboard sends two changes at a time, so one key can go down and
	 * up in the same packet. */
	send(DOWN("shift") ", " DOWN("u") ", " UP("u") ", " DOWN("d") ", " UP("d") ", " UP("shift") ", "
	     DOWN("i") ", " UP("i"));
	ok = next_is(QT_KEYBOARD, 7, 0xe1, 1) && next_is(QT_KEYBOARD, 7, 0x18, 1) && next_is(QT_KEYBOARD, 7, 0x18, 0) &&
	     next_is(QT_KEYBOARD, 7, 0x07, 1) && next_is(QT_KEYBOARD, 7, 0x07, 0) && next_is(QT_KEYBOARD, 7, 0xe1, 0) &&
	     next_is(QT_KEYBOARD, 7, 0x0c, 1) && next_is(QT_KEYBOARD, 7, 0x0c, 0);
	qt_check(ok && nothing_more(QT_KEYBOARD, 60), "eight changes in one burst keep their order");

	/* While the client keeps the events: more changes than control blocks. */
	qt_check(qt_input_flags(QT_KEYBOARD) == 0, "nothing was lost so far");
	qt_input_hold(QT_KEYBOARD, 1);
	key("shift", true);
	key("b", true);
	key("b", false);
	key("c", true);
	qt_run(200000);
	for (seen = 0; qt_input_read(QT_KEYBOARD, &e); seen++)
		;
	qt_check(seen == 4 && qt_input_held(QT_KEYBOARD) == 4, "a client that keeps the events gets %u", seen);
	key("shift", false);
	key("q", true);
	key("w", true);
	key("w", false);
	key("e", true);
	qt_check(nothing_more(QT_KEYBOARD, 200), "and then no more");
	qt_input_hold(QT_KEYBOARD, 0);
	ok = QT_WAIT(qt_input_read(QT_KEYBOARD, &e), 100) && e.page == 7 && e.usage == 0xe1 && !e.value;
	batch = e.batch;
	ok &= next_is(QT_KEYBOARD, 7, 0x08, 1) && next_is(QT_KEYBOARD, 7, 0x14, 1) && nothing_more(QT_KEYBOARD, 60);
	qt_check(ok && qt_input_flags(QT_KEYBOARD) == UDI_X_INPUT_DROPPED,
		 "then batch %u has what changed in between, and says that some is gone", batch);
	key("c", false);
	key("q", false);
	key("e", false);
	qt_check(next_is(QT_KEYBOARD, 7, 0x06, 0) && next_is(QT_KEYBOARD, 7, 0x14, 0) &&
		 next_is(QT_KEYBOARD, 7, 0x08, 0) && !qt_input_flags(QT_KEYBOARD), "no key is stuck");
}

/* More keys go down than fit in one event. The batches are one frame. */
static void large_frame(void)
{
	enum { FIRST = 4, LAST = 44 };
	struct qt_input e;
	unsigned i, n = 0, good = 0, frame = 0;

	qt_input_hold(QT_KEYBOARD, 1);
	for (i = 0; i < LAST; i++) {
		key(keys[i].name, true);
		qt_run(25000);
	}
	drain();
	qt_input_flags(QT_KEYBOARD);
	qt_input_hold(QT_KEYBOARD, 0);
	while (QT_WAIT(qt_input_read(QT_KEYBOARD, &e), 60)) {
		if (n++ == 0)
			frame = e.batch;
		for (i = FIRST; i < LAST; i++)
			good += keys[i].usage == e.usage && e.value == 1 && e.batch == frame;
	}
	i = qt_input_flags(QT_KEYBOARD);
	qt_check(n == LAST - FIRST && good == n && i == (UDI_X_INPUT_DROPPED | UDI_X_INPUT_MORE),
		 "%u keys at once are one frame in several events, with flags 0x%x", n, i);
	for (i = n = 0; i < LAST; i++) {
		key(keys[i].name, false);
		n += next_is(QT_KEYBOARD, 7, keys[i].usage, 0);
	}
	qt_check(n == LAST && !qt_input_flags(QT_KEYBOARD), "and all go up");
}

/* ---- mouse ----------------------------------------------------------------------------- */

struct motion { int x, y; unsigned packets; bool ok; };

/* The sum of all motion that arrives. */
static struct motion motion(void)
{
	struct motion m = { .ok = true };
	struct qt_input e;
	unsigned last = ~0u;

	while (QT_WAIT(qt_input_read(QT_MOUSE, &e), 100)) {
		m.ok &= e.page == 1 && e.flags == UDI_X_INPUT_REL && e.value;
		m.packets += e.batch != last;
		last = e.batch;
		if (e.usage == 0x30)
			m.x += e.value;
		else if (e.usage == 0x31)
			m.y += e.value;
		else
			m.ok = false;
	}
	return m;
}

static void mouse(void)
{
	/* A packet has seven bits for each axis. The model does not use -64. */
	static const struct { int x, y; unsigned packets; } moves[] = {
		{ 1, 0, 1 }, { 0, 1, 1 }, { -1, 0, 1 }, { 0, -1, 1 }, { 5, -3, 1 }, { -6, 10, 1 }, { 63, 63, 1 },
		{ -63, -63, 1 }, { 300, -200, 5 }, { -64, 64, 2 },
	};
	struct motion m;
	unsigned i, good = 0;

	for (i = 0; i < sizeof moves / sizeof *moves; i++) {
		move(moves[i].x + (qt_fault("other-motion") && i == 4), moves[i].y);
		m = motion();
		if (m.ok && m.x == moves[i].x && m.y == moves[i].y && m.packets == moves[i].packets)
			good++;
		else
			qt_check(false, "motion by %d, %d arrives as %d, %d in %u", moves[i].x, moves[i].y, m.x, m.y,
				 m.packets);
	}
	qt_check(good == i, "%u motions arrive as they were made", good);

	button("left", true);
	good = next_is(QT_MOUSE, 9, 1, 1);
	button("right", true);
	good += next_is(QT_MOUSE, 9, 2, 1);
	button("left", false);
	good += next_is(QT_MOUSE, 9, 1, 0);
	button("right", false);
	good += next_is(QT_MOUSE, 9, 2, 0);
	qt_check(good == 4 && nothing_more(QT_MOUSE, 60), "two buttons, down together");

	qt_check(qt_input_flags(QT_MOUSE) == 0, "nothing was lost so far");
	qt_input_hold(QT_MOUSE, 1);
	for (i = 0; i < 20; i++) {
		move(3, -2);
		qt_run(25000);
	}
	i = qt_input_held(QT_MOUSE);
	qt_input_hold(QT_MOUSE, 0);
	m = motion();
	qt_check(i == 4 && m.ok && m.x == 60 && m.y == -40 && m.packets == 5 &&
		 qt_input_flags(QT_MOUSE) == UDI_X_INPUT_DROPPED,
		 "20 motions for a client that keeps the events add up to %d, %d", m.x, m.y);
}

/* ---- clock --------------------------------------------------------------------------------- */

static struct mk_rtc_result clock_request(enum mk_rtc_op op, const struct mk_rtc_time *t)
{
	struct mk_rtc_result r = { 0 };

	if (mk_rtc_start(op, t) || !QT_WAIT(mk_rtc_done(&r), 5000))
		qt_check(false, "the clock answers");
	return r;
}

static bool reads(struct mk_rtc_time t, unsigned slack)
{
	struct mk_rtc_result r = clock_request(MK_RTC_GET, NULL);
	bool ok = r.ok && !r.invalid && r.time.sec - t.sec <= slack;

	t.sec = r.time.sec;
	ok = ok && r.time.year == t.year && r.time.month == t.month && r.time.day == t.day && r.time.hour == t.hour &&
	     r.time.min == t.min && r.time.wday == t.wday;
	if (!ok)
		qt_log("the clock: status %u%s, %u-%u-%u %u:%02u:%02u, day %u", r.status, r.invalid ? ", invalid" : "",
		       r.time.year, r.time.month, r.time.day, r.time.hour, r.time.min, r.time.sec, r.time.wday);
	return ok;
}

/* The machine starts then. Every run needs less than 50 s of virtual time until
 * it looks at the clock first. */
#define START	"-rtc", "base=2027-07-04T17:06:02,clock=vm"

static void clock_first(void)
{
	struct mk_rtc_time t = { 2027, 7, qt_fault("other-day") ? 5 : 4, 17, 6, 2, 0 };
	struct mk_rtc_result a, b;

	qt_check(reads(t, 57), "the clock has the time at which the machine started");
	a = clock_request(MK_RTC_GET, NULL);
	qt_run(7000000);
	b = clock_request(MK_RTC_GET, NULL);
	qt_check((b.time.sec + 60 - a.time.sec) % 60 - 7 <= 1, "seven seconds later it is %u s on",
		 (b.time.sec + 60 - a.time.sec) % 60);
}

static void clock_set(void)
{
	static const struct mk_rtc_time set[] = {
		{ 2026, 12, 31, 23, 59, 59, 4 }, { 2028, 2, 28, 23, 59, 58, 1 }, { 2000, 2, 29, 12, 0, 0, 2 },
		{ 1984, 1, 1, 0, 0, 0, 0 }, { 2039, 12, 31, 23, 59, 50, 6 }, { 2027, 3, 1, 0, 0, 0, 1 },
	};
	static const struct mk_rtc_time bad[] = {
		{ 1983, 12, 31, 0, 0, 0, 6 }, { 2040, 1, 1, 0, 0, 0, 0 }, { 2027, 2, 29, 0, 0, 0, 1 },
		{ 2027, 13, 1, 0, 0, 0, 1 }, { 2027, 1, 0, 0, 0, 0, 1 }, { 2027, 1, 1, 24, 0, 0, 1 },
		{ 2027, 1, 1, 0, 60, 0, 1 }, { 2027, 1, 1, 0, 0, 60, 1 },
	};
	struct mk_rtc_result r;
	struct mk_rtc_burst burst;
	unsigned i, good = 0;

	for (i = 0; i < 6; i++) {
		r = clock_request(MK_RTC_SET, &set[i]);
		good += r.ok && (i == 0 || reads(set[i], 1));
	}
	qt_check(good == 6, "%u of 6 times are set and read", good);
	clock_request(MK_RTC_SET, &set[1]);
	qt_run(3000000);
	qt_check(reads((struct mk_rtc_time){ 2028, 2, 29, 0, 0, 1, 2 }, 1), "the clock goes on, into a leap day");
	for (i = good = 0; i < 8; i++)
		good += clock_request(MK_RTC_SET, &bad[i]).status == UDI_STAT_INVALID_STATE;
	qt_check(good == 8 && reads((struct mk_rtc_time){ 2028, 2, 29, 0, 0, 1, 2 }, 5),
		 "%u of 8 times that it cannot hold are refused, and it goes on", good);
	qt_check(clock_request(MK_RTC_GET_ALARM, NULL).status == UDI_STAT_NOT_SUPPORTED, "it has no alarm");

	mk_rtc_burst_start(12);
	qt_check(QT_WAIT((mk_rtc_burst_result(&burst), burst.ok + burst.busy + burst.terminated + burst.other == 12), 3000) &&
		 burst.ok == 8 && burst.busy == 4, "of 12 requests at once %u are done and %u refused", burst.ok, burst.busy);
}

/* ---- all together ---------------------------------------------------------------------------- */

static bool ready(void)
{
	return qt_check(qt_bound("udi_adb") == 1 && qt_input_info(QT_KEYBOARD) && qt_input_info(QT_MOUSE) &&
			mk_rtc_ready() && mk_gio_units() == 1, "a keyboard, a mouse, the clock and one more are bound");
}

static void drain(void)
{
	struct qt_input e;

	while (qt_input_read(QT_KEYBOARD, &e) || qt_input_read(QT_MOUSE, &e))
		;
}

/* Unbind with a client that keeps events, with a key down, and with requests
 * for the LEDs and the clock under way. */
static void unbind(void)
{
	unsigned i, terminated = 0, ended = 0;
	unsigned long status, interrupts;
	struct mk_rtc_burst burst;

	key("a", true);
	qt_check(next_is(QT_KEYBOARD, 7, 4, 1), "a key is down");
	qt_input_hold(QT_KEYBOARD, 1);
	key("b", true);
	qt_input_hold(QT_MOUSE, 1);
	move(1, 1);
	qt_run(100000);
	qt_check(qt_input_held(QT_KEYBOARD) == 1 && qt_input_held(QT_MOUSE) == 1, "two events are kept");
	/* without time, so that they get no further than a byte or two */
	mk_rtc_burst_start(5);
	while (mk_rtc_burst_result(&burst), burst.sent < 5)
		qt_poll();
	for (i = 0; i < 5; i++)
		qt_input_control(QT_KEYBOARD, UDI_X_INPUT_CTRL_SET_LEDS, i);
	qt_poll();		/* the client sends them */
	qt_unbind("udi_adb");
	while (qt_input_controlled(QT_KEYBOARD, &status)) {
		ended++;
		terminated += status == UDI_STAT_TERMINATED;
	}
	mk_rtc_burst_result(&burst);
	qt_check(ended == 5 && terminated >= 4, "unbinding returns all 5 LED requests, %u of them as terminated", terminated);
	/* That of the Quadra needs no interrupt and answers at once. */
	qt_check(burst.ok + burst.terminated == 5 && burst.terminated >= (quadra() ? 0 : 4),
		 "and 5 of the clock, %u as terminated", burst.terminated);
	qt_check(!(get(VIA_IER) & SR_INT), "the interrupt is off");
	interrupts = qt_interrupts(NULL);
	key("a", false);
	key("b", false);
	move(9, 9);
	qt_run(200000);
	qt_check(qt_interrupts(NULL) == interrupts, "and stays quiet");

	qt_rescan();
	if (!QT_WAIT(qt_bound("udi_adb") == 1, 3000) || !ready())
		return;
	qt_run(200000);
	drain();
	qt_check(press("d", 7, 7) && nothing_more(QT_KEYBOARD, 60), "bound again, the keyboard works");
	move(7, 8);
	qt_check(motion().x == 7, "and the mouse");
}

static void run(void)
{
	const struct qt_input_info *k, *m;

	if (!ready())
		return;
	k = qt_input_info(QT_KEYBOARD);
	m = qt_input_info(QT_MOUSE);
	qt_check(k->kinds == UDI_X_INPUT_KIND_KEYBOARD && k->leds == 7 && !k->buttons, "a keyboard with three LEDs");
	qt_check(m->kinds == UDI_X_INPUT_KIND_POINTER && m->buttons == 2 && !m->leds, "a mouse with two buttons");
	clock_first();
	keyboard();
	large_frame();
	mouse();
	if (!quadra())		/* its model ignores what is written to the clock */
		clock_set();
	unbind();
}

/* ---- LEDs -------------------------------------------------------------------------------------- */

/* The models' traces show the bytes as they reach the bus. All their other
 * lines are complaints. */
static struct { long at; unsigned complaints; unsigned cmd; int n, data; } trace;

/* A byte of a request to a device: the command, then the data. */
static unsigned adb_byte(bool first, unsigned b, int *last)
{
	if (first)
		trace.n = 0;
	else
		trace.n++;
	if (trace.n == 0)
		trace.cmd = b;
	/* LEDs are the second byte of register 2, 0 for on. */
	if (trace.n != 2 || (trace.cmd & 0xf) != 0xa)
		return 0;
	*last = ~b & 0xff;
	return 1;
}

static unsigned led_changes(int *last)
{
	FILE *f;
	char line[300], state[8];
	const char *p;
	unsigned n = 0, i, v, b[5];

	qt_qemu_finish();
	f = fopen(qt_path("guest-errors.log"), "r");
	if (!f)
		qt_fatal("no trace");
	fseek(f, trace.at, SEEK_SET);
	while (fgets(line, sizeof line, f)) {
		if ((p = strstr(line, "cuda_packet_receive_data ["))) {
			/* the kind of packet comes first */
			if (sscanf(p, "cuda_packet_receive_data [%u] 0x%x", &i, &v) == 2 && i >= 1)
				n += adb_byte(i == 1, v, last);
		} else if ((p = strstr(line, "pmu_cmd_adb_request "))) {
			if (sscanf(p, "pmu_cmd_adb_request ADB request: len=%*d, cmd=0x%x, pflags=0x%x, adblen=%u: 0x%x 0x%x",
				   &b[0], &b[1], &b[2], &b[3], &b[4]) == 5 && b[2] == 2) {
				adb_byte(true, b[0], last);
				adb_byte(false, b[3], last);
				n += adb_byte(false, b[4], last);
			}
		} else if ((p = strstr(line, "via1_adb_send state "))) {
			if (sscanf(p, "via1_adb_send state %7s data=0x%x", state, &v) == 2 && strcmp(state, "IDLE"))
				n += adb_byte(!strcmp(state, "NEW"), v, last);
		} else if (!strstr(line, ".bios', reason: rejected")) {
			/* that is QEMU's own start */
			qt_log("model: %s", line);
			trace.complaints++;
		}
	}
	trace.at = ftell(f);
	fclose(f);
	return n;
}

static unsigned long control(enum qt_input_device device, unsigned op, unsigned argument)
{
	unsigned long status;

	if (qt_input_control(device, op, argument) || !QT_WAIT(qt_input_controlled(device, &status), 5000))
		qt_fatal("a request is not answered");
	return status;
}

static void leds(void)
{
	unsigned i, good = 0;
	unsigned long status;
	int got = -1;

	if (!ready())
		return;
	qt_check(led_changes(&got) == 1 && got == 0, "at first the LEDs are off");
	for (i = 1; i <= 8; i++) {
		unsigned want = i % 8, ask = want == 1 && qt_fault("other-led") ? 2 : want;

		got = -1;
		/* Num, Caps and Scroll Lock, in the order of HID */
		if (i == 5)
			ask |= 0xf8;		/* LEDs that it does not have */
		good += control(QT_KEYBOARD, UDI_X_INPUT_CTRL_SET_LEDS, ask) == UDI_OK && led_changes(&got) == 1 &&
			got == (int)want;
	}
	qt_check(good == 8, "%u of 8 settings of the LEDs reach the keyboard", good);
	qt_check(control(QT_KEYBOARD, UDI_X_INPUT_CTRL_GET_STATE, 0) == UDI_STAT_NOT_SUPPORTED &&
		 control(QT_KEYBOARD, UDI_X_INPUT_CTRL_SET_WAKE, 1) == UDI_STAT_NOT_SUPPORTED &&
		 control(QT_MOUSE, UDI_X_INPUT_CTRL_SET_LEDS, 1) == UDI_STAT_NOT_SUPPORTED && !led_changes(&got),
		 "other requests, and LEDs of a mouse, are refused");
	for (i = 0; i < 9; i++)
		qt_input_control(QT_KEYBOARD, UDI_X_INPUT_CTRL_SET_LEDS, i % 8);
	key("a", true);
	for (i = good = 0; i < 9 && QT_WAIT(qt_input_controlled(QT_KEYBOARD, &status), 1000); i++)
		good += status == (i ? UDI_OK : UDI_STAT_BUSY);
	key("a", false);
	qt_check(i == 9 && good == 9 && led_changes(&got) == 8 && got == 7,
		 "eight requests at once are done in order, a ninth is refused");
	qt_check(next_is(QT_KEYBOARD, 7, 4, 1) && next_is(QT_KEYBOARD, 7, 4, 0), "a key in between is reported");
	led_changes(&got);
	qt_check(!trace.complaints, "the model has no complaint");
}

/* ---- power --------------------------------------------------------------------------------------- */

/* The next event of the kind, or NULL. */
static const char *look(const char *kind)
{
	qt_qemu_finish();
	qt_qmp("{\"execute\": \"query-status\"}");
	return qt_qmp_event(kind);
}

/* The machine ends in this way for this reason, and in no other. */
static bool event(const char *kind, const char *reason)
{
	const char *line = NULL, *other = strcmp(kind, "RESET") ? "RESET" : "SHUTDOWN";
	char text[100];
	bool ok;

	snprintf(text, sizeof text, "\"reason\": \"%s\"", reason);
	(void)QT_WAIT((line = look(kind)) != NULL, 50);
	qt_hold_interrupts(true);	/* the models leave the line as it was */
	ok = line && strstr(line, text) && strstr(line, "\"guest\": true");
	if (!ok)
		qt_log("%s: %s", kind, line ? line : "no event");
	return ok && !qt_qmp_event(kind) && !qt_qmp_event(other);
}

static unsigned gio(unsigned op, unsigned long offset, void *data, unsigned size, unsigned ms)
{
	return mk_gio(0, op, offset, data, size, ms);
}

/* One request, and what it did before the driver gave up. */
static void ends(unsigned op, const char *what, const char *kind, const char *reason)
{
	uint64_t start = qt_now();
	unsigned status;

	if (qt_fault("other-operation"))
		op = op == POWER_GIO_OP_OFF ? POWER_GIO_OP_RESET : POWER_GIO_OP_OFF;
	if (mk_gio_start(0, 0, op, 0, NULL, 0))
		qt_fatal("not accepted");
	qt_check(event(kind, reason), "%s: %s, %s", what, kind, reason);
	qt_check(!mk_gio_done(0, 0, &status, NULL), "no answer yet");
	qt_check(QT_WAIT(mk_gio_done(0, 0, &status, NULL), 3000) && status == UDI_STAT_NOT_RESPONDING &&
		 qt_now() - start >= 1000000000, "as the test goes on, there is one after %u ms",
		 (unsigned)((qt_now() - start) / 1000000));
}

static void refuses(void)
{
	uint8_t b[4] = { 0 };
	unsigned n = 0;

	n += gio(POWER_GIO_OP_OFF, 1, NULL, 0, 10) == UDI_STAT_NOT_UNDERSTOOD;
	n += gio(POWER_GIO_OP_OFF, 0, b, 4, 10) == UDI_STAT_NOT_UNDERSTOOD;
	n += gio(POWER_GIO_OP_OFF, 1ul << 32, NULL, 0, 10) == UDI_STAT_NOT_UNDERSTOOD;
	n += gio(POWER_GIO_OP_FAIL, 0, NULL, 0, 10) == UDI_STAT_NOT_SUPPORTED;
	n += gio(UDI_GIO_OP_READ, 0, b, 4, 10) == UDI_STAT_NOT_SUPPORTED;
	qt_qemu_finish();
	qt_qmp("{\"execute\": \"query-status\"}");
	qt_check(n == 5 && !qt_qmp_event("SHUTDOWN") && !qt_qmp_event("RESET"),
		 "%u of 5 malformed requests are refused and do nothing", n);
}

static void power(void)
{
	bool only = qt_case->devices[0] == &via2;

	if (!qt_check(qt_bound("udi_adb") == 1 && mk_gio_units() == 1 && !mk_gio_size(0) && mk_rtc_ready() == !only,
		      "the driver and its power control are bound"))
		return;
	refuses();
	if (only)
		qt_check(gio(POWER_GIO_OP_RESET, 0, NULL, 0, 10) == UDI_STAT_NOT_SUPPORTED, "there is no reset");
	ends(POWER_GIO_OP_OFF, "off", "SHUTDOWN", "guest-shutdown");
}

/* The reset takes away the address of the mac-io chip, so this is the end. */
static void reset(void)
{
	unsigned long unclaimed;

	if (!qt_check(qt_bound("udi_adb") == 1 && mk_gio_units() == 1, "the driver and its power control are bound"))
		return;
	ends(POWER_GIO_OP_RESET, "reset", "RESET", "guest-reset");
	/* The model leaves its line high, and the driver sees no flag at an
	 * address where nothing is, until the test holds the interrupts. */
	unclaimed = qt_unclaimed();
	qt_check(unclaimed <= 2, "%lu interrupts came from the chip after it was gone", unclaimed);
}

/* This PMU has no ADB, and says so by not answering. */
static void no_bus(void)
{
	if (!qt_check(qt_bound("udi_adb") == 1 && !qt_input_info(QT_KEYBOARD) && !qt_input_info(QT_MOUSE) &&
		      mk_rtc_ready() && mk_gio_units() == 1, "the clock and power control are bound, and no keyboard"))
		return;
	clock_first();
	clock_set();
}

/* ---- parameter RAM --------------------------------------------------------------------------------- */

static uint8_t pram[256];

static void prepare_pram(void)
{
	uint8_t bit;

	qt_pattern(pram, sizeof pram, 5);
	qt_save("pram.img", pram, sizeof pram);
	bit = pram[77] ^ 0x20;
	if (qt_fault("changed-pram"))
		qt_patch("pram.img", 77, &bit, 1);
}

static bool image_is(const uint8_t *want)
{
	uint8_t image[256];

	qt_qemu_finish();
	qt_load("pram.img", 0, image, sizeof image);
	return !memcmp(image, want, sizeof image);
}

static void parameter_ram(void)
{
	static uint8_t b[257], more[40];
	struct mk_rtc_time t = { 2027, 7, 4, 17, 6, 2, 0 };
	struct mk_rtc_result r;
	unsigned status, n = 0;

	if (!ready())
		return;
	qt_check(mk_gio_size(0) == 256, "the parameter RAM has %lu bytes", mk_gio_size(0));
	qt_check(gio(UDI_GIO_OP_READ, 0, b, 256, 5000) == UDI_OK && !memcmp(b, pram, 256), "it reads as the file");
	qt_check(gio(UDI_GIO_OP_READ, 250, b, 6, 5000) == UDI_OK && !memcmp(b, pram + 250, 6), "also its last bytes");
	qt_pattern(more, sizeof more, 9);
	memcpy(pram + 13, more, sizeof more);
	qt_check(gio(UDI_GIO_OP_WRITE, 13, more, sizeof more, 5000) == UDI_OK && image_is(pram),
		 "%u bytes are written, across a sector, and no others", (unsigned)sizeof more);
	pram[255] ^= 0xff;
	qt_check(gio(UDI_GIO_OP_WRITE, 255, pram + 255, 1, 5000) == UDI_OK && image_is(pram), "so is the last one");
	n += gio(UDI_GIO_OP_READ, 0, b, 257, 10) == UDI_STAT_NOT_UNDERSTOOD;
	n += gio(UDI_GIO_OP_WRITE, 256, b, 1, 10) == UDI_STAT_NOT_UNDERSTOOD;
	n += gio(UDI_GIO_OP_READ, 1ul << 32, b, 1, 10) == UDI_STAT_NOT_UNDERSTOOD;
	n += gio(POWER_GIO_OP_OFF, 0, NULL, 0, 10) == UDI_STAT_NOT_SUPPORTED;
	n += gio(UDI_GIO_OP_READ, 256, NULL, 0, 10) == UDI_OK;
	qt_check(n == 5 && image_is(pram), "%u of 5 requests at or past the end are answered, and do nothing", n);

	/* The keyboard and the clock share the chip's lines. */
	mk_gio_start(0, 1, UDI_GIO_OP_READ, 0, b, 256);
	key("x", true);
	qt_check(reads(t, 57) && !mk_gio_done(0, 1, &status, NULL), "the clock is read during a long request");
	key("x", false);
	qt_check(QT_WAIT(mk_gio_done(0, 1, &status, NULL), 5000) && status == UDI_OK && !memcmp(b, pram, 256) &&
		 next_is(QT_KEYBOARD, 7, 0x1b, 1) && next_is(QT_KEYBOARD, 7, 0x1b, 0), "that is right, and a key arrives");

	/* The model has no register behind these, so nothing changes. */
	t.year++;
	r = clock_request(MK_RTC_SET, &t);
	qt_check(r.status == UDI_STAT_HW_PROBLEM, "a clock that does not take the time is an error");
	t.year--;
	qt_check(reads(t, 57), "it still runs");

	mk_gio_start(0, 1, UDI_GIO_OP_READ, 0, b, 256);
	mk_gio_start(0, 2, UDI_GIO_OP_WRITE, 0, more, sizeof more);
	qt_unbind("udi_adb");
	qt_check(mk_gio_done(0, 1, &status, NULL) && status == UDI_STAT_TERMINATED, "unbinding ends a read");
	qt_check(mk_gio_done(0, 2, &status, NULL) && status == UDI_STAT_TERMINATED && image_is(pram),
		 "and a write that has not begun");
}

/* ---- suspend and resume ---------------------------------------------------------------------------- */

static bool power_state(bool up)
{
	qt_power_start("udi_adb", up);
	return QT_WAIT(qt_powered(), 5000);
}

/* Unbind a suspended driver that holds requests, some of which had begun. */
static void unbind_suspended(void)
{
	static uint8_t ram[64];
	struct mk_rtc_time t = { 2028, 2, 28, 23, 59, 58, 1 };
	struct mk_rtc_result r = { 0 };
	unsigned long led = 0;
	unsigned status = 0;

	if (quadra()) {
		mk_gio_start(0, 1, UDI_GIO_OP_READ, 0, ram, sizeof ram);
	} else {
		mk_rtc_start(MK_RTC_SET, &t);
		qt_poll();
	}
	qt_check(power_state(false), "it suspends again");
	if (quadra())
		mk_rtc_start(MK_RTC_GET, NULL);
	else
		mk_gio_start(0, 1, POWER_GIO_OP_OFF, 0, NULL, 0);
	qt_input_control(QT_KEYBOARD, UDI_X_INPUT_CTRL_SET_LEDS, 7);
	qt_run(300000);
	qt_check(!mk_rtc_done(&r) && !mk_gio_done(0, 1, &status, NULL) && !qt_input_controlled(QT_KEYBOARD, &led),
		 "it holds three requests, one of them begun");
	qt_unbind("udi_adb");
	qt_check(mk_rtc_done(&r) && r.status == UDI_STAT_TERMINATED && mk_gio_done(0, 1, &status, NULL) &&
		 status == UDI_STAT_TERMINATED && qt_input_controlled(QT_KEYBOARD, &led) && led == UDI_STAT_TERMINATED,
		 "unbinding ends all of them as terminated");
	qt_qemu_finish();
	qt_qmp("{\"execute\": \"query-status\"}");
	qt_check(!qt_qmp_event("SHUTDOWN"), "and the machine is still on");
}

static void suspended(void)
{
	struct qt_input e;
	unsigned long before, status;
	unsigned flags;
	struct mk_rtc_result r = { 0 };
	bool ok;

	if (!ready())
		return;
	control(QT_KEYBOARD, UDI_X_INPUT_CTRL_SET_LEDS, 5);
	key("a", true);
	qt_check(next_is(QT_KEYBOARD, 7, 4, 1), "a key is down");
	if (!qt_check(qt_fault("no-suspend") || power_state(false), "it suspends"))
		return;
	qt_run(50000);
	before = qt_interrupts(NULL);
	key("b", true);
	move(5, 5);
	qt_check(nothing_more(QT_KEYBOARD, 300) && nothing_more(QT_MOUSE, 1), "then keys and motion are not reported");
	/* The transceiver of the Quadra model goes on by itself. */
	qt_check(quadra() || qt_interrupts(NULL) == before, "%lu interrupts meanwhile", qt_interrupts(NULL) - before);
	mk_rtc_start(MK_RTC_GET, NULL);
	qt_input_control(QT_KEYBOARD, UDI_X_INPUT_CTRL_SET_LEDS, 2);
	qt_run(300000);
	qt_check(!mk_rtc_done(&r) && !qt_input_controlled(QT_KEYBOARD, &status), "requests wait");
	key("b", false);
	qt_check(power_state(true), "it resumes");
	ok = QT_WAIT(qt_input_read(QT_KEYBOARD, &e), 500) && e.page == 7 && e.usage == 4 && !e.value;
	flags = qt_input_flags(QT_KEYBOARD);
	qt_check(ok && (flags & UDI_X_INPUT_STATE_LOST), "the key that was down is released, with flags 0x%x", flags);
	qt_check(QT_WAIT(mk_rtc_done(&r), 5000) && r.ok && QT_WAIT(qt_input_controlled(QT_KEYBOARD, &status), 5000) &&
		 status == UDI_OK, "the requests are done");
	key("a", false);
	qt_run(300000);
	drain();
	qt_check(press("d", 7, 7) && nothing_more(QT_KEYBOARD, 60), "the keyboard works");
	move(7, -8);
	qt_check(motion().x == 7, "and the mouse");
	unbind_suspended();
}

/* ---- trouble ----------------------------------------------------------------------------------------- */

static bool works(void)
{
	struct mk_rtc_result r;

	qt_run(300000);
	drain();
	r = clock_request(MK_RTC_GET, NULL);
	return r.ok && !r.invalid && press("d", 7, 7) && control(QT_KEYBOARD, UDI_X_INPUT_CTRL_SET_LEDS, 1) == UDI_OK;
}

/* Something turns the interrupt off behind the driver's back. */
static void lost_interrupt(void)
{
	uint64_t start;
	unsigned long status;

	put(VIA_IER, SR_INT);
	start = qt_now();
	/* The LEDs are at the end of the shift register with every controller. */
	status = control(QT_KEYBOARD, UDI_X_INPUT_CTRL_SET_LEDS, 2);
	qt_check(status == UDI_OK && (get(VIA_IER) & SR_INT),
		 "a request finds the interrupt off, turns it on and is done after %u ms",
		 (unsigned)((qt_now() - start) / 1000000));
	qt_check(works(), "all works");
}

/* The controller has a key, which the driver does not know when it begins a
 * request. */
static void collision(void)
{
	unsigned long status = ~0ul;
	bool ok;

	qt_hold_interrupts(true);
	key("k", true);
	qt_run(60000);
	qt_input_control(QT_KEYBOARD, UDI_X_INPUT_CTRL_SET_LEDS, 6);
	qt_poll();
	qt_hold_interrupts(false);
	ok = next_is(QT_KEYBOARD, 7, 0x0e, 1);
	qt_check(ok && QT_WAIT(qt_input_controlled(QT_KEYBOARD, &status), 1000) && status == UDI_OK,
		 "a key and a request at the same time: both are done");
	key("k", false);
	qt_check(next_is(QT_KEYBOARD, 7, 0x0e, 0), "and the key goes up");
}

/* The same, but the interrupt for the key has been taken already. The request is
 * ahead of it in the queue, so what the interrupt saw reaches the driver only
 * after the transfer for the request has begun. */
static void overtaken(void)
{
	unsigned long status = ~0ul;
	uint64_t start;
	bool ok;

	qt_hold_interrupts(true);
	key("k", true);
	qt_run(60000);
	start = qt_now();
	qt_input_control(QT_KEYBOARD, UDI_X_INPUT_CTRL_SET_LEDS, 6);
	qt_hold_interrupts(false);
	qt_check(qt_run_isrs(), "the interrupt for a key comes just before a request");
	ok = next_is(QT_KEYBOARD, 7, 0x0e, 1);
	/* The timer that saves a stuck transfer needs 200 ms and more. */
	qt_check(ok && QT_WAIT(qt_input_controlled(QT_KEYBOARD, &status), 1000) && status == UDI_OK &&
		 qt_now() - start < 90000000, "both are done after %u us", (unsigned)((qt_now() - start) / 1000));
	key("k", false);
	qt_check(next_is(QT_KEYBOARD, 7, 0x0e, 0) && works(), "all works");
}

/* The controller's lines stay where they are, whatever the driver does. */
static void stuck(unsigned lines, const char *what)
{
	struct mk_rtc_result r;
	unsigned long status;
	uint64_t start = qt_now();
	bool answered;

	qt_inject(name(), 0, VIA_B, lines, ~0u);
	status = control(QT_KEYBOARD, UDI_X_INPUT_CTRL_SET_LEDS, 4);
	answered = !mk_rtc_start(MK_RTC_GET, NULL) && QT_WAIT(mk_rtc_done(&r), 8000);
	qt_check(status != UDI_OK && answered && (quadra() || !r.ok),
		 "%s: the LEDs end with status %lu, the clock with %u, after %u ms", what, status, r.status,
		 (unsigned)((qt_now() - start) / 1000000));
	if (!qt_fault("stays-stuck"))
		qt_inject(name(), 0, VIA_B, 0, 0);
	qt_check(works(), "when they move again, all works");
}

static void trouble(void)
{
	if (!ready())
		return;
	collision();
	overtaken();
	lost_interrupt();
	/* No interrupt gets through for a while, as if the chip were dead. */
	qt_hold_interrupts(true);
	qt_check(control(QT_KEYBOARD, UDI_X_INPUT_CTRL_SET_LEDS, 4) != UDI_OK, "without interrupts a request fails");
	qt_hold_interrupts(false);
	qt_check(works(), "with them all works again");
	if (!quadra()) {
		stuck(0x00, "all lines low");
		stuck(0xff, "all lines high");
	}
	/* and unbind while it is dead */
	qt_hold_interrupts(true);
	qt_input_control(QT_KEYBOARD, UDI_X_INPUT_CTRL_SET_LEDS, 4);
	mk_rtc_start(MK_RTC_GET, NULL);
	qt_poll();
	qt_unbind("udi_adb");
	qt_hold_interrupts(false);
}

/* Each of the devices is one that the driver has to refuse. */
static void refused(void)
{
	qt_run(5000000);
	qt_check(!qt_bound("udi_adb") && !qt_input_info(QT_KEYBOARD) && !mk_rtc_ready() && !mk_gio_units(),
		 "the driver does not bind");
}

/* Both VIAs of the Quadra at once. */
static void both(void)
{
	if (!qt_check(qt_bound("udi_adb") == 2 && qt_input_info(QT_KEYBOARD) && qt_input_info(QT_MOUSE) &&
		      mk_rtc_ready() && mk_gio_units() == 2, "both are bound"))
		return;
	qt_check(works(), "the keyboard and the clock work");
	qt_check(mk_gio_size(0) + mk_gio_size(1) == 256, "one of the others is the parameter RAM");
	/* that of VIA2 has no size */
	mk_gio_start(mk_gio_size(0) != 0, 0, POWER_GIO_OP_OFF, 0, NULL, 0);
	qt_check(event("SHUTDOWN", "guest-shutdown"), "the other one switches the machine off");
	qt_hold_interrupts(false);
	qt_unbind("udi_adb");
}

#define TRACE(events)	.args = QT_LIST("-trace", events), .guest_errors = "the trace of the LEDs, which the test reads"

#define RESET_ERRORS	.guest_errors = "the driver still reaches for the chip, which has no address after the reset"

#define ABSENT	.guest_errors = "the driver looks for a chip where there is none"

const struct qt_case qt_cases[] = {
	{ .name = "cuda-g3beige", .board = &g3beige, .args = QT_LIST(START), .devices = QT_DEVICES(&cuda_old), .run = run },
	{ .name = "cuda-mac99", .board = &mac99_cuda, .args = QT_LIST(START), .devices = QT_DEVICES(&cuda_new), .run = run },
	{ .name = "pmu-mac99", .board = &mac99_pmu_adb, .args = QT_LIST(START), .devices = QT_DEVICES(&pmu), .run = run },
	{ .name = "pmu-ppc64", .board = &mac99_u3, .args = QT_LIST(START), .devices = QT_DEVICES(&pmu), .run = run },
	{ .name = "pmu-no-adb", .board = &mac99_pmu, .args = QT_LIST(START), .devices = QT_DEVICES(&pmu), .run = no_bus },
	{ .name = "q800", .board = &q800, .args = QT_LIST(START), .devices = QT_DEVICES(&via1), .run = run },
	{ .name = "q800-pram", .board = &q800, .args = QT_LIST(START, "-drive", "if=mtd,format=raw,file={dir}/pram.img"),
	  .devices = QT_DEVICES(&via1), .prepare = prepare_pram, .run = parameter_ram },
	{ .name = "q800-power", .board = &q800, .devices = QT_DEVICES(&via2), .run = power },
	{ .name = "cuda-power", .board = &g3beige, .devices = QT_DEVICES(&cuda_old), .run = power },
	{ .name = "pmu-power", .board = &mac99_pmu, .devices = QT_DEVICES(&pmu), .run = power },
	{ .name = "cuda-reset", .board = &g3beige, .devices = QT_DEVICES(&cuda_old), .run = reset, RESET_ERRORS },
	{ .name = "pmu-reset", .board = &mac99_pmu_adb, .devices = QT_DEVICES(&pmu), .run = reset, RESET_ERRORS },
	{ .name = "cuda-leds", .board = &g3beige, .devices = QT_DEVICES(&cuda_old), .run = leds,
	  TRACE("cuda_packet_receive_data") },
	{ .name = "pmu-leds", .board = &mac99_pmu_adb, .devices = QT_DEVICES(&pmu), .run = leds, TRACE("pmu_cmd_adb_request") },
	{ .name = "q800-leds", .board = &q800, .devices = QT_DEVICES(&via1), .run = leds, TRACE("via1_adb_send") },
	{ .name = "cuda-suspend", .board = &g3beige, .devices = QT_DEVICES(&cuda_old), .run = suspended },
	{ .name = "pmu-suspend", .board = &mac99_pmu_adb, .devices = QT_DEVICES(&pmu), .run = suspended },
	{ .name = "q800-suspend", .board = &q800, .devices = QT_DEVICES(&via1), .run = suspended },
	{ .name = "cuda-trouble", .board = &g3beige, .devices = QT_DEVICES(&cuda_old), .run = trouble },
	{ .name = "pmu-trouble", .board = &mac99_pmu_adb, .devices = QT_DEVICES(&pmu), .run = trouble },
	{ .name = "q800-trouble", .board = &q800, .devices = QT_DEVICES(&via1), .run = trouble },
	{ .name = "cuda-absent", .board = &g3beige, .devices = QT_DEVICES(&cuda_absent), .run = refused, ABSENT },
	{ .name = "pmu-absent", .board = &mac99_pmu_adb, .devices = QT_DEVICES(&pmu_absent), .run = refused, ABSENT },
	{ .name = "q800-absent", .board = &q800, .devices = QT_DEVICES(&via1_absent), .run = refused, ABSENT },
	{ .name = "small", .board = &g3beige, .devices = QT_DEVICES(&cuda_small), .run = refused },
	{ .name = "pmu-one-line", .board = &mac99_pmu_adb, .devices = QT_DEVICES(&pmu_one_line), .run = refused },
	{ .name = "q800-both", .board = &q800, .devices = QT_DEVICES(&via1, &via2), .run = both },
	{0}
};
