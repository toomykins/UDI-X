/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* udi_pl050 with the PS/2 keyboard and mouse of two boards. QMP presses the
 * keys and moves the mouse. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#define UDI_X_INPUT_VERSION 0x091
#include <udi.h>
#include <udi_x_input.h>
#include "osdep/host.h"
#include "qt_input.h"

/* ---- boards ---------------------------------------------------------------- */

/* Both have the ports at the same addresses and give them 24 MHz, as their
 * device trees say. */
#define KMI(n, address, input) { \
	.name = (n), .compatible = { "arm,pl050", "arm,primecell" }, \
	.regs = { { .base = (address), .size = 0x1000, .widths = 4 } }, .irqs = { QT_LINE(input) }, \
	.attrs = { QT_U32("plat_clock_frequency", 24000000) } }

/* The inputs 3 and 4 of the secondary interrupt controller. */
static const struct qt_device versatile_kmi0 = KMI("kmi0", 0x10006000, 3);
static const struct qt_device versatile_kmi1 = KMI("kmi1", 0x10007000, 4);
static const struct qt_board versatilepb = {
	.name = "versatilepb", .qemu = "arm", .machine = "versatilepb", .args = QT_LIST("-audio", "none"),
	.intercept = { .path = "/machine/unattached/device[3]" },
};
/* The same board in the other binary that has it. */
static const struct qt_board versatilepb_64 = {
	.name = "versatilepb", .qemu = "aarch64", .machine = "versatilepb", .args = QT_LIST("-audio", "none"),
	.intercept = { .path = "/machine/unattached/device[3]" },
};

/* The shared interrupts 12 and 13 of the GIC. */
static const struct qt_device vexpress_kmi0 = KMI("kmi0", 0x10006000, 12);
static const struct qt_device vexpress_kmi1 = KMI("kmi1", 0x10007000, 13);
static const struct qt_board vexpress_a9 = {
	.name = "vexpress-a9", .qemu = "arm", .machine = "vexpress-a9", .args = QT_LIST("-audio", "none"),
	.intercept = { .path = "/machine/unattached/device[1]/gic" },
};

/* Registers, from the PL050 manual (ARM DDI 0143). */
#define KMICR		0x00
#define KMISTAT		0x04
#define KMIDATA		0x08
#define KMICLKDIV	0x0c
#define KMIPERIPHID0	0xfe0
#define ENABLED		0x14		/* the port and its receive interrupt */

static uint32_t reg(unsigned port, unsigned offset)
{
	return (uint32_t)qt_read(qt_case->devices[port]->regs[0].base + offset, 4, QT_LITTLE);
}

/* ---- the user -------------------------------------------------------------------- */

static void send(const char *events)
{
	qt_qmp("{\"execute\": \"input-send-event\", \"arguments\": {\"events\": [%s]}}", events);
}

static void key(const char *name, bool down)
{
	char event[160];

	snprintf(event, sizeof event, "{\"type\": \"key\", \"data\": {\"down\": %s, "
		 "\"key\": {\"type\": \"qcode\", \"data\": \"%s\"}}}", down ? "true" : "false", name);
	send(event);
}

static void button(const char *name, bool down)
{
	char event[160];

	snprintf(event, sizeof event, "{\"type\": \"btn\", \"data\": {\"down\": %s, \"button\": \"%s\"}}",
		 down ? "true" : "false", name);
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

	return QT_WAIT(qt_input_read(device, &e), 100) && e.page == page && e.usage == usage &&
	       e.value == value && e.flags == 0;
}

static bool nothing_more(enum qt_input_device device, unsigned ms)
{
	struct qt_input e;

	return !QT_WAIT(qt_input_read(device, &e), ms);
}

static bool press(const char *name, unsigned page, unsigned usage)
{
	bool ok;

	key(name, true);
	ok = next_is(QT_KEYBOARD, page, usage, 1);
	key(name, false);
	return next_is(QT_KEYBOARD, page, usage, 0) && ok;
}

/* ---- keyboard ----------------------------------------------------------------------- */

/* Written from the HID Usage Tables, by the names of the keys. */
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
	{ "insert", 7, 0x49 }, { "home", 7, 0x4a }, { "pgup", 7, 0x4b }, { "delete", 7, 0x4c },
	{ "end", 7, 0x4d }, { "pgdn", 7, 0x4e }, { "right", 7, 0x4f }, { "left", 7, 0x50 },
	{ "down", 7, 0x51 }, { "up", 7, 0x52 }, { "num_lock", 7, 0x53 }, { "kp_divide", 7, 0x54 },
	{ "kp_multiply", 7, 0x55 }, { "kp_subtract", 7, 0x56 }, { "kp_add", 7, 0x57 },
	{ "kp_enter", 7, 0x58 }, { "kp_1", 7, 0x59 }, { "kp_2", 7, 0x5a }, { "kp_3", 7, 0x5b },
	{ "kp_4", 7, 0x5c }, { "kp_5", 7, 0x5d }, { "kp_6", 7, 0x5e }, { "kp_7", 7, 0x5f },
	{ "kp_8", 7, 0x60 }, { "kp_9", 7, 0x61 }, { "kp_0", 7, 0x62 }, { "kp_decimal", 7, 0x63 },
	{ "less", 7, 0x64 }, { "compose", 7, 0x65 }, { "ctrl", 7, 0xe0 }, { "shift", 7, 0xe1 },
	{ "alt", 7, 0xe2 }, { "meta_l", 7, 0xe3 }, { "ctrl_r", 7, 0xe4 }, { "shift_r", 7, 0xe5 },
	{ "alt_r", 7, 0xe6 }, { "meta_r", 7, 0xe7 }, { "power", 1, 0x81 }, { "sleep", 1, 0x82 },
	{ "wake", 1, 0x83 }, { "audionext", 12, 0xb5 }, { "audioprev", 12, 0xb6 },
	{ "audiostop", 12, 0xb7 }, { "audioplay", 12, 0xcd }, { "audiomute", 12, 0xe2 },
	{ "volumeup", 12, 0xe9 }, { "volumedown", 12, 0xea }, { "mail", 12, 0x18a },
	{ "calculator", 12, 0x192 }, { "computer", 12, 0x194 }, { "ac_home", 12, 0x223 },
	{ "ac_back", 12, 0x224 }, { "ac_forward", 12, 0x225 }, { "ac_refresh", 12, 0x227 },
	{ "ac_bookmarks", 12, 0x22a },
};
#define N_KEYS (sizeof keys / sizeof *keys)

static void keyboard(void)
{
	struct qt_input e;
	unsigned i, good = 0, seen, batch;
	unsigned long interrupts = qt_interrupts("kmi0");
	uint64_t start;
	bool ok = true;

	for (i = 0; i < N_KEYS; i++) {
		if (press(qt_fault("other-key") && !strcmp(keys[i].name, "k") ? "j" : keys[i].name, keys[i].page,
			  keys[i].usage))
			good++;
		else
			qt_check(false, "key %s is usage 0x%x of page %u", keys[i].name, keys[i].usage, keys[i].page);
	}
	qt_check(good == N_KEYS, "%u of %u keys report the usage of their name, down and up", good, (unsigned)N_KEYS);
	/* At least one byte down and two up. Each has its own interrupt. */
	interrupts = qt_interrupts("kmi0") - interrupts;
	qt_check(interrupts >= 3 * N_KEYS, "%lu interrupts", interrupts);

	key("pause", true);
	qt_check(next_is(QT_KEYBOARD, 7, 0x48, 1) && next_is(QT_KEYBOARD, 7, 0x48, 0),
		 "Pause is down and up at once, as the key has no release");
	key("pause", false);
	key("ctrl", true);
	key("pause", true);
	qt_check(next_is(QT_KEYBOARD, 7, 0xe0, 1) && next_is(QT_KEYBOARD, 7, 0x48, 1) &&
		 next_is(QT_KEYBOARD, 7, 0x48, 0), "so is Ctrl and Pause");
	key("pause", false);
	key("ctrl", false);
	qt_check(next_is(QT_KEYBOARD, 7, 0xe0, 0) && nothing_more(QT_KEYBOARD, 20), "then Ctrl is released");

	/* All ten fingers, and a key that repeats. */
	for (i = 0; i < 10; i++) {
		key(keys[i].name, true);
		ok &= next_is(QT_KEYBOARD, 7, keys[i].usage, 1);
	}
	for (i = 0; i < 20; i++)
		key("j", true);
	ok &= nothing_more(QT_KEYBOARD, 20);
	for (i = 10; i-- > 0; ) {
		key(keys[i].name, false);
		ok &= next_is(QT_KEYBOARD, 7, keys[i].usage, 0);
	}
	qt_check(ok, "ten keys at once, and repeats of one are not reported");

	/* Shift and four letters, before the driver runs again. */
	start = qt_now();
	send("{\"type\": \"key\", \"data\": {\"down\": true, \"key\": {\"type\": \"qcode\", \"data\": \"shift\"}}}, "
	     "{\"type\": \"key\", \"data\": {\"down\": true, \"key\": {\"type\": \"qcode\", \"data\": \"u\"}}}, "
	     "{\"type\": \"key\", \"data\": {\"down\": true, \"key\": {\"type\": \"qcode\", \"data\": \"d\"}}}, "
	     "{\"type\": \"key\", \"data\": {\"down\": true, \"key\": {\"type\": \"qcode\", \"data\": \"i\"}}}, "
	     "{\"type\": \"key\", \"data\": {\"down\": true, \"key\": {\"type\": \"qcode\", \"data\": \"x\"}}}");
	ok = next_is(QT_KEYBOARD, 7, 0xe1, 1) && next_is(QT_KEYBOARD, 7, 0x18, 1) && next_is(QT_KEYBOARD, 7, 0x07, 1) &&
	     next_is(QT_KEYBOARD, 7, 0x0c, 1) && next_is(QT_KEYBOARD, 7, 0x1b, 1);
	qt_check(ok && qt_now() - start < 5000000, "five keys in one burst keep their order, after %u us",
		 (unsigned)((qt_now() - start) / 1000));

	/* While the client keeps the events: more changes than control blocks. */
	qt_check(qt_input_flags(QT_KEYBOARD) == 0, "nothing was lost so far");
	qt_input_hold(QT_KEYBOARD, 1);
	key("u", false);
	key("d", false);
	key("i", false);
	key("x", false);
	qt_run(5000);
	for (seen = 0; qt_input_read(QT_KEYBOARD, &e); seen++)
		;
	qt_check(seen == 4 && qt_input_held(QT_KEYBOARD) == 4, "a client that keeps the events gets %u", seen);
	key("shift", false);
	key("q", true);
	key("w", true);
	key("w", false);
	key("e", true);
	qt_check(nothing_more(QT_KEYBOARD, 20), "and then no more");
	qt_input_hold(QT_KEYBOARD, 0);
	ok = QT_WAIT(qt_input_read(QT_KEYBOARD, &e), 100) && e.page == 7 && e.usage == 0xe1 && !e.value;
	batch = e.batch;
	ok &= next_is(QT_KEYBOARD, 7, 0x08, 1) && next_is(QT_KEYBOARD, 7, 0x14, 1) && nothing_more(QT_KEYBOARD, 20);
	qt_check(ok && qt_input_flags(QT_KEYBOARD) == UDI_X_INPUT_DROPPED,
		 "then batch %u has what changed in between, and says that some is gone", batch);
	key("q", false);
	key("e", false);
	qt_check(next_is(QT_KEYBOARD, 7, 0x14, 0) && next_is(QT_KEYBOARD, 7, 0x08, 0) && !qt_input_flags(QT_KEYBOARD),
		 "no key is stuck");
}

#define PRESS(k) "{\"type\": \"key\", \"data\": {\"down\": true, \"key\": {\"type\": \"qcode\", \"data\": \"" k "\"}}}"

/* Six keys go down, and the interrupts of their bytes run before the driver
 * does. It has four event control blocks. */
static void overrun(void)
{
	unsigned i;

	send(PRESS("1") ", " PRESS("2") ", " PRESS("3") ", " PRESS("4") ", " PRESS("5") ", " PRESS("6"));
	qt_qemu_finish();
	for (i = 0; i < 4; i++)
		qt_run_isrs();
}

static void shortage(void)
{
	unsigned long interrupts = qt_interrupts("kmi0");
	unsigned i, good = 0;

	overrun();
	qt_check(qt_interrupts("kmi0") - interrupts == 4 && reg(0, KMICR) == 0x04 && reg(0, KMISTAT) & 0x10 &&
		 !qt_run_isrs(), "with the last event control block the interrupt goes off, and the byte stays");
	for (i = 0; i < 6; i++)
		good += next_is(QT_KEYBOARD, 7, 0x1e + i, 1);
	qt_check(good == 6 && reg(0, KMICR) == ENABLED, "then it is on again, and %u of 6 keys arrive in order", good);
	for (i = good = 0; i < 6; i++) {
		key((const char[]){ (char)('1' + i), 0 }, false);
		good += next_is(QT_KEYBOARD, 7, 0x1e + i, 0);
	}
	qt_check(good == 6 && nothing_more(QT_KEYBOARD, 20) && !qt_input_flags(QT_KEYBOARD), "nothing is lost");
}

/* ---- mouse ----------------------------------------------------------------------------- */

struct motion { int x, y, wheel; unsigned packets; bool ok; };

/* The sum of all motion that arrives. */
static struct motion motion(void)
{
	struct motion m = { .ok = true };
	struct qt_input e;
	unsigned last = ~0u;

	while (QT_WAIT(qt_input_read(QT_MOUSE, &e), 20)) {
		m.ok &= e.page == 1 && e.flags == UDI_X_INPUT_REL && e.value;
		m.packets += e.batch != last;
		last = e.batch;
		if (e.usage == 0x30)
			m.x += e.value;
		else if (e.usage == 0x31)
			m.y += e.value;
		else if (e.usage == 0x38)
			m.wheel += e.value;
		else
			m.ok = false;
	}
	return m;
}

static void mouse(void)
{
	/* The model sends at most 127 in a packet. */
	static const struct { int x, y; unsigned packets; } moves[] = {
		{ 1, 0, 1 }, { 0, 1, 1 }, { -1, 0, 1 }, { 0, -1, 1 }, { 5, -3, 1 }, { -6, 10, 1 }, { 127, 127, 1 },
		{ -127, -127, 1 }, { 300, -200, 3 }, { -128, 128, 2 },
	};
	static const struct { const char *name; unsigned usage; } buttons[] = {
		{ "left", 1 }, { "right", 2 }, { "middle", 3 },
	};
	struct motion m;
	unsigned i, good = 0;
	unsigned long interrupts = qt_interrupts("kmi1"), packets = 0;

	for (i = 0; i < sizeof moves / sizeof *moves; i++) {
		move(moves[i].x + (qt_fault("other-motion") && i == 4), moves[i].y);
		m = motion();
		packets += moves[i].packets;
		if (m.ok && m.x == moves[i].x && m.y == moves[i].y && !m.wheel && m.packets == moves[i].packets)
			good++;
		else
			qt_check(false, "motion by %d, %d arrives as %d, %d in %u", moves[i].x, moves[i].y, m.x, m.y,
				 m.packets);
	}
	interrupts = qt_interrupts("kmi1") - interrupts;
	qt_check(good == i && interrupts == 4 * packets, "%u motions arrive as they were made, in %lu interrupts", good,
		 interrupts);

	for (i = good = 0; i < 3; i++) {
		button(buttons[i].name, true);
		good += next_is(QT_MOUSE, 9, buttons[i].usage, 1);
	}
	for (i = 0; i < 3; i++) {
		button(buttons[i].name, false);
		good += next_is(QT_MOUSE, 9, buttons[i].usage, 0);
	}
	qt_check(good == 6 && nothing_more(QT_MOUSE, 20), "three buttons, down together");

	/* In HID, up is positive. */
	for (i = 0; i < 3; i++) {
		button("wheel-up", true);
		button("wheel-up", false);
		qt_run(1000);		/* the model holds four packets */
	}
	m = motion();
	qt_check(m.ok && m.wheel == 3 && !m.x && !m.y, "three steps up: %d", m.wheel);
	button("wheel-down", true);
	button("wheel-down", false);
	m = motion();
	qt_check(m.ok && m.wheel == -1, "one step down: %d", m.wheel);

	qt_check(qt_input_flags(QT_MOUSE) == 0, "nothing was lost so far");
	qt_input_hold(QT_MOUSE, 1);
	for (i = 0; i < 50; i++) {
		move(3, -2);
		qt_run(2000);
	}
	i = qt_input_held(QT_MOUSE);
	qt_input_hold(QT_MOUSE, 0);
	m = motion();
	qt_check(i == 4 && m.ok && m.x == 150 && m.y == -100 && m.packets == 5 &&
		 qt_input_flags(QT_MOUSE) == UDI_X_INPUT_DROPPED,
		 "50 motions for a client that keeps the events add up to %d, %d", m.x, m.y);
}

/* ---- everything together --------------------------------------------------------------------- */

static bool ready(void)
{
	return qt_check(qt_bound("pl050") == 2 && qt_input_info(QT_KEYBOARD) && qt_input_info(QT_MOUSE),
			"a keyboard and a mouse are bound");
}

/* Unbind with a client that keeps events, with a key down, and with LED
 * requests that the keyboard does not answer. */
static void unbind(void)
{
	unsigned i, terminated = 0, ended = 0;
	unsigned long status, interrupts;

	key("a", true);
	qt_check(next_is(QT_KEYBOARD, 7, 4, 1), "a key is down");
	qt_input_hold(QT_KEYBOARD, 1);
	key("b", true);
	qt_input_hold(QT_MOUSE, 1);
	move(1, 1);
	qt_run(2000);
	qt_inject("kmi0", 0, KMIDATA, 0, ~0u);
	for (i = 0; i < 5; i++)
		qt_input_control(QT_KEYBOARD, UDI_X_INPUT_CTRL_SET_LEDS, i);
	qt_run(20000);
	qt_check(!qt_input_controlled(QT_KEYBOARD, &status) && qt_input_held(QT_KEYBOARD) == 1 &&
		 qt_input_held(QT_MOUSE) == 1, "five LED requests and two events are under way");
	qt_unbind("pl050");
	while (qt_input_controlled(QT_KEYBOARD, &status)) {
		ended++;
		terminated += status == UDI_STAT_TERMINATED;
	}
	qt_check(ended == 5 && terminated == 5, "unbinding returns %u of 5 requests as terminated", terminated);
	qt_inject("kmi0", 0, KMIDATA, 0, 0);
	qt_check(!reg(0, KMICR) && !reg(1, KMICR), "both ports are off");
	interrupts = qt_interrupts(NULL);
	key("a", false);
	key("b", false);
	key("c", true);
	move(9, 9);
	qt_run(20000);
	qt_check(qt_interrupts(NULL) == interrupts, "and stay quiet");
	key("c", false);

	qt_rescan();
	if (!ready())
		return;
	while (qt_input_read(QT_KEYBOARD, &(struct qt_input){ 0 }) || qt_input_read(QT_MOUSE, &(struct qt_input){ 0 }))
		;
	qt_check(press("d", 7, 7) && nothing_more(QT_KEYBOARD, 20), "bound again, the keyboard works");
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
	qt_check(k->kinds == UDI_X_INPUT_KIND_KEYBOARD && k->leds == 7 && !k->buttons &&
		 k->bus == UDI_X_INPUT_BUS_PLATFORM, "the first is a keyboard with three LEDs");
	qt_check(m->kinds == (UDI_X_INPUT_KIND_POINTER | UDI_X_INPUT_KIND_WHEEL) && m->buttons == 3 && !m->leds,
		 "the second is a mouse with three buttons and a wheel");
	qt_check(reg(0, KMICLKDIV) == 2 && reg(1, KMICLKDIV) == 2, "24 MHz are divided to 8 MHz");
	qt_check(reg(0, KMICR) == ENABLED && reg(1, KMICR) == ENABLED, "both receive interrupts are on");
	keyboard();
	shortage();
	mouse();
	unbind();
}

/* ---- LEDs and errors ---------------------------------------------------------------------------- */

/* The model's trace says what the keyboard got. All its other lines are
 * complaints. */
static struct { long at; unsigned complaints; } trace;

static unsigned led_changes(int *last)
{
	FILE *f;
	char line[256], *p;
	unsigned n = 0;

	qt_qemu_finish();
	f = fopen(qt_path("guest-errors.log"), "r");
	if (!f)
		qt_fatal("no trace");
	fseek(f, trace.at, SEEK_SET);
	while (fgets(line, sizeof line, f)) {
		p = strstr(line, " ledstate ");
		if (strstr(line, "ps2_set_ledstate") && p) {
			*last = atoi(p + 10);
			n++;
		} else {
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

	if (qt_input_control(device, op, argument) || !QT_WAIT(qt_input_controlled(device, &status), 2000))
		qt_fatal("a request is not answered");
	return status;
}

/* PS/2 has Scroll Lock in bit 0, Num Lock in bit 1 and Caps Lock in bit 2. */
static int ps2_leds(unsigned hid)
{
	return (hid & UDI_X_INPUT_LED_SCROLL_LOCK ? 1 : 0) | (hid & UDI_X_INPUT_LED_NUM_LOCK ? 2 : 0) |
	       (hid & UDI_X_INPUT_LED_CAPS_LOCK ? 4 : 0);
}

static void leds(void)
{
	unsigned i, good = 0;
	unsigned long status;
	uint64_t start;
	int got = -1;
	bool ok;

	if (!ready())
		return;
	led_changes(&got);
	for (i = 1; i <= 8; i++) {
		unsigned want = i % 8, ask = want == 1 && qt_fault("other-led") ? 2 : want;

		got = -1;
		good += control(QT_KEYBOARD, UDI_X_INPUT_CTRL_SET_LEDS, ask) == UDI_OK && led_changes(&got) == 1 &&
			got == ps2_leds(want);
	}
	qt_check(good == 8, "%u of 8 settings of the LEDs reach the keyboard", good);
	qt_check(control(QT_KEYBOARD, UDI_X_INPUT_CTRL_GET_STATE, 0) == UDI_STAT_NOT_SUPPORTED &&
		 control(QT_KEYBOARD, UDI_X_INPUT_CTRL_SET_WAKE, 1) == UDI_STAT_NOT_SUPPORTED &&
		 control(QT_MOUSE, UDI_X_INPUT_CTRL_SET_LEDS, 1) == UDI_STAT_NOT_SUPPORTED && !led_changes(&got),
		 "other requests, and LEDs of a mouse, are refused");

	/* One is on its way and eight wait. The keyboard types in between. */
	for (i = 0; i < 10; i++)
		qt_input_control(QT_KEYBOARD, UDI_X_INPUT_CTRL_SET_LEDS, i % 8);
	key("a", true);
	for (i = good = 0; i < 10 && QT_WAIT(qt_input_controlled(QT_KEYBOARD, &status), 1000); i++)
		good += status == (i ? UDI_OK : UDI_STAT_BUSY);
	key("a", false);
	qt_check(i == 10 && good == 10 && led_changes(&got) == 9 && got == ps2_leds(0),
		 "nine requests at once are done in order, a tenth is refused");
	qt_check(next_is(QT_KEYBOARD, 7, 4, 1) && next_is(QT_KEYBOARD, 7, 4, 0), "a key in between is reported");

	/* The keyboard asks for a byte again, or an answer is lost. */
	qt_inject("kmi0", 0, KMIDATA, 0xfe, 1);
	ok = control(QT_KEYBOARD, UDI_X_INPUT_CTRL_SET_LEDS, 2) == UDI_OK;
	qt_check(ok && !qt_injections_left() && led_changes(&got) && got == ps2_leds(2), "RESEND: the command is repeated");
	start = qt_now();
	qt_inject("kmi0", 0, KMIDATA, 0, 1);
	ok = control(QT_KEYBOARD, UDI_X_INPUT_CTRL_SET_LEDS, 1) == UDI_OK;
	qt_check(ok && qt_now() - start >= 100000000 && led_changes(&got) && got == ps2_leds(1),
		 "a lost answer: the command is repeated after %u ms", (unsigned)((qt_now() - start) / 1000000));

	start = qt_now();
	qt_inject("kmi0", 0, KMIDATA, 0, ~0u);
	status = control(QT_KEYBOARD, UDI_X_INPUT_CTRL_SET_LEDS, 5);
	qt_check(status == UDI_STAT_TIMEOUT, "a keyboard that does not answer: timeout after %u ms",
		 (unsigned)((qt_now() - start) / 1000000));
	qt_inject("kmi0", 0, KMIDATA, 0xfe, ~0u);
	status = control(QT_KEYBOARD, UDI_X_INPUT_CTRL_SET_LEDS, 5);
	qt_check(status == UDI_STAT_HW_PROBLEM, "a keyboard that refuses everything: an error");
	start = qt_now();
	qt_inject("kmi0", 0, KMISTAT, 0, ~0u);
	status = control(QT_KEYBOARD, UDI_X_INPUT_CTRL_SET_LEDS, 5);
	qt_check(status == UDI_STAT_TIMEOUT, "a transmitter that is stuck: timeout after %u ms",
		 (unsigned)((qt_now() - start) / 1000000));
	qt_inject("kmi0", 0, KMISTAT, 0, 0);
	qt_check(control(QT_KEYBOARD, UDI_X_INPUT_CTRL_SET_LEDS, 6) == UDI_OK && led_changes(&got) && got == ps2_leds(6) &&
		 press("z", 7, 0x1d), "then all works again");

	/* AA, as after plugging it in again, in place of a key. */
	key("shift", true);
	ok = next_is(QT_KEYBOARD, 7, 0xe1, 1);
	qt_input_flags(QT_KEYBOARD);
	qt_inject("kmi0", 0, KMIDATA, 0xaa, 1);
	key("s", true);
	ok &= next_is(QT_KEYBOARD, 7, 0xe1, 0);
	qt_check(ok && qt_input_flags(QT_KEYBOARD) == UDI_X_INPUT_STATE_LOST,
		 "a keyboard that restarts: the keys are released, and the client is told");
	qt_run(20000);
	got = -1;
	led_changes(&got);
	qt_check(got == ps2_leds(6), "it gets its LEDs back");
	qt_check(press("t", 7, 0x17) && nothing_more(QT_KEYBOARD, 20), "and works");

	button("left", true);
	ok = next_is(QT_MOUSE, 9, 1, 1);
	qt_inject("kmi1", 0, KMIDATA, 0xaa, 1);
	move(0, 5);			/* the second byte is 00, as in the greeting of a mouse */
	ok &= next_is(QT_MOUSE, 9, 1, 0);
	qt_check(ok && qt_input_flags(QT_MOUSE) == UDI_X_INPUT_STATE_LOST, "a mouse that restarts: the same");
	button("left", false);
	qt_run(20000);
	button("wheel-up", true);
	button("wheel-up", false);
	qt_check(motion().wheel == 1, "its wheel is on again");

	/* A first byte without its fixed bit is no first byte. */
	qt_inject("kmi1", 0, KMIDATA, 0, 1);
	move(1, 0);
	qt_check(nothing_more(QT_MOUSE, 100), "a broken packet is ignored");
	move(1, 2);
	qt_check(motion().y == 2, "the next is not");

	led_changes(&got);
	qt_check(!trace.complaints, "the model has no complaint");
}

/* ---- SUSPEND and RESUME --------------------------------------------------------------------------- */

static void set_led(unsigned value)
{
	if (qt_input_control(QT_KEYBOARD, UDI_X_INPUT_CTRL_SET_LEDS, value))
		qt_fatal("a request is not sent");
}

static void suspend(void)
{
	unsigned i, ended, terminated;
	unsigned long status, interrupts;
	int got = -1;
	bool ok;

	if (!ready())
		return;
	control(QT_KEYBOARD, UDI_X_INPUT_CTRL_SET_LEDS, 5);
	key("shift", true);
	button("right", true);
	qt_check(next_is(QT_KEYBOARD, 7, 0xe1, 1) && next_is(QT_MOUSE, 9, 2, 1), "a key and a button are down");
	led_changes(&got);

	ok = qt_fault("no-suspend") || qt_input_power(QT_KEYBOARD, 0) == UDI_OK;
	qt_check(ok && qt_input_power(QT_MOUSE, 0) == UDI_OK && !reg(0, KMICR) && !reg(1, KMICR),
		 "SUSPEND switches the ports off");
	interrupts = qt_interrupts(NULL);
	set_led(2);
	key("shift", false);
	key("a", true);
	button("right", false);
	move(5, 5);
	ok = nothing_more(QT_KEYBOARD, 500) && nothing_more(QT_MOUSE, 20);
	qt_check(ok && qt_interrupts(NULL) == interrupts && !qt_input_controlled(QT_KEYBOARD, &status) && !led_changes(&got),
		 "nothing is reported, and a request for the LEDs waits");
	key("a", false);

	qt_input_flags(QT_KEYBOARD);
	qt_input_flags(QT_MOUSE);
	qt_check(qt_input_power(QT_KEYBOARD, 1) == UDI_OK && qt_input_power(QT_MOUSE, 1) == UDI_OK &&
		 reg(0, KMICR) == ENABLED && reg(1, KMICR) == ENABLED, "RESUME switches them on");
	qt_check(next_is(QT_KEYBOARD, 7, 0xe1, 0) && qt_input_flags(QT_KEYBOARD) == UDI_X_INPUT_STATE_LOST &&
		 next_is(QT_MOUSE, 9, 2, 0) && qt_input_flags(QT_MOUSE) == UDI_X_INPUT_STATE_LOST,
		 "all is released, and the client is told");
	ok = QT_WAIT(qt_input_controlled(QT_KEYBOARD, &status), 2000) && status == UDI_OK;
	/* The first command of the set-up turns them off. */
	i = led_changes(&got);
	qt_check(ok && i == 3 && got == ps2_leds(2), "the keyboard gets its LEDs back, and then those of the request");
	qt_run(20000);
	button("wheel-up", true);
	button("wheel-up", false);
	i = (unsigned)motion().wheel;
	qt_check(press("t", 7, 0x17) && nothing_more(QT_KEYBOARD, 20) && i == 1, "both work, also the wheel");

	/* The event control blocks come back while the driver suspends. */
	overrun();
	qt_input_power(QT_KEYBOARD, 0);
	interrupts = qt_interrupts(NULL);
	while (qt_input_read(QT_KEYBOARD, &(struct qt_input){ 0 }))
		;
	ok = nothing_more(QT_KEYBOARD, 50);
	qt_check(ok && !reg(0, KMICR) && qt_interrupts(NULL) == interrupts,
		 "SUSPEND during a shortage of event control blocks: control 0x%x, %lu interrupts, %s", reg(0, KMICR),
		 qt_interrupts(NULL) - interrupts, ok ? "no key" : "a key");
	for (i = 1; i <= 6; i++)
		key((const char[]){ (char)('0' + i), 0 }, false);
	qt_input_power(QT_KEYBOARD, 1);
	qt_run(50000);
	while (qt_input_read(QT_KEYBOARD, &(struct qt_input){ 0 }))
		;
	qt_check(reg(0, KMICR) == ENABLED && press("u", 7, 0x18) && nothing_more(QT_KEYBOARD, 20), "after RESUME it works");

	/* A command that is not answered, and another behind it. */
	qt_inject("kmi0", 0, KMIDATA, 0, ~0u);
	set_led(1);
	set_led(4);
	qt_run(5000);
	ok = qt_input_power(QT_KEYBOARD, 0) == UDI_OK && !reg(0, KMICR);
	qt_inject("kmi0", 0, KMIDATA, 0, 0);
	ok &= qt_input_controlled(QT_KEYBOARD, &status) && status == UDI_STAT_TIMEOUT;
	qt_check(ok && !qt_input_controlled(QT_KEYBOARD, &status), "SUSPEND lets the command under way end and keeps the next");
	set_led(3);
	qt_run(5000);
	qt_unbind("pl050");
	for (ended = terminated = 0; qt_input_controlled(QT_KEYBOARD, &status); ended++)
		terminated += status == UDI_STAT_TERMINATED;
	qt_check(ended == 2 && terminated == 2 && !reg(0, KMICR), "unbinding while suspended returns both requests as terminated");
	qt_rescan();
	qt_check(QT_WAIT(qt_bound("pl050") == 2, 3000) && press("y", 7, 0x1c), "bound again, it works");
}

/* ---- hardware that is not there --------------------------------------------------------------------- */

static void refuse(unsigned offset, uint32_t value, const char *what)
{
	qt_unbind("pl050");
	qt_inject("kmi0", 0, offset, value, ~0u);
	if (qt_fault("keyboard-answers"))
		qt_inject("kmi0", 0, offset, 0, 0);
	qt_rescan();
	qt_run(100000);
	qt_check(qt_bound("pl050") == 1 && !qt_input_info(QT_KEYBOARD) && qt_input_info(QT_MOUSE),
		 "%s: only the mouse is bound", what);
	qt_check(!(reg(0, KMICR) & 0x10), "and the port has no interrupt");
	qt_inject("kmi0", 0, offset, 0, 0);
}

static void absent(void)
{
	if (!ready())
		return;
	refuse(KMIDATA, 0, "no device answers");
	refuse(KMIDATA, 0xfa, "the self-test fails");
	refuse(KMISTAT, 0, "nothing can be sent");
	refuse(KMIPERIPHID0, 0x11, "another PrimeCell");
	qt_unbind("pl050");
	qt_rescan();
	qt_check(QT_WAIT(qt_bound("pl050") == 2, 3000) && press("y", 7, 0x1c), "with a keyboard again, it works");
}

const struct qt_case qt_cases[] = {
	{ .name = "versatilepb", .board = &versatilepb, .devices = QT_DEVICES(&versatile_kmi0, &versatile_kmi1), .run = run },
	{ .name = "aarch64", .board = &versatilepb_64, .devices = QT_DEVICES(&versatile_kmi0, &versatile_kmi1), .run = run },
	{ .name = "vexpress-a9", .board = &vexpress_a9, .devices = QT_DEVICES(&vexpress_kmi0, &vexpress_kmi1), .run = run },
	{ .name = "leds", .board = &versatilepb, .devices = QT_DEVICES(&versatile_kmi0, &versatile_kmi1), .run = leds,
	  .args = QT_LIST("-trace", "ps2_set_ledstate"), .guest_errors = "the trace of the LEDs, which the test reads" },
	{ .name = "suspend", .board = &versatilepb, .devices = QT_DEVICES(&versatile_kmi0, &versatile_kmi1), .run = suspend,
	  .args = QT_LIST("-trace", "ps2_set_ledstate"), .guest_errors = "the trace of the LEDs, which the test reads" },
	{ .name = "absent", .board = &versatilepb, .devices = QT_DEVICES(&versatile_kmi0, &versatile_kmi1), .run = absent,
	  .max_step_us = 10000 },
	{0}
};
