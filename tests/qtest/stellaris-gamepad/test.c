/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * udi_gpio_keys on the five buttons of lm3s6965evb, QEMU's stellaris-gamepad, behind
 * udi_pl061. The test presses keys of QEMU's keyboard. Here the four arrows are the
 * direction pad of a game controller, and the select button is Enter of a keyboard.
 */
#include <udi.h>
#define UDI_X_INPUT_VERSION 0x091
#include <udi_x_input.h>
#include "boards/stellaris.h"
#include "qt_input.h"

#define PORT(name_, base_, irq_, ...) { .name = name_, .compatible = { "ti,stellaris-gpio" }, \
	.regs = { { .base = base_, .size = 0x1000, .widths = 4 } }, .irqs = { irq_ }, .attrs = { __VA_ARGS__ } }
#define PAD	QT_STRING("^gpio_key0", "0,1,90,low"), QT_STRING("^gpio_key1", "1,1,91,low"), \
		QT_STRING("^gpio_key2", "2,1,93,low,up"), QT_STRING("^gpio_key3", "3,1,92,low")
static const struct qt_device port_e = PORT("e", LM3S_GPIO_E, QT_LINE(4), PAD),
	port_f = PORT("f", LM3S_GPIO_F, QT_LINE(30), QT_STRING("^gpio_key0", "1,7,28,low,up")),
	quiet_e = { .name = "e", .compatible = { "ti,stellaris-gpio" },
		.regs = { { .base = LM3S_GPIO_E, .size = 0x1000, .widths = 4 } }, .attrs = { PAD } },
	/* no keys, an unknown word, no such pin, no usage, two keys on a pin, not a number */
	none = PORT("a", LM3S_GPIO_A, QT_LINE(0), {0}),
	word = PORT("b", 0x40005000, QT_LINE(1), QT_STRING("^gpio_key0", "0,1,90,lower")),
	pin = PORT("c", LM3S_GPIO_C, QT_LINE(2), QT_STRING("^gpio_key0", "8,1,90,low")),
	usage = PORT("d", LM3S_GPIO_D, QT_LINE(3), QT_STRING("^gpio_key0", "0,1")),
	twice = PORT("f", LM3S_GPIO_F, QT_LINE(30), QT_STRING("^gpio_key0", "1,7,28"), QT_STRING("^gpio_key1", "1,7,29")),
	number = PORT("g", 0x40026000, QT_LINE(31), QT_STRING("^gpio_key0", "0,1,12345"));

static const struct { const char *key; enum qt_input_device device; unsigned page, usage; } button[] = {
	{ "up", QT_MOUSE, 1, 0x90 }, { "down", QT_MOUSE, 1, 0x91 }, { "left", QT_MOUSE, 1, 0x93 },
	{ "right", QT_MOUSE, 1, 0x92 }, { "ctrl", QT_KEYBOARD, 7, 0x28 },
};

static void key(unsigned i, bool down)
{
	qt_qmp("{\"execute\": \"input-send-event\", \"arguments\": {\"events\": [{\"type\": \"key\", \"data\": "
	       "{\"down\": %s, \"key\": {\"type\": \"qcode\", \"data\": \"%s\"}}}]}}", down ? "true" : "false", button[i].key);
	qt_run(50);
}

/* The next event of the device that has button i is this one. */
static bool is_next(unsigned i, bool down, unsigned *batch)
{
	struct qt_input e;

	if (!QT_WAIT(qt_input_read(button[i].device, &e), 100))
		return false;
	if (batch)
		*batch = e.batch;
	return e.page == button[i].page && e.usage == button[i].usage && e.value == down && !e.flags;
}

static bool quiet(void)
{
	struct qt_input e;
	bool any;

	qt_run(50000);
	any = qt_input_info(QT_KEYBOARD) && qt_input_read(QT_KEYBOARD, &e);
	return !(qt_input_read(QT_MOUSE, &e) || any);
}

/* A reset of the model leaves all pins low, as if every button was pressed. */
static bool begin(unsigned buttons)
{
	struct qt_input e;
	unsigned i, k, n = 0, released = 0, pressed = 0;

	if (!QT_WAIT(qt_input_info(QT_MOUSE) && (buttons == 4 || qt_input_info(QT_KEYBOARD)), 100))
		qt_fatal("the driver or its client is not bound");
	qt_run(50000);
	for (k = 0; k < 2; k++)
		for (i = 0; i < (buttons == 4 ? 1 : 2); i++)
			while (qt_input_read(i ? QT_KEYBOARD : QT_MOUSE, &e)) {
				if (k == 0)
					pressed += e.value == 1;
			}
	qt_check(pressed == buttons, "buttons that are down at bind are reported: %u", pressed);
	for (i = 0; i < buttons; i++) {
		key(i, true);
		key(i, false);
	}
	qt_run(50000);
	for (i = 0; i < 2; i++)
		while ((i == 0 || buttons == 5) && qt_input_read(i ? QT_KEYBOARD : QT_MOUSE, &e)) {
			n++;
			released += e.value == 0;
		}
	return qt_check(n == buttons && released == buttons, "and their release");
}

static void presses(unsigned buttons)
{
	unsigned i, k, n = 0, late = 0;
	uint64_t start;

	for (i = 0; i < 4 * buttons; i++)
		for (k = 0; k < 2; k++) {
			key(qt_fault("other-button") ? 0 : i % buttons, !k);
			start = qt_now();
			n += is_next(i % buttons, !k, NULL);
			late += qt_now() - start > 12000000;
		}
	qt_check(n == 8 * buttons && !late && quiet(), "%u of %u presses and releases, %u late", n, 8 * buttons, late);
}

static void run_buttons(void)
{
	const struct qt_input_info *pad, *board;
	unsigned long status, irqs;
	unsigned i, n, a, b;
	bool ok;

	if (qt_bound("pl061") != 2 || qt_bound("gpio_keys") != 2 || !begin(5))
		return;
	pad = qt_input_info(QT_MOUSE);
	board = qt_input_info(QT_KEYBOARD);
	qt_check(pad->kinds == UDI_X_INPUT_KIND_GAME && board->kinds == UDI_X_INPUT_KIND_KEYBOARD &&
		 pad->bus == UDI_X_INPUT_BUS_PLATFORM, "a game controller and a keyboard");
	qt_check(qt_read(LM3S_GPIO_E + 0x510, 4, QT_LITTLE) == 4 && qt_read(LM3S_GPIO_F + 0x510, 4, QT_LITTLE) == 2,
		 "pull-ups where they are described");
	presses(5);

	/* contacts that bounce */
	irqs = qt_interrupts(NULL);
	for (i = 0; i < 6; i++)
		key(1, !(i & 1));
	key(1, true);
	ok = is_next(1, true, NULL) && quiet();
	qt_check(ok && qt_interrupts(NULL) > irqs + 3, "seven edges in a row are one press");
	key(1, false);
	is_next(1, false, NULL);
	key(1, true);
	key(1, false);
	qt_check(quiet(), "a pulse of 50 us is none");

	/* several at a time */
	key(0, true);
	key(3, true);
	key(4, true);
	ok = is_next(0, true, &a) && is_next(3, true, &b) && is_next(4, true, NULL);
	qt_check(ok && a == b, "two of the pad in one frame, and one of the keyboard");
	key(0, false);
	key(2, true);
	ok = is_next(0, false, &a) && is_next(2, true, &b);
	qt_check(ok && a == b, "a release goes before a press");
	key(2, false);
	key(3, false);
	key(4, false);
	ok = is_next(2, false, NULL) && is_next(3, false, NULL) && is_next(4, false, NULL);
	qt_check(ok && quiet(), "all are released");

	for (i = n = 0; i < 5; i++) {
		qt_input_control(QT_MOUSE, i, 1);
		n += QT_WAIT(qt_input_controlled(QT_MOUSE, &status), 100) && status == UDI_STAT_NOT_SUPPORTED;
	}
	qt_check(n == 5, "it has no lights and no modes");
	qt_unbind("gpio_keys");
	qt_check(!qt_bound("gpio_keys") && !qt_input_info(QT_MOUSE) && !qt_input_info(QT_KEYBOARD), "unbound");
	key(0, true);
	qt_rescan();
	QT_WAIT(qt_input_info(QT_MOUSE) && qt_input_info(QT_KEYBOARD), 100);
	qt_check(qt_bound("gpio_keys") == 2 && is_next(0, true, NULL), "bound again, a button that is held is reported");
	key(0, false);
	qt_check(is_next(0, false, NULL), "and its release");
}

static void run_slow_client(void)
{
	unsigned i, held;

	if (!begin(4))
		return;
	qt_input_flags(QT_MOUSE);
	qt_input_hold(QT_MOUSE, 1);
	for (i = 0; i < 4; i++) {
		key(i, true);
		is_next(i, true, NULL);
	}
	held = qt_input_held(QT_MOUSE);
	key(0, false);
	qt_run(20000);
	qt_check(held == 4 && quiet(), "the client keeps all %u control blocks", held);
	qt_input_hold(QT_MOUSE, 0);
	qt_check(is_next(0, false, NULL) && quiet() && !qt_input_flags(QT_MOUSE), "the next event comes when it returns them");

	qt_input_hold(QT_MOUSE, 1);
	for (i = 1; i < 4; i++) {
		key(i, false);
		is_next(i, false, NULL);
	}
	key(0, true);
	is_next(0, true, NULL);
	key(1, true);
	qt_run(20000);
	key(1, false);
	qt_run(20000);
	qt_input_hold(QT_MOUSE, 0);
	qt_check(quiet() && qt_input_flags(QT_MOUSE) == UDI_X_INPUT_DROPPED, "a press that is over by then is told as lost");
	key(0, false);
	qt_check(is_next(0, false, NULL), "and it goes on");

	/* suspend and resume */
	qt_check(qt_input_power(QT_MOUSE, 0) == UDI_OK, "suspended");
	key(2, true);
	qt_check(quiet(), "no events then");
	qt_write(LM3S_GPIO_E + 0x410, 4, QT_LITTLE, 0);	/* the port forgets its interrupts */
	qt_check(qt_input_power(QT_MOUSE, 1) == UDI_OK && is_next(2, true, NULL) &&
		 qt_input_flags(QT_MOUSE) == UDI_X_INPUT_STATE_LOST, "after resume what is held comes, with a warning");
	key(2, false);
	qt_check(is_next(2, false, NULL), "and it works");

	/* Unbind while the client has events, the pins move and a timer runs. */
	qt_input_hold(QT_MOUSE, 1);
	key(3, true);
	is_next(3, true, NULL);
	key(0, true);
	held = qt_input_held(QT_MOUSE);
	qt_unbind("gpio_keys");
	qt_check(held == 1 && !qt_bound("gpio_keys") && !qt_input_info(QT_MOUSE), "unbound with an event out and one to come");
	key(0, false);
	key(3, false);

	/* a pin that does not become an input */
	qt_inject("e", 0, LM3S_GPIO_AFSEL, 0xff, 1000);
	qt_rescan();
	qt_check(!qt_bound("gpio_keys") && qt_bound("pl061") == 1, "a pin that belongs to another device: not bound");
	qt_inject("e", 0, LM3S_GPIO_AFSEL, 0, 0);
	qt_rescan();
	qt_check(QT_WAIT(qt_bound("gpio_keys") == 1 && qt_input_info(QT_MOUSE), 100), "without that it binds");
	key(1, true);
	qt_check(is_next(1, true, NULL), "and works");
}

static void run_poll(void)
{
	if (!begin(4))
		return;
	presses(4);
	qt_check(!qt_interrupts(NULL), "all without an interrupt");
	qt_unbind("gpio_keys");
	qt_check(!qt_bound("gpio_keys"), "unbound");
}

static void run_refused(void)
{
	qt_check(qt_bound("pl061") == 6 && !qt_bound("gpio_keys"), "six ports without keys or with a wrong description");
}

const struct qt_case qt_cases[] = {
	{ .name = "buttons", .board = &lm3s6965evb, .devices = QT_DEVICES(&port_e, &port_f), .run = run_buttons },
	{ .name = "slow-client", .board = &lm3s6965evb, .devices = QT_DEVICES(&port_e), .run = run_slow_client },
	{ .name = "poll", .board = &lm3s6965evb, .devices = QT_DEVICES(&quiet_e), .run = run_poll },
	{ .name = "refused", .board = &lm3s6965evb, .devices = QT_DEVICES(&none, &word, &pin, &usage, &twice, &number),
	  .run = run_refused },
	{0}
};
