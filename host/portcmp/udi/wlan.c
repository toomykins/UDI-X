/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* The UDI driver as a wireless station: the same operations and the same words
 * as ../openbsd/wlan.c, through the udi_x_wlan client in wlanctl.c. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <udi.h>
#define UDI_X_WLAN_VERSION 0x091
#include <udi_x_wlan.h>
#include "qtest.h"
#include "usb.h"
#include "bus.h"
#include "wlanctl.h"

static bool attached;
static unsigned tuned;
static unsigned lost_out, unknown_out;	/* frames that were not sent or whose fate is not known, since the last look */

static void run(uint64_t ns)
{
	uint64_t end = pc_clock + ns;

	do {
		while (qt_poll() || pc_bus_poll())
			;
		if (pc_clock < end)
			qt_idle(end);
	} while (pc_clock < end || qt_poll() || pc_bus_poll());
}

/* ---- what the client hears --------------------------------------------------- */

void wl_received(const unsigned char *frame, unsigned n, unsigned rate, int dbm, unsigned frequency)
{
	pc_log("# %u at %d dBm on %u MHz", rate, dbm, frequency);
	if (frequency != tuned)
		pc_log("UP a frame on %u MHz while tuned to %u", frequency, tuned);
	if (pc_usb_rate && rate != pc_usb_last_rate)
		pc_log("UP a frame at the wrong rate %u, it was %u", rate, pc_usb_last_rate);
	pc_log_bytes("UP rx", frame, n, "");
}

void wl_sent(unsigned long status, unsigned outcome, unsigned retries)
{
	int fate;

	pc_log("# sent: status %#lx, outcome %u, retries %u", status, outcome, retries);
	if (status || outcome == UDI_X_WLAN_TXS_DROPPED) {
		lost_out++;
		return;
	}
	if (!pc_usb_fate)
		return;
	fate = pc_usb_fate();
	if (outcome == UDI_X_WLAN_TXS_UNKNOWN)
		unknown_out++;
	else if (fate != (outcome == UDI_X_WLAN_TXS_SENT ? 's' : outcome == UDI_X_WLAN_TXS_FAILED ? 'f' :
			  outcome == UDI_X_WLAN_TXS_ACKED ? retries ? 'r' : 'a' : 0))
		pc_log("UP the wrong outcome %u with %u repeats, it was %c", outcome, retries, fate);
}

void wl_event(unsigned event, unsigned flags)
{
	if (event == UDI_X_WLAN_EV_RADIO && flags & UDI_X_WLAN_EVF_STATE_LOST)
		pc_log("UP the radio has to be started again");
	else if (event != UDI_X_WLAN_EV_GONE)
		pc_log("UP event %u flags %x", event, flags);
}

/* ---- the script's operations --------------------------------------------------- */

static void request(unsigned op, unsigned flags, unsigned value, unsigned frequency, const unsigned char *address)
{
	uint64_t end = pc_clock + 100000000000ull;

	if (wl_control(op, flags, value, frequency, address)) {
		pc_log("UP no request %u: the last one has no answer", op);
		return;
	}
	do {
		while (qt_poll() || pc_bus_poll())
			;
		if (wl_controlled() == -1)
			qt_idle(end);
	} while (wl_controlled() == -1 && pc_clock < end);
	if (wl_controlled())
		pc_log("UP the request failed");
}

static void attach(void)
{
	pc_bus_plug();
	QT_WAIT(wl_mac() || pc_bus_refused(), 100000);
	attached = wl_mac() != NULL;
	if (attached)
		pc_log_bytes("UP mac", wl_mac(), 6, "");
	else
		pc_log("UP attach failed");
}

static void detach(void)
{
	if (attached)
		qt_unbind(pc_driver);
	attached = false;
}

static void join(char **word)
{
	uint8_t bssid[6];

	pc_hex(word[1], bssid, sizeof bssid);
	request(UDI_X_WLAN_CTRL_SET_BSSID, 0, 0, 0, bssid);
	/* 1, 2, 5.5, 11, 6, 12 and 24 Mbit/s, the basic rates of an 802.11g network */
	request(UDI_X_WLAN_CTRL_SET_BSS, (atoi(word[4]) ? UDI_X_WLAN_BSS_SHORT_SLOT : 0) |
					 (atoi(word[5]) ? UDI_X_WLAN_BSS_SHORT_PREAMBLE : 0), 0x15f, 0, NULL);
}

static int operation(int n, char **word)
{
	static uint8_t frame[4096];
	unsigned size;
	int channel;

	if (!strcmp(word[0], "firmware") && n == 2) {
		wl_firmware_size = pc_hex(word[1], wl_firmware, sizeof wl_firmware);
	} else if (!strcmp(word[0], "attach") && n == 1) {
		attach();
	} else if (!strcmp(word[0], "detach") && n == 1) {
		detach();
	} else if (!strcmp(word[0], "unplug") && n == 1) {
		pc_bus_unplug();
		run(1000);
		detach();
	} else if (!attached) {
		pc_log("UP no interface");
	} else if ((!strcmp(word[0], "up") || !strcmp(word[0], "down")) && n == 1) {
		request(UDI_X_WLAN_CTRL_RADIO, 0, word[0][0] == 'u', 0, NULL);
	} else if (!strcmp(word[0], "channel") && n == 2) {
		channel = atoi(word[1]);
		tuned = channel == 14 ? 2484 : 2407 + 5 * (unsigned)channel;
		request(UDI_X_WLAN_CTRL_SET_CHANNEL, 0, 0, tuned, NULL);
	} else if (!strcmp(word[0], "join") && n == 6) {
		join(word);
	} else if (!strcmp(word[0], "key") && n == 4) {
		;			/* a client without hardware ciphers keeps the keys */
	} else if (!strcmp(word[0], "tx") && n == 3) {
		size = pc_hex(word[2], frame, sizeof frame);
		/* The original's management frames all go out at 1 Mbit/s. */
		if (wl_send(frame, size, (frame[0] & 12) == 8 ? (unsigned)atoi(word[1]) : 2, (frame[0] & 12) != 8))
			pc_log("UP tx refused");
	} else {
		return 0;
	}
	return 1;
}

static void state(void)
{
	if (lost_out)
		pc_log("UP errors 0 in %u out", lost_out);
	if (unknown_out)
		pc_log("UP the outcome of %u is not known", unknown_out);
	lost_out = unknown_out = 0;
}

static void run_script(void)
{
	static const struct pc_side side = { operation, run, state };

	pc_run(&side);
}

static const struct qt_device usb = { .name = "usb", .compatible = { "portcmp,usb" } };
static const struct qt_board board = { .name = "script", .qemu = "none", .machine = "script" };
const struct qt_case qt_cases[] = {
	{ .name = "script", .board = &board, .devices = QT_DEVICES(&usb), .run = run_script, .max_step_us = 1000000 }, {0}
};
