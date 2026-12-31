/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* The UDI driver as a network interface: the same operations and the same words
 * as ../openbsd/nic.c, through the qtest host's network client. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "qtest.h"
#include "mk_nic.h"
#include "qt_nic.h"
#include "device.h"
#include "bus.h"

static bool attached, up;
static unsigned n_in, n_out;		/* frames since the last look at the counters */

static void run(uint64_t ns)
{
	uint8_t frame[65536];
	uint64_t end = pc_clock + ns;
	int n;

	do {
		while (qt_poll() || pc_bus_poll())
			;
		while ((n = mk_nic_rx(0, frame, sizeof frame)) > 0) {
			pc_log_bytes("UP rx", frame, (size_t)n, "");
			n_in++;
		}
		if (pc_clock < end)
			qt_idle(end);
	} while (pc_clock < end || qt_poll() || pc_bus_poll());
}

/* The client answers a request to come up only when there is a link. */
static void answer(unsigned status)
{
	if (status && status != QT_NIC_LATE)
		pc_log("UP the request failed (%#x)", status);
}

static void attach(void)
{
	unsigned char mac[6];

	pc_bus_plug();
	/* It ends in a bound client, or in a driver that refuses the device. */
	QT_WAIT(!mk_nic_mac(0, mac) || pc_bus_refused(), 100000);
	attached = !mk_nic_mac(0, mac);
	if (!attached)
		pc_log("UP attach failed");
	up = attached;
}

static void detach(void)
{
	if (attached)
		qt_unbind(pc_driver);
	attached = false;
}

static int operation(int n, char **word)
{
	static uint8_t frame[65536];
	int i, r;

	if (!strcmp(word[0], "attach") && n == 1) {
		attach();
	} else if (!strcmp(word[0], "detach") && n == 1) {
		detach();
	} else if (!strcmp(word[0], "unplug") && n == 1) {
		pc_bus_unplug();
		run(1000);
		detach();
	} else if (!attached) {
		pc_log("UP no interface");
	} else if (!strcmp(word[0], "up") && n == 1) {
		answer(qt_nic_enable(0));
		up = true;
	} else if (!strcmp(word[0], "down") && n == 1) {
		answer(qt_nic_disable(0));
		up = false;
	} else if (!strcmp(word[0], "tx") && n >= 2) {
		for (i = 1; i < n; i++) {
			r = mk_nic_tx(0, frame, pc_hex(word[i], frame, sizeof frame));
			if (r)
				pc_log("UP tx refused (%d)", r);
			else
				n_out++;
		}
	} else if (!strcmp(word[0], "promisc") && n == 2) {
		answer(qt_nic_ctrl(0, atoi(word[1]) ? UDI_NIC_PROMISC_ON : UDI_NIC_PROMISC_OFF, NULL, 0, 0));
	} else if (!strcmp(word[0], "allmulti") && n == 2) {
		answer(qt_nic_ctrl(0, atoi(word[1]) ? UDI_NIC_ALLMULTI_ON : UDI_NIC_ALLMULTI_OFF, NULL, 0, 0));
	} else if (!strcmp(word[0], "multicast")) {
		for (i = 1; i < n; i++)
			pc_hex(word[i], frame + 6 * (i - 1), 6);
		answer(qt_nic_ctrl(0, UDI_NIC_ADD_MULTI, frame, 6 * (unsigned)(n - 1), 0));
	} else {
		return 0;
	}
	return 1;
}

static void state(void)
{
	static int link = -1, known;
	static unsigned char mac[6];
	udi_nic_info_cb_t i;
	int now;

	if (!attached || qt_nic_info(0, &i, true))
		return;
	if (!known++ && !mk_nic_mac(0, mac))
		pc_log("UP mac %02x%02x%02x%02x%02x%02x", mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
	now = i.link_is_active ? (int)i.link_mbps * 2 + !!i.is_full_duplex : 0;
	if (!up)
		now = -1;		/* nobody asks */
	else if (now != link)
		pc_log("UP link %d %s", now / 2, !now ? "down" : now & 1 ? "full" : "half");
	link = now;
	/* The original leaves this to its kernel. Frames may wait for a link, or be lost with errors. */
	if (i.rx_packets != n_in || i.tx_packets > n_out)
		pc_log("UP packets %u in %u out, counted %u and %u", n_in, n_out, (unsigned)i.rx_packets,
		       (unsigned)i.tx_packets);
	n_in = 0;
	n_out -= i.tx_packets;
	if (i.rx_errors || i.tx_errors)
		pc_log("UP errors %u in %u out", (unsigned)i.rx_errors, (unsigned)i.tx_errors);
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
