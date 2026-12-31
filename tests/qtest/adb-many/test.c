/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * udi_adb with several keyboards and mice, which all begin at the same address.
 * The driver gives them others. QEMU's keys go to the first keyboard, and to
 * the mouse that "mouse_set" selects. The trace of the bus shows the others.
 */
#include <stdio.h>
#include <string.h>
#include <udi.h>
#include "../udi_syscon_power/syscon_power_gio.h"
#include "osdep/host.h"
#include "mk_gio.h"
#include "mk_input.h"
#include "mk_rtc.h"
#include "../adb/boards.h"

static struct { unsigned keyboards, mice, ids[8], n; } there;

static bool next(struct mk_input *e, unsigned ms)
{
	int got = 0;

	if (QT_WAIT((got = mk_input_read(e)) != 0, ms) && got < 0)
		qt_fatal("events were lost");
	return got > 0;
}

static void attached(void)
{
	struct mk_input e;

	memset(&there, 0, sizeof there);
	while (next(&e, 50))
		if (e.type == MK_ATTACH && there.n < 8) {
			there.keyboards += e.keyboard;
			there.mice += !e.keyboard;
			there.ids[there.n++] = e.id;
		}
}

/* A key or a motion of one device, and of no other. Returns its number. */
static unsigned from(const char *events, unsigned page, unsigned usage, int value)
{
	struct mk_input e;
	unsigned id;

	qt_qmp("{\"execute\": \"input-send-event\", \"arguments\": {\"events\": [%s]}}", events);
	if (!next(&e, 500))
		return 0;
	id = e.id;
	if (e.type != MK_REPORT || e.page != page || e.usage != usage || e.value != value)
		return 0;
	return next(&e, 100) ? 0 : id;
}

#define KEY(down) "{\"type\": \"key\", \"data\": {\"down\": " down ", \"key\": {\"type\": \"qcode\", \"data\": \"g\"}}}"
#define MOTION "{\"type\": \"rel\", \"data\": {\"axis\": \"x\", \"value\": 9}}"

/* The addresses at which a device was told its LEDs, as a set of bits. Each
 * controller has its own trace. */
static unsigned led_addresses(void)
{
	static const char *const forms[] = {
		"cuda_packet_receive_data [1] 0x%x", "pmu_cmd_adb_request ADB request: len=%*d, cmd=0x%x",
		"via1_adb_send state NEW data=0x%x",
	};
	char line[300], start[40];
	unsigned set = 0, cmd, i;
	const char *p;
	FILE *f;

	qt_qemu_finish();
	f = fopen(qt_path("guest-errors.log"), "r");
	if (!f)
		qt_fatal("no trace");
	while (fgets(line, sizeof line, f))
		for (i = 0; i < 3; i++) {
			snprintf(start, sizeof start, "%.*s", (int)strcspn(forms[i], " "), forms[i]);
			p = strstr(line, start);
			/* Listen, register 2 */
			if (p && sscanf(p, forms[i], &cmd) == 1 && (cmd & 0xf) == 0xa)
				set |= 1u << (cmd >> 4);
		}
	fclose(f);
	return set;
}

/* QEMU numbers the mice and keyboards together, and not from 0. */
static unsigned mice_in_turn(void)
{
	char command[120];
	const char *reply;
	unsigned seen[4] = { 0 }, n = 0, i, j, id;

	for (i = 0; i < 20 && n < 4; i++) {
		snprintf(command, sizeof command, "{\"execute\": \"human-monitor-command\", "
			 "\"arguments\": {\"command-line\": \"mouse_set %u\"}}", qt_fault("same-mouse") ? 2 : i);
		reply = qt_qmp("%s", command);
		if (strstr(reply, "not found"))
			continue;
		id = from(MOTION, 1, 0x30, 9);
		for (j = 0; j < n && seen[j] != id; j++)
			;
		if (id && j == n)
			seen[n++] = id;
	}
	return n;
}

static void many(void)
{
	unsigned want = qt_fault("one-more") ? 4 : 3, keyboard, i;
	struct mk_rtc_result r;

	if (!qt_check(qt_bound("udi_adb") == 1 && mk_rtc_ready() && mk_gio_units() == 1, "the driver is bound"))
		return;
	attached();
	qt_check(there.keyboards == want && there.mice == 3, "%u keyboards and %u mice", there.keyboards, there.mice);
	i = led_addresses();
	qt_check(i && !(i & ~0xff04u) && __builtin_popcount(i) == 3, "three keyboards were told their LEDs, at addresses 0x%x", i);
	i = mice_in_turn();
	qt_check(i == 3, "%u mice report their own motion", i);
	keyboard = from(KEY("true"), 7, 0x0a, 1);
	qt_check(keyboard && from(KEY("false"), 7, 0x0a, 0) == keyboard, "a key is that of one keyboard");
	qt_check(!mk_rtc_start(MK_RTC_GET, NULL) && QT_WAIT(mk_rtc_done(&r), 5000) && r.ok, "the clock works");
	qt_unbind("udi_adb");
	qt_rescan();
	QT_WAIT(qt_bound("udi_adb") == 1, 5000);
	attached();
	qt_check(there.keyboards == 3 && there.mice == 3 && mice_in_turn() == 3, "bound again, all are there");
}

#define MANY(events)	.args = QT_LIST("-device", "adb-keyboard", "-device", "adb-mouse", "-device", "adb-keyboard", \
					"-device", "adb-mouse", "-trace", events), \
			.guest_errors = "the trace of the bus, which the test reads"

const struct qt_case qt_cases[] = {
	{ .name = "cuda", .board = &g3beige, .devices = QT_DEVICES(&cuda_old), .run = many, MANY("cuda_packet_receive_data") },
	{ .name = "pmu", .board = &mac99_pmu_adb, .devices = QT_DEVICES(&pmu), .run = many, MANY("pmu_cmd_adb_request") },
	{ .name = "q800", .board = &q800, .devices = QT_DEVICES(&via1), .run = many, MANY("via1_adb_send") },
	{0}
};
