/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* QEMU's pvpanic-pci through udi_pvpanic and the shared GIO client. drive.py
 * sees the events in QMP, run.sh the register writes in QEMU's trace. */
#define UDI_GIO_VERSION	0x101
#include <udi_env.h>
#include <udi_std_sprops.h>
#include "group.h"
#include "mk_modules.h"
#include "mk_udi.h"
#include "mk_gio.h"
#include "pvpanic_gio.h"

#define MS	5000UL
#define DEVICES	3
#define BURST	MK_GIO_SLOTS
#define LAST	4			/* requests around the unbind */

/* as in run.sh, in bus order */
static const mk_u8 takes[DEVICES] = { 3, 2, 7 };

static unsigned
notify(int unit, unsigned event)
{
	mk_u8 b = (mk_u8)event;

	return mk_gio(unit, PVPANIC_OP_NOTIFY, 0, &b, 1, MS);
}

static int
notified(int unit, unsigned event)
{
	unsigned st = notify(unit, event);

	return st == UDI_OK || mk_fail("pvpanic %d: event %x: status %x", unit, event, st);
}

/* Unbind and unload the driver, then load it and offer it the devices again. */
static unsigned
reload(void)
{
	const mk_module_t *m = mk_modules;
	_OSDEP_DRIVER_T props;

	_udi_MA_destroy_driver_by_name("udi_pvpanic");
	while (udi_strcmp(m->name, "udi_pvpanic") != 0)
		m++;
	props.sprops = udi_std_sprops_parse((char *)m->sprops, (int)m->sprops_len, NULL);
	return _udi_MA_install_driver(_udi_MA_driver_load(m->name, (udi_init_t *)m->info,
							  props));
}

static int
events(const char *request)
{
	mk_u8 b[DEVICES];
	unsigned st;
	int i;

	for (i = 0; i < DEVICES; i++) {
		b[i] = 0xEE;
		st = mk_gio(i, PVPANIC_OP_EVENTS, 0, &b[i], 1, MS);
		if (st != UDI_OK || b[i] != takes[i])
			return mk_fail("pvpanic %d: status %x, takes %02x, not %02x", i, st,
				       b[i], takes[i]);
	}
	return mk_host(request, 0, 0);
}

static int
crash_loaded(void)
{
	return notified(0, PVPANIC_CRASH_LOADED) && notified(1, PVPANIC_CRASH_LOADED) &&
	       mk_host("crash loaded", 0, 0) && mk_pass("pvpanic crash loaded");
}

static int
panicked(void)
{
	return notified(0, PVPANIC_PANICKED) && notified(2, PVPANIC_PANICKED) &&
	       mk_host("panicked", 0, 0) && mk_pass("pvpanic panicked");
}

static int
refusals(void)
{
	static const struct { mk_u8 unit, event; mk_u16 op, len; unsigned want; } bad[] = {
		/* events that this device does not take */
		{ 0, PVPANIC_SHUTDOWN, PVPANIC_OP_NOTIFY, 1, UDI_STAT_NOT_SUPPORTED },
		{ 1, PVPANIC_PANICKED, PVPANIC_OP_NOTIFY, 1, UDI_STAT_NOT_SUPPORTED },
		{ 1, PVPANIC_SHUTDOWN, PVPANIC_OP_NOTIFY, 1, UDI_STAT_NOT_SUPPORTED },
		/* none, two, and unknown ones */
		{ 2, 0x00, PVPANIC_OP_NOTIFY, 1, UDI_STAT_NOT_UNDERSTOOD },
		{ 2, 0x03, PVPANIC_OP_NOTIFY, 1, UDI_STAT_NOT_UNDERSTOOD },
		{ 2, 0x08, PVPANIC_OP_NOTIFY, 1, UDI_STAT_NOT_UNDERSTOOD },
		{ 2, 0x81, PVPANIC_OP_NOTIFY, 1, UDI_STAT_NOT_UNDERSTOOD },
		/* lengths and operations */
		{ 0, PVPANIC_PANICKED, PVPANIC_OP_NOTIFY, 0, UDI_STAT_NOT_UNDERSTOOD },
		{ 0, PVPANIC_PANICKED, PVPANIC_OP_NOTIFY, 2, UDI_STAT_NOT_UNDERSTOOD },
		{ 0, 0, PVPANIC_OP_EVENTS, 0, UDI_STAT_NOT_UNDERSTOOD },
		{ 0, 0, PVPANIC_OP_EVENTS, 4, UDI_STAT_NOT_UNDERSTOOD },
		{ 0, PVPANIC_PANICKED, UDI_GIO_OP_WRITE, 1, UDI_STAT_NOT_SUPPORTED },
		{ 0, 0, UDI_GIO_OP_READ, 1, UDI_STAT_NOT_SUPPORTED }
	};
	mk_u8 b[4];
	unsigned k, st;

	for (k = 0; k < sizeof bad / sizeof bad[0]; k++) {
		memset(b, bad[k].event, sizeof b);
		st = mk_gio(bad[k].unit, bad[k].op, 0, b, bad[k].len, MS);
		if (st != bad[k].want)
			return mk_fail("pvpanic refusal %u: status %x, not %x", k, st, bad[k].want);
	}
	return mk_host("refused", 0, 0) && mk_pass("pvpanic refuses %u bad requests", k);
}

/* The host stops the machine inside the register write. */
static int
paused(void)
{
	return mk_host("pause", 0, 0) && notified(0, PVPANIC_PANICKED) &&
	       mk_host("resumed", 0, 0) && mk_pass("pvpanic answers after a pause");
}

static int
shutdown(void)
{
	char reply[8];

	if (!mk_host("shutdown", reply, sizeof reply))
		return 0;
	if (memcmp(reply, "send", 5) != 0) {
		mk_printf("SKIP: pvpanic shutdown: this QEMU would end\n");
		return 1;
	}
	return notified(2, PVPANIC_SHUTDOWN) && mk_pass("pvpanic shutdown");
}

/* Start requests k to end - 1. They alternate between both events, or not. */
static int
start(int k, int end, int both)
{
	static mk_u8 b[BURST];

	for (; k < end; k++) {
		b[k] = both && (k & 1) ? PVPANIC_PANICKED : PVPANIC_CRASH_LOADED;
		if (mk_gio_start(0, k, PVPANIC_OP_NOTIFY, 0, &b[k], 1) != 0)
			return mk_fail("pvpanic: request %d not sent", k);
	}
	return 1;
}

static int
burst(void)
{
	mk_u64 end = mk_ticks + MS;
	unsigned st;
	int k;

	if (!start(0, BURST, 1))
		return 0;
	for (k = 0; k < BURST; k++) {
		while (!mk_gio_done(0, k, &st, 0)) {
			if (mk_ticks > end)
				return mk_fail("pvpanic burst: no answer to request %d", k);
			mk_udi_run(1);
		}
		if (st != UDI_OK)
			return mk_fail("pvpanic burst: request %d: status %x", k, st);
	}
	return mk_host("burst", 0, 0) && mk_pass("pvpanic burst of %d requests", BURST);
}

static int
rebind(void)
{
	udi_size_t heap[2];
	unsigned st;
	int k;

	for (k = 0; k < 2; k++) {
		st = reload();
		if (st != UDI_OK || mk_bound("udi_pvpanic") != DEVICES ||
		    mk_gio_units() != DEVICES)
			return mk_fail("pvpanic bound again: status %x, %d units", st,
				       mk_gio_units());
		heap[k] = mk_udi_heap_used();
	}
	if (heap[0] != heap[1])
		return mk_fail("pvpanic bound again: heap %lu -> %lu",
			       (unsigned long)heap[0], (unsigned long)heap[1]);
	return events("rebound 3 2 7") &&
	       mk_pass("pvpanic bound again, twice, with the same heap in use");
}

static int
unbind(void)
{
	char told[] = "unbound 0";
	unsigned st = MK_GIO_TIMEOUT;		/* if there is no answer */
	int k, ok = 0;

	/* Half of the requests reach the driver before the unbind does. */
	if (!start(0, LAST / 2, 0))
		return 0;
	(void)mk_udi_poll();
	if (!start(LAST / 2, LAST, 0))
		return 0;
	if (!mk_unbind("udi_pvpanic", MS))
		return mk_fail("pvpanic unbind did not finish");
	for (k = 0; k < LAST; k++) {
		if (!mk_gio_done(0, k, &st, 0) ||
		    st != (k < LAST / 2 ? UDI_OK : UDI_STAT_TERMINATED))
			return mk_fail("pvpanic unbind: request %d: status %x", k, st);
		ok += st == UDI_OK;
	}
	/* An answer of UDI_OK must mean that the host knows. */
	told[8] = (char)('0' + ok);
	if (!mk_host(told, 0, 0))
		return 0;
	if (mk_bound("udi_pvpanic") != DEVICES - 1 || mk_bound("giomap") != DEVICES - 1)
		return mk_fail("pvpanic unbind: %d still bound", mk_bound("udi_pvpanic"));

	if (!notified(1, PVPANIC_CRASH_LOADED) || !notified(2, PVPANIC_CRASH_LOADED) ||
	    !mk_host("others", 0, 0))
		return 0;
	for (k = 1; k < DEVICES; k++)
		if (!mk_unbind("udi_pvpanic", MS))
			return mk_fail("pvpanic unbind %d did not finish", k);
	if (mk_bound("udi_pvpanic") || mk_bound("giomap") || mk_gio_units())
		return mk_fail("pvpanic: %d still bound", mk_bound("udi_pvpanic"));
	return mk_pass("pvpanic unbound, %d requests done, %d terminated", ok, LAST - ok);
}

/* A device without usable events. A bind that fails must free everything. */
static void
refused(void)
{
	udi_size_t heap[3];
	unsigned st = UDI_STAT_CANNOT_BIND;
	int k;

	for (k = 0; k < 3; k++) {
		if (k > 0)
			st = reload();
		if (!mk_pci_by_id(0x1b36, 0x0011, 0) || st != UDI_STAT_CANNOT_BIND ||
		    mk_bound("udi_pvpanic") || mk_gio_units()) {
			mk_fail("pvpanic: status %x for a device without usable events", st);
			return;
		}
		heap[k] = mk_udi_heap_used();
	}
	if (heap[1] != heap[2])
		mk_fail("pvpanic refusal: heap %lu -> %lu", (unsigned long)heap[1],
			(unsigned long)heap[2]);
	else
		mk_pass("pvpanic refuses a device without usable events, three times");
}

static void
test(void)
{
	mk_udi_report();
	if (*mk_variant()) {
		refused();
		return;
	}
	if (mk_gio_units() != DEVICES) {
		mk_fail("pvpanic: %d units", mk_gio_units());
		return;
	}
	(void)(events("events 3 2 7") &&
	       mk_pass("pvpanic reports the events of %d devices", DEVICES) && crash_loaded() && panicked() && refusals() && paused() &&
	       shutdown() && burst() && rebind() && unbind());
}

MK_GROUP = { .name = "pvpanic", .test = test };
