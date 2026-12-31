/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* The 6300ESB watchdog through udi_i6300esb and the shared watchdog client.
 * drive.py counts QEMU's WATCHDOG events. The lock register, read here behind
 * the driver's back, shows whether a timer counts. */
#define UDI_VERSION		0x101
#define UDI_X_WDT_VERSION	0x091
#include <udi.h>
#include <udi_x_wdt.h>
#include "group.h"
#include "mk_udi.h"
#include "mk_wdt.h"

#define DRIVER	"udi_i6300esb"
#define MS	5000UL
#define SLACK	1500UL		/* for a busy host */
#define MAX_MS	2061582U
#define QUEUE	8

#define CONFIG	0x60		/* in configuration space, 16 bits */
#define  UNFIT	0x24U		/* output off, fast ticks */
#define LOCK	0x68		/* the lock register, 8 bits */
#define ENABLE	2U
#define RUNNING	UDI_X_WDT_F_RUNNING

#define MAX_DEVS 3
static const mk_pci_dev_t *dev[MAX_DEVS];	/* dev[u] belongs to unit u */
static int n_dev;
static struct mk_wdt_result r;

static unsigned lock_at(const mk_pci_dev_t *d) { return mk_pci_read(d->bdf, LOCK, 1); }
static unsigned lock_of(int u) { return lock_at(dev[u]); }

static int
same_text(const char *a, const char *b)
{
	unsigned long n = strlen(a);

	return n == strlen(b) && memcmp(a, b, n) == 0;
}

/* One request and all of its answer, checked against the register too. */
static int
ask(int u, unsigned op, unsigned ms, unsigned status, unsigned flags, unsigned timeout)
{
	(void)mk_wdt(u, op, ms, &r);
	if (r.status == status && r.flags == flags && r.timeout_ms == timeout &&
	    r.left_ms == 0 && !(lock_of(u) & ENABLE) == !flags)
		return 1;
	return mk_fail("i6300esb %d: op %u(%u): status %x flags %x timeout %u lock %x, not %x %x %u",
		       u, op, ms, r.status, r.flags, r.timeout_ms, lock_of(u), status, flags,
		       timeout);
}
#define ASK(u, op, ms, status, flags, timeout) \
	ask(u, UDI_X_WDT_##op, ms, status, flags, timeout)

static int waiting;
static int expired(void) { return !(lock_of(waiting) & ENABLE); }

/* Unit u was started with ms after the request "arm". It must expire once, and
 * not early. The host measures that: the guest's clock can lose ticks. */
static int
expires(int u, const char *what, unsigned ms)
{
	char text[32];
	unsigned i = 0, d;

	waiting = u;
	if (!mk_wait(expired, ms + SLACK))
		return mk_fail("i6300esb %s: no expiry after %u ms", what, ms);
	memcpy(text, "fired ", 6);
	for (d = 1000; d > 1 && ms / d == 0; d /= 10)
		;
	for (; d; d /= 10)
		text[6 + i++] = (char)('0' + ms / d % 10);
	text[6 + i] = 0;
	return mk_host(text, 0, 0);
}

/* ---- the checks, in order --------------------------------------------------------- */

static int
bound(void)
{
	static const mk_pci_dev_t *found[MAX_DEVS];
	struct mk_wdt_info i;
	unsigned st;
	int u, k, hits, running = 0;

	if (mk_wdt_units() != n_dev)
		return mk_fail("i6300esb: %d of %d bound", mk_wdt_units(), n_dev);
	for (u = 0; u < n_dev; u++) {
		(void)mk_wdt_info(u, &i);
		if (i.max_req != QUEUE || i.min_ms != 1 || i.max_ms != MAX_MS ||
		    i.step_ms != 1 || i.timeout_ms != 0 ||
		    i.boot_status != UDI_X_WDT_BOOT_UNKNOWN ||
		    (i.caps & ~UDI_X_WDT_CAP_STOP) !=
		    (UDI_X_WDT_CAP_SET_TIMEOUT | UDI_X_WDT_CAP_RESET_NOW))
			return mk_fail("i6300esb %d: caps %x, %u to %u ms by %u, now %u, %u requests",
				       u, i.caps, i.min_ms, i.max_ms, i.step_ms, i.timeout_ms,
				       i.max_req);
		running += i.flags == RUNNING;
	}
	if (running != 1)
		return mk_fail("i6300esb: %d running at bind", running);
	/* Which function is unit u? The one that changes when it is started, or the
	 * one that setup() has started. */
	for (u = 0; u < n_dev; u++) {
		(void)mk_wdt_info(u, &i);
		if (i.flags == RUNNING) {
			found[u] = dev[n_dev - 1];
			if (!(i.caps & UDI_X_WDT_CAP_STOP))
				continue;
			if (mk_wdt(u, UDI_X_WDT_STOP, 0, &r) != UDI_OK || lock_at(found[u]) & ENABLE)
				return mk_fail("i6300esb %d: status %x, not stopped", u, r.status);
			/* START leaves the mode that setup() has chosen. */
			st = mk_pci_read(found[u]->bdf, CONFIG, 2);
			if ((st & UNFIT) != UNFIT ||
			    mk_wdt(u, UDI_X_WDT_START, 60000, &r) != UDI_OK ||
			    lock_at(found[u]) != ENABLE ||
			    (mk_pci_read(found[u]->bdf, CONFIG, 2) & UNFIT) != 0)
				return mk_fail("i6300esb %d: status %x lock %x config %x", u, r.status,
					       lock_at(found[u]), mk_pci_read(found[u]->bdf, CONFIG, 2));
			continue;
		}
		st = mk_wdt(u, UDI_X_WDT_START, 60000, &r);
		for (k = hits = 0; k < n_dev - 1; k++)
			if (lock_at(dev[k]) == ENABLE) {
				found[u] = dev[k];
				hits++;
			}
		if (st != UDI_OK || hits != 1)
			return mk_fail("i6300esb %d: status %x, started %d timers", u, st, hits);
		if (mk_wdt(u, UDI_X_WDT_STOP, 0, &r) != UDI_OK || lock_at(found[u]) != 0)
			return mk_fail("i6300esb %d: status %x, not stopped", u, r.status);
	}
	for (u = 0; u < n_dev; u++)
		dev[u] = found[u];
	return mk_pass("i6300esb: %d independent timers, one already running", n_dev);
}

static int
timeouts(void)
{
	static const unsigned ms[] = {
		1, 2, 57, 58, 1000, 3071, 3072, 3073, 65535, 65536, 1000000, MAX_MS - 1, MAX_MS
	};
	unsigned k;
	int u;

	for (u = 0; u < n_dev; u++)
		if (!ASK(u, STOP, 0, UDI_OK, 0, 60000))
			return 0;
	for (k = 0; k < sizeof ms / sizeof ms[0]; k++)
		if (!ASK(0, SET_TIMEOUT, ms[k], UDI_OK, 0, ms[k]) ||
		    !ASK(0, GET_STATUS, 7, UDI_OK, 0, ms[k]))
			return 0;
	return mk_pass("i6300esb timeouts from 1 to %u ms accepted", MAX_MS);
}

static int
refusals(void)
{
	return ASK(0, START, 60000, UDI_OK, RUNNING, 60000) &&
	       ASK(0, SET_TIMEOUT, 0, UDI_STAT_NOT_UNDERSTOOD, RUNNING, 60000) &&
	       ASK(0, SET_TIMEOUT, MAX_MS + 1, UDI_STAT_NOT_UNDERSTOOD, RUNNING, 60000) &&
	       ASK(0, START, 0xFFFFFFFF, UDI_STAT_NOT_UNDERSTOOD, RUNNING, 60000) &&
	       ask(0, UDI_X_WDT_RESET_NOW + 1, 0, UDI_STAT_NOT_SUPPORTED, RUNNING, 60000) &&
	       ASK(0, STOP, 0, UDI_OK, 0, 60000) &&
	       mk_pass("i6300esb bad timeouts and operations refused");
}

static int
expiry(void)
{

	if (!mk_host("arm", 0, 0))
		return 0;
	if (!ASK(0, START, 600, UDI_OK, RUNNING, 600) || !expires(0, "expiry", 600) ||
	    !ASK(0, GET_STATUS, 0, UDI_OK, 0, 600))
		return 0;
	mk_pass("i6300esb fires once, after 600 ms");
	if (!ASK(0, SET_TIMEOUT, 1700, UDI_OK, 0, 1700) || !mk_host("arm", 0, 0))
		return 0;
	return ASK(0, START, 0, UDI_OK, RUNNING, 1700) &&
	       expires(0, "second expiry", 1700) &&
	       mk_pass("i6300esb fires after 1700 ms, set before the start");
}

/* A ping may be late by PAT_MS - 250 ms on a busy host. */
#define PAT_MS	4000U
#define PINGS	26

static int
patting(void)
{
	int forget = same_text(mk_variant(), "unpatted"), k, ok = 1;

	if (!ASK(0, START, PAT_MS, UDI_OK, RUNNING, PAT_MS))
		return 0;
	for (k = 0; ok && k < PINGS; k++) {
		(void)mk_wdt(0, forget ? UDI_X_WDT_GET_STATUS : UDI_X_WDT_PING, 0, &r);
		ok = r.status == UDI_OK && r.flags == RUNNING && r.timeout_ms == PAT_MS;
		if (ok)
			mk_udi_run(250);
	}
	if (!ok)
		return mk_host("stopped", 0, 0) &&
		       mk_fail("i6300esb patting: expired after %d of %d pings", k - 1, PINGS);
	if (!mk_host("quiet", 0, 0) || !ASK(0, PING, 0, UDI_OK, RUNNING, PAT_MS))
		return 0;
	mk_pass("i6300esb does not fire in %u ms of pings, with %u ms", PINGS * 250U, PAT_MS);
	return mk_host("arm", 0, 0) && ASK(0, PING, 0, UDI_OK, RUNNING, PAT_MS) &&
	       expires(0, "after the last ping", PAT_MS) &&
	       mk_pass("i6300esb fires %u ms after the last ping", PAT_MS);
}

static int
new_timeout(void)
{

	if (!ASK(0, START, 700, UDI_OK, RUNNING, 700) ||
	    !ASK(0, SET_TIMEOUT, 60000, UDI_OK, RUNNING, 60000))
		return 0;
	mk_udi_run(1500);
	if (!mk_host("quiet", 0, 0) || !ASK(0, GET_STATUS, 0, UDI_OK, RUNNING, 60000) ||
	    !mk_host("arm", 0, 0))
		return 0;
	return ASK(0, SET_TIMEOUT, 800, UDI_OK, RUNNING, 800) &&
	       expires(0, "shortened", 800) &&
	       mk_pass("i6300esb timeout changed both ways while counting");
}

static int
stopping(void)
{
	if (!ASK(0, START, 900, UDI_OK, RUNNING, 900) || !ASK(0, STOP, 0, UDI_OK, 0, 900))
		return 0;
	mk_udi_run(1600);
	return ASK(0, PING, 0, UDI_OK, 0, 900) && mk_host("quiet", 0, 0) &&
	       mk_pass("i6300esb stopped");
}

static int
reset_now(void)
{

	if (!ASK(0, START, 60000, UDI_OK, RUNNING, 60000) || !mk_host("arm", 0, 0))
		return 0;
	/* It may have expired before anyone can look at the register. */
	if (mk_wdt(1, UDI_X_WDT_RESET_NOW, 0, &r) != UDI_OK || r.timeout_ms != 4)
		return mk_fail("i6300esb reset now: status %x, in %u ms", r.status, r.timeout_ms);
	return expires(1, "reset now", 0) &&
	       ASK(0, STOP, 0, UDI_OK, 0, 60000) &&
	       mk_pass("i6300esb fires at once on request, the other timer goes on");
}

static int
power(void)
{
	unsigned st;

	if (!ASK(0, START, 800, UDI_OK, RUNNING, 800))
		return 0;
	st = mk_wdt_power(0, 0);
	if (st != UDI_OK || lock_of(0) != 0)
		return mk_fail("i6300esb suspend: status %x lock %x", st, lock_of(0));
	if (mk_wdt_start(0, 1, UDI_X_WDT_GET_STATUS, 0) != 0)
		return mk_fail("i6300esb suspend: request not sent");
	mk_udi_run(1500);
	if (mk_wdt_done(0, 1, &r))
		return mk_fail("i6300esb suspend: request answered, status %x", r.status);
	if (!mk_host("quiet", 0, 0) || !mk_host("arm", 0, 0))
		return 0;
	st = mk_wdt_power(0, 1);
	mk_udi_run(10);
	if (st != UDI_OK || !mk_wdt_done(0, 1, &r) || r.status != UDI_OK || r.flags != RUNNING ||
	    r.timeout_ms != 800)
		return mk_fail("i6300esb resume: status %x, request %x, flags %x, %u ms", st,
			       r.status, r.flags, r.timeout_ms);
	return expires(0, "resumed", 800) &&
	       mk_pass("i6300esb suspended without firing, resumed with a full count");
}

/* A suspended driver holds QUEUE requests and turns the others away. */
static int
hold(int u, const char *what)
{
	int k;

	if (mk_wdt_power(u, 0) != UDI_OK)
		return mk_fail("i6300esb %s: suspend failed", what);
	for (k = 0; k < QUEUE + 2; k++)
		if (mk_wdt_start(u, k, UDI_X_WDT_START, 60000 + (unsigned)k) != 0)
			return mk_fail("i6300esb %s: request %d not sent", what, k);
	mk_udi_run(10);
	for (k = 0; k < QUEUE + 2; k++)
		if (mk_wdt_done(u, k, &r) != (k >= QUEUE) ||
		    (k >= QUEUE && r.status != UDI_STAT_BUSY))
			return mk_fail("i6300esb %s: request %d: status %x", what, k, r.status);
	return 1;
}

static int
held(int u, const char *what, unsigned status)
{
	int k;

	for (k = 0; k < QUEUE; k++)
		if (!mk_wdt_done(u, k, &r) || r.status != status ||
		    (status == UDI_OK && r.timeout_ms != 60000 + (unsigned)k))
			return mk_fail("i6300esb %s: request %d: status %x, %u ms", what, k,
				       r.status, r.timeout_ms);
	return 1;
}

static int
queue(void)
{
	if (!hold(0, "queue"))
		return 0;
	if (mk_wdt_power(0, 1) != UDI_OK)
		return mk_fail("i6300esb queue: resume failed");
	mk_udi_run(10);
	return held(0, "queue", UDI_OK) && ASK(0, STOP, 0, UDI_OK, 0, 60007) &&
	       mk_pass("i6300esb %d requests held in order, 2 more refused", QUEUE);
}

/* The unit that mk_unbind() has taken, or -1. */
static int
unbind_one(int left)
{
	static int gone[MAX_DEVS];
	unsigned long heap = mk_udi_heap_used();
	int u;

	if (!mk_unbind(DRIVER, MS) || mk_bound(DRIVER) != left || mk_bound("wdtmap") != left ||
	    mk_udi_heap_used() >= heap) {
		mk_fail("i6300esb unbind: %d and %d of %d left, heap %lu -> %lu", mk_bound(DRIVER),
			mk_bound("wdtmap"), left, heap, mk_udi_heap_used());
		return -1;
	}
	for (u = 0; u < n_dev; u++)
		if (!gone[u] && mk_wdt(u, UDI_X_WDT_GET_STATUS, 0, &r) == MK_WDT_FAILED) {
			gone[u] = 1;
			return u;
		}
	mk_fail("i6300esb unbind: all units answer");
	return -1;
}

static int
unbind(void)
{
	int u, k;

	for (u = 0; u < n_dev; u++)
		if (!ASK(u, START, 900, UDI_OK, RUNNING, 900))
			return 0;
	if ((k = unbind_one(2)) < 0)
		return 0;
	for (u = 0; u < n_dev; u++)
		if (u != k && !ASK(u, STOP, 0, UDI_OK, 0, 900))
			return 0;
	if (lock_of(k) != 0)
		return mk_fail("i6300esb unbind: lock %x", lock_of(k));
	mk_udi_run(1500);
	if (!mk_host("quiet", 0, 0))
		return 0;
	mk_pass("i6300esb disabled at unbind");

	/* A client that does not stop the watchdog leaves it running. */
	if (!mk_host("arm", 0, 0))
		return 0;
	for (u = 0; u < n_dev; u++) {
		mk_wdt_keep(u, 1);
		if (u != k && !ASK(u, START, 900, UDI_OK, RUNNING, 900))
			return 0;
	}
	if ((k = unbind_one(1)) < 0)
		return 0;
	if (lock_of(k) != ENABLE)
		return mk_fail("i6300esb left alone: lock %x", lock_of(k));
	for (u = 0; u < n_dev; u++)
		if (mk_wdt(u, UDI_X_WDT_STOP, 0, &r) != MK_WDT_FAILED)
			break;
	if (u == n_dev || r.status != UDI_OK || !expires(k, "left alone", 900))
		return 0;
	mk_pass("i6300esb fires after its client has left without a stop");

	if (!hold(u, "last unbind") || unbind_one(0) != u ||
	    !held(u, "last unbind", UDI_STAT_TERMINATED))
		return 0;
	mk_udi_run(100);
	return lock_of(u) == 0 && mk_host("quiet", 0, 0) &&
	       mk_pass("i6300esb unbind terminates %d held requests", QUEUE);
}

/* ---- variants --------------------------------------------------------------------- */

/* Unit 1 or 0 was locked while running. The other one gets locked now. */
static void
locked(void)
{
	struct mk_wdt_info i;
	unsigned st;
	int a, b;

	(void)mk_wdt_info(0, &i);
	a = i.caps & UDI_X_WDT_CAP_STOP ? 1 : 0;
	b = !a;
	(void)mk_wdt_info(a, &i);
	if ((i.caps & UDI_X_WDT_CAP_STOP) || i.flags != RUNNING || lock_of(a) != 3) {
		mk_fail("i6300esb locked: caps %x flags %x lock %x", i.caps, i.flags, lock_of(a));
		return;
	}
	/* An earlier expiry must not pass for the one of a refused start. */
	if (!mk_host("arm", 0, 0) || !ASK(b, START, 800, UDI_OK, RUNNING, 800) ||
	    !expires(b, "before the lock", 800))
		return;
	mk_pci_write(dev[b]->bdf, LOCK, 1, 1);
	if (!ASK(b, START, 1000, UDI_STAT_HW_PROBLEM, 0, 1000) ||
	    !ASK(b, STOP, 0, UDI_STAT_NOT_SUPPORTED, 0, 1000))
		return;
	mk_pass("i6300esb reports a start that the hardware refuses");

	if (!ASK(a, START, 1500, UDI_OK, RUNNING, 1500) ||
	    !ASK(a, STOP, 0, UDI_STAT_NOT_SUPPORTED, RUNNING, 1500))
		return;
	st = mk_wdt_power(a, 0);
	if (st != UDI_STAT_NOT_SUPPORTED) {
		mk_fail("i6300esb locked: suspend status %x", st);
		return;
	}
	if (!ASK(a, PING, 0, UDI_OK, RUNNING, 1500))
		return;
	mk_pass("i6300esb locked timer cannot be stopped or suspended");

	mk_wdt_keep(b, 1);
	if (!mk_host("arm", 0, 0))
		return;
	if (!ASK(a, PING, 0, UDI_OK, RUNNING, 1500))
		return;
	if (!mk_unbind(DRIVER, MS) || !mk_unbind(DRIVER, MS) || mk_bound(DRIVER)) {
		mk_fail("i6300esb locked: %d still bound", mk_bound(DRIVER));
		return;
	}
	if (lock_of(a) != 3)
		mk_fail("i6300esb locked: lock %x after unbind", lock_of(a));
	else if (expires(a, "locked", 1500))
		mk_pass("i6300esb locked timer fires after unbind");
}

static void
reset(void)
{
	volatile mk_u16 *reload = (volatile mk_u16 *)((mk_u8 *)
		mk_mmio_map(dev[0]->bar[0].base, 0x10) + 0x0C);
	struct mk_wdt_info i;
	unsigned want, caps;
	char boot[4];

	if (!mk_host("boot", boot, sizeof boot))
		return;
	want = boot[0] == '2' || boot[0] == '3' ? UDI_X_WDT_BOOT_WATCHDOG : UDI_X_WDT_BOOT_UNKNOWN;
	caps = want ? UDI_X_WDT_CAP_BOOT_STATUS : 0;
	if (!mk_wdt_info(0, &i) || i.boot_status != want || i.flags != 0 ||
	    (i.caps & UDI_X_WDT_CAP_BOOT_STATUS) != caps || *reload != 0) {
		mk_fail("i6300esb boot %s: reason %u, caps %x, flags %x, reload register %x", boot,
			i.boot_status, i.caps, i.flags, *reload);
		return;
	}
	if (mk_wdt(0, UDI_X_WDT_GET_STATUS, 0, &r) != UDI_OK || r.boot_status != want) {
		mk_fail("i6300esb boot %s: status %x, reason %u", boot, r.status, r.boot_status);
		return;
	}
	switch (boot[0]) {
	case '1':
	case '2':
		if (!mk_host("arm", 0, 0))
			return;
		(void)mk_wdt(0, boot[0] == '1' ? UDI_X_WDT_START : UDI_X_WDT_RESET_NOW,
			     boot[0] == '1' ? 700 : 0, &r);
		mk_udi_run(MS);
		mk_fail("i6300esb boot %s: no reset, status %x", boot, r.status);
		return;
	case '3':
		(void)mk_host("system reset", 0, 0);
		return;
	default:
		mk_pass("i6300esb names the watchdog as the reason of boots 2 and 3 only");
	}
}

/* ---- entry points -------------------------------------------------------------------- */

/* The last timer runs already when the driver comes: locked, or in the
 * free-running mode. Its output is off and its ticks are the fast ones. The
 * driver has to undo all but the lock. */
static void
setup(void)
{
	while (n_dev < MAX_DEVS && (dev[n_dev] = mk_pci_by_id(0x8086, 0x25ab, n_dev)) != 0)
		n_dev++;
	if (n_dev > 1) {
		mk_pci_write(dev[n_dev - 1]->bdf, CONFIG, 2, UNFIT);
		mk_pci_write(dev[n_dev - 1]->bdf, LOCK, 1, n_dev == 2 ? 3 : 6);
	}
}

static void
test(void)
{
	mk_udi_report();
	if (n_dev == 0) {
		mk_fail("i6300esb: no device");
		return;
	}
	if (same_text(mk_variant(), "reset")) {
		reset();
		return;
	}
	if (!bound())
		return;
	if (same_text(mk_variant(), "locked")) {
		locked();
		return;
	}
	if (!timeouts() || !refusals())
		return;
	if (same_text(mk_variant(), "unpatted")) {
		(void)(expiry() && patting());
		return;
	}
	(void)(expiry() && patting() && new_timeout() && stopping() && reset_now() && power() &&
	       queue() && unbind());
}

MK_GROUP = { .name = "i6300esb", .test = test, .setup = setup };
