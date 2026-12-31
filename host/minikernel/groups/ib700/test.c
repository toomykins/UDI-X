/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* The IB700 watchdog through udi_ib700 and the shared watchdog client. The
 * device cannot be read, so drive.py looks at QEMU's trace: which values went
 * to the ports, and when the timer expired. Keep its tables in step. */
#define UDI_VERSION		0x101
#define UDI_X_WDT_VERSION	0x091
#include <udi.h>
#include <udi_x_wdt.h>
#include "group.h"
#include "mk_udi.h"
#include "mk_wdt.h"

#define DRIVER	"udi_ib700"
#define MS	5000UL
#define MAX_MS	30000U
#define STEP	2000U
#define QUEUE	8
#define START	0x443		/* the port, and a value for it */
#define  LATER	0x01		/* 28 s */
#define RUNNING	UDI_X_WDT_F_RUNNING

static struct mk_wdt_result r;

static int
is_variant(const char *name)
{
	const char *v = mk_variant();
	unsigned long n = strlen(name);

	return strlen(v) == n && memcmp(v, name, n) == 0;
}

/* One request and all of its answer. */
static int
ask(unsigned op, unsigned ms, unsigned status, unsigned flags, unsigned timeout)
{
	(void)mk_wdt(0, op, ms, &r);
	if (r.status == status && r.flags == flags && r.timeout_ms == timeout &&
	    r.boot_status == UDI_X_WDT_BOOT_UNKNOWN && r.left_ms == 0)
		return 1;
	return mk_fail("ib700: op %u(%u): status %x flags %x timeout %u, not %x %x %u", op, ms,
		       r.status, r.flags, r.timeout_ms, status, flags, timeout);
}
#define ASK(op, ms, status, flags, timeout) \
	ask(UDI_X_WDT_##op, ms, status, flags, timeout)

static int host(const char *request) { return mk_host(request, 0, 0); }

/* Has the timer not expired since the last time the host looked? */
static int
quiet(void)
{
	char count[8];

	return mk_host("quiet", count, sizeof count) && count[0] == '0';
}

/* ---- the checks, in order --------------------------------------------------------- */

/* setup() has started the timer, which the driver cannot know. */
static int
bound(void)
{
	struct mk_wdt_info i;
	unsigned a, b;

	if (mk_wdt_units() != 1 || !mk_wdt_info(0, &i))
		return mk_fail("ib700: %d bound", mk_wdt_units());
	if (i.max_req != QUEUE || i.min_ms != STEP || i.max_ms != MAX_MS || i.step_ms != STEP ||
	    i.timeout_ms != 0 || i.flags != RUNNING || i.boot_status != UDI_X_WDT_BOOT_UNKNOWN ||
	    i.caps != (UDI_X_WDT_CAP_SET_TIMEOUT | UDI_X_WDT_CAP_STOP | UDI_X_WDT_CAP_RESET_NOW))
		return mk_fail("ib700: caps %x flags %x, %u to %u ms by %u, now %u, %u requests",
			       i.caps, i.flags, i.min_ms, i.max_ms, i.step_ms, i.timeout_ms,
			       i.max_req);
	if (!ASK(GET_STATUS, 0, UDI_OK, RUNNING, 0) || !host("writes bind"))
		return 0;
	mk_pass("ib700 bound without touching a timer that may run");
	if (!is_variant(""))
		return ASK(STOP, 0, UDI_OK, 0, 0) && host("writes stop");

	a = mk_wdt_power(0, 0);
	b = mk_wdt_power(0, 1);
	if (a != UDI_OK || b != UDI_OK)
		return mk_fail("ib700: suspend %x, resume %x", a, b);
	return ASK(GET_STATUS, 0, UDI_OK, 0, 0) && host("writes unknown") &&
	       ASK(START, 0, UDI_OK, RUNNING, MAX_MS) && ASK(STOP, 0, UDI_OK, 0, MAX_MS) &&
	       host("writes first ping") &&
	       mk_pass("ib700 suspend stops such a timer and resume does not start it");
}

static int
table_entry(unsigned ms)
{
	unsigned timeout = (ms + STEP - 1) / STEP * STEP;

	return ASK(SET_TIMEOUT, ms, UDI_OK, 0, timeout) &&
	       ASK(GET_STATUS, 7, UDI_OK, 0, timeout) &&
	       ASK(START, 0, UDI_OK, RUNNING, timeout) && ASK(STOP, 0, UDI_OK, 0, timeout);
}

static int
timeouts(void)
{
	unsigned ms;

	if (!table_entry(1) || !table_entry(STEP - 1))
		return 0;
	for (ms = STEP; ms < MAX_MS; ms += STEP)
		if (!table_entry(ms) || !table_entry(ms + 1))
			return 0;
	return table_entry(MAX_MS - 1) && table_entry(MAX_MS) && host("writes table") &&
	       mk_pass("ib700 timeouts rounded up to steps of 2 s");
}

static int
refusals(void)
{
	return ASK(START, MAX_MS, UDI_OK, RUNNING, MAX_MS) &&
	       ASK(SET_TIMEOUT, 0, UDI_STAT_NOT_UNDERSTOOD, RUNNING, MAX_MS) &&
	       ASK(SET_TIMEOUT, MAX_MS + 1, UDI_STAT_NOT_UNDERSTOOD, RUNNING, MAX_MS) &&
	       ASK(START, 0xFFFFFFFF, UDI_STAT_NOT_UNDERSTOOD, RUNNING, MAX_MS) &&
	       ask(UDI_X_WDT_RESET_NOW + 1, 0, UDI_STAT_NOT_SUPPORTED, RUNNING, MAX_MS) &&
	       ASK(STOP, 0, UDI_OK, 0, MAX_MS) && host("writes refusals") &&
	       mk_pass("ib700 bad timeouts and operations refused");
}

static int
expiry(void)
{
	if (!quiet())
		return mk_fail("ib700: expired before the first check of it");
	return ASK(START, 2000, UDI_OK, RUNNING, 2000) && host("fired 2000") &&
	       mk_pass("ib700 fires once, after 2 s") && ASK(STOP, 0, UDI_OK, 0, 2000) &&
	       ASK(SET_TIMEOUT, 3000, UDI_OK, 0, 4000) && ASK(START, 0, UDI_OK, RUNNING, 4000) &&
	       host("fired 4000") && host("writes expiry") &&
	       mk_pass("ib700 fires after 4 s, set before the start");
}

/* A ping may be late by PAT_MS - 250 ms on a busy host. */
#define PAT_MS	4000U
#define PINGS	26

static int
patting(void)
{
	int forget = is_variant("unpatted"), k;

	if (!ASK(START, PAT_MS, UDI_OK, RUNNING, PAT_MS))
		return 0;
	for (k = 0; k < PINGS; k++) {
		if (!ask(forget ? UDI_X_WDT_GET_STATUS : UDI_X_WDT_PING, 0, UDI_OK, RUNNING, PAT_MS))
			return 0;
		mk_udi_run(250);
	}
	if (forget && !host("writes no pings"))
		return 0;
	if (!quiet())
		return mk_fail("ib700 patting: expired %s pings", forget ? "without" : "despite");
	mk_pass("ib700 does not fire in %u ms of pings, with %u ms", PINGS * 250U, PAT_MS);
	return ASK(PING, 0, UDI_OK, RUNNING, PAT_MS) && host("fired 4000") &&
	       host("writes pings") && mk_pass("ib700 fires %u ms after the last ping", PAT_MS);
}

static int
new_timeout(void)
{
	if (!ASK(START, 2000, UDI_OK, RUNNING, 2000) ||
	    !ASK(SET_TIMEOUT, MAX_MS, UDI_OK, RUNNING, MAX_MS))
		return 0;
	mk_udi_run(3000);
	if (!quiet())
		return mk_fail("ib700: the old timeout expired");
	return ASK(SET_TIMEOUT, 2000, UDI_OK, RUNNING, 2000) && host("fired 2000") &&
	       host("writes new timeout") && mk_pass("ib700 timeout changed both ways while counting");
}

static int
stopping(void)
{
	if (!ASK(START, 2000, UDI_OK, RUNNING, 2000) ||
	    !ASK(STOP, 0, UDI_OK, 0, 2000) || !ASK(PING, 0, UDI_OK, 0, 2000))
		return 0;
	mk_udi_run(3000);
	if (!quiet())
		return mk_fail("ib700: expired after a stop");
	return host("writes stopped") && mk_pass("ib700 stopped, and a ping does not start it");
}

static int
reset_now(void)
{
	return ASK(START, MAX_MS, UDI_OK, RUNNING, MAX_MS) &&
	       ASK(RESET_NOW, 0, UDI_OK, RUNNING, STEP) && host("fired 0") &&
	       mk_pass("ib700 fires at once on request") && ASK(STOP, 0, UDI_OK, 0, STEP) &&
	       ASK(START, 0, UDI_OK, RUNNING, STEP) && host("fired 2000") &&
	       host("writes reset now") && mk_pass("ib700 counts 2 s again after a stopped request");
}

static int
power(void)
{
	unsigned st;

	if (!ASK(START, 2000, UDI_OK, RUNNING, 2000))
		return 0;
	st = mk_wdt_power(0, 0);
	if (st != UDI_OK || mk_wdt_start(0, 1, UDI_X_WDT_GET_STATUS, 0) != 0)
		return mk_fail("ib700 suspend: status %x", st);
	mk_udi_run(3000);
	if (mk_wdt_done(0, 1, &r))
		return mk_fail("ib700 suspend: request answered, status %x", r.status);
	if (!quiet())
		return mk_fail("ib700 suspend: expired");
	st = mk_wdt_power(0, 1);
	mk_udi_run(10);
	if (st != UDI_OK || !mk_wdt_done(0, 1, &r) || r.status != UDI_OK || r.flags != RUNNING ||
	    r.timeout_ms != 2000)
		return mk_fail("ib700 resume: status %x, request %x, flags %x, %u ms", st,
			       r.status, r.flags, r.timeout_ms);
	return host("fired 2000") && host("writes power") &&
	       mk_pass("ib700 suspended without firing, resumed with a full count");
}

/* A suspended driver holds QUEUE requests and turns the others away. */
static int
hold(void)
{
	int k;

	if (mk_wdt_power(0, 0) != UDI_OK)
		return mk_fail("ib700 queue: suspend failed");
	for (k = 0; k < QUEUE + 2; k++)
		if (mk_wdt_start(0, k, UDI_X_WDT_START, STEP * (unsigned)(k + 1)) != 0)
			return mk_fail("ib700 queue: request %d not sent", k);
	mk_udi_run(10);
	for (k = 0; k < QUEUE + 2; k++)
		if (mk_wdt_done(0, k, &r) != (k >= QUEUE) ||
		    (k >= QUEUE && r.status != UDI_STAT_BUSY))
			return mk_fail("ib700 queue: request %d: status %x", k, r.status);
	return 1;
}

static int
queue(void)
{
	int k;

	/* stopped, so that the resume adds no start of its own */
	if (!ASK(STOP, 0, UDI_OK, 0, 2000) || !hold())
		return 0;
	if (mk_wdt_power(0, 1) != UDI_OK)
		return mk_fail("ib700 queue: resume failed");
	mk_udi_run(10);
	for (k = 0; k < QUEUE; k++)
		if (!mk_wdt_done(0, k, &r) || r.status != UDI_OK || r.flags != RUNNING ||
		    r.timeout_ms != STEP * (unsigned)(k + 1))
			return mk_fail("ib700 queue: request %d: status %x, %u ms", k, r.status,
				       r.timeout_ms);
	return ASK(STOP, 0, UDI_OK, 0, STEP * QUEUE) && host("writes queue") &&
	       mk_pass("ib700 %d requests held in order, 2 more refused", QUEUE);
}

static int
unbind(void)
{
	unsigned long heap = mk_udi_heap_used();

	if (mk_unbind(DRIVER, MS) && !mk_bound(DRIVER) && !mk_bound("wdtmap") &&
	    mk_wdt_units() == 0 && mk_udi_heap_used() < heap)
		return 1;
	return mk_fail("ib700 unbind: %d and %d left, heap %lu -> %lu", mk_bound(DRIVER),
		       mk_bound("wdtmap"), heap, mk_udi_heap_used());
}

static int
stop_and_unbind(void)
{
	if (!ASK(START, 2000, UDI_OK, RUNNING, 2000) || !unbind())
		return 0;
	mk_udi_run(3000);
	if (!quiet())
		return mk_fail("ib700: expired after the unbind");
	return host("writes unbind") && mk_pass("ib700 stopped at unbind");
}

/* ---- variants --------------------------------------------------------------------- */

/* A client that does not stop the watchdog leaves it running. */
static void
left(void)
{
	mk_wdt_keep(0, 1);
	if (ASK(START, 2000, UDI_OK, RUNNING, 2000) && unbind() && host("fired 2000") &&
	    host("writes left"))
		mk_pass("ib700 fires after its client has left without a stop");
}

static void
held(void)
{
	int k;

	if (!ASK(START, MAX_MS, UDI_OK, RUNNING, MAX_MS) || !hold() || !unbind())
		return;
	for (k = 0; k < QUEUE; k++)
		if (!mk_wdt_done(0, k, &r) || r.status != UDI_STAT_TERMINATED) {
			mk_fail("ib700 unbind: request %d: status %x", k, r.status);
			return;
		}
	if (host("writes held"))
		mk_pass("ib700 unbind terminates %d held requests", QUEUE);
}

static void
reset(void)
{
	struct mk_wdt_info i;
	char boot[4];

	if (!mk_wdt_info(0, &i) || i.flags != RUNNING || i.boot_status != UDI_X_WDT_BOOT_UNKNOWN) {
		mk_fail("ib700 reset: flags %x, reason %u", i.flags, i.boot_status);
		return;
	}
	if (!mk_host("boot", boot, sizeof boot))
		return;
	switch (boot[0]) {
	case '1':
	case '2':
		(void)mk_wdt(0, boot[0] == '1' ? UDI_X_WDT_START : UDI_X_WDT_RESET_NOW,
			     boot[0] == '1' ? 2000 : 0, &r);
		mk_udi_run(MS);
		mk_fail("ib700 boot %s: no reset, status %x", boot, r.status);
		return;
	case '3':
		(void)mk_wdt(0, UDI_X_WDT_START, 2000, &r);
		(void)host("system reset");
		return;
	default:
		mk_udi_run(3000);
		mk_pass("ib700 resets the machine by a timeout and on request");
	}
}

/* ---- entry points -------------------------------------------------------------------- */

static void
setup(void)
{
	if (!is_variant("reset"))
		mk_outb(START, LATER);
}

static void
test(void)
{
	mk_udi_report();
	if (is_variant("reset")) {
		reset();
		return;
	}
	if (!bound())
		return;
	if (is_variant("left")) {
		left();
		return;
	}
	if (is_variant("held")) {
		held();
		return;
	}
	if (!(is_variant("unpatted") || (timeouts() && refusals())))
		return;
	if (!expiry() || !patting() || is_variant("unpatted"))
		return;
	(void)(new_timeout() && stopping() && reset_now() && power() && queue() &&
	       stop_and_unbind());
}

static const mk_isa_dev_t isa[] = {
	{ .vendor = MK_ISA_VENDOR, .device = 0x1B70,
	  .reg = { { 0x441, 1, 0 }, { 0x443, 1, 0 } } },
	{ 0 }
};

MK_GROUP = { .name = "ib700", .test = test, .setup = setup, .isa = isa };
