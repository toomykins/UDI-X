/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* The checks of udi_ssif above the software BMCs of strict.h. */
#define UDI_VERSION	0x101
#include <udi.h>
#include "group.h"
#include "mk_gio.h"
#include "mk_udi.h"
#include "ipmi_gio.h"
#include "strict.h"

#define MS		10000UL
#define WRONG_BYTES	0xBAD		/* in place of a status */

enum { SINGLE, PAIR, ANY };		/* the BMCs, by what they can take */

void
strict_setup(void)
{
	static const mk_isa_dev_t dev = { .vendor = MK_ISA_VENDOR, .device = STRICT_DEVICE };
	int i;

	strict_bmc[SINGLE].multi = -1;
	strict_bmc[PAIR].multi = 1;
	strict_bmc[ANY].multi = 2;
	strict_bmc[PAIR].max = strict_bmc[ANY].max = 255;
	for (i = 0; i < STRICT_BMCS; i++)
		mk_isa_add(&dev);
}

/* A request of size bytes in all, whose response has back bytes of data. */
static unsigned
request(int u, unsigned command, unsigned size, unsigned back, unsigned long timeout)
{
	static mk_u8 buf[IPMI_MAX_RESPONSE];
	mk_u64 end = mk_ticks + MS;
	unsigned long len;
	unsigned st, i;

	buf[0] = STRICT_OEM << 2;
	buf[1] = (mk_u8)command;
	buf[2] = (mk_u8)back;
	for (i = 3; i < size; i++)
		buf[i] = mk_pattern(size - 2, i - 2);
	if (mk_gio_start(u, 0, IPMI_OP_COMMAND, size | timeout << 32, buf, sizeof buf) != 0)
		return MK_GIO_FAILED;
	while (!mk_gio_done(u, 0, &st, &len)) {
		if (mk_ticks > end)
			return MK_GIO_TIMEOUT;
		mk_udi_run(1);
	}
	if (st != UDI_OK)
		return st;
	if (len != 3 + back || buf[0] != (STRICT_OEM << 2 | 4) || buf[1] != command || buf[2])
		return WRONG_BYTES;
	for (i = 0; i < back; i++)
		if (buf[3 + i] != mk_pattern(1000 + size - 2, i))
			return WRONG_BYTES;
	return UDI_OK;
}

/* The same with what has to come of it. The BMC must have acted on the request
 * so many times, and all blocks must have been in order. */
static int
expect(const char *what, int u, unsigned size, unsigned back, unsigned want, unsigned executed)
{
	struct strict_bmc *b = &strict_bmc[u];
	unsigned st;

	b->executed = 0;
	st = request(u, STRICT_ECHO, size, back, 0);
	if (b->error)
		return mk_fail("strict %s: the driver broke a rule: %s", what, b->error);
	if (st != want || b->executed != executed)
		return mk_fail("strict %s: status %x, not %x, executed %u times", what, st,
			       want, b->executed);
	return 1;
}

static int
limits(void)
{
	static const struct { unsigned size, blocks; } limit[STRICT_BMCS] = {
		{ 32, 1 }, { 64, 2 }, { 254, 8 }
	};
	int u;

	for (u = 0; u < STRICT_BMCS; u++) {
		if (!expect("longest request", u, limit[u].size, 60 + 90 * u, UDI_OK, 1) ||
		    !expect("too long a request", u, limit[u].size + 1, 1,
			    UDI_STAT_NOT_UNDERSTOOD, 0))
			return 0;
		if (strict_bmc[u].blocks != limit[u].blocks)
			return mk_fail("strict %u bytes in %u blocks", limit[u].size,
				       strict_bmc[u].blocks);
	}
	return mk_pass("strict requests as long as each BMC can take");
}

/* Reads are refused until there is a response. */
static int
not_ready(void)
{
	struct strict_bmc *b = &strict_bmc[ANY];
	unsigned st;

	b->busy = 7;
	if (!expect("busy BMC", ANY, 40, 40, UDI_OK, 1))
		return 0;
	b->busy = 1000000;
	st = request(ANY, STRICT_ECHO, 50, 50, 200);
	b->busy = 0;
	if (st != UDI_STAT_TIMEOUT)
		return mk_fail("strict: status %x without a response", st);
	return expect("request after a late response", ANY, 60, 60, UDI_OK, 1) &&
	       mk_pass("strict responses that take their time");
}

/* A refused write starts the request again, and the BMC sees it once. */
static int
refused_writes(void)
{
	static const struct { int block, times; } refuse[] = {
		{ 0, 1 }, { 0, 4 }, { 3, 1 }, { 7, 4 }
	};
	struct strict_bmc *b = &strict_bmc[ANY];
	mk_u64 start;
	unsigned k;

	for (k = 0; k < sizeof refuse / sizeof refuse[0]; k++) {
		b->refuse_block = refuse[k].block;
		b->refuse = refuse[k].times;
		if (!expect("refused write", ANY, 254, 10, UDI_OK, 1))
			return 0;
	}
	mk_pass("strict writes repeated after a refusal");

	for (k = 0; k < 2; k++) {
		b->refuse_block = k ? 7 : 0;
		b->refuse = 5;
		if (!expect("write refused five times", ANY, 254, 10,
			    UDI_STAT_NOT_RESPONDING, 0))
			return 0;
		start = mk_ticks;
		if (!expect("request after it", ANY, 254, 10, UDI_OK, 1))
			return 0;
		/* The BMC has nothing to answer, so nothing is waited for. */
		if (mk_ticks - start > 500)
			return mk_fail("strict: %lu ms after a refused request",
				       mk_ticks - start);
	}
	return mk_pass("strict writes given up after five refusals");
}

static int
damaged_responses(void)
{
	struct strict_bmc *b = &strict_bmc[ANY];
	int fault, times;

	for (fault = STRICT_REFUSED; fault <= STRICT_SKIPPED; fault++)
		for (times = 1; times <= 3; times++) {
			b->fault = fault;
			b->fault_block = 1 + fault;
			b->faults = times;
			if (!expect("damaged response", ANY, 20, 250,
				    times < 3 ? UDI_OK : UDI_STAT_HW_PROBLEM, 1))
				return mk_fail("strict: that was fault %d, %d times", fault,
					       times);
			if (b->faults != 0)
				return mk_fail("strict: fault %d left %d", fault, b->faults);
			if (times == 3 && !expect("request after it", ANY, 21, 250, UDI_OK, 1))
				return 0;
		}
	return mk_pass("strict damaged responses read again, up to three times");
}

static int
too_long(void)
{
	unsigned st = request(ANY, STRICT_ENDLESS, 5, 0, 0);

	if (st != UDI_STAT_DATA_OVERRUN)
		return mk_fail("strict: status %x for a response without an end", st);
	return expect("request after a long response", ANY, 5, 5, UDI_OK, 1) &&
	       mk_pass("strict response without an end");
}

/* The BMC goes away while the driver waits for it. */
static int
unbind(void)
{
	static mk_u8 buf[8] = { STRICT_OEM << 2, STRICT_ECHO, 0 };
	unsigned st = 0;

	strict_bmc[SINGLE].busy = 1000000;
	if (mk_gio_start(SINGLE, 1, IPMI_OP_COMMAND, 3 | 10000UL << 32, buf, sizeof buf) != 0)
		return mk_fail("strict unbind: request not sent");
	mk_udi_run(50);
	if (!mk_unbind("strictbmc", MS) || !mk_gio_done(SINGLE, 1, &st, 0) ||
	    st != UDI_STAT_TERMINATED || mk_bound("udi_ssif") != STRICT_BMCS - 1)
		return mk_fail("strict unbind: status %x, %d left", st, mk_bound("udi_ssif"));
	return mk_pass("strict BMC unbound with a request outstanding");
}

void
strict_test(void)
{
	if (mk_gio_units() != STRICT_BMCS) {
		mk_fail("strict: %d units", mk_gio_units());
		return;
	}
	(void)(limits() && not_ready() && refused_writes() && damaged_responses() &&
	       too_long() && unbind());
}
