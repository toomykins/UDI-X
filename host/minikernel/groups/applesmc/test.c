/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* QEMU's isa-applesmc through udi_applesmc and the shared GIO client. */
#define UDI_GIO_VERSION	0x101
#include <udi_env.h>
#include <udi_std_sprops.h>
#include "group.h"
#include "mk_modules.h"
#include "mk_udi.h"
#include "mk_gio.h"
#include "applesmc_gio.h"

#define MS		10000UL
#define TEXT_SIZE	64

/* The registers, for checks and faults behind the driver's back. */
#define DATA		(base + 0x00)
#define COMMAND		(base + 0x04)
#define STATUS		(base + 0x04)
#define ERROR		(base + 0x1E)
#define  READ		0x10
#define  INFO		0x13

#define REV	APPLESMC_KEY('R', 'E', 'V', ' ')
#define OSK0	APPLESMC_KEY('O', 'S', 'K', '0')
#define OSK1	APPLESMC_KEY('O', 'S', 'K', '1')
#define NONE	APPLESMC_KEY('n', 'o', 'n', 'e')

static mk_u16 base = 0x300;
static char text[TEXT_SIZE + 2];	/* what the SMC should have */
static mk_u8 buf[APPLESMC_MAX_DATA + 4];
static unsigned long got;		/* length of the last answer */

static unsigned
request(unsigned op, udi_ubit32_t key, unsigned long size)
{
	mk_u64 end = mk_ticks + MS;
	unsigned st;

	memset(buf, 0xEE, sizeof buf);
	if (mk_gio_start(0, 0, op, key, buf, size) != 0)
		return MK_GIO_FAILED;
	while (!mk_gio_done(0, 0, &st, &got)) {
		if (mk_ticks > end)
			return MK_GIO_TIMEOUT;
		mk_udi_run(1);
	}
	return st;
}

/* Read the text's half n and compare it. */
static int
half(int n)
{
	unsigned st = request(APPLESMC_OP_READ, n ? OSK1 : OSK0, 32), i;

	if (st != UDI_OK || got != 32)
		return mk_fail("applesmc: half %d of the text: status %x, %lu bytes", n, st, got);
	for (i = 0; i < 32; i++)
		if (buf[i] != (mk_u8)text[32 * n + (int)i])
			return mk_fail("applesmc: byte %u of the text is %02x, not %02x",
				       32U * (unsigned)n + i, buf[i], text[32 * n + (int)i]);
	return 1;
}

static int
whole(void)
{
	return half(0) && half(1);
}

static int
values(void)
{
	static const mk_u8 rev[6] = { 0x01, 0x13, 0x0F, 0x00, 0x00, 0x03 };
	static const char small[3][5] = { "NATJ", "MSSP", "MSSD" };
	unsigned k, st;

	st = request(APPLESMC_OP_READ, REV, 6);
	if (st != UDI_OK || got != 6 || memcmp(buf, rev, 6) != 0)
		return mk_fail("applesmc: REV: status %x, %lu bytes, %02x %02x", st, got,
			       buf[0], buf[1]);
	for (k = 0; k < 3; k++) {
		st = request(APPLESMC_OP_READ,
			     APPLESMC_KEY(small[k][0], small[k][1], small[k][2], small[k][3]), 1);
		if (st != UDI_OK || got != 1 || buf[0] != 0 || buf[1] != 0xEE)
			return mk_fail("applesmc: %s: status %x, %lu bytes, %02x", small[k], st,
				       got, buf[0]);
	}
	return mk_pass("applesmc: revision and the three small keys");
}

/* The device ignores the length in the command. */
static int
lengths(void)
{
	unsigned st = request(APPLESMC_OP_READ, REV, 32);

	if (st != UDI_OK || got != 6 || buf[5] != 0x03 || buf[6] != 0xEE)
		return mk_fail("applesmc: REV with room for 32: status %x, %lu bytes", st, got);
	st = request(APPLESMC_OP_READ, OSK0, 31);
	if (st != UDI_STAT_DATA_OVERRUN)
		return mk_fail("applesmc: 32 bytes in 31: status %x", st);
	st = request(APPLESMC_OP_READ, OSK0, 1);
	if (st != UDI_STAT_DATA_OVERRUN)
		return mk_fail("applesmc: 32 bytes in 1: status %x", st);
	return whole() && mk_pass("applesmc: a short value, and two that do not fit");
}

/* Requests that never reach the device. */
static int
refusals(void)
{
	static const struct {
		unsigned op;
		unsigned size, want;
	} bad[] = {
		{ APPLESMC_OP_READ, 0, UDI_STAT_NOT_UNDERSTOOD },
		{ APPLESMC_OP_READ, 33, UDI_STAT_NOT_UNDERSTOOD },
		{ APPLESMC_OP_INDEX, 3, UDI_STAT_NOT_UNDERSTOOD },
		{ APPLESMC_OP_INDEX, 5, UDI_STAT_NOT_UNDERSTOOD },
		{ APPLESMC_OP_INFO, 0, UDI_STAT_NOT_UNDERSTOOD },
		{ APPLESMC_OP_INFO, 7, UDI_STAT_NOT_UNDERSTOOD },
		{ APPLESMC_OP_INFO + 1, 6, UDI_STAT_NOT_SUPPORTED },
		{ UDI_GIO_OP_READ, 32, UDI_STAT_NOT_SUPPORTED },
		{ UDI_GIO_OP_WRITE, 32, UDI_STAT_NOT_SUPPORTED }
	};
	unsigned k, st;

	/* An unknown command leaves a mark that every later one would change. */
	mk_outb(COMMAND, 0x77);
	for (k = 0; k < sizeof bad / sizeof bad[0]; k++) {
		st = request(bad[k].op, OSK0, bad[k].size);
		if (st != bad[k].want)
			return mk_fail("applesmc: refusal %u: status %x, not %x", k, st,
				       bad[k].want);
	}
	if (mk_inb(STATUS) != 0x08 || mk_inb(ERROR) != 0x82)
		return mk_fail("applesmc: a refused request reached the SMC: %02x %02x",
			       mk_inb(STATUS), mk_inb(ERROR));
	return whole() && mk_pass("applesmc: bad requests refused");
}

/* Refusals by the SMC, which are in its error register. */
static int
errors(void)
{
	unsigned st = request(APPLESMC_OP_READ, NONE, 4);

	if (st != UDI_STAT_RESOURCE_UNAVAIL || mk_inb(ERROR) != 0x84)
		return mk_fail("applesmc: missing key: status %x, error %02x", st, mk_inb(ERROR));
	/* QEMU has neither command. */
	st = request(APPLESMC_OP_INFO, OSK0, APPLESMC_INFO_SIZE);
	if (st != UDI_STAT_NOT_SUPPORTED || mk_inb(ERROR) != 0x82)
		return mk_fail("applesmc: key info: status %x, error %02x", st, mk_inb(ERROR));
	st = request(APPLESMC_OP_INDEX, 0, APPLESMC_INDEX_SIZE);
	if (st != UDI_STAT_NOT_SUPPORTED)
		return mk_fail("applesmc: key by index: status %x", st);
	return whole() && mk_pass("applesmc: a missing key and two unknown commands");
}

/* One request runs, APPLESMC_QUEUE wait and the next one is turned away. The
 * first one is slow, because the driver gives a missing key some time. */
static int
queue(void)
{
	static mk_u8 data[APPLESMC_QUEUE + 2][32];
	mk_u64 end = mk_ticks + MS;
	unsigned st, want;
	unsigned long len;
	int k;

	for (k = 0; k < APPLESMC_QUEUE + 2; k++)
		if (mk_gio_start(0, k, APPLESMC_OP_READ, k == 0 ? NONE : k & 1 ? OSK1 : OSK0,
				 data[k], 32) != 0)
			return mk_fail("applesmc: queue: request %d not sent", k);
	for (k = 0; k < APPLESMC_QUEUE + 2; k++) {
		while (!mk_gio_done(0, k, &st, &len)) {
			if (mk_ticks > end)
				return mk_fail("applesmc: queue: no answer to %d", k);
			mk_udi_run(1);
		}
		want = k == 0 ? UDI_STAT_RESOURCE_UNAVAIL :
		       k <= APPLESMC_QUEUE ? UDI_OK : UDI_STAT_BUSY;
		if (st != want || (st == UDI_OK &&
		    (len != 32 || memcmp(data[k], text + (k & 1) * 32, 32) != 0)))
			return mk_fail("applesmc: queue: request %d: status %x, not %x", k, st,
				       want);
	}
	return mk_pass("applesmc: queue of %d requests", APPLESMC_QUEUE + 1);
}

/* Leave the SMC in each state that another user could. */
static int
foreign(void)
{
	static const char key[] = "OSK0";
	int k, i;

	for (k = 0; k < 4; k++) {
		mk_outb(COMMAND, k == 3 ? INFO : READ);
		/* the command alone, half a key, or a value that nobody reads */
		for (i = 0; k < 3 && i < k * 2; i++)
			mk_outb(DATA, (mk_u8)key[i]);
		if (k == 2) {
			mk_outb(DATA, 32);
			(void)mk_inb(DATA);
		}
		if (mk_inb(STATUS) != (k == 0 ? 0x0C : k == 1 ? 0x04 : k == 2 ? 0x05 : 0x08))
			return mk_fail("applesmc: foreign command %d: status %02x", k,
				       mk_inb(STATUS));
		if (!whole())
			return 0;
	}
	return mk_pass("applesmc: recovers from foreign commands");
}

static int
given_up(void)
{
	return mk_inb(STATUS) == 0 && mk_inb(ERROR) == 0x84;
}

/* While the driver looks at a missing key, a foreign command makes the SMC busy
 * for good. */
static int
timeout(void)
{
	static mk_u8 data[4];
	mk_u64 start;
	unsigned st;

	/* The error register has something else before the request. */
	mk_outb(COMMAND, 0x77);
	if (mk_gio_start(0, 0, APPLESMC_OP_READ, NONE, data, sizeof data) != 0 ||
	    !mk_wait(given_up, 1000) || mk_gio_done(0, 0, &st, 0))
		return mk_fail("applesmc: timeout: no request on the way");
	start = mk_ticks;
	mk_outb(COMMAND, READ);
	while (!mk_gio_done(0, 0, &st, 0)) {
		if (mk_ticks - start > MS)
			return mk_fail("applesmc: timeout: no end of the request");
		mk_udi_run(1);
	}
	start = mk_ticks - start;
	if (st != UDI_STAT_TIMEOUT || start < 400)
		return mk_fail("applesmc: busy SMC: status %x after %lu ms", st, start);
	return whole() && mk_pass("applesmc: timeout and recovery");
}

/* The same, but the foreign command is completed after 200 ms. For the driver this
 * is an SMC that is slow to answer: it must wait and take the value. */
static int
late(void)
{
	static const char key[] = "OSK1";
	static mk_u8 data[32];
	mk_u64 start;
	unsigned long len;
	unsigned st;
	int i;

	mk_outb(COMMAND, 0x77);
	if (mk_gio_start(0, 0, APPLESMC_OP_READ, NONE, data, sizeof data) != 0 ||
	    !mk_wait(given_up, 1000) || mk_gio_done(0, 0, &st, 0))
		return mk_fail("applesmc: late: no request on the way");
	mk_outb(COMMAND, READ);
	for (start = mk_ticks; mk_ticks - start < 200; mk_udi_run(1))
		if (mk_gio_done(0, 0, &st, 0))
			return mk_fail("applesmc: late: status %x before the answer", st);
	for (i = 0; i < 4; i++)
		mk_outb(DATA, (mk_u8)key[i]);
	mk_outb(DATA, 32);
	for (start = mk_ticks; !mk_gio_done(0, 0, &st, &len); mk_udi_run(1))
		if (mk_ticks - start > MS)
			return mk_fail("applesmc: late: no end of the request");
	if (st != UDI_OK || len != 32 || memcmp(data, text + 32, 32) != 0)
		return mk_fail("applesmc: late answer: status %x, %lu bytes", st, len);
	return whole() && mk_pass("applesmc: an answer that is 200 ms late");
}

/* ---- unbind and bind --------------------------------------------------------------- */

/* Unload the driver, then load it and offer it the device again. */
static unsigned
reload(void)
{
	const mk_module_t *m = mk_modules;
	_OSDEP_DRIVER_T props;

	_udi_MA_destroy_driver_by_name("udi_applesmc");
	while (udi_strcmp(m->name, "udi_applesmc") != 0)
		m++;
	props.sprops = udi_std_sprops_parse((char *)m->sprops, (int)m->sprops_len, NULL);
	return _udi_MA_install_driver(_udi_MA_driver_load(m->name, (udi_init_t *)m->info,
							  props));
}

/* Three requests are on the way. The running one is for a missing key, so the
 * driver is waiting for a tick. */
static int
unbind(void)
{
	static mk_u8 data[3][32];
	unsigned long heap = mk_udi_heap_used();
	unsigned st;
	int k;

	mk_outb(COMMAND, 0x77);
	for (k = 0; k < 3; k++)
		if (mk_gio_start(0, k, APPLESMC_OP_READ, k == 0 ? NONE : OSK0, data[k], 32) != 0)
			return mk_fail("applesmc: unbind: request %d not sent", k);
	if (!mk_wait(given_up, 1000))
		return mk_fail("applesmc: unbind: no request on the way");
	if (!mk_unbind("udi_applesmc", MS))
		return mk_fail("applesmc: unbind did not finish");
	for (k = 0; k < 3; k++)
		if (!mk_gio_done(0, k, &st, 0) || st != UDI_STAT_TERMINATED)
			return mk_fail("applesmc: unbind: request %d: status %x", k, st);
	if (mk_bound("udi_applesmc") || mk_bound("giomap") || mk_udi_heap_used() >= heap)
		return mk_fail("applesmc: unbind: %d bound, heap %lu -> %lu",
			       mk_bound("udi_applesmc"), heap, mk_udi_heap_used());
	if (mk_inb(STATUS) & 0x07)
		return mk_fail("applesmc: unbind left status %02x", mk_inb(STATUS));
	return mk_pass("applesmc: unbound, 3 requests terminated");
}

/* Load the driver twice more, the second time with a foreign command open. The
 * heap in use must not grow. */
static int
again(int bound)
{
	unsigned long heap[2];
	unsigned st;
	int k;

	for (k = 0; k < 2; k++) {
		if (bound && k == 1)
			mk_outb(COMMAND, READ);
		st = reload();
		if (st != (bound ? UDI_OK : UDI_STAT_CANNOT_BIND) ||
		    mk_bound("udi_applesmc") != bound ||
		    mk_bound("giomap") != bound)
			return mk_fail("applesmc: load %d: status %x, %d bound", k, st,
				       mk_bound("udi_applesmc"));
		if (bound && !whole())
			return 0;
		heap[k] = mk_udi_heap_used();
	}
	return heap[0] == heap[1] ||
	       mk_fail("applesmc: loaded again: heap %lu -> %lu", heap[0], heap[1]);
}

/* ---- start --------------------------------------------------------------------------- */

static void
setup(void)
{
	static mk_isa_dev_t smc = {		/* QEMU's ACPI table: APP0001 */
		.vendor = 0x4150, .device = 0x0001, .reg = { { 0x300, 0x20, 0 } }
	};

	if (!udi_strcmp(mk_variant(), "moved"))
		base = 0x340;
	smc.reg[0].base = base;
	mk_isa_add(&smc);
}

static void
test(void)
{
	int len;

	mk_udi_report();
	if (!udi_strcmp(mk_variant(), "absent")) {
		if (mk_bound("udi_applesmc") != 0)
			mk_fail("applesmc: bound to nothing");
		else if (again(0))
			mk_pass("applesmc: no SMC, refused three times, the same heap in use");
		return;
	}
	if (mk_gio_units() != 1) {
		mk_fail("applesmc: %d units", mk_gio_units());
		return;
	}
	if (!udi_strcmp(mk_variant(), "defaultkey")) {
		udi_strcpy(text, "This is a dummy key. Enter the real key "
			   "using the -osk parameter");
	} else {
		len = mk_option("text", text, sizeof text);
		if (len != TEXT_SIZE) {
			mk_fail("applesmc: %d characters from the launcher", len);
			return;
		}
	}
	(void)(whole() && mk_pass("applesmc: both halves of the text given to QEMU") &&
	       values() && lengths() && refusals() && errors() && queue() && foreign() &&
	       timeout() && late() && again(1) &&
	       mk_pass("applesmc: bound twice again, the same heap in use") && unbind());
}

MK_GROUP = { .name = "applesmc", .test = test, .setup = setup };
