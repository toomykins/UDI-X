/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* See tpm_test.h. Only commands without any secret: startup, self test,
 * random numbers, digests, and PCR 16, which is there for tests. */
#define UDI_VERSION	0x101
#define UDI_GIO_VERSION	0x101
#include <udi.h>
#include "group.h"
#include "mk_udi.h"
#include "mk_gio.h"
#include "tpm_gio.h"
#include "tpm_test.h"

#define MS	20000UL
#define SIZE	2048

/* TPM 2.0 */
#define RC2_INITIALIZE	0x100U
#define RC2_COMMAND_CODE 0x143U
#define RC2_CANCELED	0x909U
#define ALG_SHA256	0x000BU
#define RH_NULL		0x40000007U
/* TPM 1.2 */
#define RC1_BAD_ORDINAL	10U
#define RC1_POSTINIT	38U

static const struct tpm_test *tpm;
static int tpm12;
static unsigned digest_size;
static mk_u64 first_irqs;

/* ---- messages -------------------------------------------------------------------- */

struct msg {
	mk_u8	b[SIZE];
	unsigned len;
};
static struct msg cmd, rsp;

static void
u8(struct msg *m, unsigned v)
{
	m->b[m->len++] = (mk_u8)v;
}

static void
u16(struct msg *m, unsigned v)
{
	u8(m, v >> 8);
	u8(m, v & 0xFF);
}

static void
u32(struct msg *m, mk_u32 v)
{
	u16(m, v >> 16);
	u16(m, v & 0xFFFF);
}

static mk_u32
be32(const mk_u8 *b)
{
	return (mk_u32)b[0] << 24 | (mk_u32)b[1] << 16 | (mk_u32)b[2] << 8 | b[3];
}

static void
stream(struct msg *m, mk_u32 seed, unsigned from, unsigned n)
{
	while (n--)
		u8(m, mk_pattern(seed, from++));
}

static void
begin(struct msg *m, unsigned tag, mk_u32 code)
{
	m->len = 0;
	u16(m, tag);
	u32(m, 0);
	u32(m, code);
}

static struct msg *
end(struct msg *m)
{
	unsigned len = m->len;

	m->len = 2;
	u32(m, len);
	m->len = len;
	return m;
}

static mk_u32
crc(const mk_u8 *p, unsigned n)
{
	mk_u32 c = 0xFFFFFFFF;
	int k;

	while (n--)
		for (c ^= *p++, k = 0; k < 8; k++)
			c = c >> 1 ^ (c & 1 ? 0xEDB88320U : 0);
	return ~c;
}

static const char *
hex(const mk_u8 *p, unsigned n)
{
	static char text[2 * 32 + 1];
	unsigned i;

	for (i = 0; i < n && i < 32; i++) {
		text[2 * i] = "0123456789abcdef"[p[i] >> 4];
		text[2 * i + 1] = "0123456789abcdef"[p[i] & 15];
	}
	text[2 * i] = 0;
	return text;
}

/* ---- commands ------------------------------------------------------------------------ */

/* Run cmd. The driver's status, with the response in rsp. */
static unsigned
transmit(unsigned long limit)
{
	mk_u64 stop = mk_ticks + MS;
	unsigned long actual;
	unsigned st;

	memset(rsp.b, 0xEE, SIZE);
	memcpy(rsp.b, cmd.b, cmd.len);
	rsp.len = 0;
	if (mk_gio_start(0, 0, TPM_GIO_OP_TRANSMIT, limit, rsp.b, SIZE) != 0)
		return MK_GIO_FAILED;
	while (!mk_gio_done(0, 0, &st, &actual)) {
		if (mk_ticks > stop)
			return MK_GIO_TIMEOUT;
		mk_udi_run(1);
	}
	if (st == UDI_OK)
		rsp.len = (unsigned)actual;
	return st;
}

/* The same, if all is well up to the TPM's own result, which is returned. */
#define NO_RESPONSE 0xFFFFFFFFU
static mk_u32
run(void)
{
	unsigned st = transmit(0);

	if (st != UDI_OK) {
		mk_printf("tpm: status %x\n", st);
		return NO_RESPONSE;
	}
	if (rsp.len < TPM_GIO_HEADER || be32(rsp.b + 2) != rsp.len) {
		mk_printf("tpm: response of %u bytes, header %s\n", rsp.len,
			  hex(rsp.b, TPM_GIO_HEADER));
		return NO_RESPONSE;
	}
	return be32(rsp.b + 6);
}

static void
get_random(unsigned n)
{
	begin(&cmd, tpm12 ? 0x00C1 : 0x8001, tpm12 ? 0x46 : 0x17B);
	if (tpm12)
		u32(&cmd, n);
	else
		u16(&cmd, n);
	end(&cmd);
}
#define RANDOM_AT (TPM_GIO_HEADER + (tpm12 ? 4 : 2))

/* A digest of n bytes of a test stream, by the TPM. 0 if it fails. */
static const mk_u8 *
hash(mk_u32 seed, unsigned n)
{
	unsigned whole = n & ~63U;

	if (!tpm12) {
		begin(&cmd, 0x8001, 0x17D);
		u16(&cmd, n);
		stream(&cmd, seed, 0, n);
		u16(&cmd, ALG_SHA256);
		u32(&cmd, RH_NULL);
		end(&cmd);
		return run() == 0 && rsp.b[11] == digest_size ? rsp.b + 12 : 0;
	}
	begin(&cmd, 0x00C1, 0xA0);			/* TPM_SHA1Start */
	end(&cmd);
	if (run() != 0)
		return 0;
	if (whole) {
		begin(&cmd, 0x00C1, 0xA1);		/* TPM_SHA1Update */
		u32(&cmd, whole);
		stream(&cmd, seed, 0, whole);
		end(&cmd);
		if (run() != 0)
			return 0;
	}
	begin(&cmd, 0x00C1, 0xA2);			/* TPM_SHA1Complete */
	u32(&cmd, n - whole);
	stream(&cmd, seed, whole, n - whole);
	end(&cmd);
	return run() == 0 && rsp.len == 30 ? rsp.b + 10 : 0;
}

static const mk_u8 *
pcr_read(void)
{
	begin(&cmd, tpm12 ? 0x00C1 : 0x8001, tpm12 ? 0x15 : 0x17E);
	if (tpm12) {
		u32(&cmd, 16);
	} else {
		u32(&cmd, 1);				/* one bank */
		u16(&cmd, ALG_SHA256);
		u8(&cmd, 3);				/* a bit for each PCR */
		u8(&cmd, 0);
		u8(&cmd, 0);
		u8(&cmd, 1);
	}
	end(&cmd);
	if (run() != 0 || rsp.len != (tpm12 ? 30U : 62U))
		return 0;
	return rsp.b + rsp.len - digest_size;
}

static mk_u32
pcr_extend(mk_u32 seed)
{
	begin(&cmd, tpm12 ? 0x00C1 : 0x8002, tpm12 ? 0x14 : 0x182);
	u32(&cmd, 16);
	if (!tpm12) {
		u32(&cmd, 9);				/* an empty password */
		u32(&cmd, 0x40000009);
		u16(&cmd, 0);
		u8(&cmd, 0);
		u16(&cmd, 0);
		u32(&cmd, 1);				/* one digest */
		u16(&cmd, ALG_SHA256);
	}
	stream(&cmd, seed, 0, digest_size);
	end(&cmd);
	return run();
}

/* ---- the host ------------------------------------------------------------------------------ */

/* 1 if the host agrees. It says what is wrong. */
static int
host(const char *request)
{
	char reply[200];

	if (!mk_host(request, reply, sizeof reply))
		return 0;
	return strlen(reply) == 2 && memcmp(reply, "ok", 2) == 0 ? 1 :
	       mk_fail("tpm: %s: %s", request, reply);
}

#define FORMAT(buf, ...) format(buf, sizeof buf, __VA_ARGS__)
static const char *
format(char *buf, unsigned long size, const char *fmt, ...)
{
	__builtin_va_list ap;

	__builtin_va_start(ap, fmt);
	mk_vsnprintf(buf, size, fmt, ap);
	__builtin_va_end(ap);
	return buf;
}

/* What the guest sent and got is what the software TPM got and sent. */
static int
same_on_wire(void)
{
	char text[100];

	return host(FORMAT(text, "wire %u:%08x %u:%08x", cmd.len, crc(cmd.b, cmd.len),
			   rsp.len, crc(rsp.b, rsp.len)));
}

/* The TPM's answer to the command in flight is with the host. */
static int
wait_held(void)
{
	char reply[100];
	int k;

	for (k = 0; k < 200; k++) {
		mk_udi_run(10);
		if (!mk_host("held", reply, sizeof reply))
			return 0;
		if (memcmp(reply, "ok", 3) == 0)
			return 1;
	}
	return mk_fail("tpm: no command reached the TPM");
}

/* ---- the checks, in order ---------------------------------------------------------------------- */

static int
startup(void)
{
	mk_u32 early = tpm12 ? RC1_POSTINIT : RC2_INITIALIZE, rc[2];
	int k;

	/* Before its startup a TPM refuses to work, and after it another one. */
	get_random(4);
	rc[0] = run();
	begin(&cmd, tpm12 ? 0x00C1 : 0x8001, tpm12 ? 0x99 : 0x144);
	u16(&cmd, tpm12 ? 1 : 0);			/* clear */
	end(&cmd);
	rc[1] = run();
	for (k = 0; k < 2; k++)
		if (rc[k] != (k == tpm->firmware ? early : 0))
			return mk_fail("tpm: %s: result %x", k ? "startup" : "before startup",
				       rc[k]);
	begin(&cmd, tpm12 ? 0x00C1 : 0x8001, tpm12 ? 0x50 : 0x143);
	if (!tpm12)
		u8(&cmd, 1);				/* everything */
	end(&cmd);
	rc[0] = run();
	return rc[0] == 0 ? mk_pass("tpm: started by the %s, full self test",
				    tpm->firmware ? "firmware" : "guest") :
	       mk_fail("tpm: self test: result %x", rc[0]);
}

static int
randoms(void)
{
	mk_u8 before[16];
	int k;

	memset(before, 0, sizeof before);
	for (k = 0; k < 3; k++) {
		get_random(16);
		if (run() != 0 || rsp.len != RANDOM_AT + 16U)
			return mk_fail("tpm: random numbers: %u bytes, result %x", rsp.len,
				       be32(rsp.b + 6));
		if (memcmp(before, rsp.b + RANDOM_AT, 16) == 0)
			return mk_fail("tpm: the same random numbers again");
		memcpy(before, rsp.b + RANDOM_AT, 16);
		if (!same_on_wire())
			return 0;
	}
	return mk_pass("tpm: random numbers");
}

static int
pcr(void)
{
	const mk_u8 *value;
	char text[120];
	int k;

	for (k = 0; k < 3; k++) {
		if (k) {
			if (pcr_extend(40 + (mk_u32)k) != 0)
				return mk_fail("tpm: PCR extend: result %x", be32(rsp.b + 6));
			if (!host(FORMAT(text, "extend %d", 40 + k)))
				return 0;
		}
		value = pcr_read();
		if (!value)
			return mk_fail("tpm: PCR read: %u bytes", rsp.len);
		if (!host(FORMAT(text, "pcr %s", hex(value, digest_size))))
			return 0;
	}
	return mk_pass("tpm: PCR 16 read and extended twice");
}

static int
digests(void)
{
	static const mk_u16 sizes[] = { 0, 1, 63, 64, 257, 1023, 1024 };
	const mk_u8 *value;
	char text[120];
	unsigned k;

	for (k = 0; k < sizeof sizes / sizeof sizes[0]; k++) {
		value = hash(50 + k, sizes[k]);
		if (!value)
			return mk_fail("tpm: digest of %u bytes", sizes[k]);
		if (!host(FORMAT(text, "digest %u %u %s", 50 + k, sizes[k],
				 hex(value, digest_size))))
			return 0;
	}
	return mk_pass("tpm: digests of up to 1024 bytes");
}

/* The longest response that needs no key. */
static int
long_response(void)
{
	if (tpm12) {
		get_random(1000);
	} else {
		begin(&cmd, 0x8001, 0x17A);		/* the supported commands */
		u32(&cmd, 2);
		u32(&cmd, 0x11F);
		u32(&cmd, 254);
		end(&cmd);
	}
	if (run() != 0 || rsp.len < 400)
		return mk_fail("tpm: long response: %u bytes, result %x", rsp.len,
			       be32(rsp.b + 6));
	return same_on_wire() && mk_pass("tpm: response of %s bytes", "more than 400");
}

static int
refusals(void)
{
	static const struct { mk_u32 op; unsigned long limit; mk_u32 header, size;
			      unsigned want; } bad[] = {
		{ TPM_GIO_OP_TRANSMIT, 0, 12, 0, UDI_STAT_NOT_UNDERSTOOD },
		{ TPM_GIO_OP_TRANSMIT, 0, 12, 9, UDI_STAT_NOT_UNDERSTOOD },
		{ TPM_GIO_OP_TRANSMIT, 0, 12, 11, UDI_STAT_NOT_UNDERSTOOD },
		{ TPM_GIO_OP_TRANSMIT, 0, 9, 12, UDI_STAT_NOT_UNDERSTOOD },
		{ TPM_GIO_OP_TRANSMIT, 0, 0, 12, UDI_STAT_NOT_UNDERSTOOD },
		{ TPM_GIO_OP_TRANSMIT, 0, 0xFFFFFFFF, 12, UDI_STAT_NOT_UNDERSTOOD },
		{ TPM_GIO_OP_TRANSMIT, 1UL << 32, 12, 12, UDI_STAT_NOT_UNDERSTOOD },
		{ UDI_GIO_OP_READ, 0, 12, 12, UDI_STAT_NOT_SUPPORTED },
		{ UDI_GIO_OP_WRITE, 0, 12, 12, UDI_STAT_NOT_SUPPORTED },
		{ UDI_GIO_OP_CUSTOM + 2, 0, 12, 0, UDI_STAT_NOT_SUPPORTED }
	};
	static struct msg big;
	unsigned long max = mk_gio_size(0);
	mk_u32 rc;
	unsigned k, st;

	if (!host("mark"))
		return 0;
	for (k = 0; k < sizeof bad / sizeof bad[0]; k++) {
		begin(&big, 0x8001, 0x17B);
		big.len = 2;
		u32(&big, bad[k].header);
		st = mk_gio(0, bad[k].op, bad[k].limit, big.b, bad[k].size, MS);
		if (st != bad[k].want)
			return mk_fail("tpm: bad request %u: status %x, not %x", k, st,
				       bad[k].want);
	}
	if (max < SIZE || max > 4096)
		return mk_fail("tpm: at most %lu bytes", max);
	/* Longer than the TPM takes. The memory after big is only read. */
	{
		static mk_u8 huge[4200];

		huge[4] = (mk_u8)((max + 1) >> 8);
		huge[5] = (mk_u8)(max + 1);
		st = mk_gio(0, TPM_GIO_OP_TRANSMIT, 0, huge, sizeof huge, MS);
		if (st != UDI_STAT_NOT_UNDERSTOOD)
			return mk_fail("tpm: command of %lu bytes: status %x", max + 1, st);
	}
	if (!host("stats 0 0"))
		return 0;
	/* What the TPM refuses is a good answer. */
	begin(&cmd, tpm12 ? 0x00C1 : 0x8001, 0xBAD);
	end(&cmd);
	rc = run();
	if (rc != (tpm12 ? RC1_BAD_ORDINAL : RC2_COMMAND_CODE) || rsp.len != TPM_GIO_HEADER)
		return mk_fail("tpm: unknown command: result %x", rc);
	return same_on_wire() &&
	       mk_pass("tpm: bad requests do not reach the TPM, a bad command does");
}

/* Requests in flight, in slots of their own. */
static struct msg flight[MK_GIO_SLOTS];

static int
launch(int slot, unsigned long limit)
{
	struct msg *m = &flight[slot];

	get_random(8 + (unsigned)slot);			/* tells the responses apart */
	memcpy(m->b, cmd.b, cmd.len);
	return mk_gio_start(0, slot, TPM_GIO_OP_TRANSMIT, limit, m->b, 100) == 0 ||
	       mk_fail("tpm: request %d not sent", slot);
}

/* The status of a request in flight, within ms. */
#define PENDING 0xFFFFFFF0U
static unsigned
landed(int slot, unsigned long ms)
{
	mk_u64 stop = mk_ticks + ms;
	unsigned long actual;
	unsigned st;

	while (!mk_gio_done(0, slot, &st, &actual)) {
		if (mk_ticks >= stop)
			return PENDING;
		mk_udi_run(1);
	}
	flight[slot].len = (unsigned)actual;
	return st;
}

static int
right(int slot)
{
	return flight[slot].len == RANDOM_AT + 8U + (unsigned)slot &&
	       be32(flight[slot].b + 6) == 0;
}

/* One request runs, TPM_GIO_QUEUE wait and the next one is turned away. */
static int
queue(void)
{
	unsigned st;
	int k;

	if (!host("arm hold"))
		return 0;
	for (k = 0; k < TPM_GIO_QUEUE + 2; k++)
		if (!launch(k, 0))
			return 0;
	st = landed(TPM_GIO_QUEUE + 1, MS);
	if (st != UDI_STAT_BUSY)
		return mk_fail("tpm: queue: last request: status %x", st);
	if (!wait_held())
		return 0;
	st = landed(0, 100);
	if (st != PENDING)
		return mk_fail("tpm: queue: status %x before the TPM's response", st);
	if (!host("release"))
		return 0;
	for (k = 0; k <= TPM_GIO_QUEUE; k++) {
		st = landed(k, MS);
		if (st != UDI_OK || !right(k))
			return mk_fail("tpm: queue: request %d: status %x, %u bytes", k, st,
				       flight[k].len);
	}
	return mk_pass("tpm: queue of %d requests", TPM_GIO_QUEUE + 1);
}

/* The TPM works after all that. */
static int
alive(const char *after)
{
	get_random(8);
	return run() == 0 || mk_fail("tpm: does not work after %s", after);
}

static int
cancel(void)
{
	unsigned st, want = tpm12 ? UDI_STAT_ABORTED : UDI_OK;

	/* With nothing to cancel it does nothing. */
	if (mk_gio(0, TPM_GIO_OP_CANCEL, 0, 0, 0, MS) != UDI_OK || !alive("an idle cancel"))
		return 0;
	if (!host("mark") || !host("arm cancel") || !launch(0, 0) || !launch(1, 0) ||
	    !wait_held())
		return 0;
	st = mk_gio_start(0, 2, TPM_GIO_OP_CANCEL, 0, 0, 0) == 0 ? landed(2, MS) : ~0U;
	if (st != UDI_OK)
		return mk_fail("tpm: cancel: status %x", st);
	st = landed(0, 5000);
	if (st != want || (!tpm12 && be32(flight[0].b + 6) != RC2_CANCELED))
		return mk_fail("tpm: cancelled command: status %x, result %x", st,
			       be32(flight[0].b + 6));
	st = landed(1, MS);
	if (st != UDI_OK || !right(1))
		return mk_fail("tpm: command after a cancelled one: status %x", st);
	return host("stats 2 1") && mk_pass("tpm: command cancelled, the next one not");
}

static int
time_limit(void)
{
	mk_u64 start = mk_ticks;
	unsigned st;

	if (!host("arm cancel"))
		return 0;
	start = mk_ticks;
	get_random(8);
	st = transmit(300);
	start = mk_ticks - start;
	if (st != UDI_STAT_TIMEOUT || start < 290)
		return mk_fail("tpm: time limit: status %x after %lu ms", st, start);
	return alive("a timeout") && mk_pass("tpm: time limit of 300 ms kept");
}

/* A TPM that ignores the cancellation. */
static int
hanging(void)
{
	mk_u64 start = mk_ticks;
	unsigned st[2];

	if (!host("arm hold") || !launch(0, 200) || !launch(1, 0))
		return 0;
	st[0] = landed(0, 10000);
	st[1] = landed(1, 10000);
	start = mk_ticks - start;
	if (st[0] != UDI_STAT_TIMEOUT || st[1] != UDI_STAT_HW_PROBLEM || start < 2200)
		return mk_fail("tpm: hanging: status %x and %x after %lu ms", st[0], st[1],
			       start);
	return host("release") && alive("hanging") &&
	       mk_pass("tpm: a hanging TPM is given up and works again later");
}

static int
interrupts(void)
{
	mk_u64 n = mk_irq_count(tpm->line) - first_irqs;

	/* one for each command */
	return n > 30 ? mk_pass("tpm: %lu interrupts on line %d", n, tpm->line) :
	       mk_fail("tpm: only %lu interrupts on line %d", n, tpm->line);
}

static int
quiet(void)
{
	volatile mk_u32 *r = (volatile mk_u32 *)tpm->base;

	/* TPM_LOC_STATE.locAssigned and TPM_CRB_CTRL_START, or
	 * TPM_ACCESS.activeLocality and TPM_INT_ENABLE */
	return tpm->crb ? !(r[0] & 2) && !(r[0x4C / 4] & 1) :
	       !(r[0] & 0x20) && !(r[8 / 4] & 0x80000001U);
}

static int
unbind(void)
{
	unsigned long heap = mk_udi_heap_used();
	unsigned st;
	int k;

	if (!host("mark") || !host("arm cancel"))
		return 0;
	for (k = 0; k < 3; k++)
		if (!launch(k, 0))
			return 0;
	if (!wait_held())
		return 0;
	if (!mk_unbind(tpm->driver, MS))
		return mk_fail("tpm: unbind did not finish");
	for (k = 0; k < 3; k++) {
		st = landed(k, 0);
		if (st != UDI_STAT_TERMINATED)
			return mk_fail("tpm: unbind: request %d: status %x", k, st);
	}
	if (mk_bound(tpm->driver) || mk_bound("giomap") || !quiet() ||
	    mk_udi_heap_used() + 4096 > heap)
		return mk_fail("tpm: unbind: %d bound, registers %s, heap %lu -> %lu",
			       mk_bound(tpm->driver), quiet() ? "quiet" : "not quiet", heap,
			       mk_udi_heap_used());
	return host("stats 1 1") &&
	       mk_pass("tpm: unbound during a command, 3 requests terminated");
}

void
tpm_test(const struct tpm_test *p)
{
	const char *variant = mk_variant();

	tpm = p;
	tpm12 = memcmp(variant, "tpm12", 6) == 0;
	digest_size = tpm12 ? 20 : 32;
	mk_udi_report();
	(void)mk_mmio_map(p->base, 0x1000);
	first_irqs = p->line ? mk_irq_count(p->line) : 0;
	if (mk_gio_units() != 1) {
		mk_fail("tpm: %d units", mk_gio_units());
		return;
	}
	if (memcmp(variant, "altered", 8) == 0) {
		/* The TPM's answer has a wrong bit on its way to the guest. */
		if (startup() && host("arm flip 50"))
			(void)pcr();
		return;
	}
	if (startup() && randoms() && pcr() && digests() && long_response() &&
	    refusals() && queue() && cancel() && time_limit() && hanging() && unbind() &&
	    host("end") && p->line)
		(void)interrupts();
}
