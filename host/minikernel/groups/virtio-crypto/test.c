/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* QEMU's virtio-crypto-pci with its built-in backend, through udi_viocrypto
 * and the shared GIO client. drive.py compares results in guest memory with
 * openssl's, reads the backend's counters and holds requests back in it. */
#define UDI_VERSION	0x101
#define UDI_GIO_VERSION	0x101
#include <udi.h>
#include "group.h"
#include "mk_udi.h"
#include "mk_gio.h"
#include "viocrypto_gio.h"

#define MS	5000UL
#define IV	VIOCRYPTO_BLOCK
#define MAX	VIOCRYPTO_MAX_DATA
#define PIECES	3			/* of the long message */

static const mk_pci_dev_t *dev;
static mk_u8 msg[IV + MAX + IV];	/* one request */
static mk_u8 whole[PIECES * MAX];	/* the long message */
static mk_u8 many[MK_GIO_SLOTS][IV + MAX];
static mk_u32 n_enc, n_enc_bytes, n_dec, n_dec_bytes;

/* mk_host() with a format */
static int __attribute__((format(printf, 1, 2)))
host(const char *fmt, ...)
{
	__builtin_va_list ap;
	char text[80];

	__builtin_va_start(ap, fmt);
	mk_vsnprintf(text, sizeof text, fmt, ap);
	__builtin_va_end(ap);
	return mk_host(text, 0, 0);
}

/* ---- requests -------------------------------------------------------------------- */

static void
put32(mk_u8 *p, mk_u32 v)
{
	int i;

	for (i = 0; i < 4; i++)
		p[i] = (mk_u8)(v >> 8 * i);
}

static mk_u32
get32(const mk_u8 *p)
{
	return p[0] | (mk_u32)p[1] << 8 | (mk_u32)p[2] << 16 | (mk_u32)p[3] << 24;
}

static void
fill(mk_u8 *p, mk_u32 seed, unsigned len)
{
	unsigned i;

	for (i = 0; i < len; i++)
		p[i] = mk_pattern(seed, i);
}

/* Wait for the answer in a slot: its UDI status, or MK_GIO_TIMEOUT. */
static unsigned
answer(int slot, unsigned long ms, unsigned long *actual)
{
	mk_u64 end = mk_ticks + ms;
	unsigned st;

	while (!mk_gio_done(0, slot, &st, actual)) {
		if (mk_ticks > end)
			return MK_GIO_TIMEOUT;
		mk_udi_run(1);
	}
	return st;
}

/* A request for a session, in the buffer that it leaves the handle in. */
static unsigned
open_request(mk_u8 *b, unsigned decrypt, const mk_u8 *key, unsigned key_len)
{
	put32(b, VIOCRYPTO_AES_CBC);
	put32(b + 4, decrypt ? VIOCRYPTO_DECRYPT : VIOCRYPTO_ENCRYPT);
	memcpy(b + VIOCRYPTO_OPEN_KEY, key, key_len);
	return VIOCRYPTO_OPEN_KEY + key_len;
}

/* The handle, or 0 with the status in *st. */
static mk_u32
open_session(unsigned decrypt, const mk_u8 *key, unsigned key_len, unsigned *st)
{
	static mk_u8 b[64];
	unsigned long actual = 0;
	unsigned n = open_request(b, decrypt, key, key_len);

	*st = MK_GIO_FAILED;
	if (mk_gio_start(0, 0, VIOCRYPTO_OP_OPEN, 0, b, n) != 0)
		return 0;
	*st = answer(0, MS, &actual);
	return *st == UDI_OK && actual == 4 ? get32(b) : 0;
}

static unsigned
close_session(mk_u32 handle)
{
	return mk_gio(0, VIOCRYPTO_OP_CLOSE, handle, 0, 0, MS);
}

/* Run the IV and the n bytes after it through a session. */
static unsigned
crypt(mk_u32 handle, unsigned decrypt, mk_u8 *iv_data, unsigned n)
{
	unsigned st = mk_gio(0, VIOCRYPTO_OP_CRYPT, handle, iv_data, IV + n, MS);

	if (st == UDI_OK && decrypt)
		n_dec++, n_dec_bytes += n;
	else if (st == UDI_OK)
		n_enc++, n_enc_bytes += n;
	return st;
}

/* The number of sessions the driver has, or 99. */
static mk_u32
sessions(void)
{
	mk_u8 b[VIOCRYPTO_INFO_SIZE];

	if (mk_gio(0, VIOCRYPTO_OP_INFO, 0, b, sizeof b, MS) != UDI_OK)
		return 99;
	return get32(b + 12);
}

/* ---- NIST SP 800-38A, F.2: CBC with AES-128, -192 and -256 --------------------------- */

static const mk_u8 nist_key[3][32] = {
	{ 0x2b, 0x7e, 0x15, 0x16, 0x28, 0xae, 0xd2, 0xa6,
	  0xab, 0xf7, 0x15, 0x88, 0x09, 0xcf, 0x4f, 0x3c },
	{ 0x8e, 0x73, 0xb0, 0xf7, 0xda, 0x0e, 0x64, 0x52,
	  0xc8, 0x10, 0xf3, 0x2b, 0x80, 0x90, 0x79, 0xe5,
	  0x62, 0xf8, 0xea, 0xd2, 0x52, 0x2c, 0x6b, 0x7b },
	{ 0x60, 0x3d, 0xeb, 0x10, 0x15, 0xca, 0x71, 0xbe,
	  0x2b, 0x73, 0xae, 0xf0, 0x85, 0x7d, 0x77, 0x81,
	  0x1f, 0x35, 0x2c, 0x07, 0x3b, 0x61, 0x08, 0xd7,
	  0x2d, 0x98, 0x10, 0xa3, 0x09, 0x14, 0xdf, 0xf4 }
};
static const mk_u8 nist_plain[64] = {
	0x6b, 0xc1, 0xbe, 0xe2, 0x2e, 0x40, 0x9f, 0x96,
	0xe9, 0x3d, 0x7e, 0x11, 0x73, 0x93, 0x17, 0x2a,
	0xae, 0x2d, 0x8a, 0x57, 0x1e, 0x03, 0xac, 0x9c,
	0x9e, 0xb7, 0x6f, 0xac, 0x45, 0xaf, 0x8e, 0x51,
	0x30, 0xc8, 0x1c, 0x46, 0xa3, 0x5c, 0xe4, 0x11,
	0xe5, 0xfb, 0xc1, 0x19, 0x1a, 0x0a, 0x52, 0xef,
	0xf6, 0x9f, 0x24, 0x45, 0xdf, 0x4f, 0x9b, 0x17,
	0xad, 0x2b, 0x41, 0x7b, 0xe6, 0x6c, 0x37, 0x10
};
static const mk_u8 nist_cipher[3][64] = {
	{ 0x76, 0x49, 0xab, 0xac, 0x81, 0x19, 0xb2, 0x46,
	  0xce, 0xe9, 0x8e, 0x9b, 0x12, 0xe9, 0x19, 0x7d,
	  0x50, 0x86, 0xcb, 0x9b, 0x50, 0x72, 0x19, 0xee,
	  0x95, 0xdb, 0x11, 0x3a, 0x91, 0x76, 0x78, 0xb2,
	  0x73, 0xbe, 0xd6, 0xb8, 0xe3, 0xc1, 0x74, 0x3b,
	  0x71, 0x16, 0xe6, 0x9e, 0x22, 0x22, 0x95, 0x16,
	  0x3f, 0xf1, 0xca, 0xa1, 0x68, 0x1f, 0xac, 0x09,
	  0x12, 0x0e, 0xca, 0x30, 0x75, 0x86, 0xe1, 0xa7 },
	{ 0x4f, 0x02, 0x1d, 0xb2, 0x43, 0xbc, 0x63, 0x3d,
	  0x71, 0x78, 0x18, 0x3a, 0x9f, 0xa0, 0x71, 0xe8,
	  0xb4, 0xd9, 0xad, 0xa9, 0xad, 0x7d, 0xed, 0xf4,
	  0xe5, 0xe7, 0x38, 0x76, 0x3f, 0x69, 0x14, 0x5a,
	  0x57, 0x1b, 0x24, 0x20, 0x12, 0xfb, 0x7a, 0xe0,
	  0x7f, 0xa9, 0xba, 0xac, 0x3d, 0xf1, 0x02, 0xe0,
	  0x08, 0xb0, 0xe2, 0x79, 0x88, 0x59, 0x88, 0x81,
	  0xd9, 0x20, 0xa9, 0xe6, 0x4f, 0x56, 0x15, 0xcd },
	{ 0xf5, 0x8c, 0x4c, 0x04, 0xd6, 0xe5, 0xf1, 0xba,
	  0x77, 0x9e, 0xab, 0xfb, 0x5f, 0x7b, 0xfb, 0xd6,
	  0x9c, 0xfc, 0x4e, 0x96, 0x7e, 0xdb, 0x80, 0x8d,
	  0x67, 0x9f, 0x77, 0x7b, 0xc6, 0x70, 0x2c, 0x7d,
	  0x39, 0xf2, 0x33, 0x69, 0xa9, 0xd9, 0xba, 0xcf,
	  0xa5, 0x30, 0xe2, 0x63, 0x04, 0x23, 0x14, 0x61,
	  0xb2, 0xeb, 0x05, 0xe2, 0xc3, 0x9b, 0xe9, 0xfc,
	  0xda, 0x6c, 0x19, 0x07, 0x8c, 0x6a, 0x9d, 0x1b }
};

static int
nist(int k, unsigned decrypt)
{
	const mk_u8 *want = decrypt ? nist_plain : nist_cipher[k];
	const char *what = decrypt ? "decryption" : "encryption";
	unsigned bits = 128 + 64 * k, st, i;
	mk_u8 key[32];
	mk_u32 h;

	memcpy(key, nist_key[k], sizeof key);
	if (mk_variant()[0] == 'c')		/* corrupt: this must be noticed */
		key[0] ^= 1;
	h = open_session(decrypt, key, bits / 8, &st);
	if (h == 0)
		return mk_fail("AES-%u-CBC %s: no session, status %x", bits, what, st);
	for (i = 0; i < IV; i++)
		msg[i] = (mk_u8)i;
	memcpy(msg + IV, decrypt ? nist_cipher[k] : nist_plain, 64);
	st = crypt(h, decrypt, msg, 64);
	if (st != UDI_OK)
		return mk_fail("AES-%u-CBC %s: status %x", bits, what, st);
	for (i = 0; i < 64; i++)
		if (msg[IV + i] != want[i])
			return mk_fail("AES-%u-CBC %s: byte %u is %02x, not %02x", bits, what,
				       i, msg[IV + i], want[i]);
	for (i = 0; i < IV; i++)
		if (msg[i] != i)
			return mk_fail("AES-%u-CBC %s changed the IV", bits, what);
	st = close_session(h);
	return st == UDI_OK || mk_fail("AES-%u-CBC %s: close: status %x", bits, what, st);
}

/* ---- the checks, in order -------------------------------------------------------------- */

static int
information(void)
{
	mk_u8 b[VIOCRYPTO_INFO_SIZE];
	unsigned st = mk_gio(0, VIOCRYPTO_OP_INFO, 0, b, sizeof b, MS);

	if (st != UDI_OK || get32(b) != VIOCRYPTO_GIO_VERSION ||
	    get32(b + 4) != 1U << VIOCRYPTO_AES_CBC || get32(b + 8) != MAX || get32(b + 12) != 0)
		return mk_fail("crypto info: status %x, %x %x %u %u", st, get32(b), get32(b + 4),
			       get32(b + 8), get32(b + 12));
	return mk_pass("crypto info: AES-CBC, up to %u bytes a request", MAX);
}

static int
vectors(void)
{
	int k;

	for (k = 0; k < 3; k++)
		if (!nist(k, 0) || !nist(k, 1))
			return 0;
	return host("counted %u %u %u %u", n_enc, n_enc_bytes, n_dec, n_dec_bytes) &&
	       mk_pass("crypto: NIST SP 800-38A vectors F.2.1 to F.2.6");
}

static int
compare(unsigned decrypt, unsigned key_len, mk_u32 seed, unsigned size, const mk_u8 *at)
{
	return host("compare %s %u %u %u %lx", decrypt ? "decrypt" : "encrypt", key_len, seed,
		    size, (unsigned long)at);
}

/* Lengths around the page size, each key length, both directions. The input
 * is a pattern in either case, so decryption does not rely on encryption. */
static int
lengths(void)
{
	static const mk_u16 size[] = { 16, 4080, 4096, 4112, 12304, MAX };
	unsigned decrypt, key_len, k, st, i;
	mk_u32 seed = 100, h;
	mk_u8 key[32];

	for (decrypt = 0; decrypt < 2; decrypt++)
		for (key_len = 16; key_len <= 32; key_len += 8) {
			/* one session for all lengths: each request has its own IV */
			fill(key, seed, key_len);
			h = open_session(decrypt, key, key_len, &st);
			for (k = 0; h != 0 && k < sizeof size / sizeof size[0]; k++) {
				memset(msg, 0xA5, sizeof msg);
				fill(msg, seed + 1, IV);
				fill(msg + IV, seed + 2, size[k]);
				st = crypt(h, decrypt, msg, size[k]);
				if (st != UDI_OK)
					break;
				for (i = IV + size[k]; i < sizeof msg; i++)
					if (msg[i] != 0xA5)
						return mk_fail("crypto: wrote past %u bytes", size[k]);
				if (!compare(decrypt, key_len, seed, size[k], msg + IV))
					return 0;
			}
			if (h == 0 || st != UDI_OK || (st = close_session(h)) != UDI_OK)
				return mk_fail("crypto: %u-byte key, length %u: status %x",
					       key_len, k, st);
			seed += 3;
		}
	return mk_pass("crypto: 16 to %u bytes, 3 key lengths, both directions", MAX);
}

/* A message of several requests: the last block is the next one's IV. */
static int
chain(void)
{
	mk_u8 key[32];
	unsigned st = 0, i;
	mk_u32 h;

	fill(key, 200, 32);
	fill(msg, 201, IV);
	fill(whole, 202, sizeof whole);
	h = open_session(0, key, 32, &st);
	if (h == 0)
		return mk_fail("crypto message: no session, status %x", st);
	for (i = 0; i < PIECES; i++) {
		memcpy(msg + IV, whole + i * MAX, MAX);
		st = crypt(h, 0, msg, MAX);
		if (st != UDI_OK)
			return mk_fail("crypto message: part %u: status %x", i, st);
		memcpy(whole + i * MAX, msg + IV, MAX);
		memcpy(msg, msg + MAX, IV);
	}
	if (!compare(0, 32, 200, sizeof whole, whole))
		return 0;
	st = close_session(h);
	return st == UDI_OK ? mk_pass("crypto message of %lu bytes in %u requests",
				      (unsigned long)sizeof whole, PIECES) :
	       mk_fail("crypto message: close: status %x", st);
}

/* Twelve requests at once, encrypting and decrypting with different keys. They
 * are as long as possible, so four of them need all the descriptors they can. */
static int
parallel(void)
{
	mk_u32 h[4], bad;
	mk_u8 key[4][16];
	mk_u64 irqs = mk_irq_count(dev->irq), start;
	unsigned st, i, k;

	for (k = 0; k < 4; k++) {
		fill(key[k / 2 * 2], 300 + k / 2, 16);
		h[k] = open_session(k & 1, key[k / 2 * 2], 16, &st);
		if (h[k] == 0)
			return mk_fail("crypto parallel: session %u: status %x", k, st);
	}
	for (i = 0; i < MK_GIO_SLOTS; i++)
		fill(many[i], 310 + i, sizeof many[i]);
	for (k = 0; k < 2; k++) {		/* encrypt all, then decrypt all */
		for (i = 0; i < MK_GIO_SLOTS; i++)
			if (mk_gio_start(0, i, VIOCRYPTO_OP_CRYPT, h[(i & 1) * 2 + k], many[i],
					 IV + MAX) != 0)
				return mk_fail("crypto parallel: request %u not sent", i);
		for (i = 0; i < MK_GIO_SLOTS; i++) {
			st = answer(i, MS, 0);
			if (st != UDI_OK)
				return mk_fail("crypto parallel: request %u: status %x", i, st);
		}
		for (bad = 0, i = 0; i < MK_GIO_SLOTS; i++)
			bad += mk_pattern(310 + i, IV) == many[i][IV] &&
			       mk_pattern(310 + i, IV + MAX - 1) == many[i][IV + MAX - 1];
		if (bad != (k ? MK_GIO_SLOTS : 0U))
			return mk_fail("crypto parallel: pass %u: %u buffers are plain", k, bad);
	}
	for (i = 0; i < MK_GIO_SLOTS; i++)
		for (k = 0; k < sizeof many[i]; k++)
			if (many[i][k] != mk_pattern(310 + i, k))
				return mk_fail("crypto parallel: request %u, byte %u is wrong", i, k);
	n_enc += MK_GIO_SLOTS, n_enc_bytes += MK_GIO_SLOTS * MAX;
	n_dec += MK_GIO_SLOTS, n_dec_bytes += MK_GIO_SLOTS * MAX;
	for (k = 0; k < 4; k++)
		if ((st = close_session(h[k])) != UDI_OK)
			return mk_fail("crypto parallel: close %u: status %x", k, st);
	if (mk_irq_count(dev->irq) == irqs)
		return mk_fail("crypto parallel: no interrupt on line %d", dev->irq);

	/* One after the other, each request needs its own interrupt. The
	 * driver's timer would take half a second. */
	fill(msg, 1, IV + 16);
	h[0] = open_session(0, key[0], 16, &st);
	irqs = mk_irq_count(dev->irq);
	start = mk_ticks;
	for (i = 0; i < 20; i++)
		if ((st = crypt(h[0], 0, msg, 16)) != UDI_OK)
			return mk_fail("crypto sequence: request %u: status %x", i, st);
	irqs = mk_irq_count(dev->irq) - irqs;
	if (irqs < 20 || mk_ticks - start > 5000 || close_session(h[0]) != UDI_OK)
		return mk_fail("crypto sequence: %lu interrupts for 20 requests in %lu ms", irqs,
			       mk_ticks - start);
	return mk_pass("crypto: 24 requests, 12 at a time, then 20 with an interrupt each");
}

static int
refusals(void)
{
	static const mk_u8 key[33];
	static const struct { mk_u32 cipher, direction, key_len, want; } bad_open[] = {
		{ 2, 1, 16, UDI_STAT_NOT_SUPPORTED },		/* AES-ECB */
		{ 3, 0, 16, UDI_STAT_NOT_SUPPORTED },
		{ 3, 3, 16, UDI_STAT_NOT_SUPPORTED },
		{ 3, 1, 0, UDI_STAT_NOT_SUPPORTED },
		{ 3, 1, 15, UDI_STAT_NOT_SUPPORTED },
		{ 3, 1, 33, UDI_STAT_NOT_SUPPORTED }
	};
	struct { unsigned op; unsigned long at, len; unsigned want; } bad[] = {
		{ VIOCRYPTO_OP_CRYPT, 0, 32, UDI_STAT_INVALID_STATE },
		{ VIOCRYPTO_OP_CRYPT, 1, 32, UDI_STAT_INVALID_STATE },	/* + the handle */
		{ VIOCRYPTO_OP_CRYPT, 0xFFFF, 32, UDI_STAT_INVALID_STATE },
		{ VIOCRYPTO_OP_CRYPT, 2, 32, UDI_STAT_NOT_UNDERSTOOD },	/* + 2^32 */
		{ VIOCRYPTO_OP_CRYPT, 3, 0, UDI_STAT_NOT_UNDERSTOOD },	/* the handle */
		{ VIOCRYPTO_OP_CRYPT, 3, 16, UDI_STAT_NOT_UNDERSTOOD },
		{ VIOCRYPTO_OP_CRYPT, 3, 33, UDI_STAT_NOT_UNDERSTOOD },
		{ VIOCRYPTO_OP_CRYPT, 3, IV + MAX + 16, UDI_STAT_NOT_UNDERSTOOD },
		{ VIOCRYPTO_OP_CLOSE, 0, 0, UDI_STAT_INVALID_STATE },
		{ VIOCRYPTO_OP_OPEN, 0, 7, UDI_STAT_NOT_UNDERSTOOD },
		{ VIOCRYPTO_OP_INFO, 0, 15, UDI_STAT_NOT_UNDERSTOOD },
		{ UDI_GIO_OP_READ, 0, 16, UDI_STAT_NOT_SUPPORTED },
		{ UDI_GIO_OP_WRITE, 0, 16, UDI_STAT_NOT_SUPPORTED },
		{ UDI_GIO_OP_CUSTOM + 9, 0, 0, UDI_STAT_NOT_SUPPORTED }
	};
	mk_u8 b[64];
	unsigned k, st;
	mk_u32 h, h2;

	for (k = 0; k < sizeof bad_open / sizeof bad_open[0]; k++) {
		(void)open_request(b, 0, key, bad_open[k].key_len);
		put32(b, bad_open[k].cipher);
		put32(b + 4, bad_open[k].direction);
		st = mk_gio(0, VIOCRYPTO_OP_OPEN, 0, b, VIOCRYPTO_OPEN_KEY + bad_open[k].key_len, MS);
		if (st != bad_open[k].want)
			return mk_fail("crypto refusal of session %u: status %x", k, st);
	}
	h = open_session(0, key, 16, &st);
	if (h == 0)
		return mk_fail("crypto refusals: no session, status %x", st);
	bad[1].at = h + 1;
	bad[3].at = (1UL << 32) + h;
	for (k = 4; k <= 7; k++)
		bad[k].at = h;
	for (k = 0; k < sizeof bad / sizeof bad[0]; k++) {
		st = mk_gio(0, bad[k].op, bad[k].at, msg, bad[k].len, MS);
		if (st != bad[k].want)
			return mk_fail("crypto refusal %u: status %x, not %x", k, st, bad[k].want);
	}
	/* a handle ends with its session, also when the session's place is taken */
	if ((st = close_session(h)) != UDI_OK || (h2 = open_session(0, key, 16, &st)) == 0 ||
	    h2 == h || crypt(h, 0, msg, 16) != UDI_STAT_INVALID_STATE ||
	    close_session(h) != UDI_STAT_INVALID_STATE || crypt(h2, 0, msg, 16) != UDI_OK ||
	    close_session(h2) != UDI_OK || sessions() != 0)
		return mk_fail("crypto: stale handle %x, status %x, %u sessions", h, st, sessions());
	return mk_pass("crypto: bad sessions, lengths, operations and stale handles refused");
}

/* INTx off, so that the driver does not see the device's answers in between:
 * one OPEN runs, VIOCRYPTO_QUEUE wait and the others are turned away. Then
 * open sessions until there are no more. */
static int
limits(void)
{
	static mk_u8 b[MK_GIO_SLOTS][64];
	const unsigned room = 1 + VIOCRYPTO_QUEUE;
	mk_u32 cmd = mk_pci_read(dev->bdf, 4, 2), h[VIOCRYPTO_SESSIONS], extra;
	mk_u8 key[32];
	unsigned st, i, n;

	fill(key, 400, 32);
	mk_pci_write(dev->bdf, 4, 2, cmd | 0x400);
	for (i = 0; i < MK_GIO_SLOTS; i++) {
		n = open_request(b[i], 0, key, 32);
		if (mk_gio_start(0, i, VIOCRYPTO_OP_OPEN, 0, b[i], n) != 0)
			return mk_fail("crypto queue: request %u not sent", i);
	}
	for (i = room; i < MK_GIO_SLOTS; i++)
		if ((st = answer(i, 100, 0)) != UDI_STAT_BUSY)
			return mk_fail("crypto queue: request %u: status %x", i, st);
	mk_pci_write(dev->bdf, 4, 2, cmd);
	for (i = 0; i < room; i++) {
		if ((st = answer(i, MS, 0)) != UDI_OK)
			return mk_fail("crypto queue: request %u: status %x", i, st);
		h[i] = get32(b[i]);
	}
	for (; i < VIOCRYPTO_SESSIONS; i++)
		if ((h[i] = open_session(i & 1, key, 16, &st)) == 0)
			return mk_fail("crypto: session %u: status %x", i, st);
	extra = open_session(0, key, 16, &st);
	if (extra != 0 || st != UDI_STAT_RESOURCE_UNAVAIL || sessions() != VIOCRYPTO_SESSIONS)
		return mk_fail("crypto: one session too many: %x, status %x", extra, st);
	for (i = 0; i < VIOCRYPTO_SESSIONS; i++)
		if ((st = close_session(h[i])) != UDI_OK)
			return mk_fail("crypto: close of session %u: status %x", i, st);
	if (sessions() != 0)
		return mk_fail("crypto: %u sessions left", sessions());
	return mk_pass("crypto: queue of %u and %u sessions, no more", room, VIOCRYPTO_SESSIONS);
}

/* QEMU's backend has 256 sessions (MAX_NUM_SESSIONS). More than that, one
 * after the other, work only if CLOSE really ends them there. */
static int
reuse(void)
{
	enum { SESSIONS = 300 };
	mk_u8 key[32];
	unsigned st, i;
	mk_u32 h;

	fill(key, 410, 32);
	for (i = 0; i < SESSIONS; i++) {
		if ((h = open_session(i & 1, key, 32, &st)) == 0)
			return mk_fail("crypto: session %u in a row: status %x", i, st);
		if ((st = close_session(h)) != UDI_OK)
			return mk_fail("crypto: close %u in a row: status %x", i, st);
	}
	return mk_pass("crypto: %u sessions one after the other", SESSIONS);
}

/* With INTx off in the PCI command register, only the timer can tell. */
static int
no_interrupt(void)
{
	mk_u32 cmd = mk_pci_read(dev->bdf, 4, 2), h;
	mk_u64 irqs, start;
	mk_u8 key[16];
	unsigned st, st2;

	fill(key, 210, 16);
	fill(msg, 211, IV);
	fill(msg + IV, 212, 64);
	h = open_session(0, key, 16, &st);
	mk_udi_run(20);
	irqs = mk_irq_count(dev->irq);
	mk_pci_write(dev->bdf, 4, 2, cmd | 0x400);
	st = crypt(h, 0, msg, 64);
	irqs = mk_irq_count(dev->irq) - irqs;
	mk_pci_write(dev->bdf, 4, 2, cmd);
	if (h == 0 || st != UDI_OK || irqs != 0)
		return mk_fail("crypto without INTx: status %x, %lu interrupts", st, irqs);
	/* compare the next request with it, which has interrupts again */
	memcpy(whole, msg, IV + 64);
	fill(msg + IV, 212, 64);
	start = mk_ticks;		/* the timer would need a second for both */
	st = crypt(h, 0, msg, 64);
	st2 = close_session(h);
	if (st != UDI_OK || st2 != UDI_OK || mk_ticks - start > 900 ||
	    memcmp(whole, msg, IV + 64) != 0)
		return mk_fail("crypto with INTx again: status %x, %lu ms", st, mk_ticks - start);
	return mk_pass("crypto finishes without an interrupt, by the timer");
}

/* From here on the backend is told to hold requests back. The first one
 * still gets through and uses up what the throttle allows. */
static mk_u32 held_session;

static int
hold(int first, int n)
{
	mk_u8 key[16];
	unsigned st;
	int i;

	fill(key, 500, 16);
	if (held_session == 0 && (held_session = open_session(0, key, 16, &st)) == 0)
		return mk_fail("crypto hold: no session, status %x", st);
	fill(msg, 1, IV + 4096);
	if (!mk_host("hold", 0, 0))
		return 0;
	if ((st = crypt(held_session, 0, msg, 4096)) != UDI_OK)
		return mk_fail("crypto hold: the first request: status %x", st);
	for (i = first; i < first + n; i++) {
		fill(many[i], 510 + i, IV + 4096);
		if (mk_gio_start(0, i, VIOCRYPTO_OP_CRYPT, held_session, many[i],
				 IV + 4096) != 0)
			return mk_fail("crypto hold: request %d not sent", i);
	}
	mk_udi_run(300);
	for (i = first; i < first + n; i++)
		if (mk_gio_done(0, i, &st, 0))
			return mk_fail("crypto hold: request %d got through, status %x", i, st);
	return 1;
}

static int
timeout(void)
{
	mk_u64 start = mk_ticks;
	unsigned st, st2, i;

	/* slot 0 stays free for other requests */
	if (!hold(1, VIOCRYPTO_ACTIVE + 1))
		return 0;
	for (i = 1; i <= VIOCRYPTO_ACTIVE + 1; i++)
		if ((st = answer(i, 10000, 0)) != UDI_STAT_TIMEOUT)
			return mk_fail("crypto timeout: request %u: status %x", i, st);
	if (mk_ticks - start < 4500)
		return mk_fail("crypto timeout: after %lu ms", mk_ticks - start);
	/* the slots are the device's, but sessions still work */
	st = mk_gio(0, VIOCRYPTO_OP_CRYPT, held_session, msg, 32, MS);
	st2 = close_session(held_session);
	if (st != UDI_STAT_NOT_RESPONDING || st2 != UDI_STAT_BUSY || sessions() != 1)
		return mk_fail("crypto timeout: then status %x and %x, %u sessions", st, st2,
			       sessions());
	return mk_pass("crypto: %u requests time out, then the driver says so",
		       VIOCRYPTO_ACTIVE + 1);
}

static int
recovery(void)
{
	unsigned st;

	if (!mk_host("release", 0, 0))
		return 0;
	mk_udi_run(100);
	/* the device did run the ones it had, after their time */
	n_enc += VIOCRYPTO_ACTIVE, n_enc_bytes += VIOCRYPTO_ACTIVE * 4096;
	fill(msg, 501, IV);
	fill(msg + IV, 502, MAX);
	if ((st = crypt(held_session, 0, msg, MAX)) != UDI_OK)
		return mk_fail("crypto after timeouts: status %x", st);
	return compare(0, 16, 500, MAX, msg + IV) &&
	       host("counted %u %u %u %u", n_enc, n_enc_bytes, n_dec, n_dec_bytes) &&
	       mk_pass("crypto works again once the device has answered");
}

static int
unbind_ready(void)
{
	return mk_unbind_done();
}

/* n requests must have been returned because the client leaves. */
static int
terminated(int n)
{
	unsigned st;
	int i;

	for (i = 0; i < n; i++)
		if ((st = answer(i, 3000, 0)) != UDI_STAT_TERMINATED)
			return mk_fail("crypto unbind: request %d: status %x", i, st);
	return 1;
}

static mk_u8
device_status(void)
{
	const volatile mk_u8 *common = mk_mmio_map(dev->bar[4].base, 0x4000);

	return common[0x14];
}

/* Requests in the device, requests waiting and two sessions. */
static int
unbind(void)
{
	unsigned long heap = mk_udi_heap_used();
	mk_u8 key[16] = { 0 };
	mk_u8 before = device_status();
	unsigned st;

	if (open_session(1, key, 16, &st) == 0)
		return mk_fail("crypto unbind: no session, status %x", st);
	if (!hold(0, VIOCRYPTO_ACTIVE + 2))
		return 0;
	if (!mk_unbind_start("udi_viocrypto") || !terminated(VIOCRYPTO_ACTIVE + 2))
		return mk_fail("crypto unbind did not start");
	mk_pass("crypto unbind returns %u requests", VIOCRYPTO_ACTIVE + 2);
	mk_udi_run(1000);
	if (mk_unbind_done() || !(device_status() & 4))
		return mk_fail("crypto unbind did not wait for the device");
	if (!mk_host("release", 0, 0))
		return 0;
	if (!mk_wait(unbind_ready, 5000) || mk_bound("udi_viocrypto") || mk_bound("giomap"))
		return mk_fail("crypto unbind did not finish");
	if (!(before & 4) || device_status() != 0 ||
	    mk_udi_heap_used() + 37 * 4096 > heap)
		return mk_fail("crypto unbind: device status %x -> %x, heap %lu -> %lu", before,
			       device_status(), heap, mk_udi_heap_used());
	return mk_pass("crypto unbind waits for the device, resets it and frees its pages");
}

/* ---- variants ------------------------------------------------------------------------------ */

/* The device keeps three requests for longer than an unbind waits, and
 * completes them after its reset. */
static int
stuck(void)
{
	enum { BLOCKS = 256 };
	static mk_u8 *block[BLOCKS];
	unsigned long heap, after;
	mk_u64 start;
	unsigned i, k, bad;

	if (!hold(0, 3))
		return 0;
	heap = mk_udi_heap_used();
	start = mk_ticks;
	if (!mk_unbind_start("udi_viocrypto") || !terminated(3))
		return mk_fail("crypto unbind did not start");
	mk_pass("crypto unbind returns 3 requests");
	if (!mk_wait(unbind_ready, 20000) || mk_ticks - start < 7000)
		return mk_fail("crypto unbind: %lu ms", mk_ticks - start);
	after = mk_udi_heap_used();
	if (device_status() != 0 || after + 10 * 4096 > heap)
		return mk_fail("crypto unbind: device status %x, heap %lu -> %lu",
			       device_status(), heap, after);
	mk_pass("crypto unbind gives up after %lu ms", mk_ticks - start);

	/* Take the memory that the driver has freed, first of all. A late answer
	 * must not appear in it. */
	for (i = 0; i < BLOCKS && (block[i] = mk_heap_alloc(4096, 4096)) != 0; i++)
		memset(block[i], 0x5A, 4096);
	if (i != BLOCKS)
		return mk_fail("no memory for block %u", i);
	if (!mk_host("release", 0, 0))
		return 0;
	mk_udi_run(1000);	/* the driver's timer, too, must not run any more */
	for (bad = 0, i = 0; i < BLOCKS; i++) {
		for (k = 0; k < 4096; k++)
			bad += block[i][k] != 0x5A;
		mk_heap_free(block[i]);
	}
	return bad == 0 ? mk_pass("late answers did not touch free memory") :
	       mk_fail("late answers changed %u bytes of free memory", bad);
}

/* An impossible index in the available ring makes QEMU give up the device,
 * which announces that by a configuration interrupt. */
static int
broken(void)
{
	volatile mk_u8 *common = mk_mmio_map(dev->bar[4].base, 0x4000);
	volatile mk_u16 *avail;
	unsigned st, i;
	mk_u64 start;

	if (!hold(1, VIOCRYPTO_ACTIVE + 2))
		return 0;
	mk_pass("crypto device holds %u requests", VIOCRYPTO_ACTIVE);
	*(volatile mk_u16 *)(common + 0x16) = 0;		/* queue 0 */
	avail = (volatile mk_u16 *)(unsigned long)*(volatile mk_u32 *)(common + 0x28);
	avail[1] = (mk_u16)(avail[1] + 1000);
	start = mk_ticks;
	*(volatile mk_u16 *)(common + 0x3000 +
			     4 * *(volatile mk_u16 *)(common + 0x1E)) = 0;
	for (i = 1; i <= VIOCRYPTO_ACTIVE + 2; i++)
		if ((st = answer(i, 3000, 0)) != UDI_STAT_HW_PROBLEM)
			return mk_fail("crypto device failure: request %u: status %x", i, st);
	if (!(device_status() & 0x40) || mk_ticks - start > 3000)
		return mk_fail("crypto device failure: status %x after %lu ms", device_status(),
			       mk_ticks - start);
	mk_pass("crypto device failure returns %u requests", VIOCRYPTO_ACTIVE + 2);
	st = mk_gio(0, VIOCRYPTO_OP_CRYPT, held_session, msg, 32, MS);
	if (st != UDI_STAT_HW_PROBLEM || close_session(held_session) != UDI_STAT_HW_PROBLEM)
		return mk_fail("crypto after the failure: status %x", st);
	mk_pass("crypto requests are refused after the failure");
	if (!mk_unbind("udi_viocrypto", 5000) || device_status() != 0)
		return mk_fail("crypto unbind after the failure: status %x", device_status());
	return mk_host("release", 0, 0) && mk_pass("crypto unbind after the failure");
}

static void
test(void)
{
	const char *variant = mk_variant();

	mk_udi_report();
	dev = mk_pci_by_id(0x1af4, 0x1054, 0);
	if (!dev || mk_gio_units() != 1 || mk_gio_size(0) != 0) {
		mk_fail("crypto: %d unit(s) of %lu bytes", mk_gio_units(), mk_gio_size(0));
		return;
	}
	if (variant[0] == 's')
		(void)stuck();
	else if (variant[0] == 'b')
		(void)broken();
	else
		(void)(information() && vectors() && lengths() && chain() && parallel() &&
		       refusals() && limits() && reuse() && no_interrupt() && timeout() && recovery() &&
		       unbind());
	(void)mk_host("end", 0, 0);
}

MK_GROUP = { .name = "virtio-crypto", .test = test };
