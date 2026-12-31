/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * udi_xlnx_can on the two CAN controllers of xlnx-zcu102 and the two CAN FD
 * controllers of xlnx-versal-virt. Both controllers of a board are on one
 * emulated bus. In some cases the driver has both, in the others the test
 * works the second one through its registers.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <udi.h>
#include "qtest.h"
#include "mk_gio.h"
#include "../common/can/can_gio.h"
#include "xlnx_can.h"

#define DRIVER		"udi_xlnx_can"
#define MS		5000
#define CLOCK		24000000	/* QEMU's, for both */
#define RATE		500000
#define DATA_RATE	2000000
#define CTL		0		/* slots of the GIO client */
#define TX		1
#define TX_SLOTS	6
#define RX		8
#define RX_SLOTS	4

static bool fd_board(void) { return !strcmp(qt_case->board->name, "xlnx-versal-virt"); }

/* ---- registers ----------------------------------------------------------- */

static uint64_t base(int n) { return n ? 0xff070000 : 0xff060000; }
static uint32_t reg(int n, unsigned at) { return (uint32_t)qt_read(base(n) + at, 4, QT_LITTLE); }
static void set_reg(int n, unsigned at, uint32_t v) { qt_write(base(n) + at, 4, QT_LITTLE, v); }

/* ---- requests ------------------------------------------------------------- */

struct frame {
	uint8_t b[CAN_FD_FRAME_SIZE];
	unsigned size;
};

/* The GIO client's number of a controller. The host may bind them in any order. */
static int unit[2] = { 0, 1 };
static uint8_t in[2][RX_SLOTS][CAN_FD_FRAME_SIZE];
static unsigned posted[2], taken[2];			/* READs */

static uint32_t le32(const uint8_t *b) { return b[0] | b[1] << 8 | b[2] << 16 | (uint32_t)b[3] << 24; }

static void put32le(uint8_t *b, uint32_t v)
{
	for (int i = 0; i < 4; i++)
		b[i] = (uint8_t)(v >> 8 * i);
}

static const struct frame *frame(struct frame *f, uint32_t id, unsigned len, unsigned flags, uint32_t seed)
{
	memset(f, 0, sizeof *f);
	put32le(f->b, id);
	f->b[CAN_F_LEN] = (uint8_t)len;
	f->b[CAN_F_FLAGS] = (uint8_t)flags;
	if (!(id & CAN_ID_REMOTE))
		qt_pattern(f->b + CAN_F_DATA, len, seed);
	f->size = flags & CAN_FLAG_FD ? CAN_FD_FRAME_SIZE : CAN_FRAME_SIZE;
	return f;
}

static unsigned start_with(int n, uint32_t rate, uint32_t data_rate, uint32_t mode, uint32_t id, uint32_t mask)
{
	uint8_t b[CAN_START_SIZE];

	put32le(b + CAN_S_BITRATE, rate);
	put32le(b + CAN_S_DATA_BITRATE, data_rate);
	put32le(b + CAN_S_MODE, mode);
	put32le(b + CAN_S_FILTER_ID, id);
	put32le(b + CAN_S_FILTER_MASK, mask);
	return mk_gio(unit[n], CAN_OP_START, 0, b, sizeof b, MS);
}
static unsigned start(int n) { return start_with(n, RATE, fd_board() ? DATA_RATE : 0, 0, 0, 0); }
static unsigned stop(int n) { return mk_gio(unit[n], CAN_OP_STOP, 0, NULL, 0, MS); }

static uint32_t status(int n, unsigned field)
{
	uint8_t b[CAN_STATUS_SIZE];

	return mk_gio(unit[n], CAN_OP_STATUS, 0, b, sizeof b, MS) == UDI_OK ? le32(b + field) : 0xdeadbeef;
}

static unsigned send(int n, const struct frame *f)
{
	static uint8_t b[CAN_FD_FRAME_SIZE];

	memcpy(b, f->b, sizeof b);
	if (qt_fault("other-bit"))
		b[CAN_F_DATA] ^= f->b[CAN_F_LEN] ? 1 : 0;
	return mk_gio(unit[n], UDI_GIO_OP_WRITE, 0, b, f->size, MS);
}

static void post(int n)
{
	unsigned k = posted[n] % RX_SLOTS;

	memset(in[n][k], 0xee, sizeof in[n][k]);
	if (mk_gio_start(unit[n], RX + (int)k, UDI_GIO_OP_READ, 0, in[n][k], mk_gio_size(unit[n])) != 0)
		qt_fatal("READ not sent");
	posted[n]++;
}

/*
 * QEMU 8.2.2's CAN FD model does not carry everything. If the length is not a
 * multiple of 4 it loses the first bytes of the last word, an FD frame below 8
 * bytes arrives with length 0, and BRS is not passed on. This is what is left.
 * Where the test compares registers or supplies them it does not apply.
 */
static void carried(struct frame *f)
{
	unsigned i, len = f->b[CAN_F_LEN];

	if (!fd_board())
		return;
	for (i = len & ~3u; i < len; i++)
		if (3 - i % 4 >= len % 4)
			f->b[CAN_F_DATA + i] = 0;
	f->b[CAN_F_FLAGS] &= CAN_FLAG_FD;
	if (f->b[CAN_F_FLAGS] && len < 8) {
		memset(f->b + CAN_F_LEN, 0, sizeof f->b - CAN_F_LEN);
		f->b[CAN_F_FLAGS] = CAN_FLAG_FD;
	}
}

static bool expect_exactly(int n, const struct frame *want);
static bool expect(int n, const struct frame *want)
{
	struct frame f = *want;

	carried(&f);
	return expect_exactly(n, &f);
}

/* The next frame that a controller hands over is this one. */
static bool expect_exactly(int n, const struct frame *want)
{
	unsigned k = taken[n] % RX_SLOTS, st = ~0u;
	unsigned long actual = 0;

	if (posted[n] == taken[n])
		post(n);
	if (!QT_WAIT(mk_gio_done(unit[n], RX + (int)k, &st, &actual), 200)) {
		qt_log("controller %d: no frame %08x", n, le32(want->b));
		return false;
	}
	taken[n]++;
	if (st == UDI_OK && actual == want->size && !memcmp(in[n][k], want->b, want->size))
		return true;
	qt_log("controller %d: status %x, %lu bytes, id %08x len %u flags %x data %02x %02x, not %u bytes, "
	       "id %08x len %u flags %x data %02x %02x", n, st, actual, le32(in[n][k]), in[n][k][4], in[n][k][5],
	       in[n][k][8], in[n][k][9], want->size, le32(want->b), want->b[4], want->b[5], want->b[8], want->b[9]);
	return false;
}

/* There is no frame for a while. */
static bool quiet(int n)
{
	unsigned st;

	if (posted[n] == taken[n])
		post(n);
	if (!QT_WAIT(mk_gio_done(unit[n], RX + (int)(taken[n] % RX_SLOTS), &st, NULL), 20))
		return true;
	qt_log("controller %d: unexpected answer %x, frame %08x", n, st, le32(in[n][taken[n] % RX_SLOTS]));
	taken[n]++;
	return false;
}

static bool ready(unsigned n)
{
	if (!qt_check(qt_bound(DRIVER) == n && mk_gio_units() == (int)n, "%u controllers are bound", n))
		return false;
	if (n == 2) {
		if (start(0) != UDI_OK)
			qt_fatal("no START");
		if (!(reg(0, X_SRR) & SRR_CEN)) {
			unit[0] = 1;
			unit[1] = 0;
		}
		qt_check(stop(unit[0]) == UDI_OK && !(reg(0, X_SRR) & SRR_CEN) && !(reg(1, X_SRR) & SRR_CEN),
			 "a controller joins the bus and leaves it");
	}
	return true;
}

/* ---- a node that the test works through its registers ------------------------ */

/* Controller 1, without the driver's code or its names for frames. */
#define SETTLE		20	/* us in which the driver has served an interrupt */

static void raw_start(void)
{
	set_reg(1, 0x00, 1);
	set_reg(1, 0x08, 0);
	set_reg(1, 0x0c, 0);
	if (fd_board())
		set_reg(1, 0xe0, 1);
	set_reg(1, 0x04, 0);
	set_reg(1, 0x00, 2);
	/* The reset empties a real FIFO, but not the model's. */
	if (!fd_board())
		for (set_reg(1, 0x24, 0x80); reg(1, 0x1c) & 0x80; set_reg(1, 0x24, 0x80))
			for (int i = 0; i < 4; i++)
				reg(1, 0x50 + 4 * i);
}

/* The words of a frame: identifier 31-21 (and 18-1), SRR 20, IDE 19, RTR 0;
 * DLC 31-28, FDF 27, BRS 26; then data, the first byte on top. */
static unsigned words_of(const struct frame *f, uint32_t *w)
{
	static const uint8_t lengths[] = { 0, 1, 2, 3, 4, 5, 6, 7, 8, 12, 16, 20, 24, 32, 48, 64 };
	uint32_t id = le32(f->b), code = 0;
	unsigned i, len = f->b[CAN_F_LEN], flags = f->b[CAN_F_FLAGS];

	memset(w, 0, 18 * 4);
	if (id >> 31)
		w[0] = (id & 0x1ffc0000) << 3 | 3u << 19 | (id & 0x3ffff) << 1 | (id >> 30 & 1);
	else
		w[0] = (id & 0x7ff) << 21 | (id >> 30 & 1) << 20;
	while (lengths[code] != len)
		code++;
	w[1] = code << 28 | (uint32_t)(flags & 1) << 27 | (uint32_t)(flags >> 1 & 1) << 26 |
	       (uint32_t)(flags >> 2 & 1) << 25;
	if (id >> 30 & 1)
		len = 0;
	for (i = 0; i < len; i++)
		w[2 + i / 4] |= (uint32_t)f->b[CAN_F_DATA + i] << 8 * (3 - i % 4);
	return 2 + (len + 3) / 4;
}

static void raw_words(const uint32_t *w, unsigned n)
{
	unsigned i;

	if (fd_board()) {
		for (i = 0; i < n; i++)
			set_reg(1, 0x100 + 4 * i, w[i]);
		set_reg(1, 0x90, 1);
	} else {
		for (i = 0; i < 4; i++)
			set_reg(1, 0x30 + 4 * i, w[i]);
	}
}

static void raw_send(const struct frame *f)
{
	uint32_t w[18];

	raw_words(w, words_of(f, w));
}

static bool same_words(const struct frame *f, const uint32_t *got, const uint32_t *want, unsigned n)
{
	for (unsigned i = 0; i < n; i++)
		if (got[i] != want[i]) {
			qt_log("word %u of frame %08x is %08x, not %08x", i, le32(f->b), got[i], want[i]);
			return false;
		}
	return true;
}

/* What the driver put into transmit buffer 0 of the CAN FD controller, where it
 * stays. The other one has a FIFO, which passes on all words. */
static bool sent_words(int n, const struct frame *f)
{
	uint32_t w[18], got[18];
	unsigned words = words_of(f, w);

	if (!fd_board())
		return true;
	for (unsigned i = 0; i < words; i++)
		got[i] = reg(n, 0x100 + 4 * i);
	return same_words(f, got, w, words);
}

/* The oldest frame in the node is this one. */
static bool raw_expect(const struct frame *want)
{
	uint32_t w[18], got[18] = { 0 }, at = 0x50, level;
	struct frame f = *want;
	unsigned i, n;

	carried(&f);
	n = words_of(&f, w);
	if (fd_board()) {
		level = reg(1, 0xe8);
		if (!(level & 0x7f00))
			return false;
		at = 0x2100 + (level & 0x3f) * 0x48;
	} else if (!(reg(1, 0x1c) & 0x80))
		return false;
	for (i = 0; i < (fd_board() ? n : 4); i++)
		got[i] = reg(1, at + 4 * i);
	set_reg(1, fd_board() ? 0xe8 : 0x24, 0x80);
	/* below the length and its flags is the time of arrival */
	got[1] &= 0xfe000000;
	return same_words(want, got, w, n);
}

/* Send to the driver, whose controller gets the words that the model loses. */
static bool raw_pass(const struct frame *f)
{
	uint32_t w[18], at;
	unsigned n = words_of(f, w);

	if (fd_board()) {
		at = D_RXMSG + (reg(0, 0xe8) & 0x3f) * D_MSG_SIZE;
		qt_inject("can0", 0, at + 4, w[1], 1);
		if (n > 2)
			qt_inject_also("can0", 0, at + 4 * (n - 1), w[n - 1], 1);
	}
	raw_words(w, n);
	return expect_exactly(0, f) && !qt_injections_left();
}

/* What the model logged, apart from the case's own reason. It has two lines for
 * each software reset of a CAN FD controller, because that runs the action of
 * the register for transmit requests. One comes from the machine's start. */
static void model_log(const char *reason)
{
	static const char *const known[] = {
		"efuse-ctrl: Denied setting of efuse", "Controller not enabled for data transfer",
		"Attempting to transfer data while XlnxVersalCANFDState is in configuration mode"
	};
	FILE *f;
	char text[300];
	unsigned i, bad = 0, wanted = 0;

	if (!fd_board())
		return;				/* the host allows nothing at all */
	f = fopen(qt_path("guest-errors.log"), "r");
	if (!f)
		qt_fatal("no log of the model");
	while (fgets(text, sizeof text, f)) {
		if (reason && strstr(text, reason)) {
			wanted++;
			continue;
		}
		for (i = 0; i < 3 && !strstr(text, known[i]); i++)
			;
		if (i == 3) {
			bad++;
			qt_log("model: %s", text);
		}
	}
	fclose(f);
	qt_check(!bad && !reason == !wanted, "the model reports nothing else");
}

/* ---- both through the driver ------------------------------------------------- */

static bool pass_on(int from, uint32_t id, unsigned len, unsigned flags, uint32_t seed)
{
	struct frame f;
	unsigned st = send(from, frame(&f, id, len, flags, seed));

	if (st != UDI_OK)
		qt_log("controller %d: WRITE status %x", from, st);
	return st == UDI_OK && sent_words(from, &f) && expect(!from, &f);
}

static const uint32_t ids[] = {
	0, 1, 0x555, 0x7ff, CAN_ID_EXTENDED, CAN_ID_EXTENDED | 0x3ffff, CAN_ID_EXTENDED | 0x1abcdef5,
	CAN_ID_EXTENDED | 0x1fffffff
};
#define N_IDS	(sizeof ids / sizeof *ids)
static const uint8_t fd_lens[] = { 0, 1, 7, 8, 12, 16, 20, 24, 32, 48, 64 };
#define N_FD	(sizeof fd_lens / sizeof *fd_lens)

/* Leave and join, which also empties the controllers. */
static void again(void)
{
	stop(0);
	stop(1);
	if (start(0) != UDI_OK || start(1) != UDI_OK)
		qt_fatal("no START");
}

static void refusals(void)
{
	static const struct { uint32_t id; uint8_t len, flags; unsigned size; } bad[] = {
		{ 0x123, 8, 0, 15 }, { 0x123, 8, 0, 72 }, { 0x123, 9, 0, 16 }, { 0x800, 8, 0, 16 },
		{ 0xa0000000, 8, 0, 16 }, { 0x123, 8, 2, 16 }, { 0x123, 9, 1, 72 }, { 0x123, 65, 1, 72 },
		{ 0x123, 8, 1, 16 }, { 0x40000123, 8, 1, 72 }, { 0x123, 8, 9, 72 }
	};
	struct frame f;
	uint8_t b[CAN_FD_FRAME_SIZE] = { 0 };
	unsigned i, n = 0;

	qt_check(mk_gio_size(unit[0]) == (fd_board() ? CAN_FD_FRAME_SIZE : CAN_FRAME_SIZE),
		 "the size of a frame record tells whether there is CAN FD");
	qt_check(status(0, CAN_T_STATE) == CAN_STATE_STOPPED && send(0, frame(&f, 1, 0, 0, 0)) == UDI_STAT_INVALID_STATE,
		 "a WRITE is refused while stopped");
	qt_check(start_with(0, 700000, 0, 0, 0, 0) == UDI_STAT_NOT_SUPPORTED &&
		 start_with(0, 0, 0, 0, 0, 0) == UDI_STAT_NOT_SUPPORTED &&
		 start_with(0, 2000000, 0, 0, 0, 0) == UDI_STAT_NOT_SUPPORTED &&
		 start_with(0, RATE, 5000000, 0, 0, 0) == UDI_STAT_NOT_SUPPORTED &&
		 start_with(0, RATE, 250000, 0, 0, 0) == UDI_STAT_NOT_SUPPORTED &&
		 start_with(0, RATE, 0, 2, 0, 0) == UDI_STAT_NOT_SUPPORTED &&
		 mk_gio(unit[0], CAN_OP_START, 0, b, 19, MS) == UDI_STAT_NOT_UNDERSTOOD,
		 "START refuses bit rates that do not exist, modes and lengths");
	if (!fd_board())
		qt_check(start_with(0, RATE, DATA_RATE, 0, 0, 0) == UDI_STAT_NOT_SUPPORTED, "and CAN FD");
	qt_check(stop(0) == UDI_OK && start(0) == UDI_OK && start(0) == UDI_STAT_INVALID_STATE &&
		 status(0, CAN_T_STATE) == CAN_STATE_ACTIVE, "START works once, STOP always");
	for (i = 0; i < sizeof bad / sizeof *bad; i++) {
		frame(&f, bad[i].id, 0, bad[i].flags, 0);
		f.b[CAN_F_LEN] = bad[i].len;
		f.size = bad[i].size;
		n += send(0, &f) == UDI_STAT_NOT_UNDERSTOOD;
	}
	qt_check(n == i, "%u of %u malformed frames are refused", n, i);
	if (!fd_board())
		qt_check(send(0, frame(&f, 1, 12, CAN_FLAG_FD, 0)) == UDI_STAT_NOT_SUPPORTED, "an FD frame is not supported");
	qt_check(mk_gio(unit[0], UDI_GIO_OP_READ, 0, b, 15, MS) == UDI_STAT_NOT_UNDERSTOOD &&
		 mk_gio(unit[0], CAN_OP_STATUS, 0, b, 31, MS) == UDI_STAT_NOT_UNDERSTOOD &&
		 mk_gio(unit[0], UDI_GIO_OP_CUSTOM + 9, 0, NULL, 0, MS) == UDI_STAT_NOT_SUPPORTED,
		 "so are other lengths and operations");
	qt_check(status(0, CAN_T_SENT) == 0, "nothing was sent");
}

static void classic(void)
{
	unsigned i, n = 0, all = 0;

	for (i = 0; i < N_IDS; i++)
		for (unsigned len = 0; len <= 8; len++) {
			n += pass_on((int)(i + len) % 2, ids[i], len, 0, i * 16 + len);
			all++;
			if (all % 40 == 0)
				again();
		}
	qt_check(n == all, "%u of %u frames with 0 to 8 bytes and 8 identifiers arrive", n, all);
	again();
	for (i = n = 0; i < N_IDS; i++)
		n += pass_on((int)i % 2, ids[i] | CAN_ID_REMOTE, i + 1, 0, 0);
	qt_check(n == N_IDS, "%u of %u remote frames arrive", n, (unsigned)N_IDS);
}

static void fd_frames(void)
{
	unsigned i, n = 0, all = 0;

	for (unsigned flags = CAN_FLAG_FD; flags <= (CAN_FLAG_FD | CAN_FLAG_BRS); flags += CAN_FLAG_BRS)
		for (i = 0; i < N_FD; i++, all++)
			n += pass_on((int)i % 2, ids[(i + flags) % N_IDS], fd_lens[i], flags, 100 * flags + i);
	qt_check(n == all, "%u of %u FD frames with 0 to 64 bytes arrive, half of them with a data bit rate", n, all);
}

/* Several WRITEs and READs at once. */
static void stream(int from, unsigned flags)
{
	static uint8_t out[TX_SLOTS][CAN_FD_FRAME_SIZE];
	unsigned sent = 0, done = 0, got = 0, bad = 0, st, i;
	const unsigned total = 50;
	struct frame f;
	uint64_t end = qt_now() + 5000000000u;

	while (got < total && qt_now() < end) {
		while (posted[!from] - taken[!from] < RX_SLOTS)
			post(!from);
		while (sent < total && sent - done < TX_SLOTS) {
			i = sent % TX_SLOTS;
			frame(&f, 0x100 + sent, flags ? 64 : sent % 9, flags, sent);
			memcpy(out[i], f.b, sizeof f.b);
			if (mk_gio_start(unit[from], TX + (int)i, UDI_GIO_OP_WRITE, 0, out[i], f.size))
				break;
			sent++;
		}
		if (done < sent && mk_gio_done(unit[from], TX + (int)(done % TX_SLOTS), &st, NULL)) {
			bad += st != UDI_OK;
			done++;
			continue;
		}
		if (got < sent) {
			frame(&f, 0x100 + got, flags ? 64 : got % 9, flags, got);
			bad += !expect(!from, &f);
			got++;
		}
	}
	while (done < sent && QT_WAIT(mk_gio_done(unit[from], TX + (int)(done % TX_SLOTS), &st, NULL), 1000)) {
		bad += st != UDI_OK;
		done++;
	}
	qt_check(got == total && done == total && !bad, "%u frames in a stream arrive in order, %u wrong", got, bad);
	/* leave no READ behind */
	for (i = 0; posted[!from] != taken[!from]; i++)
		if (send(from, frame(&f, i, 0, 0, 0)) != UDI_OK || !expect(!from, &f))
			break;
	qt_check(posted[!from] == taken[!from], "so do those after it");
}

static void filters(void)
{
	struct frame f;
	bool ok;

	stop(1);
	qt_check(start_with(1, RATE, 0, 0, 0x120, 0xc00007f0) == UDI_OK, "START with a filter");
	send(0, frame(&f, 0x130, 1, 0, 0));
	send(0, frame(&f, CAN_ID_EXTENDED | 0x120, 1, 0, 0));
	send(0, frame(&f, CAN_ID_REMOTE | 0x121, 1, 0, 0));
	ok = quiet(1);
	send(0, frame(&f, 0x12f, 3, 0, 5));
	qt_check(ok && expect(1, &f) && quiet(1), "only the frame that it lets pass is received");
}

static void listen(void)
{
	struct frame f;

	stop(1);
	qt_check(start_with(1, RATE, 0, CAN_MODE_LISTEN_ONLY, 0, 0) == UDI_OK && reg(1, X_MSR) == MSR_SNOOP &&
		 (reg(1, X_SR) & 0x1000), "the controller only listens");
	qt_check(send(1, frame(&f, 5, 1, 0, 0)) == UDI_STAT_INVALID_STATE, "a WRITE is refused");
	qt_check(send(0, &f) == UDI_OK && expect(1, &f), "and frames are received");
	again();
	qt_check(reg(1, X_MSR) == 0 && pass_on(1, 6, 2, 0, 1), "it can send again after STOP and START");
}

/* The client leaves with READs waiting and frames waiting in the driver. */
static void leave(void)
{
	struct frame f;
	unsigned i;

	again();
	for (i = 0; i < 3; i++)
		send(0, frame(&f, i, 1, 0, i));
	post(0);
	qt_unbind(DRIVER);
	qt_check(!(reg(0, X_SRR) & SRR_CEN) && !(reg(1, X_SRR) & SRR_CEN) && !reg(0, X_IER) && !reg(1, X_IER),
		 "after unbind both are off the bus with their interrupts disabled");
	qt_rescan();
	posted[0] = posted[1] = taken[0] = taken[1] = 0;
	qt_check(mk_gio_units() == 2 && start(0) == UDI_OK && start(1) == UDI_OK &&
		 status(0, CAN_T_SENT) == 0 && quiet(1) && pass_on(0, 0x77, 4, 0, 9),
		 "bound again they work, and old frames are gone");
}

static void pair(void)
{
	unsigned long irqs;
	uint32_t sent, received;

	if (!ready(2))
		return;
	refusals();
	if (start(1) != UDI_OK)
		qt_fatal("no START");
	irqs = qt_interrupts(NULL);
	sent = status(0, CAN_T_SENT) + status(1, CAN_T_SENT);
	classic();
	received = status(0, CAN_T_RECEIVED) + status(1, CAN_T_RECEIVED);
	qt_check(status(0, CAN_T_SENT) + status(1, CAN_T_SENT) == sent + 80 && received == 80,
		 "the counters agree: %u received", received);
	qt_check(qt_interrupts(NULL) - irqs >= 160, "%lu interrupts for them", qt_interrupts(NULL) - irqs);
	if (fd_board()) {
		again();
		fd_frames();
		again();
		stream(1, CAN_FLAG_FD | CAN_FLAG_BRS);
	}
	again();
	stream(0, 0);
	again();
	filters();
	again();
	leave();
	model_log(NULL);
}

static void run_listen(void)
{
	if (ready(2) && start(0) == UDI_OK && start(1) == UDI_OK)
		listen();
	model_log("SNOOP MODE");
}

/* ---- the driver and the test's node --------------------------------------------- */

static void single(void)
{
	if (!ready(1) || start(0) != UDI_OK)
		qt_fatal("no START");
	raw_start();
}

/* A frame of the driver has the right words in the node's registers, and the
 * words of the node's frame become the right record. */
static bool both_ways(uint32_t id, unsigned len, unsigned flags, uint32_t seed)
{
	struct frame f;
	bool ok = send(0, frame(&f, id, len, flags, seed)) == UDI_OK;

	qt_run(SETTLE);
	ok = sent_words(0, &f) && raw_expect(&f) && ok;
	return raw_pass(frame(&f, id ^ 1, len, flags, seed + 1000)) && ok;
}

static void formats(void)
{
	struct frame f;
	uint32_t w[18];
	unsigned i, n = 0;

	/* Firmware left a filter that lets only identifier 0x7ff pass. */
	set_reg(0, fd_board() ? D_AFMR : 0x64, 0xffffffff);
	set_reg(0, fd_board() ? D_AFIR : 0x68, 0xffe00000);
	set_reg(0, fd_board() ? D_AFR : F_AFR, 1);
	single();
	for (i = 0; i < N_IDS; i++)
		n += both_ways(ids[i], (i * 3 + 1) % 9, 0, i);
	qt_check(n == i, "%u of %u data frames have the right words both ways", n, i);
	for (i = n = 0; i < N_IDS; i++)
		n += both_ways(ids[i] | CAN_ID_REMOTE, i + 1, 0, 0);
	qt_check(n == i, "%u of %u remote frames too", n, i);
	if (fd_board()) {
		for (i = n = 0; i < 2 * N_FD; i++)
			n += both_ways(ids[i % N_IDS], fd_lens[i % N_FD], i < N_FD ? 1 : 3, i);
		qt_check(n == i, "%u of %u FD frames too", n, i);
	}

	if (!fd_board()) {
		/* On the bus codes above 8 mean 8 bytes. The model drops them, so change one that it kept. */
		words_of(frame(&f, 0x123, 8, 0, 77), w);
		qt_inject("can0", 0, F_RXFIFO + 4, 0xf0001234, 1);
		raw_words(w, 18);
		qt_check(expect(0, &f) && !qt_injections_left(), "a classic frame with length code 15 has 8 bytes");
		return;
	}
	stop(0);
	raw_start();
	start_with(0, RATE, 0, 0, 0, 0);
	raw_send(frame(&f, 0x321, 16, CAN_FLAG_FD, 1));
	qt_check(quiet(0) && send(0, &f) == UDI_STAT_NOT_SUPPORTED, "without a data bit rate there are no FD frames");
	stop(0);
	if (start(0) != UDI_OK)
		qt_fatal("no START");

	/* The last buffer of the ring, whose index the model's ring never shows. */
	frame(&f, CAN_ID_EXTENDED | 0x0badcafe, 64, CAN_FLAG_FD | CAN_FLAG_BRS | CAN_FLAG_ESI, 99);
	words_of(&f, w);
	qt_inject("can0", 0, D_FSR, 0x013f, 1);
	for (i = 0; i < 6; i++)
		qt_inject_also("can0", 0, D_RXMSG + 63 * D_MSG_SIZE + 4 * i, w[i], 1);
	memset(f.b + CAN_F_DATA + 16, 0, 48);	/* what the model has there */
	raw_send(&f);
	qt_check(expect_exactly(0, &f) && !qt_injections_left(), "receive buffer 63 is read, and the sender's error state");
	model_log(NULL);
}

/* Bit rates, as they are in the registers. */
static bool timed(uint32_t clock, uint32_t rate, uint32_t data)
{
	uint32_t brpr, btr, brp, ts1, ts2, sjw, clocks;
	bool ok = stop(0) == UDI_OK && start_with(0, rate, data, 0, 0, 0) == UDI_OK;

	for (int phase = 0; phase < (data ? 2 : 1); phase++) {
		brpr = reg(0, phase ? D_F_BRPR : X_BRPR);
		btr = reg(0, phase ? D_F_BTR : X_BTR);
		brp = (brpr & 0xff) + 1;
		if (fd_board()) {
			ts1 = (btr & 0xff) + 1;
			ts2 = (btr >> 8 & 0x7f) + 1;
			sjw = (btr >> 16) + 1;
		} else {
			ts1 = (btr & 0xf) + 1;
			ts2 = (btr >> 4 & 7) + 1;
			sjw = (btr >> 7) + 1;
		}
		clocks = brp * (1 + ts1 + ts2);
		ok = ok && llabs((long long)clocks * (phase ? data : rate) - clock) <= clock / 1000 && sjw <= ts2 &&
		     (1 + ts1) * 100 >= 73 * (1 + ts1 + ts2) && (1 + ts1) * 100 <= 88 * (1 + ts1 + ts2);
		/* the secondary sample point, for fast data */
		if (phase)
			ok = ok && (brpr >> 16) == (data > 1000000) &&
			     (brpr >> 8 & 0xff) == (data > 1000000 ? brp * (1 + ts1) : 0);
	}
	if (!ok)
		qt_log("%u and %u bit/s: %x %x, %x %x", rate, data, reg(0, X_BRPR), reg(0, X_BTR),
		       fd_board() ? reg(0, D_F_BRPR) : 0, fd_board() ? reg(0, D_F_BTR) : 0);
	return ok;
}

static void timing(void)
{
	static const uint32_t rates[] = { 10000, 20000, 50000, 100000, 125000, 250000, 500000, 800000, 1000000 };
	static const uint32_t datas[] = { 500000, 1000000, 2000000, 4000000, 8000000 };
	const uint32_t clock = qt_case->devices[0]->attrs[0].value;
	const bool slow = clock <= 50000000 || fd_board();
	unsigned i, n = 0, all = 0;

	if (!ready(1))
		return;
	for (i = 0; i < sizeof rates / sizeof *rates; i++, all++)
		if (slow || (rates[i] != 10000 && rates[i] != 800000))
			n += timed(clock, rates[i], 0);
		else			/* no prescaler and number of quanta fit */
			n += stop(0) == UDI_OK && start_with(0, rates[i], 0, 0, 0, 0) == UDI_STAT_NOT_SUPPORTED;
	for (i = 0; fd_board() && i < sizeof datas / sizeof *datas; i++)
		if (clock % datas[i] == 0 && clock / datas[i] >= 5) {
			n += timed(clock, RATE, datas[i]);
			all++;
		}
	qt_check(n == all, "%u of %u bit rates from %u Hz are right, with a good sample point", n, all, clock);
	model_log(NULL);
}

/* ---- too many frames -------------------------------------------------------------- */

static void overrun(void)
{
	struct frame f;
	unsigned i, n = 0, st;
	unsigned long irqs;
	uint32_t rx = fd_board() ? INT_RXOK : INT_RXNEMP;

	single();
	qt_hold_interrupts(true);
	for (i = 0; i < 66; i++)
		raw_send(frame(&f, i, i % 9, 0, i));
	qt_hold_interrupts(false);
	irqs = qt_interrupts(NULL);
	qt_run(20000);
	qt_check(qt_interrupts(NULL) - irqs <= 3 && !(reg(0, X_IER) & rx) && (reg(0, X_IER) & INT_TXOK),
		 "a full driver leaves frames in the controller and turns their interrupt off");
	qt_check(send(0, frame(&f, 0x70, 1, 0, 1)) == UDI_OK, "it still sends");
	for (i = 0; i < 64; i++)
		n += expect(0, frame(&f, i, i % 9, 0, i));
	qt_check(n == 64 && status(0, CAN_T_RECEIVED) == 64 && status(0, CAN_T_OVERRUNS) == 1 &&
		 status(0, CAN_T_DROPPED) == 0, "%u of 64 frames arrive in order, and an overrun is counted", n);
	qt_run(1000);
	qt_check(reg(0, X_IER) & rx, "the interrupt is on again");
	raw_send(frame(&f, 0x200, 8, 0, 3));
	qt_check(expect(0, &f), "a later frame arrives");

	/* STOP does not touch READs. */
	post(0);
	qt_check(stop(0) == UDI_OK && !mk_gio_done(unit[0], RX + (int)(taken[0] % RX_SLOTS), &st, NULL) &&
		 start(0) == UDI_OK, "a READ outlives STOP");
	raw_send(&f);
	qt_check(expect(0, &f), "and gets a frame after the next START");
	model_log("RX0 Buffer is full");
}

/* ---- frames that are not sent ------------------------------------------------------- */

/*
 * The model sends every frame at once, also on an empty bus. With "unsent" the
 * registers of the driver's controller behave as if no node acknowledged the
 * frame. FIFO: TXOK does not come. The other nodes still get the frame. FD: the
 * request for buffer 0 does not reach the model and stays set until it is
 * cancelled, or with "stuck" until a reset.
 */
static bool unsent, stuck, requested;
static unsigned resets;			/* by the driver */

/* Take the oldest frame out of a FIFO controller, if there is one. */
static bool drain(int n)
{
	if (!(reg(n, X_ISR) & INT_RXNEMP))
		return false;
	for (int i = 0; i < 4; i++)
		reg(n, F_RXFIFO + 4 * i);
	set_reg(n, X_ICR, INT_RXNEMP);
	return true;
}

static void no_ack(uint32_t offset, uint8_t *bytes, unsigned width, bool write)
{
	(void)width;
	if (offset == X_SRR && write && (bytes[0] & SRR_SRST)) {
		requested = false;
		resets++;
		/* A real FIFO is empty then, the model's is not. */
		while (!fd_board() && drain(0))
			;
	}
	if (!unsent)
		return;
	if (offset == X_IER && write)
		bytes[0] &= (uint8_t)~INT_TXOK;
	else if (offset == X_ISR && !write)
		bytes[0] &= (uint8_t)~INT_TXOK;
	else if (fd_board() && offset == D_TRR) {
		if (write && (bytes[0] & 1)) {
			requested = true;
			bytes[0] = 0;
		} else if (!write && requested)
			bytes[0] |= 1;
	} else if (fd_board() && offset == D_TCR && write && !stuck)
		requested = false;
}

#define WRITES		10		/* one more than the driver takes */
static uint8_t pending[WRITES][CAN_FD_FRAME_SIZE];
static void post_write(unsigned slot, uint32_t id)
{
	struct frame f;

	memcpy(pending[slot], frame(&f, id, 8, 0, id)->b, sizeof f.b);
	if (mk_gio_start(unit[0], TX + (int)slot, UDI_GIO_OP_WRITE, 0, pending[slot], f.size))
		qt_fatal("WRITE not sent");
}

/* The WRITEs of these slots have ended so. */
static bool ended(unsigned first, unsigned slots, unsigned want, unsigned ms)
{
	unsigned st, n = 0;

	for (unsigned i = first; i < first + slots; i++) {
		st = ~0u;
		if (QT_WAIT(mk_gio_done(unit[0], TX + (int)i, &st, NULL), ms) && st == want)
			n++;
		else
			qt_log("WRITE %u: status %x", i, st);
	}
	return n == slots;
}

/* STOP is an answer, and all that waits is returned. */
static void stop_with_frames(void)
{
	uint64_t t;

	for (unsigned i = 0; i < WRITES; i++)
		post_write(i, i);
	qt_run(5000);
	qt_check(ended(WRITES - 1, 1, UDI_STAT_BUSY, 0), "a tenth WRITE is refused, as eight wait behind the first");
	t = qt_now();
	qt_check(stop(0) == UDI_OK && ended(0, WRITES - 1, UDI_STAT_TERMINATED, 0) && qt_now() - t < 300000000 &&
		 !(reg(0, X_SRR) & SRR_CEN), "STOP returns a frame in transmission and those behind it");
	if (start(0) != UDI_OK)
		qt_fatal("no START");
}

static void timeouts(void)
{
	static uint8_t state[CAN_STATUS_SIZE];
	const unsigned kept = fd_board() ? 40 : 32;
	struct frame f;
	uint64_t t;
	unsigned i, n = 0, before;

	single();
	unsent = true;
	stop(0);
	start(0);
	for (i = 0; i < 40; i++)
		raw_send(frame(&f, i, 4, 0, i));
	before = resets;
	t = qt_now();
	post_write(0, 0x10);
	post_write(1, 0x11);
	qt_check(ended(0, 1, UDI_STAT_TIMEOUT, 3000) && qt_now() - t > 900000000 && qt_now() - t < 1300000000,
		 "a frame that nobody acknowledges fails after a second");
	qt_check(ended(1, 1, UDI_STAT_TIMEOUT, 3000), "so does the next");
	/* The FIFO controller has to be reset, which loses what is still in it. */
	qt_check(resets - before == (fd_board() ? 0 : 2), "%u resets to be rid of them", resets - before);
	for (i = 0; i < kept; i++)
		n += expect(0, frame(&f, i, 4, 0, i));
	qt_check(n == kept && quiet(0) && status(0, CAN_T_OVERRUNS) == (fd_board() ? 0 : 1),
		 "%u of 40 received frames are kept, and a loss is counted", n);
	qt_check(status(0, CAN_T_TIMEOUTS) == 2 && status(0, CAN_T_STATE) == CAN_STATE_ACTIVE, "the counter says two");

	/* A reset with frames in the controller that no interrupt has reported.
	 * The FD controller needs one if it does not cancel. */
	stuck = true;
	before = resets;
	qt_hold_interrupts(true);
	for (i = n = 0; i < 6; i++)
		raw_send(frame(&f, 0x40 + i, 4, 0, i));
	post_write(0, 0x12);
	qt_check(ended(0, 1, UDI_STAT_TIMEOUT, 3000), "a frame that cannot be cancelled fails as well");
	qt_run(1000);
	qt_check(resets - before == 1, "after a reset");
	qt_hold_interrupts(false);
	for (i = 0; i < 6; i++)
		n += expect(0, frame(&f, 0x40 + i, 4, 0, i));
	qt_check(n == 6, "%u of 6 frames in the controller were taken out before it", n);
	stuck = false;

	/* The frame gets through just when the driver gives it up. */
	before = resets;
	qt_inject("can0", 0, X_ISR, INT_TXOK, 1);
	post_write(0, 0x13);
	qt_check(ended(0, 1, UDI_OK, 3000) && !qt_injections_left() && resets == before &&
		 status(0, CAN_T_TIMEOUTS) == 3, "a frame that is sent at the last moment does not fail");
	stop_with_frames();
	unsent = false;
	raw_start();
	stop(0);
	start(0);
	qt_check(both_ways(0x44, 8, 0, 4) && status(0, CAN_T_TIMEOUTS) == 3, "then frames are sent again");

	unsent = true;
	stop(0);
	start(0);
	for (i = 0; i < 4; i++)
		post_write(i, i);
	post(0);
	qt_run(5000);
	/* The STOP has to wait for the frame, and the STATUS for the STOP. */
	stuck = true;
	if (mk_gio_start(unit[0], CTL, CAN_OP_STOP, 0, NULL, 0) ||
	    mk_gio_start(unit[0], TX + TX_SLOTS, CAN_OP_STATUS, 0, state, sizeof state))
		qt_fatal("STOP or STATUS not sent");
	qt_run(5000);
	qt_check((reg(0, X_SRR) & SRR_CEN) != 0, "a STOP and a STATUS wait");
	qt_unbind(DRIVER);
	qt_check(!(reg(0, X_SRR) & SRR_CEN) && !reg(0, X_IER),
		 "unbind with four WRITEs, a READ, a STOP and a STATUS outstanding");
	stuck = false;
	unsent = false;
	model_log(NULL);
}

/* ---- errors ---------------------------------------------------------------------------- */

static void errors(void)
{
	struct frame f;

	single();
	qt_inject("can0", 0, X_SR, SR_ERRWRN | 0x88, 1);
	qt_check(status(0, CAN_T_STATE) == CAN_STATE_WARNING, "error warning");
	qt_inject("can0", 0, X_SR, SR_ESTAT | 8, 1);
	qt_inject_also("can0", 0, X_ECR, 0x8112, 1);
	qt_check(status(0, CAN_T_STATE) == CAN_STATE_WARNING, "error passive");
	qt_inject("can0", 0, X_ECR, 0x8112, 1);
	qt_check(status(0, CAN_T_RX_ERRORS) == 0x81, "the receive error counter");
	qt_inject("can0", 0, X_ECR, 0x8112, 1);
	qt_check(status(0, CAN_T_TX_ERRORS) == 0x12, "the transmit error counter");
	qt_check(status(0, CAN_T_STATE) == CAN_STATE_ACTIVE, "and it recovers");
	qt_inject("can0", 0, X_SR, SR_BUS_OFF, 1);
	qt_check(status(0, CAN_T_STATE) == CAN_STATE_BUS_OFF && !(reg(0, X_SRR) & SRR_CEN),
		 "bus-off without its interrupt");

	/* Bus-off, with a frame in transmission and one behind it. A received
	 * frame brings the interrupt: preprocessing reads ISR first. */
	unsent = true;
	stop(0);
	start(0);
	post_write(0, 1);
	post_write(1, 2);
	qt_run(5000);
	qt_inject("can0", 0, X_ISR, INT_BSOFF | (fd_board() ? INT_RXOK : INT_RXNEMP), 1);
	qt_inject_skip(1);
	qt_inject_also("can0", 0, X_ECR, 0x0080, 1);
	raw_send(frame(&f, 3, 0, 0, 0));
	qt_check(ended(0, 2, UDI_STAT_HW_PROBLEM, 5) && !qt_injections_left(), "bus-off ends all WRITEs");
	unsent = false;
	qt_check(status(0, CAN_T_STATE) == CAN_STATE_BUS_OFF && send(0, &f) == UDI_STAT_HW_PROBLEM &&
		 !(reg(0, X_SRR) & SRR_CEN), "the state is bus-off and the controller stays off the bus");
	qt_check(expect(0, &f), "the frame that came before it is not lost");
	qt_check(stop(0) == UDI_OK && start(0) == UDI_OK && status(0, CAN_T_STATE) == CAN_STATE_ACTIVE,
		 "STOP and START end it");
	raw_start();
	qt_check(both_ways(0x99, 5, 0, 1), "frames pass again");

	qt_inject("can0", 0, X_ISR, ~0u, 1);
	qt_check(status(0, CAN_T_STATE) == CAN_STATE_FAULT && send(0, &f) == UDI_STAT_HW_PROBLEM,
		 "a controller that reads as all ones is reported");
	stop(0);
	qt_inject("can0", 0, X_SR, 0, 100);
	qt_check(start(0) == UDI_STAT_HW_PROBLEM && status(0, CAN_T_STATE) == CAN_STATE_STOPPED,
		 "START fails if the reset does not end");
	qt_inject("can0", 0, X_SR, 0, 0);
	qt_check(start(0) == UDI_OK && both_ways(0x98, 5, 0, 1), "and works when it does");
	model_log(NULL);
}

/* ---- odd devices --------------------------------------------------------------------------- */

static void refused_device(void)
{
	qt_check(qt_bound(DRIVER) == 0, "the device is refused");
	model_log(NULL);
}

static void absent(void)
{
	qt_unbind(DRIVER);
	set_reg(0, X_BRPR, 0x33);
	qt_inject("can0", 0, X_SR, ~0u, 1);
	qt_rescan();
	qt_check(qt_bound(DRIVER) == 0 && !qt_injections_left() && reg(0, X_BRPR) == 0x33,
		 "a device that reads as all ones is refused and not written to");
	qt_inject("can0", 0, X_SR, 0, 101);
	qt_rescan();
	qt_check(qt_bound(DRIVER) == 0 && !qt_injections_left(), "so is one that has no configuration mode");
	qt_inject("can0", 0, X_BRPR, 0, 1);
	qt_rescan();
	qt_check(qt_bound(DRIVER) == 0 && !qt_injections_left(), "and one without a prescaler");
	qt_rescan();
	qt_check(qt_bound(DRIVER) == 1 && start(0) == UDI_OK, "the right one is not");
	model_log(NULL);
}

/* Another device on the line. */
static unsigned foreign;
static bool line(void)
{
	if (foreign) {
		foreign--;
		return true;
	}
	return qt_line_level(fd_board() ? 20 : 23);
}

static void shared(void)
{
	struct frame f;
	unsigned refused;

	single();
	foreign = 5;
	qt_run(1000);
	refused = (unsigned)qt_unclaimed();
	qt_check(!foreign && refused == 5, "%u interrupts of another device are refused", refused);
	raw_send(frame(&f, 9, 2, 0, 1));
	qt_check(expect(0, &f) && send(0, &f) == UDI_OK && !qt_unclaimed(), "those of the controller are taken");
	model_log(NULL);
}

/* ---- boards --------------------------------------------------------------------- */

static const struct qt_board zcu102 = {
	.name = "xlnx-zcu102", .qemu = "aarch64", .machine = "xlnx-zcu102,canbus0=bus,canbus1=bus",
	.args = QT_LIST("-audio", "none", "-object", "can-bus,id=bus"),
	.intercept = { .path = "/machine/soc/gic" },
};
static const struct qt_board versal = {
	.name = "xlnx-versal-virt", .qemu = "aarch64", .machine = "xlnx-versal-virt,canbus0=bus,canbus1=bus",
	.args = QT_LIST("-object", "can-bus,id=bus"),
	.intercept = { .path = "/machine/xlnx-versal/apu-gic" },
};

#define CAN(label, node, length, irq, hook, clock, ...) {				\
	.name = label, .compatible = { __VA_ARGS__ },					\
	.regs = { { .base = node, .size = length, .widths = 4, .extra = hook } },	\
	.irqs = { irq }, .attrs = { QT_U32("plat_clock_frequency", clock) } }
#define ZYNQ	"xlnx,zynq-can-1.0"
#define CANFD	"xlnx,canfd-2.0"
#define A0	0xff060000
#define A1	0xff070000
static const struct qt_device
	can0 = CAN("can0", A0, 0x1000, QT_LINE(23), no_ack, CLOCK, ZYNQ),
	can1 = CAN("can1", A1, 0x1000, QT_LINE(24), NULL, CLOCK, ZYNQ),
	canfd0 = CAN("can0", A0, 0x6000, QT_LINE(20), no_ack, CLOCK, CANFD),
	canfd1 = CAN("can1", A1, 0x6000, QT_LINE(21), NULL, CLOCK, CANFD),
	/* other clocks: the model has no bit timing */
	can_fast = CAN("can0", A0, 0x1000, QT_LINE(23), NULL, 99990001, ZYNQ),
	canfd_fast = CAN("can0", A0, 0x6000, QT_LINE(20), NULL, 80000000, CANFD),
	can_shared = CAN("can0", A0, 0x1000, QT_ASSERTED(line), NULL, CLOCK, ZYNQ),
	canfd_shared = CAN("can0", A0, 0x6000, QT_ASSERTED(line), NULL, CLOCK, CANFD),
	can_short = CAN("can0", A0, 0x80, QT_LINE(23), NULL, CLOCK, ZYNQ),
	canfd_short = CAN("can0", A0, 0x1000, QT_LINE(20), NULL, CLOCK, CANFD),
	can_no_clock = CAN("can0", A0, 0x1000, QT_LINE(23), NULL, 0, ZYNQ),
	can_no_irq = { .name = "can0", .compatible = { ZYNQ }, .regs = { { .base = A0, .size = 0x1000, .widths = 4 } },
		       .attrs = { QT_U32("plat_clock_frequency", CLOCK) } };

/* The versal cases check the log themselves: model_log(). */
#define LOG	"software resets of the CAN FD model"
#define BOTH(what, function, a, b)								\
	{ .name = what "-zcu102", .board = &zcu102, .devices = QT_DEVICES(a), .run = function },	\
	{ .name = what "-versal", .board = &versal, .devices = QT_DEVICES(b), .run = function,	\
	  .guest_errors = LOG }

const struct qt_case qt_cases[] = {
	{ .name = "zcu102", .board = &zcu102, .devices = QT_DEVICES(&can0, &can1), .run = pair },
	{ .name = "versal", .board = &versal, .devices = QT_DEVICES(&canfd0, &canfd1), .run = pair,
	  .guest_errors = LOG },
	{ .name = "listen-zcu102", .board = &zcu102, .devices = QT_DEVICES(&can0, &can1), .run = run_listen },
	{ .name = "listen-versal", .board = &versal, .devices = QT_DEVICES(&canfd0, &canfd1), .run = run_listen,
	  .guest_errors = LOG },
	BOTH("formats", formats, &can0, &canfd0),
	BOTH("timing", timing, &can0, &canfd0),
	BOTH("clock", timing, &can_fast, &canfd_fast),
	{ .name = "overrun-zcu102", .board = &zcu102, .devices = QT_DEVICES(&can0), .run = overrun },
	{ .name = "overrun-versal", .board = &versal, .devices = QT_DEVICES(&canfd0), .run = overrun,
	  .guest_errors = LOG },
	BOTH("timeouts", timeouts, &can0, &canfd0),
	BOTH("errors", errors, &can0, &canfd0),
	BOTH("absent", absent, &can0, &canfd0),
	BOTH("shared", shared, &can_shared, &canfd_shared),
	BOTH("short", refused_device, &can_short, &canfd_short),
	{ .name = "no-clock", .board = &zcu102, .devices = QT_DEVICES(&can_no_clock), .run = refused_device },
	{ .name = "no-irq", .board = &zcu102, .devices = QT_DEVICES(&can_no_irq), .run = refused_device },
	{0}
};
