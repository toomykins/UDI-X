/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* The virtio devices in the virtio-MMIO slots of six boards that the
 * minikernel does not run on, two of them big-endian. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#define UDI_VERSION 0x101
#define UDI_GIO_VERSION 0x101
#define UDI_X_BLK_VERSION 0x091
#include <udi.h>
#include <udi_x_blk.h>
#include "qtest.h"
#include "checks/nic.h"
#include "mk_block.h"
#include "mk_display.h"
#include "mk_gio.h"
#include "mk_input.h"
#include "mk_rng.h"
#include "mk_serial.h"
#include "../../drivers/udi_vio9p/v9p_gio.h"
#include "../../drivers/udi_vioballoon/balloon_gio.h"
#include "../../drivers/udi_viocrypto/viocrypto_gio.h"

/* Registers, VIRTIO 1.2 section 4.2.2. */
#define VERSION		0x04
#define DEVICE_ID	0x08
#define ISR		0x60
#define STATUS		0x70

enum { NET = 1, BLK, CONSOLE, RNG, BALLOON, SCSI = 8, P9, GPU = 16, INPUT = 18, CRYPTO = 20 };

#define BLOCK		512u
#define BLK_SECTORS	3000u
#define SCSI_SECTORS	2000u
#define BAD		1500u		/* neither disk can read this sector */
#define MS		10000

static uint32_t reg(const struct qt_device *d, unsigned offset)
{
	return (uint32_t)qt_read(d->regs[0].base + offset, 4, QT_LITTLE);
}

/* The slot with this type of device */
static const struct qt_device *slot(unsigned type)
{
	unsigned i;

	for (i = 0; qt_case->devices[i]; i++)
		if (reg(qt_case->devices[i], DEVICE_ID) == type)
			return qt_case->devices[i];
	qt_fatal("no device of type %u", type);
}

/* Every slot runs, with the register layout that the name of the case says. */
static void running(void)
{
	unsigned i, good = 0, version = strstr(qt_case->name, "legacy") ? 1 : 2;

	for (i = 0; qt_case->devices[i]; i++)
		good += reg(qt_case->devices[i], VERSION) == version && (reg(qt_case->devices[i], STATUS) & 0xc7) == 7;
	qt_check(good == i, "%u of %u devices run, register version %u", good, i, version);
}

static void stopped(void)
{
	unsigned i, good = 0;

	for (i = 0; qt_case->devices[i]; i++)
		good += !reg(qt_case->devices[i], STATUS);
	qt_check(good == i && !qt_dma_in_use(), "%u of %u devices are reset", good, i);
}

/* ---- disks, network, random numbers -------------------------------------------- */

static const uint8_t mac[6] = { 0x52, 0x54, 0x00, 0x12, 0x34, 0x56 };
static uint8_t image[2][BLK_SECTORS * BLOCK];

static void images(void)
{
	unsigned i;

	for (i = 0; i < 2; i++) {
		size_t size = (i ? SCSI_SECTORS : BLK_SECTORS) * BLOCK;

		qt_pattern(image[i], size, 1 + i);
		if (qt_fault("changed-disk"))
			image[i][777777] ^= 4;
		qt_save(i ? "scsi.img" : "blk.img", image[i], size);
		if (qt_fault("changed-disk"))
			image[i][777777] ^= 4;
	}
}

static bool disk(const char *name, const char *file, unsigned sectors, uint8_t *want, bool writes,
		 const char *device)
{
	static uint8_t got[128 * BLOCK], after[BLK_SECTORS * BLOCK];
	unsigned unit, at, n, piece = 0, requests = 0, good = 0;
	unsigned long irqs = qt_interrupts(device);
	struct mk_block_info info = { 0 };
	int bad, past, write;

	for (unit = 0; unit < mk_block_count(); unit++)
		if (!mk_block_info(unit, &info) && info.blocks_lo == sectors)
			break;
	if (!qt_check(unit < mk_block_count() && info.block_size == BLOCK, "%s: %u sectors", name, sectors))
		return false;
	for (at = 0; at < sectors && good == requests; at += n, requests++) {
		if (at == BAD)
			at++;
		piece = piece % 128 + 1;
		n = at < BAD && at + piece > BAD ? BAD - at : sectors - at < piece ? sectors - at : piece;
		memset(got, 0, sizeof got);
		if (mk_block_read(unit, at, n, got) == (int)n && !memcmp(got, want + at * BLOCK, n * BLOCK))
			good++;
	}
	if (!qt_check(good == requests, "%s: %u of %u reads of 1 to 128 sectors are right", name, good, requests))
		return false;
	irqs = qt_interrupts(device) - irqs;
	qt_check(irqs >= requests, "%s: %lu interrupts for them", name, irqs);
	bad = mk_block_read(unit, BAD, 1, got);
	past = mk_block_read(unit, sectors, 1, got);
	qt_check(bad < 0 && past == -3, "%s: a bad sector and one past the end are refused (%d, %d)", name, bad, past);
	/* The SCSI driver is read-only. */
	qt_pattern(got, 3 * BLOCK, 7);
	write = mk_ramdisk_op(unit, UDI_X_BLK_OP_WRITE, 8, 3, got);
	if (writes)
		memcpy(want + 8 * BLOCK, got, 3 * BLOCK);
	qt_qemu_finish();
	qt_load(file, 0, after, sectors * BLOCK);
	if (qt_fault("changed-disk"))
		after[777777] ^= 4;
	qt_check((writes ? write == 3 : write < 0) && !memcmp(after, want, sectors * BLOCK),
		 "%s: a write is %s (%d), the rest of the image is as before", name, writes ? "done" : "refused", write);
	return qt_check(mk_block_read(unit, BAD + 1, 100, got) == 100 && !memcmp(got, want + (BAD + 1) * BLOCK, 100 * BLOCK),
		 "%s: it still reads", name);
}

static void random_numbers(void)
{
	static uint8_t in[256], a[256], b[256];
	unsigned long irqs = qt_interrupts(slot(RNG)->name);
	struct mk_rng_result r[2] = { { 0 }, { 0 } };
	unsigned i, tail = 0;

	if (!qt_check(mk_rng_ready(), "rng: ready"))
		return;
	memset(in, 0xa5, sizeof in);
	for (i = 0; i < 2; i++)
		if (mk_rng_start(0, in, i ? b : a, 200, 56) || !QT_WAIT(mk_rng_done(&r[i]), MS))
			qt_fatal("rng: no answer");
	for (i = 200; i < 256; i++)
		tail += a[i] == 0xa5 && b[i] == 0xa5;
	qt_check(r[0].ok && r[1].ok && r[0].size == 256 - 56 && memcmp(a, b, 200) && memcmp(a, in, 200) && tail == 56,
		 "rng: twice 200 bytes, different, and none after them");
	qt_check(qt_interrupts(slot(RNG)->name) - irqs >= 2, "rng: with interrupts");
	if (mk_rng_start(1, in, a, 16, 0) || !QT_WAIT(mk_rng_done(&r[0]), MS))
		qt_fatal("rng: no answer");
	qt_check(!r[0].ok && r[0].unsupported, "rng: a write is refused");
}

static void storage(void)
{
	unsigned long irqs;

	if (!qt_check(qt_bound("vioblk") == 1 && qt_bound("vioscsi") == 1 && qt_bound("vionet") == 1 &&
		      qt_bound("viorng") == 1, "four drivers are bound"))
		return;
	running();
	QT_WAIT(mk_block_count() == 2, MS);
	if (!disk("blk", "blk.img", BLK_SECTORS, image[0], true, slot(BLK)->name) ||
	    !disk("scsi", "scsi.img", SCSI_SECTORS, image[1], false, slot(SCSI)->name))
		return;
	random_numbers();
	if (!nic_ready(mac))
		return;
	irqs = qt_interrupts(slot(NET)->name);
	/* The driver does not ask the device to filter, so QEMU passes all frames. */
	nic_exchange("wire", mac, NIC_NO_FILTER);
	irqs = qt_interrupts(slot(NET)->name) - irqs;
	qt_check(irqs >= 200, "net: %lu interrupts", irqs);
	nic_flood("wire", mac, NIC_NO_FILTER);
	nic_unbind("vionet", "wire", mac);
	qt_unbind("vioblk");
	qt_unbind("vioscsi");
	qt_unbind("viorng");
	stopped();
}

/* ---- serial port and display ------------------------------------------------------- */

static void serial(void)
{
	static uint8_t want[20000], got[20000];
	const struct mk_serial_tx *tx = mk_serial_tx();
	unsigned long irqs = qt_interrupts(slot(CONSOLE)->name);
	size_t n = 0, k, part;

	if (!qt_check(QT_WAIT(mk_serial_ready(), MS), "serial: a port"))
		return;
	qt_pattern(want, sizeof want, 11);
	while (n < sizeof want && QT_WAIT((part = mk_serial_write(want + n, sizeof want - n)) > 0, 1000))
		n += part;
	n = qt_receive("line", got, sizeof got, 2000);
	if (qt_fault("changed-output"))
		got[12345] ^= 1;
	qt_check(n == sizeof got && !memcmp(got, want, n) && !tx->failed, "serial: %zu bytes out", n);
	qt_pattern(want, sizeof want, 12);
	for (n = k = 0; k < sizeof want && n == k; ) {
		part = sizeof want - k < 1000 ? sizeof want - k : 1000;
		qt_send("line", want + k, part);
		k += part;
		QT_WAIT((n += mk_serial_read(got + n, sizeof got - n)) == k, 1000);
	}
	qt_check(n == sizeof got && !memcmp(got, want, n), "serial: %zu bytes in", n);
	irqs = qt_interrupts(slot(CONSOLE)->name) - irqs;
	qt_check(irqs >= 20, "serial: %lu interrupts", irqs);
}

#define W	640u
#define H	480u
static uint32_t canvas[W * H];

/* The screendump against the canvas */
static void shown(const char *what)
{
	static uint8_t dump[15 + W * H * 3];
	unsigned i, wrong = 0;

	qt_qmp("{\"execute\": \"screendump\", \"arguments\": {\"device\": \"gpu\", \"filename\": \"%s\"}}",
	       qt_path("screen.ppm"));
	qt_load("screen.ppm", 0, dump, sizeof dump);
	if (qt_fault("changed-picture"))
		dump[15 + 500000] ^= 1;
	for (i = 0; i < W * H; i++)
		wrong += (uint32_t)(dump[15 + 3 * i] << 16 | dump[16 + 3 * i] << 8 | dump[17 + 3 * i]) != canvas[i];
	qt_check(!memcmp(dump, "P6\n640 480\n255\n", 15) && !wrong, "gpu: %s, %u pixels are wrong", what, wrong);
}

/* Pixels of the client are little-endian on every board. */
static int draw(unsigned x, unsigned y, unsigned w, unsigned h, uint32_t seed)
{
	static uint8_t pixels[W * H * 4];
	unsigned i, k;
	uint8_t *p = pixels;

	for (i = y; i < y + h; i++)
		for (k = x; k < x + w; k++, p += 4) {
			uint32_t v = ((k * 0x010305u + i * 0x0b0701u) ^ seed) & 0xffffff;

			canvas[i * W + k] = v;
			p[0] = (uint8_t)v;
			p[1] = (uint8_t)(v >> 8);
			p[2] = (uint8_t)(v >> 16);
			p[3] = 0;
		}
	return mk_display_flush(x, y, w, h, pixels, (unsigned long)w * h * 4);
}

static void display(void)
{
	struct mk_display_info info = { 0 };
	unsigned long irqs = qt_interrupts(slot(GPU)->name);
	static uint8_t dot[4];
	unsigned pitch = 0;
	int mode, flush;

	if (!qt_check(QT_WAIT(!mk_display_info(&info), MS) && info.formats & MK_DISPLAY_FORMAT(MK_DISPLAY_XRGB8888),
		      "gpu: a display"))
		return;
	qt_check(!mk_display_modeset(W, H, MK_DISPLAY_XRGB8888, 0, &pitch) && !draw(0, 0, W, H, 0x9e3779),
		 "gpu: a mode and a picture");
	shown("the picture");
	qt_check(!draw(17, 33, 101, 77, 0x123456) && !draw(639, 479, 1, 1, 0xffffff), "gpu: two rectangles");
	shown("the rectangles");
	mode = mk_display_modeset(W, H, 77, 0, &pitch);
	flush = mk_display_flush(W, 0, 1, 1, dot, sizeof dot);
	qt_check(mode < 0 && flush < 0, "gpu: a bad format and a bad rectangle are refused (%d, %d)", mode, flush);
	shown("the same afterwards");
	irqs = qt_interrupts(slot(GPU)->name) - irqs;
	qt_check(irqs >= 6, "gpu: %lu interrupts", irqs);
}

static void console(void)
{
	static const uint8_t bytes[4000];
	const struct mk_serial_tx *tx = mk_serial_tx();
	unsigned waiting;

	if (!qt_check(qt_bound("vioserial") == 1 && qt_bound("viogpu") == 1, "two drivers are bound"))
		return;
	running();
	serial();
	display();
	qt_hold_interrupts(true);
	mk_serial_write(bytes, sizeof bytes);
	qt_poll();
	waiting = tx->waiting;
	qt_unbind("vioserial");
	qt_check(waiting && !tx->waiting && !tx->failed, "serial: unbound with %u requests, %u of them terminated",
		 waiting, tx->terminated);
	qt_hold_interrupts(false);
	qt_unbind("viogpu");
	stopped();
}

/* ---- keyboard, mouse and tablet ---------------------------------------------------- */

struct event { unsigned page, usage; int value; unsigned flags; };

static void send(const char *events)
{
	qt_qmp("{\"execute\":\"input-send-event\",\"arguments\":{\"events\":[%s]}}", events);
}

/* These events and no others, all from one device. Returns that device. */
static unsigned expect(const char *what, const char *events, unsigned keyboard, const struct event *want, unsigned n)
{
	struct mk_input e;
	unsigned good = 0, others = 0, id = 0;
	uint64_t end;

	send(events);
	for (end = qt_now() + 50000000; qt_now() < end; qt_run(500))
		while (mk_input_read(&e) > 0) {
			if (e.type == MK_ATTACH)
				continue;
			if (good < n && e.type == MK_REPORT && !e.keyboard == !keyboard && e.page == want[good].page &&
			    e.usage == want[good].usage && e.value == want[good].value && e.flags == want[good].flags &&
			    (!good || e.id == id))
				good++;
			else
				others++;
			id = e.id;
		}
	qt_check(good == n && !others, "%s: %u of %u events, %u others", what, good, n, others);
	return id;
}

#define KEY(name, down) "{\"type\":\"key\",\"data\":{\"down\":" down ",\"key\":{\"type\":\"qcode\",\"data\":\"" name "\"}}}"
#define AXIS(kind, axis, value) "{\"type\":\"" kind "\",\"data\":{\"axis\":\"" axis "\",\"value\":" value "}}"

static void input(void)
{
	static const struct event down[] = { { 7, 0x04, 1, 0 }, { 7, 0xe5, 1, 0 } };
	static const struct event up[] = { { 7, 0x04, 0, 0 }, { 7, 0xe5, 0, 0 } };
	static const struct event moved[] = { { 1, 0x30, 17, MK_INPUT_REL }, { 1, 0x31, -300, MK_INPUT_REL } };
	struct event placed[] = { { 1, 0x30, 4660, MK_INPUT_ABS }, { 1, 0x31, 32767, MK_INPUT_ABS } };
	unsigned long irqs = qt_interrupts(NULL);
	unsigned keyboard, mouse, tablet;
	struct mk_input e;

	if (!qt_check(qt_bound("vioinput") == 3 && qt_bound("inputmap") == 3, "three devices are bound"))
		return;
	running();
	keyboard = expect("two keys down", KEY("a", "true") "," KEY("shift_r", "true"), 1, down, 2);
	expect("two keys up", KEY("a", "false") "," KEY("shift_r", "false"), 1, up, 2);
	mouse = expect("the mouse moves", AXIS("rel", "x", "17") "," AXIS("rel", "y", "-300"), 0, moved, 2);
	if (qt_fault("other-place"))
		placed[0].value++;
	tablet = expect("the tablet has a position", AXIS("abs", "x", "4660") "," AXIS("abs", "y", "32767"), 0, placed, 2);
	qt_check(keyboard != mouse && mouse != tablet && keyboard != tablet, "from devices %u, %u and %u", keyboard,
		 mouse, tablet);
	irqs = qt_interrupts(NULL) - irqs;
	qt_check(irqs >= 4, "%lu interrupts for 4 reports", irqs);
	/* A report is on its way. */
	send(KEY("a", "true"));
	qt_unbind("vioinput");
	while (mk_input_read(&e) > 0)
		;
	send(KEY("a", "false") "," AXIS("rel", "x", "5") "," AXIS("abs", "x", "6"));
	qt_run(20000);
	qt_check(!mk_input_read(&e), "no more events after the unbind");
	stopped();
}

/* ---- balloon, cipher, shared directory ------------------------------------------------ */

static void put(uint8_t *p, uint32_t v, unsigned bytes)
{
	for (; bytes; bytes--, v >>= 8)
		*p++ = (uint8_t)v;
}

static uint32_t get(const uint8_t *p)
{
	return p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24;
}

/* The unit whose driver reports this size: a state, no storage, or a tag */
static int unit(unsigned long size)
{
	int i;

	for (i = 0; i < mk_gio_units(); i++)
		if (mk_gio_size(i) == size)
			return i;
	qt_fatal("no unit of size %lu", size);
}

static void balloon(void)
{
	int u = unit(BALLOON_STATE_SIZE);
	uint8_t pages[4], state[BALLOON_STATE_SIZE];
	const char *reply;
	unsigned target;

	qt_qmp("{\"execute\": \"balloon\", \"arguments\": {\"value\": %llu}}",
	       (unsigned long long)qt_case->board->ram_size - 100 * BALLOON_PAGE);
	qt_run(1000);
	qt_check(mk_gio(u, UDI_GIO_OP_READ, 0, state, sizeof state, MS) == UDI_OK, "balloon: state");
	target = get(state);
	put(pages, 60, 4);
	qt_check(target == 100 && mk_gio(u, BALLOON_OP_INFLATE, 0, pages, 4, MS) == UDI_OK && get(pages) == 60,
		 "balloon: %u pages wanted, %u given", target, get(pages));
	reply = qt_qmp("{\"execute\": \"query-balloon\"}");
	reply = strstr(reply, "\"actual\": ");
	qt_check(reply && strtoull(reply + 10, NULL, 10) == qt_case->board->ram_size - 60 * BALLOON_PAGE,
		 "balloon: QEMU has them");
	put(pages, 1, 3);
	qt_check(mk_gio(u, BALLOON_OP_INFLATE, 0, pages, 3, MS) == UDI_STAT_NOT_UNDERSTOOD, "balloon: a bad length is refused");
}

/* AES-128-CBC, the first two blocks of NIST SP 800-38A F.2.1 */
static void cipher(void)
{
	static const uint8_t key[16] = { 0x2b, 0x7e, 0x15, 0x16, 0x28, 0xae, 0xd2, 0xa6,
					 0xab, 0xf7, 0x15, 0x88, 0x09, 0xcf, 0x4f, 0x3c };
	static const uint8_t plain[32] = { 0x6b, 0xc1, 0xbe, 0xe2, 0x2e, 0x40, 0x9f, 0x96, 0xe9, 0x3d, 0x7e,
					   0x11, 0x73, 0x93, 0x17, 0x2a, 0xae, 0x2d, 0x8a, 0x57, 0x1e, 0x03,
					   0xac, 0x9c, 0x9e, 0xb7, 0x6f, 0xac, 0x45, 0xaf, 0x8e, 0x51 };
	static const uint8_t secret[32] = { 0x76, 0x49, 0xab, 0xac, 0x81, 0x19, 0xb2, 0x46, 0xce, 0xe9, 0x8e,
					    0x9b, 0x12, 0xe9, 0x19, 0x7d, 0x50, 0x86, 0xcb, 0x9b, 0x50, 0x72,
					    0x19, 0xee, 0x95, 0xdb, 0x11, 0x3a, 0x91, 0x76, 0x78, 0xb2 };
	uint8_t open[VIOCRYPTO_OPEN_KEY + 16], data[VIOCRYPTO_BLOCK + 32];
	unsigned i, status;
	unsigned long session = 0, actual;
	int u = unit(0);

	put(open, VIOCRYPTO_AES_CBC, 4);
	put(open + 4, VIOCRYPTO_ENCRYPT, 4);
	memcpy(open + VIOCRYPTO_OPEN_KEY, key, 16);
	if (mk_gio_start(u, 0, VIOCRYPTO_OP_OPEN, 0, open, sizeof open) ||
	    !QT_WAIT(mk_gio_done(u, 0, &status, &actual), MS))
		qt_fatal("crypto: no answer");
	if (qt_check(status == UDI_OK && actual == 4, "crypto: a session"))
		session = get(open);
	for (i = 0; i < 16; i++)
		data[i] = (uint8_t)i;
	memcpy(data + 16, plain, 32);
	qt_check(mk_gio(u, VIOCRYPTO_OP_CRYPT, session, data, sizeof data, MS) == UDI_OK && !memcmp(data + 16, secret, 32),
		 "crypto: two blocks as NIST has them");
	qt_check(mk_gio(u, VIOCRYPTO_OP_CRYPT, session + 1, data, sizeof data, MS) == UDI_STAT_INVALID_STATE &&
		 mk_gio(u, VIOCRYPTO_OP_CLOSE, session, NULL, 0, MS) == UDI_OK,
		 "crypto: another session is refused, this one closes");
}

/* 9P2000.L. Messages start with size[4] type[1] tag[2]. */
static uint8_t msg[V9P_MSIZE];

static bool rpc(int u, unsigned type, unsigned size)
{
	unsigned status;
	unsigned long actual;

	put(msg, size, 4);
	msg[4] = (uint8_t)type;
	put(msg + 5, type == 100 ? 0xffff : 1, 2);
	if (mk_gio_start(u, 0, V9P_OP_RPC, 0, msg, sizeof msg) || !QT_WAIT(mk_gio_done(u, 0, &status, &actual), MS))
		qt_fatal("9p: no answer");
	return status == UDI_OK && actual == get(msg) && msg[4] == type + 1;
}

#define FILE_SIZE	9000u
static void share(void)
{
	static uint8_t want[FILE_SIZE];
	char tag[5] = "";
	int u = unit(5);
	unsigned status;

	qt_pattern(want, sizeof want, 21);
	if (qt_fault("changed-file"))
		want[8999] ^= 1;
	qt_save("file", want, sizeof want);
	if (qt_fault("changed-file"))
		want[8999] ^= 1;
	qt_check(mk_gio(u, UDI_GIO_OP_READ, 0, tag, 5, MS) == UDI_OK && !memcmp(tag, "share", 5), "9p: the mount tag");
	put(msg + 7, V9P_MSIZE, 4);
	put(msg + 11, 8, 2);
	memcpy(msg + 13, "9P2000.L", 8);
	qt_check(rpc(u, 100, 21), "9p: version");
	put(msg + 7, 1, 4);			/* attach: fid, afid, uname, aname, n_uname */
	put(msg + 11, 0xffffffff, 4);
	put(msg + 15, 0, 4);
	put(msg + 19, 0, 4);
	qt_check(rpc(u, 104, 23), "9p: attach");
	put(msg + 7, 1, 4);			/* walk: fid, newfid, names */
	put(msg + 11, 2, 4);
	put(msg + 15, 1, 2);
	put(msg + 17, 4, 2);
	memcpy(msg + 19, "file", 4);
	qt_check(rpc(u, 110, 23), "9p: walk");
	put(msg + 7, 2, 4);			/* lopen: fid, flags */
	put(msg + 11, 0, 4);
	qt_check(rpc(u, 12, 15), "9p: open");
	put(msg + 7, 2, 4);			/* read: fid, offset, count */
	put(msg + 11, 0, 4);
	put(msg + 15, 0, 4);
	put(msg + 19, FILE_SIZE, 4);
	qt_check(rpc(u, 116, 23) && get(msg + 7) == FILE_SIZE && !memcmp(msg + 11, want, FILE_SIZE),
		 "9p: a file of %u bytes", FILE_SIZE);
	put(msg, 6, 4);
	status = mk_gio(u, V9P_OP_RPC, 0, msg, sizeof msg, MS);
	qt_check(status == UDI_STAT_NOT_UNDERSTOOD, "9p: a message that is too short is refused");
}

static void more(void)
{
	unsigned i;

	if (!qt_check(qt_bound("udi_vioballoon") == 1 && qt_bound("udi_viocrypto") == 1 && qt_bound("vio9p") == 1 &&
		      QT_WAIT(mk_gio_units() == 3, MS), "three drivers are bound"))
		return;
	running();
	balloon();
	cipher();
	share();
	for (i = 0; qt_case->devices[i]; i++)
		qt_check(qt_interrupts(qt_case->devices[i]->name) > 0, "%s: %lu interrupts", qt_case->devices[i]->name,
			 qt_interrupts(qt_case->devices[i]->name));
	qt_unbind("udi_vioballoon");
	qt_unbind("udi_viocrypto");
	qt_unbind("vio9p");
	stopped();
}

/* ---- slots that a driver must not take --------------------------------------------------- */

#define FEATURES	0x10
#define QUEUE_MAX	0x34
#define FAILED		0x80

static struct qt_device subject;	/* the last slot. It has a random number generator. */
static uint8_t writes[64];		/* to its status register */

/* Enumerate again: does a driver take the subject? */
static bool taken(void)
{
	qt_record("slot2", 0, STATUS, writes, sizeof writes);
	qt_rescan();
	qt_run(1500000);
	return qt_bound("viorng") != 0;
}

/* With this value in a register, no driver takes it. One that has begun to use the
 * device says so and resets it, any other has not written to it. */
static void refuse(const char *what, unsigned offset, uint32_t value, unsigned skip, unsigned count, bool begun)
{
	bool bound;
	size_t n;

	if (!qt_fault("nothing-wrong")) {
		qt_inject("slot2", 0, offset, value, count);
		qt_inject_skip(skip);
	}
	bound = taken();
	n = qt_recorded();
	qt_check(!bound && (count == ~0u || !qt_injections_left()) &&
		 (begun ? n >= 2 && n <= sizeof writes && writes[n - 2] == FAILED && !writes[n - 1] : !n),
		 "%s: refused, %zu writes to the status", what, n);
	qt_inject("slot2", 0, offset, 0, 0);
}

static void refused(void)
{
	static uint8_t in[16], out[16];
	struct mk_rng_result r = { 0 };
	size_t n;

	qt_check(qt_bound("viorng") == 1 && !qt_bound("vioblk") && !qt_bound("vioscsi"),
		 "a driver for the last slot, none for an empty one and for one with another device than announced");
	qt_record("slot1", 0, STATUS, writes, sizeof writes);
	qt_rescan();
	qt_run(10000);
	n = qt_recorded();
	qt_check(!n && !reg(qt_case->devices[1], STATUS), "%zu writes to the status of that other device", n);
	qt_unbind("viorng");

	refuse("no magic number", 0, 0x12345678, 0, ~0u, false);
	refuse("version 3", VERSION, 3, 0, ~0u, false);
	refuse("no device", DEVICE_ID, 0, 0, ~0u, false);
	refuse("a reset that does not end", STATUS, 1, 0, ~0u, true);
	refuse("no queue", QUEUE_MAX, 0, 0, 1, true);
	if (!strstr(qt_case->name, "legacy")) {
		/* The second word of the features, and the status after they are chosen */
		refuse("no VIRTIO_F_VERSION_1", FEATURES, 0, 1, 1, true);
		refuse("features not accepted", STATUS, 3, 1, 1, true);
	}
	subject.regs[0].size = 0xfc;
	qt_check(!taken() && !qt_recorded(), "too few registers: refused");
	subject.regs[0].size = 0x200;
	subject.irqs[0].kind = QT_IRQ_NONE;
	qt_check(!taken() && qt_recorded() && !reg(&subject, STATUS), "no interrupt: refused");
	subject.irqs[0].kind = QT_IRQ_LINE;

	/* Nothing of that has harmed it. */
	if (!qt_check(taken() && qt_recorded() && QT_WAIT(mk_rng_ready(), MS), "the driver binds again"))
		return;
	if (mk_rng_start(0, in, out, sizeof out, 0) || !QT_WAIT(mk_rng_done(&r), MS))
		qt_fatal("rng: no answer");
	qt_check(r.ok && r.size == sizeof out && memcmp(in, out, sizeof out), "and delivers");
	/* InterruptStatus reads as all ones when the device has disappeared. */
	qt_inject("slot2", 0, ISR, 0xffffffff, 1);
	if (mk_rng_start(0, in, out, sizeof out, 0) || !QT_WAIT(mk_rng_done(&r), MS))
		qt_fatal("rng: no answer");
	qt_check(!r.ok && !qt_injections_left(), "a device that is gone: the request fails (status %u)", r.status);
	qt_unbind("viorng");
	stopped();
}

/* ---- the boards --------------------------------------------------------------------- */

/* Slots of one board: the first four. QEMU's -device picks them by bus number. */
#define SLOT(n, first, step, irq, id) { \
	.name = "slot" #n, .compatible = { "virtio,mmio" }, \
	.regs = { { .base = (first) + (n) * (step), .size = 0x200 } }, .irqs = { irq(n) }, \
	.attrs = { QT_U32("virtio_device_id", id) } }
#define SLOTS(board, first, step, irq) \
	static const struct qt_device board##_storage[] = { \
		SLOT(0, first, step, irq, BLK), SLOT(1, first, step, irq, SCSI), \
		SLOT(2, first, step, irq, NET), SLOT(3, first, step, irq, RNG) }; \
	static const struct qt_device board##_console[] = { \
		SLOT(0, first, step, irq, CONSOLE), SLOT(1, first, step, irq, GPU) }; \
	static const struct qt_device board##_input[] = { \
		SLOT(0, first, step, irq, INPUT), SLOT(1, first, step, irq, INPUT), SLOT(2, first, step, irq, INPUT) }; \
	static const struct qt_device board##_more[] __attribute__((unused)) = { \
		SLOT(0, first, step, irq, BALLOON), SLOT(1, first, step, irq, CRYPTO), SLOT(2, first, step, irq, P9) }

/* The interrupt of slot n */
#define FROM_0(n)	QT_LINE(n)
#define FROM_40(n)	QT_LINE(40 + (n))
#define FROM_111(n)	QT_LINE(111 + (n))
/* The inputs of this CPU have names, so they cannot be intercepted. */
#define OR1K_IRQ(n)	QT_PENDING(0x97000000 + (n) * 0x1000 + ISR, 3)

SLOTS(microvm, 0xfeb00000, 0x200, FROM_0);
SLOTS(m68k, 0xff010000, 0x200, FROM_0);
SLOTS(or1k, 0x97000000, 0x1000, OR1K_IRQ);
SLOTS(a9, 0x10013000, 0x200, FROM_40);
SLOTS(a15, 0x1c130000, 0x200, FROM_40);
SLOTS(versal, 0xa0000000, 0x200, FROM_111);

/* An empty slot that is announced as a disk, one with a random number generator
 * announced as a SCSI adapter, and one that is what it says */
static const struct qt_device empty = SLOT(0, 0xfeb00000, 0x200, FROM_0, BLK);
static const struct qt_device other = SLOT(1, 0xfeb00000, 0x200, FROM_0, SCSI);
static struct qt_device subject = SLOT(2, 0xfeb00000, 0x200, FROM_0, RNG);

static const struct qt_board microvm_board = {
	.name = "microvm", .qemu = "x86_64", .machine = "microvm", .ram_size = 64 << 20,
	.intercept = { .path = "/machine/unattached/device[3]" },	/* the second I/O APIC */
};
static const struct qt_board m68k_board = {
	.name = "m68k-virt", .qemu = "m68k", .machine = "virt", .ram_size = 64 << 20,
	.intercept = { .path = "/machine/unattached/device[3]" },	/* the second Goldfish PIC */
};
static const struct qt_board or1k_board = {
	.name = "or1k-virt", .qemu = "or1k", .machine = "virt", .ram_size = 64 << 20, .private_ram = true,
};
static const struct qt_board a9_board = {
	.name = "vexpress-a9", .qemu = "arm", .machine = "vexpress-a9", .args = QT_LIST("-audio", "none"),
	.ram_base = 0x60000000, .ram_size = 64 << 20, .intercept = { .path = "/machine/unattached/device[1]/gic" },
};
static const struct qt_board a15_board = {
	.name = "vexpress-a15", .qemu = "arm", .machine = "vexpress-a15", .args = QT_LIST("-audio", "none"),
	.ram_base = 0x80000000, .ram_size = 64 << 20, .intercept = { .path = "/machine/unattached/device[1]/gic" },
};
static const struct qt_board versal_board = {
	.name = "versal", .qemu = "aarch64", .machine = "xlnx-versal-virt",
	.ram_size = 256 << 20, .intercept = { .path = "/machine/xlnx-versal/apu-gic" },
};

#define LAYOUT(legacy)	"-global", "virtio-mmio.force-legacy=" legacy
#define BUS(n)		"bus=virtio-mmio-bus." #n
#define DISK(name) \
	"-drive", "if=none,id=" name ",format=raw,file.driver=blkdebug,file.image.driver=file," \
	"file.image.filename={dir}/" name ".img,file.inject-error.0.event=read_aio,file.inject-error.0.sector=1500"

#define CASE(kind, case_name, on, prefix, legacy, ...) { \
	.name = case_name, .board = &on, .run = kind, .args = QT_LIST(LAYOUT(legacy), __VA_ARGS__), \
	.devices = QT_DEVICES(PICK_##kind(prefix)), .links = { LINK_##kind }, .prepare = PREPARE_##kind }
#define PICK_storage(p)	&p##_storage[0], &p##_storage[1], &p##_storage[2], &p##_storage[3]
#define PICK_console(p)	&p##_console[0], &p##_console[1]
#define PICK_input(p)	&p##_input[0], &p##_input[1], &p##_input[2]
#define PICK_more(p)	&p##_more[0], &p##_more[1], &p##_more[2]
#define LINK_storage	"wire"
#define LINK_console	"line"
#define LINK_input	NULL
#define LINK_more	NULL
#define PREPARE_storage	images
#define PREPARE_console	NULL
#define PREPARE_input	NULL
#define PREPARE_more	NULL

#define REFUSED(case_name, legacy) { \
	.name = case_name, .board = &microvm_board, .run = refused, .devices = QT_DEVICES(&empty, &other, &subject), \
	.args = QT_LIST(LAYOUT(legacy), "-device", "virtio-rng-device," BUS(1), "-device", "virtio-rng-device," BUS(2)) }

#define BASIC(name, on, prefix, legacy) \
	CASE(storage, name "-storage", on, prefix, legacy, DISK("blk"), "-device", "virtio-blk-device,drive=blk," BUS(0), \
	     DISK("scsi"), "-device", "virtio-scsi-device," BUS(1), "-device", "scsi-hd,drive=scsi", \
	     "-netdev", "socket,id=net,fd={link:wire}", \
	     "-device", "virtio-net-device,netdev=net,mac=52:54:00:12:34:56," BUS(2), \
	     "-device", "virtio-rng-device," BUS(3)), \
	CASE(console, name "-console", on, prefix, legacy, "-chardev", "socket,id=line,fd={link:line}", \
	     "-device", "virtio-serial-device,id=ports," BUS(0), "-device", "virtconsole,chardev=line,bus=ports.0", \
	     "-device", "virtio-gpu-device,id=gpu," BUS(1)), \
	CASE(input, name "-input", on, prefix, legacy, "-device", "virtio-keyboard-device," BUS(0), \
	     "-device", "virtio-mouse-device," BUS(1), "-device", "virtio-tablet-device," BUS(2))
#define MORE(name, on, prefix, legacy) \
	CASE(more, name "-more", on, prefix, legacy, "-device", "virtio-balloon-device," BUS(0), \
	     "-object", "cryptodev-backend-builtin,id=aes", "-device", "virtio-crypto-device,cryptodev=aes," BUS(1), \
	     "-fsdev", "local,id=dir,path={dir},security_model=none,readonly=on", \
	     "-device", "virtio-9p-device,fsdev=dir,mount_tag=share," BUS(2))

const struct qt_case qt_cases[] = {
	BASIC("microvm", microvm_board, microvm, "off"),
	MORE("microvm", microvm_board, microvm, "off"),
	REFUSED("microvm-refused", "off"),
	BASIC("microvm-legacy", microvm_board, microvm, "on"),
	MORE("microvm-legacy", microvm_board, microvm, "on"),
	REFUSED("microvm-legacy-refused", "on"),
	/* These two boards have the modern layout whatever is asked for. */
	BASIC("m68k", m68k_board, m68k, "on"),
	MORE("m68k", m68k_board, m68k, "on"),
	BASIC("or1k", or1k_board, or1k, "on"),
	BASIC("vexpress-a9", a9_board, a9, "off"),
	BASIC("vexpress-a9-legacy", a9_board, a9, "on"),
	BASIC("vexpress-a15-legacy", a15_board, a15, "on"),
	BASIC("versal", versal_board, versal, "off"),
	BASIC("versal-legacy", versal_board, versal, "on"),
	{0}
};
