/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* virtio-scsi boot: one read-only disk behind udi_vioscsi and the SCSI disk
 * mapper. disk_image.py fills the image; every sector names its disk and its
 * LBA. The last check unbinds the driver with a read outstanding. */
#define SCSIMAP_PASSTHRU
#include <udi_env.h>
#include "mk.h"
#include "mk_udi.h"
#include "smap_disk.h"

/* Keep in step with run-qemu.sh. */
#define TAG	9
#define BLOCKS	4096U
#define IDENT	"UDI-X MKVIOSCSI 1.0"
#define SERIAL	"MKSCSI9"

#define BLOCK	512U
#define CHUNK	(SMAP_MAX_XFER / BLOCK)
#define TIMEOUT	5000			/* ms, per step */

/* in udi_MA.c; udi_env.h does not declare it */
void _udi_MA_unbind(_udi_dev_node_t *node, _udi_generic_call_t *callback, void *arg);

static mk_u8 buf[SMAP_MAX_XFER] __attribute__((aligned(16)));
static int passes;

static unsigned
put(mk_u8 *s, const char *text, unsigned v)
{
	char num[12];
	unsigned n = 0, k = 0;

	while (*text)
		s[n++] = (mk_u8)*text++;
	do
		num[k++] = (char)('0' + v % 10);
	while (v /= 10);
	while (k)
		s[n++] = (mk_u8)num[--k];
	return n;
}

/* The first bad LBA in buf, or -1. */
static int
bad_block(mk_u32 lba, unsigned count)
{
	mk_u8 want[BLOCK];
	unsigned i, k;

	for (k = 0; k < count; k++) {
		i = put(want, "MK-UDI-DISK ", TAG);
		i += put(want + i, " LBA ", lba + k);
		want[i++] = '\n';
		for (; i < BLOCK; i++)
			want[i] = (mk_u8)((lba + k) * 131 + i * 7 + TAG * 17);
		if (memcmp(buf + BLOCK * k, want, BLOCK) != 0)
			return (int)(lba + k);
	}
	return -1;
}

/* Wait for the transfer smap_start() began: -7 if it is still running. */
static int
finish(mk_u32 *sense)
{
	mk_u64 until = mk_ticks + TIMEOUT;
	int r;

	while ((r = smap_poll(0, sense)) == -7 && mk_ticks < until)
		mk_udi_run(1);
	return r;
}

static int
read_ok(mk_u32 lba, unsigned count)
{
	mk_u32 sense = 0;
	int r, bad = -1;

	memset(buf, 0xEE, sizeof buf);
	r = smap_start(0, SMAP_OP_READ, lba, 0, count, buf);
	if (r == 0)
		r = finish(&sense);
	if (r == (int)count)
		bad = bad_block(lba, count);
	if (r != (int)count || bad >= 0) {
		mk_printf("FAIL: vioscsi read LBA %u+%u: rc %d sense %06x, bad block %d\n",
			  lba, count, r, sense, bad);
		return 0;
	}
	return 1;
}

/* One data-in CDB with room for len bytes. The driver bounds the wait. */
static int
cdb(const mk_u8 *c, unsigned clen, unsigned len, int rc, unsigned actual, mk_u32 sense)
{
	mk_u32 got = 0, s = 0;
	unsigned i;
	int r;

	memset(buf, 0xEE, sizeof buf);
	r = smap_cdb(0, c, clen, len ? 1 : 0, buf, len, &got, &s);
	for (i = r ? 0 : got; i < len && buf[i] == 0xEE; i++)
		;
	if (r == rc && (r || got == actual) && s == sense && i >= len)
		return 1;
	mk_printf("FAIL: vioscsi CDB %02x: rc %d, %u bytes, sense %06x; "
		  "expected %d, %u, %06x\n", c[0], r, got, s, rc, actual, sense);
	return 0;
}

static mk_u32
be32(const mk_u8 *p)
{
	return (mk_u32)p[0] << 24 | (mk_u32)p[1] << 16 | (mk_u32)p[2] << 8 | p[3];
}

static int
identity(void)
{
	static const mk_u8 cap10[10] = { 0x25 };
	static const mk_u8 cap16[16] = { 0x9E, 0x10, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 32 };
	static const mk_u8 tur[6] = { 0 };
	mk_u32 bs, lo, hi, flags;
	char ident[40];

	if (smap_info(0, &bs, &lo, &hi, &flags) != 0 || bs != BLOCK || lo != BLOCKS ||
	    hi || flags != SMAP_READ_ONLY || smap_ident(0, ident, sizeof ident) != 0 ||
	    strlen(ident) != sizeof IDENT - 1 || memcmp(ident, IDENT, sizeof IDENT) != 0) {
		mk_printf("FAIL: vioscsi: not the expected disk\n");
		return 0;
	}
	if (!cdb(tur, 6, 0, 0, 0, 0) || !cdb(cap10, 10, 8, 0, 8, 0))
		return 0;
	if (be32(buf) != BLOCKS - 1 || be32(buf + 4) != BLOCK) {
		mk_printf("FAIL: vioscsi READ CAPACITY(10): last LBA %u\n", be32(buf));
		return 0;
	}
	if (!cdb(cap16, 16, 32, 0, 32, 0))
		return 0;
	if (be32(buf) || be32(buf + 4) != BLOCKS - 1 || be32(buf + 8) != BLOCK) {
		mk_printf("FAIL: vioscsi READ CAPACITY(16): last LBA %u\n", be32(buf + 4));
		return 0;
	}
	mk_printf("PASS: vioscsi \"%s\": %u blocks of %u bytes\n", ident, lo, bs);
	passes++;
	return 1;
}

/* Every block, in transfers of 1 to 128 blocks. */
static int
contents(void)
{
	mk_u32 lba;
	unsigned n, k = 0;

	for (lba = 0; lba < BLOCKS; lba += n, k++) {
		n = k % 3 == 0 ? CHUNK : 1 + k * 37 % CHUNK;
		if (n > BLOCKS - lba)
			n = BLOCKS - lba;
		if (!read_ok(lba, n))
			return 0;
	}
	if (!read_ok(BLOCKS - 1, 1))
		return 0;
	mk_printf("PASS: vioscsi all %u blocks verified in %u reads, last block alone too\n",
		  BLOCKS, k);
	passes++;
	return 1;
}

static int
bounds(void)
{
	mk_u8 c[10] = { 0x28 };
	mk_u32 sense;
	int past, across;

	past = smap_read(0, BLOCKS, 0, 1, buf, &sense);
	across = smap_read(0, BLOCKS - 1, 0, 2, buf, &sense);
	if (past != -3 || across != -3) {
		mk_printf("FAIL: vioscsi past-end reads: mapper rc %d, %d\n", past, across);
		return 0;
	}
	/* the same two from the device: LBA OUT OF RANGE */
	c[4] = BLOCKS >> 8;
	c[8] = 1;
	if (!cdb(c, 10, BLOCK, -4, 0, 0x052100))
		return 0;
	c[4] = (BLOCKS - 1) >> 8;
	c[5] = (BLOCKS - 1) & 0xFF;
	c[8] = 2;
	if (!cdb(c, 10, 2 * BLOCK, -4, 0, 0x052100))
		return 0;
	mk_printf("PASS: vioscsi past-end reads refused by mapper and device (sense 05/21/00)\n");
	passes++;
	return 1;
}

/* A command that transfers less than the buffer holds leaves a residual, which
 * must shorten the result. QEMU pads INQUIRY data to the allocation length, so
 * that is the exact size here. (A READ will not do: QEMU then transfers the
 * whole buffer and reports a negative residual, which the driver refuses.)
 * A buffer shorter than the transfer is an overrun, which has no sense data. */
static int
lengths(void)
{
	static const mk_u8 serial[6] = { 0x12, 1, 0x80, 0, 4 + sizeof SERIAL - 1, 0 };
	static const mk_u8 nine[10] = { 0x28, 0, 0, 0, 0, 77, 0, 0, 9 };
	static const unsigned room[2] = { 64, 3 * MK_PAGE };
	const unsigned n = sizeof SERIAL - 1;
	unsigned k;

	for (k = 0; k < 2; k++) {
		if (!cdb(serial, 6, room[k], 0, 4 + n, 0))
			return 0;
		if (buf[1] != 0x80 || buf[3] != n || memcmp(buf + 4, SERIAL, n) != 0) {
			mk_printf("FAIL: vioscsi: wrong serial number page\n");
			return 0;
		}
	}
	if (!cdb(nine, 10, 8 * BLOCK, -4, 0, 0) || !read_ok(77, 9))
		return 0;
	mk_printf("PASS: vioscsi residuals: %u of %u and of %u bytes; overrun fails\n",
		  4 + n, room[0], room[1]);
	passes++;
	return 1;
}

static int
refusals(void)
{
	static const mk_u8 write10[10] = { 0x2A, 0, 0, 0, 0, 0, 0, 0, 1 };
	static const mk_u8 sync10[10] = { 0x35 };
	static const mk_u8 short_read[6] = { 0x28 };
	mk_u32 sense;
	int r;

	r = smap_write(0, 0, 0, 1, buf, &sense);	/* not armed */
	if (r != -5) {
		mk_printf("FAIL: vioscsi write: mapper rc %d\n", r);
		return 0;
	}
	/* no data goes with it: the driver refuses by the opcode */
	if (!cdb(write10, 10, 0, -5, 0, 0x072700) || !cdb(sync10, 10, 0, -4, 0, 0x052000) ||
	    !cdb(short_read, 6, BLOCK, -4, 0, 0x052400) || !read_ok(0, 1))
		return 0;
	mk_printf("PASS: vioscsi write, unknown command and bad CDB length refused\n");
	passes++;
	return 1;
}

static void
unbound(void *arg)
{
	*(volatile int *)arg = 1;
}

static int
unbind(void)
{
	static volatile int done;
	_udi_driver_t *drv = _udi_driver_lookup_by_name("vioscsi");
	unsigned long before = mk_udi_heap_used();
	mk_u64 until = mk_ticks + TIMEOUT;
	mk_u32 sense = 0;
	int r;

	if (drv == NULL || UDI_QUEUE_EMPTY(&drv->node_list)) {
		mk_printf("FAIL: vioscsi: no driver instance to unbind\n");
		return 0;
	}
	/* run-qemu.sh limits the disk to 20 requests/s. Use up what it allows at
	 * once, so that the last read is still in progress at the unbind. */
	for (r = 0; r < 4; r++)
		if (!read_ok((mk_u32)r, 1))
			return 0;
	memset(buf, 0xEE, sizeof buf);
	r = smap_start(0, SMAP_OP_READ, 0, 0, CHUNK, buf);
	(void)mk_udi_poll();		/* takes the read to the device */
	_udi_MA_unbind(UDI_BASE_STRUCT(UDI_FIRST_ELEMENT(&drv->node_list), _udi_dev_node_t,
				       drv_node_list), unbound, (void *)&done);
	if (r == 0)
		r = finish(&sense);
	while (!done && mk_ticks < until)
		mk_udi_run(1);
	if (!done || r != (int)CHUNK || bad_block(0, CHUNK) >= 0 || smap_ready(0) ||
	    !UDI_QUEUE_EMPTY(&drv->node_list) || mk_udi_heap_used() + 17 * MK_PAGE > before) {
		mk_printf("FAIL: vioscsi unbind: done %d, read rc %d sense %06x, ready %d, "
			  "heap %lu -> %lu\n", done, r, sense, smap_ready(0), before,
			  mk_udi_heap_used());
		return 0;
	}
	mk_printf("PASS: vioscsi unbound after the read in progress, heap %lu -> %lu bytes\n",
		  before, mk_udi_heap_used());
	passes++;
	return 1;
}

static int
run(unsigned irq)
{
	mk_u64 until = mk_ticks + TIMEOUT;

	/* The disk came up during the bind, before mk_udi_start() returned. */
	while (!smap_ready(0) && mk_ticks < until)
		mk_udi_run(10);
	mk_udi_run(100);		/* let an unexpected second unit show up */
	mk_udi_report();
	if (smap_units() != 1 || !smap_ready(0)) {
		mk_printf("FAIL: vioscsi: %u unit(s), ready %d, expected one disk\n",
			  smap_units(), smap_ready(0));
		return 0;
	}
	if (!identity() || !contents() || !bounds() || !lengths() || !refusals())
		return 0;
	if (irq >= 16 || !mk_irq_count((int)irq)) {
		mk_printf("FAIL: no vioscsi interrupt on line %u\n", irq);
		return 0;
	}
	mk_printf("PASS: vioscsi IRQ %u delivered %lu interrupts\n", irq, mk_irq_count((int)irq));
	passes++;
	return unbind();
}

int
mk_vioscsi_tests(unsigned irq)
{
	int failed = !run(irq);

	mk_printf("MK VIOSCSI RESULT: %d passed, %d failed\n", passes, failed);
	return failed;
}
