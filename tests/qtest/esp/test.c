/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * udi_esp on the boards that have a 53C9x of their own: behind the DMA engine
 * of Sun's sun4m, on a DMA channel of the MIPS Jazz R4030, and without DMA in
 * the Quadra 800. Four disks and a CD, through the SCSI disk client.
 */
#include <stdio.h>
#include <string.h>
#include <udi.h>
#include "boards.h"
#define SCSIMAP_PASSTHRU
#include "../../../udiref-2001-09-30/mapper/common/disk/smap_disk.h"

#define BLOCK		512u
#define GUARD		64u
#define NEW		21u		/* seed of what disk 1 is overwritten with */
#define BAD_BLOCK	100u		/* of disk 5 */
#define EIO_SENSE	0x0b0006u	/* what QEMU makes of an I/O error */
#define RESET_SENSE	0x062900u

/* chip registers, times the spacing of the board */
#define FIFO		2
#define STATUS		4
#define FIFO_FLAGS	7
#define CONFIG1		8
#define INT_PARITY	0xa1		/* STATUS: interrupt, parity error, data in */

/* The index plus 1 is the seed and in the name. */
static const struct { unsigned bsize, blocks, target, lun; } disks[] = {
	{ 512, 400, 0, 0 },
	{ 512, 301, 1, 0 },
	{ 512, 102, 1, 5 },
	{ 2048, 51, 3, 0 },
	{ 512, 305, 4, 0 },
};
#define NDISKS		(sizeof disks / sizeof *disks)

static uint8_t image[400 * BLOCK], fresh[400 * BLOCK], other[400 * BLOCK];
static uint8_t buf[SMAP_MAX_XFER + GUARD], buf2[SMAP_MAX_XFER];
static unsigned unit[NDISKS + 1];		/* by disk number, from 1 */
static const char *driver;
static unsigned spacing, window;		/* of the registers; of a transfer */

/* ---- the drives ---------------------------------------------------------------- */

static const char *file_name(unsigned disk)
{
	static char name[16];

	snprintf(name, sizeof name, "disk%u.img", disk);
	return name;
}

static size_t size_of(unsigned disk)
{
	return (size_t)disks[disk - 1].bsize * disks[disk - 1].blocks;
}

static void prepare(void)
{
	static const char errors[] =
		"[inject-error]\nevent = \"read_aio\"\nerrno = \"5\"\nsector = \"100\"\n";
	unsigned d;

	for (d = 1; d <= NDISKS; d++) {
		qt_pattern(image, size_of(d), d);
		if (d == 2 && qt_fault("changed-disk"))
			image[200 * BLOCK + 77] ^= 1;
		qt_save(file_name(d), image, size_of(d));
	}
	qt_save("errors", errors, sizeof errors - 1);
}

#define NAMED(n)	",vendor=UDI-X,product=MKESP-" #n ",ver=1.0"
#define DRIVES									\
	QT_LIST("-drive", "if=none,id=d1,format=raw,file={dir}/disk1.img",	\
		"-drive", "if=none,id=d2,format=raw,file={dir}/disk2.img,readonly=on", \
		"-drive", "if=none,id=d3,format=raw,file={dir}/disk3.img,readonly=on", \
		"-drive", "if=none,id=d4,format=raw,file={dir}/disk4.img,media=cdrom", \
		"-drive", "if=none,id=d5,driver=raw,file.driver=blkdebug,file.config={dir}/errors," \
			  "file.image.driver=file,file.image.filename={dir}/disk5.img,readonly=on", \
		"-device", "scsi-hd,drive=d1,scsi-id=0,lun=0" NAMED(1),		\
		"-device", "scsi-hd,drive=d2,scsi-id=1,lun=0" NAMED(2),		\
		"-device", "scsi-hd,drive=d3,scsi-id=1,lun=5" NAMED(3),		\
		"-device", "scsi-cd,drive=d4,scsi-id=3,lun=0" NAMED(4),		\
		"-device", "scsi-hd,drive=d5,scsi-id=4,lun=0" NAMED(5))

/* ---- access -------------------------------------------------------------------- */

static bool rest_untouched(size_t from)
{
	for (; from < sizeof buf; from++)
		if (buf[from] != 0xee)
			return false;
	return true;
}

static int finish(unsigned disk, uint32_t *sense, unsigned ms)
{
	int r = -7;

	(void)QT_WAIT((r = smap_poll(unit[disk], sense)) != -7, ms);
	return r;
}

/* n blocks at lba, compared with the contents that the disk should have. */
static bool reads(unsigned disk, const uint8_t *data, unsigned lba, unsigned n)
{
	size_t bs = disks[disk - 1].bsize;
	uint32_t sense = 0;
	int r;

	memset(buf, 0xee, sizeof buf);
	r = smap_read(unit[disk], lba, 0, n, buf, &sense);
	if (r != (int)n || !rest_untouched(n * bs)) {
		qt_log("disk %u: read %u+%u: %d, sense %06x, or past its buffer", disk, lba, n, r, sense);
		return false;
	}
	if (memcmp(buf, data + lba * bs, n * bs)) {
		qt_log("disk %u: read %u+%u: wrong data", disk, lba, n);
		return false;
	}
	return true;
}

/* Transfers of 1 block to 64 KiB. */
static unsigned piece(unsigned disk, unsigned k, unsigned left)
{
	unsigned most = SMAP_MAX_XFER / disks[disk - 1].bsize;
	unsigned n = k % 3 == 0 ? most : 1 + k * 37 % most;

	return n < left ? n : left;
}

static bool whole_disk(unsigned disk, const uint8_t *data)
{
	unsigned lba, n, k, blocks = disks[disk - 1].blocks;

	for (lba = k = 0; lba < blocks; lba += n, k++) {
		n = piece(disk, k, blocks - lba);
		if (!reads(disk, data, lba, n))
			return false;
	}
	return true;
}

static bool reads_seed(unsigned disk, unsigned lba, unsigned n)
{
	qt_pattern(image, size_of(disk), disk);
	return reads(disk, image, lba, n);
}

/* One CDB: the result, the bytes transferred and the sense data. */
static bool cdb(unsigned disk, const uint8_t *c, unsigned clen, unsigned dir, unsigned len, int rc,
		unsigned actual, uint32_t sense)
{
	uint32_t got = 0, s = 0;
	int r = smap_cdb(unit[disk], c, clen, dir, buf, len, &got, &s);

	if (r == rc && s == sense && (r != 0 || got == actual))
		return true;
	qt_log("disk %u, CDB %02x: %d, %u bytes, sense %06x, not %d, %u, %06x", disk, c[0], r, got, s, rc,
	       actual, sense);
	return false;
}

/* The next command to this disk finds that the bus was reset. */
static bool after_reset(unsigned disk, unsigned lba)
{
	uint32_t sense = 0;
	int r = smap_read(unit[disk], lba, 0, 1, buf, &sense);

	if (r != -4 || sense != RESET_SENSE) {
		qt_log("disk %u after a reset: %d, sense %06x", disk, r, sense);
		return false;
	}
	return disk == 1 ? reads(1, fresh, lba, 9) : reads_seed(disk, lba, 9);
}

/* ---- the checks -------------------------------------------------------------------- */

static unsigned ready_units(void)
{
	unsigned u, n = 0;

	for (u = 0; u < smap_units(); u++)
		n += smap_ready(u) != 0;
	return n;
}

static bool find_units(void)
{
	char name[40], want[18] = "UDI-X MKESP-0 1.0";
	uint32_t bs, lo, hi, flags;
	unsigned d, u;

	for (d = 1; d <= NDISKS; d++) {
		want[12] = (char)('0' + d);
		for (u = 0; u < smap_units(); u++)
			if (smap_ready(u) && !smap_ident(u, name, sizeof name) && !memcmp(name, want, sizeof want))
				break;
		if (u == smap_units() || smap_info(u, &bs, &lo, &hi, &flags) ||
		    bs != disks[d - 1].bsize || lo != disks[d - 1].blocks || hi) {
			qt_log("disk %u is missing or has the wrong size", d);
			return false;
		}
		unit[d] = u;
	}
	return true;
}

static bool bound(void)
{
	const struct qt_board *b = qt_case->board;

	if (b == &q800)
		driver = "udi_esp_mac", spacing = 16, window = 2048;
	else if (b == &magnum || b == &pica61)
		driver = "udi_esp_jazz", spacing = 1, window = 16384;
	else
		driver = "udi_esp_sbus", spacing = 4, window = 16384;
	(void)QT_WAIT(ready_units() == NDISKS, 15000);
	qt_run(100000);			/* let a unit that should not be there show up */
	return qt_check(qt_bound(driver) == 1 && qt_bound("scsimap") == 4 && qt_bound("scsimap_cd") == 1 &&
			ready_units() == NDISKS && find_units(),
			"the driver and its four disks and CD are bound, one at LUN 5");
}

static void contents(void)
{
	unsigned d;
	bool ok = true;

	for (d = 1; d <= 4; d++) {
		qt_pattern(image, size_of(d), d);
		ok = whole_disk(d, image) && ok;
	}
	qt_check(ok, "every block read, in pieces of 512 bytes to 64 KiB");
}

static void interrupts(void)
{
	unsigned long before = qt_interrupts("esp"), n;
	uint64_t start = qt_now();
	bool ok = reads_seed(2, 0, 128);

	/* one for each full window, and three without data */
	n = qt_interrupts("esp") - before;
	qt_check(ok && n >= SMAP_MAX_XFER / window + 3 && qt_now() - start < 100000000,
		 "64 KiB take %lu interrupts and less than 100 ms", n);
}

static void together(void)
{
	uint32_t s1 = 0, s2 = 0;
	unsigned k;
	bool ok = true;

	qt_pattern(image, size_of(2), 2);
	qt_pattern(other, size_of(3), 3);
	for (k = 0; ok && k < 8; k++) {
		ok = !smap_start(unit[2], SMAP_OP_READ, k * 13, 0, 128, buf) &&
		     !smap_start(unit[3], SMAP_OP_READ, k * 7, 0, 21, buf2) &&
		     finish(2, &s1, 15000) == 128 && finish(3, &s2, 15000) == 21 &&
		     !memcmp(buf, image + k * 13 * BLOCK, 128 * BLOCK) &&
		     !memcmp(buf2, other + k * 7 * BLOCK, 21 * BLOCK);
	}
	qt_check(ok, "8 pairs of reads at the same time do not mix");
}

/* All of disk 1 but its last block, then read with other CDBs. */
static void writes(void)
{
	static const uint8_t read16[16] = { 0x88, 0, 0, 0, 0, 0, 0, 0, 1, 2, 0, 0, 0, 40 };
	static const uint8_t read6[6] = { 0x08, 0, 1, 2, 3 };
	const unsigned end = disks[0].blocks - 1;
	unsigned lba, n, k;
	uint32_t sense = 0;
	bool ok;

	qt_pattern(fresh, end * BLOCK, NEW);
	qt_pattern(image, size_of(1), 1);
	memcpy(fresh + end * BLOCK, image + end * BLOCK, BLOCK);
	ok = !smap_arm_write(unit[1], end + 1, 0, "UDI-X MKESP-1 1.0");
	for (lba = k = 0; ok && lba < end; lba += n, k++) {
		n = piece(1, k, end - lba);
		memcpy(buf, fresh + lba * BLOCK, n * BLOCK);
		ok = smap_write(unit[1], lba, 0, n, buf, &sense) == (int)n;
	}
	qt_check(ok && !smap_flush(unit[1], &sense), "%u blocks written and flushed", lba);
	qt_qemu_finish();
	qt_load("disk1.img", 0, other, size_of(1));
	if (qt_fault("changed-write"))
		other[1000] ^= 1;
	qt_check(!memcmp(other, fresh, size_of(1)), "the image has them, and its last block of before");
	qt_check(whole_disk(1, fresh), "they are read back");
	memset(buf, 0xee, sizeof buf);
	ok = cdb(1, read16, 16, 1, 40 * BLOCK, 0, 40 * BLOCK, 0) && rest_untouched(40 * BLOCK) &&
	     !memcmp(buf, fresh + 0x102 * BLOCK, 40 * BLOCK);
	qt_check(ok && cdb(1, read6, 6, 1, 3 * BLOCK, 0, 3 * BLOCK, 0) &&
		 !memcmp(buf, fresh + 0x102 * BLOCK, 3 * BLOCK), "READ(16) and READ(6) work");
}

/* INQUIRY data of n bytes, with that much room or more. */
static bool inquiry(unsigned n, unsigned room)
{
	static const char id[] = "UDI-X   MKESP-2         1.0";
	uint8_t c[6] = { 0x12 };

	c[4] = (uint8_t)n;
	memset(buf, 0xee, sizeof buf);
	return cdb(2, c, 6, 1, room, 0, n, 0) && rest_untouched(n) &&
	       !memcmp(buf + 8, id, n < 8 + sizeof id ? n - 8 : sizeof id);
}

/* Without DMA, QEMU 8.2 notices the end of the data only when the CPU has read
 * the last byte from the port. The driver leaves a single byte in the FIFO to
 * the end, as the port may not be read for it on a real machine. So a reply
 * that is odd and also shorter than the room for it hangs in the model. */
static bool hangs(unsigned n, unsigned room)
{
	return window == 2048 && n < room && n % 2;
}

static void lengths(void)
{
	static const uint8_t report_luns[12] = { 0xa0, 0, 0, 0, 0, 0, 0, 0, 0x9c, 0x40 };
	static const uint8_t luns[24] = { 0, 0, 0, 16, [17] = 5 };
	static const uint8_t read9[10] = { 0x28, 0, 0, 0, 0, 77, 0, 0, 9 };
	static const uint8_t read100[10] = { 0x28, 0, 0, 0, 0, 77, 0, 0, 100 };
	unsigned n;
	bool ok;

	memset(buf, 0xee, sizeof buf);
	ok = cdb(2, report_luns, 12, 1, 40000, 0, sizeof luns, 0) && !memcmp(buf, luns, sizeof luns) &&
	     rest_untouched(sizeof luns);
	qt_check(ok, "24 bytes arrive in room for 40000");
	ok = inquiry(200, 40000) && inquiry(9, 9) && inquiry(15, 15) && inquiry(16, 16);
	for (n = 17; n <= 35; n++)
		ok = inquiry(n, n) && (hangs(n, n + 1) || inquiry(n, n + 1)) &&
		     (hangs(n, 40000) || inquiry(n, 40000)) && ok;
	qt_check(ok, "INQUIRY data of 9 to 200 bytes, even and odd, arrives to the last byte");

	memset(buf, 0xee, sizeof buf);
	ok = cdb(2, read9, 10, 1, 8 * BLOCK, -4, 0, 0) && cdb(2, read100, 10, 1, 8 * BLOCK, -4, 0, 0) &&
	     cdb(2, read9, 10, 0, 0, -4, 0, 0) && rest_untouched(0);
	qt_check(ok && reads_seed(2, 77, 9), "surplus data fails the command and stays out of the buffer");
}

static void errors(void)
{
	static const uint8_t unknown[10] = { 0x3f };
	static const uint8_t write1[10] = { 0x2a, 0, 0, 0, 0, 0, 0, 0, 1 };
	static const uint8_t write2[10] = { 0x2a, 0, 0, 0, 398 >> 8, 398 & 0xff, 0, 0, 2 };
	uint8_t c[10] = { 0x28, 0, 0, 0, 301 >> 8, 301 & 0xff, 0, 0, 1 };
	uint32_t sense = 0;
	int r;

	qt_check(cdb(2, c, 10, 1, BLOCK, -4, 0, 0x052100) && cdb(2, unknown, 10, 0, 0, -4, 0, 0x052000) &&
		 cdb(2, c, 6, 1, BLOCK, -4, 0, 0), "a bad address, command and CDB length are reported");
	r = smap_read(unit[5], BAD_BLOCK - 70, 0, 128, buf, &sense);
	qt_check(r == -4 && sense == EIO_SENSE && reads_seed(5, BAD_BLOCK - 70, 70) &&
		 reads_seed(5, BAD_BLOCK + 1, 128), "a block that cannot be read is reported (%d, %06x)", r, sense);
	r = smap_arm_write(unit[2], disks[1].blocks, 0, "UDI-X MKESP-2 1.0");
	memset(buf, 0x5a, BLOCK);
	qt_check(!r && cdb(2, write1, 10, 2, BLOCK, -5, 0, 0x072700), "write protection is reported");
	smap_disarm(unit[2]);

	/* A target that wants more than there is gets nothing for it. */
	memcpy(buf, fresh + 398 * BLOCK, BLOCK);
	qt_check(cdb(1, write2, 10, 2, BLOCK, -4, 0, 0) && after_reset(2, 250) && after_reset(5, 200),
		 "a write with too little data ends in a bus reset");
	r = smap_read(unit[1], 1, 0, 1, buf, &sense);
	qt_check(r == -4 && sense == RESET_SENSE && reads(1, fresh, 390, 10), "and leaves the last block alone");
}

/* A register shows an error once. The command fails, the bus is reset and
 * all goes on. */
static void device_error(const char *what, unsigned regset, uint32_t offset, uint32_t value, unsigned count)
{
	uint32_t sense = 0;
	int r;

	qt_inject("esp", regset, offset, value, count);
	r = smap_read(unit[2], 5, 0, 1, buf, &sense);
	qt_check(r == -4 && !sense && !qt_injections_left(), "%s fails the command (%d)", what, r);
	qt_inject("esp", regset, offset, 0, 0);
	qt_check(after_reset(2, 40), "and the next ones work");
	(void)smap_read(unit[1], 0, 0, 1, buf, &sense);	/* unit attention */
	(void)smap_read(unit[5], 0, 0, 1, buf, &sense);
}

static void device_errors(void)
{
	device_error("a parity error", 0, STATUS * spacing, INT_PARITY, 1);
	if (window == 2048)
		return;
	if (spacing == 4)		/* two reads before a transfer, one after it */
		device_error("a DMA error", 1, 0, 0xa0000002, 3);
	else
		device_error("a DMA error", 1, 8, 0x0201, 1);
}

/* The model of the Sun engine does not look at the direction. So let the end of
 * the data transfer go unnoticed for a while and look into the register. */
static uint32_t csr;

static void look_at_csr(void)
{
	csr = (uint32_t)qt_read(qt_case->devices[0]->regs[1].base, 4, QT_BIG);
	qt_inject("esp", 0, STATUS * spacing, 0, 0);
}

static uint32_t csr_during(bool write)
{
	bool ok;

	csr = 0;
	qt_inject("esp", 0, STATUS * spacing, write ? 0x90 : 0x91, 1);	/* the CDB is there */
	qt_inject_also("esp", 0, STATUS * spacing, 0, 5000);
	qt_after(5000, look_at_csr);
	memcpy(buf, fresh + 64 * BLOCK, BLOCK);
	if (write)
		ok = !smap_arm_write(unit[1], disks[0].blocks, 0, "UDI-X MKESP-1 1.0") &&
		     smap_write(unit[1], 64, 0, 1, buf, NULL) == 1;
	else
		ok = reads_seed(2, 60, 3);
	return ok && qt_unclaimed() ? csr & 0x300 : 0;
}

static void direction(void)
{
	uint32_t in = csr_during(false), out = csr_during(true);

	qt_check(in == 0x300 && out == 0x200, "the engine is told the direction (%x, %x)", in, out);
}

/* A real DMA2 may count with the lower 24 bits of the address only, and reads
 * ahead or rounds up. The model counts with 32 and is exact. */
static void address_counter(void)
{
	uint64_t reg = qt_case->devices[0]->regs[1].base + 4;
	uint32_t end;
	bool ok = reads_seed(2, 60, 3);

	/* one read of it for the CDB and one for the data */
	end = (uint32_t)qt_read(reg, 4, QT_BIG);
	qt_inject("esp", 1, 4, end ^ 0x01000000, 2);
	ok = ok && reads_seed(2, 60, 3) && !qt_injections_left();
	qt_inject("esp", 1, 4, (end + 16) ^ 0x01000000, 2);
	ok = ok && reads_seed(2, 60, 3) && !qt_injections_left();
	qt_inject("esp", 1, 4, 0, 0);
	qt_check(ok, "the upper 8 bits of the DMA address and read-ahead do not matter");
}

/* The chip's FIFO makes no progress for a while: the driver must not spin, and
 * must come back. */
static void slow_target(void)
{
	static const uint8_t inquiry17[6] = { 0x12, 0, 0, 0, 17 };
	uint64_t start = qt_now();
	bool ok;

	qt_inject("esp", 0, FIFO_FLAGS * spacing, 0, 90);
	ok = reads_seed(2, 9, 16);
	qt_check(ok && !qt_injections_left() && qt_now() - start > 2000000 && qt_now() - start < 50000000,
		 "a read waits %llu us for a slow target", (unsigned long long)(qt_now() - start) / 1000);
	start = qt_now();
	memcpy(buf, fresh + 64 * BLOCK, 16 * BLOCK);
	qt_inject("esp", 0, FIFO_FLAGS * spacing, 16, 90);
	ok = !smap_arm_write(unit[1], disks[0].blocks, 0, "UDI-X MKESP-1 1.0") &&
	     smap_write(unit[1], 64, 0, 16, buf, NULL) == 16;
	qt_check(ok && !qt_injections_left() && qt_now() - start > 2000000 && reads(1, fresh, 60, 30),
		 "and so does a write");

	/* what hangs() leaves out */
	start = qt_now();
	ok = cdb(2, inquiry17, 6, 1, 100, -4, 0, 0);
	qt_check(ok && qt_now() - start > 10000000000 && after_reset(2, 40) && after_reset(1, 1),
		 "one that never goes on is given up after %u s", (unsigned)((qt_now() - start) / 1000000000));
}

/* On a real chip a short reply of odd length ends with an interrupt and its last
 * byte in the FIFO. Read that byte from the port to have the model's interrupt,
 * and let the driver find it where it would be. */
static void last_byte(void)
{
	uint32_t byte = (uint32_t)qt_read(qt_case->devices[0]->regs[0].base + 0x100, 1, QT_BIG);

	qt_inject("esp", 0, FIFO_FLAGS * spacing, 1, 2);
	qt_inject_also("esp", 0, FIFO * spacing, byte, 1);
}

static void odd_reply(void)
{
	bool ok;

	qt_after(5000, last_byte);
	ok = inquiry(17, 100) && !qt_injections_left();
	qt_after(5000, last_byte);
	qt_check(ok && inquiry(35, 40000) && !qt_injections_left(),
		 "a short reply of odd length arrives to the last byte");
}

/* In a write the target changes the phase, and the chip's interrupt is already
 * cleared when the driver's timer looks. The data port would be a bus error. */
static unsigned count_then, count_later;
static bool looked;

static unsigned chip_count(void)
{
	uint64_t chip = qt_case->devices[0]->regs[0].base;

	return (unsigned)(qt_read(chip, 1, QT_BIG) | qt_read(chip + spacing, 1, QT_BIG) << 8);
}

static void other_phase(void)
{
	count_then = chip_count();
	qt_inject("esp", 0, STATUS * spacing, 3, 1000);
}

static void same_phase(void)
{
	count_later = chip_count();
	looked = qt_injections_left() > 0 && qt_injections_left() < 1000;
	qt_inject("esp", 0, STATUS * spacing, 0, 0);
}

static void phase_change(void)
{
	bool ok;

	memcpy(buf, fresh + 64 * BLOCK, 4 * BLOCK);
	qt_inject("esp", 0, FIFO_FLAGS * spacing, 0, 4);	/* the CDB passes */
	qt_inject_also("esp", 0, FIFO_FLAGS * spacing, 16, 1000);
	qt_after(5000, other_phase);
	qt_after(30000, same_phase);
	ok = !smap_arm_write(unit[1], disks[0].blocks, 0, "UDI-X MKESP-1 1.0") &&
	     smap_write(unit[1], 64, 0, 4, buf, NULL) == 4;
	qt_check(ok && looked && count_then == 4 * BLOCK && count_later == count_then && reads(1, fresh, 60, 30),
		 "the data port is left alone in another phase (%u, %u bytes to go)", count_then, count_later);
}

static void let_through(void) { qt_hold_interrupts(false); }

/* The interrupt of a command gets lost. Half a second after the driver gave up,
 * it is back. */
static void timeout(void)
{
	uint64_t start = qt_now();
	uint32_t sense = 0;
	unsigned ms;
	int r;

	qt_hold_interrupts(true);
	qt_after(20500000, let_through);
	r = smap_start(unit[2], SMAP_OP_READ, 0, 0, 128, buf);
	if (!r)
		r = finish(2, &sense, 30000);
	ms = (unsigned)((qt_now() - start) / 1000000);
	qt_check(r == -4 && !sense && ms >= 19000 && ms <= 21000, "a command that hangs ends after %u ms (%d)",
		 ms, r);
	qt_run(1000000);
	qt_check(after_reset(2, 250) && after_reset(5, 200), "and the next ones work");
}

static void unbind(void)
{
	uint32_t s2 = 0, s3 = 0;
	uint64_t start;
	int r2, r3;

	qt_hold_interrupts(true);
	r2 = smap_start(unit[2], SMAP_OP_READ, 0, 0, 128, buf);
	qt_run(2000);
	r3 = smap_start(unit[3], SMAP_OP_READ, 0, 0, 100, buf2);
	qt_run(2000);
	start = qt_now();
	qt_unbind_start(driver);
	qt_check(!r2 && !r3 && QT_WAIT(qt_unbound(), 5000) && !qt_bound(driver) && !qt_bound("scsimap") &&
		 !qt_bound("scsimap_cd"), "unbound within %u ms, one command on the bus and one waiting",
		 (unsigned)((qt_now() - start) / 1000000));
	r2 = smap_poll(unit[2], &s2);
	r3 = smap_poll(unit[3], &s3);
	qt_check(r2 < 0 && r3 < 0 && r2 != -7 && r3 != -7, "both have failed (%d, %d)", r2, r3);
	qt_hold_interrupts(false);
	qt_run(10000);
	qt_qemu_finish();
}

static void unchanged(void)
{
	unsigned d;
	bool ok = true;

	for (d = 2; d <= NDISKS; d++) {
		qt_pattern(image, size_of(d), d);
		if (d == 2 && qt_fault("changed-disk"))
			image[200 * BLOCK + 77] ^= 1;
		qt_load(file_name(d), 0, other, size_of(d));
		ok = !memcmp(image, other, size_of(d)) && ok;
	}
	qt_check(ok, "the read-only images are as they were");
}

static void data(void)
{
	if (!bound())
		return;
	contents();
	interrupts();
	together();
	writes();
	unbind();
	unchanged();
}

static void trouble(void)
{
	if (!bound())
		return;
	qt_pattern(fresh, size_of(1), 1);
	qt_check(!smap_arm_write(unit[1], disks[0].blocks, 0, "UDI-X MKESP-1 1.0"), "disk 1 may be written to");
	lengths();
	errors();
	device_errors();
	if (spacing == 4) {
		direction();
		address_counter();
	}
	if (window == 2048) {
		slow_target();
		phase_change();
		odd_reply();
	}
	timeout();
	unbind();
	unchanged();
}

/* The driver binds only to what it knows, and can come back. */
static void refused(void)
{
	if (!bound())
		return;
	qt_unbind(driver);
	qt_inject("esp", 0, CONFIG1 * spacing, 0xff, 1);
	qt_rescan();
	qt_run(2000000);
	qt_check(!qt_injections_left() && !qt_bound(driver), "a chip without its registers is refused");
	if (spacing == 4) {
		qt_inject("esp", 1, 0, 0x90000000, 1);
		qt_rescan();
		qt_run(2000000);
		qt_check(!qt_injections_left() && !qt_bound(driver), "an older DMA engine is refused");
	}
	qt_hold_interrupts(true);
	qt_rescan();
	qt_run(2000000);
	qt_check(!qt_bound(driver), "a chip that does not interrupt is refused");
	qt_hold_interrupts(false);
	qt_run(1000);
	qt_rescan();
	if (bound())
		contents();
	unbind();
}

#define CASE(name_, board_, device, run_)					\
	{ .name = name_, .board = &board_, .devices = QT_DEVICES(&device),	\
	  .args = DRIVES, .prepare = prepare, .run = run_ }

const struct qt_case qt_cases[] = {
	CASE("ss5", ss5, sun_low_esp, data),
	CASE("ss5-errors", ss5, sun_low_esp, trouble),
	CASE("ss5-refused", ss5, sun_low_esp, refused),
	CASE("ss20", ss20, ss20_esp, data),
	CASE("lx", lx, sun_low_esp, data),
	CASE("ss600mp", ss600mp, ss600_esp, data),
	CASE("magnum", magnum, jazz_esp, data),
	CASE("magnum-errors", magnum, jazz_esp, trouble),
	CASE("magnum-refused", magnum, jazz_esp, refused),
	CASE("pica61", pica61, jazz_esp, data),
	CASE("q800", q800, mac_esp, data),
	CASE("q800-errors", q800, mac_esp, trouble),
	CASE("q800-refused", q800, mac_esp, refused),
	{0}
};
