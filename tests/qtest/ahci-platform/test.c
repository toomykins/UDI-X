/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * udi_ahci on the SATA controllers that QEMU's Arm boards have on their own
 * bus, with udi_sd and udi_sr above. The test compares all data with the image
 * files. Addresses and interrupts are those of the boards.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <udi.h>
#define UDI_X_BLK_VERSION 0x091
#include <udi_x_blk.h>
#include "boards/cubieboard.h"
#include "mk_block.h"

#define BLOCK	512u
#define COUNT	1024u			/* blocks with data at each end of a disk */
#define MB	(1ull << 20)
#define BAD	3000u			/* the block that QEMU cannot read */

/* offsets in the HBA's registers */
#define GHC	0x04
#define PORT(n)	(0x100 + 0x80 * (n))
#define PI	0x0c
#define CLB	0x00			/* and these in a port's */
#define CLBU	0x04
#define FBU	0x0c
#define IS	0x10
#define CMD	0x18
#define SCTL	0x2c
#define DMACR	0x70
#define CI	0x38
/* of the A10's PHY */
#define PHYCS0	0xc0
#define PHYCS1	0xc4
#define PHYCS2	0xc8
#define RWC	0xfc

#define HBFS	0x20000000u		/* in IS: host bus fatal error */

/* The model has 4 KiB of registers and takes 32-bit accesses. */
#define SATA(address, line, compat, ...) { \
	.name = "sata", .compatible = { compat }, \
	.regs = { { .base = address, .size = 0x1000, .widths = 4 } }, .irqs = { QT_LINE(line) }, \
	.attrs = { __VA_ARGS__ } }
#define WRITES	QT_BOOL("%ahci_allow_writes", true)
#define NCQ	QT_BOOL("%ahci_ncq", true)

static const struct qt_device a10_sata = SATA(0x01c18000, 56, "allwinner,sun4i-a10-ahci", WRITES);
static const struct qt_device calxeda_sata = SATA(0xffe08000, 83, "calxeda,hb-ahci", WRITES);
static const struct qt_device calxeda_sata_ro = SATA(0xffe08000, 83, "calxeda,hb-ahci");
/* Firmware describes this one by ACPI, as an AHCI controller of no vendor. */
static const struct qt_device sbsa_sata = SATA(0x60100000, 10, "generic-ahci", WRITES);
static const struct qt_device sbsa_sata_ncq = SATA(0x60100000, 10, "generic-ahci", WRITES, NCQ);
/* The hardware is a "ceva,ahci-1v84" with registers for its PHY and bus. The
 * model leaves those out, and the driver does not know them. */
static const struct qt_device zcu102_sata = SATA(0xfd0c0000, 133, "generic-ahci", WRITES);

static const struct qt_board highbank = {
	.name = "highbank", .qemu = "arm", .machine = "highbank", .ram_base = 0, .ram_size = 512 * MB,
	.intercept = { .path = "/machine/unattached/device[2]/gic" },
};
static const struct qt_board midway = {
	.name = "midway", .qemu = "arm", .machine = "midway", .ram_base = 0, .ram_size = 512 * MB,
	.intercept = { .path = "/machine/unattached/device[1]/gic" },
};
/* All its RAM is above 1 TiB. */
static const struct qt_board sbsa_ref = {
	.name = "sbsa-ref", .qemu = "aarch64", .machine = "sbsa-ref",
	.ram_base = 0x10000000000, .ram_size = 1024 * MB,
	.intercept = { .path = "/machine/unattached/device[4]" },
};
static const struct qt_board zcu102 = {
	.name = "xlnx-zcu102", .qemu = "aarch64", .machine = "xlnx-zcu102", .args = QT_LIST("-audio", "none"),
	.ram_base = 0, .ram_size = 1024 * MB,
	.intercept = { .path = "/machine/soc/gic" },
};

static uint8_t want[COUNT * BLOCK], got[COUNT * BLOCK + 16];

static uint64_t base(void)
{
	return qt_case->devices[0]->regs[0].base;
}
static uint32_t reg(uint32_t offset)
{
	return (uint32_t)qt_read(base() + offset, 4, QT_LITTLE);
}

/* ---- media ----------------------------------------------------------------- */

/* Data at both ends, with the seeds seed and seed + 1. */
static void make(const char *name, unsigned size_mb, unsigned seed)
{
	static uint8_t data[COUNT * BLOCK];

	qt_pattern(data, sizeof data, seed);
	if (qt_fault("changed-disk"))
		data[5 * BLOCK + 7] ^= 0x10;
	qt_save_sparse(name, data, sizeof data, size_mb * MB);
	qt_pattern(data, sizeof data, seed + 1);
	qt_patch(name, size_mb * MB - sizeof data, data, sizeof data);
}

static void prepare(void)
{
	char errors[100];
	int n = snprintf(errors, sizeof errors,
			 "[inject-error]\nevent = \"read_aio\"\nerrno = \"5\"\nsector = \"%u\"\n", BAD);

	make("disk.img", 64, 1);
	qt_save("errors.conf", errors, (size_t)n);
}

static void prepare_ports(void)
{
	make("disk.img", 64, 1);
	make("other.img", 5000, qt_fault("same-disk") ? 1 : 11);
	make("cd.img", 8, 21);
}

/* ---- transfers --------------------------------------------------------------- */

static bool reads(unsigned unit, unsigned lba, unsigned count, unsigned size, const uint8_t *data)
{
	int n;

	memset(got, 0xee, sizeof got);
	n = mk_block_read(unit, lba, count, got);
	return n == (int)count && !memcmp(got, data, count * size) && got[count * size] == 0xee;
}

static bool writes(unsigned unit, unsigned lba, unsigned count, const uint8_t *data)
{
	memcpy(got, data, count * BLOCK);
	return mk_ramdisk_op(unit, UDI_X_BLK_OP_WRITE, lba, count, got) == (int)count;
}

/* The unit with so many blocks. */
static int unit_of(unsigned blocks, unsigned size)
{
	struct mk_block_info info;
	unsigned unit;

	for (unit = 0; unit < mk_block_count(); unit++)
		if (!mk_block_info(unit, &info) && info.blocks_lo == blocks && !info.blocks_hi &&
		    info.block_size == size)
			return (int)unit;
	return -1;
}

static int bound(unsigned units, unsigned size_mb)
{
	int unit = -1;

	if (!qt_check(qt_bound("udi_ahci") == 1 && QT_WAIT(mk_block_count() >= units, 5000) &&
		      (unit = unit_of(size_mb * 2048, BLOCK)) >= 0, "the driver is bound, with a disk of %u MiB",
		      size_mb))
		return -1;
	return unit;
}

static const unsigned counts[] = { 1, 2, 7, 8, 9, 127, 128 };
#define SIZES (sizeof counts / sizeof *counts)

static void check_reads(int unit, unsigned size_mb, unsigned seed)
{
	unsigned i, lba = 0, blocks = size_mb * 2048;

	qt_pattern(want, sizeof want, seed);
	for (i = 0; i < SIZES; i++) {
		qt_check(reads((unsigned)unit, lba, counts[i], BLOCK, want + lba * BLOCK), "read %u blocks at %u",
			 counts[i], lba);
		lba += counts[i];
	}
	qt_pattern(want, sizeof want, seed + 1);
	qt_check(reads((unsigned)unit, blocks - 1, 1, BLOCK, want + (COUNT - 1) * BLOCK), "read the last block");
	qt_check(mk_block_read((unsigned)unit, blocks - 1, 2, got) == -3 &&
		 mk_block_read((unsigned)unit, blocks, 1, got) == -3, "reading past the end is refused");
}

/* Leaves the seed's data at 4096. */
static void check_writes(int unit, const char *image, unsigned seed)
{
	unsigned i, lba = 0;

	qt_pattern(want, sizeof want, seed);
	for (i = 0; i < SIZES; i++) {
		qt_check(writes((unsigned)unit, 4096 + lba, counts[i], want + lba * BLOCK), "write %u blocks",
			 counts[i]);
		lba += counts[i];
	}
	qt_check(mk_ramdisk_op((unsigned)unit, UDI_X_BLK_OP_FLUSH, 0, 0, NULL) == 0, "flush");
	qt_qemu_finish();
	qt_load(image, 4096 * BLOCK, got, lba * BLOCK);
	if (qt_fault("changed-write"))
		got[1000] ^= 1;
	qt_check(!memcmp(got, want, lba * BLOCK), "the image file has them");
	qt_load(image, 4095 * BLOCK, got, BLOCK);
	for (i = 0; i < BLOCK && !got[i]; i++)
		;
	qt_load(image, (uint64_t)(4096 + lba) * BLOCK, got, BLOCK);
	while (i < 2 * BLOCK && !got[i - BLOCK])
		i++;
	qt_check(i == 2 * BLOCK, "the blocks around them are untouched");
	qt_check(reads((unsigned)unit, 4096 + 3, 61, BLOCK, want + 3 * BLOCK), "read them back");
}

/* ---- errors --------------------------------------------------------------------- */

static void check_errors(int unit, unsigned port)
{
	uint32_t p = PORT(port);
	int n;

	qt_pattern(want, sizeof want, 1);
	n = mk_block_read((unsigned)unit, BAD - 4, 8, got);
	qt_check(n < 0, "a block that the disk cannot read is reported (%d)", n);
	qt_check(reads((unsigned)unit, 0, 8, BLOCK, want), "the next read works");
	/* After a failed queued command it takes one, as QEMU has no log of it. */
	qt_check(reg(p + SCTL) == (qt_case->devices[0] == &sbsa_sata_ncq ? 0x300 : 0),
		 "the link was reset only if that is needed");

	qt_write(base() + p + SCTL, 4, QT_LITTLE, 0);
	qt_inject("sata", 0, p + IS, HBFS, 1);
	n = mk_block_read((unsigned)unit, 8, 8, got);
	qt_check(!qt_injections_left() && (n < 0 || (n == 8 && !memcmp(got, want + 8 * BLOCK, 8 * BLOCK))),
		 "a bus error gives no wrong data (%d)", n);
	qt_check(reg(p + SCTL) == 0x300, "it led to a reset of the link");
	qt_check(reads((unsigned)unit, 0, 128, BLOCK, want), "the next read works");
}

/* ---- unbind ------------------------------------------------------------------------ */

static bool reading, waited;

static void unbind_now(void)
{
	qt_unbind_start("udi_ahci");
}
/* Until now the port must run, as its DMA goes to memory of the driver. */
static void let_go(void)
{
	waited = reading && !qt_unbound() && qt_bound("udi_ahci") == 1 && reg(PORT(0) + CMD) & 1;
	qt_inject("sata", 0, PORT(0) + CI, 0, 0);
}

/* Unbind while the HBA appears to be busy with a read for 20 ms. */
static void check_unbind(int unit)
{
	int n;

	qt_pattern(want, sizeof want, 1);
	memset(got, 0, sizeof got);
	qt_inject("sata", 0, PORT(0) + CI, 1, ~0u);
	qt_after(1000, unbind_now);
	qt_after(20000, let_go);
	reading = true;
	n = mk_block_read((unsigned)unit, 0, 128, got);
	reading = false;
	qt_check(n < 0 || (n == 128 && !memcmp(got, want, 128 * BLOCK)), "a read under way ends (%d)", n);
	qt_check(waited, "the controller stays bound until then, with the port running");
	qt_check(QT_WAIT(qt_unbound(), 10000) && !qt_bound("udi_ahci") && !qt_bound("udi_sd"),
		 "controller and disk are unbound");
	qt_check(!(reg(GHC) & 2) && !(reg(PORT(0) + CMD) & 0xc011), "the controller is stopped");
}

/* ---- the A10's own registers --------------------------------------------------------- */

/* QEMU's trace has every register write. */
static void check_a10_order(void)
{
	const uint32_t b = (uint32_t)base();
	bool powered = false, calibrated = false, ready = false, wrong = false, unset = false;
	uint32_t dmacr = 0, cmd = 0;
	unsigned starts = 0, others = 0, writes_seen = 0;
	char line[256];
	FILE *f;

	qt_qemu_finish();
	f = fopen(qt_path("guest-errors.log"), "r");
	if (!f)
		qt_fatal("QEMU's log cannot be read");
	while (fgets(line, sizeof line, f)) {
		const char *addr = strstr(line, " addr 0x"), *value = strstr(line, " value 0x");
		uint32_t a, v;

		if (strncmp(line, "memory_region_ops_write ", 24) || !addr || !value) {
			others++;
			qt_log("QEMU: %s", line);
			continue;
		}
		a = (uint32_t)strtoul(addr + 6, NULL, 16);
		v = (uint32_t)strtoul(value + 7, NULL, 16);
		if (a < b || a >= b + 0x1000)
			continue;
		a -= b;
		if (!writes_seen++)
			wrong |= a != RWC || v;
		if (a == PHYCS0 && v & 1u << 19)
			powered = true;
		if (a == PHYCS2 && v & 1u << 24) {
			wrong |= !powered;
			calibrated = true;
		}
		if (a == RWC && v == 7) {
			wrong |= !calibrated;
			ready = true;
		}
		if (a < PHYCS0 || a >= PORT(0))
			wrong |= !ready;
		if (a == GHC && v & 1)
			dmacr = 0;
		if (a == PORT(0) + DMACR)
			dmacr = v;
		if (a == PORT(0) + CMD) {
			if (v & 1 && !(cmd & 1)) {
				starts++;
				unset |= (dmacr & 0xffff) != 0x4433;
			}
			/* Each start needs them anew. */
			if (!(v & 1))
				dmacr = 0;
			cmd = v;
		}
	}
	fclose(f);
	qt_check(ready && !wrong, "the PHY is set up first, of %u register writes", writes_seen);
	qt_check(starts > 2 && !unset, "the DMA bursts are set before each of %u starts", starts);
	qt_check(!others, "no complaint of the model");
}

/* ---- cases ------------------------------------------------------------------------------ */

static void a10(void)
{
	int unit = bound(1, 64);

	if (unit < 0)
		return;
	/* The bits the PHY needs, and the model's "power is up" in PHYCS0. */
	qt_check(reg(PHYCS0) == 0x25bc0000 && reg(PHYCS1) == 0x10028680 && reg(PHYCS2) == 0x320 && reg(RWC) == 7,
		 "the PHY is set up");
	check_reads(unit, 64, 1);
	check_writes(unit, "disk.img", 3);
	check_errors(unit, 0);
	check_unbind(unit);
	check_a10_order();
}

static void a10_phy(void)
{
	int unit = bound(1, 64);
	static const struct { uint32_t offset, value; const char *what; } fault[] = {
		{ PHYCS0, 0, "power" }, { PHYCS2, 1u << 24, "calibration" },
	};
	unsigned i;

	if (unit < 0)
		return;
	for (i = 0; i < 2; i++) {
		qt_unbind("udi_ahci");
		qt_inject("sata", 0, fault[i].offset, fault[i].value, ~0u);
		qt_rescan();
		qt_run(500000);
		qt_check(!qt_bound("udi_ahci"), "without %s of the PHY the driver does not bind", fault[i].what);
		qt_inject("sata", 0, fault[i].offset, 0, 0);
		qt_rescan();
		qt_check(QT_WAIT(qt_bound("udi_ahci") == 1 && (unit = unit_of(64 * 2048, BLOCK)) >= 0, 5000),
			 "then it does");
	}
	if (unit >= 0)
		check_reads(unit, 64, 1);
}

static void one_disk(void)
{
	int unit = bound(1, 64);

	if (unit < 0)
		return;
	check_reads(unit, 64, 1);
	check_writes(unit, "disk.img", 3);
	check_errors(unit, 0);
	check_unbind(unit);
}

/* A read that never ends. The driver gives it 30 s, then udi_sd repeats it. The
 * client has left long before. It is a case of its own, as so much virtual time
 * takes a minute on a busy PC. */
static void hang(void)
{
	int unit = bound(1, 64), n;
	uint64_t start;

	if (unit < 0)
		return;
	qt_pattern(want, sizeof want, 1);
	qt_inject("sata", 0, PORT(0) + CI, 1, ~0u);
	start = qt_now();
	n = mk_block_read((unsigned)unit, 0, 8, got);
	qt_check(n < 0 && reg(PORT(0) + SCTL) == 0, "a read that hangs is waited for (%d)", n);
	qt_run(19000000);
	qt_check(reg(PORT(0) + SCTL) == 0, "for more than 29 s");
	qt_check(QT_WAIT(reg(PORT(0) + SCTL) == 0x300, 2000), "then the link is reset, after %llu ms",
		 (unsigned long long)(qt_now() - start) / 1000000);
	qt_inject("sata", 0, PORT(0) + CI, 0, 0);
	qt_check(QT_WAIT(reads((unsigned)unit, 0, 8, BLOCK, want), 5000), "and the next read works");
	qt_unbind("udi_ahci");
}

/* Without the attribute that allows them there are no writes. The controller
 * names more ports than it has registers for. */
static void read_only(void)
{
	int unit = bound(1, 64), n;

	if (unit < 0)
		return;
	check_reads(unit, 64, 1);
	memset(got, 0x5a, sizeof got);
	n = mk_ramdisk_op((unsigned)unit, UDI_X_BLK_OP_WRITE, 0, 8, got);
	qt_check(n < 0, "a write is refused (%d)", n);
	qt_unbind("udi_ahci");
	qt_qemu_finish();
	qt_pattern(want, sizeof want, 1);
	qt_load("disk.img", 0, got, COUNT * BLOCK);
	qt_check(!memcmp(got, want, COUNT * BLOCK), "the image is unchanged");

	qt_inject("sata", 0, PI, 0xffffffff, 1);
	qt_rescan();
	qt_check(QT_WAIT(qt_bound("udi_ahci") == 1 && (unit = unit_of(64 * 2048, BLOCK)) >= 0, 10000) &&
		 !qt_injections_left(), "the driver binds in spite of 32 ports in 4 KiB of registers");
	if (unit >= 0)
		check_reads(unit, 64, 1);
}

/* Two disks and a CD, on ports 0, 3 and 5 of six. */
static void ports(void)
{
	int unit = bound(3, 64), other, cd;
	struct mk_block_info info;
	unsigned i;

	if (unit < 0)
		return;
	other = unit_of(5000 * 2048, BLOCK);
	cd = unit_of(8 * 512, 2048);
	if (!qt_check(other >= 0 && cd >= 0 && !mk_block_info((unsigned)cd, &info), "another disk and a CD"))
		return;
	qt_check(reg(PORT(0) + CLBU) == 0x100 && reg(PORT(3) + FBU) == 0x100, "DMA goes above 1 TiB");
	check_reads(unit, 64, 1);
	check_reads(other, 5000, 11);
	check_writes(other, "other.img", 13);
	check_writes(unit, "disk.img", 3);
	qt_pattern(want, sizeof want, 21);
	for (i = 0; i < 3; i++)
		qt_check(reads((unsigned)cd, i * 40, 1 + 15 * i, 2048, want + i * 40 * 2048),
			 "read %u blocks of the CD", 1 + 15 * i);
	qt_check(mk_ramdisk_op((unsigned)cd, UDI_X_BLK_OP_WRITE, 0, 1, got) < 0, "the CD is not written");
	check_unbind(unit);
	qt_check(!(reg(PORT(3) + CMD) & 0xc011) && !(reg(PORT(5) + CMD) & 0xc011), "on the other ports too");
	qt_pattern(want, sizeof want, 21);
	qt_load("cd.img", 0, got, COUNT * BLOCK);
	qt_check(!memcmp(got, want, COUNT * BLOCK), "the CD's image is unchanged");
}

/* A disk that takes 10 ms of real time for each read. So the read is still
 * under way when the driver looks right after the start, and ends while the
 * virtual clock stands. The driver learns this from the interrupt, or else
 * when it polls, every 2 ms. */
static void slow_reads(unsigned unit)
{
	unsigned long interrupts = qt_interrupts("sata");
	uint64_t start = qt_now();
	unsigned i, good = 0;

	for (i = 0; i < 20; i++)
		good += reads(unit, i, 8, BLOCK, want);
	start = (qt_now() - start) / 1000;
	interrupts = qt_interrupts("sata") - interrupts;
	/* A busy PC can delay the first look beyond the end of a read. */
	qt_check(good == 20 && interrupts >= 15 && start < 10000,
		 "%u of 20 reads end with %lu interrupts, in %llu us", good, interrupts, (unsigned long long)start);
}

static void waits(void)
{
	int unit = bound(1, 64), n;

	if (unit < 0)
		return;
	memset(want, 0, sizeof want);
	slow_reads((unsigned)unit);
	/* The same after a recovery. */
	qt_inject("sata", 0, PORT(0) + IS, HBFS, 1);
	n = mk_block_read((unsigned)unit, 0, 8, got);
	qt_check(!qt_injections_left() && reg(PORT(0) + SCTL) == 0x300, "a bus error leads to a reset of the link (%d)",
		 n);
	slow_reads((unsigned)unit);
	qt_unbind("udi_ahci");
}

/* The same commands as queued ones. */
static void ncq(void)
{
	int unit = bound(1, 64);
	unsigned in = 0, out = 0, others = 0;
	char line[256];
	FILE *f;

	if (unit < 0)
		return;
	check_reads(unit, 64, 1);
	check_writes(unit, "disk.img", 3);
	check_errors(unit, 0);
	check_unbind(unit);
	f = fopen(qt_path("guest-errors.log"), "r");
	if (!f)
		qt_fatal("QEMU's log cannot be read");
	while (fgets(line, sizeof line, f)) {
		if (strstr(line, "NCQ reading"))
			in++;
		else if (strstr(line, "NCQ writing"))
			out++;
		else
			others += !!qt_report(true, "QEMU: %s", line);
	}
	fclose(f);
	qt_check(in > 10 && out >= SIZES, "QEMU saw %u queued reads and %u writes", in, out);
	qt_check(!others, "no complaint of the model");
}

#define DISK(id, image) "-drive", "if=none,format=raw,id=" id ",file=" image
#define FAULTY	DISK("d", "blkdebug:{dir}/errors.conf:{dir}/disk.img"), "-device", "ide-hd,drive=d,bus=ide.0,rerror=report"
#define PLAIN	DISK("d", "{dir}/disk.img"), "-device", "ide-hd,drive=d,bus=ide.0"
#define SLOW	"-drive", "if=none,id=d,driver=null-co,size=64M,read-zeroes=on,latency-ns=10000000", \
		"-device", "ide-hd,drive=d,bus=ide.0"
#define WAITS(label, on, device) \
	{ .name = label "-irq", .board = &on, .devices = QT_DEVICES(&device), .run = waits, .args = QT_LIST(SLOW) }
const struct qt_case qt_cases[] = {
	/* Writes appear in the log for guest errors. check_a10_order() looks for real ones. */
	{ .name = "a10", .board = &cubieboard, .devices = QT_DEVICES(&a10_sata), .run = a10, .prepare = prepare,
	  .args = QT_LIST(FAULTY, "-trace", "memory_region_ops_write"), .guest_errors = "they are the trace of writes" },
	{ .name = "a10-phy", .board = &cubieboard, .devices = QT_DEVICES(&a10_sata), .run = a10_phy,
	  .prepare = prepare, .args = QT_LIST(PLAIN) },
	{ .name = "highbank", .board = &highbank, .devices = QT_DEVICES(&calxeda_sata), .run = one_disk,
	  .prepare = prepare, .args = QT_LIST(FAULTY) },
	{ .name = "hang", .board = &highbank, .devices = QT_DEVICES(&calxeda_sata), .run = hang,
	  .prepare = prepare, .args = QT_LIST(PLAIN) },
	{ .name = "read-only", .board = &highbank, .devices = QT_DEVICES(&calxeda_sata_ro), .run = read_only,
	  .prepare = prepare, .args = QT_LIST(PLAIN) },
	{ .name = "midway", .board = &midway, .devices = QT_DEVICES(&calxeda_sata), .run = one_disk,
	  .prepare = prepare, .args = QT_LIST(FAULTY) },
	{ .name = "sbsa", .board = &sbsa_ref, .devices = QT_DEVICES(&sbsa_sata), .run = ports,
	  .prepare = prepare_ports,
	  .args = QT_LIST(PLAIN, DISK("e", "{dir}/other.img"), "-device", "ide-hd,drive=e,bus=ide.3",
			  DISK("f", "{dir}/cd.img,readonly=on"), "-device", "ide-cd,drive=f,bus=ide.5") },
	{ .name = "ncq", .board = &sbsa_ref, .devices = QT_DEVICES(&sbsa_sata_ncq), .run = ncq,
	  .prepare = prepare, .args = QT_LIST(FAULTY, "-trace", "execute_ncq_command_*"),
	  .guest_errors = "they are the trace of queued commands" },
	{ .name = "zcu102", .board = &zcu102, .devices = QT_DEVICES(&zcu102_sata), .run = one_disk,
	  .prepare = prepare, .args = QT_LIST(FAULTY) },
	WAITS("a10", cubieboard, a10_sata),
	WAITS("highbank", highbank, calxeda_sata),
	WAITS("midway", midway, calxeda_sata),
	WAITS("sbsa", sbsa_ref, sbsa_sata),
	WAITS("zcu102", zcu102, zcu102_sata),
	{0}
};
