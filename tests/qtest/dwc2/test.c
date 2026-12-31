/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * udi_dwc2 against the USB controller of every Raspberry Pi that QEMU has:
 * a disk at high and at full speed, a network adapter, a hub with four
 * devices, and a controller that the driver has to refuse. The class drivers
 * and udi_usbd are the tree's own. Data is compared with the image file, the
 * far end of the network link and the events sent to QEMU.
 */
#include <string.h>
#include <udi.h>
#define UDI_X_BLK_VERSION 0x091
#include <udi_x_blk.h>
#include "boards/raspi0.h"
#include "checks/nic.h"
#include "mk_block.h"
#include "mk_input.h"

#define BLOCK		512u
#define COUNT		1024u		/* blocks with data at each end of the disk */
#define BLOCKS		(64u * 2048)
#define BAD		60000u		/* QEMU cannot read this one, see IMAGE */

/* Registers, from the start of the controller */
#define GAHBCFG		0x008
#define GRSTCTL		0x010
#define GINTSTS		0x014
#define GINTMSK		0x018
#define GSNPSID		0x040
#define GHWCFG2		0x048
#define HAINT		0x414
#define HPRT0		0x440
#define HCINT(n)	(0x508 + 0x20 * (n))
#define   HALTED	0x002
#define   AHBERR	0x004
#define   STALL		0x008
#define   XACTERR	0x080
#define   BABBLE	0x100
#define HCTSIZ(n)	(0x510 + 0x20 * (n))
#define HCDMA(n)	(0x514 + 0x20 * (n))
#define CHANNELS	8u

static uint8_t want[COUNT * BLOCK], got[COUNT * BLOCK + 16];

/* ---- boards ---------------------------------------------------------------------- */

#define DWC2(address) { .name = "usb", .compatible = { "brcm,bcm2835-usb" }, .irqs = { QT_LINE(0) }, \
			.regs = { { .base = (address), .size = 0x10000, .widths = 4 } } }
static const struct qt_device usb_2835 = DWC2(0x20980000), usb_2836 = DWC2(0x3f980000);
static const struct qt_device usb_polled = {
	.name = "usb", .compatible = { "snps,dwc2" }, .regs = { { .base = 0x3f980000, .size = 0x10000, .widths = 4 } },
};

#define PI(name_, qemu_, mb) { .name = name_, .qemu = qemu_, .machine = name_, .ram_size = (uint64_t)(mb) << 20, \
			       .dma_offset = 0xc0000000 }
static const struct qt_board raspi1ap = PI("raspi1ap", "arm", 512), raspi2b = PI("raspi2b", "arm", 1024),
	raspi3b = PI("raspi3b", "aarch64", 1024), raspi3ap = PI("raspi3ap", "aarch64", 512);

static bool polled(void) { return qt_case->devices[0] == &usb_polled; }

static uint32_t reg(unsigned offset)
{
	return (uint32_t)qt_read(qt_case->devices[0]->regs[0].base + offset, 4, QT_LITTLE);
}

/* ---- the disk ---------------------------------------------------------------------- */

static void prepare(void)
{
	uint8_t end[COUNT * BLOCK];

	qt_pattern(want, sizeof want, 1);
	if (qt_fault("changed-disk"))
		want[5 * BLOCK + 7] ^= 0x10;
	qt_save_sparse("disk.img", want, sizeof want, (uint64_t)BLOCKS * BLOCK);
	qt_pattern(want, sizeof want, 1);
	qt_pattern(end, sizeof end, 2);
	qt_patch("disk.img", (uint64_t)(BLOCKS - COUNT) * BLOCK, end, sizeof end);
}

/* The newest disk. A unit number is never used again. */
static unsigned unit(void) { return mk_block_count() - 1; }

static bool disk_ready(unsigned count)
{
	struct mk_block_info info;

	return qt_check(QT_WAIT(mk_block_count() == count && !mk_block_info(unit(), &info), 10000) &&
			info.blocks_lo == BLOCKS && !info.blocks_hi && info.block_size == BLOCK,
			"disk %u is there with its %u blocks", count, BLOCKS);
}

static bool reads(unsigned lba, unsigned count, const uint8_t *data)
{
	int n;

	memset(got, 0xee, sizeof got);
	n = mk_block_read(unit(), lba, count, got);
	return n == (int)count && !memcmp(got, data, count * BLOCK) && got[count * BLOCK] == 0xee;
}

static bool writes(unsigned lba, unsigned count, const uint8_t *data)
{
	memcpy(got, data, count * BLOCK);
	return mk_ramdisk_op(unit(), UDI_X_BLK_OP_WRITE, lba, count, got) == (int)count;
}

/* The driver moves a page at a time, so 7, 8 and 9 blocks are of interest. */
static void disk_data(void)
{
	static const unsigned counts[] = { 1, 2, 7, 8, 9, 127, 128 };
	unsigned long interrupts;
	unsigned i, lba = 0;
	uint64_t start;

	qt_pattern(want, sizeof want, 1);
	for (i = 0; i < sizeof counts / sizeof *counts; i++) {
		qt_check(reads(lba, counts[i], want + lba * BLOCK), "read %u blocks at %u", counts[i], lba);
		lba += counts[i];
	}
	/* 18 bulk transfers. The driver also looks every 100 ms by itself, or
	 * every 2 ms if it has no interrupt. */
	interrupts = qt_interrupts("usb");
	start = qt_now();
	qt_check(reads(0, 128, want) && qt_now() - start < 100000000 &&
		 (polled() || qt_interrupts("usb") - interrupts >= 18),
		 "%lu interrupts, and a read of 64 KiB in %u us", qt_interrupts("usb") - interrupts,
		 (unsigned)((qt_now() - start) / 1000));
	qt_pattern(want, sizeof want, 2);
	qt_check(reads(BLOCKS - 1, 1, want + (COUNT - 1) * BLOCK), "read the last block");
	qt_check(mk_block_read(unit(), BLOCKS - 1, 2, got) == -3, "reading past the end is refused");

	qt_pattern(want, sizeof want, 3);
	for (i = lba = 0; i < sizeof counts / sizeof *counts; i++) {
		qt_check(writes(4096 + lba, counts[i], want + lba * BLOCK), "write %u blocks", counts[i]);
		lba += counts[i];
	}
	qt_check(mk_ramdisk_op(unit(), UDI_X_BLK_OP_FLUSH, 0, 0, NULL) == 0, "flush");
	qt_qemu_finish();
	qt_load("disk.img", 4096 * BLOCK, got, lba * BLOCK);
	if (qt_fault("changed-write"))
		got[1000] ^= 1;
	qt_check(!memcmp(got, want, lba * BLOCK), "the image file has them");
	qt_load("disk.img", 4095 * BLOCK, got, BLOCK);
	for (i = 0; i < BLOCK && !got[i]; i++)
		;
	qt_check(i == BLOCK, "the block before is untouched");
	qt_check(reads(4096 + 3, 61, want + 3 * BLOCK), "read them back");
	qt_pattern(want, sizeof want, 1);
}

/* ---- a disk at high and at full speed --------------------------------------------------- */

/* After an unbind: nothing is enabled, and no transfer that the driver left
 * with the controller goes on with memory that is no longer the driver's. */
static void at_rest(void)
{
	uint32_t was[2 * CHANNELS];
	unsigned i, moved = 0;

	qt_check(!(reg(GAHBCFG) & 1) && !reg(GINTMSK) && !(reg(HPRT0) & 0x1000), "interrupts and port power are off");
	for (i = 0; i < CHANNELS; i++) {
		was[2 * i] = reg(HCTSIZ(i));
		was[2 * i + 1] = reg(HCDMA(i));
	}
	qt_run(50000);
	for (i = 0; i < CHANNELS; i++)
		moved += was[2 * i] != reg(HCTSIZ(i)) || was[2 * i + 1] != reg(HCDMA(i));
	qt_check(!moved, "%u of %u channels still move data", moved, CHANNELS);
}

static bool hidden;

static void hide(void)
{
	hidden = true;
	qt_hold_interrupts(true);
	qt_inject("usb", 0, HAINT, 0, ~0u);
}

static void show(void)
{
	hidden = false;
	qt_inject("usb", 0, 0, 0, 0);
	qt_hold_interrupts(false);
}

static void unbind_now(void)
{
	qt_unbind_start("udi_dwc2");
}

/* A read during which the controller reports this error for one transfer, or
 * for all. */
static void bad_transfer(const char *what, uint32_t hcint, unsigned count)
{
	unsigned left;
	int n;

	qt_inject("usb", 0, HCINT(0), HALTED | hcint, count);
	n = mk_block_read(unit(), 16, 8, got);
	left = qt_injections_left();
	qt_inject("usb", 0, 0, 0, 0);
	if (count == 1)
		qt_check(!left && n == 8 && !memcmp(got, want + 16 * BLOCK, 8 * BLOCK),
			 "%s is recovered from (%d)", what, n);
	else
		qt_check(left < count - 1 && n < 0, "%s are reported (%d)", what, n);
	qt_check(reads(0, 128, want), "the next read works");
}

/* The same for one transfer in the middle of a long read. At first the
 * driver gets no interrupts and takes 100 ms for each of the 18, so there is
 * time to choose. */
static uint32_t late_hcint;
static bool late_done;

static void late(void)
{
	qt_inject("usb", 0, HCINT(0), HALTED | late_hcint, 1);
	late_done = true;
	qt_hold_interrupts(false);
}

static void bad_data(const char *what, uint32_t hcint)
{
	int n;

	late_hcint = hcint;
	late_done = false;
	qt_hold_interrupts(true);
	qt_after(350000, late);
	memset(got, 0xee, sizeof got);
	n = mk_block_read(unit(), 0, 128, got);
	qt_check(late_done && !qt_injections_left() && n == 128 && !memcmp(got, want, 128 * BLOCK),
		 "%s amid the data is recovered from (%d)", what, n);
	qt_inject("usb", 0, 0, 0, 0);
}

static void errors(void)
{
	int n;

	n = mk_block_read(unit(), BAD, 8, got);
	qt_check(n < 0, "a read error of the disk is reported (%d)", n);
	qt_check(reads(0, 8, want), "the next read works");
	bad_transfer("a transaction error", XACTERR, 1);
	bad_transfer("a stall", STALL, 1);
	bad_transfer("babble", BABBLE, 1);
	bad_transfer("a bus error", AHBERR, 1);
	bad_transfer("a halt without a reason", 0, 1);
	bad_transfer("transaction errors without end", XACTERR, ~0u);
	bad_data("a transaction error", XACTERR);
	bad_data("a stall", STALL);
	bad_data("babble", BABBLE);
	bad_data("a bus error", AHBERR);

	/* More left of a transfer than it had */
	qt_inject("usb", 0, HCTSIZ(0), 0xffffffff, ~0u);
	n = mk_block_read(unit(), 16, 8, got);
	qt_inject("usb", 0, 0, 0, 0);
	qt_check(n < 0, "sizes that cannot be are reported (%d)", n);
	qt_check(reads(0, 128, want), "the next read works");

	/* Plug it in again. This time the first control transfer fails once. */
	qt_qmp("{\"execute\": \"device_del\", \"arguments\": {\"id\": \"disk\"}}");
	qt_check(QT_WAIT(!qt_bound("umass_rw"), 5000), "the disk is unplugged");
	qt_inject("usb", 0, HCINT(0), HALTED | XACTERR, 1);
	qt_qmp("{\"execute\": \"device_add\", \"arguments\": {\"driver\": \"usb-storage\", \"id\": \"disk\", "
	       "\"drive\": \"n\", \"port\": \"1\"}}");
	if (disk_ready(2))
		qt_check(!qt_injections_left() && reads(0, 128, want), "and found again in spite of a transaction error");
}

static void disk(uint32_t speed)
{
	uint64_t start;
	int n;

	if (!qt_check(QT_WAIT(qt_bound("udi_dwc2") == 1 && qt_bound("umass_rw") == 1, 10000), "controller and disk are bound") ||
	    !disk_ready(1))
		return;
	qt_check((reg(HPRT0) >> 17 & 3) == speed && reg(HPRT0) & 4, "the port runs at %s speed",
		 speed ? "full" : "high");
	disk_data();
	errors();

	/* The driver does not learn of the end of a transfer while HAINT is
	 * empty. First for long enough that it gives the transfer up. */
	hide();
	qt_after(6000000, show);
	start = qt_now();
	n = mk_block_read(unit(), 0, 8, got);
	qt_check(!hidden && qt_now() - start >= 5000000000 && (n < 0 || (n == 8 && !memcmp(got, want, 8 * BLOCK))),
		 "a read with a lost completion ends after %u ms, not with wrong data (%d)",
		 (unsigned)((qt_now() - start) / 1000000), n);
	qt_check(reads(0, 128, want), "the next read works");

	hide();
	qt_after(20000, unbind_now);
	qt_after(500000, show);
	n = mk_block_read(unit(), 0, 128, got);
	qt_check(!hidden && (n < 0 || (n == 128 && !memcmp(got, want, 128 * BLOCK))),
		 "a read under way at the unbind is answered (%d)", n);
	qt_check(QT_WAIT(qt_unbound(), 30000), "the controller is unbound");
	at_rest();
}
static void high(void) { disk(0); }
static void full(void) { disk(1); }

/* The model gives the driver this address: 40 in place of the first byte. It has
 * no address filter. */
static const uint8_t mac[6] = { 0x40, 0x54, 0x00, 0x12, 0x34, 0x56 };

/* ---- a network adapter ---------------------------------------------------------------- */

static void net(void)
{
	if (!qt_check(qt_bound("udi_dwc2") == 1, "bound") || !nic_ready(mac))
		return;
	nic_exchange("wire", mac, NIC_NO_FILTER);
	nic_flood("wire", mac, 0);
	nic_unbind("udi_dwc2", "wire", mac);
	at_rest();
}

/* ---- a hub with devices ---------------------------------------------------------------- */

static void key(const char *name, bool down)
{
	if (qt_fault("other-key"))
		name = "c";
	qt_qmp("{\"execute\": \"input-send-event\", \"arguments\": {\"events\": [{\"type\": \"key\", \"data\": "
	       "{\"down\": %s, \"key\": {\"type\": \"qcode\", \"data\": \"%s\"}}}]}}", down ? "true" : "false", name);
}

static void move(int x)
{
	qt_qmp("{\"execute\": \"input-send-event\", \"arguments\": {\"events\": [{\"type\": \"rel\", \"data\": "
	       "{\"axis\": \"x\", \"value\": %d}}]}}", x);
}

/* The next report is this one. */
static bool report(unsigned page, unsigned usage, int value)
{
	struct mk_input e = { 0 };
	int n = 0;

	do {
		if (!QT_WAIT((n = mk_input_read(&e)) != 0, 100) || n < 0)
			return false;
	} while (e.type != MK_REPORT);
	if (e.page == page && e.usage == usage && e.value == value)
		return true;
	qt_log("got a report of %u/%x, %d", e.page, e.usage, e.value);
	return false;
}

static bool typing(void)
{
	bool ok;

	key("a", true);
	ok = report(7, 4, 1);
	key("a", false);
	return report(7, 4, 0) && ok;
}

static bool pointing(void)
{
	move(5);
	return report(1, 0x30, 5);
}

static void hub(void)
{
	unsigned i, good;

	if (!qt_check(QT_WAIT(qt_bound("umass_rw") == 1 && qt_bound("udi_uhid") == 2 && qt_bound("udi_cdce") == 1, 10000),
		      "disk, keyboard, mouse and network adapter are bound") ||
	    !disk_ready(1) || !nic_ready(mac))
		return;
	disk_data();
	qt_check(typing() && pointing(), "keyboard and mouse reports");
	for (i = good = 0; i < 50; i++) {
		nic_send("wire", mac, 60 + 29 * i, i);
		key("b", !(i & 1));
		good += reads(i * 16, 16, want + i * 16 * BLOCK) && nic_in(mac, 60 + 29 * i, i, 0) &&
			nic_out("wire", mac, 60 + 29 * i, 100 + i) && report(7, 5, !(i & 1));
	}
	qt_check(good == 50, "%u of 50 rounds of disk, network and keyboard at the same time", good);

	qt_qmp("{\"execute\": \"device_del\", \"arguments\": {\"id\": \"disk\"}}");
	qt_check(QT_WAIT(!qt_bound("umass_rw"), 5000), "the disk is unplugged");
	qt_check(mk_block_read(unit(), 0, 8, got) < 0, "reading it fails");
	qt_check(typing() && pointing() && nic_out("wire", mac, 500, 300), "the other devices work");
	qt_check(QT_WAIT(qt_qmp_event("DEVICE_DELETED"), 5000), "QEMU let go of it");
	qt_qmp("{\"execute\": \"device_add\", \"arguments\": {\"driver\": \"usb-storage\", \"id\": \"disk\", "
	       "\"drive\": \"n\", \"port\": \"1.1\"}}");
	if (disk_ready(2))
		disk_data();

	/* QEMU aborts if a device goes that a bulk transfer waits for, as the
	 * network adapter's always does. The driver has to take it back first. */
	qt_unbind("udi_cdce");
	qt_run(1000);
	qt_qmp("{\"execute\": \"device_del\", \"arguments\": {\"id\": \"hub\"}}");
	qt_check(QT_WAIT(!qt_bound("umass_rw") && !qt_bound("udi_uhid"), 10000),
		 "the hub is unplugged with everything on it");
	qt_check(!(reg(HPRT0) & 1), "the port is empty");
	qt_unbind("udi_dwc2");
	at_rest();
}

/* ---- a controller that does not work ------------------------------------------------------ */

static void refuse(const char *what, uint32_t offset, uint32_t value)
{
	qt_inject("usb", 0, offset, value, ~0u);
	qt_rescan();
	qt_check(!qt_bound("udi_dwc2"), "%s: refused", what);
	qt_check(!(reg(GAHBCFG) & 1) && !qt_dma_in_use(), "no interrupt is enabled and no memory kept");
	qt_inject("usb", 0, 0, 0, 0);
}

static void refused(void)
{
	int n;

	if (!disk_ready(1))
		return;
	qt_unbind("udi_dwc2");
	refuse("another core", GSNPSID, 0x4f55310a);
	refuse("no core", GSNPSID, 0xffffffff);
	refuse("a core without DMA", GHWCFG2, reg(GHWCFG2) & ~0x18u);
	refuse("a reset that does not end", GRSTCTL, 0x80000001);
	refuse("device mode", GINTSTS, 0x04000020);
	qt_rescan();
	if (qt_check(qt_bound("udi_dwc2") == 1, "the working controller is bound again") && disk_ready(2))
		disk_data();

	qt_hold_interrupts(true);
	qt_inject("usb", 0, GINTSTS, 0xffffffff, ~0u);
	n = mk_block_read(unit(), 0, 128, got);
	qt_check(n < 0, "a read ends when the controller disappears (%d)", n);
	qt_unbind("udi_dwc2");
	qt_inject("usb", 0, 0, 0, 0);
	qt_hold_interrupts(false);
	at_rest();
}

/* ---- no interrupt ------------------------------------------------------------------------- */

/* A channel does not report its halt, not even after the driver asked for it,
 * until show_ms have passed. The read has to end in this time. */
static void never_halts(const char *what, uint32_t hcint, unsigned show_ms, unsigned from_ms, unsigned to_ms)
{
	uint64_t start = qt_now();
	unsigned ms;
	int n;

	qt_inject("usb", 0, HCINT(0), hcint, ~0u);
	hidden = true;
	qt_after(show_ms * 1000, show);
	n = mk_block_read(unit(), 0, 8, got);
	ms = (unsigned)((qt_now() - start) / 1000000);
	qt_check(n < 0 || (n == 8 && !memcmp(got, want, 8 * BLOCK)), "%s: no wrong data (%d) after %u ms", what, n, ms);
	qt_check(ms >= from_ms && ms < to_ms, "it took from %u to %u ms", from_ms, to_ms);
	QT_WAIT(!hidden, 10000);
	qt_check(reads(0, 128, want), "the next read works");
}

static void without_interrupt(void)
{
	if (!disk_ready(1))
		return;
	disk_data();
	never_halts("a channel that never halts", 0, 5500, 5000, 6000);
	/* This the driver learns at once, so it does not wait for the timeout. */
	never_halts("a bus error, and a channel that never halts", AHBERR, 5000, 100, 4000);
	qt_check(!qt_interrupts(NULL), "and no interrupt");
	qt_unbind("udi_dwc2");
	at_rest();
}

/* ---- the cases ---------------------------------------------------------------------- */

#define IMAGE	"file.driver=blkdebug,file.image.driver=file,file.image.filename={dir}/disk.img," \
		"file.inject-error.0.event=none,file.inject-error.0.iotype=read,file.inject-error.0.sector=60000"
#define DISK	"-drive", "if=none,id=d,format=raw," IMAGE, "-device", "usb-storage,id=disk,drive=d,port="
/* The same image, to plug in later */
#define SPARE	"-drive", "if=none,id=n,format=raw,file.locking=off,file={dir}/disk.img"
#define NET	"-netdev", "socket,id=wire,fd={link:wire}", "-device", \
		"usb-net,netdev=wire,mac=52:54:00:12:34:56,port="
#define CASE(name_, board_, usb_, ...) { .name = #name_, .board = &board_, .devices = QT_DEVICES(&usb_), .run = name_, \
	.intercept = { "/machine/soc/peripherals/dwc2", "sysbus-irq" }, .prepare = prepare, .args = QT_LIST(__VA_ARGS__)

const struct qt_case qt_cases[] = {
	CASE(high, raspi0, usb_2835, DISK "1", SPARE) },
	CASE(full, raspi1ap, usb_2835, "-global", "dwc2-usb.usb_version=1", DISK "1", SPARE) },
	CASE(hub, raspi2b, usb_2836, "-device", "usb-hub,id=hub,port=1", DISK "1.1", "-device", "usb-kbd,port=1.2",
	     "-device", "usb-mouse,port=1.3", NET "1.4",
	     SPARE), .links = { "wire" } },
	CASE(net, raspi3b, usb_2836, NET "1"), .links = { "wire" } },
	CASE(refused, raspi3ap, usb_2836, DISK "1") },
	CASE(without_interrupt, raspi3b, usb_polled, DISK "1") },
	{0}
};
