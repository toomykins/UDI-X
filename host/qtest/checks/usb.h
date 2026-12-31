/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * Checks for any USB host controller driver. Above it are udi_usbd, udi_umass
 * and udi_sd with "client disk", and udi_uhid with "client input". Below it
 * are QEMU's usb-storage on the image disk.img and usb-kbd.
 *
 * Faults: changed-disk and changed-disk-write change one bit of the image,
 * changed-key presses another key.
 */
#ifndef QT_CHECK_USB_H
#define QT_CHECK_USB_H
#include <stdio.h>
#include <string.h>
#include <udi.h>
#define UDI_X_BLK_VERSION 0x091
#include <udi_x_blk.h>
#include "qtest.h"
#include "mk_block.h"
#include "mk_input.h"

#define USB_BLOCK	512u
#define USB_BLOCKS	65536u			/* 32 MiB */
#define USB_DATA	1024u			/* blocks with data at the start */
#define USB_BAD		50000u			/* QEMU fails reads of this block */

/* The disk's -blockdev option, which outlives the device, and the device up to
 * its bus. */
#define USB_DRIVE	"-blockdev", "driver=raw,node-name=disk,file.driver=blkdebug,file.image.driver=file," \
			"file.image.filename={dir}/disk.img,file.inject-error.0.event=read_aio," \
			"file.inject-error.0.errno=5,file.inject-error.0.sector=50000"
#define USB_STICK	"usb-storage,id=stick,drive=disk,serial=UDIX,bus="

static uint8_t usb_want[USB_DATA * USB_BLOCK], usb_got[USB_DATA * USB_BLOCK + 16];

static inline void usb_prepare(void)
{
	qt_pattern(usb_want, sizeof usb_want, 1);
	if (qt_fault("changed-disk"))
		usb_want[200 * USB_BLOCK + 7] ^= 0x10;
	qt_save_sparse("disk.img", usb_want, sizeof usb_want, (uint64_t)USB_BLOCKS * USB_BLOCK);
	if (qt_fault("changed-disk"))
		usb_want[200 * USB_BLOCK + 7] ^= 0x10;
}

/* The unit of the disk, or -1. Unplugged ones keep their number. */
static inline int usb_unit(void)
{
	struct mk_block_info info;
	unsigned i;

	for (i = mk_block_count(); i-- > 0; )
		if (!mk_block_info(i, &info) && info.block_size == USB_BLOCK && info.blocks_lo == USB_BLOCKS &&
		    !info.blocks_hi)
			return (int)i;
	return -1;
}

static inline bool usb_disk_ready(void)
{
	return QT_WAIT(usb_unit() >= 0, 20000);
}

static inline bool usb_reads(unsigned lba, unsigned count, const uint8_t *data)
{
	int n;

	memset(usb_got, 0xee, sizeof usb_got);
	n = mk_block_read((unsigned)usb_unit(), lba, count, usb_got);
	return n == (int)count && !memcmp(usb_got, data, count * USB_BLOCK) && usb_got[count * USB_BLOCK] == 0xee;
}

/* The first blocks, whatever happened before. */
static inline bool usb_disk_works(void)
{
	return usb_reads(3, 64, usb_want + 3 * USB_BLOCK);
}

/* Reads and writes of many sizes against the image, and a medium error. */
static inline void usb_disk(const char *controller)
{
	static const unsigned counts[] = { 1, 2, 7, 8, 9, 127, 128 };
	static uint8_t data[USB_DATA * USB_BLOCK];
	unsigned long interrupts;
	unsigned i, lba = 0;
	uint64_t start;
	int n;

	for (i = 0; i < sizeof counts / sizeof *counts; i++) {
		qt_check(usb_reads(lba, counts[i], usb_want + lba * USB_BLOCK), "read %u blocks at %u", counts[i], lba);
		lba += counts[i];
	}
	/* A command, data and a status. The drivers also look every 10 ms, which
	 * would take 30 ms. */
	interrupts = qt_interrupts(controller);
	start = qt_now();
	n = usb_reads(5, 1, usb_want + 5 * USB_BLOCK);
	start = (qt_now() - start) / 1000;
	interrupts = qt_interrupts(controller) - interrupts;
	qt_check(n && interrupts >= 2 && start < 15000, "a block takes %lu interrupts and %u us", interrupts,
		 (unsigned)start);
	qt_check(mk_block_read((unsigned)usb_unit(), USB_BLOCKS - 1, 2, usb_got) == -3,
		 "reading past the end is refused");
	n = mk_block_read((unsigned)usb_unit(), USB_BAD - 4, 8, usb_got);
	qt_check(n < 0, "a medium error is reported (%d)", n);
	qt_check(usb_disk_works(), "the next read works");

	qt_pattern(data, sizeof data, 3);
	for (i = lba = 0; i < sizeof counts / sizeof *counts; i++) {
		memcpy(usb_got, data + lba * USB_BLOCK, counts[i] * USB_BLOCK);
		n = mk_ramdisk_op((unsigned)usb_unit(), UDI_X_BLK_OP_WRITE, 4096 + lba, counts[i], usb_got);
		qt_check(n == (int)counts[i], "write %u blocks (%d)", counts[i], n);
		lba += counts[i];
	}
	qt_check(mk_ramdisk_op((unsigned)usb_unit(), UDI_X_BLK_OP_FLUSH, 0, 0, NULL) == 0, "flush");
	qt_qemu_finish();
	qt_load("disk.img", 4096 * USB_BLOCK, usb_got, lba * USB_BLOCK);
	if (qt_fault("changed-disk-write"))
		usb_got[1000] ^= 1;
	qt_check(!memcmp(usb_got, data, lba * USB_BLOCK), "the image file has them");
	qt_load("disk.img", 4095 * USB_BLOCK, usb_got, USB_BLOCK);
	for (i = 0; i < USB_BLOCK && !usb_got[i]; i++)
		;
	qt_check(i == USB_BLOCK, "the block before is untouched");
	qt_check(usb_reads(4096 + 3, 61, data + 3 * USB_BLOCK), "read them back");
}

/* Unplug a device by its id. A disk has a SCSI device inside, with an event of
 * its own. */
static inline bool usb_unplugged(const char *id)
{
	const char *event;
	char want[40];

	snprintf(want, sizeof want, "\"device\": \"%s\"", id);
	while ((event = qt_qmp_event("DEVICE_DELETED")))
		if (strstr(event, want))
			return true;
	return false;
}

/* Pull the disk during a read, and plug it into this bus. */
static inline void usb_pull(void)
{
	qt_qmp("{\"execute\": \"device_del\", \"arguments\": {\"id\": \"stick\"}}");
}

/* port: NULL for any. */
static inline void usb_plug(const char *bus, const char *port)
{
	qt_qmp("{\"execute\": \"device_add\", \"arguments\": {\"driver\": \"usb-storage\", \"id\": \"stick\", "
	       "\"drive\": \"disk\", \"serial\": \"UDIX\", \"bus\": \"%s\"%s%s%s}}", bus, port ? ", \"port\": \"" : "",
	       port ? port : "", port ? "\"" : "");
	qt_check(usb_disk_ready() && usb_disk_works(), "it works in %s", bus);
}

static inline void usb_hotplug(const char *bus, const char *port)
{
	int n;

	qt_after(2000, usb_pull);
	n = mk_block_read((unsigned)usb_unit(), 0, 128, usb_got);
	qt_check(n < 0 && QT_WAIT(usb_unit() < 0, 5000), "a read ends when the disk is unplugged (%d)", n);
	qt_check(QT_WAIT(!qt_bound("umass") && usb_unplugged("stick"), 5000), "its driver is unbound");
	usb_plug(bus, port);
}

/* ---- the controller ------------------------------------------------------------ */

/* The next value the driver reads at this offset is a fatal error. It ends the
 * read and stays until the driver is bound again. */
static inline void usb_controller_error(const char *controller, unsigned offset, uint32_t value)
{
	int n;

	qt_inject(controller, 0, offset, value, 1);
	n = mk_block_read((unsigned)usb_unit(), 0, 128, usb_got);
	qt_check(n < 0 && !qt_injections_left(), "a controller error ends a read (%d)", n);
}

static const char *usb_unbinding;

static inline void usb_unbind_now(void)
{
	qt_unbind_start(usb_unbinding);
}

/* Unbind the controller's driver so many microseconds into a read of 64 KiB.
 * Other controllers keep so many udi_usbd. */
static inline void usb_unbind_reading(const char *driver, unsigned us, unsigned others)
{
	uint64_t start = qt_now();
	int n;

	usb_unbinding = driver;
	qt_after(us, usb_unbind_now);
	n = mk_block_read((unsigned)usb_unit(), 0, 128, usb_got);
	/* udi_sd lets a command that the disk has finish. */
	qt_check((n < 0 || (n == 128 && !memcmp(usb_got, usb_want, 128 * USB_BLOCK))) &&
		 qt_now() - start > us * 1000, "a read that is under way at an unbind ends (%d)", n);
	qt_check(QT_WAIT(qt_unbound(), 10000) && !qt_bound(driver) && qt_bound("udi_usbd") == others &&
		 !qt_bound("umass"), "%s and what is above it are unbound", driver);
}

/* ---- input ------------------------------------------------------------------ */

/* The next report on a usage page, or false. */
static inline bool usb_report(unsigned page, struct mk_input *e)
{
	int n = 0;

	return QT_WAIT((n = mk_input_read(e)) < 0 || (n == 1 && e->type == MK_REPORT && e->page == page), 1000) &&
	       n == 1;
}

static inline void usb_press(const char *key, bool down)
{
	qt_qmp("{\"execute\": \"input-send-event\", \"arguments\": {\"events\": [{\"type\": \"key\", \"data\": "
	       "{\"down\": %s, \"key\": {\"type\": \"qcode\", \"data\": \"%s\"}}}]}}", down ? "true" : "false", key);
}

/* Keys pressed in QEMU arrive with their USB usages, HID page 7. */
static inline void usb_keyboard(void)
{
	static const struct { const char *name; unsigned usage; } keys[] = {
		{ "a", 0x04 }, { "z", 0x1d }, { "1", 0x1e }, { "ret", 0x28 }, { "f12", 0x45 }, { "shift", 0xe1 }
	};
	struct mk_input e = { 0 };
	unsigned i, good = 0;

	if (!qt_check(QT_WAIT(qt_bound("udi_uhid") >= 1 && qt_bound("inputmap") >= 1, 20000), "a keyboard is bound"))
		return;
	qt_run(100000);
	while (mk_input_read(&e) == 1)
		;
	for (i = 0; i < 2 * sizeof keys / sizeof *keys; i++) {
		usb_press(i == 2 && qt_fault("changed-key") ? "b" : keys[i / 2].name, !(i & 1));
		good += usb_report(7, &e) && e.usage == keys[i / 2].usage && e.value == !(i & 1);
	}
	qt_check(good == i, "%u of %u key events are right", good, i);
	qt_run(50000);
	qt_check(!mk_input_read(&e), "and there are no others");
}
#endif
