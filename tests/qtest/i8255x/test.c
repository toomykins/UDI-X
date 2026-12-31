/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * udi_i8255x where the minikernel group cannot take it: big-endian machines,
 * a chip that is slow to accept commands, and hardware that the driver has to
 * refuse. Every run ends with the host's check for lost memory.
 */
#include <udi.h>
#include "boards/g3beige.h"
#include "boards/pc.h"
#include "boards/sun4u.h"
#include "checks/nic.h"

#define DRIVER		"udi_i8255x"
#define SLOT5		"00:05.0"	/* on the PC */
#define SLOT5_BDF	(5 << 3)
#define KEPT		40		/* 32 receive buffers and 8 control blocks */

/* Registers in BAR 0 */
#define SCB_STATUS	0x00
#define RU_STATE	0x3c
#define RU_READY	0x10
#define SCB_CMD		0x02
#define EEPROM		0x0e
#define EEPROM_ONE	0x08		/* the EEPROM's output is high */
/* The search for the EEPROM's size reads this register once, then four times per
 * clock. With the output high until clock 10 and the first zeroes of low_mac
 * after it, the chip seems to have 256 words, and what is read then is wrong. */
#define MISREAD		40
#define MDI		0x10
#define MDI_READY	0x10000000

static const uint8_t mac[6] = { 0x52, 0x54, 0x00, 0x12, 0x34, 0x56 };
static const uint8_t low_mac[6] = { 0x52, 0x14, 0x00, 0x12, 0x34, 0x58 };

static void ethernet(void)
{
	unsigned long interrupts;

	if (!qt_check(qt_bound(DRIVER) == 1, "the driver is bound") || !nic_ready(mac))
		return;
	interrupts = qt_interrupts(NULL);
	nic_exchange("wire", mac, 0);
	interrupts = qt_interrupts(NULL) - interrupts;
	qt_check(interrupts > 100, "%lu interrupts", interrupts);
	nic_flood("wire", mac, 0);
	nic_unbind(DRIVER, "wire", mac);
}

static uint64_t registers(void) { return qt_pci_read(SLOT5_BDF, 0x10, 4) & ~0xfu; }

/* The chip needs a moment to accept a command, and the driver has to wait.
 * QEMU never does, so the command register shows a command that is not there. A
 * driver that gives up resets the chip and loses the frames in it. */
static void busy(void)
{
	unsigned i, good = 0;

	if (!nic_ready(mac))
		return;
	/* The control blocks take the first frames out of the ring. The others
	 * fill it, and the receive unit stops until a frame is taken. */
	for (i = 0; i < KEPT + 5; i++) {
		nic_send("wire", mac, 300, i);
		if (i == 15)
			qt_run(2000);
	}
	qt_run(2000);
	qt_check((qt_read(registers(), 2, QT_LITTLE) & RU_STATE) != RU_READY, "the receive unit has stopped");
	qt_inject(SLOT5, 0, SCB_CMD, 1, qt_fault("never-accepted") ? 1100 : 1);
	while (good < KEPT && nic_in(mac, 300, good, 0))
		good++;
	if (!qt_check(good == KEPT && !qt_injections_left(), "%u of %u frames survive a busy start of the receiver",
		      good, KEPT))
		return;
	qt_inject(SLOT5, 0, SCB_CMD, 0x10, 500);
	qt_check(nic_out("wire", mac, 300, 100) && !qt_injections_left(), "a frame is sent after a millisecond");
	nic_send("wire", mac, 300, 101);
	qt_check(nic_in(mac, 300, 101, 0), "and one received");
	qt_run(1000);			/* the client gives its buffer back */
}

/* Without bus mastering the chip never finishes a list. The driver leaves with
 * the first frame in the chip and the others behind it, and all of them have to
 * be freed. */
static void hang(void)
{
	uint8_t frame[300], got[2048];
	unsigned queued;

	if (!nic_ready(mac))
		return;
	qt_pci_write(SLOT5_BDF, 4, 2, qt_pci_read(SLOT5_BDF, 4, 2) & (qt_fault("no-hang") ? 0xffffu : ~4u));
	nic_frame(frame, nic_peer, mac, sizeof frame, 1);
	for (queued = 0; queued < 12 && QT_WAIT(!mk_nic_tx(0, frame, sizeof frame), 100); queued++)
		;
	qt_check(queued == 12 && !qt_receive_frame("wire", got, sizeof got, 100), "%u frames wait in the driver",
		 queued);
	qt_unbind(DRIVER);
	qt_check(!qt_receive_frame("wire", got, sizeof got, 100), "none was sent");
}

/* Bind to a chip whose register reads as this so many times. The one next to
 * it is not affected. */
static void refuses(const char *what, uint32_t offset, uint32_t value, unsigned count)
{
	if (qt_fault("good-chip"))
		count = 0;
	qt_unbind(DRIVER);
	qt_inject(SLOT5, 0, offset, value, count);
	qt_rescan();
	qt_run(1000000);
	qt_check(qt_injections_left() < count && qt_bound(DRIVER) == 1, "%s: refused, and the next card bound", what);
	qt_inject(SLOT5, 0, offset, 0, 0);
}

static void refused(void)
{
	if (!nic_ready(low_mac) || !qt_check(qt_bound(DRIVER) == 2, "two cards"))
		return;
	refuses("no chip", SCB_STATUS, 0xffff, 1000000);
	refuses("no EEPROM", EEPROM, EEPROM_ONE, 1000000);
	refuses("bad checksum", EEPROM, EEPROM_ONE, MISREAD);
	refuses("no PHY", MDI, MDI_READY, 1000000);
	qt_unbind(DRIVER);
	qt_rescan();
	qt_check(nic_ready(low_mac) && nic_out("wire", low_mac, 300, 1), "a good chip afterwards");
}

static void group_address(void)
{
	qt_check(qt_bound(DRIVER) == 1, "a group address in the EEPROM: refused, and the next card bound");
	qt_check(nic_ready(mac) && nic_out("wire", mac, 300, 1), "which works");
}

#define CASE(name_, board_, run_, ...) \
	{ .name = name_, .board = &board_, .links = { "wire" }, .run = run_, \
	  .args = QT_LIST("-netdev", "socket,id=wire,fd={link:wire}", "-device", __VA_ARGS__) }
#define MAC ",netdev=wire,mac=52:54:00:12:34:56"
const struct qt_case qt_cases[] = {
	CASE("pc", pc, ethernet, "i82559c" MAC),
	CASE("sun4u", sun4u, ethernet, "i82551,bus=pciB" MAC),
	CASE("g3beige", g3beige, ethernet, "i82557b" MAC),
	CASE("busy", pc, busy, "i82801,addr=5" MAC),
	{ .name = "hang", .board = &pc, .links = { "wire" }, .run = hang,
	  .guest_errors = "the chip may not reach memory",
	  .args = QT_LIST("-netdev", "socket,id=wire,fd={link:wire}", "-device", "i82558b,addr=5" MAC) },
	CASE("refused", pc, refused, "i82559er,addr=5,netdev=wire,mac=52:14:00:12:34:58", "-device", "i82562,addr=6"),
	CASE("group-address", pc, group_address, "i82562,addr=6" MAC, "-device", "i82550,addr=5,mac=53:54:00:12:34:56"),
	{0}
};
