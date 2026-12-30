/*
 * drivers/udi_bcm2835_wdt/bcm2835_wdt_gio.h -- the GIO interface of
 * drivers/udi_bcm2835_wdt (BCM2835 PM watchdog, system reset and
 * power-off), for its clients.  Version 0.9, DRAFT pending design review
 * (CLOUD_TASK_RULES.md): see PROVENANCE.md "Interface" and its open
 * decision on a udi_x_* watchdog/power metalanguage replacing these
 * custom operations.
 *
 * The driver is an unsized udi_gio provider with no READ or WRITE; it
 * answers only the custom operations below (UDI 1.01 GIO: codes from
 * UDI_GIO_OP_CUSTOM up to UDI_GIO_OP_MAX - 1, with UDI_GIO_DIR_READ /
 * UDI_GIO_DIR_WRITE saying which way the data buffer goes).  Every
 * transfer CB's tr_params is the udi_gio_rw_params_t layout (two
 * UBIT32s, ignored), so the generic GIO mappers can carry these
 * operations; all data is in data_buf, little-endian 32-bit words, with
 * no pointers (marshallable as-is).  The answer is udi_gio_xfer_ack or
 * udi_gio_xfer_nak with:
 *   UDI_STAT_NOT_SUPPORTED   an operation not listed here
 *   UDI_STAT_NOT_UNDERSTOOD  a bad argument (timeout out of range,
 *                            partition > 62, data_buf too short)
 *   UDI_STAT_INVALID_STATE   PING while the watchdog is stopped
 *   UDI_STAT_NOT_RESPONDING  the PM block reads all ones (nothing was
 *                            written)
 *
 * Copyright (c) 2026 the UDI-X port authors.  BSD 2-clause.
 */
#ifndef BCM2835_WDT_GIO_H
#define BCM2835_WDT_GIO_H

#define BCMWDT_GIO_VERSION	0x090	/* 0.9: DRAFT */

/*
 * START: data_buf >= 4 bytes, the timeout in milliseconds, 1 ..
 * BCMWDT_MAX_TIMEOUT_MS.  Arms the watchdog: unless pinged (or started
 * again) within the timeout, the whole chip resets.  Rounded down to the
 * hardware's 1/65536 s ticks.
 */
#define BCMWDT_OP_START		((UDI_GIO_OP_CUSTOM + 0) | UDI_GIO_DIR_WRITE)
/* PING: no data.  Reloads the timeout given to START. */
#define BCMWDT_OP_PING		(UDI_GIO_OP_CUSTOM + 1)
/* STOP: no data.  Disarms the watchdog. */
#define BCMWDT_OP_STOP		(UDI_GIO_OP_CUSTOM + 2)
/* STATUS: data_buf >= BCMWDT_STATUS_SIZE bytes, filled as below. */
#define BCMWDT_OP_STATUS	((UDI_GIO_OP_CUSTOM + 3) | UDI_GIO_DIR_READ)
/*
 * RESET: data_buf absent, or >= 4 bytes: the boot partition, 0 .. 62
 * (0, the default, is a normal boot; the Raspberry Pi firmware reads the
 * number back from PM_RSTS to pick a partition).  Resets the whole chip
 * about 150 us after the ack is sent: the client may never see the ack.
 */
#define BCMWDT_OP_RESET		((UDI_GIO_OP_CUSTOM + 4) | UDI_GIO_DIR_WRITE)
/*
 * HALT (power off): no data.  Partition 63 into PM_RSTS, then a reset:
 * the Raspberry Pi firmware sees 63 and halts instead of booting (the
 * board has no power switch; the PMIC-less Pi 1 stays powered, the SoC
 * idles).  As for RESET, the ack may never be seen.
 */
#define BCMWDT_OP_HALT		(UDI_GIO_OP_CUSTOM + 5)

/* STATUS answer: 32-bit little-endian words at these byte offsets */
#define BCMWDT_ST_FLAGS		0	/* BCMWDT_F_* */
#define BCMWDT_ST_TIMEOUT_MS	4	/* given to START (0: never) */
#define BCMWDT_ST_LEFT_MS	8	/* time left (0 when not armed) */
#define BCMWDT_ST_BOOT_RSTS	12	/* PM_RSTS as found at bind */
#define BCMWDT_ST_REASON	16	/* BCMWDT_REASON_*: the last reset */
#define BCMWDT_ST_PARTITION	20	/* boot partition at bind, 0..63 */
#define BCMWDT_ST_RSTS		24	/* PM_RSTS now */
#define BCMWDT_ST_MAX_MS	28	/* BCMWDT_MAX_TIMEOUT_MS */
#define BCMWDT_STATUS_SIZE	32

#define BCMWDT_F_RUNNING	0x1	/* started and not stopped */
#define BCMWDT_F_ARMED		0x2	/* PM_RSTC says so (hardware view) */

/* why the chip last reset, from PM_RSTS at bind (message 300 + code in
 * the driver's udiprops.txt names each) */
#define BCMWDT_REASON_UNKNOWN	0
#define BCMWDT_REASON_POWER_ON	1	/* PM_RSTS bit 12 */
#define BCMWDT_REASON_WATCHDOG	2	/* bit 5: watchdog or software reset */
#define BCMWDT_REASON_HALTED	3	/* partition 63: woke from a halt */

/* 0xFFFFF ticks of 1/65536 s */
#define BCMWDT_MAX_TIMEOUT_MS	15999

#endif
