/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */
#ifndef QT_MMC_H
#define QT_MMC_H
#include <stddef.h>
#include <stdint.h>

/* Test client for the slot of one SD host controller, "client mmc", instead of
 * udi_sdmmc. The test is the card driver: it sends single commands. The
 * constants are those of udi_x_mmc.h. */
struct qt_mmc_info {
	uint32_t caps, ocr_avail, f_min, f_max, max_blocks, max_blk_len, slot_gen;
	unsigned max_req, state;
};

/* What the controller said at bind, or NULL while no client is bound. */
const struct qt_mmc_info *qt_mmc_info(void);

struct qt_mmc_command {
	/* the request, as in udi_x_mmc_cmd_cb_t */
	unsigned opcode, resp_type, data, data_flags;
	uint32_t arg, blksz, blocks, sbc_arg, timeout_ms, slot_gen;
	void *buf;			/* bytes to write, or room for what is read */
	size_t size;			/* in buf */
	/* the answer */
	int done;			/* it has come */
	unsigned status;		/* UDI status */
	uint32_t resp[4], blocks_done, stop_resp;
	size_t got;			/* READ: bytes in the driver's buffer */
};

/* Queue a command. It belongs to the client until done is set. At most
 * QT_MMC_MAX at a time. */
#define QT_MMC_MAX	8
void qt_mmc_start(struct qt_mmc_command *c);
/* The same, and wait. Returns the status. */
unsigned qt_mmc_run(struct qt_mmc_command *c);

/* Set the bus, 3.3 V. Returns the status, and the clock that was set. */
unsigned qt_mmc_bus(unsigned power, unsigned vdd, unsigned width, uint32_t clock, uint32_t *set);

#endif
