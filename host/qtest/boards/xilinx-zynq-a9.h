/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* A board with a Xilinx Zynq-7000. Both Arm versions of QEMU have it.
 * Addresses and interrupts are those of UG585 and of Linux's zynq-7000.dtsi. */
#ifndef QT_XILINX_ZYNQ_A9_H
#define QT_XILINX_ZYNQ_A9_H
#include "qtest.h"

#define ZYNQ_SLCR	0xf8000000
#define ZYNQ_TTC0	0xf8001000	/* interrupts 10 to 12 */
#define ZYNQ_TTC1	0xf8002000	/* interrupts 37 to 39 */
#define ZYNQ_DEVCFG	0xf8007000	/* interrupt 8 */
#define ZYNQ_XADC	0xf8007100	/* interrupt 7 */

#define ZYNQ_PS_CLK	33333333	/* the crystal, in QEMU too */

#define ZYNQ_BOARD(target) { \
	.name = "xilinx-zynq-a9", .qemu = target, .machine = "xilinx-zynq-a9", \
	.ram_base = 0, .ram_size = 128 << 20, \
	.intercept = { .path = "/machine/unattached/device[3]/gic" }, \
}
static const struct qt_board xilinx_zynq_a9 __attribute__((unused)) = ZYNQ_BOARD("arm");
static const struct qt_board xilinx_zynq_a9_a64 __attribute__((unused)) = ZYNQ_BOARD("aarch64");

#endif
