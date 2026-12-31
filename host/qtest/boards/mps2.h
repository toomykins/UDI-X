/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* Arm's MPS2 and MPS3 boards with the FPGA images of application notes AN385,
 * AN511, AN505 and AN547. Addresses, interrupts and clocks are those of QEMU, which
 * names the notes as its source. */
#ifndef QT_MPS2_H
#define QT_MPS2_H
#include "qtest.h"

/* ---- AN385, Cortex-M3 (AN386, AN500: the same with other cores) ------------ */

#define AN385_SYSCLK	25000000u
#define AN385_TIMER0	0x40000000	/* interrupt 8 */
#define AN385_TIMER1	0x40001000	/* 9 */
#define AN385_DUALTIMER	0x40002000	/* 10 */
#define AN385_UART0	0x40004000	/* 0 receive, 1 transmit, 12 overrun */
#define AN385_UART3	0x40007000	/* 18, 19 */
#define AN385_WATCHDOG	0x40008000	/* the NMI */
#define AN385_FPGAIO	0x40028000
#define AN385_SCC	0x4002f000

static const struct qt_board mps2_an385 = {
	.name = "mps2-an385", .qemu = "arm", .machine = "mps2-an385",
	/* The core with its NVIC. Its input N is interrupt N. */
	.intercept = { .path = "/machine/armv7m" },
};

/* ---- AN511, Cortex-M3 with the DesignStart system --------------------------- */

#define AN511_SYSCLK	25000000u
#define AN511_UART3	0x4002d000	/* 46 receive or transmit */

static const struct qt_board mps2_an511 = {
	.name = "mps2-an511", .qemu = "arm", .machine = "mps2-an511",
	.intercept = { .path = "/machine/armv7m" },
};

/*
 * The boards with TrustZone. After a reset the peripheral protection
 * controllers let only secure accesses pass, and those of a qtest are not. So
 * give all of the peripherals to the non-secure world, as secure firmware does.
 * The addresses here are the non-secure ones.
 */
static inline void mps2_nonsecure(void)
{
	static const uint16_t ports[] = {	/* AHBNSPPCEXPn, APBNSPPCn, APBNSPPCEXPn */
			0x60, 0x64, 0x68, 0x6c, 0x70, 0x74, 0x80, 0x84, 0x88, 0x8c
	};
	unsigned i;

	for (i = 0; i < sizeof ports / sizeof *ports; i++)
		qt_write(0x50080000 + ports[i], 4, QT_LITTLE, 0xffff);
}

/* ---- AN505, Cortex-M33 with the IoT Kit subsystem ---------------------- */

#define AN505_SYSCLK	20000000u
#define AN505_TIMER0	0x40000000	/* 3 */
#define AN505_DUALTIMER	0x40002000	/* 5 */
#define AN505_WATCHDOG	0x40081000	/* 1, the non-secure one */
#define AN505_UART0	0x40200000	/* 32 receive, 33 transmit, 42 both */
#define AN505_UART2	0x40202000	/* 36, 37, 44 */
#define AN505_SCC	0x40300000
#define AN505_FPGAIO	0x40302000

static const struct qt_board mps2_an505 = {
	.name = "mps2-an505", .qemu = "arm", .machine = "mps2-an505",
	.intercept = { .path = "/machine/iotkit/cluster0/armv7m0" },
	.setup = mps2_nonsecure,
};

/* ---- AN547, Cortex-M55 with SSE-300 ------------------------------------------ */

#define AN547_SYSCLK	32000000u
#define AN547_PERIPHCLK	25000000u	/* of the UARTs and the rest of the FPGA */
#define AN547_FPGAIOCLK	20000000u	/* QEMU's. The board should have AN547_PERIPHCLK */
#define AN547_TIMER0	0x48000000	/* 3 */
#define AN547_TIMER2	0x48002000	/* 5 */
#define AN547_COUNTER	0x58100000	/* the control frame, secure only */
#define AN547_COUNTER_STATUS	0x48101000
#define AN547_SCC	0x49300000
#define AN547_FPGAIO	0x49302000
#define AN547_UART0	0x49303000	/* 33, 34, 43 */
#define AN547_UART5	0x49308000	/* 125, 126, 127 */

static const struct qt_board mps3_an547 = {
	.name = "mps3-an547", .qemu = "arm", .machine = "mps3-an547",
	.intercept = { .path = "/machine/iotkit/cluster0/armv7m0" },
	.setup = mps2_nonsecure,
};
#endif
