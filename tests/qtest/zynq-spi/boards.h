/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* The SPI and flash controllers of a Zynq-7000, ZynqMP and Versal, and the
 * boards. Include it after defining SETUP, their setup function. */
#include <stdio.h>
#include <string.h>
#include "qtest.h"

#define MHZ	1000000u
#define MIB	(1u << 20)

#define NOR(n)	QT_STRING("spi_cs" #n "_compatible", "jedec,spi-nor")
#define FAST(n)	QT_U32("spi_cs" #n "_max_hz", 50 * MHZ)
/* The attributes from the third on do not matter if there are fewer chip selects. */
#define NODE(id, kind, line, hz, n, ...) \
	static __attribute__((unused)) struct qt_device id = { \
		.name = #id, .compatible = { kind }, .regs = { __VA_ARGS__ }, .irqs = { QT_LINE(line) }, \
		.attrs = { QT_U32("plat_clock_frequency", (hz)), QT_U32("spi_num_cs", n), \
			   NOR(0), FAST(0), NOR(1), FAST(1), NOR(2), FAST(2), NOR(3), FAST(3) } \
	}
#define REGS(at, len)	{ .base = (at), .size = (len), .widths = 4 }

/* As in Linux's device trees, except that these do not have the window of the
 * Zynq-7000's Quad-SPI controller. qspi7000_dt is without. */
NODE(spi7000_0, "xlnx,zynq-spi-r1p6", 26, 166666666, 4, REGS(0xe0006000, 0x1000));
NODE(spi7000_1, "xlnx,zynq-spi-r1p6", 49, 166666666, 4, REGS(0xe0007000, 0x1000));
NODE(qspi7000, "xlnx,zynq-qspi-1.0", 19, 200 * MHZ, 1, REGS(0xe000d000, 0x1000), REGS(0xfc000000, 32 * MIB));
NODE(qspi7000_dt, "xlnx,zynq-qspi-1.0", 19, 200 * MHZ, 1, REGS(0xe000d000, 0x1000));
NODE(spi_mp_0, "cdns,spi-r1p6", 19, 200 * MHZ, 1, REGS(0xff040000, 0x1000));
NODE(spi_mp_1, "cdns,spi-r1p6", 20, 200 * MHZ, 1, REGS(0xff050000, 0x1000));
NODE(gqspi, "xlnx,zynqmp-qspi-1.0", 15, 125 * MHZ, 4, REGS(0xff0f0000, 0x1000), REGS(0xc0000000, 128 * MIB));
NODE(ospi, "xlnx,versal-ospi-1.0", 124, 200 * MHZ, 4, REGS(0xf1010000, 0x10000), REGS(0xc0000000, 512 * MIB));
/* With the multiplexer, which QEMU has in the PMC's IOU_SLCR. */
NODE(ospi_mux, "xlnx,versal-ospi-1.0", 124, 200 * MHZ, 4, REGS(0xf1010000, 0x10000), REGS(0xc0000000, 512 * MIB),
     REGS(0xf1060504, 4));

static const __attribute__((unused)) struct qt_board
	zynq = { .name = "xilinx-zynq-a9", .qemu = "arm", .machine = "xilinx-zynq-a9", .setup = SETUP,
		 .ram_base = 0, .ram_size = 128 * MIB, .intercept = { .path = "/machine/unattached/device[3]/gic" } },
	/* The 64-bit QEMU has the same board. */
	zynq_a64 = { .name = "xilinx-zynq-a9", .qemu = "aarch64", .machine = "xilinx-zynq-a9", .setup = SETUP,
		     .ram_base = 0, .ram_size = 128 * MIB, .intercept = { .path = "/machine/unattached/device[3]/gic" } },
	zcu102 = { .name = "xlnx-zcu102", .qemu = "aarch64", .machine = "xlnx-zcu102", .args = QT_LIST("-audio", "none"),
		   .setup = SETUP, .ram_base = 0, .ram_size = 128 * MIB, .intercept = { .path = "/machine/soc/gic" } },
	versal = { .name = "xlnx-versal-virt", .qemu = "aarch64", .machine = "xlnx-versal-virt", .setup = SETUP,
		   .ram_base = 0, .ram_size = 128 * MIB, .intercept = { .path = "/machine/xlnx-versal/apu-gic" } };

/* What the models of the Versal say if a case lets them, see README.md. The first
 * ends without a new line. A ? is any character. */
#define SAYS_DMA	"xlnx_csu_dma_read: Bad address 000000000000?000 for mem read"
#define SAYS_READ	"OSPI AHB rd while DAC disabled"
#define SAYS_WRITE	"OSPI AHB wr while DAC disabled"
#define SAYS_RUNNING	"size_pre_write: Starting DMA while already running."
#define SAYS_WORDS	"OSPI indirect op num bytes not word aligned"

static __attribute__((unused)) bool begins(const char *text, const char *with)
{
	while (*with && *text && (*with == '?' || *with == *text))
		with++, text++;
	return !*with;
}

/* .guest_errors lets everything through. Unbind, and allow these only. */
static __attribute__((unused)) void only_says(const char *a, const char *b, const char *c)
{
	const char *const allowed[] = { a, b, c };
	static char text[65536];
	const char *p = text;
	unsigned i, n = 0;
	FILE *f;

	if (qt_bound("zynqspi"))
		qt_unbind("zynqspi");
	qt_qemu_finish();
	f = fopen(qt_path("guest-errors.log"), "r");
	if (!f)
		qt_fatal("no log of the model");
	text[fread(text, 1, sizeof text - 1, f)] = '\0';
	fclose(f);
	/* what the board says before the test begins */
	while (begins(p, "/machine/xlnx-versal/") && strchr(p, '\n'))
		p = strchr(p, '\n') + 1;
	for (;;) {
		while (*p == '\n')
			p++;
		for (i = 0; i < 3; i++)
			if (allowed[i] && begins(p, allowed[i]))
				break;
		if (i == 3)
			break;
		p += strlen(allowed[i]);
		n++;
	}
	qt_check(!*p && n, "the model says %u times what it has to, and nothing else%s%.80s", n, *p ? ": " : "", p);
}

/* The boards' chips, with the images cs0.img to cs3.img */
#define MTD(unit, n)	"-drive", "if=mtd,index=" #unit ",format=raw,file={dir}/cs" #n ".img"
#define ON_SPI0		MTD(0, 0), MTD(1, 1), MTD(2, 2), MTD(3, 3)
#define ON_SPI1		MTD(4, 0), MTD(5, 1), MTD(6, 2), MTD(7, 3)
#define ON_QSPI		MTD(8, 0)
#define ON_GQSPI	MTD(2, 0), MTD(3, 1), MTD(4, 2), MTD(5, 3)
#define ON_OSPI		ON_SPI0
