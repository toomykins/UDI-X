/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* The example adapter, example/rtc: run.py compares the times with those QEMU was given. */
#include "../udikit.h"
#include "../example/pc.h"
#include "../example/rtc/kit_rtc.h"

static unsigned char heap[1024 * 1024] __attribute__((aligned(16)));

void
host_write(const char *text, size_t size)
{
	char one[2] = { 0, 0 };

	while (size--) {
		one[0] = *text++;
		print(one);
	}
}

void host_stop(void) { end(1); }
uint64_t host_time_us(void) { return kit_cpu_clock_us(0); }

static void
number(unsigned n)
{
	char digits[11], *p = digits + 10;

	*p = 0;
	do
		*--p = (char)('0' + n % 10);
	while ((n /= 10) != 0);
	print(p);
	print(" ");
}

static void
show(void)
{
	struct kit_rtc_time t = { 0, 0, 0, 0, 0, 0 };
	int result = kit_rtc_read(&t);

	print("test: clock ");
	number((unsigned)-result);
	number(t.year), number(t.month), number(t.day);
	number(t.hour), number(t.minute), number(t.second);
	print("\n");
}

void
kernel_main(void)
{
#ifndef CASE_no_clock_device
	/* The PC's clock is no PCI device. udi_rtc knows it by this made-up number. */
	static const struct kit_device rtc = {
		.vendor = 0x434d, .device = 0x4f44,
		.reg = { [1] = { .base = 0x70, .size = 2, .ports = 1 } },	/* its register set 1 */
		.irq = { 8 },
	};

	kit_add_device(&rtc);
#endif
	print("test: begin\n");
	kit_start(heap, sizeof heap);
	show();
	kit_run(3000);
	show();
	print("test: end\n");
	end(0);
}
