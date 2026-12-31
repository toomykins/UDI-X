/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* kit_check(): one check for each stage, with one line for each result. The words of the
 * lines are fixed, as the guide and test/run.py look for them. */
#include "kit.h"
#include "mk_block.h"
#include "udi_x_blk.h"

static int
fail(int stage, const char *why)
{
	kit_print("KIT %d FAIL: %s\n", stage, why);
	return 1;
}

/* ---- 1: memory and output ---- */

#define BYTES	65536U

#if KIT_HAS_CHECKS
static unsigned char
pattern(unsigned i)
{
	return (unsigned char)(i * 7 + (i >> 8) + 1);
}

/* The whole way of a block: this client, the environment, the driver and back. */
static int
stage_1(void)
{
	struct mk_block_info info;
	unsigned char *data;
	unsigned i, count, wrong = 0;

	if (mk_block_info(0, &info) != 0 || !info.ramdisk || info.block_size == 0)
		return fail(1, "the driver udi_ramdisk did not start");
	count = BYTES / info.block_size;
	data = kit_alloc(BYTES);
	for (i = 0; i < BYTES; i++)
		data[i] = pattern(i);
	kit_wait_begin("the disk in memory");
	i = mk_ramdisk_op(0, UDI_X_BLK_OP_WRITE, 8, count, data) == (int)count;
	udi_memset(data, 0, BYTES);
	kit_wait_begin("the disk in memory");
	i = i && mk_block_read(0, 8, count, data) == (int)count;
	if (i) {
		for (i = 0; i < BYTES; i++)
			wrong += data[i] != pattern(i);
		(void)mk_ramdisk_op(0, UDI_X_BLK_OP_DISCARD, 8, count, NULL);
		i = 1;
	}
	kit_free(data);
	if (!i)
		return fail(1, "the driver reported an error");
	if (wrong != 0) {
		kit_print("KIT 1 FAIL: %u of %u bytes came back changed\n", wrong, BYTES);
		return 1;
	}
	kit_print("KIT 1 PASS: a UDI driver wrote and read back %u bytes\n", BYTES);
	return 0;
}
#else
static int stage_1(void) { return fail(1, "udi.o was built with --no-checks"); }
#endif

/* ---- 2: time ---- */

static uint64_t
next_step(uint64_t from)
{
	uint64_t now;

	while ((now = kit_now()) == from)
		kit_watch_clock();		/* stops if the clock does */
	return now;
}

static int
stage_2(void)
{
	uint64_t start, now, step = ~(uint64_t)0, real, took;
	uint32_t rest;
	int i;

	if (!kit_has_time())
		return fail(2, "host_time_us() is missing. Write it in your kernel: see udikit.h");
	now = next_step(kit_now());
	for (i = 0; i < 10; i++) {
		start = now;
		now = next_step(start);
		if (now - start < step)
			step = now - start;
	}
	/* A clock in milliseconds or in ticks also moves. The CPU's counter shows it. */
	real = kit_reference_us();
	if (real != 0) {
		start = kit_now();
		while (kit_reference_us() - real < 200000)
			;
		real = kit_reference_us() - real;
		took = kit_now() - start;
		if (took < real / 2 || took > real * 2) {
			kit_print("KIT 2 FAIL: host_time_us() counted %s in %s microseconds. Its unit is wrong,\n"
				  "  or it missed ticks.\n", kit_number(took), kit_number(real));
			return 1;
		}
	}
#if KIT_HAS_CHECKS
	start = kit_now();
	kit_timer_start(50);
	kit_wait_begin("a timer");
	while (!kit_timer_done())
		kit_wait_turn();
	took = kit_now() - start;
	if (took < 50000) {
		kit_print("KIT 2 FAIL: a timer of 50 ms was over after %s us\n", kit_number(took));
		return 1;
	}
	kit_print("KIT 2 PASS: the clock moves in steps of %s us, 50 ms took %s ms%s\n",
		  kit_number(step), kit_number(kit_divide(took, 1000, &rest)),
		  real != 0 ? "" : " (no second clock to compare with)");
	return 0;
#else
	(void)rest;
	return fail(2, "udi.o was built with --no-checks");
#endif
}

/* ---- 3: a serial port ---- */

#define ECHO_US	5000000U

static int
stage_3(void)
{
	static const char line[] = "UDI-X: type something...\r\n";
	unsigned long returned = 0;
	uint64_t end;
	char data[64];
	long n;

	if (!kit_serial_linked())
		return fail(3, "udi.o has no driver for a serial port. Add udi_uart16550 to the build command");
	if (kit_serial_count() == 0)
		return fail(3, "no driver found a serial port. Did your kernel call kit_add_device()?");
	if (kit_serial_speed(0, 115200) != 0)
		return fail(3, "the port does not take 115200 baud");
	if (kit_serial_write(0, line, sizeof line - 1) != (long)sizeof line - 1)
		return fail(3, "the port did not send the line");
	kit_print("KIT 3: what arrives in the next 5 seconds goes back\n");
	end = kit_now() + ECHO_US;
	while (kit_now() < end) {
		n = kit_serial_read(0, data, sizeof data);
		if (n > 0 && kit_serial_write(0, data, (size_t)n) == n)
			returned += (unsigned long)n;
		else if (n != 0)
			return fail(3, "the port reported an error");
		kit_run(1);
	}
	kit_print("KIT 3 PASS: port 0 (%s) sent %u bytes, returned %s\n", kit_parent_of("serialmap"),
		  (udi_ubit32_t)(sizeof line - 1), kit_number(returned));
	return 0;
}

/* ---- 4: PCI ---- */

/* Registers that may be read without any effect: the device says so with a bit. */
static void
try_map(void)
{
	const struct kit_known *d, *found = NULL;
	volatile uint32_t *p;
	int i, reg = 0;

	for (d = kit_devices; d != NULL && found == NULL; d = d->next)
		for (i = 0; i < 6 && found == NULL; i++)
			if (kit_is_pci(d) && d->reg[i].size >= 4 && d->reg[i].base != 0 &&
			    d->reg[i].prefetchable) {
				found = d;
				reg = i;
			}
	if (found == NULL) {
		kit_print("KIT 4: no device has memory that is safe to read, so host_map() was not tried\n");
		return;
	}
	kit_print("KIT 4: host_map() for %s, address %s\n", kit_name_of(found),
		  kit_address(found->reg[reg].base));
	p = kit_map(found, found->reg[reg].base, found->reg[reg].size < 4096 ? found->reg[reg].size : 4096);
	kit_print("KIT 4: it is at %s, and a read returns %s\n", kit_address((uintptr_t)p),
		  kit_address(*p));
}

static int
stage_4(void)
{
	const struct kit_known *d;
	unsigned with_driver = 0;

	if (!kit_pci_reachable())
		return fail(4, "there is no way to PCI configuration space. Write host_pci_read() and\n"
			    "  host_pci_write(), or call kit_pci_ecam() before kit_start()");
	if (kit_functions() == 0)
		return fail(4, "no PCI device answered. Is there a PCI bus?");
	for (d = kit_devices; d != NULL; d = d->next) {
		const char *driver;

		if (!kit_is_pci(d))
			continue;
		driver = kit_driver_of(d);
		with_driver += driver != NULL;
		kit_print("%s class %02x%02x%02x irq %u: %s\n", kit_name_of(d), (udi_ubit32_t)d->class_code,
			  (udi_ubit32_t)d->subclass, (udi_ubit32_t)d->interface, (udi_ubit32_t)d->irq[0],
			  driver != NULL ? driver : "no driver");
	}
	try_map();
	kit_print("KIT 4 PASS: %u PCI devices, %u with a driver\n", (udi_ubit32_t)kit_functions(),
		  (udi_ubit32_t)with_driver);
	return 0;
}

int
kit_check(int stage)
{
	static int (*const checks[])(void) = { stage_1, stage_2, stage_3, stage_4 };
	int failed;

	kit_enter("kit_check");			/* only its tests: the checks make calls too */
	kit_leave();
	if (stage < 1 || stage > 4) {
		kit_print("KIT %d FAIL: this version of the kit has checks for the stages 1 to 4\n", stage);
		return 1;
	}
	failed = checks[stage - 1]();
	kit_print(KIT_SAYS "at most %s of %s KiB of the heap were in use so far\n",
		  kit_number((kit_heap_most() + 1023) >> 10), kit_number(kit_heap_size() >> 10));
	return failed;
}
