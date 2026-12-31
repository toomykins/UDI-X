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

/* Which of three things is missing: the call, the right numbers, or the port itself? */
static int
no_serial_port(void)
{
	const struct kit_known *d;

	for (d = kit_devices; d != NULL; d = d->next)
		if (!kit_is_pci(d) && d->vendor != KIT_TEST_VENDOR && kit_driver_of(d) == NULL)
			break;
	if (d == NULL)
		return fail(3, "no driver found a serial port. Your kernel did not name one: call\n"
			    "  kit_add_device() before kit_start()");
	kit_print("KIT 3 FAIL: no driver found a serial port. Your kernel named %s,\n  ", kit_name_of(d));
	if (kit_refused("udi_x_serial") != NULL)
		kit_print("but no serial port answers there. QEMU has COM2 only with a second option -serial.\n");
	else
		kit_print("but no driver in udi.o knows this vendor and device. Compare them with the lines\n"
			  "  `device' in the driver's udiprops.txt.\n");
	return 1;
}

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
		return no_serial_port();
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

/* Registers that may be read without any effect: the device says so with a bit. A graphics
 * card often has its own above 4 GiB, where host_map() may well refuse: that is no mistake. */
static void
try_map(void)
{
	const struct kit_known *d, *found = NULL;
	volatile uint32_t *p;
	int i, reg = 0;

	for (d = kit_devices; d != NULL && found == NULL; d = d->next)
		for (i = 0; i < 6 && found == NULL; i++)
			if (kit_is_pci(d) && d->reg[i].size >= 4 && d->reg[i].base != 0 &&
			    d->reg[i].base >> 32 == 0 && d->reg[i].prefetchable) {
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

/* ---- 5: a disk ---- */

/* CRC-32, as zlib and gzip have it, so that anybody can compare it with the disk's image */
static uint32_t
checksum(uint32_t crc, const unsigned char *data, size_t size)
{
	int bit;

	for (crc = ~crc; size--; data++)
		for (crc ^= *data, bit = 0; bit < 8; bit++)
			crc = crc >> 1 ^ (crc & 1 ? 0xEDB88320U : 0);
	return ~crc;
}

static int
disk_failed(int disk, const char *what, int result)
{
	kit_print("KIT 5 FAIL: disk %d %s (result %d).\n"
		  "  If no disk works: is the bus address right that kit_dma_memory() got?\n",
		  disk, what, result);
	(void)kit_find_lost_interrupts();
	return 1;
}

static int
check_disk(int disk, unsigned char *data)
{
	struct kit_disk info;
	uint32_t first = 0, again = 0;
	size_t count;
	int result, turn;

	result = kit_disk_info(disk, &info);
	if (result != 0)
		return disk_failed(disk, "is there, but not ready", result);
	count = BYTES / info.block_size;
	if (count > info.blocks)
		count = (size_t)info.blocks;
	/* the start and the end, and all of it twice */
	for (turn = 0; turn < 2; turn++) {
		uint32_t *sum = turn == 0 ? &first : &again;

		udi_memset(data, 0x55 * (turn + 1), BYTES);
		result = kit_disk_read(disk, 0, count, data);
		if (result != 0)
			return disk_failed(disk, "did not read its first blocks", result);
		*sum = checksum(0, data, count * info.block_size);
		udi_memset(data, 0x55 * (turn + 1), BYTES);
		result = kit_disk_read(disk, info.blocks - count, count, data);
		if (result != 0)
			return disk_failed(disk, "did not read its last blocks", result);
		*sum = checksum(*sum, data, count * info.block_size);
	}
	if (first != again) {
		kit_print("KIT 5 FAIL: disk %d gave other data the second time\n", disk);
		return 1;
	}
	kit_print("KIT 5 PASS: disk %d (%s), %s blocks of %u bytes, checksum %08x\n", disk, info.name,
		  kit_number(info.blocks), (udi_ubit32_t)info.block_size, first);
	return 0;
}

static int
stage_5(void)
{
	unsigned char *data;
	int disk, failed = 0;

	if (!kit_disk_linked())
		return fail(5, "udi.o has no driver for a disk. Add one to the build command, such as\n"
			    "  udi_vioblk, udi_ahci or udi_nvme");
	if (kit_disk_count() == 0)
		return fail(5, "no driver found a disk. kit_check(4) shows which devices are there. If the\n"
			    "  driver has its device: is the bus address right that kit_dma_memory() got?");
	data = kit_alloc(BYTES);
	for (disk = 0; disk < kit_disk_count(); disk++) {
		const struct kit_known *d = kit_device_behind("scsimap", disk);

		failed |= check_disk(disk, data);
		if (disk == 0 || d != kit_device_behind("scsimap", disk - 1))
			kit_name_silent_interrupt(d);
	}
	kit_free(data);
	return failed;
}

/* ---- 6: network ---- */

#define SECOND	1000000U

/* Who has 10.0.2.2? That is QEMU itself with -netdev user, and we say that we are 10.0.2.15,
 * as a guest there is by custom. */
static const uint8_t question[42] = {
	0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0, 0, 0, 0, 0, 0, 0x08, 0x06,
	0, 1, 0x08, 0, 6, 4, 0, 1,
	0, 0, 0, 0, 0, 0, 10, 0, 2, 15,
	0, 0, 0, 0, 0, 0, 10, 0, 2, 2
};

static int
is_answer(const uint8_t *frame, long size, const uint8_t *us)
{
	return size >= 42 && udi_memcmp(frame, us, 6) == 0 && udi_memcmp(frame + 12, question + 12, 8) == 0 &&
	       frame[20] == 0 && frame[21] == 2 && udi_memcmp(frame + 28, question + 38, 4) == 0;
}

/* Smaller frames are not allowed on a cable, so this one is filled up to 60 bytes. In the
 * first milliseconds a card can have a link and no buffers yet. */
static int
ask(int card, const uint8_t *us)
{
	uint8_t frame[60];
	uint64_t end = kit_now() + SECOND;
	int result;

	udi_memset(frame, 0, sizeof frame);
	udi_memcpy(frame, question, sizeof question);
	udi_memcpy(frame + 6, us, 6);
	udi_memcpy(frame + 22, us, 6);
	while ((result = kit_net_send(card, frame, sizeof frame)) == KIT_BUSY && kit_now() < end)
		kit_run(1);
	return result;
}

static int
stage_6(void)
{
	uint8_t us[6], *frame;
	uint64_t end;
	int turn, result, done = 0;
	long size;

	if (!kit_net_linked())
		return fail(6, "udi.o has no driver for a network card. Add one to the build command, such as\n"
			    "  udi_em");
	if (kit_net_count() == 0)
		return fail(6, "no driver found a network card. kit_check(4) shows which devices are there");
	for (end = kit_now() + 5 * SECOND; kit_net_link(0) != 1 && kit_now() < end;)
		kit_run(10);
	if (kit_net_address(0, us) != 0)
		return fail(6, "card 0 is there, but not ready");
	if (kit_net_link(0) != 1) {
		(void)kit_find_lost_interrupts();
		return fail(6, "card 0 has no link after 5 seconds. Is the cable in?");
	}
	frame = kit_alloc(2048);
	for (turn = 0; turn < 3 && !done; turn++) {
		result = ask(0, us);
		if (result != 0) {
			kit_free(frame);
			kit_print("KIT 6 FAIL: card 0 did not take a frame (result %d)\n", result);
			return 1;
		}
		for (end = kit_now() + SECOND; !done && kit_now() < end; kit_run(1))
			while (!done && (size = kit_net_receive(0, frame, 2048)) > 0)
				done = is_answer(frame, size, us);
	}
	if (done)
		kit_print("KIT 6 PASS: card 0 (%s) %02x:%02x:%02x:%02x:%02x:%02x, 10.0.2.2 is at "
			  "%02x:%02x:%02x:%02x:%02x:%02x\n", kit_net_driver(0), us[0], us[1], us[2], us[3], us[4],
			  us[5], frame[22], frame[23], frame[24], frame[25], frame[26], frame[27]);
	kit_free(frame);
	kit_name_silent_interrupt(kit_device_behind("netmap", 0));
	if (done)
		return 0;
	fail(6, "nobody answered for 10.0.2.2. That address is QEMU's own with -netdev user. In another\n"
		"  network nobody may have it. If you use QEMU: is the bus address right that\n"
		"  kit_dma_memory() got?");
	(void)kit_find_lost_interrupts();
	return 1;
}

int
kit_check(int stage)
{
	static int (*const checks[])(void) = { stage_1, stage_2, stage_3, stage_4, stage_5, stage_6 };
	int failed;

	kit_enter("kit_check");			/* only its tests: the checks make calls too */
	kit_leave();
	if (stage < 1 || stage > 6) {
		kit_print("KIT %d FAIL: the stages are 1 to 6\n", stage);
		return 1;
	}
	failed = checks[stage - 1]();
	kit_print(KIT_SAYS "at most %s of %s KiB of the heap were in use so far\n",
		  kit_number((kit_heap_most() + 1023) >> 10), kit_number(kit_heap_size() >> 10));
	if (stage >= 5 && kit_dma_size() != 0)
		kit_print(KIT_SAYS "%s of %s KiB for DMA are in use\n",
			  kit_number((kit_dma_used() + 1023) >> 10), kit_number(kit_dma_size() >> 10));
	return failed;
}
