/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * A kernel that moves data on every disk and network card, and looks at all of it. The
 * same test runs at each level: with the simple functions only, or with one or all of them
 * replaced (WITH_IRQ, WITH_HALT, WITH_MORE, WITH_OWN_PCI). run.py is at the other end. It
 * compares the disks' images and each frame with what it has worked out by itself, so the
 * formulas for the data are in both files.
 */
#include "../udikit.h"
#include "../example/pc.h"
#include "irq.h"

#define ALIGNED(n) __attribute__((aligned(n)))
#define KIB	1024U
static unsigned char heap[2048 * KIB] ALIGNED(4096);
static unsigned char dma[1024 * KIB] ALIGNED(4096);
static unsigned char data[200 * KIB + 2];

static void
say(const char *text, unsigned long n)
{
	char digits[24], *p = digits + 23;

	*p = 0;
	do
		*--p = (char)('0' + n % 10);
	while ((n /= 10) != 0);
	print(text);
	print(p);
}

static void
line(const char *text, unsigned long n)
{
	say(text, n);
	print("\n");
}

static void
must(int right, const char *what, long result)
{
	if (right)
		return;
	print("test: FAIL: ");
	print(what);
	line(result < 0 ? ", result -" : ", result ", (unsigned long)(result < 0 ? -result : result));
	end(1);
}

/* ---- the functions of the kernel ---- */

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
void *host_map(uint64_t physical, size_t size) { (void)size; return (void *)(uintptr_t)physical; }

#ifdef WITH_IRQ
static unsigned switched_on;
int
host_irq_on(unsigned irq, int level)
{
	must(level == (irq > 4), "host_irq_on() for the interrupt", (long)irq);	/* COM2, or PCI */
	switched_on |= 1U << irq;
	irq_mask(irq, 0);
	return 1;
}
void host_irq_off(unsigned irq) { irq_mask(irq, 1); }
#endif

#ifdef WITH_HALT
#define TICK	1000U
static uint64_t halted;
void
host_idle(uint64_t until)
{
	uint64_t now = host_time_us();

	kit_cpu_halt(until, TICK);		/* it returns at once if it must not halt */
	halted += host_time_us() - now;
}
#endif

#ifdef WITH_MORE
#define AT_START	(192 * KIB)
static unsigned more_calls;
void *
host_more_memory(size_t size, size_t *got)
{
	static size_t used = AT_START;
	void *p = heap + used;

	size = (size + 4095) & ~(size_t)4095;
	if (size > sizeof heap - used)
		return NULL;
	used += size;
	*got = size;
	more_calls++;
	return p;
}
#else
#define AT_START	sizeof heap
#endif

#ifdef WITH_OWN_PCI
static unsigned pci_calls;
static uint32_t
select(unsigned address, unsigned offset)
{
	uint32_t v;

	pci_calls++;
	__asm__ __volatile__("outl %0, %1" : : "a"(0x80000000U | address << 8 | (offset & 0xFC)),
			     "Nd"((uint16_t)0xCF8));
	__asm__ __volatile__("inl %1, %0" : "=a"(v) : "Nd"((uint16_t)0xCFC));
	return v;
}

uint32_t
host_pci_read(unsigned address, unsigned offset, unsigned width)
{
	return select(address, offset) >> 8 * (offset & 3) & 0xFFFFFFFFU >> (32 - 8 * width);
}

void
host_pci_write(unsigned address, unsigned offset, unsigned width, uint32_t value)
{
	unsigned shift = 8 * (offset & 3);
	uint32_t mask = 0xFFFFFFFFU >> (32 - 8 * width) << shift;
	uint32_t v = (select(address, offset) & ~mask) | (value << shift & mask);

	__asm__ __volatile__("outl %0, %1" : : "a"(v), "Nd"((uint16_t)0xCFC));
}
#endif

/* ---- disks ---- */

/* What the test writes to byte `at' of a disk */
static unsigned char
disk_byte(int disk, uint32_t at)
{
	return (unsigned char)(at * 31 + (at >> 9) * 7 + (at >> 17) + (unsigned)disk * 13 + 5);
}

static uint32_t
checksum(uint32_t crc, const unsigned char *p, size_t size)
{
	int bit;

	for (crc = ~crc; size--; p++)
		for (crc ^= *p, bit = 0; bit < 8; bit++)
			crc = crc >> 1 ^ (crc & 1 ? 0xEDB88320U : 0);
	return ~crc;
}

static void
write_and_read(int disk, const struct kit_disk *info, uint32_t block, uint32_t count)
{
	uint32_t start = block * info->block_size, size = count * info->block_size, i;
	unsigned char *p = data + 1;		/* at an odd address */
	int result;

	for (i = 0; i < size; i++)
		p[i] = disk_byte(disk, start + i);
	result = kit_disk_write(disk, block, count, p);
	must(result == 0, "a disk did not write", result);
	for (i = 0; i < size; i++)
		p[i] = 0;
	p[size] = 0x5A;
	result = kit_disk_read(disk, block, count, p);
	must(result == 0, "a disk did not read", result);
	must(p[size] == 0x5A, "a disk wrote behind the buffer, blocks", (long)count);
	for (i = 0; i < size; i++)
		must(p[i] == disk_byte(disk, start + i), "a disk returned other data, at byte", (long)(start + i));
}

static void
test_disk(int disk)
{
	struct kit_disk info;
	uint32_t blocks, block, count, crc = 0, last;
	int result = kit_disk_info(disk, &info);

	must(result == 0, "kit_disk_info()", result);
	must(!info.writable, "a disk can be written to at the start", 0);
	blocks = (uint32_t)info.blocks;
	last = blocks - 1;

#ifdef DISK_FAR					/* a number of a block needs more than 32 bits */
	{
		const uint64_t far = ((uint64_t)1 << 32) + 5;
		uint32_t i, any = 0;

		must(info.blocks == (uint64_t)DISK_FAR << 21, "another size, in GiB", (long)(info.blocks >> 21));
		result = kit_disk_allow_writes(disk);
		must(result == 0, "kit_disk_allow_writes()", result);
		for (i = 0; i < 512; i++)
			data[i] = disk_byte(disk, i);
		result = kit_disk_write(disk, far, 1, data);
		must(result == 0, "a disk did not write", result);
		result = kit_disk_read(disk, 5, 1, data);
		for (i = 0; i < 512; i++)
			any |= data[i];
		must(result == 0 && any == 0, "block 5 changed", result);
		result = kit_disk_read(disk, far, 1, data);
		for (i = 0; i < 512; i++)
			must(data[i] == disk_byte(disk, i), "a disk returned other data, at byte", (long)i);
		must(result == 0, "a disk did not read", result);
		result = kit_disk_read(disk, info.blocks, 1, data);
		must(result == KIT_BAD, "a read behind the end", result);
		return;
	}
#endif

#ifdef DISK_ERROR
	_Static_assert((DISK_ERROR + 10) * 512 < sizeof data, "the buffer is too small");
	/* One block cannot be read. That must be told, and must not touch the others. */
	result = kit_disk_read(disk, DISK_ERROR - 10, 20, data);
	must(result == KIT_FAILED, "a read of 20 blocks with a bad one", result);
	result = kit_disk_read(disk, DISK_ERROR, 1, data);
	must(result == KIT_FAILED, "a read of a bad block", result);
	result = kit_disk_read(disk, 0, DISK_ERROR, data);
	must(result == 0, "a read of all blocks before the bad one", result);
	crc = checksum(0, data, DISK_ERROR * info.block_size);
	result = kit_disk_read(disk, DISK_ERROR + 1, 1, data);
	must(result == 0, "a read of the block after the bad one", result);
	crc = checksum(crc, data, info.block_size);
	line("test: checksum around the bad block ", crc);
	return;
#endif
	/* all of it, before anything changes, in pieces that do not fit the client's 64 KiB */
	for (block = 0; block < blocks; block += count) {
		count = 200 * KIB / info.block_size - 1;
		if (count > blocks - block)
			count = blocks - block;
		result = kit_disk_read(disk, block, count, data);
		must(result == 0, "a disk did not read", result);
		crc = checksum(crc, data, count * info.block_size);
	}
	say("test: disk ", (unsigned long)disk);
	say(" blocks ", blocks);
	say(" of ", info.block_size);
	line(" checksum ", crc);

	/* what must not work, and must leave no trace on the disk */
	result = kit_disk_write(disk, 0, 1, data);
	must(result == KIT_READ_ONLY, "a write that was not allowed", result);
#ifdef DISK_REFUSES
	result = kit_disk_allow_writes(disk);
	must(result == 0, "kit_disk_allow_writes()", result);
	result = kit_disk_write(disk, 0, 1, data);
	must(result == KIT_READ_ONLY, "a write to a disk that is write-protected", result);
	return;
#endif
	result = kit_disk_allow_writes(disk);
	must(result == 0, "kit_disk_allow_writes()", result);
	result = kit_disk_info(disk, &info);
	must(result == 0 && info.writable, "a disk stays read-only", result);
#ifdef DISK_NO_FLUSH
	result = kit_disk_write(disk, 0, 1, data);
	must(result == 0, "a disk did not write", result);
	result = kit_disk_flush(disk);
	must(result == KIT_FAILED, "a flush that the disk refuses", result);
	return;
#endif
	result = kit_disk_write(disk, last, 2, data);
	must(result == KIT_BAD, "a write past the end", result);
	result = kit_disk_write(disk, blocks - 150 * KIB / info.block_size, 200 * KIB / info.block_size, data);
	must(result == KIT_BAD, "a long write past the end", result);
	result = kit_disk_read(disk, blocks, 1, data);
	must(result == KIT_BAD, "a read behind the end", result);
	result = kit_disk_read(disk, ~(uint64_t)0, 1, data);
	must(result == KIT_BAD, "a read far behind the end", result);
	result = kit_disk_read(disk, 1, ~(size_t)0, data);
	must(result == KIT_BAD, "a read of far too much", result);
	result = kit_disk_read(disk, blocks, 0, data);
	must(result == 0, "a read of nothing", result);
	result = kit_disk_read(kit_disk_count(), 0, 1, data);
	must(result == KIT_NONE, "a read from no disk", result);

	/* the first and the last block, one in between, and more than the client takes at once */
	write_and_read(disk, &info, 0, 1);
	write_and_read(disk, &info, last, 1);
	write_and_read(disk, &info, 7, 1);
	write_and_read(disk, &info, 100, 160 * KIB / info.block_size + 1);
	/* one block less than it takes, all it takes, and one more */
	write_and_read(disk, &info, blocks / 2, 64 * KIB / info.block_size - 1);
	write_and_read(disk, &info, blocks / 2 + blocks / 16, 64 * KIB / info.block_size);
	write_and_read(disk, &info, blocks / 2 + blocks / 8, 64 * KIB / info.block_size + 1);
	result = kit_disk_flush(disk);
	must(result == 0, "kit_disk_flush()", result);
	line("test: written to disk ", (unsigned long)disk);
}

/* While the cards work: a block that was written above, from the first disk */
static void
look_at_disk(void)
{
	struct kit_disk info;
	uint32_t i, start;
	int result;

	if (kit_disk_count() == 0)
		return;
	(void)kit_disk_info(0, &info);
	start = 100 * info.block_size;
	result = kit_disk_read(0, 100, 1, data);
	must(result == 0, "the disk did not read while a card worked", result);
	for (i = 0; i < info.block_size; i++)
		must(data[i] == disk_byte(0, start + i), "the disk returned other data while a card worked", (long)i);
}

/* ---- network cards ---- */

#define FRAMES	120			/* that we send first */
#define TYPE	0x88B5			/* for experiments */
#define TYPE_END	0x88B6		/* the host has sent all it wants to */

static unsigned
size_of_frame(unsigned n)
{
	static const uint16_t first[] = { 14, 15, 59, 60, 61, 1514, 1513, 64 };

	return n < 8 ? first[n] : 14 + n * 397 % 1501;
}

static void
send(int card, const unsigned char *frame, unsigned size)
{
	int result, turns = 0;

	while ((result = kit_net_send(card, frame, size)) == KIT_BUSY && turns++ < 10000000)
		(void)kit_poll();
	must(result == 0, "kit_net_send()", result);
}

/* 1514 bytes, or 4 more with a VLAN tag */
static unsigned char frame[1518];

static long
receive(int card)
{
	uint64_t end = host_time_us() + 30000000;
	long size;

	while ((size = kit_net_receive(card, frame, sizeof frame)) == 0) {
		must(host_time_us() < end, "no frame came for 30 seconds", 0);
		kit_run(1);
	}
	must(size >= 14, "kit_net_receive()", size);
	return size;
}

static void
test_card(int card)
{
	static const char marks[] = "0123456789abcdef";
	uint8_t us[6];
	unsigned n, i, returned = 0, others = 0, tagged = 0;
	uint64_t end = host_time_us() + 10000000;
	int result = kit_net_address(card, us);
	long size;

	must(result == 0, "kit_net_address()", result);
	while ((result = kit_net_link(card)) == 0 && host_time_us() < end)
		kit_run(10);
	must(result == 1, "no link", result);

	must(kit_net_send(card, frame, 13) == KIT_BAD, "a frame that is too small", 0);
	must(kit_net_send(card, frame, 1515) == KIT_BAD, "a frame that is too large", 0);
	must(kit_net_receive(card, frame, 1517) == KIT_BAD, "a buffer that is too small", 0);
	must(kit_net_send(kit_net_count(), frame, 60) == KIT_NONE, "a frame for no card", 0);
	must(kit_net_receive(kit_net_count(), frame, sizeof frame) == KIT_NONE, "a frame from no card", 0);

	/* ours, of all sizes */
	for (n = 0; n < FRAMES; n++) {
		for (i = 0; i < 6; i++) {
			frame[i] = 0xFF;
			frame[6 + i] = us[i];
		}
		frame[12] = TYPE >> 8;
		frame[13] = TYPE & 0xFF;
		for (i = 14; i < size_of_frame(n); i++)
			frame[i] = (unsigned char)(n * 17 + i * 3 + (i >> 8));
		send(card, frame, size_of_frame(n));
	}

	/* the host's: each goes back to its sender, with all its data turned over */
	for (;;) {
		size = receive(card);
		if (size > 1514) {
			must(frame[12] == 0x81 && frame[13] == 0, "a long frame without a tag", size);
			tagged++;
			continue;
		}
		if (frame[12] == (TYPE_END >> 8) && frame[13] == (TYPE_END & 0xFF))
			break;
		must(frame[12] == TYPE >> 8 && frame[13] == (TYPE & 0xFF), "a frame of another type", frame[12]);
		for (i = 0; i < 6 && (frame[0] == 0xFF || frame[i] == us[i]); i++)
			;
		if (i < 6) {			/* udikit.h says that this can happen */
			others++;
			continue;
		}
		for (i = 0; i < 6; i++) {
			frame[i] = frame[6 + i];
			frame[6 + i] = us[i];
		}
		for (i = 14; i < (unsigned)size; i++)
			frame[i] ^= 0xFF;
		send(card, frame, (unsigned)size);
		if (returned % 8 == 0)
			look_at_disk();
		if (returned % 8 == 4 && kit_serial_count() != 0)
			must(kit_serial_write(0, marks + returned / 8 % 16, 1) == 1, "kit_serial_write()", 0);
		returned++;
	}
	/* the last ones are still on their way */
	kit_run(200);
	say("test: card ", (unsigned long)card);
	say(" sent ", FRAMES);
	say(" returned ", returned);
	say(" for others ", others);
	line(" tagged ", tagged);
}

/* ---- the kernel ---- */

void
kernel_main(void)
{
	static const struct kit_device com2 = {
		.vendor = 0x5043, .device = 0x0501,
		.reg = { { .base = 0x2F8, .size = 8, .ports = 1 } },
		.irq = { 3 },
	};
	int i;

	print("test: begin\n");
	kit_add_device(&com2);
	/* in two pieces, as a kernel's allocator may have it */
	kit_dma_memory(dma, (uintptr_t)dma, sizeof dma / 2);
	kit_dma_memory(dma + sizeof dma / 2, (uintptr_t)dma + sizeof dma / 2, sizeof dma / 2);
#ifdef WITH_IRQ
	irq_start(1000);
#endif
	kit_start(heap, AT_START);
	line("test: disks ", (unsigned long)kit_disk_count());
	line("test: cards ", (unsigned long)kit_net_count());
	for (i = 0; i < kit_disk_count(); i++)
		test_disk(i);
	for (i = 0; i < kit_net_count(); i++)
		test_card(i);
#ifdef WITH_IRQ
	line("test: interrupts in use ", switched_on);
	for (i = 1; i < 16; i++)
		if (irq_count[i] != 0) {
			say("test: interrupt ", (unsigned long)i);
			line(" came ", irq_count[i]);
		}
#endif
#ifdef WITH_HALT
	{
		uint64_t start = host_time_us(), before = halted;

		kit_run(1000);			/* nothing to do */
		line("test: of 1000 us halted ", (unsigned long)(uint32_t)(halted - before) /
		     ((unsigned long)(uint32_t)(host_time_us() - start) / 1000));
	}
#endif
#ifdef WITH_MORE
	line("test: host_more_memory calls ", more_calls);
#endif
#ifdef WITH_OWN_PCI
	line("test: host_pci_read calls ", pci_calls);
#endif
	(void)look_at_disk;
	print("test: end\n");
	end(0);
}
