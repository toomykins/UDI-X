/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * udikit.h -- UDI-X in your own kernel: the functions that your kernel supplies
 * (host_*), and those that it calls (kit_*). It needs no other UDI header, and
 * is also valid C++.
 *
 * The kit has no threads and needs no interrupts. Everything happens inside your
 * calls of kit_*, on your stack. So:
 *
 *  - Only one kit_* call may run at a time. If your kernel has threads or several
 *    CPUs, take one lock around every call. kit_irq() is the only exception.
 *  - Do not call the kit from an interrupt handler, except for kit_irq(), nor from
 *    a host_* function, except for the two kit_cpu_*().
 *  - Give it 16 KiB of stack. The tests on x86 used up to 5.
 */
#ifndef UDIKIT_H
#define UDIKIT_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ---- what your kernel supplies --------------------------------------------------
 *
 * Only host_write() is required: without it your kernel does not link. The kit has a
 * weak default for each of the others. It works, or it stops with a message that
 * names the missing function. kit_start() prints which defaults are in use.
 */

/* Stage 1. Print `size' bytes. They are not terminated by 0, and lines end in \n. */
void host_write(const char *text, size_t size);

/* Stage 1, optional. The kit cannot go on and has printed why. Must not return.
 * Default: an endless loop. */
void host_stop(void);

/* Optional. More memory for the heap, when kit_start()'s is used up: at least `size'
 * bytes, aligned to 16, that the kit keeps for good. Put the real size in *got.
 * Return NULL if there is none. Default: NULL. */
void *host_more_memory(size_t size, size_t *got);

/* Stage 2. Microseconds since some moment, never going back. Best is a counter of the
 * CPU: see kit_cpu_clock_us(). A count of timer interrupts will do only if interrupts
 * are on whenever you call the kit, and a wait of a few microseconds then takes a
 * whole tick. If the time stands still while the kit waits, the kit stops and says so.
 * Default: the kit stops when a driver first asks for the time. */
uint64_t host_time_us(void);

/* Optional. There is nothing to do before the time `until', or before an interrupt.
 * You may run something else, and return early for any reason. To halt the CPU, call
 * kit_cpu_halt() here, which does it only if that is safe. While a device is polled,
 * `until' is at most a millisecond away, else at most a second.
 * The kit calls this while it waits, in kit_run() and in kit_idle(). kit_poll() never
 * waits and never calls it. Default: return at once. */
void host_idle(uint64_t until);

/* Stage 4. Make `size' bytes of device registers at a physical address accessible
 * and return where they are. The kit never gives them back, and asks only once for the
 * same registers. Return NULL if you cannot, also for an address above those that your
 * kernel has mapped.
 * The accesses must not be cached. On a PC the firmware has told the CPU so for the
 * addresses that it gave to devices (in the MTRRs), and that counts for a normal mapping
 * too. If you map the pages yourself, set the bits PCD and PWT. Other processors always
 * need a mapping for devices.
 * Default: the kit stops and says which device wanted what. */
void *host_map(uint64_t physical, size_t size);

/* Optional. PCI configuration space. `address' is bus << 8 | device << 3 | function,
 * `width' is 1, 2 or 4 bytes, and `offset' a multiple of it. A read returns all ones
 * if nothing is there. Default: the ports 0xCF8 and 0xCFC on x86, or the memory
 * that you name with kit_pci_ecam(). */
uint32_t host_pci_read(unsigned address, unsigned offset, unsigned width);
void host_pci_write(unsigned address, unsigned offset, unsigned width, uint32_t value);

/* Later, optional. Let interrupt `irq' through, now and each time that the drivers
 * have dealt with one. `level' is 1 for a PCI device, whose interrupt is level triggered,
 * and 0 for one of kit_add_device(), as those of a PC are edge triggered. On another
 * machine it is for you to know. `irq' is what irq[] says there, and for PCI what the
 * firmware has written into the device: on a PC the input of the two 8259. With an I/O
 * APIC, PCI devices can have another input, so translate the number here, and call
 * kit_irq() with the one that you got.
 * Return 1, or 0 if you do not deliver this one: then the kit polls the device. So you
 * can begin with one interrupt, and any number of them can be in use together.
 * Your handler must mask the interrupt, acknowledge it, and call kit_irq(). The order
 * does not matter as long as interrupts are off in the handler, but all three must be
 * done before they are on again.
 * Default: 0, so everything is polled. */
int host_irq_on(unsigned irq, int level);

/* Later, optional. No driver uses `irq' any more: mask it. */
void host_irq_off(unsigned irq);

/* ---- before kit_start() ----------------------------------------------------------- */

/* Stage 5. Memory that devices can reach by DMA: `size' bytes in one piece, aligned
 * to 4096. `bus' is the address that a device uses for it, on most machines the
 * physical address. If the machine does not keep caches and DMA coherent, map it
 * uncached. Below 4 GiB, some devices reach no further. May be called again for more.
 * Without it, the kit stops when a driver first asks for DMA. */
void kit_dma_memory(void *memory, uint64_t bus, size_t size);

/* A device that no bus reports, such as a PC's serial port. The driver's property file
 * says which numbers it wants: `build.py --about DRIVER' prints that. reg[] and irq[]
 * are numbered as the driver numbers its register sets and interrupts. The kit makes a
 * copy. */
struct kit_device {
	uint16_t vendor, device;
	struct {
		uint64_t base;		/* physical address, or I/O port */
		uint32_t size;		/* 0: there is no such register set */
		uint8_t ports;		/* 1: I/O ports (x86), 0: memory */
	} reg[6];
	uint8_t irq[4];			/* 0: none, or not known */
};
void kit_add_device(const struct kit_device *device);

/* PCI Express configuration space in memory, for bus 0 up to buses - 1. */
void kit_pci_ecam(uint64_t physical, unsigned buses);

/* ---- running ------------------------------------------------------------------------ */

/* Start UDI with this memory as its heap, find the devices, and bind the drivers to
 * them. The memory must be aligned to 16, and 1 MiB is a good size. Call this once.
 * It switches each PCI device off for a moment to see how many registers it has. If your
 * kernel has drivers of its own, start them later, and do not give the kit a driver for
 * the same device. Returns the number of devices that have a driver. */
unsigned kit_start(void *memory, size_t size);

/* For your idle loop: let the drivers work. If nothing has happened since the last call,
 * call host_idle() once, so that the CPU can rest. After it, look for frames, keys and so
 * on, and call it again. */
void kit_idle(void);

/* Let the drivers work, and never wait: due timers, polled devices, interrupts since the
 * last call. For a loop that has other work to do. Returns 0 if there was nothing to do. */
int kit_poll(void);

/* Let the drivers work for some time. While they have nothing to do, call host_idle(). */
void kit_run(unsigned milliseconds);

/* From your interrupt handler. It only takes a note, for the next kit_poll(). */
void kit_irq(unsigned irq);

/* The CPU's own counter as a clock, for host_time_us(). x86: the time stamp counter,
 * measured once against the 8254 timer's channel 2, without interrupts. AArch64 and
 * RISC-V: the timer register. On RISC-V, `hz' is the timebase-frequency of the device
 * tree. The others ignore it. */
uint64_t kit_cpu_clock_us(unsigned long hz);

/* For host_idle() on x86: halt the CPU until the next interrupt. `tick_us' is the time
 * between two of your timer interrupts in microseconds: 10000 for 100 Hz. It must already
 * come, as nothing else may end the halt. This returns at once if that would be too late
 * for `until', if kit_irq() has just taken a note, or if interrupts are off. So a tick of
 * 100 Hz allows a halt only if no device is polled, and the kit says so once.
 * On other processors it always returns at once, for now. */
void kit_cpu_halt(uint64_t until, unsigned tick_us);

/* Run the check of a stage and print a line with KIT, its number and PASS or FAIL.
 * Returns 0 if it passed. The stages are 1 to 6. No check writes to a disk. */
int kit_check(int stage);

/* ---- the devices ----------------------------------------------------------------------
 * Numbered from 0, in the order in which they were found. A negative result is one of
 * these. Calls that wait keep the other drivers working meanwhile. */
#define KIT_NONE	(-1)		/* no such device, or it has gone */
#define KIT_BAD		(-2)		/* arguments that cannot be right */
#define KIT_BUSY	(-3)		/* no room now: call kit_poll(), then try again */
#define KIT_FAILED	(-4)		/* the device reported an error */
#define KIT_READ_ONLY	(-5)

/* Serial ports. For now there can be one. */
int kit_serial_count(void);
/* 8 data bits, no parity, 1 stop bit. KIT_BAD: the port does not have this speed. */
int kit_serial_speed(int port, unsigned baud);
/* Waits until the driver has taken all of it. Returns `size', or an error. */
long kit_serial_write(int port, const void *data, size_t size);
/* Does not wait. Returns how many bytes it had, which can be 0. */
long kit_serial_read(int port, void *data, size_t size);

/* Disks. Reads and writes wait until they are done, and there is one at a time. The data
 * is copied, so your buffer can be anywhere and needs no alignment. */
struct kit_disk {
	uint64_t blocks;
	uint32_t block_size;		/* bytes */
	int writable;
	char name[32];			/* as the disk calls itself */
};
int kit_disk_count(void);
int kit_disk_info(int disk, struct kit_disk *info);
/* Any number of blocks. Returns 0, or an error. After KIT_FAILED some of the blocks may
 * have been read or written. A request that goes past the end is KIT_BAD and does nothing. */
int kit_disk_read(int disk, uint64_t block, size_t count, void *data);
int kit_disk_write(int disk, uint64_t block, size_t count, const void *data);
/* A disk can keep what you wrote in its own memory for a while. This makes it store all. */
int kit_disk_flush(int disk);
/* Every disk is read-only until you call this for it. A driver can still refuse: udi_ahci
 * and udi_nvme write only to QEMU's disks. */
int kit_disk_allow_writes(int disk);

/* Network cards. Whole Ethernet frames of 14 to 1514 bytes, without the checksum. Neither
 * call waits: frames go out and come in while the kit works, so call kit_idle() often. If
 * you do not, the card drops frames when its buffers are full. In the first milliseconds
 * after kit_start() a card can be KIT_BUSY, and its link can take longer.
 * Give kit_net_receive() a buffer of 1518 bytes or more, as a frame can have a VLAN tag.
 * Look at the first 6 bytes: some cards also give you what is for other addresses. */
int kit_net_count(void);
int kit_net_address(int card, uint8_t address[6]);
int kit_net_link(int card);				/* 1: there is a link */
int kit_net_send(int card, const void *frame, size_t size);	/* 0, or an error */
long kit_net_receive(int card, void *frame, size_t size);	/* its size, 0: none */

#ifdef __cplusplus
}
#endif
#endif
