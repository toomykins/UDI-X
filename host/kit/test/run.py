#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.

"""
Tests of host/kit in QEMU, for a 64-bit and a 32-bit PC.

    python3 -B host/kit/test/run.py 1 2 3 4 5 6     the example kernel, stage by stage
    python3 -B host/kit/test/run.py traffic         disks and network cards, at each level
    python3 -B host/kit/test/run.py mistakes        one kernel for each mistake
    python3 -B host/kit/test/run.py replaced        shortcuts that the kernel replaces
    python3 -B host/kit/test/run.py adapter         example/rtc, a client for another class
    python3 -B host/kit/test/run.py guide           the commands and the code of GUIDE.md
    python3 -B host/kit/test/run.py cost            how many instructions some calls take
    python3 -B host/kit/test/run.py template        host.c as it is, and filled in
    python3 -B host/kit/test/run.py build           other compilers and processors, build only
    python3 -B host/kit/test/run.py faults          break the kit: the tests must see it
    python3 -B host/kit/test/run.py mistakes clock_ms      only this case

--show prints what the kernels printed. Much is also looked at from outside: the images of
the disks and the frames on the network (outside.py), the bytes on the serial line, the wall
clock, and the devices that QEMU has.
"""
import argparse
import concurrent.futures
import datetime
import os
import re
import shlex
import shutil
import signal
import socket
import subprocess
import sys
import threading
import time
import zlib
from pathlib import Path

import guide
from outside import RETURNED, Disk, FarDisk, Flood, Network, UserNetwork, Wrong, number_of

TEST = Path(__file__).resolve().parent
KIT = TEST.parent
ROOT = KIT.parent.parent
LIMIT = 100				# seconds for one QEMU
GOOD, BAD = 1, 3			# what QEMU returns for end(0) and end(1)
NONE = -1				# KIT_NONE
TOP = "64 top"				# a 64-bit kernel at the top of the addresses, in place of a number of bits
CLANG = "64 clang"			# the same, with a udi.o made by clang
CFLAGS = {64: "-m64", 32: "-m32 -march=i686", TOP: "-m64 -mcmodel=kernel", CLANG: "-m64"}
COMPILER = {CLANG: "clang"}		# otherwise gcc
WITH_CLANG = ("no_clock_check", "no_clock", "heap_full", "no_map", "pci_half", "pci_own", "at_once_udi_rtl8139",
              "traffic_all", "traffic_all_replaced")
KERNEL = ("-O2 -ffreestanding -fno-pie -fno-stack-protector -mno-red-zone -mgeneral-regs-only"
          " -Wall -Wextra -Werror").split()
PORT = "udi_uart16550"
STUCK, REGISTERS = str(TEST / "stuck"), str(TEST / "registers")


class Case:
    """One kernel: what it is built with, and what it must print. `disks' and `cards' are made
    for each run, from the directory of the kernel: see outside.py."""

    def __init__(self, name, *texts, use=None, define=(), drivers=(), qemu=(), status=BAD, hangs=False,
                 never=(), look=None, bits=(64, 32), disks=(), cards=(), monitor=None, typed=(), source="cases.c",
                 held_up=False):
        self.name, self.texts = name, texts
        self.use = [name] if use is None else use
        self.define, self.drivers, self.qemu = list(define), tuple(drivers), list(qemu)
        self.status, self.hangs, self.never, self.look = status, hangs, never, look
        self.bits, self.disks, self.cards, self.monitor, self.source = bits, disks, cards, monitor, source
        self.typed = typed		# on QEMU's keyboard, after "test: type now"
        self.held_up = held_up		# stop QEMU for 12 ms again and again, as a busy machine does


def checked(stage):
    return [f"CHECK={stage}"]


def disk(device, number=0, written=False, block=512):
    return lambda where: Disk(number, device, where, written, block)


def talks(device, number=0):			# a card with QEMU's own network
    return lambda where: UserNetwork(number, device, where)


def plays(device, number=0):			# a card with ours
    return lambda where: Network(number, device)


def floods(device, number=0):			# the same, with too much at once
    return lambda where: Flood(number, device)


# ---- what a beginner gets wrong ----

MISTAKES = [
    # time
    Case("no_clock_check", "KIT 2 FAIL: host_time_us() is missing", define=checked(2)),
    Case("misspelt_clock", "defaults:", "KIT 2 FAIL: host_time_us() is missing", define=checked(2)),
    Case("no_clock_run", "STOP: host_time_us() is missing"),
    Case("no_clock", "STOP: host_time_us() is missing, and stuck needs the time",
         use=["no_clock", "stuck_timer"], drivers=[STUCK]),
    Case("clock_stands", "STOP: the clock stands still: host_time_us() has said 1234567",
         use=["clock_stands", "stuck_timer"], drivers=[STUCK]),
    Case("clock_stands_check", "STOP: the clock stands still: host_time_us() has said 1234567", define=checked(2)),
    Case("clock_stands_run", "STOP: the clock stands still"),
    Case("clock_stops_later", "STOP: the clock stands still: host_time_us() has said 300000"),
    Case("ticks_off", "STOP: the clock stands still", "Interrupts are off now", define=checked(2)),
    Case("ticks_no_handler", "STOP: the clock stands still", "do they arrive", define=checked(2)),
    Case("clock_ms", "KIT 2 FAIL: host_time_us() counted", "Its unit is wrong", define=checked(2)),
    Case("clock_ns", "KIT 2 FAIL: host_time_us() counted", "Its unit is wrong", define=checked(2)),
    Case("clock_32_bits", "STOP: host_time_us() went back from", "use uint64_t", define=checked(2)),
    Case("clock_goes_back", "host_time_us() went back a little", "KIT 2 PASS", define=checked(2), status=GOOD),
    Case("no_counter", "STOP: kit_cpu_clock_us() does not work here", use=[], define=checked(2),
         qemu=["-cpu", "qemu64,-tsc"], bits=(32,)),	# every x86-64 has one
    Case("no_timer", "STOP: kit_cpu_clock_us() does not work here", "could not be measured", use=[],
         define=checked(2), qemu=["-M", "pc,pit=off"]),
    # memory for the start
    Case("memory_null", "STOP: kit_start() got no memory (NULL)"),
    Case("memory_small", "STOP: kit_start() got only 4096 bytes"),
    Case("memory_unaligned", "STOP: the caller of kit_start() gave memory at", "not aligned to 16 bytes"),
    Case("memory_stack", "STOP: the caller of kit_start() gave", "the stack that your kernel is running on"),
    Case("memory_kernel", "STOP: the caller of kit_start() gave", "a part of your kernel itself"),
    Case("memory_no_ram", "STOP: the caller of kit_start() gave", "Is there RAM"),
    # memory later
    Case("heap_full", "STOP: the heap is full", "or write host_more_memory()", define=checked(1)),
    Case("more_null", "STOP: the heap is full", "host_more_memory() returned NULL", define=checked(1)),
    Case("more_ends", "a driver waits for", "still waiting for a disk after 10 seconds",
         "STOP: the heap is full", "host_more_memory() returned NULL", use=["more_ends", "dma"],
         drivers=["udi_vioblk"], disks=[disk("virtio-blk-pci,drive=DISK,addr=5")]),
    Case("more_unaligned", "STOP: host_more_memory() gave memory at", "not aligned to 16 bytes", define=checked(1)),
    Case("more_too_little", "STOP: host_more_memory(", "but set got to", define=checked(1)),
    Case("more_no_size", "STOP: host_more_memory(", "but set got to 0", define=checked(1)),
    Case("more_twice", "STOP: host_more_memory() gave", "is in there", define=["CHECK=1", "WITH_PORT"],
         drivers=[PORT]),
    Case("heap_damaged", "STOP: the heap is damaged at", define=checked(1)),
    # the kernel's own start
    Case("bss", "STOP: the kit's variables are not 0", ".bss"),
    Case("data", "STOP: the kit's variables do not have their values", ".data"),
    # calls at the wrong time
    Case("before_start", "STOP: kit_poll() was called before kit_start()"),
    Case("start_twice", "STOP: kit_start() was called twice"),
    Case("call_from_host", "STOP: kit_poll() was called while kit_start() was still running"),
    Case("device_late", "STOP: kit_add_device() must be called before kit_start()"),
    # stopping
    Case("no_stop", "STOP: kit_start() got no memory", use=["no_stop", "memory_null"], hangs=True),
    Case("stop_returns", "STOP: kit_start() got no memory", "test: host_stop returns",
         use=["stop_returns", "memory_null"], hangs=True),
    # an added device
    Case("no_driver", "KIT 3 FAIL: udi.o has no driver for a serial port. Add udi_uart16550", use=[],
         define=checked(3)),
    Case("no_device", "udi_uart: no device for it was found",
         "KIT 3 FAIL: no driver found a serial port. Your kernel did not name one", use=[], define=checked(3),
         drivers=[PORT]),
    Case("device_unknown", "KIT 3 FAIL: no driver found a serial port. Your kernel named the added device 5043:0502",
         "no driver in udi.o knows this vendor and device", define=checked(3), drivers=[PORT]),
    Case("device_empty", "STOP: kit_add_device(), device 5043:501: it has no registers", drivers=[PORT]),
    Case("device_short", "STOP: the driver of the added device 5043:0501", "which has only 4", "kit_add_device()",
         drivers=[PORT]),
    Case("device_twice", "STOP: kit_add_device(), device 5043:501: another device has the same", drivers=[PORT]),
    Case("device_wrong", "KIT 3 FAIL: no driver found a serial port. Your kernel named the added device 5043:0501 "
         "at port 0x2e8", "no serial port answers there", define=checked(3), drivers=[PORT]),
    Case("device_high", "STOP: kit_add_device(), device 5043:501: I/O ports go up to 0xffff", drivers=[PORT]),
    # PCI and registers
    Case("no_map", "STOP: host_map() is missing. PCI 00:05.0 (8086:100e) has 131072 bytes of registers at",
         drivers=["udi_em"], qemu=["-device", "e1000,addr=5"]),
    Case("map_null", "STOP: host_map(", "returned NULL. PCI 00:05.0 (8086:100e) has its registers there",
         drivers=["udi_em"], qemu=["-device", "e1000,addr=5"]),
    Case("map_page", "STOP: host_map(", "The last three digits must be the same", drivers=["udi_em"],
         qemu=["-device", "e1000,addr=5"]),
    Case("map_far", "STOP: host_map(0x800000000, 16384) returned NULL. PCI 00:08.0", use=["map_far", "dma"],
         drivers=["udi_nvme"], disks=[disk("nvme,drive=DISK,serial=1,addr=8")]),
    Case("map_check", "KIT 4: host_map() for PCI 00:02.0", "STOP: host_map(", "returned NULL", use=["map_null"],
         define=checked(4)),
    Case("pci_zero", "STOP: host_pci_read(", "If no device is there, it must return"),
    Case("pci_width", "STOP: host_pci_read() does not fit together", "must return only those"),
    Case("pci_address", "STOP: host_pci_read() returns the same device, 0x12378086"),
    Case("pci_half", "STOP: host_pci_read() and host_pci_write() belong together"),
    Case("ecam_unaligned", "STOP: kit_pci_ecam(0xb0001000, 256): the address must be"),
    Case("ecam_empty", "STOP: PCI configuration space is not at 0xc0000000, the address that kit_pci_ecam() got"),
    # DMA
    Case("no_dma", "STOP: udi_em needs memory for DMA, and the kit has none", "kit_dma_memory()", use=[],
         drivers=["udi_em"], qemu=["-device", "e1000,addr=5"]),
    Case("dma_null", "STOP: kit_dma_memory() got no memory (NULL)"),
    Case("dma_unaligned", "STOP: the caller of kit_dma_memory() gave memory at", "not aligned to 4096 bytes"),
    Case("dma_small", "STOP: udi_em needs more memory for DMA than is left", drivers=["udi_em"],
         qemu=["-device", "e1000,addr=5"]),
    Case("dma_in_heap", "STOP: the caller of kit_start() gave", "memory that the kit has for DMA is in there"),
    # a driver that never finishes
    Case("stuck", "STOP: the kit waits for stuck, which is starting, but nothing can end that", drivers=[STUCK]),
    Case("stuck_timer", "still waiting for stuck, which is starting, after 10 seconds", drivers=[STUCK], hangs=True),
    Case("stuck_no_clock", "STOP: stuck waits for its device, and nothing happens",
         use=["stuck_interrupt", "no_clock"], drivers=[STUCK]),
    Case("stuck_interrupt", "still waiting for stuck, which is starting, after 10 seconds", drivers=[STUCK],
         hangs=True),
    # stages 5 and 6
    Case("no_disk_driver", "KIT 5 FAIL: udi.o has no driver for a disk", use=[], define=checked(5)),
    Case("no_disk", "vioblk: no device for it was found", "KIT 5 FAIL: no driver found a disk", use=[],
         define=checked(5), drivers=["udi_vioblk"]),
    Case("no_card_driver", "KIT 6 FAIL: udi.o has no driver for a network card", use=[], define=checked(6)),
    Case("no_card", "udi_em: no device for it was found", "KIT 6 FAIL: no driver found a network card", use=[],
         define=checked(6), drivers=["udi_em"]),
    Case("no_link", "KIT 6 FAIL: card 0 has no link after 5 seconds", use=["dma"], define=checked(6),
         drivers=["udi_em"], cards=[talks("e1000,addr=5")], monitor="set_link net0 off"),
    Case("nobody", "KIT 6 FAIL: nobody answered for 10.0.2.2", use=["dma"], define=checked(6), drivers=["udi_em"],
         cards=[lambda where: Network(0, "e1000,addr=5", answers=False)]),
    Case("dma_wrong_disk", "still waiting for vioblk, which is starting, after 10 seconds",
         "Is the bus address right that kit_dma_memory() got?", use=["dma_wrong"], define=checked(5),
         drivers=["udi_vioblk"], disks=[disk("virtio-blk-pci,drive=DISK,addr=5")], hangs=True),
    Case("dma_wrong_ahci", "KIT 5 FAIL: no driver found a disk", "is the bus address right", use=["dma_wrong"],
         define=checked(5), drivers=["udi_ahci"], disks=[disk("ide-hd,drive=DISK,bus=ahci.0")],
         qemu=["-device", "ahci,id=ahci,addr=7"]),
    Case("dma_high", "udi_nvme did not accept its device", "KIT 5 FAIL: no driver found a disk", define=checked(5),
         drivers=["udi_nvme"], disks=[disk("nvme,drive=DISK,serial=1,addr=8")]),
    Case("dma_wrong_card", "KIT 6 FAIL: nobody answered for 10.0.2.2", "is the bus address right", use=["dma_wrong"],
         define=checked(6), drivers=["udi_em"], cards=[talks("e1000,addr=6")]),
    # interrupts that do not reach the kit: the devices must work all the same
    *(Case(f"{why}_disk", "has interrupted, but kit_irq(10) was not called", "The kit now polls the device",
           "KIT 5 PASS", use=[why, "dma"], define=checked(5), drivers=["udi_vioblk"], status=GOOD,
           disks=[disk("virtio-blk-pci,drive=DISK,addr=5")]) for why in ("irq_silent", "irq_cli", "irq_masked")),
    *(Case(f"{why}_card", "KIT 6 PASS", "kit_irq(10) was not called so far, but PCI 00:06.0", use=[why, "dma"],
           define=checked(6), drivers=["udi_em"], status=GOOD, cards=[talks("e1000,addr=6")])
      for why in ("irq_silent", "irq_cli", "irq_masked")),
    # a handler that does not mask, and a halt with a wrong tick
    Case("irq_unmasked", "STOP: kit_irq(10) was called 20000 times", "must mask the interrupt", use=["irq_unmasked", "dma"],
         drivers=["udi_vioblk"], define=checked(5), disks=[disk("virtio-blk-pci,drive=DISK,addr=5")]),
    Case("halt_zero", "STOP: kit_cpu_halt(until, 0)"),
    Case("halt_unit", "the CPU halted for", "was told that a timer", "every 10 us", "test: end", status=GOOD),
    Case("halt_polled", "kit_cpu_halt() does not halt while a device is polled", "test: end", define=["WITH_PORT"],
         drivers=[PORT], status=GOOD),
    # the check of a stage that is not there
    Case("no_stage", "KIT 7 FAIL: the stages are 1 to 6", use=[], define=checked(7)),
]


# ---- from outside ----

def look_at_seconds(run):
    took = run.when("two seconds end") - run.when("two seconds begin")
    if not 1.9 < took < 4:			# a busy machine may add to it, but nothing takes away
        raise Wrong(f"kit_run(2000) took {took:.2f} seconds of the wall clock")
    run.note = f"{took:.2f} s of the wall clock"


SENT = bytes(range(1, 256)) + b"The quick brown fox\r\n" * 20


def look_at_serial(run):
    greeting = b"UDI-X: type something...\r\n"
    if run.line != greeting + SENT:
        raise Wrong(f"the {len(run.line)} bytes on the serial line are not the greeting and the {len(SENT)} that "
                    f"were sent: {bytes(run.line[:60])!r}")
    if f"sent {len(greeting)} bytes, returned {len(SENT)}" not in run.text:
        raise Wrong("the kit counted other bytes than those on the line")
    run.note = f"{len(run.line)} bytes compared on the line"


def look_at_more(run):
    if number_of(run.text, "host_more_memory calls") < 1:
        raise Wrong("host_more_memory() was not called")


def look_at_idle(run):
    if number_of(run.text, "host_idle calls") < 1 or number_of(run.text, "wrong times"):
        raise Wrong("host_idle() was not called, or with a wrong time")


def look_at_timers(run):
    """The least of five: a busy machine makes them longer, and nothing makes them shorter."""
    look_at_idle(run)
    took = [int(ms) for ms in re.findall(r"^KIT 2 PASS: .* 50 ms took (\d+) ms", run.text, re.M)]
    if len(took) != 5 or not 50 <= min(took) < 70:
        raise Wrong(f"timers of 50 ms took {took} ms")
    run.note = f"50 ms took {min(took)} ms"


def look_at_halts(run):
    halts, each = number_of(run.text, "test: halts"), number_of(run.text, "test: us in each")
    if halts < 20 or each > 1000:		# with a halt it would be half a tick, 5000
        raise Wrong(f"{halts} calls of kit_cpu_halt() with an interrupt waiting took {each} us each")
    run.note = f"{halts} calls"


def look_at_pauses(run):
    if number_of(run.text, "test: us") < 200000:
        raise Wrong("the pauses before and between the accesses were too short")


def look_at_speeds(run):
    divisors = re.findall(r"^test: divisor (\d+)$", run.text, re.M)
    if divisors != ["12", "1", "3"]:		# 115200 / speed
        raise Wrong(f"the port has the divisors {divisors}")
    if not run.line.startswith(b"What the kernel") or not run.line.endswith(b"may be missing."):
        raise Wrong(f"the last bytes before the end did not arrive: {bytes(run.line)!r}")


def look_at_idle_loop(run):
    look_at_idle(run)
    if number_of(run.text, "host_idle calls of kit_poll") or number_of(run.text, "host_idle calls after a write"):
        raise Wrong("host_idle() was called when it must not be")
    calls, loops = number_of(run.text, "host_idle calls of kit_idle"), number_of(run.text, "test: loops")
    # The port is polled, so each rest is a millisecond. All but a few loops must have one.
    if not 20 < calls <= loops <= 1.5 * calls + 20:
        raise Wrong(f"{loops} loops with kit_idle() called host_idle() {calls} times")
    run.note = f"{calls} rests in {loops} loops"


def look_at_interrupts(run):
    look_at_serial(run)
    if number_of(run.text, "serial interrupts") < 2:
        raise Wrong("there were no interrupts")
    run.note += f", {number_of(run.text, 'serial interrupts')} interrupts"


def look_at_calls(run):
    if number_of(run.text, "host_pci_read calls") < 100:
        raise Wrong("host_pci_read() was not used")


def look_at_stack(run):
    used = number_of(run.text, "bytes of stack used")
    if used > 12288:			# udikit.h asks for 16 KiB
        raise Wrong(f"{used} bytes of stack were used")
    run.note = f"{used} bytes"


def look_at_poll(run):
    if number_of(run.text, "test: rounds") < 10:
        raise Wrong("kit_poll() waits")


TWO = {"define": checked(5), "drivers": ["udi_vioblk", "udi_rtl8139"], "status": GOOD,
       "disks": [disk("virtio-blk-pci,drive=DISK,addr=5")], "cards": [talks("rtl8139,addr=7")]}

REPLACED = [
    # no mistake at all: nothing of the above may be seen
    Case("nothing_wrong", "KIT 1 PASS", use=[], define=["CHECK=1"], status=GOOD, never=("STOP", "FAIL", "went back")),
    Case("two_seconds", "test: end", status=GOOD, look=look_at_seconds),
    # kit_cpu_clock_us() measures the CPU's counter at the start. Being held up must not disturb it.
    *(Case(f"held_up_{i}", "test: end", use=["two_seconds"], status=GOOD, look=look_at_seconds, held_up=True)
      for i in range(1, 5)),
    Case("poll", "test: end", status=GOOD, look=look_at_poll),
    Case("more", "KIT 1 PASS", define=checked(1), status=GOOD, look=look_at_more),
    Case("ticks", "KIT 2 PASS: the clock moves in steps of 10000 us", define=checked(2), status=GOOD),
    Case("idle", "KIT 2 PASS", define=checked(2), status=GOOD, look=look_at_timers),
    Case("halt_waits", "test: end", define=["WITH_PORT"], drivers=[PORT], status=GOOD, look=look_at_halts),
    Case("serial", "test: end", define=["WITH_PORT"], drivers=[PORT], status=GOOD, never=("FAIL",),
         look=look_at_speeds),
    # every size of register, in both byte orders, and with a pause before each
    Case("registers", "registers drives the added device 5043:0996", "test: end", drivers=[REGISTERS], status=GOOD,
         never=("FAIL",), look=look_at_pauses),
    Case("pci_left", "udi_em drives PCI 00:06.0", "KIT 4 PASS: 6 PCI devices", "test: end",
         use=["pci_left", "dma"], never=("FAIL",), define=checked(4), drivers=["udi_em"], status=GOOD, qemu=["-device", "e1000,addr=6"]),
    # a device behind a bridge, on bus 1
    Case("pci_bridge", "PCI 01:03.0 (1af4:1005)", "KIT 4 PASS: 7 PCI devices", use=[], define=checked(4), status=GOOD,
         qemu=["-device", "pci-bridge,id=bridge,chassis_nr=1,addr=4", "-device",
               "virtio-rng-pci,bus=bridge,addr=3,disable-modern=on"]),
    Case("dma_choice", "KIT 6 PASS: card 0", use=["dma_choice"], define=checked(6), drivers=["udi_rtl8139"],
         status=GOOD, bits=(64,), cards=[talks("rtl8139,addr=7")]),
    Case("idle_loop", "test: end", define=["WITH_PORT"], drivers=[PORT], status=GOOD, look=look_at_idle_loop),
    # one interrupt for the disk, and the card is polled
    Case("irq_some", "PCI 00:07.0 (10ec:8139) is polled: host_irq_on() returned 0", "KIT 5 PASS", use=["irq_some", "dma"],
         never=("(1af4:1001) is polled", "kit_irq(", "test: FAIL"), **TWO),
    # Nobody has used the card yet, so there is nothing to say about its interrupt.
    Case("irq_good", "KIT 5 PASS", use=["irq_good", "dma"], never=("is polled", "kit_irq(", "test: FAIL"),
         **TWO),
    Case("pci_own", "KIT 4 PASS", define=checked(4), status=GOOD, look=look_at_calls, never=("FAIL",)),
    Case("ecam", "PCI 00:00.0 (8086:29c0)", "PCI 00:1f.2 (8086:2922)", "KIT 4 PASS", define=checked(4), status=GOOD,
         qemu=["-M", "q35"]),
    # A device whose memory is above 4 GiB comes first, and a kernel need not map that.
    Case("map_high", "PCI 00:01.0 (1af4:1110)", "KIT 4: host_map() for PCI 00:02.0", "KIT 4 PASS", use=[],
         define=checked(4), status=GOOD, qemu=["-M", "q35", "-object", "memory-backend-ram,id=big,size=4G",
                                               "-device", "ivshmem-plain,memdev=big,addr=1"]),
    Case("interrupts", "KIT 3 PASS", define=["CHECK=3", "WITH_PORT"], drivers=[PORT], status=GOOD,
         look=look_at_interrupts),
    Case("stack", "KIT 4 PASS", define=["CHECK=4", "WITH_PORT"], drivers=[PORT, "udi_em"], use=["stack", "dma"],
         status=GOOD, look=look_at_stack, qemu=["-device", "e1000,addr=5"]),
    Case("stack_disk", "KIT 5 PASS", define=checked(5), drivers=["udi_nvme"], use=["stack", "dma"], status=GOOD,
         look=look_at_stack, disks=[disk("nvme,drive=DISK,serial=1,addr=8")]),
    Case("stack_card", "KIT 6 PASS", define=checked(6), drivers=["udi_em"], use=["stack", "dma"], status=GOOD,
         look=look_at_stack, cards=[talks("e1000,addr=6")]),
    Case("dma", "udi_em drives PCI 00:05.0 (8086:100e)", "started, 1 devices", drivers=["udi_em"], status=GOOD,
         qemu=["-device", "e1000,addr=5"]),
    # Here a physical address is never one of the CPU, and -mcmodel=kernel must do.
    Case("at_the_top", "KIT 5 PASS: disk 2", "KIT 6 PASS: card 0 (udi_em)", "test: end", use=[], bits=(TOP,),
         drivers=["udi_vioblk", "udi_ahci", "udi_nvme", "udi_em"], status=GOOD, never=("FAIL", "STOP"), source="top.c",
         disks=[disk("virtio-blk-pci,drive=DISK,addr=5"), disk("ide-hd,drive=DISK,bus=ahci.0", 1),
                disk("nvme,drive=DISK,serial=1,addr=8", 2, block=4096)], cards=[talks("e1000,addr=6")],
         qemu=["-device", "ahci,id=ahci,addr=7"], look=lambda run: look_at_network(run)),
    # Right after the start these two have a link, and no buffers for 10 ms.
    *(Case(f"at_once_{driver}", "KIT 6 PASS: card 0", use=["dma"], define=checked(6), drivers=[driver], status=GOOD,
           never=("FAIL",), cards=[talks(device)])
      for driver, device in (("udi_rtl8139", "rtl8139,addr=7"), ("udi_vionet", "virtio-net-pci,addr=7"))),
]


# ---- data on disks and network cards, at each level ----

VIRTIO, AHCI, NVME = "virtio-blk-pci,drive=DISK,addr=5", "ahci,id=ahci,addr=7", "nvme,drive=DISK,serial=1,addr=8"
SATA = "ide-hd,drive=DISK,bus=ahci.0"
BAD_BLOCK = 300
E1000, REALTEK, VIRTIO_NET = "e1000,addr=6", "rtl8139,addr=9", "virtio-net-pci,addr=10"


def look_at_traffic(run):
    for d in run.disks:
        d.check(run.text)
    for c in run.cards:
        c.check(run.text)
    # test_card() writes a mark for every eighth frame, and begins again with each card.
    marks = b"".join(b"0123456789abcdef"[n % 16:n % 16 + 1] for n in range((RETURNED + 3) // 8)) * len(run.cards)
    if run.line != marks:
        raise Wrong(f"the serial line has {bytes(run.line)!r}, not {marks!r}")
    run.note = f"{len(run.disks)} images, {sum(len(c.got) for c in run.cards)} frames compared"


def look_at_flood(run):
    run.note = run.cards[0].check(run.text)


def look_at_error(run):
    before = run.disks[0].before
    wanted = zlib.crc32(before[:BAD_BLOCK * 512] + before[(BAD_BLOCK + 1) * 512:(BAD_BLOCK + 2) * 512])
    if number_of(run.text, "checksum around the bad block") != wanted:
        raise Wrong("the blocks around the bad one have other data")
    run.disks[0].check_image()
    run.note = "the blocks around the bad one compared"


def look_at_level(run):
    look_at_traffic(run)
    text = run.text
    if "test: interrupts in use" in text:
        # Every device that has a driver must have come through its interrupt.
        used = {n for n in range(16) if number_of(text, "test: interrupts in use") >> n & 1}
        times = {int(n): int(c) for n, c in re.findall(r"^test: interrupt (\d+) came (\d+)", text, re.M)}
        came = set(times)
        if 3 not in used or not used - {3} or used != came:
            raise Wrong(f"interrupts {sorted(used)} are in use, and {sorted(came)} came")
        # If the kit let them come only once, timers in the drivers would hide it.
        if min(times.values()) < 20:
            raise Wrong(f"too few interrupts: {times}")
        run.note += f", interrupts {times}"
    if "of 1000 us halted" in text:
        if number_of(text, "of 1000 us halted") < 500:
            raise Wrong("the CPU was not halted while there was nothing to do")
        run.note += f", {number_of(text, 'of 1000 us halted') / 10:.0f}% of an idle second halted"
    for name in "host_more_memory", "host_pci_read":
        if f"test: {name} calls" in text and number_of(text, f"test: {name} calls") < 1:
            raise Wrong(f"{name}() was not called")


def moves(name, drivers, disks, cards, *levels, qemu=()):
    return Case(f"traffic_{name}", "test: begin", "test: end", use=[], define=levels, drivers=[PORT, *drivers],
                disks=[disk(d, i, True, *more) for i, (d, *more) in enumerate(disks)],
                cards=[plays(c, i) for i, c in enumerate(cards)], qemu=qemu, status=GOOD, look=look_at_level,
                source="traffic.c", never=("FAIL", "STOP", "polls the device"))


ON_AHCI = ["-device", AHCI]
ALL = (["udi_vioblk", "udi_ahci", "udi_nvme", "udi_em", "udi_rtl8139", "udi_vionet"],
       [(VIRTIO,), (SATA,), (NVME, 4096)], [E1000, REALTEK, VIRTIO_NET])
FIRST = (["udi_vioblk", "udi_em"], [(VIRTIO,)], [E1000])
SECOND = (["udi_ahci", "udi_rtl8139"], [(SATA,)], [REALTEK])
THIRD = (["udi_nvme", "udi_vionet"], [(NVME, 4096)], [VIRTIO_NET])

TRAFFIC = [
    # the simple functions only: polled and copied
    moves("virtio_e1000", *FIRST),
    moves("ahci_rtl8139", *SECOND, qemu=ON_AHCI),
    moves("nvme_virtio", *THIRD),
    # one shortcut replaced at a time, and the same test again
    moves("virtio_e1000_irq", *FIRST, "WITH_IRQ"),
    moves("ahci_rtl8139_irq", *SECOND, "WITH_IRQ", qemu=ON_AHCI),
    moves("nvme_virtio_irq", *THIRD, "WITH_IRQ"),
    moves("virtio_e1000_order", *FIRST, "WITH_IRQ", "ACKNOWLEDGE_LAST"),
    moves("virtio_e1000_halt", *FIRST, "WITH_IRQ", "WITH_HALT"),
    moves("virtio_e1000_more", *FIRST, "WITH_MORE"),
    moves("virtio_e1000_pci", *FIRST, "WITH_OWN_PCI"),
    # a disk that is write-protected, and one with a bad block
    Case("traffic_protected", "test: end", use=[], define=["DISK_REFUSES"], drivers=[PORT, "udi_vioblk"],
         disks=[disk("readonly " + VIRTIO)], status=GOOD, look=look_at_traffic, source="traffic.c"),
    Case("traffic_bad_block", "test: end", use=[], define=[f"DISK_ERROR={BAD_BLOCK}"], drivers=[PORT, "udi_vioblk"],
         disks=[disk(f"bad={BAD_BLOCK} " + VIRTIO)], status=GOOD, look=look_at_error, source="traffic.c"),
    # a disk that cannot flush, and one whose blocks need numbers of more than 32 bits
    Case("traffic_no_flush", "test: end", use=[], define=["DISK_NO_FLUSH"], drivers=[PORT, "udi_vioblk"],
         disks=[disk("noflush " + VIRTIO)], status=GOOD, source="traffic.c"),
    *(Case(f"traffic_far_{name}", "test: end", use=[], define=[f"DISK_FAR={FarDisk.GIB}"], drivers=[PORT, driver],
           disks=[lambda where, device=device: FarDisk(0, device, where)], status=GOOD, source="traffic.c",
           look=lambda run: run.disks[0].check_image(), qemu=more)
      for name, driver, device, more in (("virtio", "udi_vioblk", VIRTIO, []), ("ahci", "udi_ahci", SATA, ON_AHCI),
                                         ("nvme", "udi_nvme", NVME, []))),
    # more frames at once than a card has buffers for: it must go on afterwards
    *(Case(f"traffic_flood_{name}{'_irq' * len(levels)}", "test: begin", "test: end", use=[], define=levels,
           drivers=[driver], cards=[floods(device)], status=GOOD, look=look_at_flood, source="flood.c",
           never=("FAIL", "STOP", "polls the device"))
      for name, driver, device in (("e1000", "udi_em", E1000), ("rtl8139", "udi_rtl8139", REALTEK),
                                   ("virtio", "udi_vionet", VIRTIO_NET)) for levels in ([], ["WITH_IRQ"])),
    # all devices together, with none and with all of them replaced
    moves("all", *ALL, qemu=ON_AHCI),
    moves("all_replaced", *ALL, "WITH_IRQ", "WITH_HALT", "WITH_MORE", "WITH_OWN_PCI", qemu=ON_AHCI),
]


# ---- what a call costs ----

def look_at_cost(run):
    costs = re.findall(r"^cost: (.*) least (\d+) mean (\d+)$", run.text, re.M)
    if len(costs) != 6:
        raise Wrong("a call failed, or was not measured")
    run.note = "instructions: " + ", ".join(f"{what} {least}" for what, least, _ in costs)


COST = [Case(f"cost{name}", "test: end", use=[], define=define, drivers=["udi_vioblk", "udi_em"], source="cost.c",
             disks=[disk(VIRTIO)], cards=[talks(E1000)], qemu=["-icount", "shift=0"], status=GOOD, look=look_at_cost)
        for name, define in (("_polled", []), ("_irq", ["WITH_IRQ"]))]


# ---- an adapter for another class ----

START = datetime.datetime(2028, 2, 28, 23, 59, 58)	# a leap day follows


def look_at_clock(run):
    times = [[int(n) for n in found] for found in re.findall(r"^test: clock 0" + r" (\d+)" * 6, run.text, re.M)]
    if len(times) != 2:
        raise Wrong("kit_rtc_read() did not work twice")
    try:
        first, second = (datetime.datetime(*t) for t in times)
    except ValueError as error:
        raise Wrong(f"there is no such time: {times}: {error}") from None
    took = run.when("test: end") - run.times[0][0]
    if not START <= first <= START + datetime.timedelta(seconds=took + 5):
        raise Wrong(f"the clock said {first}, and QEMU began with {START}")
    if not 2 <= (second - first).total_seconds() <= took + 1:
        raise Wrong(f"the clock went from {first} to {second} in {took:.1f} seconds")
    run.note = f"{first}, then {second}"


# What is typed: QEMU's name, the key's number in the HID usage tables, and its character
TYPED = [("h", 11, "h"), ("shift-e", 8, "E"), ("1", 30, "1"), ("shift-1", 30, "!"), ("spc", 44, " "), ("slash", 56, "/"),
         ("f1", 58, "\0"), ("backslash", 49, "\\"), ("0", 39, "0"), ("shift-2", 31, "@"), ("ret", 40, "\n")]
LEFT_SHIFT = 0xE1


def look_at_keys(run):
    """Each key goes down once and up once, in the order in which it was typed."""
    got = [tuple(map(int, k)) for k in re.findall(r"^test: key (\d+) (\d) (\d+)$", run.text, re.M)]
    down = [(usage, chr(text)) for usage, pressed, text in got if pressed]
    wanted = []
    for name, usage, text in TYPED:
        wanted += [(LEFT_SHIFT, "\0")] * name.startswith("shift-") + [(usage, text)]
    if down != wanted:
        raise Wrong(f"these keys came: {down}\nand not {wanted}")
    if sorted(u for u, pressed, _ in got if not pressed) != sorted(u for u, _ in wanted):
        raise Wrong("not every key that was pressed was released")
    run.note = f"{len(down)} keys compared"
    if "test: interrupts" in run.text:
        came, halted = number_of(run.text, "test: interrupts"), number_of(run.text, "of 100 us halted")
        if came < 2 * len(wanted) or halted < 50:
            raise Wrong(f"{came} interrupts, and the CPU was halted for only {halted}% of the time")
        run.note += f", {came} interrupts, {halted}% of the time halted"


KEYS = {"drivers": ["udi_i8042", "--adapter=KIT/example/keys"], "source": "keys.c", "status": GOOD}
RTC = ["udi_rtc", "--adapter=KIT/example/rtc"]
ADAPTER = [
    Case("adapter_keys", "test: at the start 0", "test: end", use=[], typed=[t[0] for t in TYPED], look=look_at_keys,
         **KEYS),
    Case("adapter_keys_irq", "test: at the start 0", "test: end", use=[], define=["WITH_IRQ"],
         typed=[t[0] for t in TYPED], look=look_at_keys, never=("is polled", "does not halt"), **KEYS),
    # an I/O APIC forgets an edge that comes while it is masked
    Case("adapter_keys_apic", "test: at the start 0", "test: end", use=[], define=["WITH_IRQ", "IOAPIC"],
         typed=[t[0] for t in TYPED], look=look_at_keys, never=("is polled", "does not halt"), **KEYS),
    Case("adapter_keys_one_irq", "has a use for 2 interrupts, and irq[1] is 0", "test: at the start 0", "test: end",
         use=["one_irq"], typed=[t[0] for t in TYPED], look=look_at_keys, **KEYS),
    Case("adapter_no_keys", f"test: at the start {-NONE}", "test: end", use=["no_keyboard"], **KEYS),
    Case("adapter_rtc", "udi_rtc drives the added device 434d:4f44 at port 0x70", "test: end", use=[], drivers=RTC,
         source="clock.c", status=GOOD, look=look_at_clock, qemu=["-rtc", f"base={START.isoformat()}"]),
    Case("adapter_nothing", f"test: clock {-NONE} 0 0 0 0 0 0", "test: end", use=["no_clock_device"], drivers=RTC,
         source="clock.c", status=GOOD),
]


# ---- the example, stage by stage ----

def look_at_pci(run):
    """The devices that QEMU was given, and nothing else."""
    found = set(re.findall(r"^PCI 00:(\w\w\.\d) \((\w{4}:\w{4})\)", run.text, re.M))
    here = {("00.0", "8086:1237"), ("01.0", "8086:7000"), ("01.1", "8086:7010"), ("01.3", "8086:7113"),
            ("02.0", "1234:1111"), ("05.0", "1b36:0003"), ("06.0", "8086:100e"), ("06.3", "1af4:1005")}
    if found != here:
        raise Wrong(f"wrong devices: {sorted(found ^ here)}")
    run.note = f"{len(found)} devices compared with QEMU's"


def look_at_disks(run):
    for d in run.disks:
        d.check_stage(run.text)
    run.note = f"{len(run.disks)} images compared"


def look_at_network(run):
    look_at_disks(run)
    run.cards[0].check(run.text)
    run.note += ", question and answer compared"


STAGES = {
    1: Case("stage 1", "KIT 1 PASS: a UDI driver wrote and read back 65536 bytes", status=GOOD, never=("FAIL", "STOP")),
    2: Case("stage 2", "KIT 1 PASS", "KIT 2 PASS: the clock moves in steps of", status=GOOD, never=("FAIL", "STOP")),
    3: Case("stage 3", "KIT 2 PASS", "KIT 3 PASS: port 0 (udi_uart) sent 26 bytes", drivers=[PORT], status=GOOD,
            never=("FAIL", "STOP"), look=look_at_serial),
    4: Case("stage 4", "KIT 3 PASS", "PCI 00:05.0 (1b36:0003) class 070002 irq", "KIT 4: it is at",
            "KIT 4 PASS: 8 PCI devices, 1 with a driver", drivers=[PORT, PORT + ":pci-multi.txt"], status=GOOD,
            never=("FAIL", "STOP"), look=look_at_pci,
            qemu=["-device", "pci-serial-2x,addr=5", "-device", "e1000,addr=6,multifunction=on",
                  "-device", "virtio-rng-pci,addr=6.3,disable-modern=on"]),
    5: Case("stage 5", "KIT 4 PASS", "KIT 5 PASS: disk 0 (VIRTIO VIRTIO BLOCK 0001), 4096 blocks",
            "KIT 5 PASS: disk 1 (ATA QEMU HARDDISK", "KIT 5 PASS: disk 2 (NVMe QEMU NVMe Ctrl", "all is well",
            drivers=[PORT, "udi_vioblk", "udi_ahci", "udi_nvme"], status=GOOD, never=("FAIL", "STOP"),
            look=look_at_disks, qemu=ON_AHCI,
            disks=[disk("readonly " + VIRTIO), disk(SATA, 1), disk(NVME, 2, block=4096)]),
    6: Case("stage 6", "KIT 5 PASS", "KIT 6 PASS: card 0 (udi_em)", "all is well",
            drivers=[PORT, "udi_vioblk", "udi_em"], status=GOOD, never=("FAIL", "STOP"), look=look_at_network,
            disks=[disk("readonly " + VIRTIO)], cards=[talks(E1000)]),
}


# ---- building ----

def command(words, where=None):
    done = subprocess.run([str(w) for w in words], stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
                          cwd=where)
    return done.returncode, done.stdout


def must(words):
    status, text = command(words)
    if status:
        raise Wrong(f"{shlex.join(str(w) for w in words)}\n{text}")
    return text


class Builder:
    def __init__(self, kit, output, jobs):
        self.kit, self.output, self.jobs = kit, output, jobs
        self.lock, self.made = threading.Lock(), {}

    def udi(self, bits, drivers):
        """One udi.o for all kernels with the same drivers"""
        key = (bits, tuple(drivers))
        with self.lock:
            if key not in self.made:
                name = "-".join([str(bits).replace(" ", ""), *(Path(d).name.replace(":", "-") for d in drivers)])
                target = self.output / f"udi-{name}.o"
                must([sys.executable, "-B", self.kit / "build.py", "-j", self.jobs, "-o", target,
                      "--cc", COMPILER.get(bits, "gcc"), "--cflags", CFLAGS[bits],
                      *(d.replace("=KIT/", f"={self.kit}/") for d in drivers)])
                self.made[key] = target
            return self.made[key]

    def compile(self, bits, source, target, define=()):
        must(["gcc", *CFLAGS[bits].split(), *KERNEL, *(f"-D{d}" for d in define), "-c", source, "-o", target])
        return target

    def link(self, bits, where, objects, udi):
        elf = where / "kernel.elf"
        status, text = command(["ld", "--no-warn-rwx-segments", "-m", "elf_i386" if bits == 32 else "elf_x86_64", "-T",
                                self.kit / ("test/top.ld" if bits == TOP else "example/kernel.ld"), "-o", elf, *objects,
                                udi])
        if status:
            return None, text
        # QEMU's -kernel loads 32-bit files only. The code in it stays what it is.
        must(["objcopy", "-O", "binary" if bits == TOP else "elf32-i386", elf, where / "kernel"])
        elf.unlink()
        return where / "kernel", text

    def kernel(self, bits, name, sources, define, drivers):
        where = self.output / f"{name}-{bits}".replace(" ", "")
        where.mkdir(parents=True, exist_ok=True)
        udi = self.udi(bits, drivers)
        boot = "test/boottop.S" if bits == TOP else f"example/boot{32 if bits == 32 else 64}.S"
        sources = [self.kit / boot, self.kit / "example/pc.c", *sources]
        objects = [self.compile(bits, s, where / f"{s.stem}.o", define) for s in sources]
        return self.link(bits, where, objects, udi)


# ---- running ----

class Run:
    """One QEMU, with what it wrote on its two serial ports and when"""

    def __init__(self, kernel, case, limit):
        self.text, self.line, self.times, self.note = "", bytearray(), [], ""
        self.disks = [make(kernel.parent) for make in case.disks]
        self.cards = [make(kernel.parent) for make in case.cards]
        ours, theirs = socket.socketpair()
        operator, monitor = socket.socketpair()
        with ours, operator:
            with theirs, monitor:
                fds = [theirs.fileno(), monitor.fileno(),
                       *(c.theirs.fileno() for c in self.cards if isinstance(c, Network))]
                more = [o for d in self.disks + self.cards for o in d.options()]
                if case.monitor or case.typed:
                    more += ["-chardev", f"socket,id=monitor,fd={monitor.fileno()}", "-mon", "chardev=monitor"]
                if case.monitor:		# what somebody types there right at the start
                    operator.sendall(case.monitor.encode() + b"\n")
                self.child = subprocess.Popen(
                    ["timeout", str(limit), "qemu-system-x86_64", "-nodefaults", "-display", "none", "-no-reboot",
                     "-m", "64", "-kernel", str(kernel), "-serial", "stdio", "-chardev",
                     f"socket,id=line,fd={theirs.fileno()}", "-serial", "chardev:line",
                     "-device", "isa-debug-exit,iobase=0xf4,iosize=1", "-device", "VGA,addr=2", *case.qemu, *more],
                    stdin=subprocess.DEVNULL, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, pass_fds=fds)
            for card in self.cards:
                card.start()
            other = threading.Thread(target=self.answer, args=(ours,))
            other.start()
            try:
                self.read(case, operator)
            finally:
                if self.child.poll() is None:
                    self.child.terminate()		# only this one: timeout passes it on to its QEMU
                self.status = self.child.wait()
                other.join()
                for card in self.cards:
                    card.stop()

    def read(self, case, operator):
        for raw in self.child.stdout:
            self.times.append((time.monotonic(), raw.decode("ascii", "replace")))
            self.text += self.times[-1][1].replace("\r", "")
            if raw.startswith(b"test: type now"):
                for keys in case.typed:		# QEMU keeps each down for 100 ms
                    operator.sendall(f"sendkey {keys}\n".encode())
            if case.held_up and raw.startswith(b"test: begin"):
                threading.Thread(target=self.hold_up, daemon=True).start()
            if case.hangs and all(t in self.text for t in case.texts):
                time.sleep(1)			# it must stay where it is
                if self.child.poll() is not None:
                    raise Wrong("the kernel went on after the message")
                return

    def hold_up(self):
        """Only the QEMU of this run: it is the one child of our `timeout'."""
        child = int(Path(f"/proc/{self.child.pid}/task/{self.child.pid}/children").read_text())
        try:
            for _ in range(40):
                os.kill(child, signal.SIGSTOP)
                time.sleep(0.012)
                os.kill(child, signal.SIGCONT)
                time.sleep(0.02)
        except ProcessLookupError:
            pass

    def answer(self, line):
        """Play the terminal: wait for the greeting, then type."""
        sent = False
        while True:
            try:
                data = line.recv(4096)
            except ConnectionError:
                return
            if not data:
                return
            self.line += data
            if not sent and self.line.endswith(b"...\r\n"):
                sent = True
                threading.Thread(target=self.type, args=(line,), daemon=True).start()

    @staticmethod
    def type(line):
        try:
            for i in range(0, len(SENT), 16):
                line.sendall(SENT[i:i + 16])
                time.sleep(0.02)
        except OSError:
            pass				# the kernel has ended: the comparison will tell

    def when(self, text):
        for moment, line in self.times:
            if text in line:
                return moment
        raise Wrong(f"it did not print {text!r}")


def judge(run, case):
    position = 0
    for text in case.texts:			# in this order
        position = run.text.find(text, position)
        if position < 0:
            raise Wrong(f"it did not print {text!r}")
    for text in case.never:
        if text in run.text:
            raise Wrong(f"it printed {text!r}")
    if not case.hangs:
        if run.status != case.status:
            raise Wrong(f"QEMU returned {run.status}, not {case.status}")
        if case.look:
            case.look(run)


def one(builder, bits, case, stage, show, limit=LIMIT):
    """Build, run and judge one kernel. None, or what is wrong."""
    run = None
    try:
        if stage:
            sources, define = [builder.kit / "example/main.c"], [f"STAGE={stage}"]
        else:
            sources = [builder.kit / "test/irq.c", builder.kit / "test" / case.source]
            define = [f"CASE_{u}" for u in case.use] + case.define
        kernel, text = builder.kernel(bits, case.name, sources, define, case.drivers)
        if kernel is None:
            raise Wrong(text)
        run = Run(kernel, case, limit)
        judge(run, case)
        return None, run.note, run.text if show else ""
    except Wrong as error:
        return str(error), "", run.text if run else ""


# ---- the template and the link ----

def fill_in(text, everything):
    """What a beginner does: replace the #error, and turn the #if 0 into #if 1."""
    text, changed = re.subn(r"^#error .*$", "\twhile (size--)\n\t\tput(*text++);", text, flags=re.M)
    if changed != 1:
        raise Wrong("the template does not have one #error")
    text = text.replace('#include "udikit.h"', '#include "udikit.h"\nvoid put(char c);')
    return text.replace("\n#if 0\n", "\n#if 1\n") if everything else text


def test_template(builder, bits):
    where = builder.output / f"template-{bits}"
    where.mkdir(parents=True, exist_ok=True)
    source = builder.kit / "template/host.c"
    build = ["gcc", *CFLAGS[bits].split(), *KERNEL, f"-I{builder.kit}", "-c"]
    status, text = command([*build, source, "-o", where / "raw.o"])
    if not status or "Stage 1: print the bytes here" not in text:
        raise Wrong(f"the template as it is must give its #error, not:\n{text}")
    header = (builder.kit / "udikit.h").read_text()
    names = set(re.findall(r"\b(host_\w+)\(", re.sub(r"/\*.*?\*/", "", header, flags=re.S)))
    for everything in (False, True):
        filled = where / f"filled{int(everything)}.c"
        filled.write_text(fill_in(source.read_text(), everything))
        must([*build, filled, "-o", filled.with_suffix(".o")])
        defined = set(re.findall(r" T (host_\w+)", must(["nm", filled.with_suffix(".o")])))
        if defined != (names if everything else {"host_write"}):
            raise Wrong(f"the template and udikit.h do not have the same functions: {sorted(defined ^ names)}")
    # without host_write() there is no kernel, and the linker says why
    kernel, text = builder.kernel(bits, "no_write", [builder.kit / "test/irq.c", builder.kit / "test/cases.c"],
                                  ["CASE_no_write"], ())
    if kernel is not None or "undefined reference to `host_write'" not in text:
        raise Wrong(f"a kernel without host_write() must not link:\n{text}")
    # udi.o shows kit_* and host_*, and needs host_write
    lines = [line.split() for line in must(["nm", "-g", builder.udi(bits, ())]).splitlines()]
    other = [line[-1] for line in lines if not re.match(r"(kit|host)_", line[-1])]
    needs = [line[-1] for line in lines if line[-2] == "U"]
    if other or needs != ["host_write"]:
        raise Wrong(f"udi.o shows {other} and needs {needs}")
    # the printed commands do the same as the build
    listed = where / "listed.o"
    script = must([sys.executable, "-B", builder.kit / "build.py", "--list", "-o", listed, "--cflags", CFLAGS[bits]])
    (where / "commands.sh").write_text("set -e\n" + script)
    must(["sh", where / "commands.sh"])
    if must(["nm", "-g", listed]) != must(["nm", "-g", builder.udi(bits, ())]):
        raise Wrong("the commands of --list make another udi.o")


# ---- the build command, for other compilers and processors ----

BUILDS = [
    ("x86_64, kernel at the top", "gcc", "-m64 -mcmodel=kernel"),
    ("x86_64, clang", "clang", "-m64"),
    ("i686, clang", "clang", "-m32 -march=i686"),
    ("AArch64", "aarch64-linux-gnu-gcc", ""),
    ("RV64", "riscv64-unknown-elf-gcc", "-march=rv64imac_zicsr -mabi=lp64 -mcmodel=medany"),
]
REFUSED = [
    (["--cc", "no-such-gcc"], "there is no program no-such-gcc"),
    (["--cflags", "-mbad"], "gcc does not accept --cflags"),
    (["udi_uart"], "there is no driver udi_uart. Did you mean"),
    (["udi_uart16550:none.txt"], "cannot read"),
    (["udi_uart16550", "udi_uart16550:pci.txt"], "is already in use"),
    (["--about"], "--about wants the name of a driver"),
    (["--about", "udi_i8024"], "there is no driver udi_i8024"),
]
ABOUT = [
    ("udi_i8042", [".vendor = 0x5043, .device = 0x0303", "ports 0x60..0x64", "adapter for udi_x_input",
                   "kit_add_device()"]),
    ("udi_uart16550", [".vendor = 0x5043, .device = 0x0501", "kit_serial_*", "pci-multi.txt"]),
    ("udi_em", ["PCI 8086:100e", "kit_net_*"]),
    ("udi_nvme", ["PCI class 010802", "kit_disk_*"]),
]


def test_build(builder, tell):
    """Build only: nothing of this runs. A compiler that is not there is said, not hidden."""
    build = [sys.executable, "-B", builder.kit / "build.py", "-j", builder.jobs]
    place = builder.output / "build"
    for what, compiler, flags in BUILDS:
        if not shutil.which(compiler):
            print(f"NOT TESTED: build for {what}: there is no {compiler}")
            continue
        status, text = command([*build, "-o", place / f"{what.replace(' ', '-')}.o", "--cc", compiler,
                                "--cflags", flags, PORT, "udi_em"])
        bad = "warning:" in text or status
        tell(f"build for {what}", text if bad else None)
    status, text = command([*build, "-o", place / "small.o", "--no-checks", PORT])
    names = must(["nm", place / "small.o"]) if not status else ""
    tell("build with --no-checks", text if status else "udi_ramdisk is in udi.o" if "ramdisk" in names else None)
    for words, wanted in REFUSED:
        status, text = command([*build, "-o", place / "none.o", *words])
        tell(f"build.py {' '.join(words)}", None if status and wanted in text and "Traceback" not in text else text)
    # It works from any directory, tells the size, and does nothing the second time.
    for turn, wanted in enumerate((r"steps, [1-9]\d* of them now\. It has \d+ KiB of code", r"steps, 0 of them now$")):
        if not turn:
            shutil.rmtree(place / "away", ignore_errors=True)
            (place / "away").mkdir()
        status, text = command([*build, "-o", "udi.o", "--cflags", "-m64", PORT], place / "away")
        good = not status and re.search(wanted, text.strip()) and (place / "away/udi.o").exists()
        tell(f"build.py from another directory, turn {turn + 1}", None if good else text)
    # A kernel at the top of the addresses needs -mcmodel=kernel, and the linker says so without it.
    empty = place / "write.c"
    empty.write_text("void host_write(const char *t, unsigned long n) { (void)t; (void)n; }\n")
    must(["gcc", "-m64", "-mcmodel=kernel", *KERNEL, "-c", empty, "-o", place / "write.o"])
    must([*build, "-o", place / "top.o", "--cflags", "-m64 -mcmodel=kernel", PORT])
    for name, wanted in ((place / "away/udi.o", "relocation truncated to fit"), (place / "top.o", "")):
        status, text = command(["ld", "-m", "elf_x86_64", "--no-warn-rwx-segments", "-Ttext=0xffffffff80000000", "-e",
                                "host_write", "-o", place / "top.elf", place / "write.o", name])
        good = wanted in text if wanted and status else not wanted and not status
        tell(f"a kernel at the top links{' not' if wanted else ''} with {name.name}", None if good else text)
    for driver, wanted in ABOUT:
        status, text = command([*build, "--about", driver])
        missing = [w for w in wanted if w not in text]
        tell(f"build.py --about {driver}", f"{missing} not in:\n{text}" if status or missing else None)
    # Every driver has something to say, and none is too much for it.
    everybody = sorted(p.parent.name for p in (ROOT / "drivers").glob("*/udiprops.txt"))
    status, text = command([*build, "--about", *everybody])
    tell(f"build.py --about for {len(everybody)} drivers", text[-2000:] if status or "Traceback" in text else None)


# ---- faults ----

# (file, text, what takes its place, the group and the case that must see it)
FAULTS = [
    ("clock.c", "if (now < latest) {", "if (0) {", "mistakes", "clock_32_bits"),
    ("clock.c", 'kit_stop("the clock stands still', 'kit_print("the clock stands still', "mistakes",
     "clock_stands_check"),
    ("heap.c", "if (memory == NULL)\n\t\tkit_stop(\"kit_start() got", "if (0)\n\t\tkit_stop(\"kit_start() got",
     "mistakes", "memory_null"),
    ("heap.c", "if (start & (align - 1))", "if (0)", "mistakes", "more_unaligned"),
    ("check.c", "took < real / 2 || took > real * 2", "0", "mistakes", "clock_ms"),
    ("check.c", "data[i] = pattern(i);", "data[i] = 0;", "stages", 1),
    ("loop.c", "kit_run(unsigned milliseconds)\n{", "kit_run(unsigned milliseconds)\n{\n\tmilliseconds /= 2;", "replaced", "two_seconds"),
    ("serial.c", "result = (long)mk_serial_read(data, size);",
     "result = (long)mk_serial_read(data, size);\n\tif (result > 9)\n\t\t((char *)data)[9] ^= 1;", "stages", 3),
    ("pci.c", "for (slot = 0; slot < 32", "for (slot = 0; slot < 6", "stages", 4),
    # Of these the kernel sees nothing: only the comparison outside does.
    ("disk.c", "at += (size_t)n * info.block_size;", "at += (size_t)n * info.block_size;\n\t\tif (!write)\n\t\t\tat[-1] ^= 1;",
     "stages", 5),
    ("disk.c", "smap_u32 low = (smap_u32)block,", "smap_u32 low = (smap_u32)block ^ (info.writable != 0),", "traffic",
     "traffic_virtio_e1000"),
    ("disk.c", "count > info.blocks - block || ", "", "traffic", "traffic_nvme_virtio"),
    ("net.c", "mk_nic_tx(card, frame, (unsigned)size)", "mk_nic_tx(card, frame, (unsigned)size - (size == 1513))",
     "traffic", "traffic_virtio_e1000"),
    ("net.c", "return result < 0 ? KIT_NONE : result;",
     "if (result == 1513)\n\t\t((uint8_t *)frame)[700] ^= 4;\n\treturn result < 0 ? KIT_NONE : result;", "traffic",
     "traffic_ahci_rtl8139"),
    ("example/rtc/rtc.c", "answer.time.day = cb->time.day;", "answer.time.day = cb->time.day + 1;", "adapter",
     "adapter_rtc"),
    # The kernel does something else than it says: is it believed?
    ("test/traffic.c", "(unsigned)disk * 13 + 5)", "(unsigned)disk * 13 + 6)", "traffic", "traffic_nvme_virtio"),
    ("test/traffic.c", "frame[i] ^= 0xFF;", "frame[i] ^= 0xFE;", "traffic", "traffic_virtio_e1000"),
    # DMA and interrupts
    ("dma.c", "*bus = blocks[i].bus;", "*bus = blocks[i].bus + 4096;", "stages", 5),
    ("interrupts.c", "if (!shared(i, i))", "if (0)", "traffic",
     "traffic_ahci_rtl8139_irq"),
    ("interrupts.c", "handlers[i].came = handlers[i].ever = 1;", "handlers[i].ever = 1;", "traffic",
     "traffic_virtio_e1000_irq"),
    ("interrupts.c", "handlers[i].polled = 1;\n\t\tif (kit_is_pci", "if (kit_is_pci", "mistakes", "irq_silent_disk"),
    ("interrupts.c", "if (++handlers[i].again == STORM", "if (0 && ++handlers[i].again == STORM", "mistakes",
     "irq_unmasked"),
    ("check.c", "kit_name_silent_interrupt(d);",
     "for (d = kit_devices; d != NULL; d = d->next)\n\t\t\t\tkit_name_silent_interrupt(d);", "replaced", "irq_good"),
    # the idle loop, the halt, and the adapter for keys
    ("loop.c", "if (!news && kit_has_time())", "if (kit_has_time())", "replaced", "idle_loop"),
    ("loop.c", "rest(kit_now() + SECOND);\n\tnews = 0;", "news = 0;", "replaced", "idle_loop"),
    ("cpu.h", "sti; hlt", "sti; nop", "adapter", "adapter_keys_irq"),
    ("example/keys/keys.c", "udi_x_input_event_res(cb);		/* never forget this */", "", "adapter", "adapter_keys"),
    # an edge while the interrupt is masked, `level', an interrupt right before a halt
    ("interrupts.c", "handlers[i].look = !(handlers[i].handler(&slot) & UDI_INTR_UNCLAIMED);", "", "adapter",
     "adapter_keys_apic"),
    ("interrupts.c", "int level = kit_is_pci(d);", "int level = 0;", "traffic", "traffic_virtio_e1000_irq"),
    ("interrupts.c", "handlers[slot].polled ? 0x400 : 0,", "0,", "replaced", "irq_some"),
    ("interrupts.c", "(handlers[i].came || handlers[i].look))\n\t\t\treturn 1;", "0)\n\t\t\treturn 1;", "replaced",
     "halt_waits"),
    # time. That the counter is read too early is not here: one of the cases held_up sees it only
    # five times out of six, but there are eight kernels.
    ("loop.c", "+ ticks) * 1000;", "+ ticks * 2) * 1000;", "replaced", "idle"),
    ("loop.c", "uint64_t until = next_timer(), now", "uint64_t until = end, now", "replaced", "idle"),
    # disks, the heap, DMA
    ("disk.c", "if (n > count)", "if (n > count + 1)", "traffic", "traffic_virtio_e1000"),
    ("disk.c", "high = (smap_u32)(block >> 32);", "high = 0;", "traffic", "traffic_far_nvme"),
    ("disk.c", "result = smap_flush((smap_u32)disk, NULL);", "result = 0;", "traffic", "traffic_no_flush"),
    ("loop.c", "next_notice = now + NOTICE;\n\t\tkit_heap_give_up();", "next_notice = now + NOTICE;", "mistakes",
     "more_ends"),
    ("dma.c", "blocks[i].bus + (blocks[i].size - 1) <= max_bus", "1", "replaced", "dma_choice"),
    ("dma.c", "blocks[i].size >= size &&", "", "replaced", "dma_choice"),
    # registers, PCI, the serial port
    ("registers.c", "if (pio->flags & _UDI_PIO_DO_SWAP)\n\t\t\tturn_around(b, size);", "", "replaced", "registers"),
    ("registers.c", "if (pio->pace)", "if (0)", "replaced", "registers"),
    ("registers.c", "while (kit_now() <= end)", "while (0)", "replaced", "registers"),
    ("pci.c", "d->reg[n].base |= (uint64_t)high << 32;", "", "mistakes", "map_far"),
    ("pci.c", "\thost_pci_write(d->place, 4, 2, command);\n}", "}", "replaced", "pci_left"),
    ("pci.c", "for (bus = 0; bus < buses; bus++)", "for (bus = 0; bus < 1; bus++)", "replaced", "pci_bridge"),
    ("serial.c", "(done < size || tx->waiting != 0)", "(done < size)", "replaced", "serial"),
    ("kit.h", "return address;", "return address + 1;", "mistakes", "no_clock"),
    ("example/keys/keys.c", "!@#$%^&*()", "!\\\"#$%^&*()", "adapter", "adapter_keys"),
]


def broken_kit(place, file, old, new):
    """A tree with a copy of the kit that has one fault. The rest is the real one."""
    if place.exists():
        shutil.rmtree(place)
    (place / "host").mkdir(parents=True)
    for name in ("drivers", "tools", "udiref-2001-09-30", "host/minikernel"):
        (place / name).symlink_to(ROOT / name)
    shutil.copytree(KIT, place / "host/kit", ignore=shutil.ignore_patterns("__pycache__"))
    source = place / "host/kit" / file
    text = source.read_text()
    if text.count(old) != 1:
        raise Wrong(f"{file} does not have {old!r} once: correct the list of faults")
    source.write_text(text.replace(old, new))
    return place / "host/kit"


def test_fault(options, number):
    """The test must fail, and because of what it saw: not because the kit did not build."""
    file, old, new, group, name = FAULTS[number]
    place = options.output / f"fault-{number}"
    bits = (options.bits or [64])[0]
    try:
        builder = Builder(broken_kit(place, file, old, new), place / "build", 1)
        case = STAGES[name] if group == "stages" else {c.name: c for c in MISTAKES + REPLACED + TRAFFIC + ADAPTER}[name]
        builder.udi(bits, case.drivers)
        error, _, text = one(builder, bits, case, name if group == "stages" else 0, True, 20)
        if error is None:
            raise Wrong("the test did not see it")
        # A kernel that a fault lets run on for ever ends after 20 seconds.
        if "test: begin" not in text and "example: hello" not in text:
            raise Wrong(f"the kernel did not run: {error}")
        return None, error.splitlines()[0][:100]
    except Wrong as wrong:
        return str(wrong), ""
    finally:
        shutil.rmtree(place, ignore_errors=True)


# ---- all of it ----

def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("what", nargs="+")
    parser.add_argument("--bits", type=int, choices=(32, 64), action="append")
    parser.add_argument("--show", action="store_true")
    parser.add_argument("-j", type=int, default=4, metavar="N")
    parser.add_argument("--output", type=Path, default=ROOT / "build/kit")
    parser.add_argument("--kit", type=Path, default=KIT, help=argparse.SUPPRESS)
    options = parser.parse_args()
    groups = {"mistakes": MISTAKES, "replaced": REPLACED, "traffic": TRAFFIC, "adapter": ADAPTER, "cost": COST}
    names = {c.name: c for g in groups.values() for c in g}
    todo, only = [], [w for w in options.what if w in names]
    for word in options.what:
        if word.isdigit() and int(word) in STAGES:
            todo.append((STAGES[int(word)], int(word)))
        elif word in groups:
            todo += [(c, 0) for c in groups[word] if not only or c.name in only]
        elif word not in names and word not in ("template", "guide", "build", "faults"):
            parser.error(f"there is no {word}")
    if only and not any(g in options.what for g in groups):
        todo += [(names[n], 0) for n in only]
    builder = Builder(options.kit, options.output, options.j)
    failed = done = 0

    def tell(what, error, note="", text=""):
        nonlocal failed, done
        done += 1
        failed += error is not None
        if text:
            print("".join(f"    | {line}\n" for line in text.splitlines()), end="")
        print(f"{'FAIL' if error is not None else 'ok'}: {what}" + (f": {error}" if error else "")
              + (f" ({note})" if note else ""), flush=True)

    all_bits = options.bits or [64, 32]
    if "template" in options.what:
        for bits in all_bits:
            try:
                test_template(builder, bits)
                tell(f"template, {bits} bits", None)
            except Wrong as error:
                tell(f"template, {bits} bits", str(error))
    if "guide" in options.what:
        text = guide.Guide(options.kit)
        jobs = [("guide, all commands", text.commands, ()),
                ("guide, messages and links", text.words, ()),
                ("guide, rule for a Makefile", text.makefile, (builder,)),
                *((f"guide, stage 6 with interrupts, {bits} bits", text.stage, (builder, bits, 6, True))
                  for bits in all_bits),
                *((f"guide, stage {n}, {bits} bits", text.stage, (builder, bits, n))
                  for bits in all_bits for n in guide.STAGES)]
        with concurrent.futures.ThreadPoolExecutor(options.j) as pool:
            for what, job in [(what, pool.submit(function, *words)) for what, function, words in jobs]:
                try:
                    tell(what, None, job.result() or "")
                except Wrong as error:
                    tell(what, str(error))
    if "build" in options.what:
        test_build(builder, tell)
    with concurrent.futures.ThreadPoolExecutor(options.j) as pool:
        variants = [*all_bits, TOP, CLANG] if 64 in all_bits else all_bits
        if CLANG in variants and not shutil.which(COMPILER[CLANG]):
            print("NOT TESTED: kernels with a udi.o made by clang: there is no clang")
            variants.remove(CLANG)
        jobs = [(f"{c.name}, {' bits, '.join(str(bits).split()) if bits == CLANG else f'{str(bits)[:2]} bits'}",
                 pool.submit(one, builder, bits, c, stage, options.show))
                for bits in variants for c, stage in todo
                if bits in c.bits or bits == CLANG and c.name in WITH_CLANG]
        for what, job in jobs:
            error, note, text = job.result()
            tell(what, error, note, text)
        if "faults" in options.what:
            broken = [pool.submit(test_fault, options, i) for i in range(len(FAULTS))]
            for (file, _, new, _, name), job in zip(FAULTS, broken):
                error, note = job.result()
                tell(f"fault in {file}, seen by {name}", error, note)
    print(f"host/kit: {done} tests, {failed} failed")
    return 1 if failed or not done else 0


if __name__ == "__main__":
    sys.exit(main())
