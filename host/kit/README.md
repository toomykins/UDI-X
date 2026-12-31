# The kit

The kit brings UDI drivers to a small kernel without threads, interrupts or a C library. You
build one object, `udi.o`, link it, and write one to three short functions.

**Begin with the guide: [UDI-X in your kernel](GUIDE.md).** This page is about the kit itself:
its tests, its limits and its files. **It was tested only in QEMU, on 64-bit and 32-bit x86.**

| Stage | What your kernel adds | The check |
|---|---|---|
| 1 Memory and output | `host_write()`, and a block of memory for `kit_start()` | A driver writes 64 KiB to a disk in memory and reads it back |
| 2 Time | `host_time_us()`. On x86, one line | The clock moves, its unit is right, and a timer of 50 ms is not early |
| 3 Serial port | A call of `kit_add_device()` | Sends a line, then returns what arrives for 5 seconds |
| 4 PCI | `host_map()` | Lists the PCI devices with their drivers, and maps the registers of one |
| 5 Disk | A call of `kit_dma_memory()` | Reads the start and the end of each disk twice, and prints a checksum |
| 6 Network | Nothing | Asks for the address of 10.0.2.2 and waits for the answer |

## Tests

    make check-short-kit        the six stages, a missing function and interrupts, in seconds
    make check-kit              all of the following but the last, in some minutes
    make check-kit-1            the example at stage 1, and so on up to check-kit-6
    make check-kit-traffic      all data of disks and network cards, at each level
    make check-kit-mistakes     one kernel for each mistake: the right message must come
    make check-kit-replaced     a kernel's own function in place of a default
    make check-kit-adapter      the two examples of adapters, a clock and a keyboard
    make check-kit-template     host.c as it is and filled in, and the names in udi.o
    make check-kit-guide        run the guide's commands, and boot its code stage by stage
    make check-kit-build        other compilers, flags and processors, build only
    make check-kit-faults       break the kit in many places: the tests must see it
    make check-kit-cost         only measures: how many instructions some calls take

[`test/run.py`](test/run.py) boots each kernel in QEMU, with 64 and with 32 bits. Everything goes
to `build/kit/`. What the kernel prints is not believed.
[`test/outside.py`](test/outside.py) is on the other side of the devices: it compares the whole image
of each disk with what must be on it, and it plays the network, where it compares every frame that
the kernel sends or returns. `run.py` compares the bytes on the serial line, the wall clock, the
date, the keys that it types and the PCI devices.

The traffic test runs the same kernel each time, with one thing changed:

| Level | Disk and card |
|---|---|
| Polled and copied | virtio and `udi_em`, AHCI and `udi_rtl8139`, NVMe and `udi_vionet` |
| With interrupts | The same three pairs |
| Interrupts, and the CPU halts while it waits | virtio and `udi_em` |
| `host_more_memory()`, or the kernel's own PCI functions | virtio and `udi_em` |
| All six devices at once, with nothing and with everything replaced | All |

It also has a disk that is write-protected, one with a block that cannot be read, one that cannot
flush, and disks of 2.5 TiB, whose files take almost no room.

Nine of the kernels also run with a `udi.o` made by clang. Four are held up again and again
while they start, as QEMU is on a busy machine.

One kernel of `check-kit-replaced` is linked to the top of the addresses, with `-mcmodel=kernel` and
nothing at the low ones, so that a physical address in place of the CPU's stops it. It passes stages
5 and 6 with three kinds of disks.

## What it does not do

* Nothing was tried on real hardware. AArch64 and RV64 were built and never started.
* All data is copied, more than once. A disk has one request at a time. There is no hook yet for DMA
  without copies.
* There is one serial port. A driver for a second one is refused by the kit's client.
* The tests that compare every frame keep at most 16 on their way. Another one sends 300 at once while
  the kernel is busy, eight times. The RTL8139 and the virtio card of QEMU lose none, as QEMU
  keeps them until there is room. Its e1000 loses almost half: if a buffer becomes free, QEMU hands over
  all that wait, and drops what does not fit. All three go on afterwards.
* The kit asks all devices again and again, unless your kernel has `host_irq_on()`. A driver
  works that way if its device says whether it has interrupted. In a trial with the
  minikernel's tests and no interrupts, `udi_ipmi` over KCS and `udi_qtestdev` did not work,
  because their devices do not say so. `udi_hpet`, `udi_parport`, `udi_edu` and one SMBus test
  failed too, and the reason is not known. With the kit itself only the nine drivers that the
  guide names as tried moved data.
* Interrupts were tried with the two 8259 of a PC: PCI interrupts, two of them shared, and those
  of COM2 and the keyboard. With an I/O APIC only the keyboard's was tried. MSI is not supported.
* `kit_cpu_halt()` halts x86 CPUs only. The tests see that it does not halt when an
  interrupt has just come. One that comes in its last few instructions cannot be forced: that it is
  not missed follows from the code.
* The keyboard's lights and the mouse have no adapter.
* Kernels with threads or several CPUs were not tried.
* A write to a wrong address by your kernel can still end in anything. The kit looks at the
  marks of its heap and at its variables, not at every byte. A wrong address for
  `kit_dma_memory()` lets devices write to other memory.

## Files

| File | What it has |
|---|---|
| `udikit.h` | The interface: `host_*` that you write, `kit_*` that you call |
| `build.py`, `merge.ld` | Make `udi.o`. All other names in it are hidden |
| `defaults.c` | The weak defaults for `host_*`, and PCI configuration space |
| `start.c`, `modules.c` | `kit_start()`, loading the drivers, what they found |
| `heap.c`, `clock.c`, `loop.c` | Memory, time, and the loop that runs timers and drivers |
| `pci.c`, `registers.c`, `interrupts.c`, `dma.c` | Devices and their resources |
| `serial.c`, `disk.c`, `net.c` | `kit_serial_*`, `kit_disk_*`, `kit_net_*` |
| `check.c`, `timer_module.c`, `messages.c` | The checks and the messages |
| `udi_osdep.h`, `kit.h`, `cpu.h` | The environment's view of this host, shared declarations, the processor |
| `template/`, `example/` | Functions to fill in, a complete kernel, and two adapters |

The environment, the bus, the DMA allocator and the clients are those of the other hosts, in
place: `udiref-2001-09-30/env/common`, `mapper/common/bridge`, `env/linux-vfio/lvx_dma.c` and
`host/minikernel/mapper`.
