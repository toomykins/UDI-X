# UDI-X in your own kernel

The kit brings UDI drivers to a small kernel without threads, interrupts or a C library. You
build one object, `udi.o`, link it, and write one to three short functions. This version goes
as far as a serial port and the list of PCI devices. **It was tested only in QEMU, on 64-bit
and 32-bit x86.** Disks and network cards are planned.

| Stage | What your kernel adds | The check |
|---|---|---|
| 1 Memory and output | `host_write()`, and a block of memory for `kit_start()` | A driver writes 64 KiB to a disk in memory and reads it back |
| 2 Time | `host_time_us()`. On x86, one line | The clock moves, its unit is right, and a timer of 50 ms is not early |
| 3 Serial port | A call of `kit_add_device()` | Sends a line, then returns what arrives for 5 seconds |
| 4 PCI | `host_map()` | Lists the PCI devices with their drivers, and maps the registers of one |

## Begin

    python3 host/kit/build.py -o udi.o --cc x86_64-elf-gcc --cflags "-m64 -mcmodel=kernel"

`--cflags` is what your kernel needs for its processor. The kit adds the rest. Drivers follow
at the end: stage 3 needs `udi_uart16550`. `--list` prints the commands for your own build
system.

Copy [`template/host.c`](template/host.c) into your kernel and follow its stages. The full
contract of each function is in [`udikit.h`](udikit.h). In your kernel:

    #include "udikit.h"

    static unsigned char heap[1024 * 1024] __attribute__((aligned(16)));

    kit_start(heap, sizeof heap);
    kit_check(1);

Then you should see

    udi-x kit: heap 1024 KiB, defaults: host_stop host_more_memory host_time_us ...
    KIT 1 PASS: a UDI driver wrote and read back 65536 bytes

The first line names the functions that you have not written. If one is missing that is
needed, or does something that cannot be right, the kit stops and says what and why:

    udi-x kit: STOP: the clock stands still: host_time_us() has said 0 for a long time.
      Interrupts are off now, so it cannot count timer interrupts. Read a counter of the
      hardware instead: see kit_cpu_clock_us() in udikit.h.

[`example/`](example) is a complete kernel, for 64 and for 32 bits. `STAGE` in its
[`main.c`](example/main.c) shows what each stage adds.

## Tests

    make check-kit              all of the following
    make check-kit-1            the example at stage 1, and so on up to check-kit-4
    make check-kit-mistakes     one kernel for each mistake: the right message must come
    make check-kit-replaced     a kernel's own function in place of a default
    make check-kit-template     host.c as it is and filled in, and the names in udi.o
    make check-kit-build        clang, AArch64 and RV64, build only
    make check-kit-faults       break the kit in nine places: the tests must see it

[`test/run.py`](test/run.py) boots each kernel in QEMU, with 64 and with 32 bits. It also
compares the bytes on the serial line, the time on the wall clock and the PCI devices with
what QEMU was given. Everything goes to `build/kit/`.

## What it does not do

* Nothing was tried on real hardware. AArch64 and RV64 were built and never started.
* There is one serial port. A driver for a second one is refused by the kit's client.
* The kit asks all devices again and again, unless your kernel has `host_irq_on()`. A driver
  works that way if its device says whether it has interrupted. In a trial with the
  minikernel's tests and no interrupts, `udi_ipmi` over KCS and `udi_qtestdev` did not work,
  because their devices do not say so. `udi_hpet`, `udi_parport`, `udi_edu` and one SMBus test
  failed too, and the reason is not known. With the kit itself only `udi_uart16550` moved data.
* The test of `host_irq_on()` uses one edge-triggered interrupt, that of COM2. A level-triggered
  one, as PCI has, was not tried.
* `udi_em` starts with memory from `kit_dma_memory()`. No frame was sent.
* A write to a wrong address by your kernel can still end in anything. The kit looks at the
  marks of its heap and at its variables, not at every byte.

## Files

| File | What it has |
|---|---|
| `udikit.h` | The interface: `host_*` that you write, `kit_*` that you call |
| `build.py`, `merge.ld` | Make `udi.o`. All other names in it are hidden |
| `defaults.c` | The weak defaults for `host_*`, and PCI configuration space |
| `start.c`, `modules.c` | `kit_start()`, loading the drivers, what they found |
| `heap.c`, `clock.c`, `loop.c` | Memory, time, and the loop that runs timers and drivers |
| `pci.c`, `registers.c`, `interrupts.c`, `dma.c` | Devices and their resources |
| `serial.c`, `check.c`, `timer_module.c` | `kit_serial_*` and the checks |
| `udi_osdep.h`, `kit.h`, `cpu.h` | The environment's view of this host, shared declarations, the processor |

The environment, the bus, the DMA allocator and the clients are those of the other hosts, in
place: `udiref-2001-09-30/env/common`, `mapper/common/bridge`, `env/linux-vfio/lvx_dma.c` and
`host/minikernel/mapper`.
