# The qtest host

`host/qtest` runs the UDI environment and unmodified drivers in one Linux
process, against the device models of a QEMU machine. The machine has no
running CPU. The process reads and writes the machine's registers and I/O
ports itself, sees its interrupt lines, shares its RAM for DMA and moves its
clock. This reaches the devices that QEMU emulates only on boards for which
there is no UDI guest kernel. The 136 tests in `tests/qtest/` use 24 of QEMU's
targets, little- and big-endian, among them 32-bit Arm, PowerPC, SPARC, m68k,
MIPS, HP PA, SH-4 and Xtensa.

    make check-qtest                    all tests
    make check-qtest GROUP=pl011        one
    make check-qtest PART=1/4           every fourth, from the first on
    make check-short-qtest              those that tests/short.mk names
    make check-qtest-faults             show that they can fail, also with GROUP=
    python3 -B host/qtest/run.py pl011 --case virt --keep
                                        one run with its output and files

You need x86-64 Linux, GCC with its sanitizers, binutils, Python 3 and the
`qemu-system-*` of the boards. On Ubuntu they are in `qemu-system-arm`, `-mips`,
`-misc`, `-ppc`, `-sparc` and `-x86`. The `tpm` test also needs `swtpm`.
Everything goes to `build/qtest/`. Runs do not share files or ports, so several
`make check-qtest` may run at once in one tree. `-j N` limits the runs at a
time, 4 by default.

## What a result means

"QEMU qtest" in the driver list means: **the driver's own code moved data
through, and handled errors of, a real QEMU device model, with no guest CPU.**

It does show that the driver programs the device as the model expects, that
interrupts, DMA addresses and byte order are right, and, with the address and
undefined-behaviour sanitizers and a leak check in every run, that its memory
use is clean.

It does not show that the driver works on real hardware, or that it runs in a
kernel on that board. The host is a little-endian, 64-bit PC, so a big-endian
*device* or *target* is covered and a driver compiled for a big-endian or 32-bit
*CPU* is not. There is no cache, no second CPU, no real concurrency and no
firmware. Time is virtual. A model is not the hardware: note in the test's
README what it leaves out. If a driver has run on a board, the driver list or
its `PROVENANCE.md` says so. When a device also exists on x86-64, RV64 or
AArch64 PCI or USB, a [minikernel group](../minikernel/groups/README.md) is the
stronger test.

## Add a test

A test is a new directory. Nothing else has to change.

    tests/qtest/NAME/
        test.conf       what to build, and the faults to demonstrate
        test.c          boards, cases and checks
        coverage        what is tested where, for the driver list
        README.md       what is checked and what is not

[`sunxi-rtc`](../../tests/qtest/sunxi-rtc/test.c) is a short example,
[`sun8i-emac`](../../tests/qtest/sun8i-emac/test.c) uses the shared NIC checks,
[`sunxi-mmc`](../../tests/qtest/sunxi-mmc/test.c) is a disk with DMA and
[`pci-hosts`](../../tests/qtest/pci-hosts/test.c) runs a PCI card on four
machines. `NAME` consists of lower-case letters, digits and `-`. A driver that
is new as well needs its [package](../../CONTRIBUTING.md#add-a-driver).

    make check-qtest GROUP=NAME
    make check-qtest-faults GROUP=NAME
    python3 -B tools/driver_matrix.py --check      may only say "stale"

Do not edit the sources while a test runs. As for the
[minikernel groups](../minikernel/groups/README.md#run-it), a branch that is
merged later leaves shared documents alone and does not commit `DRIVERS.md`.
Whoever merges runs `make inventory`.

### test.conf

    driver  udi_sunxi_mmc
    driver  udi_sdmmc
    client  disk
    fault   changed-card sdsc

| Line | Meaning |
|---|---|
| `driver DIR [FILE]` | A package in `drivers/`. `FILE` is a property file other than `udiprops.txt` |
| `client NAME` | A client above the drivers, see [Clients](#clients) |
| `client gio TYPE...` | The `udi_gio` client, for children with one of these `gio_type` attributes. What they can do is a [convention of this project](../../META_CATALOGUE.md#part-4-conventions-for-udi_gio), a draft and not part of UDI |
| `fault FAULT CASE` | With this fault, that case must fail. At least one per test |
| `timeout N` | Seconds of real time for one run. Default 60. Leave room for a busy machine |

Metalanguages follow from the `requires` lines of the property files. Drivers
are compiled as strict, freestanding C90 with warnings as errors, and see the
public UDI headers only. A test may include headers of its drivers.

### test.c

    #include <udi.h>
    #include "boards/orangepi-pc.h"
    #include "mk_rtc.h"

    static void clock(void)
    {
        qt_check(qt_bound("sxirtc") == 1 && mk_rtc_ready(), "the driver is bound");
        ...
        qt_unbind("sxirtc");
    }

    const struct qt_case qt_cases[] = {
        { .name = "clock", .board = &orangepi_pc, .devices = QT_DEVICES(&h3_rtc),
          .args = QT_LIST("-rtc", "base=2026-07-04T17:06:05,clock=vm"), .run = clock },
        {0}
    };

[`include/qtest.h`](include/qtest.h) declares everything and documents each
function. Each case is one QEMU process. The host starts it, enumerates the
devices, binds the drivers and calls `.run`. Afterwards it unbinds what is
still bound and checks, for every test:

* No interrupt handler, register mapping or DMA memory is left.
* No control block, memory, buffer or channel is lost. The report names the
  place of the allocation. A frequent cause is the bind control block, which
  a driver frees in its `*_unbind_ack`, and the interrupt channel, which it
  closes in `udi_intr_detach_ack`.
* Nothing wrote to DMA memory that was not allocated.
* No interrupt was asserted that every handler on it refused. If the test
  causes one, take it away with `qt_unclaimed()`.
* The model logged no "guest error". If it has a reason to, give it in
  `.guest_errors`.
* QEMU exits cleanly.

| Need | Use |
|---|---|
| Check, log, give up | `qt_check`, `qt_log`, `qt_fatal` |
| Wait for a condition, with a limit in virtual ms | `QT_WAIT(condition, ms)` |
| Let time pass, or act later | `qt_run(us)`, `qt_after(us, function)` |
| Registers behind the driver's back | `qt_read`, `qt_write`, `qt_in`, `qt_out`, `qt_pci_read` |
| Guest RAM | `qt_ram` |
| Files for `-drive` and the like | `.prepare`, `qt_pattern`, `qt_save`, `qt_save_sparse`, `qt_load`, `{dir}` in `.args` |
| The far end of a serial line or NIC | `.links`, `{link:NAME}` in `.args`, `qt_send`, `qt_receive`, `qt_send_frame`, `qt_receive_frame` |
| Interrupts seen, kept back | `qt_interrupts`, `qt_hold_interrupts` |
| Device errors | `qt_inject`, `qt_inject_also`: the next reads of a register return a given value. `qt_inject_skip`: not the very next |
| What a driver sends through a data register | `qt_record`, `qt_recorded` |
| QEMU's monitor and events | `qt_qmp`, `qt_qmp_event` |
| An input line, such as a button | `qt_set_line` |
| An output line, such as a GPIO pin | `qt_line_level`, with the device in `.intercept` |
| Unbind in steps, or bind again | `qt_unbind_start`, `qt_unbound`, `qt_rescan` |
| Suspend and resume a driver | `qt_power_start`, `qt_powered` |

QEMU may get files in `{dir}` only, `-netdev socket` on a link or
`-netdev user`, and `-audiodev none` or `wav`. Never give it a device, disk or
network of the host.

### coverage

    boards    orangepi-pc
    package   udi_sunxi_rtc
    history   QEMU H3 clock reads

The format is that of the [minikernel groups](../minikernel/groups/README.md#coverage).
`boards` replaces `archs` and lists the QEMU machines, without options: exactly
those that the cases use. `variants` and `targets` do not exist here. `package`
names a driver of `test.conf` whose behaviour the test really checks, once per
driver. `category` is needed for one that `tools/driver_matrix.py` does not list
yet, and `history` is optional. The label is "QEMU qtest" by itself.

### Show that it can fail

    if (qt_fault("other-day"))
        expected.day++;

`make check-qtest-faults` runs each case that has a `fault` line, first without
and then with each fault. It passes if a check fails only with the fault. A
crash, a timeout or the end of QEMU does not count. Change the data under test,
such as a bit on the medium or on the wire, not the outcome of `qt_check`. One
fault is built in: `no-interrupts` keeps all interrupts from the drivers. It
finds tests that pass thanks to a driver's fallback timer, and needs a check on
`qt_interrupts()` or on the virtual time an operation took.

## Clients

Tests use the drivers through the clients of the minikernel, with the API in
[`host/minikernel/mapper`](../minikernel/mapper).

| `client` | Header | Above |
|---|---|---|
| `net` | `mk_nic.h`, and `checks/nic.h` with ready-made checks | A NIC |
| `netctl` | Those, and `qt_nic.h` | The same with filter, address, reset, counters, disable and enable |
| `disk` and `input` | `checks/usb.h`, ready-made checks with a USB disk and keyboard | A USB host controller with `driver udi_usbd`, `udi_umass writable.txt`, `udi_uhid` and `udi_sd` |
| `disk` | `mk_block.h` | A block device: `udi_sdmmc`, or a SCSI host adapter or disk controller with `driver udi_sd` |
| `disk_cd` | `mk_block.h` | The same, and CDs with `driver udi_sr` |
| `blk` | `mk_block.h` | Disks with `driver udi_blkpart`, for partitions |
| `scsi`, `scsi_cd` | none | A SCSI host adapter, as in the minikernel |
| `serial` | `mk_serial.h` | A UART |
| `serials` | `qt_serial.h` | Up to 16 of them, such as all ports of a chip, with suspend and resume |
| `display` | `mk_display.h` | A display controller |
| `rawdisplay` | `qt_display.h` | The same with any request, several at a time, and events the client keeps |
| `input` | `mk_input.h` | A keyboard, mouse or tablet |
| `inputctl` | `qt_input.h` | The same with LEDs, batch flags, suspend, and a client that keeps the events |
| `audio` | `mk_audio.h` | A sound device |
| `mt` | `mtmap.h` of the minikernel group `viomultitouch` | A touch screen, or a keyboard for its LEDs |
| `rtc` | `mk_rtc.h` | A clock, with or without alarm |
| `rng` | `mk_rng.h` | `gio_type` "entropy" |
| `wdt` | `qt_wdt.h` | A `udi_x_wdt` watchdog |
| `mk_wdt` | `mk_wdt.h` | Up to four of them, with several requests at once, suspend and resume |
| `clk` | `qt_clk.h` | A clock and reset controller |
| `mmc` | `qt_mmc.h` | An SD/MMC slot, for single commands |
| `gio TYPE...` | `mk_gio.h` | Any `udi_gio` child |

`mk_ramdisk_op()` writes to every disk here, as all of them belong to the test.
QEMU does writes in the background. Call `qt_qemu_finish()` before you read
the image with `qt_load`.

Two more headers have ready-made checks for drivers with `client gio`:
[`checks/timer.h`](checks/timer.h) for timers, and [`checks/i2c.h`](checks/i2c.h) with two
boards for chips on an I²C bus. [`checks/clock.h`](checks/clock.h) is for a clock
with an alarm.

A new client is `mapper/NAME.txt` with its source in
[`host/qtest/mapper`](mapper).

A NIC test needs little more than this:

    nic_ready(mac);                     link up, address right
    nic_exchange("wire", mac, 0);       all sizes, filter, bursts
    nic_flood("wire", mac, 0);          more than the rings hold
    nic_unbind("sxiemac", "wire", mac); with frames in both directions

## Add a board

A board is a header in [`boards/`](boards) that describes the machine and the
devices as a device tree would. Extend an existing one with your device, or
put a description that only your test needs into its `test.c`.

    static const struct qt_device h3_emac = {
        .name = "emac", .compatible = { "allwinner,sun8i-h3-emac" },
        .regs = { { .base = 0x01c30000, .size = 0x10000 } }, .irqs = { QT_LINE(82) },
        .attrs = { QT_U32("plat_clock_frequency", 300000000) },
    };

    static const struct qt_board orangepi_pc = {
        .name = "orangepi-pc", .qemu = "arm", .machine = "orangepi-pc",
        .ram_base = 0x40000000, .ram_size = 1024 << 20,
        .intercept = { .path = "/machine/soc/gic" },
    };

Find the facts with QEMU itself:

    python3 -B host/qtest/run.py --qemu arm -M orangepi-pc
    (qemu) info qom-tree        paths of the devices
    (qemu) info mtree           addresses, and the start of RAM
    (qemu) info qtree           sysbus devices with their addresses

This is `qemu-system-arm` as the tests start it, with its monitor on the
terminal. Use it rather than an ordinary QEMU: machines leave out devices such
as CPU timers without a CPU, so the `N` in paths like
`/machine/unattached/device[N]` is not the same.

Interrupt numbers are in the board's source or device tree. Some machines
stop without a sound backend: add `-audiodev none,id=x`, or `-audio none`,
or for `q800` the machine option `audiodev=x`.

### Devices

`bus_type string platform`, `compatible`, `compatible1` and so on, the number and
sizes of the registers and of the interrupts are offered to the driver as
[`udi_x_platform.h`](../../udiref-2001-09-30/meta/platform) says. Add others in
`.attrs` with `QT_STRING`, `QT_U32`, `QT_BOOL` or `QT_BYTES`. Register set `N` is
`.regs[N]`, `16 + N` is the x86 port range `.ports[N]`. `.widths` is the sum of
the access sizes the device takes: some models abort QEMU on others, and a
driver's mistake becomes a clear failure. An access outside a range or a
mapping also fails.

If the model leaves out a part that the driver needs, such as a PHY, `.extra`
names a function that sees the accesses of the drivers to this register set and
may change what they read. [`smc91c111`](../../tests/qtest/smc91c111/phy.h) adds a
PHY like this. The README of the test must say what is not QEMU's.

### Byte order

* A driver declares the byte order of its device with `UDI_PIO_LITTLE_ENDIAN`
  or `UDI_PIO_BIG_ENDIAN` as always. Nothing else depends on the target.
* The host defines an access by the bytes it moves at increasing addresses.
  It converts from and to the target order that qtest uses. So a
  little-endian PCI device on a big-endian machine just works.
* `.swapped` is for a bus that reverses the bytes in each access, such as a
  little-endian device wired for a big-endian CPU. Use it only if the board
  is built like that. Do not use it to correct a driver.
* `qt_read(address, width, order)` takes the order of the register, and returns
  its value.
* Memory for DMA is plain bytes. A driver converts descriptor fields itself.

[`pci-hosts`](../../tests/qtest/pci-hosts/test.c) checks all widths and orders
on little- and big-endian machines.

### Interrupts

QEMU reports the lines of one device per process, `.intercept`:

* `{ .path = "/machine/soc/gic" }`: the inputs of the interrupt controller.
  Then `QT_LINE(n)` is its input `n`. On an Arm GIC that is the SPI number.
  Only inputs without a name can be intercepted.
* `{ .path = ".../uart0", .output = "sysbus-irq" }`: the interrupt outputs of
  one device, for other controllers. `QT_LINE(0)` is its first. Set it in the
  case, as each test wants another device. The outputs of a GPIO controller are
  usually called `"unnamed-gpio-out"`.

The run fails if the device does not have the line, which `info qom-tree` lists
as `unnamed-gpio-in[n]` or `sysbus-irq[n]`.

If neither works, or a test needs interrupts of several devices, name a
condition: `QT_PENDING(address, bits)` reads a 32-bit register, for example the
pending bits of the interrupt controller, and `QT_ASSERTED(function)` asks
the test. Reading must have no side effects. `QT_EDGE(n)` delivers every
rising edge of a line that only pulses.

As on real hardware, a handler that does not clear its interrupt runs again.
After many times at one instant the run fails with "never cleared".

### DMA

The process and QEMU map the same guest RAM. DMA memory comes from 16 MiB in
it, starting 16 MiB above `.ram_base`, or from `.dma_base` and `.dma_size`.
Choose these if RAM is small or a device has few address bits.
`.dma_offset` is what a bus address has more than a RAM address: 0xc0000000
on `raspi0`. The PCI bus has its own.

`-m` and RAM must match what the machine accepts. These machines of QEMU
8.2.2 ignore the shared RAM and need `.private_ram = true`: `sun4u`, `sun4v`,
`r2d`, `shix`, `or1k-sim`, or1k `virt`, `petalogix-ml605`,
`petalogix-s3adsp1800`, the Xtensa boards, `realview-*`, `z2`, `tosa` and the
other PXA2xx boards, `smdkc210`, `nuri`, most Cortex-M boards, the AVR and TriCore
boards and `10m50-ghrd`. The host stops with "is not shared" if you
forget it. The machines that need nothing report a `default-ram-id` in the
QMP command `query-machines`. If a device has a link of its own to the private RAM, as
the DMA engines of `ast1030-evb` do, also name that RAM's memory region in
`.ram_region`, by its path in `info qom-tree`.

Leave `.ram_size` 0 if no driver needs DMA memory. No driver tested here uses
`udi_dma_buf_map`, so this host's version of it is untested.

If the device sits behind an IOMMU, use its reset state if that passes
addresses through, or program it in `.setup`.

### Setup

`.setup` does what firmware would have done: enable clocks, release resets,
switch an IOMMU. Say so in the test's README. Do not do the driver's work.

## Add a PCI host bridge

With `.pci` set, the host scans the buses through the board's bridge, assigns
BARs, opens PCI-to-PCI bridges and offers each function on the PCI bus mapper
with the usual `pci_vendor_id` and other attributes. A test adds a card with
`-device` and does not describe it.

    static const struct qt_pci_host g3beige_pci = {
        .name = "grackle", .read = qt_pair_read, .write = qt_pair_write,
        .config = 0xfec00000, .data = 0xfee00000,
        .mem = { .cpu = 0x90000000, .bus = 0x90000000, .size = 0x40000000 },
        .io = { .cpu = 0xfe001000, .bus = 0x1000, .size = 0xf000 },
    };

| Accessor | Configuration space |
|---|---|
| `qt_ecam_*` | Memory-mapped, 4 KiB per function. Arm and RISC-V `virt` |
| `qt_linear_*` | Memory-mapped, 256 bytes per function. `sun4u` |
| `qt_pair_*` | A little-endian address and data register. `g3beige` |
| `qt_port_pair_*` | The same as x86 ports 0xcf8 and 0xcfc |

For another bridge write the two functions: `width` is 1, 2 or 4 and the value
is in host order. An absent function reads as all ones or zeroes, which must
have no other effect. `qt_read` and `qt_write` give them the byte order.

`.mem` and `.io` are windows from CPU to bus addresses. Do not start them at bus
address 0, which means "not assigned". `.line` turns a slot and pin into an
intercepted line. Without it the host polls the interrupt bit in the function's
PCI status register. This works for INTx on every bridge. MSI is not
available. On `sun4u` put cards on `bus=pciB`.

Any PCI model that a board's QEMU binary contains can go on any of these
boards. Devices like `sungem` (in `ppc`) and `sunhme` (in `sparc64`) need no new
board: `qemu-system-ppc -device help` lists them.

## Time

Time stands still while the drivers and the test run. When nothing is left to
do, the host waits until QEMU has finished its own work, such as disk I/O, and
then moves the clock in steps from 10 µs up to 1 ms, or `.max_step_us`, or to the next
UDI timer. The host looks at interrupts after each step, so one can be
late by a step, and the times a test measures are that exact. Never use `sleep`,
`time` or `rand` in a test.

An idle virtual second takes 0.1 to 0.5 real seconds, depending on the load of
the machine. With `.max_step_us = 1000000` it takes a millisecond: raise it for
long timeouts. Lower it to measure time exactly.

UDI timers tick every 10 µs. `-rtc base=2026-01-01T00:00:00,clock=vm` is the
default, so clocks do not depend on the date either.

A device that never pauses, such as an endless audio stream, can keep the main
loop busy. Give each wait a limit.

## If a test fails

`run.py` prints the failed checks and the end of the log. It keeps the run's directory with
`log.txt`, `guest-errors.log`, `qemu.log` and the images. `--keep` does so for a
passing run.

* Add `"-trace", "sun4u_*"` to `.args` for the model's trace events. They go
  to `guest-errors.log`, so the run then fails.
* The command line is the first line of the log.
* Under a debugger: `gdb --args build/qtest/tests/NAME/test CASE DIR`, with an
  existing empty directory. Set `QEMU_MODULE_DIR=build/qtest/accel` as an
  absolute path. QEMU waits as long as you do.
* A driver not bound: compare the attributes above with the `device` lines
  of its property file. The log lists the PCI functions and bindings.

## The accelerator

qtest needs `-accel qtest`, which moves the clock without a CPU. Debian and
Ubuntu build QEMU 8.2 with this feature and leave out the small module that
registers it. If it is missing, `run.py` compiles
[`accel/qtest_accel.c`](accel/qtest_accel.c), our own module with no QEMU code, for the
installed binary and passes it through `QEMU_MODULE_DIR`. The installed QEMU is
not changed and the model code is the distribution's. The class layouts
it relies on are those of QEMU 8.2, so another version without the
accelerator is refused. A QEMU that has it is used as it is, but then boards with
`.private_ram` do not work: laying shared memory over their RAM is a
feature of this module.

The tests use it with QEMU 8.2.2 on x86-64 for aarch64, alpha, arm, hppa, i386,
loongarch64, m68k, microblaze, microblazeel, mips, mips64, mips64el, or1k, ppc,
ppc64, riscv32, riscv64, sh4, sh4eb, sparc, sparc64, x86_64, xtensa and xtensaeb.

## Files

| | |
|---|---|
| `run.py` | Builds and runs the tests |
| `include/qtest.h` | The API for tests |
| `boards/`, `checks/`, `mapper/` | Shared descriptions, checks and clients |
| `osdep/osdep.c` | The environment's memory, timers and main loop |
| `osdep/physio.c` | Register access, DMA and interrupts of the environment |
| `osdep/bus.c` | Devices, PCI and injection |
| `osdep/qemu.c` | The QEMU process, qtest, QMP and links |
| `osdep/main.c` | One run, checks and files |
