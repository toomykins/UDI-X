# Drop-in test groups

A directory here is one test boot, or a few variants of it. It names the
driver, the QEMU devices and the checks. The build, the launcher, the
Makefile, the driver list and the source archives all find it by itself. A
new driver with its test is therefore only new files. There are 110 groups: 98
run on x86-64, 65 on RV64 and 72 on AArch64.

A pass shows that a driver works with QEMU's model of the device, in this
kernel. It says nothing about real hardware. If a driver has run on a board, its
`PROVENANCE.md` says so. The new files are:

    drivers/udi_NAME/            the driver, udiprops.txt, PROVENANCE.md
    host/minikernel/groups/NAME/
        coverage                 what is tested where
        build.sh                 which code goes into the image
        test.c                   the guest's half of the test
        run.sh                   the QEMU devices and the launcher's checks
        drive.py                 optional: act on the running machine
        README.md                what is checked

[`edu`](edu/README.md) is a complete example. Copy both directories and
change the names in `udiprops.txt`, `coverage`, `build.sh`, `run.sh` and
`MK_GROUP` in `test.c`. `NAME` consists of at most 31 lower-case letters,
digits and `-`. By habit it is the driver without `udi_`. `make` stops if an
older group in `run-qemu.sh` has the name.

A few groups need a program on the host: `tpm-tis`, `tpm-crb` and `plat-tpm`
need `swtpm`, `uccid` and `virtio-crypto` need `openssl`. `hda-codecs` needs a
QEMU with D-Bus audio and `qxl` one with QXL.

## Run it

    make check-group GROUP=NAME          x86-64: the boot and its variants
    make check-group-rv64 GROUP=NAME
    make check-group-arm64 GROUP=NAME
    make check-group GROUP=NAME.VARIANT  one variant alone

These build an image with only this drop-in group and take seconds. The log
is `build/minikernel[-rv64|-arm64]/run-NAME/boot.log`, next to the disk
images and other files of the last run. Each run empties that directory
first. `make check` and `make check-NAME`,
or the same with `-rv64` or `-arm64`, use the full image with every group.

Tests can run at the same time in one worktree. Builds in the same build
directory take turns, and so do two runs of the same boot. Do not edit
sources that a running test is about to boot. `MK_OUT=/some/dir` selects
another build directory.

Two rules for branches that are merged later: leave shared documents
(`README.md`, `CHANGELOG.md`, `host/minikernel/README.md`) alone and do not
commit `DRIVERS.md`. Whoever merges runs `make inventory`. Until then
`make drivers` stops at the stale list, so run its parts:

    python3 -B tools/driver_matrix.py --check      may only say "stale"
    UDI_VARIANTS=1 sh tests/freestanding.sh x86_64 i686 arm64

## coverage

One field per line: a key, blanks, the value. `#` starts a comment.

    archs     x86_64 rv64 arm64
    variants  narrow
    targets   check-dma
    package   udi_edu
    category  Platform, serial and time
    history   QEMU factorials and DMA

| Key | Meaning |
|---|---|
| `archs` | Required. Where the group runs: some of `x86_64 rv64 arm64` |
| `variants` | More boots with the same image, run after the plain one |
| `variants-x86_64`, `variants-rv64`, `variants-arm64` | Further ones for one architecture alone |
| `targets` | More `make` targets to join, such as `check-usb`. `check-NAME` and `check` are automatic. The suffixes `-rv64` and `-arm64` are added |
| `package` | A driver this group really exercises. Repeat it, with the keys below, for each. The two in `ELSEWHERE` in `tools/driver_matrix.py`, `shrkudi` and `ne2000`, take none of these keys. A group that tests the kernel or a helper has none |
| `category` | Required for a driver that `tools/driver_matrix.py` does not list yet: one of its section titles, exactly |
| `history` | The "Earlier run" column in a few words. Ignored if the tool has one |
| `suite` | The public suite label. Leave it out: `archs` gives `QEMU × 3`, `QEMU x86-64` and so on, and another QEMU label is refused. For a test without an emulated device use one of the other labels in `SUITES` in the tool |

If several groups or the tool itself cover a package, the widest coverage is
listed. Only name packages whose behaviour is checked, not each one that
happens to be bound.

## build.sh

`host/minikernel/build.sh` sources it with `set -e`, in a subshell. It
declares what to build and runs no compiler itself.

    drv edu "$D/udi_edu/edu.c" -std=c90 -pedantic -Wextra -Dudi_init_info=edu_init_info
    module "$D/udi_edu/udiprops.txt:edu_init_info"
    gio_client edu
    guest test.c "-I$D/udi_edu"

| Helper | Effect |
|---|---|
| `drv NAME "SOURCES" FLAGS...` | A driver from one or more C files. Only the public UDI headers are on its path. It must export exactly one symbol `*_init_info`; the `-Dudi_init_info=` flag names it. Its other globals stay private |
| `module MANIFEST:SYMBOL` | Registers a manifest for this group. The path is absolute or relative to the group |
| `meta NAME [FLAGS]` | Builds and registers the draft metalanguage `udiref-2001-09-30/meta/NAME` (`udi_x_NAME.c`) |
| `mapper NAME [FLAGS]` | Builds and registers the shared client `mapper/NAMEmap_mk.c` with `mapper/NAME.txt` |
| `gio_client TYPE...` | The shared `udi_gio` client, for children whose `gio_type` attribute is one of `TYPE` |
| `guest "SOURCES" [FLAGS]` | The test code. Required. Repeat it for files that need other flags. Kernel, osdep, mapper and UDI headers are on the path, as is the group's directory. Only `*_init_info` symbols are visible to other groups |
| `cc1 NAME SOURCE FLAGS` | One object whose symbols everything can see. Needed for shared code only |

| Variable | Value |
|---|---|
| `D`, `T`, `R` | `drivers`, `udiref-2001-09-30`, the top of the tree |
| `G`, `GROUP` | This directory and its name |
| `HERE` | `host/minikernel` |
| `VIO` | `drivers/virtio`, for `drv x "$VIO/virtio.c $D/udi_x/x.c" ... -I$VIO` |
| `MK_ARCH` | Unset or `x86_64`, `rv64`, `arm64` |

* All objects share one name space. Two groups may declare the same object
  if they use the same recipe. It is then built once. Otherwise the build
  stops with both recipes. For another build of an existing driver pick a
  new `drv` name.
* `meta` and `mapper` do nothing if the ordinary image has the module. Two
  groups that ask for the same one share it. Both need the same flags. For a
  draft interface these are `-I$T/meta/NAME` for `mapper` and `guest`, and
  usually `-DUDI_X_..._VERSION` as in the metalanguage's header.
* To load an existing driver with another manifest, name the driver's
  existing symbol: `module "$D/udi_uart16550/other.txt:uart16550_init_info"`.
  No `drv` line is needed, as the driver is in the image. The group's module
  replaces the ordinary one with the same `shortname` in this boot.
* A client that only this group needs lives in its directory. Compile it with
  `guest xmap.c -std=c90 -Dudi_init_info=xmap_init_info` and register it with
  `module xmap.txt:xmap_init_info`. `mapper/rngmap_mk.c` is a short model.
* The compile flags must give no warnings: the build prints the number.
* Name directories as `$D/dir/...`, `$T/dir/...` and `$R/third_party/dir/...`, literally. The demo
  archive finds the needed sources by these names, by `meta` lines, by
  `package` lines and by the `source_files` of the manifests.

## Which modules a boot loads

A module registered here is loaded in this group's boots only. Older boots
and other groups never see it. A group's boot also gets the ordinary module
set, the table at the end of `build.sh`, with these exceptions:

* `udi_sd`, `bochsfb`, `udi_ata` and `scsimap_cd` are left out, because they
  take devices that other tests use or that every PC has. `.use` in
  `MK_GROUP` names those that this group wants.
* `.skip` names ordinary modules to leave out. A group with `udi_sd` in
  `.use` needs `scsimap` here, as both match SCSI disks.

Both are lists of manifest shortnames, separated by one blank. A name that is
not an ordinary driver or mapper stops the boot.

## test.c

    #include "group.h"

    static void test(void) { ... }
    MK_GROUP = { .name = "edu", .test = test };

`kernel/group.h` declares the following. `kernel/mk.h` has the kernel's
services, `osdep/mk_udi.h` those of the UDI host.

| Member of `MK_GROUP` | |
|---|---|
| `.name` | The directory name |
| `.test` | Runs once UDI has started and the devices are bound. Reports with `mk_pass` and `mk_fail` |
| `.setup` | Optional. Runs after the PCI scan and before UDI starts |
| `.use`, `.skip` | Optional module lists, see above |
| `.isa` | Optional. x86-64: devices at fixed addresses, see below |
| `.compatible` | Optional. RV64 and AArch64: devices from the device tree, see below |
| `.attrs` | Optional. String attributes for PCI functions and ISA devices, which a real host would take from the firmware's tables. A list of `{ vendor, device, name, value }`, ended by an empty entry. [`ipmi-ssif`](ipmi-ssif/README.md) describes the slaves of an SMBus controller |

| Function | |
|---|---|
| `mk_pass(fmt, ...)` | Prints `PASS: ...`, counts it and returns 1 |
| `mk_fail(fmt, ...)` | Prints `FAIL: ...`, counts it and returns 0 |
| `mk_variant()` | The variant's name, or `""` |
| `mk_option(name, buf, size)` | Copies the string that `run.sh` passed with `-fw_cfg name=opt/org.udi-x/NAME,string=...`. Returns its length, or -1 |
| `mk_host(request, reply, size)` | Prints `HOST: request` and waits up to 30 s for `drive.py` to answer with a line. `reply` may be 0. Returns 0 on failure, which is then reported already. Do not use it with `-icount` and `sleep=off`: the guest's clock then outruns the host |
| `mk_tell(request)` | Prints the same line but waits for nothing, so that UDI stands still while the host acts. `drive.py` must not answer |
| `mk_wait(ready, ms)` | Runs UDI until `ready()` is not 0, or for `ms` milliseconds. Returns the last value |
| `mk_udi_run(ms)`, `mk_udi_poll()` | Run UDI for a time, or for one pass |
| `mk_udi_work(ms)` | Like `mk_udi_run`, but for UDI to get something done that has no sign to wait for. On the virt boards the clock follows the host's and jumps when QEMU has not run for a while. A jump over the whole time leaves `mk_udi_run` one pass. This one counts the timer interrupts that the guest took. If there is a sign, use `mk_wait` |
| `mk_udi_report()` | Prints the bindings. Call it first: `bindings` in `run.sh` reads them |
| `mk_bound(driver)` | The number of bound instances, by `shortname` |
| `mk_load(name)` | Loads an unloaded driver or mapper again, as at the start, and returns the UDI status. An image can hold several modules of one name, one for each group: this takes the right one |
| `mk_unbind(driver, ms)` | Unbinds the first instance with its children. Returns 0 if there is none or it takes too long. `mk_unbind_start` and `mk_unbind_done` are the two halves |
| `mk_udi_heap_used()` | Heap in use, to look for leaks |
| `mk_pci_by_id(vendor, device, n)` | The nth such function: `bdf`, `irq`, `bar[]` |
| `mk_pci_read`, `mk_pci_write` | Configuration space, for instance to switch off INTx (bit 10 of the command register) as a fault |
| `mk_plat_by_compatible(string, n)` | The nth device from the device tree: `name`, `reg[]`, `irq[]` |
| `mk_plat_fb(fb, tree)`, `mk_boot_fb()` | A framebuffer as a device, and the one that the boot loader has described, see below |
| `mk_pages_reserve(pa, len)` | Keeps RAM out of the allocator that somebody else uses. 0 if a part is in use |
| `mk_irq_count(line)` | Interrupts taken on `irq` |
| `mk_mmio_map(pa, len)` | Device memory, for a check behind the driver's back |
| `mk_pattern(seed, i)` | Byte `i` of a test stream. The host can make the same one |
| `mk_idle_poll()` | Call it from `.setup` if `run.sh` uses `-icount` with `sleep=off`. AArch64 needs it to make time pass |

The kernel and UDI share one thread, so UDI only makes progress inside these
functions. Never spin without calling one of them, and give every wait a limit.

The `udi_gio` client in `mapper/mk_gio.h` serves drivers that have no other
interface. `mk_gio()` does one request and returns the driver's status.
`mk_gio_start()` and `mk_gio_done()` keep up to twelve in flight, and
`mk_gio_events()` counts event indications. It reports a driver that keeps
requests at unbind. The operations for I2C, SPI, GPIO, CAN, timers and others in
`drivers/common/*/*_gio.h` are drafts of this project and not part of UDI.
The other headers in `mapper/` serve block devices, NICs, input, serial ports,
sound, displays, random numbers, clocks and watchdogs.

`groups/common` holds test code that several groups share. `port_test.c` and
`port.py` test a serial port at any address. `isa-uart` shows how to use them.

## PC devices at fixed addresses

[`isa-uart`](isa-uart/README.md) is the example. A table declares the
devices, and an entry with vendor 0 ends it:

    static const mk_isa_dev_t isa[] = {
            { .vendor = MK_ISA_VENDOR, .device = 0x0501,
              .reg = { { 0x2F8, 8, 0 } }, .irq = { 3 } },
            { 0 }
    };
    MK_GROUP = { .name = "isa-uart", .test = test, .isa = isa };

| Member | |
|---|---|
| `.vendor`, `.device` | What the driver's `device` line matches. By habit `MK_ISA_VENDOR` (0x5043) and the number of the PnP ID: PNP0501 is 0x0501 |
| `.cls`, `.sub`, `.progif`, `.rev`, `.svid`, `.sid` | The other PCI attributes, if the driver looks at them |
| `.reg[]` | Up to six ranges: base, size, and 1 for memory or 0 for I/O ports. Range `n` is register set `n` in `udi_pio_map` |
| `.irq[]` | Up to four lines, edge-triggered. `interrupt_idx` selects one |
| `.dma` | A bit for each 8237 channel, such as `1 << 2` for the floppy |
| `.regcall` | 1: the port of `.reg[0]` takes arguments in the CPU's registers, see below |

UDI 1.01 has no binding for ISA. The bus bridge therefore presents these
devices with the attributes of a PCI function, as it always did for the
keyboard controller and the clock. A driver needs a `device` line with
`bus_type string pci` and the two IDs. `.setup` can also call
`mk_isa_add(&device)`, if the address depends on something.

The kernel refuses ports that it uses, an IRQ that a PCI function has, and
whatever another entry has. Memory has to be in 0xA0000 to 0xFFFFF or, like
that of a chip set or the ISA VGA, from 0xE0000000 up and in no PCI BAR. On a
board without PCI, such as `microvm`, that is from 0xC0000000 up. Look at the
`pci` lines of the log for free IRQs. QEMU's devices of the machine itself,
such as the keyboard controller, are in the kernel's own table (`mk_pc_devices`
in `kernel/pci.c`).

### ISA DMA

The System Bus Binding of UDI 1.01 excludes ISA DMA with the shared
controllers. Three things make it work here, without a change to an interface:

* The 8237 registers are one more register set, `ISADMA_REGSET`, of every
  device with `.dma`. Only its own channels are the driver's business.
* The driver allocates its buffer with ordinary DMA constraints: 24 address
  bits, one element, no 64 KiB boundary inside. The host honours them.
* The custom attributes `%isa_irq0` to `%isa_irq3` and `%isa_dma0` up give
  the lines and channels, as 32-bit numbers. A driver that programs them into
  its device, as for the Sound Blaster 16, declares and reads them.

[`isadma`](../../../drivers/common/isadma/isadma.h) is a helper with these
constraints and the lists that program, stop and read a channel. Add
`"$D/common/isadma/isadma.c"` to the driver's sources and
`-I$D/common/isadma` to its flags, and see `probe.c` in
[`isa-dma`](isa-dma/README.md), which moves data both ways. The register set
and the attributes are a convention of this host, not of UDI.

### Ports that use the CPU's registers

VMware's backdoor at port 0x5658, which QEMU's `vmport` copies, takes its
command in ECX and returns values in all the general registers. A UDI trans
list cannot express that: it knows only the port and the datum. For a device
with `.regcall` the host offers the registers EAX to EDI as one more register
set, `REGCALL_REGSET`, whose last register executes `in eax, dx` on the port
of `.reg[0]`. [`regcall.h`](../../../drivers/common/regcall/regcall.h) is the
contract and [`vmmouse`](vmmouse/README.md) an example. Like
`ISADMA_REGSET` this is a convention of this host, not of UDI.

## Devices in the device tree

QEMU describes the devices of the RV64 and AArch64 `virt` boards in a device
tree. A group names the `compatible` strings that it wants, separated by
blanks:

    MK_GROUP = { .name = "virtio-mmio", .test = test, .compatible = "virtio,mmio" };

Only these nodes appear on the platform bus, in the order of the tree, and
the log has a `plat` line for each, or one that says that there is none. All others stay unbound, and boots of
groups without `.compatible` do not load the bus at all. The driver binds
through [`udi_x_platform`](../../../udiref-2001-09-30/meta/platform/udi_x_platform.h)
with a line such as

    device 1 1 bus_type string platform compatible string arm,pl031

Register set `n` is entry `n` of the node's `reg`, and `interrupt_idx` counts
its `interrupts`. Clock rates, `dma-coherent` and other properties become
attributes as that header says. To see a tree, run QEMU with
`-M virt,dumpdtb=virt.dtb` and `dtc virt.dtb`.

* A node with `virtio,mmio` appears only if a device is in the slot, and has
  the attribute `virtio_device_id`. QEMU fills the slots from the last one,
  with `-device virtio-*-device`. They have the legacy layout unless
  `run.sh` passes `-global virtio-mmio.force-legacy=false`.
* Asking for something that the kernel uses, such as the interrupt
  controller, stops the boot.
* On AArch64 `run.sh` may set `MACHINE=$MACHINE,secure=on`. The kernel then
  runs in the secure world, at EL1, and the bus has the devices whose
  `secure-status` is `okay` too. See [`pl061`](pl061/README.md).
* The kernel looks for the tree where QEMU puts it for an ELF file without
  firmware: at the start of RAM on AArch64, in register `a1` on RV64.
* A driver that is not in the ordinary image needs `drv` and `module` lines
  as for PCI.
* Tests can find the interrupt line of a device in `irq[]`. Outside the
  platform bus, `mk_irq_route(id, edge)` gives a line for a number at the
  interrupt controller: GIC interrupts from 32, PLIC sources from 1.

The boards have one UART that the kernel can use for its log. For a test of
that UART, set `LOG=pci` in `run.sh`. The log then goes to a `pci-serial` card
in slot 31, which the PCI scan leaves out, and the board's UART is the first
`-serial` of `DEV`. See [`plat-pl011`](plat-pl011/README.md) and
[`plat-ns16550`](plat-ns16550/README.md). `drive.py` works in the same way.
Semihosting was no alternative, as reading from it stops the guest.

## A framebuffer that is there already

[`fwfb`](fwfb/README.md) is the example. `mk_plat_fb(&fb, 0)` in `.setup` puts a node with
`compatible` `simple-framebuffer` on the platform bus, on every architecture, and
`mk_plat_fb(0, tree)` takes the first such node of a device tree. A later call replaces the
description, and `mk_plat_fb(0, 0)` removes it. The bus sees a change when it is loaded again:
unload `plat_map`, call `mk_plat_fb`, then `mk_load("plat_map")`.

`mk_boot_fb()` is what the boot loader has said, or 0. QEMU's `-kernel` says nothing.

## Boots from firmware

`BOOT` in `run.sh` holds QEMU arguments that replace `-kernel`. `uefi_image.py` makes disks from which
OVMF, SeaBIOS or AAVMF start the kernel, for x86-64 by GRUB and for AArch64 by
`kernel/arm64/efi.c`. See `prepare()` in [`fwfb`](fwfb/run.sh).

An image for a machine without QEMU has no `fw_cfg`. With the words `group=NAME` and
`variant=NAME` on the kernel's command line the kernel asks for none. It then looks for no PCI
devices, waits only a second for a serial port, and halts at the end. `mk_write_too` can point to a
function that gets the log as well, for a screen. x86-64 only.

## run.sh

`run-group.sh` sources it. Set the devices, define `verify`, done.

    DEV="-device edu,dma_mask=0xffffffff"
    verify() {
      bindings udi_edu 1
      bindings giomap 1
      result 10
    }

| Set | |
|---|---|
| `DEV` | QEMU arguments, split at blanks |
| `DRIVE` | `drive.py`, to run that next to the guest |
| `GUEST_FAILS` | Failures the guest must report, for a negative variant. Default 0 |
| `LOG` | `pci` frees the UART of the RV64 and AArch64 boards, see above |
| `BOOT` | QEMU arguments instead of `-kernel`, for a boot from firmware |
| `SUCCESS` | QEMU's exit status after a good run. Only for a `drive.py` that ends QEMU with `quit`: 0 |
| `MK_TIMEOUT` | Seconds for the whole boot. Default and limit 120 |
| `prepare()` | Optional. Called before QEMU, for images |
| `verify()` | Required. Called after QEMU. It must call `result` |

| Given | |
|---|---|
| `RUN` | An own directory for images, sockets and output |
| `VARIANT` | Empty in the plain boot |
| `ARCH` | `x86_64`, `rv64` or `arm64` |
| `MACHINE` | QEMU's `-M`. The PCI bus is `pci.0` on x86-64, otherwise `pcie.0`. `run.sh` may set `MACHINE=q35` on x86-64. The bus is then `pcie.0` |
| `OPTIONS` | The launcher's other arguments for this machine |
| `G`, `HERE`, `OUT` | This directory, `host/minikernel`, the build directory |

| Helper | |
|---|---|
| `result N` | The guest reported `N` passes and `GUEST_FAILS` failures |
| `bindings NAME N` | `N` instances of the module `NAME` were bound |
| `want REGEX TEXT` | The log has such a line. `TEXT` completes "FAIL: no ..." |
| `reject REGEX TEXT` | It has none |
| `count REGEX N TEXT` | It has exactly `N` |
| `fail TEXT` | Any other failure |
| `disk TAG [SECTORS]` | Makes `$RUN/diskTAG.img`. Each sector holds its number and the tag, see `disk_image.py` |
| `pattern SEED BYTES` | Writes the `mk_pattern()` stream to standard output |
| `keep FILE`, `unchanged FILE` | Copy a file, later check that it is still the same |

The log is `$RUN/log`. The launcher itself checks QEMU's exit status, the
number of `FAIL` lines and that the guest ran this group and variant.

QEMU and `drive.py` run in `$RUN`. Name Unix sockets without a directory, as
in `path=wire`: the full path can exceed the limit of 107 bytes.

QEMU gets files in `$RUN` only, and `-netdev user` or sockets. It never gets
devices or files of the host.

## drive.py

    def drive(guest):
        guest.request("liveness (.*)")
        guest.require(guest.words(bar + 4) == [value], "liveness register")
        guest.passed("the liveness register holds the value")
        guest.answer()

It runs while the guest does, and an exception fails the test. After it
returns, the guest has 60 seconds to finish.

| | |
|---|---|
| `guest.wait_for(regex, timeout=60)` | The next console line that matches completely, as a match object. The time counts from the guest's last output. A `FAIL:` or `PANIC:` line before it raises |
| `guest.request(regex)` | The same for the text of an `mk_host()` call |
| `guest.answer(text="")` | Answers it. The guest waits until then |
| `guest.command(name, **args)` | A QMP command, such as `guest.command("device_add", driver="usb-mouse", id="m")`. Write `_` for `-` in argument names |
| `guest.event(name)` | Waits for a QMP event |
| `guest.monitor(line)` | A monitor command's text |
| `guest.words(addr, count=1)` | 32-bit words at a guest physical address, device registers included. The read has its usual side effects |
| `guest.memory(addr, size)` | Guest RAM as bytes |
| `guest.screendump(id, head=0)` | Width, height and RGB bytes of a display |
| `guest.connect(name)` | The Unix socket of a `-chardev socket,path=name,server=on,wait=off` |
| `guest.pattern(seed, start, count)` | Bytes of the `mk_pattern()` stream |
| `guest.require(ok, text)`, `guest.passed(text)` | Fail unless `ok`; print a `PASS: host:` line |
| `guest.run`, `guest.variant`, `guest.arch` | `$RUN` as a `Path`, the variant, QEMU's name of the architecture |

## A good test

* Prove the data path from outside the driver: compare an image, a capture,
  a register or guest memory, not only the driver's own answers.
* Include an error and an unbind, if possible with requests outstanding.
* Check that interrupts arrived. Drivers with a fallback timer look healthy
  without them.
* Show that the test can fail. A negative variant with `GUEST_FAILS` is best,
  as in `edu`. Otherwise break the driver or the expected value for a
  moment and see it fail.
* Run it three times in a row on each architecture.

## What the guests offer

* PCI devices on bus 0, with several functions. RV64 and AArch64 do not scan
  behind bridges. Only q35 and the virt boards have the extended
  configuration space. INTx only: slots share four lines there, two on x86-64
  for most devices.
* Memory BARs of 32 and 64 bits below 4 GiB, and I/O BARs. All BARs together
  have to fit into 1 GiB on RV64 and 750 MiB on AArch64. On x86-64, SeaBIOS
  assigns them.
* DMA buffers anywhere in 256 MiB of RAM. Address limits and boundaries in
  the DMA constraints are honoured. One CPU.
* fw_cfg on all three, which is how the launcher names the group. A group may
  give the device to a driver, as [`fwcfg`](fwcfg/README.md) does.
  `mk_option()` still uses it then, so call that only while the driver is idle.
* On x86-64, devices with fixed ports, ISA memory, IRQs and ISA DMA.
* On RV64 and AArch64, the devices in the device tree, with interrupts and
  DMA. The boards are `virt` only. For all others, the full source has a
  qtest host in `host/qtest`.
