# Drivers on seL4 with Microkit

`host/microkit` runs unmodified UDI drivers on [seL4](https://sel4.systems), each in a
protection domain (PD), which is seL4's isolated process.
[Microkit](https://docs.sel4.systems/projects/microkit/) builds such systems. This is
an experiment on QEMU's Arm `virt` board, with two drivers. It has not run on real
hardware.

| Group | Driver | What the client PD does |
|---|---|---|
| `pl011` | `udi_pl011` | Exchanges bytes with the host through the UART |
| `vioblk` | `udi_vioblk`, for two disks | Reads, writes and flushes with the block queue of sDDF |

    export MICROKIT_SDK=/path/to/microkit-sdk-2.4.0
    make check-microkit             both tests, each with the debug and the release kernel
    make check-microkit-faults      show that they can fail (about 4 minutes)
    make check-microkit GROUP=vioblk
    python3 -B host/microkit/run.py --config release pl011      one run

Everything goes to `build/microkit/`: the image, what each PD said (`*.log`), and
Microkit's description of the system (`report.txt`). No other make target needs the SDK.

## The SDK

You need x86-64 Linux, Python 3.11 or later, `gcc-aarch64-linux-gnu`,
`qemu-system-aarch64`, and the Microkit SDK 2.4.0, because Microkit's interface changes
between versions. The SDK is not part of UDI-X. Keep it outside the source tree. Get
`microkit-sdk-2.4.0-linux-x86-64.tar.gz` and its `.asc` file (73 MB, 311 MB unpacked)
from [the release page](https://github.com/seL4/microkit/releases/tag/2.4.0). Its
SHA-256 is

    10bc305713965a01e52b6c7567cea4952b0cc4dde4befa2e6e72b8dce2715f6b

The release page also names the key that signed it. `gpg --verify` on the `.asc` file
checks that.

An image contains seL4, which is under GPL-2.0, and parts of Microkit, which is under
BSD-2-Clause. The programs of the disk test also contain code from three headers of the
seL4 Device Driver Framework (sDDF), under BSD-2-Clause. Follow these licences if you
give an image to others.

## How it works

| PD | Priority | What it has |
|---|---|---|
| `timer` | 200 | The CPU's physical timer |
| `uart`, or `disk` and `rodisk` | 150 | The device's registers and interrupt, a heap, memory for DMA if the driver needs it, and the UDI environment with its platform bus, the driver and a client for it |
| `client` | 100 | Memory that it shares with the drivers' PDs, and no device |

* `groups/NAME/board.toml` lists the PDs. `tools/gen_microkit.py` makes the system
  description from it, and for each driver's PD a device tree with only its own device.
  The platform bus finds the device there, as it does on other hosts.
* A PD gets no notification or interrupt before it returns to Microkit, but the UDI
  environment waits in the middle of a call. So it has a second stack, and a wait
  switches back to Microkit's loop ([`osdep/loop.c`](osdep/loop.c)).
* Microkit has no timers. [`timer.c`](timer.c) wakes a PD at the time that it asks for.
* [`osdep/`](osdep/) is the environment's interface to the system.
* DMA uses the allocator of the Linux host
  ([`lvx_dma.c`](../../udiref-2001-09-30/env/linux-vfio/lvx_dma.c)) on one contiguous
  region, which is mapped uncached.
* The debug kernel prints on the board's only UART, and the release kernel prints
  nothing. So each PD writes its messages to a region of memory, and `run.py` reads them
  through QEMU's monitor.

[`mapper/port.c`](mapper/port.c) moves bytes between shared memory and a serial driver.
[`mapper/blk_sddf.c`](mapper/blk_sddf.c) is for disks:

* It serves one client with the queues of [sDDF](../../third_party/sddf/PROVENANCE.md),
  and turns the requests into SCSI commands. In sDDF's terms it is the driver and the
  virtualiser in one: it checks the client's offsets and copies the data, and the device
  never gets an address from the client.
* It keeps its own positions in the queues, reads each field of a request once, and
  checks its copy. While a position of the client is impossible, it takes nothing.
* It carries out one request at a time, in pieces of 64 KiB. The others wait in sDDF's
  queue.
* It builds `smap_disk.c` with two options that are meant for tests: every disk can be
  written, unless the driver refuses, and the mapper can send SCSI commands of its own. It
  needs the second one to ask for the serial number and whether the disk is read-only.
* A page with commands for the test lets the client unbind and bind the driver. A real
  system must not give that page to a client.

## What the tests show

**pl011.** In each of two rounds, with the driver unbound and bound again between them:

* 3161 bytes go each way, in pieces from 1 to 2048 bytes. The client PD compares what
  the host sent, and the host what the client sent.
* The UART's interrupts are counted, and there must be enough for that many bytes. The
  total must be what QEMU's interrupt controller counted.
* A break of 100 ms does not end early.
* The driver is unbound while requests are outstanding. All come back, and the
  wire has only the first bytes. The heap is as large after each unbind.

After that the driver is unbound during a break. Here a wait inside `env/common` must
give the CPU back until the timer PD ends it. At the end the UART's interrupts are off.

**vioblk.** The host makes a writable image of 2 MiB and a read-only one of 1 MiB:

* The client sends 384 reads, writes, flushes and barriers, eight waiting at a time. It
  compares all that it reads. At the end it reads the whole disk back.
* It sends 1684 bad requests: blocks and offsets outside the disk and the data region,
  sums that overflow 64 bits, a count of 0, unknown types. Each must be refused.
* It sets its queue positions to impossible values, overwrites the driver's own
  position, changes a request that was already checked, and fills both queues with
  rubbish 200 times. The disk must work after that, with the same heap in use.
* A write to the read-only disk reaches the driver, which refuses it.
* The driver is unbound twice with eight writes open. All are answered: the 16 blocks
  that the device had are reported as written, and no others. The other disk still works.
* The host compares every byte of both images. QEMU's counts of blocks read and written,
  flushes and interrupts must be the client's. The unbound disk must be reset.

`make check-microkit-faults` breaks one thing at a time, 5 for `pl011` and 9 for
`vioblk`, such as a wrong interrupt number, a check left out of the mapper, or a flush
that the disk never gets. The tests must fail each time, and for the right reason.

## What they do not show

* **Real hardware.** QEMU's UART sends at once, so its FIFO is never full for long. Its
  DMA is always coherent, so a missing barrier would not show.
* **Isolation from a device.** Microkit has no IOMMU support on Arm. A wrong DMA address
  from a driver could still overwrite any memory.
* **A driver that crashes.** Nobody restarts a PD here. Nor does the test try to break
  out of one: that a PD reaches only its own memory is seL4's claim, not our result.
* **Several requests at the disk.** The driver gets one at a time from this mapper.
* **Older virtio.** The disks have the modern register layout only.
* **Other sDDF programs.** Our client uses sDDF's functions for the queues, but no
  component of sDDF has run with this mapper.
* **A client that attacks in other ways.** The disk test covers bad values, but not a
  client that sends notifications without end. The mapper for serial drivers stops if
  the positions in its rings are wrong, and no test covers that.
* **More than one CPU,** or other boards.

## Another driver

Add `groups/NAME/` with a `board.toml`, a `build.sh` and a `test.py`, and look at those
of `pl011`, or of `vioblk` if the driver needs DMA. The driver needs a device tree
binding. A device's registers are given to a PD in whole pages, so a PD can also reach
what else is in them.
