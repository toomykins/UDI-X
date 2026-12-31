# Drivers on seL4 with Microkit

`host/microkit` runs unmodified UDI drivers on [seL4](https://sel4.systems), each in a
protection domain (PD). A PD is an isolated process of
[Microkit](https://docs.sel4.systems/projects/microkit/), which builds such systems on
seL4. **This host is experimental**: it was tested only in QEMU, on the Arm `virt` board
with one CPU and two drivers, and [its isolation has gaps](#what-they-do-not-show), as a
wrong DMA address is not contained and any PD can program the timer.

| Group | Driver | What the client PD does |
|---|---|---|
| `pl011` | `udi_pl011` | Exchanges bytes with the host through the UART |
| `vioblk` | `udi_vioblk`, for two disks | Reads, writes and flushes with the block queue of sDDF |
| `restart` | Both, in two PDs | Uses the disk while its driver is stopped 100 times. Another client echoes bytes |

    export MICROKIT_SDK=/path/to/microkit-sdk-2.4.0
    make check-microkit             all tests, each with the debug and the release kernel
    make check-microkit-faults      show that they can fail (5 to 7 minutes)
    make check-microkit GROUP=vioblk
    python3 -B host/microkit/run.py --config release pl011      one run
    python3 -B host/microkit/run.py --seed 7 restart            choose the random numbers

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
BSD-2-Clause. The programs of the disk tests also contain code from three headers of the
seL4 Device Driver Framework (sDDF), under BSD-2-Clause. Follow these licences if you
give an image to others.

## How it works

| PD | Priority | What it has |
|---|---|---|
| `timer` | 200 | The interrupt of the CPU's physical timer. Every PD can program that timer, see below |
| `supervisor`, only in `restart` | 180 | The right to start `disk` again, and a copy of its variables |
| `uart`, or `disk` and `rodisk` | 150, in `restart` 160 for `uart` | The device's registers and interrupt, a heap, memory for DMA if the driver needs it, and the UDI environment with its platform bus, the driver and a client for it |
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
  system must not give that page to a client. The `restart` test has no such page.

## A driver that crashes

seL4 stops a PD that touches memory it does not have, and reports that to the PD's
parent. In the `restart` test the parent is [`supervisor.c`](supervisor.c), and it starts
the PD again. Microkit only sets the program counter for that, so the rest is ours:

| What | What happens to it |
|---|---|
| Variables | Before its first start changes anything, the PD sends a copy to the supervisor, and later it can only read that copy. A restart puts it back ([`osdep/restart.c`](osdep/restart.c)). Clearing them is not enough, because Microkit's tool has stored addresses in some |
| Stack | The supervisor also keeps the registers of the first start, with the stack pointer. The second stack is set up again |
| Heap | Set up again. What was in it is lost |
| Interrupts | Microkit's start acknowledges all of them, also one from before the fault |
| The device and its DMA | They go on until the driver resets the device. The restart uses the same memory again, so a driver must reset its device before it asks for DMA memory. [`virtio.c`](../../drivers/virtio/virtio.c) does. This must be checked for every other driver |
| Requests | The mapper keeps its positions in the queues, and a list of the requests that it took, in a region of its own. After the reset it answers what is in the list with `BLK_RESP_ERR_UNSPEC`. The client sends such a request again. Requests that still wait in the queue are not affected |

The mapper takes one request at a time, so the list never has more than one entry.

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

**restart.** The supervisor orders 100 stops, one after the other. The test prints the seed
of its random numbers. With the same seed the orders are the same, but not all that
happens, because the timing differs.

* A stop is a write to an address without memory, and seL4 stops the PD for it. The write
  is in `osdep/`, never in a driver. It comes at one of 13 places, the n-th time that the
  PD gets there: before or after a register access, in the allocator, around an interrupt,
  before a wait, or between two steps of the mapper's list. In 28 runs, 9 to 21 of the
  100 stops came before the driver had started its device again.
* Eight requests wait at the disk all the time. Each must get one answer, in order. Of
  about 800, some 60 come back with an error and are sent again.
* The client compares all that it reads. At the end the host compares every byte of the
  image with what it has computed itself.
* The host sends bytes to the UART during the whole test, and all must come back. The
  supervisor counts those that come back while the disk's driver is down.
* After 40 stops the host makes QEMU's disk slow. Now some DMA goes on after a stop: in
  28 runs, 10 to 20 of the resets found the disk with a read or a write open. The test
  reports this number and does not demand one.

The supervisor also measures the time from a fault until the next request is done. With
the fast disk the median of a run was 2 to 4 ms, and with the slow one, where a request
takes 20 ms, it was 19 to 39 ms. The longest times in 62 runs were 95 and 477 ms, so do
not take any of these as a limit. Before the 477 ms were over, the disk had a flush open,
and QEMU passes a flush on to the PC's own disk. In 28 of the runs it did not, and there
the longest time with the slow disk was 88 ms. If a second stop comes first, the time
counts from the first. **These are times of QEMU, which translates the code, on a busy
PC. They say nothing about a board.**

`make check-microkit-faults` breaks one thing at a time, 5 for `pl011`, 9 for `vioblk` and
7 for `restart`, such as a wrong interrupt number, a check left out of the mapper, or a
flush that the disk never gets. The tests must fail each time, and for the right reason.
For `restart` these are:

* The list of taken requests is not used: a request never gets an answer.
* A request that was answered gets a second answer.
* The variables, or the stack pointer, are not put back: the PD faults again.
* The device does not get the driver's reset: it goes on at its old place in the queue,
  which is in new memory now. The disk does not work again.
* One byte of the echo is lost, and one block of the disk is written that should not be.

## What they do not show

* **Real hardware.** QEMU's UART sends at once, so its FIFO is never full for long. Its
  DMA is always coherent, so a missing barrier would not show.
* **Isolation from a device.** Microkit has no IOMMU support on Arm. A wrong DMA address
  from a driver is not contained: the device can overwrite any memory, also that of the
  supervisor and of seL4. A restart does not repair that.
* **Isolation of a PD.** The tests do not try to break out of one. That a PD reaches only
  its own memory is seL4's claim, not our result. seL4's proofs do not cover this kernel
  yet: Microkit uses the MCS configuration, and its manual expects that proof for AArch64
  in 2027.
* **Isolation of the timer.** Microkit's kernels for this board let every PD program the
  CPU's physical timer, not only `timer`. We tried it: when the client of `pl011` switched
  the timer off, the driver's PD waited for ever. So a bad PD can stop the timers of all
  others.
* **Every kind of crash.** The stops come at 13 places and spoil nothing before the fault.
  A driver that first writes rubbish into its PD's own memory can also spoil the mapper's
  list or the client's data. One that hangs, or works wrongly without a fault, is not
  noticed. Only `udi_vioblk` was restarted. The supervisor is part of the test, and gives
  up after a fault that it did not order.
* **Data that a disk loses.** A reset does not make QEMU's disk forget what it has not
  flushed. If a real disk does, a client must write everything since its last flush again.
* **Several requests at the disk.** The driver gets one at a time from this mapper.
* **Older virtio.** The disks have the modern register layout only.
* **Other sDDF programs.** Our client uses sDDF's functions for the queues, but no
  component of sDDF has run with this mapper.
* **A client that attacks in other ways.** The disk test covers bad values, but not a
  client that sends notifications without end. The mapper for serial drivers stops if
  the positions in its rings are wrong, and no test covers that.
* **A PD that takes all of the CPU.** In `restart` the UART's PDs have a higher priority than
  the disk's. If the host sends without a pause, the disk stands still. So the test sends
  no faster than 115200 baud, with pauses. Microkit can limit the time of a PD, but we do
  not use that.
* **More than one CPU,** or other boards.

## Another driver

Add `groups/NAME/` with a `board.toml`, a `build.sh` and a `test.py`, and look at those
of `pl011`, or of `vioblk` if the driver needs DMA. The driver needs a device tree
binding. A device's registers are given to a PD in whole pages, so a PD can also reach
what else is in them.
