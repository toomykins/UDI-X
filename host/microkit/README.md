# Drivers on seL4 with Microkit

`host/microkit` runs an unmodified UDI driver on [seL4](https://sel4.systems) in a
protection domain (PD), which is seL4's isolated process.
[Microkit](https://docs.sel4.systems/projects/microkit/) builds such systems. This is
an experiment with one driver, `udi_pl011`, on QEMU's Arm `virt` board. It has not run
on real hardware.

    export MICROKIT_SDK=/path/to/microkit-sdk-2.4.0
    make check-microkit             the test, with the debug and the release kernel
    make check-microkit-faults      show that it can fail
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
BSD-2-Clause. Follow their licences if you give an image to others.

## How it works

| PD | Priority | What it has |
|---|---|---|
| `timer` | 200 | The CPU's physical timer |
| `uart` | 150 | The UART's registers and interrupt, a heap, and the UDI environment with its platform bus, `udi_pl011` and a client for it |
| `client` | 100 | Memory that it shares with `uart`, and no device |

* `groups/pl011/board.toml` lists the PDs. `tools/gen_microkit.py` makes the system
  description from it, and a device tree with only the PD's own device. The platform
  bus finds the UART there, as it does on other hosts.
* A PD gets no notification or interrupt before it returns to Microkit, but the UDI
  environment waits in the middle of a call. So it has a second stack, and a wait
  switches back to Microkit's loop ([`osdep/loop.c`](osdep/loop.c)).
* Microkit has no timers. [`timer.c`](timer.c) wakes a PD at the time that it asks for.
* [`osdep/`](osdep/) is the environment's interface to the system.
  [`mapper/port.c`](mapper/port.c) moves bytes between the shared memory and the driver.
* The debug kernel prints on the driver's UART, and the release kernel prints nothing.
  So each PD writes its messages to a region of memory, and `run.py` reads them through
  QEMU's monitor.

## What the test shows

In each of two rounds, with the driver unbound and bound again between them:

* 3161 bytes go each way, in pieces from 1 to 2048 bytes. The client PD compares what
  the host sent, and the host what the client sent.
* The UART's interrupts are counted, and there must be enough for that many bytes. The
  total must be what QEMU's interrupt controller counted.
* A break of 100 ms does not end early.
* The driver is unbound while requests are outstanding. All come back, and the
  wire has only the first bytes. The heap is as large after each unbind.

After that the driver is unbound during a break. Here a wait inside `env/common` must
give the CPU back until the timer PD ends it. At the end the UART's interrupts are off.

`make check-microkit-faults` breaks one thing at a time: a bit on the way out, a bit on
the way in, the interrupt's number, the timer, and an unbind with nothing to send. The
test must fail each time, and for the right reason.

## What it does not show

* **Real hardware.** QEMU's UART sends at once, so its FIFO is never full for long.
* **DMA.** [`osdep/udi_osdep.h`](osdep/udi_osdep.h) stops a driver that asks for it.
* **A driver that crashes.** Nobody restarts a PD here. Nor does the test try to break
  out of one: that a PD reaches only its own memory is seL4's claim, not our result.
* **More than one CPU,** or other boards.
* **A client that attacks.** The driver's PD checks the positions in the rings, and
  stops if they are wrong. No test covers that.

## Another driver

Add `groups/NAME/` with a `board.toml`, a `build.sh` and a `test.py`, and look at those
of `pl011`. The driver needs a device tree binding, and must do without DMA. A device's
registers are given to a PD in whole pages, so a PD can also reach what else is in them.
