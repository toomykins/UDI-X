# portcmp: compare a ported driver with its original

`portcmp` compiles a driver of another system, unmodified, against a small shim
of that system's kernel. It runs our UDI port of it in the
[qtest host](../qtest/README.md). Both get the same scripted device. Both write
a log of what they do to the device and what they tell their user. A difference
between the logs is a mistake in the port, a difference that is meant, or a
mistake in this tool.

    python3 -B host/portcmp/portcmp.py udi_ure               everything
    python3 -B host/portcmp/portcmp.py udi_ure --only "5c10 2 life"
                                                             some scenarios
    python3 -B host/portcmp/portcmp.py udi_ure --mutants     can it find mistakes?
    make check-portcmp                                       all ports

You need gcc with its sanitizers, gcov, binutils and Python 3 on x86-64 Linux.
No device and no QEMU. `-j N` limits the runs at a time, 4 by default.

**The originals are not in this tree.** `tests/portcmp/NAME/port.py` has their
address, revision and SHA-256. They are looked for in `../portcmp-originals`
beside the tree, or in `$PORTCMP_ORIGINALS`. `--fetch` downloads them. Without
them the comparison is skipped with exit status 77. An original under the GPL
stays outside this tree, and so does everything that is linked with it.

## What a result means

| Label | Meaning |
|---|---|
| ported | written from the original, not compared |
| matches the original | this comparison finds no difference that is not listed |
| matches a hardware recording | the same, against accesses recorded on a device |
| runs on hardware | the port itself ran on the device |

The first two do not say that a driver works. Both drivers can be wrong in the
same way, and the scripted device does only what its description says. What was
not run was not compared: the end of a run lists the lines of the original that
no scenario reached.

## What is compared

For each operation of the script, in this order of the log:

- every write to the device, its width, value and place in the order
- every read, by its address. Its value comes from the script, and is compared
  where it ends a poll
- waits: the port waits at least as long as the original, also in a poll that
  gives up, and at most twice as long and 20 ms
- the bytes of each transfer to the device, its time limit, aborts and
  CLEAR_HALT
- frames, link state, addresses and error counters that the user gets to see
- at the end, every register that was written

Also every `#define` of the register header and the table of device IDs. Devices
that only the original drives (`REFUSED`) must be refused without a write.

Repeated reads of one register are one poll, whatever their number. The time at
which something happens is not compared, only the waits.

### Drivers that only end in the same state

With `COMPARE = "states"` in `port.py` the order of accesses is not compared, for
a driver that is no straight port of its original. `states.py` then compares, by
name and value:

- at each `mark` of the script, every register that a driver has written so far.
  One that only one of them writes is a difference too
- each frame sent, taken apart by the port's `sent()`
- what the user was told, commands to the chip's processor, time limits, aborts
  and CLEAR_HALT
- which registers are touched while frames go in or out, or nothing happens

An entry of `INTENDED` then has a pattern for the `key` (such as `REG 1404`) and
for both values, and `must` as below. Where the port has an unsolved fault, an entry can have a `rank`
and what `to check` on the device. `--listed` prints them in that order.
[`udi_rt3070usb`](../../tests/portcmp/udi_rt3070usb/port.py) is the example. This
finds no wrong order and no missing wait.

`wlan.py` writes the scripts for wireless stations whose MAC layer is in
software. net80211 is not there: the script gives both drivers its states and
complete 802.11 frames. If the model of the adapter has `pc_usb_fate` and
`pc_usb_rate`, what the driver says about each frame sent and received is
checked against them.

## Differences that are meant

`INTENDED` in `port.py` lists them. Each has a `name`, a reason (`why`),
optionally the scenario and operation (`where`), and patterns for a run of log
lines of the `original`, the `ported` driver, or both.

- Both patterns: both must be there, or it is a difference.
- One pattern: what it matches is left out on that side.
- `to`: compare this instead of what matched. Text, or a function of the match.
- `must`: it is a difference if this one is not there.

An entry that applies nowhere is an error, so the list cannot go stale. Keep the
patterns narrow. Each one hides something.

## Scripts

`nic.py` writes the scripts, the same for every network driver: bind, link
changes, receive filter, sending and receiving one by one and many at once,
odd transfers, stop and start, unbind, unplug, failed transfers and registers
that are late or never ready. The port says for
which chips and speeds. All unknown registers have values from a seed, so a
write that loses bits shows. Seed 0 is all zeros.

To look at one, see `build/portcmp/NAME/runs/original/SCENARIO/script` and the
`log` beside it. `device.h` and `usb.h` describe the lines.

## Add a port

    tests/portcmp/NAME/
        port.py         the original, the chips, the device, what is meant
        original.c      which of the shim's hooks the original uses
        ported.c        includes the port, and says where in its tables it is
        registers.c     turns a transfer into a register access

[`udi_ure`](../../tests/portcmp/udi_ure/port.py) is the example. Then:

1. Run it with an empty `INTENDED`. Look at each difference and at both source
   lines. Correct the port, or add an entry with the reason.
2. Look at the lines that did not run, of the original and of the port. Add a
   scenario, or name the function in `NOT_PORTED`. Lines that ran only while
   nothing was compared (`note uncompared`) count as not run.
3. Fill `MUTANTS` with mistakes that are typical for this driver, best thought
   of by somebody else, and run `--mutants`. It first compares an unchanged copy, which must not differ.

What there is and what a port may need besides:

| Part | Now | For others |
|---|---|---|
| `device.c`, `portcmp.py` | log, registers, script, comparison | nothing |
| `usb.c`, `bus_usb.py`, `udi/usbdev.c` | USB | PCI: registers, interrupts and DMA memory |
| `openbsd/` | what USB network and wireless drivers of OpenBSD use | more of its kernel, or another system |
| `nic.py`, `*/nic.c` | network | disks, sound and others: operations and scenarios |
| `wlan.py`, `*/wlan.c`, `udi/wlanctl.*` | wireless stations, 2.4 GHz, legacy rates | access points, 802.11n and later |

A device that does more than answer, such as one that leads to other chips
through two registers, gets C code in `registers.c`: see `pc_device_access` in
`device.h` and `pc_usb_sent` in `usb.h`. `BUILD` names the file with the list of
sources if it is not `udiprops.txt`.

The replay of recordings (usbmon, mmiotrace) is not written.

## Limits

- One thread. Races between interrupts and other work are not found, and
  neither are missing locks.
- The original runs as a 64-bit little-endian process, like the port.
- Each operation has ended before the next one starts, except for frames sent or
  received at once. A failure in the middle of a stop, for example, is only
  followed until the next start.
- A wait in front of something that `INTENDED` leaves out is not compared, and
  neither is one before the first or after the last access of an operation.
- The order of accesses to the device and that of what the user is told are
  compared one by one, not with each other.
- The shim is written from what the kernel of the original does. It is not that
  kernel: where it is wrong, the original behaves as it never does. Features
  that the kernel's configuration switches on have to be on in the shim too.
- Frames of more than 1514 bytes (with a VLAN tag) are not sent: the client of
  the qtest host does not take them. Checksums done by the chip are not asked
  for.
- The PHYs of `udi_ure` have the IDs that OpenBSD's drivers look for. They are
  not read from a device.
