# udi_igb

A driver for the Intel 82576 Gigabit Ethernet controller with a copper port
(PCI ID 8086:10c9), which QEMU emulates as `igb`. It has only run on QEMU.

## Sources

The code is original. Its shape follows this project's
[`udi_em`](../udi_em/PROVENANCE.md): register scripts that a PIO trans list
interprets, and one DMA page with both rings. Both were written anew for this
driver.

Register and descriptor facts come from:

* FreeBSD's shared code for these chips, `sys/dev/e1000` at commit
  6f20030f51e890ae2bf653ec420bb57d91e2bcaa (BSD-3-Clause). Register offsets
  and bits, the reset, the semaphores in front of the PHY and the descriptor
  layout. No code was copied.
* QEMU 9.2's `hw/net/igb_core.c` (GPL) for what the model does. No code was
  copied. It showed that a queue interrupts only through a valid `IVAR` entry,
  also with INTx, and that a frame needs the link, `RCTL` and the queue's
  enable bit.

Intel's 82576 datasheet was not available for this work.

## Interface

A `udi_nic` driver for one Ethernet port at 10, 100 or 1000 Mb/s.

* One receive queue with 63 buffers and one transmit queue with 31 frames,
  both with advanced descriptors. Frames are copied. The largest has 1514
  bytes, or 1518 with a VLAN tag when received.
* The multicast table filters by a hash, so a client can receive groups that
  it did not ask for. Above 128 groups the driver receives all of them.
* `SET_CURR_MAC` changes the address until the client is unbound.
* Without a link, frames wait in the driver.

## Behaviour

* INTx only. The interrupt may be shared. A 500 ms timer also looks at the
  rings and the link, so the driver works slowly without interrupts.
* If no frame completes for three seconds while the link is up, the driver
  resets the chip. Frames on the ring are lost and counted as discards, frames
  behind them are sent.
* A reset stops the PHY's link. The driver starts autonegotiation again and
  keeps the settings that the PHY has from its NVM. If the firmware uses the
  PHY, the driver tries again every 500 ms.
* If the chip does not finish a reset at unbind, the driver does not free its
  DMA memory, as the chip may still write to it.

## Tests

`make check-igb`, `make check-igb-rv64` and `make check-igb-arm64` with QEMU
8.2.2 and `-device igb`. See the
[test](../../host/minikernel/groups/igb/README.md).

Some paths need a chip that misbehaves. They ran once on x86-64 with a changed
driver: a reset that never ends at bind and at unbind, one that fails once
before the NIC is enabled again, and a queue that does not start. The driver
also refused `-device igb,mac=53:54:00:1b:00:84`, a
multicast address.

## Limits

* No SR-IOV. The driver leaves the capability off, and it does not match the
  virtual functions (8086:10ca, QEMU's `igbvf`).
* No MSI, MSI-X, further queues, checksum or segmentation offloads, VLAN
  filter, jumbo frames, flow control, Wake-on-LAN or time stamps.
* Fibre, SerDes and SGMII ports have other PCI IDs and are not matched. A
  8086:10c9 that is not set up for its copper PHY is refused.
* The driver does not check the NVM's checksum. It only wants a valid Ethernet
  address from it.
* Written but never exercised: a filter change while the start script waits, a
  receive copy that outlasts a disable and an enable, a second client after the
  first is unbound, and descriptor reads on a processor that reorders them.
* Untested because QEMU does not model it: 10 and 100 Mb/s, half duplex, the
  second port, receive errors, a firmware that really competes for the PHY and
  the interrupt moderation of 50 µs. Real hardware is untested altogether.
