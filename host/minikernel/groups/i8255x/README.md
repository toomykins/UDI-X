# i8255x

Intel's PRO/100 family through
[`udi_i8255x`](../../../../drivers/udi_i8255x/PROVENANCE.md), on x86-64, RV64
and AArch64. `make check-i8255x` boots seven times.

## One controller on a wire

The plain boot (`i82559c`) and the variants `i82557b`, `i82551` and `i82801`
put the controller on a Unix socket. `drive.py` is the other station: it sees
the frames as they leave QEMU and sends the others. 13 checks:

* The address from the EEPROM, link, speed and duplex.
* 50 frames of 14 to 1514 bytes arrive at `drive.py` in order with every byte
  right, short ones padded with zeros, and nothing else arrives.
* 108 frames of 60 to 1514 bytes come in, three times around the ring. One of
  1518 bytes is refused and counted. There are interrupts, and not more
  of them than frames.
* Three single frames between rounds of the driver's timer cause one to three
  interrupts. This finds an event that stays unacknowledged.
* Seven frames to different destinations, with eight filter settings: normal,
  one multicast address, 80 of them, none, all multicast on and off,
  promiscuous on and off. The guest compares what got through.
* Another station address is used for sending and receiving, then the old one.
  A group address, a short one and an unknown command are refused.
* 100 frames while the guest takes none. The first ones arrive in order, the
  others are in the chip's counter, and their sum is 100.
* With INTx disabled in the PCI command register, frames still pass both ways.
* A reset on request.
* Without bus mastering a frame cannot be fetched. The driver times out twice,
  reports the link down, and recovers when bus mastering is back.
* The registers vanish (memory decoding off) and return: link down, link up,
  traffic.
* Four times disable and enable. A frame sent in between does not arrive, and
  the heap does not grow.
* Unbind while the chip hangs and 12 frames are outstanding. The memory comes
  back and none of the frames reaches the wire.

`nicctl.c` makes this possible. It is the minikernel's NIC client with the
control, statistics, disable and enable operations added, and replaces it in
this group.

## The family

`early` has the five 82557 and 82558 models, `late` the other eight, each on
its own user network. They share interrupt lines. Every one is identified by
its PCI IDs and revision, gets an ARP answer and two ICMP echoes (32 and 1400
bytes) from the gateway, and is unbound while the others still run.

## Can it fail?

In `corrupt`, `drive.py` flips one bit in a frame. The guest must report
exactly that byte, and nothing else may fail.

These changes to the driver, one at a time, made the plain boot fail: not
acknowledging the PHY event, padding with other bytes, no length limit, no
restart of the receive unit, an empty multicast list, no command timeout, and
interrupts left masked.
