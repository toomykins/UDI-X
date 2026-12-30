# em-variants

QEMU's `e1000-82544gc`, `e1000-82545em` and `e1000e` (82574L) through
[`udi_em`](../../../../drivers/udi_em/PROVENANCE.md), on x86-64, RV64 and
AArch64. The older `em` group covers the plain `e1000` (82540EM).

Each NIC's cable is a Unix socket, and `drive.py` is at the other end. It
compares every byte that a NIC sends, and makes every frame that a NIC
receives. `make check-em-variants` boots six times.

The plain boot has all three NICs on one interrupt line. They exchange 200
frames each at the same time. Then they unbind one by one, while the others
keep working. The kernel calls every handler on a line, so this does not
show that the driver disowns its neighbours' interrupts.

`82544gc`, `82545em` and `e1000e` have that NIC alone. On x86-64 the last one
runs on the `q35` machine. `run.sh` checks the PCI, family and PHY IDs that
the driver logged. There are ten checks:

* The MAC address and the link.
* 328 frames of 14 to 1514 bytes to the host, faster than the ring empties.
* 328 frames of 60 to 1514 bytes from the host, in parts that fit the ring.
* 200 frames at once while the driver does not run. What arrives is intact
  and in order, and the device's missed-packet counter accounts for the rest.
  QEMU's e1000 models drop about 150 of them. Its e1000e drops none.
* Other unicast and multicast addresses and frames above 1518 bytes do not
  arrive. Broadcasts and a frame of 1518 bytes do.
* 64 exchanges in turn, with an interrupt for each, in less than 8 s. The
  driver's 500 ms timer alone needs about 32 s.
* Two exchanges with INTx disabled in the PCI command register, by the timer.
* The link goes down and up. Five frames wait in the driver meanwhile, and
  none is on the cable.
* Without bus mastering the transmitter stalls. The driver's watchdog resets
  the device once, and 100 frames each way follow.
* Unbind with 31 frames to send and more arriving. The driver frees its
  memory, and `drive.py` finds the receiver, transmitter and interrupts off.

`badmac` gives all three a group address, which no NIC may have. The driver
refuses each and leaves it switched off.

`corrupt` shows that the comparison can fail. The host changes one bit of a
frame. The guest must report exactly that byte.
