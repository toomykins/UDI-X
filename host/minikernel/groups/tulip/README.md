# tulip

Two DEC 21143 cards through the UDI reference driver
[`shrkudi`](../../../../udiref-2001-09-30/driver/shrkudi/PROVENANCE.md) and the
network mapper, on x86-64, RV64 and AArch64. They share an interrupt line. One
is on QEMU's user network. The other ends at `drive.py`, which makes every
frame it receives and compares every frame it sends.

`make check-group GROUP=tulip` boots twice. The first boot has 15 checks:

* Both cards bind with their own address and get a link.
* ARP and 14 pings of 60 to 1514 bytes are answered at the first attempt,
  with interrupts.
* Every length from 60 to 1514 goes both ways.
* Frames of 16 to 59 bytes go out. The real chip would pad them, QEMU's
  model does not. 42 bytes are delivered. 1515, 1519 and 2000 are dropped and
  counted, and the next frame arrives.
* Nothing takes frames until the receive ring is full. The first 48 arrive in
  order afterwards, and the overflow is counted.
* 608 frames of random length each way at the same time, in order.
* The receive filter: own address, one multicast group, all groups,
  promiscuous, the same after a reset, and back. 14 groups are filtered, 15
  open the filter. The card gets another station address and its own again.
  Two addresses that no station can have are refused. The driver reports the
  current and the factory address, whatever the size of the buffer.
* Five kinds of bad receive status, written into the ring before the driver
  sees the frame. Each frame is dropped and counted, and frames flow again.
* The transmitter is switched off behind the driver's back. The driver resets
  the card and returns all 48 transmit blocks.
* `UDI_NIC_HW_RESET` with frames queued. The link has the PHY's speed.
* Interface down and up six times without a leak, once without a pause.
* The driver is unloaded and loaded six times. A leak of one block per load
  would fail.
* One card's registers are moved away. Its bind is refused within two
  seconds, in three loads. If the environment keeps the driver for the other
  card, that one answers a ping. Then both cards work again.
* Unbind under load in both directions. The card is stopped and raises no
  interrupt while frames keep coming.
* The other card still answers a ping, then unbinds.

In the `corrupt` boot the host flips one bit in one frame. The guest must
report exactly that byte.

The model has no link loss and no errors on the wire, so nothing here tests
those paths. The driver's notes list them.

## Files of note

`nictest.c` and `wire.py` are the two halves of the tests that do not depend
on the card. The groups [`ne2k`](../ne2k/README.md) and
[`ne2k-isa`](../ne2k-isa/README.md) use them, too. `nicctl.c`
replaces the ordinary network mapper in these boots. It includes that mapper's
source unchanged and adds control requests, statistics, interface down and up,
and driver loading.

## Known leak

A bind that fails leaves up to 2.5 KB allocated: the environment's region, and
its list entry if the driver has a second one. Each load tries twice. The
region is marked for destruction while it runs, and `_udi_queue_callback_l()`
in `udi_imc.c` does not look at that mark afterwards. The test allows 5000
bytes per load. An environment that keeps the driver for the other card must
leave nothing behind. The driver's own memory would come on top.
