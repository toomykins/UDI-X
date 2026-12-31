# ne2k

Two RTL8029 cards, `ne2k_pci` in QEMU, through the
[Acess2 NE2000 driver](../../../../third_party/acess2/PROVENANCE.md) and the
network mapper, on x86-64, RV64 and AArch64. They share an interrupt line. One
is on QEMU's user network. The other ends at `drive.py`, which makes every
frame it receives and compares every frame it sends.

`make check-group GROUP=ne2k` boots twice. The first boot has 15 checks:

* Both cards bind with their own address and report a link.
* ARP and 14 pings of 60 to 1514 bytes are answered at the first attempt,
  with interrupts.
* Every length from 60 to 1514 goes both ways.
* Frames of 16 to 59 bytes arrive padded with zeros. 42 and 1518 bytes are
  delivered. 1519 and 2000 are dropped and counted, and the next frame
  arrives.
* Nothing reads the receive ring until ten long frames fill it. They arrive in
  order afterwards. QEMU drops the rest without telling the card.
* 608 frames of random length each way at the same time, in order.
* The receive filter: own address, one multicast group, all groups,
  promiscuous, the same after a reset, and back. The guest reads the station
  address registers, as QEMU's model ignores them. Two addresses that no
  station can have are refused. The driver reports the current and the factory
  address, whatever the size of the buffer.
* Seven kinds of bad receive header, written into the card's memory before the
  driver sees the frame. Each frame is dropped and counted, and frames flow
  again, after a reset where the place in the ring is lost.
* The card's interrupts are masked behind the driver's back. Frames still
  arrive, by the driver's timer. The transmitter then seems to stand still,
  and the driver restarts the card.
* `UDI_NIC_HW_RESET` with frames queued.
* Interface down and up six times without a leak, once without a pause.
* The driver is unloaded and loaded six times. A leak of one block per load
  would fail.
* One card's registers are moved away. Its bind is refused within two
  seconds, in three loads. If the environment keeps the driver for the other
  card, that one answers a ping. Then both cards work again.
* Unbind under load in both directions. The card is stopped, its write
  position stands still and it raises no interrupt while frames keep coming.
* The other card still answers a ping, then unbinds.

In the `corrupt` boot the host flips one bit in one frame. The guest must
report exactly that byte.

The checks of the chip are in `chiptest.c`, which [`ne2k-isa`](../ne2k-isa/README.md)
shares. The tests that do not depend on the card are in
[`../tulip`](../tulip/README.md), as is the note about 5000 bytes that a failed
load leaves behind. The driver's notes list what QEMU's model cannot show.
