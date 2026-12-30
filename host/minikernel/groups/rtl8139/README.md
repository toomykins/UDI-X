# rtl8139

Two RTL8139 cards through
[`udi_rtl8139`](../../../../drivers/udi_rtl8139/PROVENANCE.md) and the network
mapper, on x86-64, RV64 and AArch64. They share an interrupt line. One is on
QEMU's user network. The other ends at `drive.py`, which makes every frame it
receives and compares every frame it sends.

`make check-group GROUP=rtl8139` boots twice. The first boot has 16 checks:

* Both cards bind with their own address and get a link.
* ARP and 14 pings of 60 to 1514 bytes are answered at the first attempt,
  with interrupts.
* Every length from 60 to 1514 goes both ways.
* Frames of 16 to 59 bytes arrive padded with zeros. 1518 bytes are
  delivered, 1519 and 9000 are dropped and counted, and the next frame
  arrives.
* The client takes nothing until the receive ring is full. All 64 frames
  arrive in order afterwards.
* 600 frames of random length each way at the same time, in order.
* The receive filter: own address, broadcast, one multicast group, all
  groups, promiscuous, and back.
* Link loss by `set_link`. Five frames sent meanwhile arrive after it.
* Frames move by the driver's timer while INTx is disabled.
* The transmitter is switched off behind the driver's back. The driver
  resets the card and returns all 16 transmit blocks.
* Five damaged receive headers, written into the ring before the driver sees
  the frame. None is delivered, and frames flow again.
* `HW_RESET` with frames queued.
* Interface down and up six times without a leak.
* The driver is unloaded and loaded while one card's registers are moved
  away. That card is refused, three times. Then both work again.
* Unbind under load in both directions. `drive.py` checks that the card is
  off while frames keep coming.
* The other card still answers a ping, then unbinds.

The driver prints its counters on unbind. `run.sh` requires that the ring
wrapped, that each fault was noticed the right number of times, and that the
card on the user network counted no errors.

In the `corrupt` boot the host flips one bit in one frame. The guest must
report exactly that byte.

## Files of note

`rtlnet.c` replaces the ordinary network mapper in these boots. It includes
that mapper's source unchanged and adds control requests, statistics,
interface down and up, and driver loading.

## Known leak

Each failed bind leaves 2.2 KB allocated. It is the driver's region: the
environment marks it for destruction while it runs, and
`_udi_queue_callback_l()` in `udi_imc.c` does not look at that mark
afterwards, as the other places do that run a region. The test allows for
exactly these regions.
