# rtl8139

Two RTL8139 cards through
[`udi_rtl8139`](../../../../drivers/udi_rtl8139/PROVENANCE.md) and the network
mapper, on x86-64, RV64 and AArch64. They share an interrupt line. One is on
QEMU's user network. The other ends at `drive.py`, which makes every frame it
receives and compares every frame it sends.

`make check-group GROUP=rtl8139` boots three times. The first boot has 19
checks:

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
* While register scripts take 50 ms, the answer to a filter request comes when
  the chip has the filter, and the answer to `HW_RESET` after the restart.
* The transmitter is switched off behind the driver's back. The driver
  resets the card and returns all 16 transmit blocks.
* Five damaged receive headers, written into the ring before the driver sees
  the frame. None is delivered, and frames flow again.
* `HW_RESET` with frames queued.
* Interface down and up six times without a leak. Then down and up at once
  while the driver is reading the link.
* The driver is unloaded and loaded four times, then its client alone three
  times. The heap must return to the same size.
* The driver is loaded four times while one card's registers are moved away,
  and four times while that card has no interrupt line. The card is refused,
  and the other one answers a ping. Then the same with both cards: the load
  fails with the right status. From the second load on, the heap must
  return to the same size. Then both work again.
* Unbind under load in both directions. `drive.py` checks that the card is
  off while frames keep coming.
* The other card still answers a ping, then unbinds.

The driver prints its counters on unbind. `run.sh` requires that the ring
wrapped, that each fault was noticed the right number of times, and that the
card on the user network counted no errors.

In the `corrupt` boot the host flips one bit in one frame. The guest must
report exactly that byte.

The `deferred` boot repeats all checks of the first one, but each register
script of the driver runs a millisecond after it was started. In the ordinary
boot a script is over before the call that started it returns, a reset
included. That hides mistakes that a real chip would show.

## Files of note

`late.c` holds the driver's register scripts up. `build.sh` compiles the
driver with `udi_pio_trans` renamed for it.

`rtlnet.c` replaces the ordinary network mapper in these boots. It includes
that mapper's source unchanged and adds control requests, statistics,
interface down and up, and driver loading.

## Known leaks

This one is the environment's, and the test allows for no more than it. Each
new client of a card that stays bound gets a buffer path, which is freed only
with the card's node.
