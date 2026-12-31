# fec

[`udi_fec`](../../../drivers/udi_fec/PROVENANCE.md) on five boards, with the test at
the other end of the wire. It uses the common NIC checks in
[`checks/nic.h`](../../../host/qtest/checks/nic.h).

    make check-qtest GROUP=fec

| Case | Machine | Controller |
|---|---|---|
| `sabrelite` | `sabrelite` | ENET of the i.MX6 |
| `imx6ul-enet1`, `imx6ul-enet2` | `mcimx6ul-evk` | both ENETs of the i.MX6UL, the first with a fixed link |
| `imx7-enet1`, `imx7-enet2` | `mcimx7d-sabre` | both ENETs of the i.MX7, the second with a fixed link |
| `imx25` | `imx25-pdk` | FEC of the i.MX25 |
| `mcf5208` | `mcf5208evb` | big-endian FEC of the ColdFire, three interrupt lines |
| `no-firmware` | `imx25-pdk` | no station address, unknown clock, fixed 10 Mbit/s, RMII set by firmware only, a second bind |

All cases but the last:

* Frames of 60 to 1514 bytes and shorter ones, a broadcast, and 400 frames each
  way in bursts arrive unchanged. Interrupts arrive.
* 1518 bytes are received. Seven lengths from 1519 to 9000 are dropped, and the
  next frame arrives each time.
* After a bus error, and after the controller was switched off behind its back,
  the driver starts it again and frames pass. On the ColdFire also after an
  underrun. The errors are injected into a register read.
* Unbind with frames waiting leaves the controller off.

Some cases:

* `sabrelite`, `imx25`, `mcf5208`: a flood, a management frame that never ends, a
  bind that fails as the reset never ends, and a new bind after that.
* `sabrelite`, `imx25`, `imx6ul-enet2`, `imx7-enet1`: the link goes down and up, and
  a frame waits for it.
* `imx7-enet1`: the PHY changes to half duplex.
* `imx7-enet1`: starts with the shift of received frames that Linux leaves switched on.

`make check-qtest-faults GROUP=fec` changes a bit on the wire in each direction,
withholds the interrupts, sends legal frames where long ones are expected, and
expects another address. Each run must fail.

What QEMU 8.2.2 does not allow to check:

* No model has an address filter.
* `imx.fec` and `mcf-fec` end QEMU on a frame whose checksum is split over two
  descriptors (1533 to 1535 bytes here). `mcf-fec` receives nothing more after one
  that exactly fills a descriptor (1532). The test does not send these lengths.
* `mcf-fec` has no way to take the link down.
* During the flood the i.MX models log "Unexpected packet", because QEMU offers
  frames to a full ring. `sabrelite` and `imx25` therefore run without the check for
  guest errors. The other cases have it.
