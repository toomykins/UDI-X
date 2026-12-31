# sun8i-emac

[`udi_sun8i_emac`](../../../drivers/udi_sun8i_emac/PROVENANCE.md) on `orangepi-pc`
(case `ethernet`) and as the R40's GMAC on `bpim2u` (`r40`), with the test at the
other end of the wire. It uses the common NIC checks in
[`checks/nic.h`](../../../host/qtest/checks/nic.h).

    make check-qtest GROUP=sun8i-emac

* The link comes up and the station address is that of the device.
* 23 frame sizes from 60 to 1514 bytes, and two shorter ones, pass and are
  compared byte by byte. So does a broadcast, and 400 frames each way in
  bursts that go round the rings many times.
* Of 600 frames that nobody takes, some are lost. The others arrive whole and in
  order, and the next ones pass.
* Unbind with frames waiting in both directions stops the receiver and the
  transmitter.
* On `bpim2u`, a PHY that claims to do 1000 Mbit/s (replaced in the driver's reads)
  is told not to offer it before it negotiates. The driver does 10 and 100.

`make check-qtest-faults GROUP=sun8i-emac` changes a bit on the wire in each direction,
and withholds the interrupts. Each run must fail.

QEMU 8.2.2 reports received frames below 64 bytes as 64 and has no address filter.
The test allows the first and leaves out the check of the second. The PHY always has
a 100 Mbit/s link.
