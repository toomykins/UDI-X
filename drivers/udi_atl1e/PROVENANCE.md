# Atheros L1E and L2E Ethernet

The driver targets AR8121, AR8113 and AR8114 controllers. The register
and descriptor section numbers in the sources refer to a hardware
description prepared separately for this driver.

The specification writer compared the Linux 6.17.8 `atl1e` and FreeBSD
`if_ale` drivers with a separate native implementation. The implementer
worked from register descriptions, DMA layouts, protocol notes and
answers to hardware questions. The specification and the independent
test model are external to this distribution.

The implementation used the UDI 1.01 headers and environment. The
[Acess2 NE2000 driver](../../third_party/acess2/PROVENANCE.md) provided
a reference for the UDI network binding sequence. See the accompanying
[Acess2 terms](../../third_party/acess2/COPYING).

Earlier tests exercised polled and interrupt-driven transmit and receive
against a separate device model. The [inventory](../../DRIVERS.md) records
the scope of the physical board report. The standalone build checks this
driver on two x86 targets. It does not include that model or verify the
full range of controller revisions.
