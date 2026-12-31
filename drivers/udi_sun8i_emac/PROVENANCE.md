# drivers/udi_sun8i_emac: provenance

| File | Origin | Licence |
|---|---|---|
| `sxiemac_hw.h` | Register and descriptor definitions from OpenBSD `sys/dev/fdt/if_dwxe.c` revision 1.26 (github.com/openbsd/src, master as of 2026-12-15), renamed (`DWXE_*` -> `SX_*`) and made C90 constants; the IEEE 802.3 clause 22 MII registers (public) | ISC (Mark Kettenis 2008, Patrick Wildt 2017), notice kept in the file |
| `sxiemac.c` | The hardware logic is ported from the same `if_dwxe.c`: `dwxe_up`/`dwxe_down`/`dwxe_reset`/`dwxe_stop_dma` (bring-up and quiesce order), `dwxe_mii_readreg`/`writereg` (MDIO), `dwxe_mii_statchg` (BASIC_CTL0 speed/duplex), `dwxe_iff` (frame filter, multicast hash: `bitrev32(~crc32_le) >> 26`), `dwxe_encap`/`dwxe_tx_proc`/`dwxe_rx_proc`/`dwxe_fill_rx_ring` (descriptor use), `dwxe_lladdr_read`/`write`, the MDC ratio from the bus clock (`dwxe_attach`), the syscon EMAC register bits (`dwxe_phy_setup_emac`, documented only).  Re-expressed as UDI register scripts; the UDI skeleton (script interpreter, engines, NIC channel and teardown handling) is this project's own, from `drivers/udi_atl1e` and `drivers/udi_em`.  New: the receive handback/restart rule (QEMU model behaviour), copy-in/copy-out bounce slots, `udi_dma_sync` bracketing, PHY scan, MAC fallback | ISC notice for the ported parts, BSD 2-clause (UDI-X port authors 2026) for the rest; both texts are in the file |
| `udiprops.txt`, `PROVENANCE.md` | new | BSD 2-clause |

Consulted, not copied: QEMU 8.2.2 `hw/net/allwinner-sun8i-emac.c` and
`hw/arm/allwinner-h3.c` (the test oracle's behaviour: which registers it
models, its descriptor handling).  No Linux code was used.

The R40's GMAC was added after comparing section 8.11 of the R40 User Manual
V1.0 with the register list here: the offsets are the same. Its boards have an
external gigabit PHY. The driver knows 10 and 100 Mbit/s only, so it withdraws
the PHY's offer of 1000 (clause 22 register 9). QEMU's PHY is a 10/100 one: the
test pretends that it is not and sees the write in QEMU's trace. No R40 hardware
has run the driver.

## Public test

`make check-qtest GROUP=sun8i-emac` runs this driver against the H3's and the R40's
model of QEMU 8.2.2.
Its [README](../../tests/qtest/sun8i-emac/README.md) lists the checks and what the model
leaves out.
