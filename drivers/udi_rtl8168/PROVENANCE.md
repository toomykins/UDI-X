# drivers/udi_rtl8168: provenance

| What | Source | Licence |
|---|---|---|
| Register offsets and bits, descriptor layout (`rtl8168_hw.h`) | OpenBSD `sys/dev/ic/rtl81x9reg.h` (rev 1.105, 2024/05/13) | facts; our text is BSD 2-clause |
| Init and stop order (`re_init`, `re_stop`, `re_reset`): RXDV gate, STOPREQ, TX queue-empty poll, ring address and RMS/MTPS/CPLUS writes, EECMD 0xC0 window for IDR writes, MAR byte order on PCIe parts, multicast hash (big-endian CRC32 >> 26) | OpenBSD `sys/dev/ic/re.c` (rev 1.224) | BSD licence, Copyright (c) 1997, 1998-2003 Bill Paul; OpenBSD authors |
| Revision table (HWREV values for 8168G, GU, EP, H, FP) and the per-revision flags kept | same `re.c` / `rtl81x9reg.h` | facts |
| PHY register use (BMCR, ANAR, GTCR, PHY page select 0x1F) | IEEE 802.3 clause 22 + the same re(4) files | facts |
| Register-script interpreter (`vm_list`), UDI bind/NIC skeleton | this project's `drivers/udi_em` (from `drivers/udi_atl1e`) | BSD 2-clause (ours) |

OpenBSD tree: `https://github.com/openbsd/src`, `sys/dev/ic/re.c` and
`sys/dev/ic/rtl81x9reg.h`, read 2026-12-15.  No code was copied; the
sequences were rewritten as this driver's register scripts.

**Not used:** Linux `r8169` source (never read), Realtek's `r8168`
vendor driver, and any PHY firmware or "PHY parameter" patch tables.

The re(4) files carry Bill Paul's four-clause BSD licence, which has an
advertising clause ("This product includes software developed by Bill
Paul").  We copied facts, not expression, so that licence does not bind
this driver.  We name the source anyway: if a later change does copy
text from those files, that file must carry the notice verbatim, taken
from the files above and not retyped.
