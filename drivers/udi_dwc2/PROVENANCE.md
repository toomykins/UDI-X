# udi_dwc2 provenance

| File | Origin | Licence |
|---|---|---|
| `dwc2_hw.h` | OpenBSD `sys/dev/usb/dwc2/dwc2_hw.h` rev 1.5 (2023/08/15), itself NetBSD's copy of the Synopsys/Linux `hw.h` | Synopsys dual licence: BSD 3-clause **or** GPL-2. Used and redistributed here **under the BSD 3-clause terms**; the header keeps its notice. One change: `struct dwc2_dma_desc` (descriptor DMA, not used) is removed because it needs `u32`/`__packed`. |
| `dwc2.c` | Written for this tree | BSD 2-clause (UDI-X port authors) |
| `udiprops.txt` | Written for this tree | BSD 2-clause |

`dwc2.c`:

- **Ported (as logic, not text) from OpenBSD's dwc2 HCD** (`dwc2_hcd.c`,
  `dwc2_hcdintr.c`, `dwc2_core.c`; the same Synopsys dual BSD/GPL
  licence, used under BSD terms). Taken over:
  - the core bring-up order: soft reset, AHB idle, forced host mode, PHY
    width from GHWCFG4, FIFO sizes (the bcm2835 values 774/256/512), FIFO
    flushes, HCFG FS/LS clock select;
  - HCCHAR/HCSPLT/HCTSIZ programming (`dwc2_hc_init`, `dwc2_hc_start_transfer`);
  - the DMA-mode channel-halt decision order (`dwc2_hc_chhltd_intr_dma`):
    XferCompl, STALL, XactErr, Babble, FrmOvrun, NYET, NAK, ACK, else
    "incomplete periodic";
  - the bytes-moved rule (`dwc2_get_actual_xfer_length`);
  - three XactErr tries;
  - the split start/complete sequencing (SSPLIT ACK leads to CSPLIT, NYET
    retries the CSPLIT, NAK restarts the split);
  - the odd/even frame bit for periodic channels.
- **Not ported**:
  - OpenBSD's queue-head / microframe scheduler; a per-endpoint queue
    plus a free-channel pool replaces it;
  - slave mode and descriptor DMA;
  - isochronous transfers;
  - the FIQ.
- **The UDI skeleton** comes from this tree's `udi_xhci` / `udi_uhci`
  (BSD-2, same authors): the register-script interpreter (three opcodes
  added: RCLR, ENCH, HALT), bind/unbind, and the udi_usbhc provider side.
- **No Linux code** was used.

QEMU's `hw/usb/hcd-dwc2.c` (GPL-2) was **read, not copied**, for two
purposes only: to learn what the test oracle emulates (no split
transactions, one root port, 8 channels, buffer DMA only), and to
diagnose one test failure. QEMU 8.2 does not lower its IRQ when
GAHBCFG.GlblIntrEn is cleared, so the ISR masks through GINTMSK instead,
which is correct on real cores too.
