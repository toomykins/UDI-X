# udi_dwc2 provenance

| File | Origin | Licence |
|---|---|---|
| `dwc2_hw.h` | OpenBSD `sys/dev/usb/dwc2/dwc2_hw.h` rev 1.5 (2023/08/15), itself NetBSD's copy of the Synopsys/Linux `hw.h` | Synopsys dual licence: BSD 3-clause **or** GPL-2. Used and redistributed here **under the BSD 3-clause terms**; the header keeps its notice. One change: `struct dwc2_dma_desc` (descriptor DMA, not used) is removed because it needs `u32`/`__packed`. |
| `dwc2.c` | Written for this tree | BSD 3-clause (UDI-X port authors) |
| `udiprops.txt` | Written for this tree | BSD 3-clause |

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
  (BSD-3, same authors): the register-script interpreter (three opcodes
  added: RCLR, ENCH, HALT), bind/unbind, and the udi_usbhc provider side.
- **No Linux code** was used.

QEMU's `hw/usb/hcd-dwc2.c` (GPL-2) was **read, not copied**, to learn
what the model emulates (no split transactions, one root port, 8 channels,
buffer DMA only) and to diagnose test failures. The driver does two things
for the model of QEMU 8.2.2. Both are correct on real cores too:

- The model does not lower its interrupt when GAHBCFG.GlblIntrEn is cleared,
  so the interrupt preprocessing masks through GINTMSK instead.
- The model reports the halt of a channel (HCCHAR.ChDis) but goes on with the
  transfer and its DMA. The driver therefore leaves an empty interrupt
  transfer in each channel that it halted early (`park`).

## Tests

[`tests/qtest/dwc2`](../../tests/qtest/dwc2/README.md) runs the driver against
QEMU 8.2.2 (`raspi0`, `raspi1ap`, `raspi2b` with `qemu-system-arm`, `raspi3ap`,
`raspi3b` with `qemu-system-aarch64`) without a guest CPU: high- and full-speed
bulk, control and interrupt transfers, a hub, hot-plug, injected transfer
errors, timeouts, polled operation, refused controllers, a controller that
disappears, and unbind.

Limits: a bulk endpoint keeps its host channel while the device answers NAK.
With 8 channels, as on the Raspberry Pi, eight waiting bulk IN transfers (one per
USB network adapter) leave none for the other endpoints until one ends.

Not tested here:

- split transactions (a low- or full-speed device behind a high-speed hub)
  and low speed, which QEMU does not have;
- the check of the data toggle, resets, FIFOs and power, which the model
  leaves out;
- register scripts that fail, which the test host does not produce;
- the RK3328 and any other real hardware.

A transfer that a disk holds back inside QEMU for longer than the class
driver's timeout (30 s with `udi_sd`) still completes in the model after the driver gave it up.
QEMU then stops with an assertion, if the channel is in use again.
