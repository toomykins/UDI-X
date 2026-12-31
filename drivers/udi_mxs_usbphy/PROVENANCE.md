# udi_mxs_usbphy: provenance

Original code of this project, BSD 3-clause.

## Sources of the hardware facts

- Linux 6.17.7's `drivers/usb/phy/phy-mxs-usb.c`, for the registers, the order of the
  start and when the disconnect detector may be on. No code was taken from it.
- QEMU 8.2.2's `hw/usb/imx-usb-phy.c`, for `STATUS`, `VERSION` and the reset values.

NXP's reference manual was not at hand.

## Interface

A `udi_gio` provider with the custom operations of `mxs_usbphy_gio.h`: read the
registers, and turn the detector for the disconnection of a high-speed device on
and off. The draft interfaces have none for a PHY.

Open questions:

- Should there be a metalanguage for PHYs? The PCIe, SATA and USB PHYs of other SoCs
  need the same few operations: power, mode, a connected device's speed.
- Who binds the PHY before the USB controller that it clocks, and who tells it of a
  high-speed device? `udi_ehci` has no parent but its bus. Today the platform must
  offer the PHY node first, and nobody turns the detector on. Without it the
  controller may notice late that a high-speed device was unplugged.

## Tested

`make check-qtest GROUP=ehci-platform` binds both PHYs of sabrelite (i.MX6 Quad) and
mcimx6ul-evk (i.MX6 UltraLite) in QEMU 8.2.2. The model keeps the registers and
nothing depends on them: a USB controller works there without its PHY.

## Limits

- The 480 MHz PLL, the clock gate and VBUS belong to the platform.
- The calibration of the transmitter (`TX`, from the fuses or the board) stays as it
  was found, and so do the workarounds of `USBPHY_IP` (0x90), which QEMU's model does
  not have.
- No charger detection, no suspend, no wakeup. The SoC's charger detector is outside
  these registers and must be off, or it disturbs the data line.
- Never run on hardware.
