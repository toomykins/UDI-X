# udi_ehci: provenance

Original code of this project, under the terms at the top of `ehci.c`. It
contains no code from another EHCI driver.

## Sources of the hardware facts

- *Enhanced Host Controller Interface Specification for Universal Serial Bus*,
  revision 1.0 (Intel, 2002). Section numbers in the source refer to it.
- *Universal Serial Bus Specification*, revision 2.0, chapters 5, 7, 9 and 11.
- ChipIdea cores: Linux 6.17.7's `drivers/usb/chipidea` for the register layout,
  `USBMODE`, the PHY bits of `PORTSC`, the order of a reset, and which SoCs must not
  stream (i.MX25 and i.MX6Q here). No code was taken from it. No reference manual was
  at hand. An ID register of 0 means QEMU's model; any other value a real core.
- The addresses, interrupts and `compatible` names of the platform nodes are those
  of the Linux device trees. QEMU's device models were read for the tests.
- For the Tegra20 profile see [TEGRA.md](TEGRA.md).

The register script engine comes from `udi_atl1e`, the transfer bookkeeping
follows `udi_uhci`. Both are in this tree.

## Tested

QEMU 8.2.2 on x86-64, RV64 and AArch64:

| Function | PCI ID | Where |
|---|---|---|
| `usb-ehci` (ICH4, no companions) | 8086:24cd | `make check-group GROUP=ehci` |
| `ich9-usb-ehci1` | 8086:293a | `make check-usb`, and with three UHCI companions `make check-group GROUP=ehci` |
| `ich9-usb-ehci2` | 8086:293c | `make check-group GROUP=ehci`, alone and with three UHCI companions |

Also on boards, without a guest CPU, with `make check-qtest GROUP=ehci-platform`:

| QEMU device | Board | `compatible` |
|---|---|---|
| `aw-h3-ehci-usb` | orangepi-pc | `allwinner,sun8i-h3-ehci` |
| `platform-ehci-usb` | cubieboard | `allwinner,sun4i-a10-ehci` |
| `exynos4210-ehci-usb` | smdkc210 | `samsung,exynos4210-ehci` |
| `npcm7xx-ehci-usb` | npcm750-evb | `nuvoton,npcm750-ehci` |
| `ppc4xx-ehci-usb` | sam460ex | `ibm,usb-ehci-460ex` |
| `usb-chipidea` | sabrelite, mcimx6ul-evk, mcimx7d-sabre, imx25-pdk, xilinx-zynq-a9 | `fsl,imx6q-usb`, `fsl,imx6ul-usb`, `fsl,imx7d-usb`, `fsl,imx25-usb`, `xlnx,zynq-usb-2.20a` |

The tests cover bulk and interrupt transfers at high speed, handing full-speed
devices to the companions and taking the port back, controllers that SeaBIOS
left running, shared interrupts, operation without interrupts, removal
during a transfer, a halted controller and unbind during transfers.

Not tested in QEMU:

- Split transactions behind a high-speed hub: QEMU's only hub is full speed.
- Low speed: QEMU 8.2.2 has no low-speed device.
- Isochronous transfers.
- The ICH7 ID 8086:27cc, the name `generic-ehci` and the Tegra20 build.
- The ChipIdea ID register, `USBMODE` and the port speed bits of a real core: QEMU's
  model has none of them, and is accepted without. A core with an ID must become a
  host. The test lays constant values over these registers: without the mode the
  driver refuses the core, with it a full-speed device is left alone and a high-speed
  disk works. That the driver writes the mode and the streaming bit right is not seen.
- A big-endian CPU: sam460ex runs with the driver on a little-endian host.
- A BIOS that keeps the ownership semaphore: SeaBIOS never sets it.

Limits:

- On the platform bus the clocks, resets, PHY and port power must be on, and a
  ChipIdea node must be meant as a host (`dr_mode`). The i.MX6 PHY has a driver of
  its own, `udi_mxs_usbphy`, that must be bound first. UDI has no way to say so.
- ChipIdea cores with the LPM register layout are refused.
- A full- or low-speed device in the root port of a ChipIdea core is not driven,
  although the core could.
- Without companions, full-speed and low-speed devices in a root port do not
  work.
- After a fatal controller error all transfers fail until the driver is bound
  again. There is no automatic restart.
- QEMU does not move attached devices to the companions when the driver clears
  the Configure Flag at unbind. The test checks the flag only.
