# udi_ehci: provenance

Original code of this project, under the terms at the top of `ehci.c`. It
contains no code from another EHCI driver.

## Sources of the hardware facts

- *Enhanced Host Controller Interface Specification for Universal Serial Bus*,
  revision 1.0 (Intel, 2002). Section numbers in the source refer to it.
- *Universal Serial Bus Specification*, revision 2.0, chapters 5, 7, 9 and 11.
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

The tests cover bulk and interrupt transfers at high speed, handing full-speed
devices to the companions and taking the port back, controllers that SeaBIOS
left running, shared interrupts, operation without interrupts, removal
during a transfer, a halted controller and unbind during transfers.

Not tested in QEMU:

- Split transactions behind a high-speed hub: QEMU's only hub is full speed.
- Low speed: QEMU 8.2.2 has no low-speed device.
- Isochronous transfers.
- The ICH7 ID 8086:27cc and the device-tree profiles.
- A BIOS that keeps the ownership semaphore: SeaBIOS never sets it.

Limits:

- Without companions, full-speed and low-speed devices in a root port do not
  work.
- After a fatal controller error all transfers fail until the driver is bound
  again. There is no automatic restart.
- QEMU does not move attached devices to the companions when the driver clears
  the Configure Flag at unbind. The test checks the flag only.
