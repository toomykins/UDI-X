# ehci-platform

[`udi_ehci`](../../../drivers/udi_ehci/PROVENANCE.md) with every EHCI that QEMU has on a
board, [`udi_ohci`](../../../drivers/udi_ohci/PROVENANCE.md) as its companion, and
[`udi_mxs_usbphy`](../../../drivers/udi_mxs_usbphy/PROVENANCE.md).

| Board | EHCI | Companion |
|---|---|---|
| `orangepi-pc` | 4 `aw-h3-ehci-usb` | none in QEMU: see [`ohci-platform`](../ohci-platform/README.md) |
| `cubieboard` | 2 `platform-ehci-usb` | 2 `sysbus-ohci` |
| `smdkc210` | `exynos4210-ehci-usb` | none |
| `npcm750-evb` | `npcm7xx-ehci-usb` | `sysbus-ohci` |
| `sam460ex` | `ppc4xx-ehci-usb` | `sysbus-ohci` |
| `sabrelite`, `mcimx6ul-evk` | 4 and 2 `usb-chipidea`, 2 `imx.usbphy` each | none |
| `mcimx7d-sabre`, `imx25-pdk`, `xilinx-zynq-a9` | 3, 2 and 2 `usb-chipidea` | none |

    make check-qtest GROUP=ehci-platform

* Reads of 1 to 128 blocks equal the image, writes are found in it and the block
  before them is untouched. A medium error is reported and the next read works.
* One block takes less time than two of the driver's 10 ms polls, by interrupt.
* Keys pressed in QEMU arrive with the right usage. On `cubieboard` the keyboard is a
  full-speed device, which the EHCI gives to its companion.
* The disk is pulled during a read and plugged into every controller in turn. Each one
  reads it with its own interrupt.
* A system error of the controller ends a read. The controller works after it is bound
  again. One that reads as all ones is refused, and so are a ChipIdea core with an ID
  register that does not become a host, and nodes with too few registers (`*-small`).
* With the ID, mode and port speed of a real ChipIdea core laid over QEMU's registers, a
  full-speed device in the root port is not used and a high-speed disk works.
* Unbind during a read leaves all controllers halted and nothing allocated.
* `*-companion`: a disk and a keyboard behind a full-speed hub work through the OHCI.
  The disk goes to the EHCI when it is plugged in directly.
* The PHYs are started, their detector is switched, bad requests are refused, and unbind
  puts them back into reset.

`make check-qtest-faults GROUP=ehci-platform` withholds the interrupts, changes one bit
on the disk, changes one of what was written, presses another key, lets a PHY read as
all ones, and gives the port of a ChipIdea core the wrong speed. Each run must fail.

QEMU's `usb-chipidea` has no ID register, no `USBMODE` and no port speed, and works
without its PHY. Its only port takes high-speed devices. The hub is a full-speed one,
so split transactions are not tested.
