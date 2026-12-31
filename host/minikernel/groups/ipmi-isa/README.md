# ipmi-isa

QEMU's `isa-ipmi-kcs` and `isa-ipmi-bt` through
[`udi_ipmi`](../../../../drivers/udi_ipmi/PROVENANCE.md), on x86-64 only.
They are declared to the kernel as devices at fixed ports, see
[PC devices at fixed addresses](../README.md).

`make check-ipmi-isa` boots five times. One interface has QEMU's simulated
BMC. The BMC of the other is [`ipmi_bmc.py`](../common/ipmi_bmc.py).

| Boot | Simulator | `ipmi_bmc.py` | Machine |
|---|---|---|---|
| plain | KCS at 0xCA2, IRQ 5 | BT at 0xE4, IRQ 7 | q35 |
| `swapped` | BT at 0xE4, IRQ 5 | KCS at 0xCA2, IRQ 7 | pc |
| `polled` | KCS at 0xCA8, no IRQ | BT at 0x1E4, no IRQ | q35 |
| `absent` | none | none, both declared but not there | q35 |
| `badfru` | KCS, with one bit of the FRU image changed | none | q35 |

Ports 0xCA2 and 0xE4 and IRQ 5 are QEMU's defaults.

In the `absent` boot the driver must refuse both devices, three times, and not
leak memory.

The checks are those of [`ipmi-pci`](../ipmi-pci/README.md), from the same
source, with these differences:

* No I/O decoding can be switched off, so the check for that is left out.
* To stop the interrupts the test masks the line at the 8259.
* The lines are edge triggered. An interrupt that the driver does not end
  would block all later ones, and the exact counts of interrupts would be
  wrong.

`badfru` shows that the comparison can fail: the guest must report the changed
last byte.
