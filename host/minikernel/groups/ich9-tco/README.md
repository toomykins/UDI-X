# ich9-tco

The TCO watchdog in the ICH9 LPC bridge of QEMU's `q35` board, through
[`udi_itco`](../../../../drivers/udi_itco/PROVENANCE.md) and the group's own
`udi_x_wdt` client, `tcomap.c`. The group runs on x86-64 only, because no
Arm or RISC-V board has this chip and QEMU cannot add it with `-device`.

The bridge has no BARs. `setup()` in `test.c` gives the driver its I/O and
memory windows as register sets 0 and 1, at the addresses that SeaBIOS chose.

`-action watchdog=none` makes QEMU report an expiry with a QMP event and go
on. `drive.py` counts these events. It also reads the timer's I/O ports and
the No Reboot bit through the monitor, at the addresses in QEMU's own memory
map. The guest measures time with the ACPI timer.

The plain boot has nine checks:

* The driver binds to a stopped watchdog and reports the right limits.
* Timeouts round up to steps of 1.2 seconds. `drive.py` finds the last one
  in the timer register.
* Zero, too long timeouts and an unknown operation are refused.
* A 2.4 second watchdog stays quiet for 7.2 seconds while it is pinged. The
  time left matches the time since the last ping.
* STOP keeps it quiet, also after a ping.
* A new timeout applies to a running watchdog. Without pings it fires once,
  after 2.4 seconds.
* RESET_NOW does the same from a stopped watchdog with a long timeout.
* Suspend stops it and holds a request. Resume starts it with a full count.
* Unbind while suspended returns eight held requests. Two more got
  `UDI_STAT_BUSY`.

The variants:

| Variant | |
|---|---|
| `reset` | The client leaves a running watchdog, and the driver is unbound. QEMU resets the machine. In the second boot the driver reports the watchdog as the reason |
| `noreboot` | QEMU's strap prevents the expiry. The guest must report exactly one failure, that the watchdog did not fire. This shows that the check can fail |
| `strap` | The No Reboot bit cannot be cleared, as with the strap on a real board. START and RESET_NOW must fail and leave the timer halted. QEMU does not model this, so register set 1 is the read-only ROM of another PCI function |
| `rebind` | The driver is unloaded and loaded again. It refuses to bind while the I/O window or the chipset window is off, or nothing answers at the ports. It then binds to a watchdog that already runs, and leaves it running |

A failed driver installation loses one region in `env/common`, 1792 bytes.
The `rebind` variant allows this constant loss and nothing beyond it.

Not checked: a real chip, and firmware that handles the timer's SMI.
