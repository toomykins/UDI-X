# udi_itco

A driver for the TCO watchdog in the LPC bridge of Intel's ICH9 (PCI ID
8086:2918, function 1f.0). QEMU has this chip as `ICH9-LPC` on its `q35`
board.

## Sources

The code is original. Register facts come from the *Intel I/O Controller
Hub 9 (ICH9) Family Datasheet*, document 316972: PMBASE, ACPI_CNTL and RCBA
(13.1), SMI_EN (13.8.3), the TCO registers (13.9) and the No Reboot bit in
General Control and Status. QEMU's `hw/acpi/ich9_tco.c`, `hw/acpi/ich9.c` and
`hw/isa/lpc_ich9.c` showed how the model behaves. Linux's
`drivers/watchdog/iTCO_wdt.c` was read to compare the order of the register
writes. No code was copied from either.

## Interface

A `udi_x_wdt` provider (0x091 draft) for one client, with the enumeration
attribute `identifier` = `ich9-tco`.

The host has to offer two register sets. The bridge has no BARs. Its
registers are in windows that firmware places through the bridge's
configuration space, and UDI 1.01's PCI binding names no register sets
except the BARs and configuration space. So the windows take the numbers of
the first two BARs, which this function does not have:

| Register set | Window |
|---|---|
| 0 | I/O, 128 bytes at PMBASE (40h) |
| 1 | memory, 16 KiB at RCBA (F0h) |

The minikernel does not do this by itself. The test group's `setup()` does.

Open questions for review:

* Is this numbering the right convention for windows without a BAR?
* The driver takes the whole bridge function. The bridge also holds the ACPI
  power management block, GPIO and interrupt routing. A driver for one of
  these would need its own child node, below a bus driver for the bridge.

## Behaviour

* The timer has to run out twice before the system resets, so timeouts go
  from 2.4 to 1227.6 seconds in steps of 1.2 seconds. The datasheet gives an
  error of one tick, 0.6 seconds.
* START clears No Reboot, STOP sets it and halts the timer. If the board's
  "No Reboot" strap keeps the bit set, START and RESET_NOW fail with
  `UDI_STAT_HW_PROBLEM` and leave the timer halted.
* RESET_NOW starts the shortest timeout, 2.4 seconds.
* The watchdog counts as running if the timer counts and No Reboot is clear.
  A watchdog that is running at bind is left alone and reported.
* At bind the driver clears the chipset's record of the last timeout. If the
  timer counts with No Reboot set, it is halted, unless the timer's SMI is
  enabled for firmware.
* The driver refuses to bind if PMBASE or RCBA is off, or if the timer's
  ports read as ones.
* Unbind leaves the watchdog as it is, as `udi_x_wdt` requires.
* No interrupt is used. The chip can only raise an SMI for a timeout.

## Tests

`make check-ich9-tco` with QEMU 8.2.2, `-M q35`, on x86-64. See the
[test](../../host/minikernel/groups/ich9-tco/README.md). No other
architecture in QEMU has this chip.

## Limits

* Never run on real hardware. Other ICH and PCH bridges have the same timer,
  some with No Reboot elsewhere. They are not matched.
* `boot_status` is WATCHDOG or UNKNOWN. The chip records a second timeout
  even if No Reboot prevented the reset. If firmware left the timer counting
  that way, the driver reports a watchdog reset that did not happen.
* QEMU accepts a cleared No Reboot bit even with its strap
  (`-global ICH9-LPC.noreboot=on`) set. The driver cannot see that this
  watchdog will never fire. On the chip the bit would read back as set.
* If firmware handles the timer's SMI (TCO_EN), it may reload the timer so
  that it never expires. The driver logs this and does not change TCO_EN.
  This case is untested.
* If SUSPEND cannot stop the watchdog, it fails and the driver goes on
  answering pings. No regular test reaches this, only a run with a changed
  driver did.
