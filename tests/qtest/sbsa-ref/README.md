# sbsa-ref

[`udi_sbsa_gwdt`](../../../drivers/udi_sbsa_gwdt/PROVENANCE.md) on `sbsa-ref`, QEMU's
Arm server. QEMU reports an expiry instead of resetting, except in one case, and
it counts in virtual time. The test reads the registers and the interrupt line
past the driver.

    make check-qtest GROUP=sbsa-ref

| Case | |
|---|---|
| `requests` | Timeouts of 1 ms to 10 s: the warning comes after half the time, the expiry after all of it, neither early and at most 5.3 ms late. Pings before and after the warning keep the watchdog from expiring. New timeouts while it counts and while it is stopped, `STOP`, `RESET_NOW`, refused requests, an offset left from before the bind, `SUSPEND` and `RESUME` with lost registers, unbind with eight waiting requests |
| `long` | The longest timeout, 49.7 days |
| `revision0` | A system counter of 1 GHz, and the older watchdog with an offset of 32 bits |
| `slowest`, `odd`, `fastest` | Offsets and the longest timeout for system counters of 2 kHz, 24.000001 MHz and 2.1 GHz: nothing expires here |
| `writes` | The register writes of each request, from QEMU's trace |
| `firmware` | A watchdog that already runs at bind, and one that has expired |
| `reset` | An expiry after unbind resets the machine. The driver binds again |
| `broken` | Writes that do not take, a watchdog that something else turns off, and registers that read as ones |
| `lacking` | No bind without the counter's rate, with one that is too low or too high, or without the refresh frame. A complete node beside them binds |

`make check-qtest-faults GROUP=sbsa-ref` forgets the pings, shortens the timeout,
adds a write or leaves out the situation under test, and must fail.

What the model does not show:

* It always counts at 62.5 MHz. In `revision0` the driver is told 1 GHz, and all
  takes 16 times as long.
* It has revision 1 only. `revision0` changes the identification that the driver
  reads.
* Its reset clears the watchdog, while a chip's keeps its state. So `firmware`
  binds again after an expiry without a reset.
* A write to its refresh register leaves the interrupt line up. A chip takes it
  down. The driver does not use this interrupt.

The machine's power control register, `sbsa-ec`, is not tested. It is in the
secure address space. The host's accesses, like those of an operating system, are
not secure, and QEMU rejects them.
