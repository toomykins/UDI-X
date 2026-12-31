# highbank-regs

[`udi_highbank_regs`](../../../drivers/udi_highbank_regs/PROVENANCE.md) on the system
registers of `highbank` and `midway`. Four test clients take the clock slots
([`qt_clk.h`](../../../host/qtest/mapper/qt_clk.h)) and a fifth the power requests. The
test sees every register write in QEMU's own trace.

    make check-qtest GROUP=highbank-regs

* `rates`, `rates-midway`: the rates of all six clocks are those worked out by hand from
  five settings of the registers. Binding, asking and unbinding write nothing.
* `changes`: rates are rounded down or refused. A new rate for the SD/MMC clock and its PLL
  writes exactly the expected words in order. The PLL stays on while anybody holds
  it or the SD/MMC clock, who also keeps others from changing it. The clocks of CPUs and memory
  cannot be changed. Detaching, and unbinding with two requests under way, let go of all.
* `errors`: malformed grants, a PLL that locks late or never, also at a second try, both for a
  new rate and when it is turned on, registers that are not there, too few registers, and
  references of 33 Hz and 25 MHz.
* `power`, `power-midway`: reset and off give the QMP events `RESET` with `guest-reset` and
  `SHUTDOWN` with `guest-shutdown`, one each. After a second the driver withdraws the
  request. Also malformed requests, a second one while one is open, and unbinds before and
  after the write.

`make check-qtest-faults GROUP=highbank-regs` sets another PLL factor, asks for another rate
or operation, or lets the PLL lock after all. Each run must fail.

What the model does not do:

* The clock registers are storage. No clock changes with them, so the checks end at the
  registers.
* The lock bits of the PLLs are always set. For a PLL that does not lock, the test replaces what the
  driver reads.
* The power register acts at once and not when the CPUs sleep. It has no storage, and
  the model complains about each write. The test counts these.
* QEMU is told to pause at a shutdown, and the driver runs outside the machine. That is how the
  test sees what follows if nothing ends.
