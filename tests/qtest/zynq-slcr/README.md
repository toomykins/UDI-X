# zynq-slcr

[`udi_zynq_slcr`](../../../drivers/udi_zynq_slcr/PROVENANCE.md) on `xilinx-zynq-a9`, against
QEMU's `xilinx-zynq_slcr`.

    make check-qtest GROUP=zynq-slcr

* `rates`: all 48 clocks after a reset and with the registers of a ZC702, a bypassed and a
  stopped PLL, one that is both, and a clock from a pin. Nothing is written meanwhile.
* `uarts`, `uarts-aarch64`: the clocks of the UARTs, which QEMU derives from the registers. Its
  trace gives the rate after each request: gate, eight rates, all three sources, all 63 rates that
  the divider can make, two consumers of one clock and of one divider, detach, the lock, and a
  register that does not take its value.
* `devices`: 59 rates with two dividers, compared with a search of all pairs, and 59 that they
  can make. The clocks that must not change, ten wrong grants and requests, four calls at once, and
  an unbind that lets go of three clocks.
* `gates`: all 37 clocks with a gate, one after the other, switch their own bit and nothing
  else, and the 18 with dividers set their own. The table is separate from the driver's.
* `resets`: 40 lines, of which 4 may only be read, ten wrong numbers and operations, and
  three holders of one line.
* `power`: the reset of the chip, seen as QEMU's RESET event and in the registers. The driver
  runs outside the machine and survives, so it reports after a second that nothing
  happened. Unbind ends two requests that wait.
* `still`: the register before the reset does not take its value.
* `choice`, `gone`: four wrong descriptions, all ones and a CPU without a clock are refused.

`make check-qtest-faults GROUP=zynq-slcr` programs another PLL, asks for the other
UART, and changes the divider behind the driver's back. Each run must fail.

What the model lacks: only the UART clocks and the reset of the chip have an effect.
All other registers keep what is written, so there the test compares the registers and rates that
it works out itself. PS_CLK is 33.333333 MHz.

The trace of writes and clocks goes to the log for guest errors. The test reads it and
looks for real complaints. One is ignored: at each reset of the machine QEMU 8.2.2's model of
the configuration port (`xlnx.ps7-dev-cfg`) says "failed unlock" by itself. It then
switches its registers off, and nothing but a write to them could switch them on. Hence
no driver can use that device in this version of QEMU, and this tree has none for it:

    $ python3 -B host/qtest/run.py --qemu arm -M xilinx-zynq-a9
    (qemu) xp /1wx 0xf8007000
    00000000f8007000: Cannot access memory
    (qemu) info mtree -D
        00000000f8007000-00000000f80070ff (prio 0, i/o): devcfg [disabled]
