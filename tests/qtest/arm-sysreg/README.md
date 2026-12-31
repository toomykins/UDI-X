# arm-sysreg

[`udi_versatile_sysreg`](../../../drivers/udi_versatile_sysreg/PROVENANCE.md) on QEMU's
`realview_sysctl`, `integrator_core`, `integrator_debug` and `icp-ctrl-regs`.

    make check-qtest GROUP=arm-sysreg

* `vexpress`, `versatile`, `realview-eb`, `realview-pb-a8`, `realview-pbx-a9`, on the board
  of that name:
  * IDs, LEDs, both banks of flags and the counter, against the registers and the
    virtual clock. The lines of the card slot are driven by the test,
  * reset, and on `vexpress-a9` off: a QMP event each. QEMU pauses instead of ending and the
    driver runs outside the machine, so it answers after a second that the
    machine still runs, and locks its registers,
  * the oscillators. Those of `vexpress-a9` are set and read through the configuration
    controller, with the voltages, the video mode and the video site. The test uses the
    controller itself too. A slow, a silent and a busy controller come from false
    values for the driver's reads,
  * twelve wrong requests, and an unbind with eleven requests behind a reset.
* `integrator`: the core module with its LED, flags, counter, reset and three clocks,
  of which one is set to six frequencies, and the panel with LEDs and switches.
* `integrator-cards`: the interrupt of the card slot. Three cards, an interrupt of
  another device, and an unbind with an interrupt on its way.
* `probe-vexpress`, `probe-integrator`: too few registers, all ones, a wrong ID and a counter
  that stands still are refused.

`make check-qtest-faults GROUP=arm-sysreg` asks for other LEDs, another clock and another
end, and withholds the interrupts. Each run must fail.

What the models lack:

* Switches read as zero. The test gives the driver other values.
* The oscillators of `versatilepb` and the RealView boards read as zero too.
* `realview-eb` ignores the reset. There the test checks that nothing happens and that the
  driver says so.
* The Integrator's LEDs do not read back. QEMU's log has the writes.
* QEMU gives `realview-pbx-a9` the ID of the PB-A8.
