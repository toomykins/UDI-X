# adb-many

[`udi_adb`](../../../drivers/udi_adb/PROVENANCE.md) with three keyboards and three
mice on one bus, behind Cuda (`g3beige`), PMU (`mac99`) and the transceiver of
`q800`. All keyboards begin at address 2 and all mice at 3.

    make check-qtest GROUP=adb-many

* All six are bound, and again after an unbind.
* The model's trace shows three keyboards at different addresses.
* Each mouse, selected in QEMU's monitor, moves only its own child. On `q800` the
  driver has to poll the others itself when they ask.
* QEMU gives keys only to its first keyboard. That one reports them. The other two
  are seen in the trace only, where they get their LEDs.

`make check-qtest-faults GROUP=adb-many` expects a fourth keyboard, and selects the
same mouse each time. Both must fail.
