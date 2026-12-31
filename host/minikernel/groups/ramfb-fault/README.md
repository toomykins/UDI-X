# ramfb-fault

[`udi_ramfb`](../../../../drivers/udi_ramfb/PROVENANCE.md) on a `udi_fwcfg` whose
device is late or fails. QEMU's never does that. The step between that driver
and the environment is the one of [`fwcfg-fault`](../fwcfg-fault/README.md).
`udi_ramfb`, the device and the screen are those of [`ramfb`](../ramfb/README.md).

The five checks:

* A flip and a DPMS request fail with `UDI_STAT_HW_PROBLEM`, and the screen stays
  as it was. After a mode that fails the display counts as dark. The next mode
  works.
* A resume fails. The client gets one event with `UDI_X_DISPLAY_EVF_STATE_LOST`,
  and the display is dark until the next mode.
* The driver is unloaded while a flip waits for the device and seven flushes for
  the flip. The unload waits too. The flip ends well, the flushes are terminated.
* A bind fails twice when the file cannot be looked up, with the same heap in use.
* The device does not answer to a mode. That fails after a second, and so does all
  that follows. The driver can still be unloaded, and says what that means.
