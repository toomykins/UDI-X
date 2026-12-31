# viomultitouch

[`udi_vioinput`](../../../drivers/udi_vioinput/PROVENANCE.md) with
`virtio-multitouch-device` in a virtio-MMIO slot of the Arm board `virt`, once
with the current registers (version 2) and once with the legacy ones
(version 1).

    make check-qtest GROUP=viomultitouch

* The driver finds the input device and reports 11 contacts.
* Fingers go down, move, are replaced and are lifted, through the QMP command
  `input-send-event`. The client gets exactly the expected events. Slots that
  the screen does not have are ignored, and positions outside it go to the
  edge.
* Each report causes one interrupt, which the driver acknowledges.
* 11 fingers at once make a frame of two batches.
* With a client that keeps the driver's control blocks, reports merge and the
  loss is flagged.
* Unbind waits for the client's last event, then resets the device. A later
  touch has no effect.

Four more cases use register version 2:

* `short-queue`: the driver is told that the event queue has 16 entries, fewer
  than it wants. 45 events go through it. A report of 17 never arrives.
* `large`: the driver is told of a screen with millions of slots and positions.
  It tracks 16 contacts and scales the positions.
* `leds-unbind`: `virtio-keyboard-device` takes two `SET_LEDS`. A third, whose
  interrupt is held back, ends with `UDI_STAT_TERMINATED` at unbind.
* `leds-gone`: the interrupt register reads as all ones, like a device that was
  removed. `SET_LEDS` ends with an error and the client gets
  `UDI_X_INPUT_GONE`.

`make check-qtest-faults GROUP=viomultitouch` moves a finger to another place
and withholds the interrupts. Each run must fail.

The client is that of the
[minikernel group](../../../host/minikernel/groups/viomultitouch/README.md),
which tests the PCI card more thoroughly. The legacy registers are right on
little-endian CPUs only, see `drivers/virtio/virtio.h`. Slots that are empty or
have another device are not tested.
