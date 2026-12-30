# viomultitouch

QEMU's `virtio-multitouch-pci` through
[`udi_vioinput`](../../../../drivers/udi_vioinput/PROVENANCE.md), on x86-64,
RV64 and AArch64.

`drive.py` moves fingers with the QMP command `input-send-event` and works
out, from the fingers alone, which `udi_x_input` batches the client must get.
The guest compares every event, slot, flag and frame number with that text.
The group has its own client, `mtmap.c`, because the shared one takes no
touch screens.

`make check-viomultitouch` boots three times. The first boot has 13 checks in
the guest and one on the host:

* The driver reports 11 contacts, 5 buttons, a direct surface and the IDs
  that the device gives.
* One finger goes down, moves, repeats its position, is replaced by another
  finger without a lift, and is lifted and put down again under the same
  number in one report.
* 11 fingers go down, move, are replaced and go up. A report becomes one
  frame of up to three batches, linked by `UDI_X_INPUT_MORE`.
* Buttons work next to contacts. The touch button is left out, as the
  contacts say the same.
* Slots -1, 11, 16, 200 and 2^31-1 are ignored. Positions outside the range
  go to the edge. A negative tracking number is a lift.
* A report larger than the 64 buffers of the device never arrives. The next
  one does.
* 60 reports in which any number of fingers do anything.
* Interrupts arrived.
* The client keeps the four event control blocks. A fifth report waits
  without a loss. A sixth merges with it and `UDI_X_INPUT_DROPPED` is set. A
  frame whose rest disappears while it waits still ends.
* `SET_LEDS` gets `UDI_STAT_NOT_SUPPORTED`.
* Unbind with two fingers down waits for the two events that the client has.
  Then QEMU shows the device as reset, and another touch has no effect.

The `pcie` boot repeats this without `VIRTIO_F_EVENT_IDX`, on `q35` for
x86-64. The other machines have PCI Express in every boot. In the `wrong` boot
`drive.py` moves one finger to another place than it says, and the guest must
report exactly that.

`virtio-multitouch-device`, the same device on a virtio-MMIO bus, has a test
for the qtest host in the full source: `make check-qtest GROUP=viomultitouch`.
The minikernel has no such bus.
