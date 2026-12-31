# udi_vioinput provenance

Original UDI-X code. `vioinput.c` and `udiprops.txt` keep the two-clause
notice they were written under.

The configuration selectors, the queues and the event format follow
[VIRTIO 1.2](https://docs.oasis-open.org/virtio/virtio/v1.2/virtio-v1.2.html)
section 5.8. Event types and codes, the property bits and the rules for slots
and tracking numbers (multitouch protocol B) are those of the Linux evdev
interface, which the specification refers to. The key table comes from the HID
Usage Tables 1.12. QEMU's `virtio-input` model was read to learn its limits.
No code was taken from Linux or QEMU.

## Tested

With QEMU 8.2.2, in guests on x86-64, RV64 and AArch64, except where the table says so:

| Device | Test |
|---|---|
| `virtio-keyboard-pci`, `virtio-mouse-pci` | `make check-virtio`, boot `vioinput` |
| `virtio-tablet-pci` | `make check-virtio`, boot `viotablet` |
| `virtio-multitouch-pci`, with and without the event index | [`make check-viomultitouch`](../../host/minikernel/groups/viomultitouch/README.md) |
| `virtio-multitouch-device` on virtio-MMIO, register versions 1 and 2, and `virtio-keyboard-device` for its LED requests | `make check-qtest GROUP=viomultitouch`, on Arm `virt` without a guest |
| `virtio-keyboard-device`, `virtio-mouse-device` and `virtio-tablet-device` on virtio-MMIO, register versions 1 and 2 | The group [`virtio-mmio-io`](../../host/minikernel/groups/virtio-mmio-io/README.md) on RV64 and AArch64, and `make check-qtest GROUP=virtio-mmio` without a guest on other boards |

## Limitations

- Touch needs slots and tracking numbers. A device with the older protocol A,
  which has neither, is not reported as a touch screen.
- 16 contacts at most. Higher slots are ignored. QEMU has 11.
- Contacts have a number and a position. Pressure, size, orientation and tool
  type are ignored.
- `BTN_TOUCH` is dropped on a device with contacts and is button 1 on others.
- The device drops a report without a word when it finds too few of the 64
  event buffers free. If that report lifted a finger, the client sees it down
  until the slot is used again.
- Positions are scaled to 0..32767. On a range over 65535 the result may be one
  too low. QEMU uses 0..32767 itself. One larger range, and 16 contacts, are
  tested by changing what the driver reads from the device.
- `ABS_X` and `ABS_Y` of a device with contacts are dropped, like `BTN_TOUCH`,
  because the client could not tell them from slot 0. QEMU's screen does not
  send them, so this is untested.
- `UDI_X_INPUT_DROPPED` means that two reports were merged, or that the device
  sent `SYN_DROPPED`, which QEMU does not.
- The LED test on virtio-MMIO does not see whether QEMU's keyboard changed its
  LEDs, only that it took the request.
- The first MMIO match line also finds slots that are empty or have another
  device. The library refuses them. `make check-qtest GROUP=virtio-mmio` tests
  that with other drivers, not with this one.
- Suspend and resume are acknowledged but do nothing.

## Open question

`udi_x_input` 0.91 does not say in which order the events of a contact come or
what a client does with the contacts when it gets `UDI_X_INPUT_DROPPED`. This
driver sends the number, the tip switch, X and Y of a new contact together, and
tip switch 0 before number -1 for a lift. After a loss it sends the difference
to what the client saw last, so contacts that did not change are not repeated.
