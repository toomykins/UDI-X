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

With QEMU 8.2.2, in guests on x86-64, RV64 and AArch64, except for the last line:

| Device | Test |
|---|---|
| `virtio-keyboard-pci`, `virtio-mouse-pci` | `make check-virtio`, boot `vioinput` |
| `virtio-tablet-pci` | `make check-virtio`, boot `viotablet` |
| `virtio-multitouch-pci`, with and without the event index | [`make check-viomultitouch`](../../host/minikernel/groups/viomultitouch/README.md) |
| `virtio-multitouch-device` on virtio-MMIO, register versions 1 and 2 | `make check-qtest GROUP=viomultitouch`, on Arm `virt` without a guest |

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
- Positions are scaled to 0..32767. QEMU uses that range itself, so the scaling
  of other ranges is untested. So are more than 11 slots.
- `UDI_X_INPUT_DROPPED` means that two reports were merged, or that the device
  sent `SYN_DROPPED`, which QEMU does not.
- On virtio-MMIO only touch is tested. No test covers a slot that is empty or
  has another device, which the first MMIO match line also finds.
- Suspend and resume are acknowledged but do nothing.

## Open question

`udi_x_input` 0.91 does not say in which order the events of a contact come or
what a client does with the contacts when it gets `UDI_X_INPUT_DROPPED`. This
driver sends the number, the tip switch, X and Y of a new contact together, and
tip switch 0 before number -1 for a lift. After a loss it sends the difference
to what the client saw last, so contacts that did not change are not repeated.
