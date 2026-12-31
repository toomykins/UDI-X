# virtio-balloon

QEMU's memory balloon through
[`udi_vioballoon`](../../../../drivers/udi_vioballoon/PROVENANCE.md), on
x86-64, RV64 and AArch64. `test.c` plays the OS that decides how much memory
to give. `drive.py` plays the host. It sets the target with the QMP command
`balloon`.

`query-balloon` only repeats the number that the driver has written. So QEMU
also traces every page number that it receives and every write to `actual`,
and `drive.py` keeps its own list of the pages in the balloon from that.

`make check-virtio-balloon` boots five times. The first three have twelve
checks:

* The balloon starts empty, with the expected flags.
* A target of 1000 pages arrives as an event, with an interrupt.
* Requests for 1, 300 and 5000 pages inflate it to 1000 and no further. QEMU
  got 1000 different pages of RAM. `actual` had no other values in between.
* The guest then fills the rest of its UDI heap. All of it stays intact, and
  the host sees that the pages in the balloon are still zero and that a
  buffer in use is not among them. The guest writes one byte into one of
  the pages on purpose, and the host has to find it.
* A target of 300 pages. The 700 that come back were in the balloon, and
  their memory is free again.
* The heap is filled again, now with these 700 pages as well.
* Bad lengths, offsets and operations are refused.
* The balloon does not shrink below the target, or does if
  `deflate-on-oom=on` allows it.
* Six statistics arrive in QEMU's `guest-stats`, the others stay unset and an
  unknown tag does no harm. A second set follows when QEMU asks for it. A set
  that QEMU did not ask for gets `UDI_STAT_BUSY`.
* With INTx disabled in the PCI command register, a request completes by the
  driver's timer. Eight more wait meanwhile and the next one gets
  `UDI_STAT_BUSY`. Interrupts work again afterwards.
* The driver is tricked into not ringing the doorbell. Its request times out
  and the next one is refused. Then the test rings it, and with the late
  answer everything works again.
* The driver unbinds. The balloon is empty and the memory is free.

| Boot | Device | Unbind |
|---|---|---|
| plain | `virtio-balloon-pci` | takes 300 pages back through the deflate queue |
| `modern` | `virtio-balloon-pci-non-transitional`, `deflate-on-oom=on` | with one request in the device and two waiting |
| `transitional` | `virtio-balloon-pci-transitional` | after a request has timed out |

In the last two, bus mastering is switched off first, so the device never
answers. The driver has to free 300 pages and the 84 in flight after the
reset.

The `rebind` boot has four checks. The driver is unloaded. It then refuses
four devices that QEMU does not have: without `VIRTIO_F_VERSION_1`, with two
queues, with empty queues and with a notification address outside the device.
The memory of an `ivshmem-plain` device stands in for their registers. The
driver leaves them reset and keeps no DMA memory. After that it binds twice to
the real balloon with the same heap in use. It takes 100 pages, and after the
unbind exactly as much heap is in use as before the bind.

The `rogue` boot has three checks. With 50 pages in the balloon the test
itself puts an answer with a wrong descriptor number into the used ring. The
driver refuses its two requests and all later ones, and the unbind frees the
60 pages.
