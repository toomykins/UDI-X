# virtio-transitional

The five virtio PCI devices that have two PCI IDs, all in one machine, on
x86-64, RV64 and AArch64: block, network, entropy, SCSI and console. The
drivers are `udi_vioblk`, `udi_vionet`, `udi_viorng`, `udi_vioscsi` and
`udi_vioserial`. All use the [transport library](../../../../drivers/virtio/PROVENANCE.md).

| Boot | QEMU devices | PCI IDs |
|---|---|---|
| plain | `virtio-*-pci-transitional` | 1af4:1000 to 1005, revision 0, legacy I/O BAR |
| `non-transitional` | `virtio-*-pci-non-transitional` | 1af4:1040 + type, revision 1, no I/O BAR |
| `legacy-only` | `virtio-*-pci,disable-modern=on` | 1af4:1000 to 1005, no modern interface |
| `corrupt` | as the plain boot | as the plain boot |
| `faults` | as the plain boot | as the plain boot |

The devices are on the root bus. [`virtio-pcie`](../virtio-pcie/README.md)
puts them behind bridges.

## The first two boots

16 checks each in the guest, four in `drive.py`:

* The IDs, revisions, subsystem IDs and I/O BARs are those of VIRTIO 1.2
  section 4.1.2. QEMU's monitor says that all five devices run and that the
  drivers have accepted `VIRTIO_F_VERSION_1`.
* Console: 8192 bytes each way at once. Both ends compare them. QEMU drops
  console output when its socket is full, so longer bursts would depend on
  how fast the host reads.
* Block: 2047 of 2048 sectors match. Four are written, flushed and read
  back, and the launcher compares the whole image afterwards. The host
  fails reads of sector 1500: the guest gets a medium error and can still
  read the sectors next to it.
* SCSI: all 3072 sectors match. A read past the end and a write are refused.
  The image is unchanged.
* Entropy: a file with known contents is the source, so every byte is
  compared, for reads of 1 to 12289 bytes.
* Network: the MAC address, ARP and ten echoes of 0 to 1472 bytes with
  QEMU's gateway.
* All five at once: 24 disk reads, 40 echoes, 8192 random bytes and 8192
  console bytes each way.
* Each device has an interrupt line that delivered, and at least two devices
  share one. The drivers' own interrupt counts are checked too. No driver
  works around a lost interrupt.
* Unbind: block and SCSI during a delayed read, entropy with a read in the
  device whose source is dry for an hour, network with eight frames under
  way, console while sending. QEMU then shows all devices as reset.

## The other three

* `legacy-only`: the transport library has no legacy PCI interface. Each
  driver refuses its device eleven times, the status that QEMU reports for
  the device does not change, and no memory is lost.
* `corrupt`: one wrong bit each in both images, the entropy source and the
  console stream, and a network without the gateway. The guest must report
  exactly these five failures.
* `faults`: seven times each driver is checked, given work, unloaded while
  that is under way and loaded again. The heap in use must not grow by more
  than 2 KiB in all. Then the test writes to the driver's queue behind its
  back, so that QEMU
  - answers a request the driver never sent. The driver finds an unknown
    number in the used ring;
  - finds a descriptor that does not exist, and stops with
    `DEVICE_NEEDS_RESET`.

  The test waits until the device has met the fault before the driver runs
  again. The entropy device may answer the driver just before its entry is
  replaced. The test sees that in the used ring and tries the next request.

  Each time the driver must fail the requests it still has (the network
  driver reports a lost link) and must work again after a reload. Both images
  are unchanged.
