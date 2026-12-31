# ahci-platform

[`udi_ahci`](../../../drivers/udi_ahci/PROVENANCE.md) on SATA controllers that are
not on PCI: QEMU's `allwinner-ahci` and `sysbus-ahci`. `udi_sd` and `udi_sr` are
above it.

    make check-qtest GROUP=ahci-platform

| Case | Board | Checks |
|---|---|---|
| `a10` | `cubieboard` | The data, error and unbind checks below. The PHY's registers have their values. By QEMU's trace of register writes, the PHY is set up before anything else, and the DMA bursts are set before each start of the port |
| `a10-phy` | `cubieboard` | The PHY does not power up, or its calibration does not end (injected): the driver does not bind and leaves nothing behind. Then it binds |
| `highbank`, `midway`, `zcu102` | `highbank`, `midway`, `xlnx-zcu102` | The checks below |
| `hang` | `highbank` | A read never ends (injected). After 30 s the driver resets the link, and the next read works. This case takes a minute on a busy PC |
| `read-only` | `highbank` | Without `%ahci_allow_writes` a write is refused and the image stays the same. The controller names 32 ports in 4 KiB of registers (injected), and the driver binds and reads |
| `sbsa` | `sbsa-ref` | Two disks and a CD on three of six ports, with all RAM and so all DMA above 1 TiB |
| `ncq` | `sbsa-ref` | The checks below with `%ahci_ncq`. QEMU's trace shows queued reads and writes |
| `*-irq` | each | Reads from a slow disk end by interrupt, not by the driver's 2 ms poll. So they do after a bus error (injected) and the reset of the link |

* Reads of 1 to 128 blocks, and of the last block, equal the image file. Reads past
  the end are refused.
* Writes of the same sizes are found in the image file. The blocks around them
  are untouched.
* A block that QEMU cannot read (`blkdebug`) is reported, and the next read works.
* A bus error (injected) resets the link and gives no wrong data.
* Unbind with a read under way for 20 ms (held up by injection). The port runs
  until the read ends, then it is stopped.

`make check-qtest-faults GROUP=ahci-platform` changes one bit on the disk or of what
was written, makes the second disk a copy of the first, and withholds the
interrupts. Each run must fail.

The client is `disk_cd` from [`host/qtest/mapper`](../../../host/qtest/mapper): the
block client on whole disks and CDs.

## What this leaves out

* The slow disk needs 10 ms of real time per read. On a very busy PC a read can
  be over when the driver first looks, so 5 of 20 may end without an interrupt.
* The client has one request at a time, so only one queued command is under
  way.
* At unbind `udi_sd` ends its read before it leaves the controller. So `udi_ahci`
  has nothing under way when its own turn comes, and its wait is not reached.
* QEMU's IDE bus has no hot plug. A disk that goes away is not tested.
* `cubieboard` has all its RAM below 4 GiB. So nothing here shows that the driver
  keeps to 32-bit addresses on the A10.
* `xlnx-zcu102` has Ceva's controller, whose PHY and bus registers the model
  leaves out. The test describes it as `generic-ahci`.
* `bpim2u` (R40) has no SATA in QEMU 8.2.2.
