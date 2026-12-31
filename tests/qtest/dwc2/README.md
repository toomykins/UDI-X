# dwc2

[`udi_dwc2`](../../../drivers/udi_dwc2/PROVENANCE.md) on the USB controller of the
Raspberry Pi machines, below `udi_usbd` and the class drivers `udi_umass`, `udi_uhid`
and `udi_cdce`. The controller moves all data by its own DMA. The test compares it with
the image file, the far end of the network link and the events it sends to QEMU.

    make check-qtest GROUP=dwc2

| Case | Machine | On the root port |
|---|---|---|
| `high` | `raspi0` | A disk at high speed |
| `full` | `raspi1ap` | The same with `usb_version=1`, at full speed |
| `hub` | `raspi2b` | A hub with disk, keyboard, mouse and network adapter |
| `net` | `raspi3b` | A network adapter |
| `refused` | `raspi3ap` | A disk, behind a controller that does not work at first |
| `without_interrupt` | `raspi3b` | A disk. The driver gets no interrupt and polls |

* Reads and writes of 1 to 128 blocks, the last block, and a read past the end. Written
  data is found in the image file, and the block before it is untouched.
* Interrupts end each part of a read. The driver's own look every 100 ms would
  take far longer.
* A bad block of the disk is reported. So are, by injection into the channel's
  registers, endless transaction errors and impossible sizes. After a single transaction
  error, stall, babble, bus error or halt without a reason the data is right, whether it
  hits the command or, except for the last, the data of a long read. Mostly
  `udi_umass` and `udi_sd` repeat the read. The next read works.
* A completion that the driver does not learn of ends in a timeout after 5 s,
  and the read is repeated.
* A channel that never reports its halt is given up 100 ms after the driver asked for
  it. A bus error ends a transfer without waiting for the timeout, although the channel
  goes on. Both without an interrupt.
* Disk, network and keyboard work at the same time behind the hub. The disk is
  unplugged and plugged in again there and on the root port, where the first control
  transfer meets a transaction error. At last the hub goes with all devices.
* The common NIC checks pass: all frame sizes, bursts, a flood.
* The driver refuses another core, no core, a core without DMA, one whose reset does
  not end, and one that stays in device mode. It keeps nothing then, and
  binds when the controller works again. A read ends when the controller disappears.
* Unbind while a read or frames are under way. A waiting read is answered. Afterwards
  interrupts and port power are off, and no channel moves data.

`make check-qtest-faults GROUP=dwc2` changes a bit on the disk, of what is written to
it, and of a frame in each direction, presses another key, and withholds the
interrupts. Each run must fail.

`umass-rw.txt` builds `udi_umass` with writes permitted, as all disks here are
scratch images.

What the model leaves out:

* It has no split transactions and no low-speed device, and its hub is a full-speed
  one. The driver's code for devices behind a high-speed hub is not tested.
* Resets, FIFOs, host mode and port power have no effect. A NAK never ends a bulk
  transfer, and data toggles are not checked.
* Its interrupt controller cannot be observed, so the test takes the interrupt
  from the USB controller itself.
* The network adapter has no address filter and gives the driver an address that begins
  with 40.
* QEMU aborts if a device is unplugged that a bulk transfer waits for. The test
  unbinds the network driver before it removes the hub.
* A transfer that a slow disk holds back is not tested at unbind, because the
  test host waits for QEMU's disk I/O whenever it is idle.
