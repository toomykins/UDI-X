# udi_ufs

A `udi_scsi` host adapter driver for a Universal Flash Storage host controller
(UFSHCI) on PCI. The manifest lists QEMU's `ufs` device (PCI ID 1b36:0013) and
nothing else. Its logical units are QEMU's `ufs-lu` devices.

## Sources

The code is original. The controller interface is JEDEC JESD223 and the
protocol units are JESD220. JEDEC only gives these to registered users, so they
were not at hand. The register, descriptor and field layouts in `ufs_hw.h` and
the rules for bring-up, aborts and slot clearing are facts taken from
`include/ufs/ufshci.h`, `include/ufs/ufs.h` and `drivers/ufs/core/ufshcd.c` in
Linux 6.17 and from `include/block/ufs.h` and `hw/ufs/` in QEMU 9.2. No code was
copied. The CDB lengths follow SPC, SBC and MMC. What QEMU 8.2.2 does was tried.

The structure of the driver (slots, queue, aborts, control requests) is that of
`udi_pvscsi`, another original UDI-X driver.

## Interface

One `udi_scsi` child for each logical unit that is enabled and answers an
INQUIRY at bind, up to 32. All are at target 0. `scsi_lun` and
`address_locator` have the unit number. The well-known units (REPORT LUNS,
device, boot, RPMB) are not reported.

* Up to eight commands are with the controller at a time, fewer if it has fewer
  slots, and 48 wait. The next one gets `UDI_STAT_BUSY`. A command moves up to
  64 KiB through a bounce buffer. A longer one gets `UDI_STAT_NOT_SUPPORTED`.
* The buffer must be as long as the CDB says, or longer. One that is shorter,
  missing or for the wrong direction gets `UDI_STAT_NOT_UNDERSTOOD`: QEMU
  believes the CDB about the direction and crashes without a buffer. Data for an
  opcode whose length the driver does not know gets `UDI_STAT_NOT_SUPPORTED`.
* Otherwise CDBs are not filtered, writes included. Access policy belongs to the
  peripheral driver. Most units have blocks of 4096 bytes.
* Control requests: abort and clear task set, LUN, target and bus reset. Target
  and bus reset both reset the controller, as one device has all units. The
  others get `UDI_STAT_NOT_SUPPORTED`. No events are sent.

## Behaviour

* Bring-up has three attempts: controller off and on, link startup, request
  lists, NOP, device initialization flag. Every step has a time limit.
* A command past its deadline (30 seconds if the client gives none) is aborted
  with a task management request. If that fails, the driver resets the
  controller, which ends all commands.
* `udi_channel_op_abort()`, abort task set and unbind of a client abort commands
  the same way, but a failure does not lead to a reset. Then a command that sends
  no data is answered at once, and its slot stays reserved until the controller
  lets go of it. One that sends data is left to finish, within its deadline, so
  that the client knows what happened.
* A timer looks at the doorbell every 100 ms while commands are outstanding, so
  a lost interrupt only costs time.
* If bring-up fails, or a reset leaves no free slot for five seconds, the driver
  takes the controller out of service and fails all commands.

## QEMU 8.2.2

* It ignores task management requests. The doorbell stays 0 and the descriptor
  is not written. So every abort fails, and a LUN reset gets
  `UDI_SCSI_CTL_STAT_FAILED`.
* Switching the controller off does not end its commands or clear the doorbell.
  A write that was reported as ended by a reset can still get to the disk. The
  driver cannot prevent that. It only protects the memory: unbind waits up to
  ten seconds for such slots.
* If it cannot read a request from memory, the slot stays occupied for good. If
  that is still so after the ten seconds, unbind frees the memory anyway. A
  later bind does without the slots that are still occupied.
* It swaps the bytes of the data segment length in SCSI responses. The driver
  uses the length of the sense data instead.
* It calculates the residual from the length of the segment list. The driver
  gives the exact length there, although JESD223 asks for multiples of four. A
  manifest for another controller needs a rounded one.

## Tests

`make check-ufs`, `make check-ufs-rv64` and `make check-ufs-arm64` with QEMU
8.2.2: two controllers with the default options, and one with `nutrs=1` and
`nutmrs=1`. See the [test](../../host/minikernel/groups/ufs/README.md).

## Limits

* Only tested with QEMU, never with UFS hardware. Real host controllers need
  setup of their PHY and clocks that is not here, and are mostly not on PCI.
* Not covered, because QEMU cannot show it: a successful abort or LUN reset,
  error interrupts, a failed link startup, a device that is slow to initialize, a
  unit that is disabled, and overall command status values other than success and
  1.
* The test has a bind that fails because no slot is free. A bus that refuses the
  bind, a refused interrupt and unsuitable DMA memory were only tried by hand,
  with errors put into the test host. Failed mappings and a controller that
  disappears are untested.
* INTx only. No multi-circular queues (UFSHCI 4.0), which QEMU 8.2.2 does not
  have either, no interrupt aggregation, power management, write booster, RPMB
  or inline encryption.
