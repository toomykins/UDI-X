# udi_ramfb provenance and status

A `udi_x_display` 0.91 (draft) driver for QEMU's `ramfb`, a display that shows a picture
in the guest's memory. Original code, BSD-3-Clause. Nothing was copied from QEMU, Linux
or another project. The request queue follows [udi_pl11x](../udi_pl11x/).

## Sources

- QEMU's `docs/specs/fw_cfg.rst`: files, and writes with DMA.
- The source of QEMU 9.2.50 (`hw/display/ramfb.c`, `ui/qemu-pixman.c`, `ui/console.c`), read for
  facts, as there is no specification of the device: the fields of `etc/ramfb`, the
  limits and formats, and that it neither reports errors nor can be switched off.
- `drm_fourcc.h` for the value of `DRM_FORMAT_XRGB8888`.

## How it works

- It binds to the `fw_cfg` child of [udi_fwcfg](../udi_fwcfg/) and uses that driver's
  operations (`fwcfg_gio.h`, a draft). It needs a file `etc/ramfb` of 28 bytes.
- 8 MiB of 32-bit DMA memory in one piece, from bind to unbind: one picture of 1920x1080 or
  two of 1024x768. No register set has it, so a client cannot map it. Pixels come with
  flushes.
- Any size from 16x16 to 16000x12000 that fits the memory, with lines of any length in
  multiples of four bytes. 1024x768 comes first in the list of modes. XRGB8888 only: the device has
  no 5:6:5 format.
- The device ignores what it does not like, and the write succeeds all the same. So the
  driver checks each picture first. A write that `udi_fwcfg` reports as failed ends
  with `UDI_STAT_HW_PROBLEM`.
- A modeset clears the new picture before it is shown.
- Dark, for DPMS, mode off and suspend, is a black picture of 16x16, the smallest that there is.
- A client's unbind leaves the picture on. The driver's own unbind shows the black picture and
  then writes back what the firmware had in the file. If there was nothing, or something that
  the device refuses, the black picture stays, whose memory the driver then frees.
- RESUME writes the picture's description again, or the black one's. If that fails, the resume fails and the client
  gets an event with `UDI_X_DISPLAY_EVF_STATE_LOST`.

## Tested

QEMU 8.2.2, [`make check-ramfb`](../../host/minikernel/groups/ramfb/README.md): `-device ramfb`
on x86-64 (`q35`), RV64 and AArch64 (`virt`).
[`make check-ramfb-fault`](../../host/minikernel/groups/ramfb-fault/README.md) does the same with
a `udi_fwcfg` whose device is late, fails or does not answer. Those faults are made up in the
test, as QEMU's device never has them.

## Not tested, and limits

- Memory that comes in pieces, or none.
- A write that failed because the device did not answer may still be done later. The screen can
  then show memory that the driver has freed. The driver says so when it is unbound.
- The machine's real suspend (S3). The test suspends the driver only, and
  writes another picture to the file meanwhile, as firmware may.
- `ramfb=on` of `vfio-pci-nohotplug`, which needs a host device, and big-endian
  guests.
- After an unbind without a picture by the firmware, the screen shows 1 KiB of memory that
  is free. The device only reads it, but what others store there later can be seen, and the
  test on RV64 and AArch64 does see such bytes. The device has no way to avoid that.
- UDI 1.01 guarantees far less than 8 MiB of DMA memory in one piece, and the reference
  environment's `udi_dma_limits` promises no more than that, although it allocates more. The
  driver does not ask. It fails to bind if the environment returns nothing.
- There is no EDID and no interrupt. A flip is on the screen at QEMU's next refresh, which the
  driver cannot see.

## Open questions

- The child of `udi_fwcfg` for the files takes one client. While `udi_ramfb` is bound, nobody
  else can read them through UDI. A child for each such device, as `vmcoreinfo`
  has, would solve that.
- `udi_x_display` has no way to offer scanout memory outside a register set to a client that
  wants to map it.
