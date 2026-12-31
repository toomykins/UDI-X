# fwfb

A framebuffer that somebody has set up before UDI starts, through
[`udi_fwfb`](../../../../drivers/udi_fwfb/PROVENANCE.md). The guest announces each drawing
on the console. `scene.py` of [`bochs-vga`](../bochs-vga/README.md) draws the same into
its own picture and compares every pixel with a screendump.

| Boot | On | Who made the framebuffer |
|---|---|---|
| plain | x86-64, RV64, AArch64 | The test kernel. **No firmware** |
| `fault` | x86-64, RV64, AArch64 | The test kernel, and it lies |
| `uefi` | x86-64 | OVMF, 1024x768 in 32 bits on `bochs-display` |
| `uefi` | AArch64 | AAVMF, 800x600 in 32 bits on `ramfb` |
| `uefi-800` | x86-64 | OVMF, 800x600 in 32 bits |
| `uefi-ramfb` | x86-64 | OVMF, 800x600 in 32 bits on `ramfb`, in RAM that the memory map calls reserved |
| `bios24` | x86-64 | SeaBIOS with VBE, 1280x1024 in 24 bits on `VGA` |
| `bios16` | x86-64 | SeaBIOS with VBE, 1024x768 in 16 bits on `VGA` |
| `usb` | x86-64 | OVMF, from the image for a real PC, see below |

There is no UEFI firmware for RV64 on the machine that these tests were written on, so RV64 has
no test with firmware.

## The plain boot

The kernel programs `bochs-display` and `ramfb` itself and describes the result, partly
as a boot loader would and partly in a small device tree with a
`simple-framebuffer` node. It checks:

* 800x600 in lines of 848 pixels, 8 pixels and 16 lines into the video memory. The
  picture from before the driver is still there after the bind.
* Full pictures, single pixels and four rectangles in one request. Three times one pixel gets
  a wrong bit, and the host must find that pixel and no other.
* All that the display cannot do gets the right status, and the picture stays: other sizes, formats,
  pitches and offsets, mode off, flips, DPMS, backlight, vblank, bad rectangles and connectors.
* A picture that is drawn in the mapped memory, and a flush without data.
* A flush waits while the driver is suspended. After the resume it is done, and
  the client hears that the picture may be lost.
* Of eleven flushes at once eight are done in order and three are turned away.
* The driver is unloaded and bound again twice, with the same picture and the same heap in use.
* Every word outside the picture is as before: in front of it, behind it and between the
  lines.
* 49 damaged descriptions. `run.sh` wants the right report for each, and the memory must not
  change.
* The checks of `fwfb_desc.h` against 64-bit arithmetic, with 400000 descriptions near the limits.
* 1280x720 in 16 bits, again with a longer stride.
* RGBx and both orders of 24 bits, which the driver converts, on `ramfb`. The bytes in the
  memory are checked too. QEMU cannot show 24 bits with red first, so there the
  memory is all.
* Handover: with eight flushes outstanding the driver is unbound. The first ends early and all come
  back terminated. The memory does not change any more. The node goes away, `udi_bochs_display`
  binds to the same device and draws 640x480, and nobody disturbs its picture.

## With firmware

The first check compares the description with the device's registers, or with what `ramfb` was
told. Drawing, refusals, suspend, queue, rebind and handover follow as above, with a guard area
behind the picture. `ramfb` lies in RAM, where only the rest of a page is left as a guard,
and the group has no second driver for it, so the handover ends with the unbind.

On x86-64 GRUB loads the kernel and passes on the description in multiboot's fields. On AArch64
[`efi.c`](../../kernel/arm64/efi.c) does, as there is no GRUB for it here.
[`uefi_image.py`](../../uefi_image.py) builds the disks. These variants need the packages
`ovmf`, `grub-efi-amd64-bin` and `grub-pc-bin`, or `qemu-efi-aarch64`. `OVMF` and `AAVMF` name
other directories with the firmware. QEMU writes to a copy of the variables file.

All modes of OVMF and SeaBIOS that QEMU 8.2.2 offers have a stride as long as the line. Longer
ones are therefore only in the plain boot.

## fault

* A stride that is one pixel short makes sense, so the driver believes it. The host must find nearly
  all pixels wrong.
* The native driver is bound without the unbind before it, and both draw. The host must
  find the picture spoiled.
* A height and size with eight lines too many. The check of the guard area must fail, and does
  (`GUEST_FAILS=1`).

## On a real PC

**Nobody has done this yet.** The image has only run in QEMU, as a USB drive under OVMF.

    make fwfb-usb            builds build/fwfb-usb.img, 49 MiB
    make check-fwfb-usb      the same, and boots that file in QEMU

The test only draws on the screen and reports on it and on the first serial port (0x3F8, 115200 baud).
The kernel in it does not look for PCI devices, so no driver can find a disk, and it writes
nothing to the USB drive either. `check-fwfb-usb` checks that for the USB drive and
a second disk. The machine's own system and its firmware settings stay as they are.

What it needs: an x86-64 PC with UEFI, and Secure Boot switched off, because nothing here is signed. The kernel
uses the old interrupt controller and timer (8259 and 8254). Some new machines have none. It
then says `no interrupt from the timer` and stops, as it does in QEMU with `pit=off,hpet=off`.

1. Write the image to a USB drive with any program that writes raw images. **This erases the
   drive.** With `dd`, look up the name of the drive with `lsblk` first, as a wrong
   name erases another disk: `sudo dd if=build/fwfb-usb.img of=/dev/sdX bs=1M conv=fsync`.
2. Start the PC from the drive, through the firmware's boot menu. A 64-bit UEFI finds
   `EFI/BOOT/BOOTX64.EFI` by itself.
3. The kernel's log appears for a moment, then a picture: eight colour bars at the top, four ramps
   at the bottom, a fine chequered area, a white frame one pixel wide around everything and
   a panel with text. The panel names the size, and then the checks: another mode is refused, the driver is
   suspended and resumed, and unloaded and loaded again. It counts ten seconds.
4. After "End of the test" switch the PC off with its button.

What to look at: do the bars have the colours that the panel names, are all four sides of the frame
visible, is the chequered area even, and is the text straight? A slanted picture means a wrong
stride, swapped colours a wrong layout. If the log stays on the screen instead, its last
lines have the reason. A photograph of the screen and the model of the PC make a useful report.

GRUB is part of the image, so the image as a whole is under the GPL, version 3 or later. It is built from the
GRUB that is installed and is not distributed here.
