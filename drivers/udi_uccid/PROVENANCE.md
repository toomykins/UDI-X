# udi_uccid provenance

Original UDI-X code under BSD-3-Clause for USB smart card readers of the CCID
class. Facts come from these documents. No code was taken from them:

- "Specification for Integrated Circuit(s) Cards Interface Devices" 1.1
  (USB-IF, 2005): descriptors, messages, errors and the abort sequence
- ISO/IEC 7816-3 terms for T=0 commands and answers to reset
- QEMU's `hw/usb/dev-smartcard-reader.c`, `ccid-card-passthru.c` and
  `ccid-card-emulated.c` (GPL and LGPL), read for the behaviour of the models.
  The source that was read is from 9.2.50; the tests ran on 8.2.2.

## Interface

UDI has no smart card metalanguage. The driver is a `udi_gio` provider with
custom operations, described in [uccid_gio.h](uccid_gio.h), a draft. Whether
card readers should get a metalanguage of their own is an open question.

## Devices

Only 08e6:4433 matches, the Gemplus ID of QEMU's `usb-ccid`. Another reader
needs a line in `udiprops.txt`, and the driver then refuses it unless it

- runs at full speed, with bulk packets of 64 bytes,
- works at the TPDU level,
- has one slot, or is used with its first slot only,
- finds voltage, clock and bit rate by itself and takes the parameters from
  the ATR.

## Limits

- A card command times out after 10 s, or the client's own limit. A time
  extension from the card does not make this longer.
- `udi_usbd` does not implement `UDI_USBDI_PIPE_RESET_DEVICE`, so the driver
  cannot reset a reader that hangs.
- If a reader refuses to abort a command, its answer may come later. The
  driver tells it from others by its sequence number, which has 8 bits and
  starts over with each bind. At unbind the driver waits up to 1 s for such an
  answer. If the card is silent for longer and the driver is bound again
  without replugging, the old answer can be taken for that of a new command
  with the same number. The same is possible 256 commands later.
- On UHCI the driver learns of unplugging from failed transfers. It gives up
  after six in a row and logs each.
- T=1 commands are passed on as they are. The driver does not build T=1 blocks.
- No PIN pads, secure messages, escape commands, mechanical functions or
  clock control. SUSPEND and RESUME are acknowledged without any action.

## Tested

QEMU 8.2.2 on x86-64, RV64 and AArch64 behind `qemu-xhci`, `piix3-usb-uhci`
and `pci-ohci`, with the group
[`uccid`](../../host/minikernel/groups/uccid/README.md). `ccid-card-passthru`
had a script as its card, and `ccid-card-emulated` a key and certificate made
for the test, behind `qemu-xhci` only.

In the full source, `sh drivers/udi_uccid/test.sh` runs the driver in a Linux
process with a random client, reader and bus driver, written for this from the
CCID specification. The reader there also accepts aborts, asks for more time,
halts its endpoints and sends malformed messages. This shows that requests,
control blocks and timers are handled correctly. It says nothing about real
readers.

Findings about QEMU's models:

- They stall the abort request, so the driver always takes the refused path.
- The answer to GetParameters has dwLength 0 but carries the parameters.
- The thread of `ccid-card-emulated` waits for a signal without looking for
  work first. A command that arrives just before is not answered until the
  next one. The test repeats a step after a timeout, and says how often.

Not tested:

- a real reader
- a successful abort, time extensions, halted endpoints and the hardware error
  report on the interrupt endpoint, except in `test.sh`
- exchanges with a T=1 card. Only its ATR was read.
