# usb-audio

QEMU's USB sound card through
[`udi_uaudio`](../../../../drivers/udi_uaudio/PROVENANCE.md) and the shared
audio client, on x86-64, RV64 and AArch64. `make check-usb-audio` boots five
times. `audiomap.txt` is the client's manifest for USB functions.

| Boot | |
|---|---|
| plain | Behind `qemu-xhci`, into a WAV file |
| `uhci` | The same behind `piix3-usb-uhci` |
| `ohci` | Behind `pci-ohci`, whose driver has no isochronous transfers. `udi_uaudio` has to refuse |
| `multi` | `multi=on`: 2, 6 and 8 channels, behind `qemu-xhci` |
| `unplug` | Pulled out while it plays, and plugged in again, behind `qemu-xhci` |

All but `unplug` run guest and sound card from QEMU's instruction counter
(`-icount shift=3,sleep=off`), so a pause of the host cannot starve the card.

## Two channels

`wave_check.py` computes the noise that the guest played and compares the
whole WAV file, sample by sample:

* full volume, muted, and a different volume on each channel (within 1, as
  QEMU scales the samples)
* 7 periods of 999 frames, and 2 of 100, which is too short for USB
* an underrun: three periods, silence, then the late ones
* `STOP` within a buffer, and `START` from that buffer's beginning

It runs twice more, on the same data with one sample changed by 1 and with one
frame missing. It must object both times.

The guest checks each buffer's order, length and position, the interrupts and
the time. It reads volume and mute back, also beyond the range and between two
steps, and has 10 bad requests and a short buffer refused. At the end the
driver is unbound while it plays and a drain waits. All buffers come back.

## Six and eight channels

QEMU's mixer garbles more than two channels, so the WAV file is no use here.
`packet_check.py` reads the packets that arrived at the card, from QEMU's own
USB capture (`pcap=`). It checks the alternate settings, the volume of each
channel, the number and size of the packets, and the noise in them. The
capture has only the first 256 of 768 or 576 bytes of a packet. The rest is not
checked. The script also has to notice a wrong sample and a missing packet.

## Unplug

Real time, so an underrun is possible and the sound is not compared. All
buffers and a waiting drain must come back, the client must get an event, and
both drivers must go. The card then has to work again.
