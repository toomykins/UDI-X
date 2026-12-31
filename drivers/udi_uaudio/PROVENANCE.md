# udi_uaudio

A driver for the playback half of USB Audio Class 1.0 devices. It has been
tested in QEMU only, with its `usb-audio` device and with sound cards that a
test script plays, never on hardware.

## Sources

The code is original. The facts come from

* the USB 2.0 specification, chapter 9, and the public Audio Class 1.0
  interface: descriptors, feature unit requests, volume in 1/256 dB, packet
  sizes of rates that are no multiple of 1000,
* reading `hw/usb/dev-audio.c` in QEMU 9.2: which packets, requests and
  alternate settings the emulated card takes. The test's own card follows
  `hw/usb/redirect.c` and the public usbredir protocol,
* reading the host controller drivers and interfaces in this tree.

No code was copied from QEMU, which is GPL.

## Match

AudioControl interfaces (class 1, subclass 1) with protocol 0, which is Audio
Class 1.0. QEMU's card (46f4:0002) has the undefined protocol number 4 and is
matched by its IDs as well. The driver then claims the first AudioStreaming
interface with a usable setting. It refuses to bind if there is none, or if
the header is not of version 1.0.

## Interface

A `udi_x_audio` 0.91 provider with one child:

| | |
|---|---|
| Endpoint 0 | Playback in S16 or packed S24, with the channels and rates of the alternate settings |
| Periods | 16 to 8192 frames, at most 32 of them |
| Terminal 0 | The output terminal that the stream leads to |
| Controls | The volume and the mute of the feature units on the way, for each channel if the device has that, otherwise for all |

* Up to 8 transfers of 1 to 8 packets (1 ms each) are queued. `OPEN` returns
  this distance as `transfer_frames`. If the client's periods are too few for
  it, `OPEN` raises `periods`.
* A late client hears silence. Lost packets are not repeated. Both are
  counted, reported as an XRUN event and marked with `DF_DISCONT`.
* `STOP` keeps the buffers that were not played to the end. `START` plays them
  again from the start of the buffer, and the position restarts at 0.
* A volume is rounded to the steps that the device reports, counted from its
  minimum. The answer to `SET` is what the device says afterwards.
* A device that is pulled out ends every request with
  `UDI_STAT_NOT_RESPONDING`, and the client gets a gone event.

Open questions for the interface: an endpoint has one set of formats, channel
counts and rates, but a USB device can have others in each alternate setting.
The driver reports the union, and `OPEN` refuses combinations that do not
exist. `n_fmtsets` might be meant for this.

## Host controllers

| | |
|---|---|
| xHCI | Works |
| UHCI | Works |
| OHCI | `udi_ohci` has no isochronous transfers. The driver says so and does not bind |
| EHCI | Not usable: a full-speed device needs a companion controller, or split isochronous transfers behind a high-speed hub, which `udi_ehci` lacks |
| DWC2 | `udi_dwc2` has no isochronous transfers. Not tried |

The driver goes by `max_isoc_pkts` in the bind acknowledgement.

## Tests

`make check-usb-audio`, `make check-usb-audio-rv64` and
`make check-usb-audio-arm64` with QEMU 8.2.2 and `-device usb-audio`, also
with `multi=on`, and with sound cards written in Python behind
`-device usb-redir`. See the
[test](../../host/minikernel/groups/usb-audio/README.md).

## Limits

* No recording, no MIDI, no Audio Class 2.0, no high speed, no suspend.
* Asynchronous endpoints are skipped, because the driver does not read their
  feedback. Some sound cards have nothing else.
* Only discrete rates that `udi_x_audio` has a name for, or a continuous
  range.
* With several paths from the stream to an output the first one is taken.
  Mixer, selector and processing units stay as they are.
* Seen only with the Python cards: S24, a choice of rates and the sampling
  frequency request, rates that are no multiple of 1000, a volume for all
  channels, a mute for each channel, several units and streaming interfaces,
  malformed descriptors, a lost packet, requests that the card refuses.
* Never run: a stream that ends because no packet gets through, mixer,
  processing and extension units, and a client that goes without an unbind.
  The last one was tried by hand with a changed test client.
