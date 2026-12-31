# udi_hda

A driver for Intel High Definition Audio controllers and their codecs. Each
audio function group gets a `udi_x_audio` child with playback and capture
endpoints, terminals and controls.

## Sources

The code is original and was written from Intel's High Definition Audio
Specification, revision 1.0a. No code from other HD Audio drivers was copied.

The tests and three fixes used facts from reading QEMU 9.2 (`intel-hda.c`,
`hda-codec.c`, `sifive_plic.c`), checked by running 8.2.2:

* Setting RUN starts again at the first buffer descriptor.
* The DMA position is written only while a stream moves data, so the entry
  keeps the previous stream's last position.
* The RISC-V PLIC model latches rising edges only.

No QEMU code was copied.

## Behaviour

* Streams are stereo S16 at 44.1 or 48 kHz with one DMA page per period.
* STOP ends the current period. A playback buffer that was partly played comes
  back with `UDI_OK` and the number of frames played. Capture drops the
  partial period and sets `UDI_X_AUDIO_DF_DISCONT` on the next one that it
  records. START goes on with the next period. The position counts the partial period.
* The interrupt list repeats until `INTSTS` is 0, four times at most.

Open question: `udi_x_audio` says that queued data stays queued at STOP. It
does not say what happens to a buffer that was partly played. The behaviour
above is this driver's choice.

## Tests

With QEMU 8.2.2 on x86-64, RV64 and AArch64:

* `make check-hda`: playback on `intel-hda` with `hda-output`, checked in a WAV
  file. `MK_HDA_MODEL=ich9-intel-hda` selects the ICH9 model.
* `make check-group GROUP=hda-codecs`: capture, duplex, stop and start, overrun,
  controls and unbind with `hda-duplex` and `hda-micro`. See the
  [test](../../host/minikernel/groups/hda-codecs/README.md).

A build with `HDA_QUIRKS` set to `"lpib"` passed the plain `hda-codecs` boot on
x86-64 and RV64. No target repeats this.

## Limits

* Only the first codec function has been tested, with one stream in each
  direction. QEMU's codecs have no jack detection and send no unsolicited
  responses.
* Interrupts use INTx in these tests. MSI has not been tested here.
* After an error on a stream the driver reports it but does not stop the
  stream. QEMU never raises one, so this path has not run.
* `UDI_X_AUDIO_ST_START_LINKED` is not supported.
