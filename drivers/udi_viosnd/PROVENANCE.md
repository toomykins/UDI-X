# udi_viosnd provenance

Original UDI-X code under BSD-3-Clause. It uses the shared virtio transport in
`drivers/virtio`.

The messages follow [VIRTIO 1.2](https://docs.oasis-open.org/virtio/virtio/v1.2/virtio-v1.2.html)
section 5.14. Jacks are described there by two registers of Intel's High
Definition Audio Specification 1.0a (7.3.3.31 and 7.3.4.9). The source of QEMU
8.2.2 (`hw/audio/virtio-snd.c`, GPL) was read for the behaviour listed below.
No code was taken from it.

## Mapping to udi_x_audio

* Each PCM stream is an endpoint. U8, S16, S20_3, S24_3, S24, S32 and F32 are
  offered, and all rates but 5512 and 64000 Hz, which the interface has no names
  for.
* Each jack is a terminal with a read-only presence control. A direction without
  jacks gets one built-in terminal of undefined usage.
* Channel maps apply to the stream with the same function group, direction and
  number of channels.
* There is no volume or mute control, because VIRTIO 1.2 has none.
* `bus_type` is `UDI_X_AUDIO_BUS_UNKNOWN`: `udi_x_audio` has no value for a
  virtio function. `function_id` holds the PCI IDs. Whether virtio should get a
  value is an open question for the interface.

## QEMU 8.2.2

* It returns a length of 4 for every control reply, even with a payload. The
  driver clears the reply before each request and accepts that length.
* It answers `NOT_SUPP` to `JACK_INFO` and `CHMAP_INFO` and never sends events.
  The driver works without them.
* `PCM_INFO` reports the channels of the last `PREPARE` as the most. The driver
  asks once.
* Its reset does not take buffers from a stream. The driver always sends
  `RELEASE` before.
* It completes a playback period when its mixer takes it, some time before it is
  heard. Positions are ahead by that much.
* Its mixer waits for each running stream. One that has played its last
  buffer (`DF_LAST`) and gets no `DRAIN`, `STOP` or data makes other streams
  on the same audio backend stand still.
* It takes 127, not 128, for the middle of U8.

## Limitations

* 16 streams, 30 jacks and 32 channel maps. A period fits one 4 KiB page and
  a stream has 2 to 8 of them. All streams of a direction share a queue. With
  its 64 descriptors they have 21 periods together, and `OPEN` may give fewer
  than asked for, or refuse.
* `XRUN_STOP`, mapped rings and linked starts are refused. `NO_PERIOD_ACK` is
  accepted, but every period is acknowledged anyway.
* Positions advance by whole periods and carry no time.
* A control request without an answer for 3 seconds, a bad descriptor number or
  `DEVICE_NEEDS_RESET` takes the device out of service until it is unbound.
* Suspend and resume are acknowledged without action.
* virtio-PCI only.

## Tested

QEMU 8.2.2, `-device virtio-sound-pci` with 2, 3, 4 and 10 streams on x86-64, RV64
and AArch64, with the `wav` and `none` audio backends. See
[the test](../../host/minikernel/groups/virtio-sound/README.md).

Jacks, channel maps, events and most error replies were produced by the test in
guest memory, not by a device. Captured sound was silence or such injected data.
Untested: packed 20 and 24-bit formats and S24, more than two channels, removal
of the device, one without its configuration structure, a stream closed while
its captured data is being copied, big-endian hosts, and any device other than QEMU's.
