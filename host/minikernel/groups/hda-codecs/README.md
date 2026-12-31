# hda-codecs

Capture, and capture next to playback, through
[`udi_hda`](../../../../drivers/udi_hda/PROVENANCE.md) on x86-64, RV64 and
AArch64. The older `hda` group covers playback with `hda-output`.

`make check-group GROUP=hda-codecs` boots four times:

| Boot | Controller | Codec |
| --- | --- | --- |
| plain | `ich9-intel-hda` | `hda-duplex`, line out and line in |
| `micro` | `ich9-intel-hda`, on q35 for x86-64 | `hda-micro`, speaker and microphone |
| `nomixer` | `intel-hda` | `hda-duplex,mixer=off`, without volume controls |
| `badinput` | `ich9-intel-hda` | `hda-duplex` with one wrong input sample |

## The other end of the cable

QEMU's `none` backend records silence and `wav` cannot record. This group
uses `-audiodev dbus` in peer-to-peer mode. `drive.py` connects over private
socket pairs, supplies every recorded frame and receives every played one.
No bus daemon and no sound device of the host take part.

QEMU needs its D-Bus modules for this. On Ubuntu they are in the package
`qemu-system-modules-opengl`. Without them the group fails and says so.

In the signal, the left sample is the frame's number and the right one a hash
of it, so any lost, repeated or altered frame shows.

## Checks

Three boots have eleven checks in the guest:

* The function has a playback and a capture endpoint for stereo S16 at 44.1
  and 48 kHz, with the expected controls.
* Volume and mute keep their values.
* Unsupported rate, channel count and ring size, an endpoint in use, a
  playback buffer on a capture stream and STOP before START are refused.
* 43 periods at 48 kHz and 40 at 44.1 kHz arrive complete and in order, with
  at least one interrupt per period, in the expected time.
* Capture stops in mid-period and goes on, three times, and once between two
  periods. Only the dropped rest of the period and the codec's buffer may be
  missing, and the next buffer is marked.
* Without buffers, capture drops whole periods, counts them, posts an event
  and marks the gap.
* 40 periods play while capture runs, without a gap in either.
* Playback stops in mid-period and goes on with the next period. After a stop
  behind the last buffer, the end of the stream is not an underrun.
* The streams give back all their memory.
* Unbind with both streams running returns every buffer, and interrupts stop.

`drive.py` also checks the played frames, the sample formats and the gains
that reach the codec. QEMU ignores the pin's output switch, so nothing
outside the driver shows the playback mute of `nomixer`.

In `badinput`, `drive.py` flips one bit in frame 20000. The guest must report
exactly that frame.
