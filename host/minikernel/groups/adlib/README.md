# adlib

QEMU's `adlib` card through
[`udi_opl2`](../../../../drivers/udi_opl2/PROVENANCE.md), on x86-64. Guest and
sound run from QEMU's instruction counter (`-icount`), so a pause of the host
changes nothing.

`make check-adlib` boots twice: with the card at port 0x388, and as `moved` with
the base 0x240 and 48000 samples a second, where the driver uses port 0x248.
Each boot also declares a card where there is none, which must be refused.

QEMU plays into a WAV file. [`wave_check.py`](wave_check.py) finds seventeen sounds
in it, with silence between them, and checks their lengths and

* nine notes from 10 to 6208 Hz, one on each voice: the pitch to 0.1 % of the
  nearest one that the chip has, and from 110 Hz up the level and that it is a
  pure sine
* a patch with 12 dB less, one with the second waveform, which is half a sine,
  and one where the modulator matters. Its harmonics are compared with the
  formula for FM
* a slow release at the same pitch, which falls evenly in decibels
* nine voices at the same time, each at its level, ended by a reset
* a note after the reset, at the lowest level of the chip
* a note made from register values, and its release by the driver
* a last note that ends with the unbind, and silence after it

The guest checks the answers. After the reset it first plays a note that
must not be heard, as the patches are gone. It sends 13 bad requests and 17 registers that
the driver keeps for itself or that do not exist, 12 requests at once, and 9 more
just before the unbind.

The script runs three times more: with a wrong pitch and a wrong level expected,
and with a click added at the end of the file. It must object each time.
