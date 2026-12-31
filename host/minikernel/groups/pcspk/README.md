# pcspk

The speaker of QEMU's PCs, `isa-pcspk`, and channel 2 of their timer, `isa-pit`,
through [`udi_pcspk`](../../../../drivers/udi_pcspk/PROVENANCE.md), on x86-64. Both
belong to the machine. Guest and sound run from QEMU's instruction counter
(`-icount`), so a pause of the host changes nothing.

`make check-pcspk` boots four times: on `pc`, on `q35`, on `pc` without a sound
backend (`mute`), and with two false speakers (`refused`). In the first three the
guest checks that

* the speaker is found, and refused at a port where there is none
* six tones from 18.2 Hz to 15 kHz, and the rests between them, take as long as
  asked and leave the speaker off
* a tone without a time goes on. The timer's output at port 0x61 has 200 edges in
  200 ms at 500 Hz
* a new tone, or silence, ends a tone of 10 seconds, which is reported as aborted
* eight bad requests are refused and do not disturb the tone that sounds
* an unbind during a tone of a minute ends it and switches the speaker off.
  Channel 0, the kernel's clock, still has its mode and still runs

QEMU plays into a WAV file with the speaker's own format. [`wave_check.py`](wave_check.py)
computes the timer's count for each of the twelve tones again and compares pitch
(0.06 %), length and order. Nothing else may be in the file. QEMU writes nothing
while the speaker is off. Lengths are checked to 5 ms and half a period, but QEMU
adds up to 40 ms to the first tone and keeps up to 45 ms of the last. The guest's own times are exact to 5 ms.

In `refused` the scratch registers of two serial ports stand in for port 0x61.
They keep their bits, but one starts no timer and the other device has none. The
driver must refuse both, for the right reason, and leave gate and speaker off
and the bits of the NMI masks as they were.

The script runs twice more with a first tone that should be 0.5 % higher or 60 ms
longer. It must object both times.
