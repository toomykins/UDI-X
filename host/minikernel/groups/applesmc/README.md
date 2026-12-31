# applesmc

QEMU's `isa-applesmc` through
[`udi_applesmc`](../../../../drivers/udi_applesmc/PROVENANCE.md). QEMU has it
only in its x86 programs, so the group runs on x86-64 alone.

The device returns the 64 characters of its `osk` option under two keys. The
launcher makes 64 random hexadecimal digits for each run, gives them to QEMU
and, through fw_cfg, to the guest. They are not a key of Apple's, and the real
one is not needed here. Do not add it.

`make check-applesmc` boots six times:

| Boot | Machine | Difference |
|---|---|---|
| plain | q35 | |
| `pc` | pc | |
| `moved` | q35 | the ports are at 0x340 |
| `defaultkey` | q35 | no `osk` option: the text that QEMU has built in |
| `badkey` | q35 | the guest expects another last character |
| `absent` | q35 | no device |

The first four have eleven checks:

* Both halves of the text arrive exactly.
* The revision and the three keys of one byte have the values from QEMU's
  source. These are constants.
* A value shorter than the buffer comes back with its real length. One that is
  longer is an error, and nothing of it is left over for the next request.
* Bad sizes and unknown operations are refused. The device's registers show
  that nothing reached it.
* A missing key, and two commands that QEMU's model does not have, end with the
  reason from the error register.
* Nine queued requests complete and the tenth gets `UDI_STAT_BUSY`.
* The test writes to the registers behind the driver's back: a command alone,
  half a key, a value that is read in part, and an unknown command. The next
  request succeeds each time.
* While the driver waits, a foreign command makes the device busy for good. The
  request ends with `UDI_STAT_TIMEOUT`, and the next one succeeds.
* The same, but the test completes the foreign command after 200 ms. The driver
  must wait for the answer and take it.
* The driver is unloaded and loaded twice, the second time with a foreign command
  open. It works, and the same heap is in use both times.
* Unbind returns three requests with `UDI_STAT_TERMINATED`, one of them in
  progress, and leaves the device idle.

`badkey` shows that the comparison can fail: the guest must report byte 63.
In `absent` the ports read as all ones. The driver must refuse them three times
without a leak.

The device has no interrupt, so there is none to check.
