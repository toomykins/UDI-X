# testdevs

Two of QEMU's `pci-testdev` through
[`udi_qtestdev`](../../../../drivers/udi_qtestdev/PROVENANCE.md), on x86-64,
RV64 and AArch64. The second one has the option `membar=64M`.

`make check-testdevs` boots once. The guest has seven checks and `drive.py`
five:

* The functions have a 4 KiB memory BAR and a 256-byte I/O BAR. The second
  one also has a 64 MiB 64-bit BAR. Nothing answers in that, so only its size
  is checked.
* All six tests of both functions run, with the value that the test expects
  and with another one. The device's description and count must be right.
  Meanwhile QEMU traces each write that a device model sees. `drive.py`
  compares address, value and number of all 510 writes with the requests.
* Counts up to 5000 are right. `drive.py` reads the selected test and its
  count from both devices.
* Bad test numbers, counts, lengths and operations are refused, and
  `drive.py` finds the devices as they were.
* While a request of 100000 writes runs, four wait and the next one gets
  `UDI_STAT_BUSY`.
* Unbind during such a request returns three requests, leaves no test
  selected and frees memory. The other function still works.
* Unbind of the other function during a "datamatch-eventfd" test on the I/O
  BAR. Nothing reads the device after the writes, which would empty the
  eventfd. `drive.py` finds their number in `/proc/PID/fdinfo` of QEMU.

The device has no interrupt. Writes that an "eventfd" test takes away before
the device model leave no trace, and the device does not count them. The last
check sees them for one of the four such tests. For the others, the group
shows that nothing arrives in the wrong place, but not that the write was
made.
