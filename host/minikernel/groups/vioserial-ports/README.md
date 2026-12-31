# vioserial-ports

The ports of QEMU's `virtio-serial-pci` through
[`udi_vioserial`](../../../../drivers/udi_vioserial/PROVENANCE.md), on
x86-64, RV64 and AArch64. `portmap.c` is a client for several ports, because
the shared `serialmap` serves one. `drive.py` has a socket to each chardev,
compares every byte and reads the state of the ports from `info qtree`.

`make check-vioserial-ports` boots four times. The first boot has a
`virtconsole` and four `virtserialport`s on one device, and thirteen checks:

* Ports 0, 1, 3 and 7 appear with their names. A long name is cut before a
  character of two bytes. Port 9 is beyond the driver's limit and refused.
* 1000 bytes sent to a port that the host has not opened arrive after it
  opens. DCD tells the client.
* 136 KiB go each way over three ports at once, with interrupts.
* Line settings, break, a wrong FLUSH and modem requests to a console are
  refused.
* The host stops reading port 1. Port 3 goes on. DRAIN times out, FLUSH TX
  aborts what the driver holds, and the host then gets exactly the rest.
* The host closes the stalled port three times. Each new reader gets only new
  data. QEMU keeps one buffer each time. The driver's counters of bytes and
  DCD changes agree with the client's.
* A close and a new connection are reported after the 10000 bytes that came
  before them.
* DTR off closes the guest's end in QEMU. Data wait until it is on again.
* The same for a client that unbinds and binds again.
* Port 3 is unplugged with 32 requests outstanding. All are answered.
* Ports 3 and 5 are plugged in. Port 3 is replaced at once, while the old
  child still exists.
* The driver is unloaded with 32 requests outstanding on port 1 and loaded
  again, three times. The heap in use must be the same after each unload.
* It unbinds once more like this, and QEMU sees every port closed.

The `single` boot has a device without multiport support and a modern-only
one with two ports and no event index.

In the `broken` boot the guest's test spoils the ring of port 0 behind the
driver's back, with 32 requests and a DRAIN outstanding on port 1. QEMU then
stops the device and asks for a reset. Every request must be answered
NOT_RESPONDING and each port reported gone once. The driver is unloaded and
loaded, and port 3 carries data again.

The `corrupt` boot shows that the comparison can fail. `drive.py` changes one
byte for port 1, and the guest must report exactly that byte.
