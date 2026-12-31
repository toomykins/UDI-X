# udi_ssif

A driver for the SMBus system interface (SSIF) of a board management
controller (BMC), as in QEMU's `smbus-ipmi`. It is a client of
[`udi_i2cbus`](../udi_i2cbus/PROVENANCE.md) and offers the same operation as
[`udi_ipmi`](../udi_ipmi/PROVENANCE.md).

## Sources

The code is original. SSIF is chapter 12 of the IPMI 2.0 specification,
revision 1.1. The specification itself was not at hand, as Intel's server
refused the download. The facts come from

* the SMBus commands, block markers and limits in EDK2's `IpmiSsif.h`, which
  names the sections of the specification,
* Linux 6.17's `ipmi_ssif.c`: the 60 ms between attempts and their number, and
  the meaning of the interface capabilities,
* QEMU 9.2's `hw/ipmi/smbus_ipmi.c`, `ipmi_bmc_extern.c` and
  `hw/i2c/smbus_slave.c`, for what the model does.

No code was copied from them. `i2c_client.c` and `gio_children.c` are shared
parts of this project.

## Interface

[`../udi_ipmi/ipmi_gio.h`](../udi_ipmi/ipmi_gio.h), a `udi_gio` operation of
version 0.9. The open questions of `udi_ipmi` apply here too, and these:

* The slave has the `compatible` name `ipmi-ssif`. Linux has no device tree
  binding for this end of an SSIF. The name follows its `ipmi-kcs` and
  `ipmi-bt`. PC firmware describes the interface in SMBIOS (type 38) and ACPI
  (IPI0001), and the host has to translate that.
* `i2c_slave.h`, through which the driver is bound, is a draft as well.

## Behaviour

* Requests of up to 32 bytes take one Block Write, longer ones up to 254 bytes
  several. The driver asks the BMC at bind what it can take. Without an answer
  it refuses requests of more than 32 bytes.
* It looks for the response every 10 ms, until the request's timeout.
* If the BMC does not acknowledge a write, the whole request goes again after
  60 ms, five times in all. Nothing else is repeated, as the BMC may have acted
  on it. A damaged response is read again, three times in all.
* A response does not say to which request it belongs. After a timeout the
  driver waits up to a second for the late one before it sends the next
  request. A response with another NetFn or command is ignored. A late response
  to the same command that takes even longer would be taken for the new one.
* It reads the message flags after a second without requests, and sends an
  event when some are set. SMBALERT# is not used, as the I2C operation cannot
  report it.
* At bind it asks for the device ID. A BMC that is still starting gets ten
  attempts in five seconds. The driver refuses an address where nobody answers.
* Unbind returns all requests with `UDI_STAT_TERMINATED` and does not wait for
  the BMC.

QEMU's slave never refuses a read. Without a response it sends the rest of its
buffer: at first the last block again, then what lies behind it, often a wrong
count. The driver therefore reads a response twice if it is equal to the one
before, and takes a wrong count for "not ready".

## Tests

`make check-ipmi-ssif` with QEMU 8.2.2, x86-64 only, above `udi_i801` on both
SMBus controllers of QEMU's PCs. What QEMU's slave never does is tested above a
BMC that is itself test code: refused writes and reads, damaged responses, and
BMCs that take one or two blocks. See the
[test](../../host/minikernel/groups/ipmi-ssif/README.md).

## Limits

* Never run on hardware. Refusals and damaged responses were only seen from this
  project's own test BMC, which follows the same reading of the protocol as the
  driver.
* No packet error codes (PEC), and no use of the retry command 0Ah.
* The controller must have Block Read and Block Write.
