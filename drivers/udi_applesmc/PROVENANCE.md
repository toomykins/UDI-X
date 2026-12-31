# udi_applesmc

A driver for the System Management Controller (SMC) of Intel Macs, at I/O
ports. It reads the values that the SMC keeps under keys of four characters:
temperatures, fan speeds, voltages and so on. QEMU has a small model of it,
`isa-applesmc`.

## Sources

The code is original. Apple has not published a description of the SMC. The
facts come from

* Linux 6.17, `drivers/hwmon/applesmc.c`: the ports, the status bits, the four
  commands and their form, the limit of 32 bytes, the time limits, and that a new
  command ends one that hangs,
* QEMU, `hw/misc/applesmc.c` (read in version 9.2, checked by running 8.2.2):
  the error register and its codes, and the ACPI ID `APP0001`.

No Linux or QEMU code was copied.

## Interface

[`applesmc_gio.h`](applesmc_gio.h) defines a `udi_gio` provider, version 0.9.
Three custom operations read the value of a key, the key with an index, and the
length, type and flags of a key.

Open questions:

* The operations are private to this driver. The temperatures could be channels
  of [`hwmon_gio.h`](../common/hwmon/hwmon_gio.h), but QEMU has no key for one,
  so that could not be tested.
* UDI 1.01 has no binding for the ISA bus. The bus bridge presents the device as
  4150:0001, for `APP0001`. That is a convention of this project's hosts.

## Behaviour

* The driver polls. It looks at the status for 80 microseconds at most and then
  once per tick of 5 ms. A step without progress ends the request after half a
  second with `UDI_STAT_TIMEOUT`.
* If the SMC stays idle for two ticks when it should not be, it has refused the
  command or the value is short. A missing key therefore takes about 10 ms.
* If the SMC is busy when a request starts, the driver waits a quarter of a
  second and then cuts the old command off.
* One request runs and eight wait. The next one gets `UDI_STAT_BUSY`. None is
  repeated.
* The driver binds only if the SMC returns its six byte revision.
* Unbind returns all requests with `UDI_STAT_TERMINATED` and lets the SMC finish
  the command that runs.

## Tests

`make check-applesmc` with QEMU 8.2.2, x86-64 only: `isa-applesmc` on `q35` and
`pc`, at ports 0x300 and 0x340, with and without the `osk` option. See the
[test](../../host/minikernel/groups/applesmc/README.md).

QEMU returns the `osk` option under the keys `OSK0` and `OSK1`. The tests use
random text for it. Apple's real key is not in this tree and must not be added.

## Limits

* Never run on a Mac.
* The driver cannot write a key. QEMU has no write command to test it with, and a
  wrong value for a fan can damage a machine.
* QEMU's model has only the read command and six keys. The key with an index and
  the information about a key were tested only as commands that the SMC refuses.
* The model answers at once. For a slow SMC the test makes it busy behind the
  driver's back, for good or for 200 ms before the value. An SMC that is slow
  between two bytes of a value was not tested.
* Two steps follow what Linux says about real SMCs and make no difference to the
  model: the second look for the busy flag before an argument, and the wait before
  the look for a byte left over.
* Linux drops bytes that follow a value. Here they are `UDI_STAT_DATA_OVERRUN`,
  also for the revision at bind.
* Linux tries for five seconds to set up an SMC that is not ready. This driver
  tries once.
* Untested: a controller that takes no input, more than 256 extra bytes, a failing
  register access, and errors other than an unknown command and a missing key.
* An SMC that is not at I/O ports is not supported.
* QEMU's ACPI table gives the device interrupt 6. Neither the model nor Linux uses
  it, and this driver does not either.
