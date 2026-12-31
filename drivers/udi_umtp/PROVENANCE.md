# udi_umtp

A driver for USB devices that speak the Media Transfer Protocol. Only QEMU's
`usb-mtp` (USB ID 46f4:0004) is listed in the manifest, and the driver has only
run on that.

## Sources

The code is original. The binding, the endpoint handling and the unbinding
follow this project's other USB class drivers. Facts come from:

* The USB Still Image Capture Device Definition 1.0 with its errata of 2007,
  for the containers, the end of a data phase and the cancel request.
* The Media Transfer Protocol specification 1.1 of the USB Implementers Forum,
  for the operations, the session and the datasets.
* `hw/usb/dev-mtp.c` in QEMU 9.2 (GPL), for what the model does with odd
  requests. No code was copied. QEMU 8.2.2 turned out to do the same.

## Interface

[`umtp_gio.h`](umtp_gio.h) defines a `udi_gio` provider with three custom
operations: a transaction with data from the device or none, one with data for
the device, and reading the device's events. The client chooses the MTP
operation and handles its datasets. The driver has the containers, the
transaction numbers, the session and the error recovery. The interface is
private to this driver, version 0.9.

Open question: files are a poor match for `udi_gio`. A metalanguage for object
stores could also serve cameras and 9P. Until there is one, a client has to
know the `gio_type` attribute, here `mtp`, and this header.

## Behaviour

* At bind the driver cancels whatever is unfinished, reads the DeviceInfo
  dataset and opens session 1. At unbind it closes the session.
* One transaction runs and eight requests wait. The next one gets
  `UDI_STAT_BUSY`.
* A transaction that times out, makes no sense, has more data than the client
  has room for or belongs to a client that unbinds is cancelled, and both bulk
  endpoints are cleared. The session goes on. If the device does not answer
  the cancel request either, the driver gives it up.
* If the device halts the bulk OUT endpoint during the data, the driver reads
  the response, which says why.
* 16 events are kept. Then the oldest is dropped and counted.

## QEMU's device

It needs more care than MTP asks for. The first two mistakes stop the virtual
machine with a failed assertion, as a driver without the checks showed. The
driver makes these checks on every device.

* An object must have the size that was announced for it. The driver refuses
  another one.
* A second `SendObjectInfo` is allowed by MTP. The driver cancels the first
  one before.
* It takes a packet that is not a multiple of 64 bytes for the end of an
  object, and rejects packets below 12 bytes, including the empty one that
  should end the others. The driver adds up to 12 bytes behind the container
  where that helps. Where it does not, the request fails with
  `UDI_STAT_NOT_SUPPORTED` before the device gets anything. With n for the
  object's size and 12 more, these objects cannot be written:
  * at high speed, those of 512 KiB and more if n is a multiple of 64 or
    exceeds a multiple of 512 KiB by less than 12
  * at full speed, all where n is a multiple of 64, and those of 512 KiB and
    more where the remainder is below 12
* At full speed it cuts names if the ObjectInfo ends in certain ways. The
  driver appends zeros to it, which are empty strings.
  With them QEMU does not notice a name that is longer than the dataset, and
  reads the memory behind it, so the driver refuses such an ObjectInfo.
* If it refuses a `SendObjectInfo`, for instance because the store is read
  only, it halts the endpoint instead of saying so. The client gets
  `UDI_STAT_HW_PROBLEM`.
* It does not tell the USB controller about new events. The other controllers
  ask it again all the time, but the xHCI model never does. At bind the driver
  finds out which it is: a bulk IN transfer waits for the answer to a command
  that is sent 20 ms later. If the answer does not come within a second, the
  driver replaces the waiting interrupt transfer three to five times a second.
  It must not do that with the others: an event that arrives while a transfer
  is aborted is lost, as tests with UHCI and OHCI showed.
* It reads operation parameters that were not sent, so the driver always sends
  five.

## Tests

`make check-umtp`, `make check-umtp-rv64` and `make check-umtp-arm64` with
QEMU 8.2.2, behind xHCI, EHCI, UHCI and OHCI. Timeouts are tested with a
UHCI controller that QEMU slows down. See the
[test](../../host/minikernel/groups/umtp/README.md).

## Limits

* An object to be written has to fit into one buffer. Reading in pieces works
  with GetPartialObject, up to 4 GiB.
* Another device would need its ID in the manifest, and a test. The driver
  does not ask for the device status after a cancel or a stall, as the class
  definition wants, because QEMU does not have that request. It does not know
  SendObjectPropList, which some devices need instead of SendObjectInfo.
* Not tested, because QEMU's device never does it: malformed containers, a
  refused cancel request or one without an answer, a session that is already
  open, errors on the interrupt endpoint, empty packets at the end of data in
  either direction, and SuperSpeed.
* Also not tested: a client whose control blocks have no `tr_params`, and the
  device at full speed behind a hub on xHCI.
