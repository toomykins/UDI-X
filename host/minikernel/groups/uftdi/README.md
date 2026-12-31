# uftdi

QEMU's `usb-serial` and `usb-braille` through
[`udi_uftdi`](../../../../drivers/udi_uftdi/PROVENANCE.md) and the shared
serial client, on x86-64, RV64 and AArch64.

`drive.py` is the far end of both lines, over sockets. It also reads QEMU's
trace of the vendor requests, so settings are checked by what the device was
told. The boots `uftdi`, `uftdi.uhci` and `uftdi.ohci` differ in the USB
controller and have the same 21 checks:

* usb-serial is plugged in while UDI runs. The driver resets it and sets
  9600 8N1.
* 17 sizes from 1 to 10000 bytes go each way, around the limits of a packet
  and of the buffers. All 256 byte values occur, and interrupts arrive.
* Eleven combinations of rate, format and flow control reach the device, and
  data passes with each. The rates include the three special divisors.
* Impossible settings are refused without a request to the device.
* The device stalls mark parity. The driver reports that and sets the old line
  again.
* DTR and RTS reach the device; CTS, DSR and DCD are read from it.
* A break comes after the data that was queued before it. A break from the
  host is reported once.
* XOFF from the host holds data but not SEND_XCHAR. DRAIN times out, FLUSH
  returns the requests, and XON lets later data go.
* `udi_channel_op_abort` takes back a transmit request, a DRAIN, a BREAK that
  waits and one that runs. The rest is sent, and the break ends at the device.
* For a slow reader the driver sends XOFF and then XON.
* Without flow control, a slow reader still gets 65536 bytes intact.
* FLUSH drops what the driver has received.
* 65536 bytes go each way at the same time, and the counters agree.
* The client unbinds with requests waiting. The host has got exactly the bytes
  that the driver reported. Data from before the next bind is dropped.
* usb-serial is unplugged during transfers in both directions. The requests
  fail, the drivers unbind, and every byte reported as sent has arrived.
* usb-braille is plugged in and bound.
* The guest asks it for its identity and serial number, writes 40 cells and
  reads keys, in the Baum protocol. `drive.py` plays a Baum Vario.
* The driver is unbound with 32 requests and a DRAIN waiting.
* Afterwards UDI uses as much memory as before the first plug.

The `badbyte` boot shows that the data comparison can fail. The host changes
byte 1000, and the guest must report exactly that byte.
