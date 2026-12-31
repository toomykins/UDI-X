# ipmi-ssif

QEMU's `smbus-ipmi` through [`udi_ssif`](../../../../drivers/udi_ssif/PROVENANCE.md),
[`udi_i2cbus`](../../../../drivers/udi_i2cbus/PROVENANCE.md) and
[`udi_i801`](../../../../drivers/udi_i801/PROVENANCE.md), on x86-64 only: the
two SMBus controllers are parts of QEMU's PC boards. The group's `.attrs` tell
the bus driver where the BMC is.

| Boot | BMC | Controller | Passes |
|---|---|---|---:|
| plain | QEMU's simulator | ICH9 on `q35`, interrupts | 8 |
| `outside` | [`ipmi_bmc.py`](../common/ipmi_bmc.py) | PIIX4 on `pc`, polled | 5 |
| `strict` | three in the guest, [`strictbmc.c`](strictbmc.c) | none | 7 |
| `absent` | declared at an address where nobody is | ICH9 | 1 |
| `badfru` | the simulator, with one bit of the FRU image changed | ICH9 | 1, and 1 failure |

The first seven checks of the plain boot are those of
[`ipmi-pci`](../ipmi-pci/README.md), from the same source: the GUID, reading
and writing the FRU data in pieces of 1 to 249 bytes, a message and a watchdog
pre-timeout with their events, refused requests and the queue. The last one
unbinds the driver with three requests outstanding.

With `ipmi_bmc.py`:

* Requests of 3 to 254 bytes arrive exactly, and responses of 3 to 254 bytes
  return, in up to nine blocks. Both sides compare them with patterns.
* A response after 300 ms.
* A response that comes after the request has timed out. The driver drops it,
  and the next request, for the same command, gets its own. When none comes,
  the next request goes after a second.
* A response to another command, and one that QEMU has cut to 255 bytes.
* The whole stack is unbound, from the controller up, while a request waits
  for a silent BMC.

QEMU's slave accepts every write and answers every read. The `strict` boot has
BMCs that do not. They are a test driver in the guest, which takes the place of
the controller, `udi_i2cbus` and the slave, so this boot shows how `udi_ssif`
reacts and nothing about a real bus:

* One BMC takes a single block, one takes two and one any number. The driver
  finds that out, sends requests up to the limit and refuses longer ones. The
  BMC checks the form, the order and the bytes of the blocks.
* Reads are refused seven times until the response is there, and once for longer
  than the request may take.
* A refused write of the first, a middle or the last block begins the request
  again. The BMC sees it once. After five refusals the request fails.
* Blocks of a response that are refused, lost, too short or out of order, and bus
  errors: the response is read again, and the request fails after three times.
* A response without a last block.
* The BMC is unbound while a request waits for it.

`absent` offers the BMC's address three times. The driver must refuse it each
time, leave the bus driver alone and not leak memory.

`ipmi_bmc.py` connects late, so the driver first finds a BMC that is not ready.

`badfru` shows that the comparison can fail: the guest must report the changed
last byte.
