# udi_lan9118

A `udi_nic` driver for the SMSC (now Microchip) LAN9118 family of Ethernet
controllers with a built-in PHY, on the platform bus. Frames go through FIFOs,
without DMA.

| Chip | ID | Tested on |
|---|---|---|
| LAN9118 | `0118` | QEMU's model, on ten boards |
| LAN9115, 9116, 9117 | `0115` to `0117` | not tested |
| LAN9215, 9216, 9217, 9218 | `115A` to `118A` | not tested |
| LAN9210, 9211, 9220, 9221 | `9210` to `9221` | only with this ID given to the driver |

It matches `compatible` `smsc,lan9118` and `smsc,lan9115`, which device trees give
for all of these, and then checks the ID.

## Sources

The code is original. Facts about the hardware come from

* Microchip, *LAN9118 High Performance Single-Chip 10/100 Non-PCI Ethernet
  Controller*, DS00002266B, for registers, FIFOs and waiting times;
* `smsc911x.c` in Linux, for the IDs of the other chips and the PHY setting that
  can block their soft reset, and the binding `smsc,lan9115`;
* `hw/net/lan9118.c` in QEMU, read to learn where the model differs.

No code of Linux or QEMU was copied. The state machine, the client side and the
management code follow this project's own `udi_cadence_gem`.

## Attributes

| Attribute | Meaning |
|---|---|
| `plat_reg_io_width` | 4 or 2, the width of the bus. 2 if absent, as in the binding |
| `plat_reg_shift` | Only 0 is supported |
| `lan9118_irq_active_high` | BOOLEAN. `smsc,irq-active-high` of the binding |
| `lan9118_irq_push_pull` | BOOLEAN. `smsc,irq-push-pull` of the binding |

The last two are this driver's own. No bus of this tree derives them from a
device tree yet. If one is absent, the interrupt output stays as firmware has set
it, which survives a soft reset. The chip's default is active low, open drain.

## Behaviour

* The station address is the one in the chip, from its EEPROM or set by firmware.
  Without one the driver does not bind. At unbind it sets the address again.
* Every start of the MAC begins with a soft reset, as errors of the FIFOs need
  one. Up to 8 frames are in the transmit FIFO.
* The preprocessing of an interrupt switches all of them off, and the driver
  switches them on after it has emptied the FIFOs.
* Frames for which the client has no buffer stay in the chip, which drops the
  next ones when its FIFO is full.
* Once a second it reads the PHY, the counter of lost frames and MAC_CR. It resets
  the chip after a FIFO error, if someone has switched the MAC off, or if no frame
  has been sent for three seconds. Frames whose status was not seen are sent
  again, in order, so one may arrive twice.
* Damaged frames and those over 1518 bytes without FCS are read and dropped.
* Frames wait while the link is down.
* Multicast requests give the full set of addresses, starting at index
  `indicator`. A 64-bit hash selects them, so others can pass.

## Limits

* It has not run on hardware.
* The internal PHY only. The LAN9115 and LAN9117 can use another one.
* No WORD_SWAP: a 16-bit bus whose halves are exchanged is refused.
* No flow control, checksum offload, wake-up or power saving.
* The link is polled, so a change is seen within a second.

## Tests

`make check-qtest GROUP=lan9118` with QEMU 8.2.2. The
[test](../../tests/qtest/lan9118/README.md) says what the model leaves out. On
hardware the end of a transmission is an interrupt that this model never raises.
