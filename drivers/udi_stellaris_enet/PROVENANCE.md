# udi_stellaris_enet

A `udi_nic` driver for the 10/100 Ethernet controller with PHY in the Stellaris LM3S
microcontrollers of Luminary Micro, later TI, on the platform bus. It matches
`compatible` `ti,lm3s6965-enet`. There is no DMA: frames go word by word through a FIFO
of 2 KB in each direction.

## Sources

The code is original. The hardware facts come from

* "Stellaris LM3S6965 Microcontroller Data Sheet", TI, SPMS144I, revision of July 2014:
  chapter 15 for the controller and its PHY, chapter 8 for the user registers of the flash
  controller, which hold the station address of a part as it is delivered;
* `hw/net/stellaris_enet.c` and `hw/arm/stellaris.c` in QEMU, read to learn what the
  model does and leaves out.

No QEMU code was copied. The state machine, the client side and the test follow this
project's own `udi_sun4i_emac`.

There is no device tree binding for this controller. The name in `compatible` is this
project's.

## Resources and attributes

| | Meaning |
|---|---|
| Register set 0 | The controller, 60 bytes |
| Register set 1 | The two user registers, 0x400fe1e0 on the LM3S6965. May be absent |
| Interrupt 0 | 42 on the LM3S6965 |
| `plat_clock_frequency` | The system clock, for the clock of the management port. If absent, 50 MHz, the highest |
| `stellaris_enet_mac_address` | ARRAY8, 6 bytes: the station address |

The station address is the attribute, or that of the user registers, or what firmware has
left in the MAC. Without any the driver does not bind. The attribute is this driver's
own. Common names for such attributes are an open question, as every NIC driver here
has its own.

## Behaviour

* Every start of the MAC empties both FIFOs, which also ends any error. It happens after a
  length in the receive FIFO that cannot be one, if someone has switched the MAC off, if
  the management port hangs, or if no frame has been sent for three seconds. There is at
  most one such restart in a second.
* Frames whose end was not seen are sent again after that, in order, so one may
  arrive twice. A frame that met too many collisions is counted and not repeated.
* The preprocessing of an interrupt switches all of them off. The driver switches
  them on after it has emptied the receive FIFO.
* Frames for which the client has no buffer stay in the FIFO.
* The MAC receives all multicasts or none. The driver compares them with up to 16
  addresses, and with more of them passes all.
* Frames wait while the link is down. The link is polled once a second.
* At unbind the MAC is off and has its first address.

## Limits

* It has not run on hardware.
* The clocks of MAC and PHY, the reset, the LED pins and the crystal are left to
  firmware. `udi_stellaris_sysctl` can switch the first two.
* Only the LM3S6965 is matched. Later parts, which can time-stamp frames, have more
  registers.
* The model has no PHY. Without one the driver takes the link as up with 100 Mbit/s
  and full duplex. The PHY that the tests use is part of the test.
* The PHY's interrupt is not used. Forced speeds cannot be asked for.
* Lost frames are counted once for each look at the status, which has one bit for them.
  Collisions are not reported by the hardware.

## Tests

`make check-qtest GROUP=stellaris-enet` with QEMU 8.2.2, device `stellaris_enet` on
`lm3s6965evb`. The [test](../../tests/qtest/stellaris-enet/README.md) says what the model
leaves out.
