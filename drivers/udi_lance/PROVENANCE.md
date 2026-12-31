# udi_lance

A `udi_nic` driver for the 10 Mbit/s Ethernet of Sun's sun4m workstations: a
LANCE (Am7990, or NCR's compatible 92C990 core) behind the Ethernet half of a
DMA2 controller. Sun calls the two `le` and `ledma`, QEMU `lance` and
`sparc32-ledma`.

## Sources

The code is original, except that `am7990.c` was derived from this project's
[`udi_pcnet`](../udi_pcnet/PROVENANCE.md), with which it shares `lance.c`: the
initialization block, descriptor rings, frame buffers and hash filter. Facts about
the hardware come from

| Source | Facts |
|---|---|
| NCR, *NCR92C990 Ethernet/IEEE 802.3 LAN Controller* | Registers and descriptors of the LANCE |
| NCR, *DMA2* and *NCR89C100* | Registers of the DMA2, its reset, buffering, errors and upper address bits |
| Linux 6.17.7 `drivers/net/ethernet/amd/sunlance.c` (GPL, read only) | The setting of CSR3, the byte order in memory, the name `le` |
| QEMU `hw/net/lance.c`, `hw/net/pcnet.c`, `hw/dma/sparc32_dma.c`, `hw/sparc/sun4m_iommu.c` | What the models do, checked by running QEMU 8.2.2 |

No code was copied from Linux or QEMU.

## Interface

`udi_nic`, on the platform bus (`udi_x_platform`). Register set 0 is the LANCE,
register set 1 the 16 bytes of the DMA2 for Ethernet, interrupt 0 their common
interrupt. The environment maps DMA memory through the IOMMU.

Open questions, as the platform binding does not answer them yet:

* The LANCE has no address PROM. The driver takes its station address from the
  attribute `local-mac-address`, an array of 6 bytes named after the Open
  Firmware property. On a sun4m machine the environment has to take it from the
  IDPROM. The driver does not bind without it.
* Open Firmware gives the node the name `le` and no `compatible` property. The
  driver matches the name in place of `compatible`.
* `ledma` is the parent node of `le`. Here its registers are passed with the
  child.

## Behaviour

* 32 descriptors to receive and 16 to send, all frames are copied. Frames of 14 to
  1518 bytes without FCS are sent, short ones padded with zeroes. Received ones
  with an error or a wrong length, or longer than a buffer, are dropped and
  counted once.
* The LANCE has 24 address bits. The DMA2 adds the upper 8, the same for all of its
  memory. The driver sets them. If its 25 pages do not agree in them, it does not
  bind.
* The DMA2 raises the interrupt for the LANCE and for memory errors. The interrupt
  preprocessing looks at the DMA2 only and turns the interrupt off there. The
  driver then reads the causes from the LANCE and turns it on again.
* Each start resets both chips. A new address, filter or mode needs one. So do a
  memory error, a transmitter or receiver that is off, and frames that wait for
  three seconds. Frames not yet sent are sent afterwards.
* The LANCE does not know the state of its link. It is reported as up until two
  frames in a row found no carrier. From the first such frame on, the driver sends
  one of 60 bytes to its own address each second, of type 0x9000 (Ethernet's
  configuration test), until one gets out.
* The choice between the twisted pair and the AUI port stays as the firmware left
  it.
* The DMA2's options for more speed are off: larger bursts, and no write-back or
  invalidation of its buffer on register accesses.
* Multicast addresses go through a hash of 64 bits, so that others can pass.

## Tests

`make check-qtest GROUP=lance` with QEMU 8.2.2, on `SS-5` and `SS-20`. See the
[test](../../tests/qtest/lance/README.md).

## Limits

* Never run on hardware.
* The model has no buffer in the DMA2, no memory errors, collisions or cable
  choice, and does not check the settings ACON and BCON of CSR3. It accepts
  the upper address bits as a 32-bit register. NCR describes 8 bits there and
  Linux writes all 32, as this driver does.
* Not supported: `le` without a DMA2, as in sun4c machines and on SBus cards, and
  the `lebuffer` of some cards. Neither exists in QEMU.
* The missed frames are counted once per interrupt. The LANCE has no counter.
