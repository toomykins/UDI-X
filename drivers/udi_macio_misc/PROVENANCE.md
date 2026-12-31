# udi_macio_misc

A driver for two small parts of Apple's mac-io chips. An instance is one of them:

| Part | `compatible` | Where |
|---|---|---|
| GPIO cell of KeyLargo, 35 pins | `mac-io-gpio` | QEMU's `mac99` with `via=pmu` |
| NVRAM, 8 KiB | `udi,macio-nvram` | QEMU's `g3beige` and `mac99` |

## Sources

The code is original. Bind, unbind, interrupts and requests are in
[`gio_platform.c`](../common/gio/gio_platform.c), which is new and shared with
`udi_ppc_soc`. It follows `udi_imx_gpio`, by the same authors. The hardware facts come from

* Linux 6.17's `arch/powerpc/include/asm/keylargo.h`, `platforms/powermac/pfunc_base.c`,
  `feature.c` and `nvram.c`: where the pins are, the bits of their registers, and what NVRAM
  the machines have,
* QEMU 9.2's `hw/misc/macio/gpio.c` and `hw/nvram/mac_nvram.c`, and QEMU 8.2.2 itself, for
  what the models do and where the boards have them,
* OpenBIOS' names for the nodes.

No Linux or QEMU code was copied. Apple has not published a manual, so what these sources
do not say is an assumption.

## Interface

One `udi_gio` child:

* GPIO: the operations in [`../common/gpio/gpio_gio.h`](../common/gpio/gpio_gio.h). Pin `n` has
  the register at `8 + n` of the cell. The chip's external interrupts are pins 0 to 17.
  There are no resistors and no other functions.
* NVRAM: `gio_type` "nvram", as `udi_m48t59` has it, with `UDI_GIO_OP_READ` and `_WRITE` of 0
  to 8192 bytes anywhere in it.

The size of the NVRAM's registers says how far its bytes are apart: 2 on `mac99` and 16 on
`g3beige`.

Open questions:

* The node of the NVRAM. OpenBIOS calls it `nvram,flash` on `mac99`. On a real machine
  that is a flash chip, which has to be erased and takes commands, so writing plain bytes
  there would be wrong. The driver has its own name for memory that takes them, and the
  platform has to give it.
* The interrupts of pins 0 to 17 go straight to the interrupt controller. They belong to
  the device behind the pin, whose driver attaches them. This driver offers no edges.

## Behaviour

* Neither bind nor unbind changes a pin. Registers of all ones are refused.
* An output gets its direction and first level in one write. WRITE changes one pin after
  the other, those that go low first. The other bits of a register are kept, such as
  that for interrupts on both edges.
* The NVRAM is moved in parts of 512 bytes, each read back after it was written.
  `UDI_STAT_DATA_ERROR` says that a byte differs. If the client unbinds, the part on its
  way is finished and the rest is not written. The contents, partitions and checksums, are
  the client's business.

## Tests

`make check-qtest GROUP=macio-misc` with QEMU 8.2.2. See the
[test](../../tests/qtest/macio-misc/README.md).

## Limits

* Never run on hardware.
* Nothing in a node for the NVRAM can be checked without writing, so a wrong one is not noticed.
* K2, the chip of the G5, has 51 pins, all of the first kind. Only 35 would be offered.
* Whether real pins need a pause between a write and a read is not known.
* Not tested: a register access that fails, a second client, which is refused, and a
  platform bus that refuses the bind.
* The test environment runs a register list at once, so no unbind has met one inside the
  driver.
