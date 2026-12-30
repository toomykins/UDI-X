# drivers/udi_bcm2835_rng: provenance

Our own code, BSD 2-clause, "Copyright (c) 2026 the UDI-X port
authors."  No code was copied or translated from Linux, BSD, U-Boot or
QEMU.  The driver is written from register *facts*, listed below with
where each one comes from.  The BCM2835 ARM Peripherals datasheet
(Broadcom, 2012) does not document the RNG block.

## Register facts and sources

| Fact | Source |
|---|---|
| node `compatible = "brcm,bcm2835-rng"`, `reg = <0x7e104000 0x10>`, `interrupts = <2 29>`, no clocks on BCM2835 | upstream device-tree binding `Documentation/devicetree/bindings/rng/brcm,bcm2835-rng.yaml` and `arch/arm/boot/dts/broadcom/bcm2835-common.dtsi` |
| bus 0x7e00_0000 maps to ARM physical 0x2000_0000 on the BCM2835 | BCM2835 ARM Peripherals, section 1.2.3 |
| RNG_CTRL at 0x0, bit 0 enables the generator | widely published register names and offsets (Raspberry Pi community register lists; the Linux and Raspberry Pi kernel register definitions, used as a fact source only) |
| RNG_STATUS at 0x4: bits 31:24 = 32-bit words ready to read; bits 19:0 = warm-up count | same |
| RNG_DATA at 0x8: the next word | same |
| writing a warm-up count (0x40000 in published practice) to RNG_STATUS before enabling makes the generator discard its first numbers, which are less random | same; the value 0x40000 is the published one |
| an interrupt-mask register at 0x10 exists on later versions of this block (other Broadcom SoCs) | same.  It is outside the BCM2835 node's 0x10-byte region, so this driver never touches it, and does not use the interrupt either |

QEMU's `hw/misc/bcm2835_rng.c` (v8.2.2) was read only to diagnose the
tests and list what it does not emulate (below).  It was not used to
write the driver.

## Design

- udi_gio provider, unsized, READ only, like `drivers/udi_viorng`.
  The child is enumerated with `gio_type "entropy"`.
- Polled with a UDI timer.  When no words are ready (warm-up, drained),
  the driver polls again after 1, 2, 4, 8, then 16 ms.  It never spins.
  After 5 s with no data the read fails with UDI_STAT_TIMEOUT.  The
  interrupt is not used: it would only save a few polls, and its mask
  register is outside the node's region on the BCM2835.
- Survives a dead device: RNG_STATUS read as all ones 8 times in a row
  fails the read with UDI_STAT_NOT_RESPONDING.  The driver binds anyway
  and later reads work again if the device comes back.
- Continuous test: a word equal to the one before it is thrown away,
  and 16 in a row fail the read with UDI_STAT_HW_PROBLEM.  This catches
  a stuck generator and a bus that returns all ones.  The test is crude;
  it does not replace an OS entropy pool's own health tests.
- User-visible text is in the udiprops message catalog (201..203,
  through udi_log_write).  udi_debug_printf is only for developer
  traces.
- Unbind refuses queued requests (UDI_STAT_ABORTED), and a waiting
  request too (its timer is cancelled).  It then writes RNG_CTRL = 0
  and frees the PIO handle, trans memory, three gcbs and the buffer
  path before udi_bus_unbind_req.

## External tests on QEMU 8.2.2 raspi1ap

The external tests used both a direct GIO client and a GIO mapper.
Both passed with and without sanitizers.

## What QEMU does not emulate (check on a real Pi 1)

- **Warm-up**: QEMU stores the count but never counts it down.
  RNG_STATUS always says one word is ready, even right after enable and
  even while disabled.  On a Pi 1, check how long the first read takes
  after bind. The timer path is tested only by injecting RNG_STATUS = 0.
- **FIFO depth / rate**: QEMU says exactly 1 word every time.  The real
  count in bits 31:24 and the real data rate are untested.  The driver
  reads at most min(count, 32) words per trans.
- **Enable bit**: QEMU gives data whether or not RNG_CTRL bit 0 is set.
  On a Pi 1, check that RNG_CTRL = 0 at unbind really stops it, and that
  the firmware does not mind.
- **Access width**: QEMU's model asserts (aborts QEMU) on any access
  that is not 32 bits wide.  The driver uses 32-bit accesses only.  The
  harness probe needed four-byte accesses.
- **Interrupt** (`<2 29>`): neither modelled by QEMU nor used.
- **Clock gating / power domain**: none on BCM2835 per the binding.
  Untested.

## Public test

`make check-qtest GROUP=bcm2835-rng` runs this driver against the model of QEMU 8.2.2.
Its [README](../../tests/qtest/bcm2835-rng/README.md) lists the checks and what the model
leaves out.
