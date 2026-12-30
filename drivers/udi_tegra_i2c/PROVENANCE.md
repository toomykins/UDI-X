# Tegra20 I2C and Paz00 DVC

The packet register layout, shifts and interrupt bits were checked in
the AC100 Linux drivers/i2c/busses/i2c-tegra.c and U-Boot Tegra I2C
header. The engine submits a one-byte register pointer with repeated
start, then a short read. No general PMIC writes, scanning, DMA, IRQ,
bus recovery or automatic retry. A failed transfer poisons the bus until
external reset and rebind. There are at most 500 polls per packet with
a 10 microsecond PIO delay. No clock or reset register is touched.

The tegra-dvc profile needs exclusive DVC access at 0x7000d000 length
0x200, a prepared 400 kHz bus and clock-frequency 400000, CAR 47,
fast clock PLL_P_OUT3, pads routed and FIFOs reset. The platform must
grant software control with DVC CTRL3 bit 26 set and bit 30 clear,
and controller interrupts masked. Do not bind while hardware voltage
sequencing or another owner uses DVC. Software handoff and timing
remain unverified. Controller IDs 0 and 1 are reserved for the normal
I2C instances. ID 2 (I2C3) is excluded for NVEC.

The recorded hardware probe identifies TPS6586x version 05 at 0x34.
The read-only RTC requires the inherited 1024 Hz count mode. The
five-byte big-endian counter follows a dummy read at 0xc5. Use the
same 2009 epoch as the local Linux drivers/rtc/rtc-tps6586x.c. No
battery validity, alarm or rail control is implied.

The ADT7461 at 0x4c uses the register descriptions in Linux
drivers/hwmon/lm90.c. Read eight bytes at offset zero from the GIO
mapper. These are signed little-endian 32-bit local and remote
temperatures in millidegrees Celsius. Each read checks device ID,
range mode, standby, remote fault and consistency across the split
remote sample. A 36-byte read at zero adds signed millidegree limits
in order local low, high, critical and remote low, high, critical.
The final four bytes are the hysteresis in degrees and raw status,
configuration and conversion-rate registers. Configuration changes
during the sample invalidate it. No threshold writes. Polling is
diagnostic only.
Fan control and thermal protection are platform responsibilities.

External model tests check
synthetic packet headers, RTC epoch, thermal readings, fault handling,
wrong grants, timeout, NACK, arbitration loss and unbind. These tests
do not establish electrical or clock behavior on the AC100.

## Normal controllers

An AC100 hardware run read the ALC5632 codec ID through I2C1 using the
[normal profile](normal.txt). That observation covers neither audio
playback nor the default DVC profile. The `make components` fixture
checks the 16-byte codec snapshot, a NACK and refusal of further reads
after the fault.

Use tegra-i2c once per exclusive nvidia,tegra20-i2c grant. The
tegra20-paz00.dts and tegra20.dtsi bus assignments are fixed. Prepare
the clocks, reset, pins, FIFO and masked interrupts before handing over.
The supplied clock-frequency is the bus rate. The only GIO operation
is a full snapshot read at offset zero. No generic bus access.

* I2C1 at 0x7000c000/0x100, CAR 12, 400000 Hz. ALC5632 at 0x1e.
  The Linux sound/soc/codecs/alc5632.c and .h identify the vendor
  0x10ec, product 0x5c and register layout. The 16-byte result contains
  eight big-endian register values in order 7c, 7e, 02, 04, 34, 3a,
  3c, 3e. This covers identity, speaker and headphone state, digital
  interface and power state. No codec reset, mixer changes or PCM yet.
* I2C2 at 0x7000c400/0x100, CAR 54, 100000 Hz. Supply HDMI DDC power
  and check HPD before requesting a read. No transaction on bind.
  GIO reads at zero accept 128 bytes for EDID 1.x or 256 bytes for
  the base and first advertised extension at address 0x50. Check the
  header, checksums and two matching passes. GIOMAP size reports the
  maximum length, independent of the connected monitor. No segment
  pointer transactions, extension decoding or modesetting.
  Discard the result if HPD changed during the request.

External model tests cover both
synthetic buses, malformed data, packet faults and resource refusal.

## Regulator observations

The tegra-dvc profile also enumerates a tps6586x-rails GIO child after
the ADT7461 child. Read 56 bytes at offset zero for 14 records ordered
SM0 through SM2, LDO0 through LDO9 and LDO_RTC. Each record contains
the nominal programmed millivolts as little-endian u16, then a selector
byte and an enable byte. Enable combines both control bits where present.
Two register passes must agree. These are configuration observations.
They cannot establish live voltage, which DVM bank is active or whether
a regulator has settled. No voltage or enable register is written.

Register mapping and the default selector tables for the recorded 05
part come from Linux drivers/regulator/tps6586x-regulator.c. The
synthetic DVC test checks all 32 SM0 selectors, a secondary enable bit,
a changing configuration, shape errors and write refusal.

I2C1 and DVC also accept clock-frequency 397059 for the actual bus
rate with a verified 216 MHz parent and eight
cycles per bit. I2C2 requires 100000 as before.
