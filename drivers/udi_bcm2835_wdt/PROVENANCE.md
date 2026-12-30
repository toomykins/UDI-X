# drivers/udi_bcm2835_wdt: provenance, interface choice, open decisions

Our own code, BSD 2-clause, "Copyright (c) 2026 the UDI-X port
authors."  No code was copied or translated from Linux, BSD, U-Boot or
QEMU.  The driver is written from register *facts*, listed below with
where each one comes from.  The BCM2835 ARM Peripherals datasheet
(Broadcom, 2012) does not document the power-management (PM) block.

## Register facts and sources

| Fact | Source |
|---|---|
| node `compatible = "brcm,bcm2835-pm", "brcm,bcm2835-pm-wdt"`; `reg[0]` = the PM block at bus 0x7e100000 (ARM 0x20100000), size 0x114; the node also has `#power-domain-cells`, `#reset-cells` | upstream device-tree bindings `Documentation/devicetree/bindings/soc/bcm/brcm,bcm2835-pm.yaml` (and the older `watchdog/brcm,bcm2835-pm-wdog.txt`), `bcm283x.dtsi` |
| PM_RSTC 0x1c, PM_RSTS 0x20, PM_WDOG 0x24 | elinux.org "BCM2835 registers" (PM section, which also gives the reset values RSTC 0x00000102, RSTS 0x00001000, WDOG 0) and the widely published register definitions (Linux/Raspberry Pi kernel headers, used as a fact source only) |
| every write must carry the password 0x5a in bits 31:24 | same |
| PM_WDOG bits 19:0 = the counter, in units of 1/65536 s (seconds << 16), so the longest timeout is 0xFFFFF ticks, just under 16 s | same.  NOTE: the task brief said "16 Hz ticks (20 bits)".  The published definition is 1/65536 s per tick, and the driver follows that.  Verify on a Pi 1 (see below) |
| PM_RSTC bits 5:4 = WRCFG; writing 2 (0x20) arms a full chip reset when the watchdog counter reaches zero; other bits are kept | same |
| writing RSTC's reset value 0x102 disarms the watchdog | same |
| PM_RSTS bits 0, 2, 4, 6, 8, 10 hold a 6-bit partition number that the Raspberry Pi firmware reads at boot; partition 63 (bits = 0x555) means "halt" | Raspberry Pi firmware convention as published (the kernel's halt/power-off path; QEMU's model comments it too) |
| PM_RSTS bit 12 = the last reset was power-on; bit 5 = it was a watchdog / software full reset | **believed** from the published HAD* flag names (HADPOR 0x1000, HADWRF 0x20).  Not verified.  The even-numbered "HAD" flags overlap the partition bits, which is why only bits 12 and 5 are used |
| a reset request = PM_WDOG a few ticks (10, about 150 us) plus RSTC WRCFG full reset | the published reboot practice |

QEMU's `hw/misc/bcm2835_powermgt.c` (v8.2.2) was read only to diagnose
the tests and list what it does not emulate (below).  It was not used
to write the driver.

## Interface: GIO custom operations (0.9 draft)

`bcm2835_wdt_gio.h` defines START(timeout ms), PING, STOP, STATUS
(32 bytes: flags, timeout, time left, PM_RSTS at bind, reset reason,
boot partition, PM_RSTS now, max timeout), RESET(partition) and HALT as
UDI 1.01 GIO operations UDI_GIO_OP_CUSTOM+0..5, with UDI_GIO_DIR_*
bits.  tr_params uses the udi_gio_rw_params_t layout (ignored).  Data
is little-endian 32-bit words in data_buf.  Marked **version 0.9 /
DRAFT**.

Why GIO custom ops, not a new metalanguage:

- GIO is UDI 1.01's own metalanguage.  Every UDI environment has it, and
  generic GIO clients (mapper/common/gio and the host test client) carry
  custom ops unchanged.  The layout is fixed-size with no pointers, so
  it is marshallable for cross-process channels.
- The operations are tiny synchronous request/response pairs with no
  streaming and no events, which is what GIO transfers are.
- A new udi_x_* metalanguage means a meta library, a mapper on every OS,
  and a design review, for six operations on one device.

Costs:

- The op codes are private to this driver: a client must include this
  header, and another watchdog driver (Allwinner H3, RK3328, i6300ESB)
  would define its own.
- GIO cannot say "pre-timeout warning" without udi_gio_event_ind
  conventions.
- System reset / power-off are not really "watchdog" operations.  They
  sit here only because the BCM2835 implements them in the same block.
- A GIO mapper limited to READ and WRITE cannot operate this driver.
  The host must also support custom operations with optional data, as
  the external test client does.

### OPEN DECISION W1: a draft udi_x_watchdog / udi_x_power metalanguage?

Should a draft `udi_x_watchdog` (start/ping/stop/status/set-timeout,
pre-timeout event) plus a `udi_x_power` (system reset, power-off, reboot
reason) metalanguage, version 0.9 / draft, replace these GIO custom
operations?  It would mean one interface for every board's watchdog and
a natural home for ACPI/PSCI SYSTEM_RESET/SYSTEM_OFF.  If adopted, this
driver keeps its register code and changes only its child ops.  Until
then the GIO custom ops stand.

## Other open decisions

- **W2: unbind policy.**  Unbinding the GIO client, or the driver, stops
  a running watchdog (STOP is written before the unbind is acked).  This
  is Linux's "close stops it" default without nowayout.  The alternative
  is to keep it armed across a client unbind (nowayout: a crashed client
  then reboots the board).
- **W3: who owns the PM block.**  The upstream node is also a
  power-domain and reset provider (USB, V3D, ISP... power domains via
  the ASB and PM registers).  This driver binds the whole node and maps
  only 0x1c..0x27.  A future power-domain service would need the same node: split by
  register range, or make this driver that service too.
- **W4: a watchdog armed before bind** (by a boot loader) is kept armed.
  The driver reports it as running, with its remaining time as the
  timeout.  Alternative: stop it at bind.
- **W5: reset-reason decoding** (bit 12 power-on, bit 5 watchdog,
  partition 63 halted) is believed, not verified.  The raw PM_RSTS is
  always reported as well.

## What QEMU does not emulate (check on a real Pi 1)

QEMU 8.2.2's bcm2835-powermgt:

- **No watchdog countdown.**  Any PM_RSTC write with bit 5 (0x20) set
  requests a reset *immediately*, whatever PM_WDOG says.  PM_WDOG is
  only a stored value.  So START and PING "reset" the machine at once in
  QEMU.  The tests turn that reset into a paused shutdown (QMP
  `set-action reboot=shutdown shutdown=pause`) to read the registers
  back.  "Time left" never decreases.
- **PM_RSTS is plain storage.**  QEMU never sets the HAD* reason bits; a
  reset puts back 0x1000.  The reason decoding is tested only with a
  value written before bind.
- **Halt**: QEMU shuts down when PM_RSTS bits 11:0 are 0x555 at the RSTC
  write.  On a Pi, the firmware halts at the next boot instead.
- The password is checked (writes without 0x5a are dropped), as on
  hardware.

On a real Pi 1, check:

1. START 2000 with no PING: the board resets after about 2 s.  This
   confirms the 1/65536 s tick unit (and not "16 Hz").
2. PING every second keeps it alive.  STOP disarms it, and the board
   stays up past the timeout.
3. STATUS time-left decreases while armed.
4. RESET reboots, and RESET(partition n) boots partition n where the
   firmware supports it.
5. HALT: the firmware halts (ACT LED behaviour).
6. PM_RSTS after a power-on, a watchdog reset and a RESET request, to
   confirm or correct the reason bits (W5).
7. What the top byte of PM_RSTC / PM_RSTS reads as (the driver masks it
   before writing the password).

## Public test

`make check-qtest GROUP=bcm2835-wdt` runs this driver against the model of QEMU 8.2.2.
Its [README](../../tests/qtest/bcm2835-wdt/README.md) lists the checks and what the model
leaves out.
