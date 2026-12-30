# Paz00 NVEC input module

This directory contains a C90 core, UDI PIO/input adapter and platform module. It serves
the Tegra20 I2C target role only. The EC owns the bus. Registration is local to the nvec build profile.
The tests here use a model. An earlier physical AC100 run exercised the
keyboard.

## Evidence

- Measurements on AC100 firmware
  01.20.00 / f9 captured the handshake, the 33 µs delay, the two
  keyboard enables around a PS/2 reset, observed key packets and the
  need to disable and reset I2C3 at bootloader handoff.
- Linux arch/arm/boot/dts/nvidia/tegra20.dtsi and tegra20-paz00.dts
  describe I2C3, the request line and the wire address.
- U-Boot drivers/input/tegra-nvec-kbc.c was consulted for register
  semantics, command bytes and ordering. Linux drivers/staging/nvec/
  nvec-keytable.h and nvec_kbd.c were consulted for physical key
  positions and event encoding. The implementation and synthetic peer
  were written here. The core emits HID page 7 changes, with no Linux
  key codes or text translation. Fn and Search are currently unmapped.

## Board and adapter contract

Provide I2C3 at 0x7000c500 (0x100 bytes, little-endian 32-bit accesses),
ICTLR 0x60004200 bit 28 upstream of GIC SPI 92 level high (INTID 124),
DTF routed to I2C3, CAR clock/reset
67 and the fast clock PLL_P_OUT3 (CAR 124). Reserve I2C3 exclusively
for NVEC, with DMA disabled.
Use a 640 kHz controller clock for the 80 kHz bus. The DT slave address
0x8a becomes 0x45 in ADDRESS. Drive PV2 high at rest and low for a request.
Use the Paz00 bootz path that removes the bootloader NVEC driver.
Reset the block before starting. Physical handoff remains unverified.

## NVEC adapter lifecycle

The platform owner must enable both ICTLR and GIC. For TIMERUS at
0x60005010, verify oscillator-specific USEC_CFG at 0x60005014 before
assuming a 1 MHz tick. Elapsed times use unsigned subtraction modulo
2^32. Service must occur within one counter period (about 71.6 minutes).
See the Paz00 boot README and Linux tegra20.dtsi for the resource map.

Use one serialized region. The owner supplies a monotonic microsecond
clock, PV2 control, and ready/stopped callbacks. Provide a work CB with
eight scratch bytes and a separate timer CB. The event index passed to
`nvec_open` identifies an input event CB. The child channel context is
`struct nvec_channel`, with the adapter pointer first. The adapter exposes
`nvec_input_ops` for one combined input child. No shared tables are changed.

- Call `nvec_open` after reset. The adapter maps register set zero and
  queues controller writes. Each PIO write includes a same-register
  readback. For each request callback, complete PV2 output and call
  `nvec_gpio_done` exactly once, including on failure.
- Forward IRQ notifications to `nvec_irq`. The adapter coalesces them
  during outstanding transactions. A 1 ms repeating timer provides
  fallback service and watchdog checks. Both continue after READY.
  The first response waits for a 33 µs PIO delay and checks elapsed
  time independently. An early completion fails closed.
- The ready callback allows input binding. Four event CBs carry key
  changes and a fifth is reserved for GONE. On exhaustion the adapter
  reconciles the held and delivered key sets on return of a CB.
- Call `nvec_close` to stop. Errors also initiate shutdown. The stopped
  callback indicates transport teardown. Retain the adapter until
  pending child allocation and input unbind have also completed.
  Reset I2C3 externally before reopening. The owner must deliver all
  PIO and GPIO completions, including during teardown.

The one-second per-command timeout and 25 ms in-transfer timeout are
software choices. The core cannot detect a wedged controller during an
otherwise idle bus.

## Local verification

Run `sh drivers/udi_nvec/test.sh` from the repository root. It runs the
core and adapter under ASan/UBSan and builds freestanding Cortex-A9 objects.
The adapter test interprets the PIO subset with synthetic registers and
deferred callbacks. It exercises startup, an IRQ during a posted write,
a timer-delivered keyboard event after READY, credit exhaustion, GONE,
unbind, PIO failure, watchdog timeout and an ignored delay. It does
not exercise a live UDI environment or a physical controller.

## Platform module

The nvec profile requires I2C3 at 0x7000c500/0x100 as register set zero
and the GPIO block at 0x6000d000/0x1000 as set one, with PV2 exclusively
assigned and idle high before bind. GPIO writes use the masked alias.
The driver restores the prior state on unbind. Supply plat_clock_frequency
640000 or 639053 (216 MHz divided by 338), one routed interrupt, a microsecond monotonic timer
and a calibrated clock. Use a dedicated IRQ. The bridge preprocessing
program wakes the serialized adapter without reading SL_STATUS. The
adapter is the sole reader for both IRQ and timer service. Treat each
status sample as consumable. Trace existing accesses without extra
diagnostic reads of SL_STATUS or DATA. Bridge acknowledgment can precede
the status read, so allow queued UDI work to run before redispatching a
still asserted level. The timer also services startup
while the environment is still binding. Polling alone cannot establish
that the real hardware timing budget can be met.

AC100 board notes and Linux drivers/staging/nvec/nvec.c describe system status and
lid events. The input page is 0xff4b, usage 1 for closed. The transport
commands for PS/2 use nvec_ps2.c as a protocol reference. After a
successful reset to ID zero, enable standard relative reporting and
request three-byte packets. This is a compatibility mode hypothesis.
Linux uses six-byte auto receive for native Elantech operation. No
absolute coordinates or gestures are claimed. A rejected or malformed
mouse reset leaves keyboard operation available. A controller timeout
still stops the whole transport. Reset I2C3 before reuse.

External model tests cover the full
host UDI stack, synthetic GPIO, startup responses, initial lid, keyboard
and pointer IRQs, unbind and rejection of an invalid controller rate.
The 639053 Hz fixture delivers the first address through IRQ 124 during
blocking bind. It returns 0x0c once and then zero until the target writes
the dummy byte. This reproduces the observed startup failure with the old
two-reader implementation. The fixture models a lost sample without
establishing the silicon's exact read-clear behavior.
Run both a single startup IRQ with timer fallback and one IRQ per
startup sample. An extra IRQ with zero status after bind must leave
the target enabled without writing DATA.

## Broken transfers

On paz00 (2026-12-26) the EC stopped after address and three bytes of a
reply, during startup and later, in about a quarter of the starts. The
driver used to stop for good after 25 ms. The recovery here follows from
that trace and the register use above, not from another driver: a new
address starts a new message at any time, after 100 ms of silence the
target port is set up again, and a request that was lost is repeated.
Sixteen broken transfers in a row, or five for one startup step, still
stop the driver.

## Power telemetry and Caps Lock

The second child provides a read-only GIO snapshot. Use a single 16-byte
read at offset zero through the GIO mapper. Byte 0 is version
1. Bits 0 through 6 of byte 1 indicate which little-endian pairs below
are valid. Disregard bytes with a clear validity bit.

| Bit | Offset | Meaning |
|---|---|---|
| 0 | 2 | AC status word from GET_SYSTEM_STATUS |
| 1 | 4 | Slot flags and percent. Flag bit 0 means present, bits 2:1 are 1 charging or 2 discharging |
| 2 | 6 | Voltage in mV |
| 3 | 8 | Signed current in mA |
| 4 | 10 | Remaining capacity in mAh |
| 5 | 12 | Last full capacity in mAh |
| 6 | 14 | Temperature in tenths of kelvin |

Command numbers, fields and scaling follow the local Linux
drivers/staging/nvec/nvec_power.c. Poll one field every five seconds,
skipping battery details while absent. Values can differ in age by
35 seconds. Idle service and GIO reads expire fields at 35 seconds.
Expiry of slot status invalidates the dependent battery fields. Invalid
pairs are zeroed in the returned snapshot. Optional replies arriving
at or after one second are rejected even without an intervening idle
poll. Keep servicing the controller across timer wrap and rebind after
suspend or an unknown clock gap. There are no
sequence IDs, so a response delayed by a full polling cycle cannot be
distinguished from a fresh one. Do not use this cache for safety cutoff
or charging policy.

Caps Lock uses input SET_LEDS and the single-bit SET_LEDS command
from nvec_kbd.c. The alternate Linux toggle workaround sets three
bits and is unverified here. Timeouts disable further LED commands
until rebind. The separate OEM LED and Wi-Fi GPIO are independent.

## Paz00 OEM LED

The third child, paz00-led, is a separate one-byte write-only GIO
unit. Identify the power and LED children by their sizes (16 and 1).
Write brightness 0 through 8 at offset zero. No write on bind or unbind.
The command bytes 0d 10 45 10 and level come from the AC100 project's
AC100 board notes and Linux drivers/staging/nvec/nvec_paz00.c. The new child
shares the existing transport. It waits for the matching type and
subcommand and a zero status. The actual firmware reply is unverified.
No other OEM request can run concurrently. A timeout blocks further
OEM LED commands until rebind, leaving keyboard LEDs and input usable.
Synthetic tests inject interleaved replies, rejected commands, invalid
levels, timeout and late responses. No speaker command is issued.

## Opt-in Elantech v3

The nvec-elan profile replaces the three-byte relative mouse sequence
with an Elantech probe. Run one NVEC profile only. The local September
probe reports version 0x150500. The PS/2 identification, sliced command
encoding, register 0x10 setting and non-CRC six-byte packet facts come
from Linux drivers/input/mouse/elantech.c, drivers/input/serio/libps2.c
and drivers/staging/nvec/nvec_ps2.c. This profile assumes the NVEC
SEND_COMMAND reply can include the ACK and three GETINFO bytes together.
That grouping and the effect of the physical touchpad toggle need a live
trace. Keep the default nvec profile available.

A mismatched magic response or firmware skips the vendor register
write. A failed register readback prevents pointer enable. Keyboard,
lid and power can still bind after a rejected reply. The existing
transport timeout still applies if firmware stops answering altogether.
The driver converts one-finger motion to relative pointer deltas. A
matched two-finger head and tail drive a wheel, with one detent per
64 raw units of vertical centroid travel. This threshold is provisional.
No tap synthesis or independent multitouch slots.

## Optional two-contact input

The nvec-touch profile uses the same gated Elantech v3 startup as
nvec-elan. Before enabling streaming it queries the firmware ID via
custom PS/2 command 0xf8, selector zero and GETINFO. The coordinate
maxima and v3 head/tail fields follow the AC100 Linux input driver
drivers/input/mouse/elantech.c. Reject missing or unusable maxima.
The reference probe identifies firmware 0x150500. The model's
2048 by 1024 coordinate limits are synthetic.

Report page 13 contact IDs and tip switches, plus page 1 absolute X/Y
scaled to 0..32767 with Y inverted. V3 provides at most two coordinate
pairs. Three fingers report only one pair. Reassign IDs when the number
of points changes. Contact crossing cannot be tracked reliably. Malformed
positions lift held contacts. Gestures and tap policy belong to the client.

For this profile the host input mapper and its consumer must agree on
a trailing 32-bit contact slot. Use a distinct read entry point so an
old consumer cannot silently use a short record. No shared OS registration is included.

The model checks two ordered contacts, scaling, movement, release on
invalid coordinates, firmware mismatch, keyboard continuity and unbind.
