# udi_stellaris_sysctl

The clock gates, software resets and system clock in the System Control block of the
Stellaris LM3S microcontrollers of Luminary Micro, later TI. It matches `compatible`
`ti,lm3s-sysctl`, a name of this project's: there is no device tree binding for it.

## Sources

The code is this project's. The queue of calls, the children for the consumers and the bind
come from `drivers/udi_sifive_prci`, which is under the same licence. The hardware facts
come from

* "Stellaris LM3S6965 Microcontroller Data Sheet", TI, SPMS144I, revision of July 2014,
  chapter 5;
* the system control in `hw/arm/stellaris.c` in QEMU, read to learn what the model does
  and leaves out. No QEMU code was copied.

## Interface

A provider of the `udi_x_clk` and `udi_x_reset` 0x091 drafts for four consumers each. It
needs register set 0, at least 0x10C bytes, and no attributes.

The number of a clock is 32 times the RCGC register plus the bit, so 0 to 31 are in RCGC0,
32 to 63 in RCGC1 and 64 to 95 in RCGC2: I2C0 is 44, port F is 69. 96 is the system
clock. A reset has the number of the same unit's clock. A grant with a unit that the
device capability registers do not have is refused.

## Behaviour

* Nothing is changed at bind. A clock runs and a unit is out of reset while someone holds
  it. When the last holder lets go it stops, or goes into reset, as the drafts say.
* The rate of all units is the system clock, from RCC and RCC2. The PWM unit has a
  divider of its own. The rates of the ADC, the hibernation module and the Ethernet PHY
  are reported as 0, which means unknown.
* The internal oscillator is reported as 12 MHz. It can be off by 30%.
* A register that does not take a change is `UDI_STAT_HW_PROBLEM`.

## Limits

* Never run on hardware.
* The system clock cannot be set: the other drivers learn its rate at bind, and there is
  no way yet to tell them of a new one. The PLL's interrupt is therefore not used.
* The gates for sleep and deep sleep, the brown-out control and the LDO are not touched.
* Port C has the pins of the debugger. Who grants its clock or reset to a consumer cuts
  that off.
* QEMU's gates are only bits: units work without a clock. Its resets always read as 0 and
  ignore writes, so ASSERT fails there. Resets ran only with registers of the test in
  their place. Its system clock is always the PLL's 200 MHz divided by the divider.

## Tests

`make check-qtest GROUP=stellaris-sysctl` with QEMU 8.2.2, device `stellaris-sys` on `lm3s6965evb`
and `lm3s811evb`. See the [test](../../tests/qtest/stellaris-sysctl/README.md).
