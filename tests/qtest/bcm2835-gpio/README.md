# bcm2835-gpio

[`udi_bcm2835_gpio`](../../../drivers/udi_bcm2835_gpio/PROVENANCE.md) on QEMU's
`bcm2835_gpio`, the 54 pins of `raspi2b` and `raspi0`. qtest reports the level of each
output line of the model, which is the outside view of the pins.

    make check-qtest GROUP=bcm2835-gpio

* `raspi2b`, `raspi0`: each pin goes high and low alone, and two patterns cover all.
  Each of the eight functions is set on each pin. After 600 random writes and
  changes of function, and after every one of them, all lines, function registers and
  levels are as the test's own record of them says. Unbinding and binding again change
  no pin.
* `sdcard`: pins 48 to 53 connect the SD card to one of two controllers. With ALT0 on
  all six it answers a command of SDHOST and is gone from the SDHCI controller, with
  five it is not, and as inputs it comes back.
* `registers`: QEMU's trace of register writes shows what the model ignores or cannot
  tell apart. An output has its level before it is one, a pin passes through "input"
  between two functions, and pull resistors are set as the manual says. Two alarms of
  the system timer in the same trace show that both waits for a resistor are there. Pins, banks,
  functions, sizes and operations that do not exist are refused and write nothing, and
  neither do bind and unbind. A block that reads as all ones is refused.
* `inflight`: twelve requests at once all take effect. When an unbind overtakes twelve,
  the driver refuses them all and no pin changes. Twelve that arrive before it are
  served.
* `choice`: of three descriptions, one with too few registers is refused and one of a
  BCM2711 not matched.

`make check-qtest-faults GROUP=bcm2835-gpio` changes a pin behind the driver's back,
gives one of the card's pins another function, and sets another resistor. Each run
must fail.

The model has no interrupts, no pull resistors and no inputs that something could drive.
The level of an input is injected. A chip shows a stored level as soon as the pin
becomes an output. The model's lines move only with the next change of the level, and
the test expects that of them.
