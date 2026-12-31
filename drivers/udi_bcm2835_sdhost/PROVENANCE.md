# drivers/udi_bcm2835_sdhost: provenance

The "SDHOST" SD card controller of the Broadcom BCM2835, BCM2836 and BCM2837
(Raspberry Pi 0 to 3). It is not the SDHCI controller of the same chips. A
`udi_bridge` child on the platform bus and a `udi_x_mmc` (0.9 draft) provider.

## Origin of the code

Our own, BSD 3-clause. The UDI structure (bind and unbind, the register scripts,
the request queue) follows [`udi_sunxi_mmc`](../udi_sunxi_mmc/PROVENANCE.md), as
far as that is this project's own work. Nothing of its Allwinner programming, which
comes from NetBSD, is in here. No code was copied from the sources below. They
were read for facts about the hardware.

## Hardware facts

The "BCM2835 ARM Peripherals" manual does not describe this controller.

| Fact | Source |
|---|---|
| Register offsets, bits and access widths, the FIFO of 16 words and its count in SDEDM, the names of the state machine's states | Linux 6.17.7 `drivers/mmc/host/bcm2835.c` (GPL, facts only), NetBSD `sys/arch/arm/broadcom/bcm2835_sdhost.c` 1.10 (BSD) |
| Reset by switching SDVDD off and on with 20 ms each, FIFO thresholds of 4 words, "SLOW" set at all times so that the 11-bit divider always applies, card clock = core clock / (SDCDIV + 2) | both |
| No interrupt at the end of a command: SDCMD bit 15 clears. A data interrupt has no status bit, only the FIFO's state. BUSY ends an R1b command, BLOCK a written block | Linux |
| A transfer of several blocks ends in READWAIT or WRITESTART1, and bit 19 of SDEDM leads out of them. Then the controller is idle in IDENT or DATA | Linux |
| R2: SDRSP3 has bits 127 to 96, SDRSP0 bits 31 to 0 with the CRC | both, and the CID in QEMU |
| Node `brcm,bcm2835-sdhost`: one register set, one interrupt, the core clock. Pins 48 to 53 in alternate function 0 | device-tree binding and `bcm283x.dtsi` |

QEMU's `hw/sd/bcm2835_sdhost.c` and `hw/gpio/bcm2835_gpio.c` were read to write the
test and to explain its results.

## Decisions

* **Programmed I/O only.** The SoC's DMA controller can serve the FIFO (request
  line 13). It is a separate device, and there is no interface through which a
  driver could get a channel.
* **Pins and clocks belong to the platform.** The firmware of a Raspberry Pi sets them.
  On most boards it gives the card to one of the two controllers, and the other
  one has the WiFi chip or nothing. Without the pins the slot looks empty.
* **Core clock.** `plat_clock_frequency` should give it. It is 250 MHz on most boards, and
  400 MHz on the Pi 3. Without the attribute the driver assumes 400 MHz: on
  a slower core the card then runs slower than reported, never faster than allowed.
* **The clock cannot stop.** A request for 0 Hz sets the slowest one, and
  commands are refused.
* **The interrupt handler reads SDHCFG** to disable the data interrupt, which would
  otherwise come back until the FIFO is served. NetBSD reads the register as well.
  QEMU returns 0 and logs a guest error. The driver always sets a bit in it,
  so it knows that the 0 is not the register and does not write it back.
* **After an error** the driver takes the block count back, empties the FIFO,
  forces the idle state and sends CMD12 if one was asked for. If the controller does
  not become idle, or a command does not end in 100 ms, it is reset. The card may
  then lose power, which `udi_sdmmc` sees as a card that does not answer.
* **A read must leave the FIFO empty.** Words that are left show that it began with
  old ones, and it fails instead of returning shifted data.
* **CMD23 is not offered.** Linux sends it before reads only and does not say why, and RISC OS
  has a change titled "Suppress use of CMD23 for multi-block SD transfers on SDHOST
  controller" (HAL_BCM2835, merge request 26; only its title was seen). So `udi_sdmmc`
  ends every transfer of several blocks with CMD12, as Linux does for writes.
* Block sizes must be multiples of 4 bytes. The FIFO has no smaller unit.

## Tests

With QEMU 8.2.2, both by `make check-qtest GROUP=NAME`:

* [`bcm2835-sdhost`](../../tests/qtest/bcm2835-sdhost/README.md): with `udi_sdmmc`
  as a disk on `raspi0`, `raspi2b` and `raspi3b`.
* [`bcm2835-sdhost-commands`](../../tests/qtest/bcm2835-sdhost-commands/README.md):
  single commands, requests to refuse, register writes in the model's trace, and unbind
  with commands under way.

## Not tested

The driver has never run on a Raspberry Pi. The model answers every command and
moves all data at once. So these parts have not been shown to work:

* Waiting for the FIFO in the middle of a block.
* The data and BLOCK interrupts of real hardware, and the states other than DATA. The test
  only sees that the driver writes the registers as intended when it is shown them.
* Real CRC errors and timeouts, the timeout register, the clock divider, and 4 data
  lines at 50 MHz. The model ignores all four.
* Counted transfers after a CMD23 that the client sends by itself.
* MMC and eMMC cards, and cards with one data line.
* Big-endian CPUs. The FIFO's words are turned into bytes explicitly.
