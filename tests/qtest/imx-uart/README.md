# imx-uart

[`udi_imx_uart`](../../../drivers/udi_imx_uart/PROVENANCE.md) on five boards. The
test holds the other end of the line.

    make check-qtest GROUP=imx-uart

| Board | Processor | UARTs |
|---|---|---|
| `sabrelite` | i.MX6Q | 1, 5 |
| `mcimx7d-sabre` | i.MX7D | 1, 7 |
| `mcimx6ul-evk` | i.MX6UL | 1, 8 |
| `kzm` | i.MX31 | 1, 2 |
| `imx25-pdk` | i.MX25 | 1, 5 |

UART 1 of each board gets all of these checks:

* Seven line settings, from 50 baud to a sixteenth of the clock. The rate that
  the registers give is within 0.01 % of the one asked for. Eight impossible
  settings are refused and change nothing.
* 1 to 4096 bytes pass each way and are compared at the far end. The driver's
  counters agree. Interrupts arrive, and input does not wait for the driver's
  20 ms poll.
* A break from QEMU is reported. Framing errors, parity errors and an overrun are
  injected into the registers, reported and counted.
* A break of 100 ms sets and clears its control bit, and data waits for its end.
* A DRAIN, a waiting BREAK, one that is under way and a request that has not
  started are taken back one by one, and nothing else is.
* DTR and RTS change their register bits. With RTS/CTS and with XON/XOFF, each
  end stops the other and nothing is lost.
* FLUSH returns queued output, ends a DRAIN and leaves input alone. If characters
  are in the FIFO the driver resets the UART and restores the line.
* A character that a client leaves in the FIFO does not reach the next client.
* DRAIN times out behind an XOFF. Unbind then returns all queued requests and
  turns the interrupts off.

The second UART of each board gets the data and unbind checks. Three more cases
run on `sabrelite`:

* `shared`: interrupts of another device on the line are refused.
* `polled`: without an interrupt the driver works by polling.
* `gone`: the device disappears with requests outstanding. The driver does not
  bind if no UART answers, or if its description lacks a clock or registers.

`make check-qtest-faults GROUP=imx-uart` withholds the interrupts, changes a bit
in each direction, withholds an XON and leaves the lost device in place. Each run
must fail.

The model has no baud rate, sends each character at once and never fills its
FIFO. The full FIFO, the characters left in it, the withdrawn CTS and all receive
errors except the break are injected here. The model interrupts for every
character, so the driver's use of the aging timer is not tested. Neither are
suspend and resume, which this host does not have, a register access that fails
on the bus, and two UARTs at a time: the test client takes only one.
