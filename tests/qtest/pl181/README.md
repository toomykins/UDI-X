# pl181

[`udi_pl181`](../../../drivers/udi_pl181/PROVENANCE.md) with `udi_sdmmc` on
`versatilepb` and `vexpress-a9`: 64 MiB SDSC and 4 GiB SDHC cards. The driver
moves all data through the controller's FIFO.

    make check-qtest GROUP=pl181

| Case | Checks |
|---|---|
| `sdsc` | Reads and writes of 1 to 64 blocks equal the image file, and the blocks around them stay as they were. Reads past the end are refused. Single injected CRC errors, timeouts, overruns and underruns are repaired by a repeat, and an overrun or underrun halves the card clock. A lasting error is reported. Unbinding with a read under way, and binding again |
| `sdhc` | The same data checks and the unbind |
| `vexpress` | `sdhc` on the other board |
| `two` | Both controllers of the board, each with its own card and interrupt |
| `polled` | No interrupt is described, so the driver's timer does the work |
| `empty` | No card. A PL180 is accepted by its ID registers (one byte injected), another PrimeCell is not |
| `removed` | The card is pulled out. Reads and writes then fail |

[`pl181-slot`](../pl181-slot/README.md) checks the driver without `udi_sdmmc`.

`make check-qtest-faults GROUP=pl181` changes one bit on the card, changes one of
what was written, and withholds the interrupts. Each run must fail.

## What the model leaves out

* Time on the card bus. Data is there at once, so the FIFO never runs over or
  empty. `pl181-slot` hides it for a while to make the driver wait.
* CRC, data timeouts, start bit errors and the response's command index. The
  errors are injected into the status register.
* The clock enable, power and bus width settings have no effect.
* The card detect and write protect signals go to the board's system registers,
  which the driver does not see. It does not notice a new card until it is bound
  again.
