# sunxi-misc

[`udi_sunxi_timer`](../../../drivers/udi_sunxi_timer/PROVENANCE.md) and
[`udi_sunxi_sysreg`](../../../drivers/udi_sunxi_sysreg/PROVENANCE.md) against five of QEMU's
Allwinner models.

    make check-qtest GROUP=sunxi-misc

| Cases | Board | QEMU device |
|---|---|---|
| `h3-timers`, `long` | `orangepi-pc` | `allwinner-A10-timer` |
| `a10-timers`, `refusals`, `inflight`, `odd-timers` | `cubieboard` | the same |
| `r40-timers` | `bpim2u` | the same |
| `fuses` | `orangepi-pc` | `allwinner-sid` |
| `h3-control` | `orangepi-pc` | `allwinner-h3-sysctrl` |
| `cpus` | `orangepi-pc` | `allwinner-cpucfg` |
| `r40-control`, `r40-control-dt` | `bpim2u` | `allwinner-sramc-sun8i-r40` |

* Timers run once and repeat. Interval and control register are compared with the test's
  own arithmetic, and expiries, events and times with QEMU's virtual clock. `long` has
  periods up to 6 hours and needs every prescaler.
* Late interrupts, interrupts that outrun the driver's region, a timer that the firmware left
  running, and other devices on a line.
* `inflight` unbinds with 12 requests and a running timer.
* All parts of a chip ID that is given to QEMU are read. A slow and a dead fuse
  controller are injected, and unbind ends a request that waits.
* 200 random changes of each register that has bits to change, against the test's own
  record. Reserved bits keep their value. Every other address is refused.
* The driver writes no register of the CPU configuration, as QEMU's trace shows.

`make check-qtest-faults GROUP=sunxi-misc` changes an interval, a fuse or a register behind
the driver's back, or drops the interrupts, and must fail.

QEMU does not connect the R40's timers 2, 4 and 5 to its interrupt controller. There they are
only started and stopped. Its H3 has version 0, so another value is injected. The case
`cpus` looks for guest errors itself, because the trace is in the same log.
