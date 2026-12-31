# hpet

The High Precision Event Timer of QEMU's PC boards through
[`udi_hpet`](../../../../drivers/udi_hpet/PROVENANCE.md). The group runs on
x86-64 only, because no Arm or RISC-V board has the device and QEMU cannot add
it with `-device`.

The kernel uses the 8259, so a timer needs a line below 16. `q35` offers line
8. `pc` offers only line 2, which the 8259 has no use for, so one boot adds
line 5 with `-global hpet.hpet-intcap=0x24`.

| Boot | |
|---|---|
| `hpet` | `q35`, three timers, line 8 |
| `hpet.eight` | `q35`, eight timers with `msi=on`. `setup()` leaves the counter and two timers running, as firmware might |
| `hpet.pc` | `pc`, three timers, line 5 |
| `hpet.noline` | `pc` without the option |
| `hpet.legacy` | `q35`, timer 0 is the kernel's clock |
| `hpet.absent` | `q35,hpet=off` |

A busy host can stop the guest at any point, so the test does not judge by the
kernel's clock. It reads the HPET's registers itself: the comparator says to the
tick when a timer started, and two looks at the counter enclose each answer of
the driver.

The first three boots check:

* In `eight`: the timers left on by firmware, of which one writes messages to
  memory, are off.
* All timers are idle and offer 10 us to 21 s.
* The counter agrees with the ACPI timer over 200 ms, and `drive.py` compares
  it with the host's clock over a second.
* One-shots of 10 us, 1234567 ns and 30 ms on each timer give one event each,
  not too early, and switch the timer off.
* A periodic timer of 5 ms: 40 answers fit between two looks at the counter, and
  there is an interrupt for the events. `drive.py` reads its configuration and
  sees the comparator move by whole periods.
* A period of 10 us, for which the guest can be too slow, is counted right.
* All timers at once with that period, for 400 ms. The driver keeps hearing them.
  An error of one tick at each look adds up to more than the time that a
  request takes, so the check of the counts sees it.
* All timers at once, with different periods.
* A second start begins from zero. After a stop nothing comes any more.
* A timer is stopped while it has its line up and the 8259 is masked. The next
  timer still interrupts.
* With the interrupt switched off behind the driver's back the events stop.
  So they do come from the HPET.
* The low half of the counter wraps during a one-shot, which causes an
  additional interrupt but no event, and during a periodic timer.
* On line 8: twenty interrupts of the clock chip, which has the same line,
  cause no event. `run.sh` checks that the driver has not claimed them.
* Eighteen bad requests are refused while a timer runs on.
* The driver is unloaded and bound again twice without losing memory.
* Unbind with all timers running and twelve requests on their way. All are
  answered. The timers are off, the counter is as it was found, and `drive.py`
  sees the same. Registers answer at once in this kernel, so the requests that
  end with an error are those that come after the unbind. None waits in the
  driver's own queue.

`noline`: the counter works, the timers refuse to start. `legacy` and `absent`:
the driver does not bind, four times, keeps no memory, and in `legacy` the
kernel's clock goes on.
