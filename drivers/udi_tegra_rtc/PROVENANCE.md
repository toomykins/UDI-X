# Tegra20 internal RTC

The local AC100 Linux tegra20.dtsi supplies the register span and
compatible string. The latch sequence and register offsets follow
the hardware description in drivers/rtc/rtc-tegra.c. The provider
reads milliseconds then shadow seconds in one strict UDI PIO transaction.
The calendar conversion takes an unsigned UTC count from 1970 through
2106-02-07 06:28:15. It cannot determine whether a clock was set.

The platform must supply the RTC clock, exclusive latch access and
register set zero at 0x7000e000 of length 0x100. No IRQ, write, alarm
or PMIC access is required. The UDI metalanguage includes milliseconds.
The original host mapper exports whole seconds.

The `make components` fixture checks latch order, compares 2,048 samples
with `gmtime_r` and exercises invalid milliseconds, write refusal, unbind
and a short register grant. An earlier AC100 hardware run read the RTC.
It did not measure accuracy or test alarms.
