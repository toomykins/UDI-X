# Inherited Paz00 PWM backlight

The local AC100 Linux and U-Boot tegra20-paz00.dts files specify
PWM channel zero, a 5 ms period and active-high PU4. They differ in
brightness tables. This driver uses Linux levels 0 through 16. The
duty field and full-scale bit follow drivers/pwm/pwm-tegra.c.

Grant exclusive PWM0 on the Tegra20 PWM controller, register set zero
0x7000a000/0x100, CAR 17 running with the inherited divider. Supply
an already enabled and powered panel and PU4 held high. The driver
does not change gates, panel rails or PWM frequency. Bind rejects
disabled PWM and invalid fields and makes no brightness change.
Read or write one byte at offset zero through the GIO mapper. The
initial read reports the nearest level. Zero sets zero duty, leaving
the output enabled. Every write is checked by readback. A mismatch
blocks further changes until teardown. Unbind restores the exact
initial register, including a non-table duty. Keep ownership and the
clock until unbind completes. A process crash cannot restore state.

The `make components` fixture checks all 17 levels, a readback mismatch
and restoration of the inherited register on unbind. Physical brightness
and the live firmware state remain unverified.
