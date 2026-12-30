# Tegra20 GPIO

The AC100 Linux tree's drivers/gpio/gpio-tegra.c and tegra20.dtsi
supply the hardware facts for this shared BSD UDI PIO component.
The seven banks have four 8-bit ports each, 0x80 bytes per bank.
Masked writes use the alias at +0x800. The ordinary register readback
checks only the selected bit. This layout is specific to Tegra20.

## Owner contract

Map the nvidia,tegra20-gpio controller at 0x6000d000, length 0x1000,
as register set zero. Use one zeroed controller in a serialized region
and one zeroed line per grant. Grant only pins owned by this controller.
Each active line requires its own work CB with TG_SCRATCH bytes.
The owner retains control of pad routing, pulls and tristate. No IRQ
dispatch, pinmux changes or shared registration are included.

tg_acquire snapshots the previous function, direction and latch. Output
setup loads the initial value before enabling the output. Input setup
disables drive before selecting GPIO. A return of UDI_OK indicates an
accepted operation. The callback reports completion and may run inline.
If a failed operation leaves tg_claimed true, retain the work CB and use
tg_release to restore the saved state. A failed restore retains ownership
for retry. Do not reuse the CB or line during an outstanding operation.

| Paz00 signal | Pin | Index | Use |
|---|---|---:|---|
| NVEC request | PV2 | 170 | Output, active_low 0 per DT, initial 1. Set 0 to request and 1 to release |
| SD power | PV1 | 169 | Output, high enables power |
| SD detect | PV5 | 173 | Input, active_low 1, debounce in the slot owner |
| SD protect | PH1 | 57 | Input, active_low 0 |

Run sh drivers/udi_tegra_gpio/test.sh. The model executes the PIO subset,
checks ordering and readbacks, tests the four lines together and restores
all eight saved states on each of 224 lines. This checks register logic
only. Pad ownership and real electrical behaviour remain unverified.
