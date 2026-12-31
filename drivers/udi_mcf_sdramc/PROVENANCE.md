# udi_mcf_sdramc provenance

Original UDI-X code under BSD-3-Clause.

The MCF5208 manual could not be obtained. The address of the two chip select
registers and the encoding of the size are from U-Boot 2024.01
(`arch/m68k/include/asm/immap_520x.h`, `board/freescale/m5208evbe/m5208evbe.c`) and
Linux 6.17 (`arch/m68k/include/asm/m520xsim.h`), and QEMU 8.2.2
(`hw/m68k/mcf5208.c`) agrees. They were read for facts, and no code was taken from
them. That bits 5 to 19 are reserved, and that sizes below 1 MiB mean "off", are
conclusions from those sources.

## Supported

The SDRAM controller of the MCF5208, `fsl,mcf5208-sdramc` on the platform bus. The
name is ours: no device tree describes this device. The driver reports where the
two chip selects are and how large, as
[mcf_sdramc_gio.h](mcf_sdramc_gio.h) describes. It writes no register, as the system
runs from this memory.

Open question: whether a report of the memory belongs in `udi_gio` at all. No
other metalanguage here has it.

## Tests

`make check-qtest GROUP=mcf-sdramc`, QEMU 8.2.2, `mcf5208evb`. Its
[README](../../tests/qtest/mcf-sdramc/README.md) lists the checks. QEMU has only the
two registers that the driver reads.

Untested: real hardware.
