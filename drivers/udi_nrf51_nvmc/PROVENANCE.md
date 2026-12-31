# udi_nrf51_nvmc provenance

Original code for this port (BSD-3-Clause): the flash memory of Nordic's nRF51 with its
controller (NVMC), and the two configuration areas FICR and UICR. A `udi_gio` provider with
the operations of [`nvm_gio.h`](nvm_gio.h).

## Sources

- Nordic, "nRF51 Series Reference Manual" v3.0, chapters 6 (NVMC), FICR and UICR:
  registers, modes, and what each word of the configuration areas does.
- Nordic, "nRF51822 Product Specification" v3.1, chapter 8.22: 46.3 us to write a word,
  22.3 ms to erase a page, and that a read of the flash waits for both.
- Zephyr's `nrf51822.dtsi` and its binding `nordic,nrf51-flash-controller`: the name. No code
  was taken from Zephyr.
- QEMU's `hw/nvram/nrf51_nvm.c`, read for what the model leaves out. No code was taken
  from it.

## What the platform has to provide

All with 32-bit accesses, and with their sizes as attributes:

- register set 0: the controller, at least 0x50C bytes,
- register set 1: the FICR, 0x100 bytes,
- register set 2: the UICR, 0x100 bytes,
- register set 3: the code flash, as large as the FICR says. It begins at address 0,
  which is also what the controller takes as the address of the first page.

A device tree has these in several nodes. Whoever makes the platform's description puts
them together.

## Behaviour

- WRITE goes on in pieces of 16 words, 0.7 ms on the chip, and other work gets its turn
  between them. Each piece is enabled, written, waited for, locked and compared. Words
  that hold the data already are not written again.
- The controller is locked again after every failure.
- An erase is polled for 0.5 ms and then every millisecond, for 0.1 s at most.

## Limits

- Code region 0 (`CLENR0`) and a chip with protected pages cannot be changed by this
  driver. It finds out when it compares, and answers UDI_STAT_HW_PROBLEM.
- ERASEALL, ERASEUICR and the first half of the UICR are not offered. They can lock the
  chip or make it forget where its boot loader is.
- The driver cannot know which pages hold the running program.

## Open questions

- Whether this should be a `udi_x_blk` disk, as `drivers/udi_spinor` and
  `drivers/udi_cfiflash` are. Those hide the erase behind blocks of 512 bytes. This
  memory holds the program and a few pages of settings, and who writes settings wants to
  see pages and erases. It would need its own shared `gio_type`, or a metalanguage, once
  a second driver has the same kind of memory.

## Public test

`make check-qtest GROUP=nrf51` runs this driver on QEMU's `microbit`. See its
[README](../../tests/qtest/nrf51/README.md).

The driver has not run on real hardware.
