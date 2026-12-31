# UDI-X draft interface catalogue

A UDI metalanguage defines the operations that two endpoints exchange
on a channel. UDI-X adds 17 draft interfaces to the UDI 1.01 environment.
They are drafts of this project and not part of the UDI specifications. Use
the linked header for the exact layout, operations and restrictions of each
interface. Part 4 lists conventions that need no new metalanguage.

## Part 1. Conventions

### 1.1 Names and versions

The draft headers in this snapshot select version `0x091` (0.91). Each
requires the matching version macro before inclusion. Changing a visible
layout or operation requires a version change. The UDI core version
remains `0x101`.

### 1.2 Bind header and negotiation

The first four visible fields of a bind control block identify the
interface version, request limit, indication limit and instance flags.
The client supplies its version and the provider returns its own. Check
the bind result before sending work. A zero `max_req` means the provider
has stated no limit. See the [common definitions](udiref-2001-09-30/meta/common/udi_x_common.h).

### 1.3 Results and status

Use the status parameter of the completion operation. Distinguish an
unsupported operation (`UDI_STAT_NOT_SUPPORTED`) from a malformed request
(`UDI_STAT_NOT_UNDERSTOOD`). Use `UDI_STAT_BUSY` when the caller exceeds
the agreed request limit. A timeout describes one transaction. Explicit
cancellation uses `UDI_STAT_ABORTED`.

### 1.4 Device removal

On removal, complete outstanding requests with `UDI_STAT_NOT_RESPONDING`.
For an interface with a final GONE event, reserve an indication block for
that event, send it once and reject subsequent work. Notify the child
before reporting its removal to the environment.

### 1.5 Unbind

Complete pending requests with `UDI_STAT_TERMINATED`. The client returns
any outstanding indication blocks. The provider acknowledges unbind once
those blocks have returned. No endpoint may continue using a closed channel.

### 1.6 Time

Monotonic timestamps use seconds and nanoseconds relative to a shared
host epoch. A pair of zeroes indicates an unknown timestamp. Calendar
values use UTC.

### 1.7 Bulk data and memory

Use UDI buffers for bulk transfers. The operation layout specifies when
buffer contents travel with a request or its completion. A region handle
is a host-translated identifier. Use `UDI_X_REGION_NONE` when mapping is
unavailable. Never pass a process address as a region handle.

### 1.8 Power

System suspend and resume use UDI device management. The bind flags tell
the client whether an instance can arm a wake source, can disappear,
shares hardware or needs late suspend.

### 1.9 Return and replay

A library's return table pairs an operation with the operation that
returns its control block. Entries describe any synthetic completion
and whether a host may replay a saved setting. A transfer that has
external effects must never be treated as a reproducible setting.

### 1.10 Ownership

Document who allocates each control block and buffer, who owns it during
the operation, which completion returns it and how teardown releases it.
In particular, an indication remains outstanding until its response.

### 1.11 Wire layouts

Use fixed-size fields and bounded records. Keep private pointers outside
the visible layout. Describe fields in structure order and account for
alignment on each supported target. Follow the header's control-block
number and type naming conventions so the layout tests can pair them.

### 1.12 Internationalisation

Input events identify HID usages. The OS maps them to characters. Bound
UTF-8 text in bytes and specify its length or terminator. Keep opaque
byte strings such as SSIDs separate from text. Use catalogue message
numbers for driver-supplied user-visible names.

## Part 2. Interfaces

| Header | Channel purpose |
|---|---|
| [audio](udiref-2001-09-30/meta/audio/udi_x_audio.h) | PCM endpoints, streams and controls |
| [blk](udiref-2001-09-30/meta/blk/udi_x_blk.h) | Block I/O and media changes |
| [bt](udiref-2001-09-30/meta/bt/udi_x_bt.h) | Bluetooth host controller transport |
| [clk](udiref-2001-09-30/meta/clk/udi_x_clk.h) | Clock service |
| [display](udiref-2001-09-30/meta/display/udi_x_display.h) | Connectors, modes and scanout |
| [ec](udiref-2001-09-30/meta/ec/udi_x_ec.h) | Embedded controller transactions |
| [input](udiref-2001-09-30/meta/input/udi_x_input.h) | Keyboard, pointer, touch and switch events |
| [mmc](udiref-2001-09-30/meta/mmc/udi_x_mmc.h) | SD/MMC slot commands, data and events |
| [platform](udiref-2001-09-30/meta/platform/udi_x_platform.h) | Platform device resources and bus attributes |
| [reset](udiref-2001-09-30/meta/reset/udi_x_reset.h) | Reset line control |
| [rtc](udiref-2001-09-30/meta/rtc/udi_x_rtc.h) | Real-time clocks and alarms |
| [serial](udiref-2001-09-30/meta/serial/udi_x_serial.h) | Serial port configuration and byte transfer |
| [usbdi](udiref-2001-09-30/meta/usbdi/udi_usbdi.h) | USB bus to interface driver |
| [usbhc](udiref-2001-09-30/meta/usbhc/udi_usbhc.h) | USB host controller to bus driver |
| [video](udiref-2001-09-30/meta/video/udi_x_video.h) | Video capture and controls |
| [wdt](udiref-2001-09-30/meta/wdt/udi_x_wdt.h) | Watchdog operation |
| [wlan](udiref-2001-09-30/meta/wlan/udi_x_wlan.h) | Wireless LAN device and stack |

## Part 3. Layout checks

Run `make drivers`. [The header checks](tests/meta-check.sh) compare the
shared definitions and version selection. [The layout test](tests/meta-layout.c)
walks operation templates, checks the visible control-block sizes and
examines return tables where provided. Layout checks cannot verify device
behavior or correct ownership at runtime. They do not cover part 4.

## Part 4. Conventions for udi_gio

For devices without a metalanguage of their own the drivers use `udi_gio` of
UDI 1.01, with custom operations. The codes, the data layouts and the
`gio_type` attribute that a client binds to are drafts too, version 0.9. They
are not part of the UDI specifications, and a metalanguage may replace any of
them.

| Header | `gio_type` | Purpose |
|---|---|---|
| [i2c_gio.h](drivers/common/i2c/i2c_gio.h) | `i2c` | I²C and SMBus controllers, one child per bus |
| [i2c_slave.h](drivers/common/i2c/i2c_slave.h) | `i2c_slave` | One chip on a bus. [udi_i2cbus](drivers/udi_i2cbus/PROVENANCE.md) offers these |
| [spi_gio.h](drivers/common/spi/spi_gio.h) | `spi` | SPI controllers, one child per chip select. [spi_flash_gio.h](drivers/common/spi/spi_flash_gio.h) and [spi_command_gio.h](drivers/common/spi/spi_command_gio.h) cover controllers made for flash chips |
| [gpio_gio.h](drivers/common/gpio/gpio_gio.h) | `gpio` | Pins, their functions and levels |
| [can_gio.h](drivers/common/can/can_gio.h) | `can` | CAN and CAN FD controllers |
| [pwm_gio.h](drivers/common/pwm/pwm_gio.h) | `pwm` | Pulse width modulators |
| [adc_gio.h](drivers/common/adc/adc_gio.h) | `adc` | Raw results of converters |
| [hwmon_gio.h](drivers/common/hwmon/hwmon_gio.h) | `hwmon` | Temperatures, voltages and other sensors |
| [timer_gio.h](drivers/common/timer/timer_gio.h) | `timer` | Hardware timers |

A device that nothing else resembles has its operations in a header of its
driver, such as [tpm_gio.h](drivers/udi_tpm/tpm_gio.h) or
[ipmi_gio.h](drivers/udi_ipmi/ipmi_gio.h). Most watchdogs use the draft
`udi_x_wdt` of part 2. The [BCM2835 watchdog](drivers/udi_bcm2835_wdt/bcm2835_wdt_gio.h)
has `udi_gio` operations. The open questions about each are in `PROVENANCE.md`
of the drivers.

The minikernel also makes up ways to reach
[ISA DMA](drivers/common/isadma/isadma.h) and
[ports that use the CPU's registers](drivers/common/regcall/regcall.h), for
which UDI 1.01 has no binding.
