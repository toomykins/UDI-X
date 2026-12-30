# Paz00 RT3070 USB bootstrap

The AC100 September hardware probe reports 0db0:871b on hub port 1,
revision 3070:0201, RF 0005 and rt2870.bin version 0.36. The local
Linux drivers/net/wireless/ralink/rt2x00 sources rt2800.h, rt2800usb.h,
rt2800usb.c, rt2800lib.c and rt2x00usb.h supply the USB register
protocol, firmware partition, EEPROM and eFuse layout and MCU sequence.
The portable implementation has no PCI dependency and uses the UDI
USB device channel and the existing WLAN mapper firmware callback.

For descriptor discovery use [USB enumeration mode](../udi_ehci/TEGRA.md#enumeration-only).
It omits this module entirely. Withholding the firmware image from the
full host profile prevents its RT3070 bootstrap but still permits USB
configuration and other function drivers. Neither full profile is a
descriptor-only environment.

On the AC100, the unconfigured adapter reported revision 3070:0201.
Descriptor enumeration alone does not establish that the radio works.

Register the trusted external 8192-byte rt2870.bin with
the host WLAN client before starting the tegra-ehci profile. Keep the
image alive for future replugs. No firmware is distributed here.
The two CRCs detect accidental corruption only. USB control requests
check transfer status and actual length. Require a quiescent MAC and
DMA, matching revision, a unicast address and RF 5 with one transmit and one receive chain. On a non-autorun
device the first 4096 bytes are loaded in 64-byte writes at 0x3000.
Logical eFuse reads only, no programming. Keep the radio exclusively
owned and reset it externally after a failed or interrupted initialization,
including any I/O failure during RF loopback.

**Default tegra-ehci profile.** A successful bind reports the chipset, EEPROM MAC
and chain counts, with zero usable modes. The driver resets the MAC and
baseband, applies BBP defaults and selected EEPROM overrides, verifies
the station address and programs RF3020 defaults. A bounded internal
20 MHz passband and stopband test selects RF24 trim. Verify RF22
loopback entry before test pulses and exit before reporting success.
MAC TX/RX and packet DMA stay off. The WLAN SET_CHANNEL control accepts 20 MHz center frequencies
2412 through 2472 MHz in 5 MHz steps. It programs the RF3020 synthesizer,
EEPROM frequency offset and calibrated filter, disables the TX chain,
checks stable fields and pulses RF30. A failed transfer or readback
blocks further control until external reset and fresh enumeration.
The model checks all 13 frequencies and injects a stuck RF3.
There is no lock measurement. Transmit and other controls are
refused. Suspend
and physical verification remain.

The tegra USB host model tests pair the radio with Bluetooth. Synthetic
test data is the default. The model never executes
firmware. It validates the exact selected bytes, register ordering
and writes, EEPROM and eFuse paths, autorun, wrong revision, active DMA
and invalid CRC. Additional faults cover busy MAC, BBP or RF ports,
missing baseband, failed register or station address readback, absent
passband, failed stopband and stuck loopback in either direction. No real USB or wireless activity is needed.

## Experimental USB station

The separate station.txt package enables RT_STATION. Use tegra-wlan
instead of tegra-ehci only with the offline model. Do not enable physical
transmission until RF behavior, per-rate power and regulatory limits are
verified. The station profile needs an external net80211 stack
and a host NIC mapper.
Provide 16 MiB of environment heap, compiler division support including
__aeabi_uldivmod on ARM and pending IRQ dispatch when the host yields.

The Linux rt2x00usb.c and rt2x00queue.h endpoint ordering assigns
best-effort to the third bulk OUT or the last available OUT. Require
one vendor interface with one bulk IN and high-speed 512-byte pipes.
The station and inventory fixtures share the physical AC100 USB2 port
1.1 endpoint order `81 01 02 03 04 05 06` (hex). All seven report bulk
attributes 02, maximum packet size 512 and interval 0. Interface 0
alternate 0 reports ff/ff/ff. USB bcdDevice 0101 is independent of the
MAC_CSR0 chip revision. Unreported descriptor fields remain synthetic.
The host checks best-effort writes on OUT 03 and repeats with OUT 03
and 06 exchanged to check that the driver follows descriptor order.
Physical enumeration left the function unconfigured.

Only one data TX or
control and one RX may be outstanding. Channel change aborts the receive
pipe before changing hardware. Bad calibration blocks enabling the
affected channel. Radio or bus failure requires external reset. A
disconnect remains observable even after mapper cleanup. Restart the
station process after removal before using a replacement radio.

frames.h handles legacy management and infrastructure data, two-byte
QoS alignment and USB termination. There is no hardware encryption,
aggregation, HT, measured RSSI or per-frame TX success feedback.
External model tests cover missing RX, invalid power, malformed frame, restart, association
to an open simulated AP, Ethernet echo and pending RX unplug tests.
Neither DHCP nor protected networks nor physical RF have been verified.

## Receive only

listen.txt enables RT_STATION with RT_LISTEN, used by the tegra-usb-listen
profile. frames.h and queues.h then compile no transmit path. MAC_TX_EN,
transmit DMA and queues, automatic replies and the power amplifier pins
stay off; the pins are cleared and read back before the calibration tone.
The receive settings (LNA pins, band select, BBP 62-64, 66, 75 and 82 by
the EEPROM's LNA gain, RF 17 and 27) follow OpenBSD sys/dev/usb/if_run.c
rev 1.141 (ISC licence). The mapper leaves the adapter's address out of
its log. Only the radio switch and SET_CHANNEL are
accepted. The model aborts on any write that would enable the transmitter.

The start checks follow the AC100's adapter (read on 2026-12-20 and 25):
1004 is 3 before the first write, the AUTORUN request returns one byte, 0400
is 2080, 0580 is 80008800, and 0208 ignores writes while 1004 holds the
reset. The host model starts with these values. The driver logs its first
six reads and the step that stopped it, never the address or the EEPROM.

In the receive-only build a register that reads back differently is logged
(DIFFERS, at most 40 lines) and the start goes on, since Linux and OpenBSD
do not read these back. It still stops when the transmitter, its DMA, an
amplifier pin, automatic replies, a transmit chain (RF 1) or the tone
loopback (RF 22) is not off, and on every time limit. Without a filter
calibration it uses 0x1f, OpenBSD's default. For 1008 and 100c the log says
only whether the address matches.

The receive-only build reads 1700, 1704, 1708 and 0438 when it leaves a
channel and logs them with its USB transfers, bytes and dropped frames. For
the first six dropped frames it logs sizes, rate, frame type and flags, no
address. CCK rates 8 to 11 (short preamble) are accepted in every build. The
filter calibration may count to 63; on failure the log shows the stopband
(read) and the passband (want). 02a0 carries Linux's timeout and a limit.

The receive-only build also writes 02a4, 040c, 1018 and 110c, as Linux does,
and switches the MAC on before 0208 and 02a0. 1400 is 17f97. The first
versions also set bit 5 (drop multicast), which on this chip drops broadcast
and so every beacon. On the AC100, 2026-12-25, a scan with 1400 = 0 heard 8
networks. The model now drops beacons when bit 5 is set. 0208 always reads 0
on the AC100, also while it receives, so no build checks that it kept its
value. MAC_TX_EN is not needed for receiving.

## Restart and lost links (tegra-usb-station)

Older text above says a radio failure needs an external reset and that DHCP
and protected networks are unverified. For the station profile both changed.
On 2026-12-26 the AC100 joined a WPA2 network, got an address by DHCP and
answered pings. The link then went silent after one to two minutes. The cause
is not known yet.

At bind the driver stops a MAC that still runs from before a warm restart,
then resets it. RADIO off and on resets the MAC, keeps the firmware and
clears both endpoints. Every failed USB transfer is logged with its status
and size, and the client gets a STATE_LOST event. The mapper scans again
after 6 s without a beacon, restarts the radio after 30 s without any frame,
logs the reason code of a deauthentication, and joins again by itself,
trying every 5 s. These paths have run in the host model only
(warm start, stalled OUT and stalled IN).
