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
The model does not exercise DHCP, protected networks or physical RF.

## Receive only

listen.txt enables RT_STATION with RT_LISTEN, used by the tegra-usb-listen
profile. frames.h and queues.h then compile no transmit path. MAC_TX_EN,
transmit DMA and queues, automatic replies and the power amplifier pins
stay off; the pins are cleared and read back before the calibration tone.
The receive settings (LNA pins, band select, BBP 62-64, 66, 75 and 82 by
the EEPROM's LNA gain, RF 17 and 27) follow OpenBSD sys/dev/usb/if_run.c
rev 1.141 (ISC licence, its notice is in `boot.c`, `filter.h`,
`queues.h` and `station.h`). The mapper leaves the adapter's address out of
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

On 2026-12-26 the AC100 joined a WPA2 network, got an address by DHCP and
answered pings. The link then went silent after one to two minutes. The cause
is not known yet.

At bind the driver stops a MAC that still runs from before a warm restart,
then resets it. RADIO off and on resets the MAC, keeps the firmware and
clears both endpoints. Every failed USB transfer is logged with its status
and size. The driver then clears the endpoint and goes on, much as if_run.c does.
The client gets a STATE_LOST event only when 33 bulk IN or 9 bulk OUT
transfers in a row have failed (until 2026-12-31 after the first one), or when
a frame of more than one USB packet broke off: what the adapter would send
with the next frame is not known. The mapper scans again after 6 s without a beacon, restarts the radio after 30 s without any frame,
logs the reason code of a deauthentication, and joins again by itself,
trying every 5 s. These paths have run in the host model only
(warm start, stalled OUT and stalled IN).

When a start, a stop or a change of the channel fails half way, the end of the
client tries up to twice to reset the MAC, so that the radio does not stay on.
`recovery_test.c` puts the driver between a USB host and a client that do
everything in random order, with failures and unplugging, and checks who owns
what and that the MAC is off at the end. It knows nothing of the radio.

## Comparison with if_run.c

`tests/portcmp/udi_rt3070usb` runs the station build and the unmodified
if_run.c 1.141 against the same model of the adapter and compares the states
that they reach: after the start, a change of the channel and the association,
for each frame sent and received, in 150 quiet seconds and after failed
transfers. The driver is no straight port, so 50 entries for differences are
listed there, each with its reason (`portcmp.py udi_rt3070usb --listed`). The
model answers as the original expects: this says nothing about the radio.

It led to these corrections, none of them tried on the adapter yet:

- a failed bulk IN, bulk OUT or 1718 read no longer ends the link. Unlike
  if_run.c the driver clears the endpoint after every error, not only after a
  stall, as `udi_usbdi.h` asks
- transfers may take 5 s, not 1 s
- after three frames without a report the driver asks again from the next
  change of the channel on, after it has emptied 1718. Before it never did
- queue 2, which sends, has the best effort values in 0214 to 0224 too
- 1404 keeps bit 1 when the preamble is set

Not compared: encryption and keys, which the client does here and the chip
there, everything that net80211 decides (rates, power save, lost beacons, new
group keys), WMM, the signal strength that is reported, frames over 2048
bytes, the order of register accesses and the waits between them.

## Which cause

What may explain the link that is lost after one to two minutes, the most
likely first. **None is proven. That takes the adapter.** In the model neither
driver loses the link, nor any register or buffer, within 150 s or 400 frames.

`watch.txt` is the station build with -DRT_WATCH. While associated it logs
registers every 10 s, and once more at the first change of the channel after
the link was lost. It reads only, sends nothing itself and logs no address.
Reading 1700 to 1714 clears those counters, as in the station build. It looks
only when a frame has come or gone, so when all is silent the next lines come
with the client's new scan.

First look for `failed` in a log of the old build from before the link went.
Every failed transfer was logged there too, so a complete log without such a
line rules out 1 and 2. Then change one thing at a time.

| | Candidate, not proven | Check on the AC100 |
|---|---|---|
| 1 | One failed transfer ended the link (corrected) | `failed, going on` in the log, and the link stays. Without `going on` the driver asked for a new start |
| 2 | A transfer took over 1 s (corrected) | the same line with usb 2 (time limit) |
| 3 | Rates and reports: the client hears of 0 or 1 repeats, each frame waits up to 0.4 s for its report, and after three missing ones all outcomes are unknown | `no reports on sent frames`, and `again` and `failed` in the line with `sent`. Then hold the client at 1 or 2 Mbit/s: does the link stay? |
| 4 | Frames wait in queue 2, which had values for video (corrected) | bits 16 to 23 of 0438, the frames in queue 2, stay other than 0 in the watch lines |
| 5 | The synthesizer might drift as the chip warms up. No difference: neither driver calibrates again while associated, but if_run.c tunes again when it associates. Linux calibrates the VCO of some chips at intervals | `last frame` grows while 1004 is c and 02a0 and 1400 are unchanged, and a change to the same channel brings the beacons back. Try a cold and a warm adapter |
| 6 | Antenna: if_run.c selects the main one (command 73 and 0228), this driver does not | 0228, and whether the signal gets weaker before the link goes |
| 7 | Beacon timers: if_run.c runs the TSF timers of 1114, this driver does not | whether 111c advances |
| 8 | Duplicates: 1400 drops them, but the table of stations is empty | the third value of `dropped` is 1708: its lower half counts duplicates and jumps when the link goes. The upper half counts frames that found no room |
| 9 | The client: a new group key, packet numbers, broadcast ARP | the frames keep coming (`last frame 0 s`) while ping fails: then it is not the radio. Count the frames that the client cannot decrypt |

The fields of 0438 and 1708 and the chips with a VCO calibration are facts from
Linux 6.12, rt2800.h and rt2800lib.c.

6, 7 and 8 are differences that were left as they are: they change what is
radiated, or need more than this driver offers its client.
