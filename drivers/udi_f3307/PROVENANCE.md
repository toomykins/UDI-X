# Ericsson F3307 command channels

The September AC100 probe records USB 0bdb:190a, ACM control/data
1/2, 3/4, 9/10, WDM 5 and 8, and Ethernet 6/7. Class and request facts
come from the local Linux include/uapi/linux/usb/cdc.h, cdc-acm.c
and cdc-wdm.c. Actual descriptors were unavailable. The portable UDI
implementation targets high-speed interfaces with alternate zero and
valid CDC Union descriptors for ACM. The ECM pair stays with udi_cdce.

The tegra-ehci profile offers a GIO child for each supported command
interface. Resolve units by reading their info, never by enumeration
order. Access is for a trusted modem owner. No commands or control-line
changes on bind. The driver has no SIM, dialing or connection policy.

| Offset | Access | Format |
|---|---|---|
| 0 | Read 4 | Interface number, subclass 2 (ACM) or 9 (WDM), little-endian 16-bit transmit limit |
| 4 | Write 1, ACM only | DTR and RTS in bits 0 and 1 |
| 8 | Write 1..limit | Raw ACM bytes or one encapsulated WDM command |
| 8 | Read 516 | Little-endian 32-bit actual length, data and zero padding |

One request at a time per child. USB transfers request a one-second
timeout each. WDM reads require a matching RESPONSE_AVAILABLE interrupt
before GET_ENCAPSULATED_RESPONSE. The supported WDM maximum command
size is 256..512 bytes. ACM reads one USB packet, without line processing
or serial status notifications. No automatic replay after a transport
error. The synchronous mapper must continue servicing the bus.

The `make components` fixture exercises all five channels, DTR/RTS,
wrong-interface notification rejection, short reads and a malformed
ACM pairing. An earlier USB model also covered simultaneous enumeration
with Ethernet and the camera. Both use synthetic devices. Neither test
sends commands to a physical modem.
