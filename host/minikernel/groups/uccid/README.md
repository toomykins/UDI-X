# uccid

QEMU's `usb-ccid` with `ccid-card-passthru` and `ccid-card-emulated` through
[`udi_uccid`](../../../../drivers/udi_uccid/PROVENANCE.md) and the shared GIO
client, on x86-64, RV64 and AArch64.

The boots `uccid`, `uccid.uhci` and `uccid.ohci` differ in the USB controller.
`drive.py` is the card, behind a socket. They have the same 14 checks:

* The reader's descriptor, and what the operations say without a card.
* A card is inserted. The event arrives, and the ATR and T=0 parameters are
  right.
* 8192 bytes are read and written in commands of 1 to 256 bytes, and
  interrupts arrive.
* GET RESPONSE, a corrected length and a command of four bytes.
* Bad requests are refused and never reach the card.
* Answers that are too long, failed or empty give errors.
* The queue keeps its order and refuses requests when it is full.
* A silent card gives a timeout. Its late answer does not reach the next
  command, although it has the length that this one expects.
* The card is removed during a command and after a timeout, and replaced.
* Power off and on.
* The reader is unplugged during a command, and another one is plugged in.
* The driver is unbound with requests outstanding. It waits for the late
  answer and switches the card off.
* After the second reader the heap is no larger than after the first.

At the end `drive.py` reads the USB packets that QEMU recorded and checks the
lengths and sequence numbers of all messages and abort requests, and how many
requests there were.

`uccid.emulated` uses libcacard's Common Access Card. `nssdb.py` makes a new
RSA key and certificate with `openssl` and stores them with the NSS library,
as `certutil` may be missing. The guest reads the certificate, which must equal
the original, and has the card sign a digest. `openssl` verifies the
signature. This boot needs `openssl`, `libnss3.so` and a QEMU with libcacard.
QEMU can lose a command to this card, so a step may be repeated after a
timeout. The log says how many timeouts there were, and the recorded packets
must show as many late answers.

The `badbyte` boot shows that the data comparison can fail. The card changes
byte 1000, and the guest must report exactly that byte.
