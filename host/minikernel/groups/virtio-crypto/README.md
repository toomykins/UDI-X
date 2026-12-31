# virtio-crypto

QEMU's `virtio-crypto-pci` with its built-in backend, through
[`udi_viocrypto`](../../../../drivers/udi_viocrypto/PROVENANCE.md), on x86-64,
RV64 and AArch64. The host needs the `openssl` program.

`make check-virtio-crypto` boots four times. The first boot has thirteen checks:

* The driver reports what it offers.
* The CBC vectors F.2.1 to F.2.6 of NIST SP 800-38A match: AES-128, 192 and
  256, both directions. `drive.py` reads the backend's counters: 3 encryptions
  and 3 decryptions of 64 bytes.
* 16 to 16384 bytes with each key length in both directions. `drive.py` reads
  each result from the guest's RAM and compares it with what `openssl` makes of
  the same input. The input to decryption is not the output of encryption.
* A 48 KiB message in three requests, also compared with `openssl`.
* Twelve requests of 16 KiB at once in four sessions with two keys, there and
  back. Then 20 single requests with an interrupt each.
* Unsupported ciphers, directions and key lengths, bad lengths, unknown
  operations and handles of closed sessions are refused.
* One session request runs, eight wait and three get `UDI_STAT_BUSY`. Sixteen
  sessions open and the next one is refused.
* 300 sessions open and close one after the other. The backend has room for 256,
  so it must have closed them.
* With INTx disabled in the PCI command register, a request still finishes, by
  the driver's timer. Interrupts work again afterwards.
* The backend's throttle holds requests back: five time out, the next one is
  refused at once, and a session with such requests cannot be closed.
* After the release the driver works again. `openssl` and the backend's counters
  agree.
* Unbind returns four held and two waiting requests at once.
* It waits for the device until `drive.py` lets the requests go. Then the
  device is reset and the DMA pages are freed.

`stuck` unbinds while the device holds three requests and does not let them
go. The driver gives up after 8 seconds. The answers that arrive after the
reset must not appear in free memory, and the driver's timer must not fire.

`broken` writes an impossible index to the available ring, so that QEMU gives
the device up. The held requests fail, new ones are refused and unbind works.

`corrupt` flips a bit of the first key. The guest must report the wrong
ciphertext, which shows that the comparison can fail.
