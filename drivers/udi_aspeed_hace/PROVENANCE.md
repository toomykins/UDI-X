# udi_aspeed_hace

A driver for the hash half of the Hash and Crypto Engine (HACE) in ASPEED's
AST2400, AST2500, AST2600 and AST1030. It computes digests of whole messages.

## Sources

The code is original. ASPEED's datasheets are not public, so the hardware facts
come from

* the OpenBMC project's U-Boot 2019.04, `drivers/crypto/aspeed_hace_v1.c`: the
  mode in which the engine does the padding, the list of pieces, the byte order
  bits, and the speed of about 12 MB/s,
* Linux 6.17's `drivers/crypto/aspeed/`, its binding `aspeed,ast2500-hace.yaml` and
  the device trees `aspeed-g5.dtsi` and `-g6`: registers and addresses,
* ASPEED's Zephyr 2.6, `drivers/crypto/hash_aspeed.c` and `ast10x0.dtsi`, for the
  AST1030,
* QEMU 8.2.2's `hw/misc/aspeed_hace.c` and `hw/arm/aspeed*.c`, for the width of
  the address registers and for what the models do.

Facts only. No U-Boot, Linux, Zephyr or QEMU code was copied. The digests of the
empty message are from Python's `hashlib`.

## Interface

One `udi_gio` child with the operations in [`hash_gio.h`](hash_gio.h): what the
engine offers, and the digest of a message of up to 64 KiB. The header is a
draft, version 0.9, and private to this driver.

The parent is the platform bus: register set 0 and interrupt 0.
`aspeed,ast2400-hace` and `aspeed,ast1030-hace` are our names. Linux has no
binding for these chips, and Zephyr says `aspeed,hace` for the second.

Open questions:

* UDI has no metalanguage for digests or ciphers. `drivers/udi_viocrypto` has
  another private header for ciphers. A common interface should cover both.
* Messages that come in parts. The engine can go on from an earlier state
  (accumulative mode, with padding by the driver), and this is how Linux uses it.
  QEMU 8.2.2 does not implement that well enough to test it, see below.

## Behaviour

* MD5, SHA-1, SHA-224 and SHA-256, and on the AST2600 and AST1030 also SHA-384 and
  SHA-512. The driver computes nothing itself. It knows the digests of the empty
  message, as nobody says what the engine does with a length of 0.
* A message is copied into DMA memory, which is cleared after use. On the AST2600
  and AST1030 this memory may be in pieces, which the engine collects by a list. The
  two others need 64 KiB in one piece.
* One request is served and eight wait.
* A timer looks at the engine every 20 ms in case an interrupt got lost. After
  such a request the next one starts 20 ms later, so that a late interrupt
  does not count for it.
* After half a second a request fails with `UDI_STAT_TIMEOUT`. If the engine says
  that it is busy, others are refused until it is not. Nothing in its registers
  stops it.
* If no digest has arrived in memory, the request fails with `UDI_STAT_HW_PROBLEM`.
* Each chip's engine reaches one memory, and its address registers leave out the
  upper bits. The bind fails if the DMA memory is elsewhere. It also fails if
  the address register does not keep what is written, as in reset or without a
  clock: the firmware has to switch the engine on. A busy engine gets half a
  second to finish.
* Unbind waits for the request in the engine and returns it, like all others, with
  `UDI_STAT_TERMINATED`. If the engine is still busy after half a second, its DMA
  memory is given up, not freed.

## Tests

`make check-qtest GROUP=aspeed-hace`, see its
[README](../../tests/qtest/aspeed-hace/README.md).

## Limits

* Never run on hardware.
* No ciphers and no HMAC: the engine has them and QEMU 8.2.2 does not.
* No SHA-512/224 and SHA-512/256. By its source, QEMU 8.2.2 does not know the first
  and computes SHA-256 for the second.
* QEMU 8.2.2 ignores the byte order bits. They are as in U-Boot. The one for MD5 is
  defined there but not used, so it is the least certain.
* The pieces of a list were always neighbours in memory in the tests. Pieces from
  different places are untested.
* By its source, the accumulative mode of QEMU 8.2.2 keeps pointers to earlier
  parts of a message instead of a state, looks only at the first piece of a list,
  and without a list includes the padding in the message.
* In QEMU the engine finishes before the register write returns. A busy engine and
  a missing answer were only injected.
* The limit of 28 address bits on the AST2400, 256 MiB, is from the model. A
  board with more memory may be refused although the engine could reach it.
* That the DMA memory is given up when the engine stays busy at unbind was seen
  once, with a test changed to inject it for longer. It is not in the test, as the
  host reports the lost memory as an error.
