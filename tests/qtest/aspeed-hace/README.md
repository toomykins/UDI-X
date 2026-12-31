# aspeed-hace

[`udi_aspeed_hace`](../../../drivers/udi_aspeed_hace/PROVENANCE.md) on four boards:
`palmetto-bmc` (AST2400), `ast2500-evb`, `ast2600-evb` and `ast1030-evb`.

    make check-qtest GROUP=aspeed-hace

Before QEMU starts, the test writes a file and Python's `hashlib` computes the
digests of 24 parts of it with each algorithm. The four cases `ast*` check

* **digests** of these messages, from 0 to 65536 bytes, with MD5, SHA-1, SHA-224 and
  SHA-256, and on the last two boards SHA-384 and SHA-512. The lengths lie around
  the ends of a block, of the room for the padding, and of the pieces in which
  the last two chips fetch the message. "abc" must give the digests of FIPS 180-4
  and RFC 1321,
* one interrupt for each message that is not empty, and the command in the
  engine's register,
* that a message is in the DMA memory while the engine has it and not afterwards,
* on the last two boards, that the engine collects 65536 bytes from a list of 17 pieces,
* **requests**: unknown algorithms, operations and wrong sizes never reach the
  engine. Of twelve requests at once the driver serves those that it has room for,
  each with its own digest.

The others:

* `errors-old`, `errors-new`: digests without interrupts, an engine that is ready
  but still busy at one look, one that never answers, one that stays busy, and an
  interrupt that is not the engine's. Each time
  the next digest must be right. Unbinding with four requests outstanding returns
  them. An engine in reset or always busy is refused, one that finishes the
  firmware's request is bound. Unbinding waits for a busy engine.
* `unreachable`: DMA memory that the AST2400's engine has no address for is refused.
* `elsewhere`: the AST2500's engine writes the digest to other memory. The driver
  must notice.

`make check-qtest-faults GROUP=aspeed-hace` changes a bit of each message and
withholds the interrupts. Each run must fail.

The model hashes at the moment of the command, so a busy engine and a missing
answer are status values that the test injects. The model has no ciphers, no HMAC
and ignores the byte order bits. The pieces of the list lie one behind the other,
as the host allocates DMA memory in one block, so a driver that expects this
would pass as well. QEMU connects the AST1030's interrupt to input 0,
as it has no number for it.
