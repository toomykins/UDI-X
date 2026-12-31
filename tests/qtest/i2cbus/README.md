# i2cbus

[`udi_i2cbus`](../../../drivers/udi_i2cbus/PROVENANCE.md) above two controllers: bus 15 of
`ast2600-evb` with `udi_aspeed_i2c`, and R_TWI of `orangepi-pc` with
`udi_mv64xxx_i2c`. The slaves are two EEPROMs, whose content is a file each, an I/O
expander, and one that is described but not there. The generic GIO client is bound to
each of them.

    make check-qtest GROUP=i2cbus

The cases `aspeed` and `sunxi` check

* **the description**: of twelve entries eight are wrong in different ways, and four
  children appear,
* **addresses**: each child reaches its own slave, or an address that is nobody's, and
  never that of another child. The absent slave and a refused byte give an error, and the
  others work after it,
* **queues**: twelve requests of each child at once. The children take turns, each gets
  its own answers in order, and `UDI_STAT_BUSY` for what its queue does not hold,
* **the hold**: one child keeps the bus over several transfers, also over one that fails,
  and the others wait until its last. That can ask to keep the bus if it fails,
* **unbind**: with the bus held, a transfer on the wire and eleven requests in the queues,
  first `udi_i2cbus` and then the controller unbinds. All requests come back as terminated.
  Bound again, everything works.

In `empty` and `useless` no usable slave is described, and the driver refuses the bus.

`make check-qtest-faults GROUP=i2cbus` changes a bit in the files, leaves out the hold and
withholds the interrupts. Each run must fail.

Slaves behind multiplexers are part of the test `i2c-expanders`.
