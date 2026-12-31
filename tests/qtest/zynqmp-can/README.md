# zynqmp-can

[`udi_xlnx_can`](../../../drivers/udi_xlnx_can/PROVENANCE.md) on the two `xlnx.zynqmp-can` of
`xlnx-zcu102` and the two `xlnx.versal-canfd` of `xlnx-versal-virt`. Both controllers of a
board are on one emulated bus.

    make check-qtest GROUP=zynqmp-can

All cases but `no-clock` and `no-irq` exist for both boards. The driver has both controllers in the first two:

* `zcu102`, `versal`: 72 frames with 0 to 8 bytes and 8 identifiers, 8 remote frames and a
  stream of 50 arrive at the other controller, in both directions. On `versal` also 22 FD
  frames of 0 to 64 bytes and a stream of 50 with 64 bytes. The counters and the number of
  interrupts agree. Malformed requests are refused, the filter works, and after an unbind
  with READs and frames waiting the controllers are off and can be bound again.
* `listen`: a listening controller receives and refuses to send.

In the others the driver has the first controller. **The test works the second one through
its registers**, with its own code for the layout of a frame. An error that the driver
makes both when sending and when receiving shows up only here:

* `formats`: data, remote and FD frames have the right words in the registers, both ways.
* `overrun`: 66 frames come while no interrupt gets through. 64 arrive in order and one
  overrun is counted. A full driver does not cause endless interrupts and still sends.

The driver alone:

* `timing`, `clock`: the bit rates, sample points and secondary sample points follow from the
  registers, for clocks of 24 and 80 MHz and 99990001 Hz.
* `short`, `no-clock`, `no-irq`: such devices are refused.

QEMU does not have the following, so **the test changes what the driver reads or writes**:

* `timeouts`: a frame is not sent. It fails after a second and received frames are kept. STOP
  and unbind return WRITEs in transmission and behind it.
* `errors`: error warning, error passive, bus-off, a controller that reads as all ones, and a
  reset that does not end.
* `absent`: three devices that are no such controller are refused.
* `shared`: interrupts of another device on the line are refused.

The CAN FD model of QEMU 8.2.2 loses bytes, short FD lengths and the BRS flag, as the driver's
PROVENANCE.md says. The test allows for that in frames that cross the bus. It compares
all words that the driver wrote with the transmit buffer, and in `formats` it supplies the lost
words of received frames, and receive buffer 63, which the model misplaces. The model
also logs two lines for each reset. The test allows these lines and no others.

`make check-qtest-faults GROUP=zynqmp-can` flips a bit of the data and withholds the
interrupts. Each run must fail.
