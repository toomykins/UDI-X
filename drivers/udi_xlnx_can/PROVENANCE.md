# udi_xlnx_can

A driver for the CAN controllers of Xilinx (AMD) chips. Each controller is a
`udi_gio` provider for the frames and operations of
[`can_gio.h`](../common/can/can_gio.h).

| `compatible` | Controller | Frames |
|---|---|---|
| `xlnx,zynq-can-1.0` | Zynq and Zynq UltraScale+, with FIFOs | classic |
| `xlnx,canfd-2.0` | Versal, with transmit buffers and a receive ring | classic and FD |

The driver is a child of the platform bus. It needs register set 0, interrupt 0
and `plat_clock_frequency`, the clock of the bit timing. Without a clock or an
interrupt it refuses the device.

## Sources

The code is original. No QEMU, Linux or AMD code was copied.

| Fact | Source |
|---|---|
| Registers, frame layout, order of reset and start, FIFOs emptied by a reset | reading AMD's bare-metal drivers `canps` and `canfd` in `embeddedsw` (MIT) and `drivers/net/can/xilinx_can.c` in Linux 6.17 |
| `compatible` strings and clocks | the device tree binding `xilinx,can.yaml` in Linux 6.17 |
| Limits of the bit timing fields, transmitter delay compensation | the same two drivers |
| QEMU's deviations below | reading `hw/net/can/xlnx-zynqmp-can.c` and `xlnx-versal-canfd.c` of QEMU 8.2.2, then tests |

**The data sheets were not read.** UG585, UG1085 and PG223 could not be
downloaded. What the drivers above leave open was not checked elsewhere.

## Interface

There is no CAN metalanguage. `can_gio.h` is a draft, version 0.9, shared with
[`udi_sja1000`](../udi_sja1000/PROVENANCE.md), which lists the open questions,
and with [`udi_ctucan`](../udi_ctucan/PROVENANCE.md), whose queues and order of
work this driver follows.

## Behaviour

* A controller is off the bus until `CAN_OP_START` and after its client has
  gone.
* One frame is in the controller and eight wait. The Versal controller has
  32 transmit buffers, but sends them in the order of their identifiers.
* 16 READs wait. Without a READ, 32 frames wait in the driver. Then it leaves
  frames in the controller, which holds 64, and turns their interrupt off. What
  comes after that is lost and counts as an overrun. `CAN_T_DROPPED` is always 0.
* Bit rates go up to 1 Mbit/s, and up to 8 Mbit/s for the data of FD frames.
  They may be off by 0.1 %, because a clock is often described as 99990001 Hz
  or similar. The sample point is near 80 %. For data above 1 Mbit/s the
  transmitter delay compensation is on. [`timing.c`](timing.c) has the
  calculation.
* Without a data bit rate, FD frames are not reported. The Versal controller then has no
  valid timing for their data, so expect it to disturb them with error frames, as a
  classic controller does. Do not use it like this on a bus with FD frames.
* The filter works in the driver, on the whole identifier word.
* A frame that is not sent within a second fails with `UDI_STAT_TIMEOUT`. The
  Versal controller cancels it. The other one cannot, so it is reset and joins
  the bus again. Received frames are taken out first, as far as there is room.
* After bus-off the controller is kept in reset. Then, or if it does not
  answer, writes fail with `UDI_STAT_HW_PROBLEM` until STOP and START.

## Tests

QEMU 8.2.2, `xlnx-zcu102` and `xlnx-versal-virt`, both controllers of each, with
the qtest host. See the [test](../../tests/qtest/zynqmp-can/README.md).

QEMU's models differ from the hardware. Both have no bit timing, no errors
and no acknowledge: every frame is sent at once, even to an empty bus.

`xlnx.zynqmp-can`:

* A software reset does not empty the receive FIFO. Frames from before a STOP
  that were still in it arrive after the next START. The driver takes no action,
  as the hardware empties it.
* On the emulated bus identifiers and data have the layout of the registers.
  Other CAN models would misread them.

`xlnx.versal-canfd` has the last point too, and more:

* **It loses data.** If the length is not a multiple of four, the first bytes of
  the last word are lost. This also concerns classic frames.
* FD frames with fewer than eight bytes arrive with length 0. BRS and ESI are
  not passed on.
* The 64th frame since START is misplaced, because the index of the receive
  ring wraps one early. The driver uses all 64 buffers, as the hardware does.
* Each software reset logs two "guest errors", since writing it runs the action
  for transmit requests.
* By its code, a classic frame after an FD frame may arrive as an FD frame,
  because the model does not set the frame's flags. The tests did not see it.

## Limits

* No real board was tried. The bit timing was only calculated back from the
  register values.
* The device tree strings of the AXI cores for programmable logic,
  `xlnx,axi-can-1.00.a` and `xlnx,canfd-1.0`, are not matched. They have other
  FIFO sizes or other receive buffers.
* Clocks, resets and pins have to be set up before the driver binds.
* Bus-off, error warning, a frame that is never sent and an absent controller
  were tested with register values from the test, as QEMU cannot cause them.
* Not offered: time stamps, loopback and sleep mode, the high-priority buffer,
  the second receive ring, error frames, a limit on repetitions.
