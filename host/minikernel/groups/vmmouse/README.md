# vmmouse

QEMU's `vmport` and `vmmouse`, the absolute pointer behind VMware's backdoor
port, through [`udi_vmmouse`](../../../../drivers/udi_vmmouse/PROVENANCE.md).
x86-64 only, as no other machine has them.

`drive.py` moves the pointer with the QMP command `input-send-event` and works
out from that alone which `udi_x_input` batches the client must get. The guest
compares every event, flag and frame number with that text. The client that
logs them is the one of [`viomultitouch`](../viomultitouch/README.md), with
another manifest. The ordinary input client takes the PS/2 mouse, which QEMU
involves in each packet.

`make check-vmmouse` boots four times. The plain boot on `q35` has 18 checks in
the guest and one on the host:

* The driver reports the version that the command line gave the port.
* Positions at both ends of both axes, on one axis and unchanged; three
  buttons, pressed and released in one report too; wheel steps, also several in
  one report.
* Four times 40 random reports at once, for eight event control blocks.
* A client that keeps all control blocks gets everything later. If the device's
  queue of 256 packets overflows meanwhile, the gap is marked behind the last
  packet that fitted.
* Faults, made by the guest with its own access to the port: a word is taken
  out of the queue, and the device is disabled while its queue is full. The
  client is told that the state is lost, and the next reports arrive.
* The motion of relative packets is ignored, their buttons are not.
* `SET_LEDS` is refused.
* Suspend with a button down, and resume. QEMU has no absolute pointer in
  between: it refuses the position that `drive.py` sends.
* The PS/2 mouse has moved exactly one step for each of the 800 or so packets, and
  its interrupts arrived. The driver under test has none. It polls.
* Unbind waits for eight events that the client has while five packets are in
  the device. Then less memory is in use than before (what is left is not
  counted), QEMU has no absolute pointer, and relative motion arrives through
  the PS/2 mouse.

The `pc` boot repeats this on the default machine, which has the port without
an option. In the `none` boot the port is declared but the machine has none,
and the driver must refuse to bind. In the `wrong` boot `drive.py` moves to
another place than it says, and the guest must report exactly that.
