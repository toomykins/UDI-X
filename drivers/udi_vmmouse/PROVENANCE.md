# udi_vmmouse

A driver for the absolute pointer that VMware's virtual machines have behind
the backdoor port 0x5658. QEMU copies it on its x86 PCs as two devices, `vmport`
(the port) and `vmmouse`. `pc` and `q35` have both unless `vmport=off`.

## Sources

The code is original. No QEMU or Linux code was copied. The facts are from

* QEMU 9.2, `hw/i386/vmport.c`, `hw/i386/vmmouse.c`, `hw/input/ps2.c` and
  `ui/input-legacy.c`: the registers of a call, the commands, the queue of 1024
  words, the packet and what the PS/2 mouse does meanwhile.
* Linux 6.17, `drivers/input/mouse/vmmouse.c`: the order of the commands, and
  that relative packets can occur in absolute mode.

What the driver relies on was then seen in the installed QEMU 8.2.2.

## Identity and the backdoor port

The device has no PCI function and QEMU gives it no PnP or ACPI ID. The bus
bridge presents it as other ISA devices: vendor 0x5043 ("PC") and, as device
ID, the port 0x5658. The host has to declare it. The driver still asks for the
port's version and starts the mouse once before it binds, so a declaration
without a device does no harm.

A call is `in eax, dx` with a magic number in EAX, the command in ECX and an
argument in EBX. The results come back in all of the general registers. UDI 1.01
trans lists cannot do this. The driver needs a bridge with the register set of
[`regcall.h`](../common/regcall/regcall.h), which stands for these registers.
The minikernel has it on x86-64, no other host does.

Open questions for a review:

* The register set is a convention of this project, like the one for ISA DMA.
* The device's only interrupt is the PS/2 mouse's, IRQ 12. It belongs to
  `udi_i8042`, and nothing in UDI or in `udi_x_input` passes it on. The driver
  therefore polls, 100 times a second, and only while it has a client.
* For each packet the PS/2 mouse also reports a step of 1 to the right. An
  operating system has to ignore the PS/2 mouse's motion while this driver has
  a client. A filter between `udi_i8042` and its client could remove it and
  replace the polling as well.

## Behaviour

* One `udi_x_input` child: absolute X and Y, a wheel and three buttons.
  Positions go from the device's 0 to FFFF to the interface's 0 to 7FFF.
* The device is enabled while a client is bound and the driver is not
  suspended. Then QEMU has no other use for it, and buttons go to the PS/2
  mouse again.
* The driver takes as many packets as it has event control blocks, at most
  eight. The rest stays in the device. If the queue of 256 packets was full, a
  batch with `UDI_X_INPUT_DROPPED` follows the last packet in it.
* If the device reports an error, or its queue does not hold whole packets, the
  driver empties and enables it again. The client gets
  `UDI_X_INPUT_STATE_LOST`. If that fails, it tries again every half second.
* Relative mode is never used. The motion of a stray relative packet is
  ignored, its buttons and wheel are not.
* QEMU reports a horizontal wheel as two vertical steps, and so does this
  driver, because the packet does not tell them apart.
* `SET_LEDS` and all other controls get `UDI_STAT_NOT_SUPPORTED`.

## Tests

`make check-vmmouse` with QEMU 8.2.2 (TCG), see the
[test](../../host/minikernel/groups/vmmouse/README.md).

## Limits

* Not tested on VMware. There, Linux also restricts the port to the kernel
  (command 86), which QEMU does not know. This driver does not.
* If QEMU's queue overflows, the release of a button can be lost. The device
  has no command for the present state, so the button stays down until the next
  packet, which repeats all of them.
* No test in the tree covers a bridge that refuses the bind, or a device that
  does not start at bind, for a client, or again after an error. Each was seen
  once, forced by a temporary change in the driver: it refuses the bind, or
  tries again after half a second.
* Untested: a failing trans list, a second bind of the driver or its client, KVM.
* Of `vmport` itself only the version command is used. Its other commands
  (memory size, UUID, clock rates) are not for a pointer.
