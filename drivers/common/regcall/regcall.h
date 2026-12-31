/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/common/regcall/regcall.h -- I/O ports that take their arguments in
 * the CPU's registers.
 *
 * A hypervisor's backdoor port, such as VMware's at 0x5658, is an IN
 * instruction with a command and arguments in the general registers, and the
 * results come back there. A UDI trans list has no registers of the CPU, only
 * a port and a datum. For such a device the bus bridge therefore offers one
 * more register set that stands for them:
 *
 *	offset	register
 *	0x00	EAX
 *	0x04	EBX
 *	0x08	ECX
 *	0x0C	EDX	the call puts the device's port in the low half
 *	0x10	ESI
 *	0x14	EDI
 *	0x18	CALL	write-only: any value loads the CPU's registers from
 *			the six above, executes IN EAX, DX and stores them back
 *
 * Rules:
 *   - All accesses are 32 bits wide. Map the set with regset_idx
 *     REGCALL_REGSET, offset 0, length REGCALL_LENGTH, UDI_PIO_LITTLE_ENDIAN |
 *     UDI_PIO_STRICTORDER and pace 0.
 *   - Which port it is belongs to the device, not to the driver.
 *   - The registers have no defined content when a trans list starts. A list
 *     sets all that its command reads, calls, and reads the results. The
 *     bridge does not let two lists overlap.
 *   - Only a bridge on an x86 CPU has the set.
 *
 * This is a convention of this project's hosts, not part of UDI 1.01.
 */
#ifndef REGCALL_H
#define REGCALL_H

#define REGCALL_REGSET	7
#define REGCALL_LENGTH	0x1C

#define REGCALL_EAX	0x00
#define REGCALL_EBX	0x04
#define REGCALL_ECX	0x08
#define REGCALL_EDX	0x0C
#define REGCALL_ESI	0x10
#define REGCALL_EDI	0x14
#define REGCALL_CALL	0x18

#endif
