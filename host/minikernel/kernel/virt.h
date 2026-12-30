/* SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026 the UDI-X port authors.
 * Shared register and PCI port access for QEMU virt guests.
 */
#ifndef MK_VIRT_H
#define MK_VIRT_H

#define REG8(a)  (*(volatile mk_u8 *)(mk_uptr)(a))
#define REG16(a) (*(volatile mk_u16 *)(mk_uptr)(a))
#define REG32(a) (*(volatile mk_u32 *)(mk_uptr)(a))
#define REG64(a) (*(volatile mk_u64 *)(mk_uptr)(a))

/* The PCI I/O window is memory mapped on this machine. */
#define PORT_IO(suffix, type, reg) \
static __inline__ type mk_in##suffix(mk_u16 port) \
{ \
	type v; \
	mk_io_fence(); \
	v = reg(VIRT_IO + port); \
	mk_io_fence(); \
	return v; \
} \
static __inline__ void mk_out##suffix(mk_u16 port, type v) \
{ \
	mk_io_fence(); \
	reg(VIRT_IO + port) = v; \
	mk_io_fence(); \
}
PORT_IO(b, mk_u8, REG8)
PORT_IO(w, mk_u16, REG16)
PORT_IO(l, mk_u32, REG32)
#undef PORT_IO
#endif
