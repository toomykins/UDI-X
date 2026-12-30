/* SPDX-License-Identifier: BSD-2-Clause
 * Fixed QEMU virt machine, one hart, 256 MiB of RAM, PCI bus zero.
 */
#ifndef MK_RV64_VIRT_H
#define MK_RV64_VIRT_H

#define VIRT_RAM    0x80000000UL
#define VIRT_LIMIT  0x8fe00000UL  /* reserve the top 2 MiB for the FDT */
#define VIRT_UART   0x10000000UL
#define VIRT_TEST   0x00100000UL
#define VIRT_ECAM   0x30000000UL
#define VIRT_IO     0x03000000UL
#define VIRT_MMIO   0x40000000UL
#define PCI_IRQ     8             /* logical lines 8..11 map to PLIC 32..35 */

#define REG8(a)  (*(volatile mk_u8 *)(mk_uptr)(a))
#define REG16(a) (*(volatile mk_u16 *)(mk_uptr)(a))
#define REG32(a) (*(volatile mk_u32 *)(mk_uptr)(a))
#define REG64(a) (*(volatile mk_u64 *)(mk_uptr)(a))

static __inline__ void mk_io_fence(void)
{
	__asm__ __volatile__ ("fence iorw,iorw" ::: "memory");
}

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
