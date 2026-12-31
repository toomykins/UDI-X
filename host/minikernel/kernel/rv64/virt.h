/* SPDX-License-Identifier: BSD-2-Clause
 * Fixed QEMU virt machine, one hart, 256 MiB of RAM, PCI bus zero.
 */
#ifndef MK_RV64_VIRT_H
#define MK_RV64_VIRT_H

#define VIRT_RAM    0x80000000UL
#define VIRT_LIMIT  0x8fe00000UL  /* reserve the top 2 MiB for the FDT */
#define VIRT_UART   0x10000000UL
#define VIRT_FW_CFG 0x10100000UL
#define VIRT_TEST   0x00100000UL  /* ends the machine. Not ours alone: a driver may too */
#define VIRT_ECAM   0x30000000UL
#define VIRT_IO     0x03000000UL
#define VIRT_MMIO   0x40000000UL
#define VIRT_MMIO_END VIRT_RAM
#define VIRT_ARCH   "rv64"
#define VIRT_RAM_END  0x90000000UL
#define VIRT_OWN      { 0x02000000UL, 0x00010000UL } /* CLINT */, \
				{ 0x0c000000UL, 0x00600000UL } /* PLIC */
#define PCI_IRQ     8             /* logical lines 8..11 map to PLIC 32..35 */

static __inline__ void mk_io_fence(void)
{
	__asm__ __volatile__ ("fence iorw,iorw" ::: "memory");
}

#endif
