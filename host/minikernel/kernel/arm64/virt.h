/* SPDX-License-Identifier: BSD-3-Clause
 * Copyright (c) 2026 the UDI-X port authors.
 * QEMU virt, highmem=off, one Cortex-A57, GICv2 and 256 MiB RAM.
 */
#ifndef MK_ARM64_VIRT_H
#define MK_ARM64_VIRT_H

#define VIRT_ARCH     "arm64"
#define VIRT_RAM      0x40000000UL
#define VIRT_LIMIT    0x50000000UL
#define VIRT_UART     0x09000000UL
#define VIRT_FW_CFG   0x09020000UL
#define VIRT_SECURE_GPIO 0x090b0000UL /* a PL061. Pin 0 switches the machine off */
#define VIRT_ECAM     0x3f000000UL
#define VIRT_IO       0x3eff0000UL
#define VIRT_MMIO     0x10000000UL
#define VIRT_MMIO_END VIRT_IO
#define VIRT_RAM_END  0x50000000UL
#define VIRT_OWN      { 0x08000000UL, 0x00100000UL } /* GIC */
#define PCI_IRQ       8           /* logical lines 8..11 map to GIC IDs 35..38 */

extern int mk_arm64_poll_idle;
extern int mk_arm64_secure;	/* the machine has secure=on, and we are in that world */

static __inline__ void mk_io_fence(void)
{
	__asm__ __volatile__("dsb sy" ::: "memory");
}
#endif
