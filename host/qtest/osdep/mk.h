/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* The kernel services that the minikernel's class clients
 * (../../minikernel/mapper) call, in place of that kernel's own mk.h. */
#ifndef MK_H
#define MK_H

typedef unsigned char	mk_u8;
typedef unsigned short	mk_u16;
typedef unsigned int	mk_u32;
typedef unsigned long	mk_u64;

extern volatile mk_u64 mk_ticks;		/* virtual ms */
#define MK_HZ 1000
void mk_idle(void);
int mk_printf(const char *format, ...) __attribute__((format(printf, 1, 2)));
void mk_panic(const char *format, ...) __attribute__((format(printf, 1, 2), noreturn));

int mk_ramdisk_boot(void);
#endif
