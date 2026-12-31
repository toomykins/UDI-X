/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* The checks of NE2000 cards behind the driver's back, for the groups ne2k and
 * ne2k-isa. They define the driver's name and the MAC addresses for
 * ../tulip/nictest.h, and drive.py is their other half. */
#ifndef CHIPTEST_H
#define CHIPTEST_H

#include "nictest.h"

#define CMD		0x00
#define ISR		0x07		/* page 0 */

void	chip(mk_u16 base);		/* first: the ports of wire */
int	odd_lengths(void);
int	overflow(void);
int	filter(void);
int	bad_headers(void);
int	lost_interrupts(void);

#endif
