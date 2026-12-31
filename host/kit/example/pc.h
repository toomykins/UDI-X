/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */
#ifndef PC_H
#define PC_H

#include <stdint.h>

static inline void out8(uint16_t port, uint8_t v)
{ __asm__ __volatile__("outb %0, %1" : : "a"(v), "Nd"(port)); }
static inline uint8_t in8(uint16_t port)
{ uint8_t v; __asm__ __volatile__("inb %1, %0" : "=a"(v) : "Nd"(port)); return v; }

void print(const char *text);
void end(int failed) __attribute__((noreturn));	/* and leave QEMU */

#endif
