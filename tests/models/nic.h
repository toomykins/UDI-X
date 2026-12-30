/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* Interfaces between the mock VFIO host and its device models. */
#ifndef MOCK_NIC_H
#define MOCK_NIC_H
#include <stdint.h>
#include <stdio.h>

int model_bus_master(void);
int model_io_decode(void);

void *model_tulip_init(const uint8_t mac[6]);
void model_tulip_add_arena(uintptr_t va, uint32_t bus, uintptr_t size);
void model_tulip_del_arena(uintptr_t va);
int model_tulip_inject(const uint8_t *frame, uint32_t len);
void model_tulip_tick(void);
int model_tulip_wire_get(uint8_t *buf, uint32_t max);
int model_tulip_irq_level(void);
unsigned long model_tulip_bad_bus(void);
unsigned long model_tulip_no_master(void);
uint32_t model_tulip_io_read(uint32_t off);
void model_tulip_io_write(uint32_t off, uint32_t v);
void *model_ne2k_init(const uint8_t mac[6]);
int model_ne2k_inject(const uint8_t *frame, uint32_t len);
void model_ne2k_tick(void);
int model_ne2k_wire_get(uint8_t *buf, uint32_t max);
int model_ne2k_irq_level(void);
uint32_t model_ne2k_io_read(uint32_t off, uint32_t width);
void model_ne2k_io_write(uint32_t off, uint32_t width, uint32_t val);
void *model_rtl8168_init(const uint8_t mac[6]);
uint32_t model_rtl8168_mmio_read(uint32_t off, uint32_t width);
void model_rtl8168_mmio_write(uint32_t off, uint32_t width, uint32_t val);
uint32_t model_rtl8168_bar_size(void);
void model_rtl8168_add_arena(uintptr_t va, uint32_t bus, uintptr_t size);
void model_rtl8168_del_arena(uintptr_t va);
int model_rtl8168_inject(const uint8_t *frame, uint32_t len);
int model_rtl8168_wire_get(uint8_t *buf, uint32_t max);
void model_rtl8168_tick(void);
int model_rtl8168_irq_level(void);
unsigned long model_rtl8168_irq_edges(void);
unsigned long model_rtl8168_bad_bus(void);
unsigned long model_rtl8168_no_master(void);
unsigned long model_rtl8168_suspicious(void);

void model_tulip_set_link(int up);
unsigned model_tulip_rx_pending(void);
void model_tulip_dump(FILE *f);
unsigned long model_tulip_mii_reads(void);
unsigned long model_tulip_io_accesses(void);
void model_ne2k_dump(FILE *f);
unsigned long model_ne2k_rx_dropped(void);
unsigned long model_ne2k_bad_width(void);
void model_rtl8168_set_link(int up);
unsigned long model_rtl8168_rx_dropped(void);
void model_rtl8168_dump(FILE *f);
#endif
