/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/common/isadma/isadma.h -- ISA DMA for drivers of old PC devices.
 *
 * UDI 1.01 leaves "slave DMA (using shared DMA controllers on the
 * motherboard)" out of its System Bus binding. Here the bus bridge gives a
 * device that has DMA channels one more register set, the PC's two 8237
 * controllers. The driver programs its own channel there. This is not a UDI
 * module: each driver compiles isadma.c into its own module.
 *
 * Which channel that is comes from the instance attributes %isa_dma0 and
 * %isa_dma1, UDI_ATTR_UBIT32, lowest channel first. %isa_irq0 to %isa_irq3
 * are the interrupt lines, for a device that has to be told. Declare the ones
 * the driver reads, with the usual setting as the default:
 *	custom %isa_dma0 device 201 202 200 ubit32 2 mutex 0 1 2 3 5 6 7 end 0
 * An environment that does not know them reports UDI_ATTR_NONE.
 *
 * Steps for a driver:
 *   1. Set ISADMA_CONSTRAINTS and get memory with udi_dma_mem_alloc(), at
 *      most ISADMA_MAX bytes in one element. It is then below 16 MiB and does
 *      not cross a 64 KiB boundary, as the page registers need.
 *   2. isadma_list() writes the trans list for the channel. The list has to
 *      stay in place while it is mapped. Map it with regset_idx ISADMA_REGSET,
 *      offset 0, length ISADMA_LENGTH, UDI_PIO_LITTLE_ENDIAN |
 *      UDI_PIO_STRICTORDER and pace 0.
 *   3. For a transfer: isadma_setup() fills the control block's scratch space
 *      (ISADMA_SCRATCH bytes), udi_pio_trans() with ISADMA_PROGRAM opens the
 *      channel, then the device gets its command.
 *   4. After the device's interrupt, udi_pio_trans() with ISADMA_STOP closes
 *      the channel. isadma_left() turns the result into the bytes not moved.
 *      Also do this before the memory is freed. ISADMA_COUNT reads the same
 *      while the channel runs, to follow an ISADMA_AUTO transfer.
 *
 * All drivers share one address flip-flop per controller. One trans list
 * therefore does everything that depends on it, and the bridge must not let
 * the lists of two drivers overlap. Nothing here writes a register that
 * affects other channels.
 */
#ifndef ISADMA_H
#define ISADMA_H

#define ISADMA_REGSET	6
#define ISADMA_LENGTH	0x40
#define ISADMA_MAX	0x10000UL

/* entries for udi_dma_constraints_attr_set() */
#define ISADMA_CONSTRAINTS \
	{ UDI_DMA_ADDRESSABLE_BITS, 24 }, \
	{ UDI_DMA_ADDR_FIXED_BITS, 16 }, \
	{ UDI_DMA_ADDR_FIXED_TYPE, UDI_DMA_FIXED_ELEMENT }, \
	{ UDI_DMA_ELEMENT_ALIGNMENT_BITS, 1 }, \
	{ UDI_DMA_SCGTH_MAX_ELEMENTS, 1 }, \
	{ UDI_DMA_SCGTH_FORMAT, UDI_SCGTH_32 | UDI_SCGTH_DRIVER_MAPPED }

/* labels of the trans list */
#define ISADMA_PROGRAM	1
#define ISADMA_STOP	2
#define ISADMA_COUNT	3

/* mode, the 8237's bits. Without another one the device moves blocks as it
 * demands them, and most ISA devices want ISADMA_SINGLE. */
#define ISADMA_TO_DEVICE	0x08
#define ISADMA_FROM_DEVICE	0x04
#define ISADMA_AUTO		0x10	/* start over at the end */
#define ISADMA_SINGLE		0x40

#define ISADMA_SCRATCH	6
#define ISADMA_LIST	48		/* elements of the trans list */

/* The same layout as udi_pio_trans_t, which is a const type. Cast it for
 * udi_pio_map(). */
typedef struct {
	udi_ubit8_t	pio_op, tran_size;
	udi_ubit16_t	operand;
} isadma_trans_t;

/* Channels 0 to 3 move bytes, 5 to 7 16-bit words. Returns the list's length,
 * or 0 for any other channel. */
udi_ubit16_t isadma_list(isadma_trans_t *list, udi_ubit32_t channel);
/* FALSE: this channel cannot do such a transfer. */
udi_boolean_t isadma_setup(void *scratch, udi_ubit32_t channel, udi_ubit32_t busaddr,
			   udi_ubit32_t length, udi_ubit8_t mode);
udi_ubit32_t isadma_left(udi_ubit32_t channel, udi_ubit16_t result);

#endif
