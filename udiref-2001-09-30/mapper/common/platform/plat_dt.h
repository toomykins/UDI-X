/*
 * mapper/common/platform/plat_dt.h -- turn one flattened-device-tree
 * node into udi_x_platform enumeration attributes
 * (meta/platform/udi_x_platform.h, section A).
 *
 * Whoever owns the device tree calls this: the OS kernel that hands a
 * node to a driver process, or a platform bus mapper that walks the
 * tree itself.  Needs only <udi.h> types; no environment calls.
 *
 * Copyright (c) 2026 the UDI-X port authors.  BSD 2-clause (see
 * fdt.h for the full text).
 */
#ifndef PLAT_DT_H
#define PLAT_DT_H

#include "fdt.h"

/* What the caller knows that the tree does not say. */
typedef struct {
	/* DMA coherence when the tree says nothing (ARM 0, RISC-V 1) */
	int	coherent_default;
	/* the rate in Hz of clock `args' of provider node `prov', as the
	 * OS's clock framework has it, 0 if unknown; NULL: fixed-clock
	 * nodes only */
	udi_ubit32_t (*clock_rate)(const void *blob, int prov,
				   const fdt_u32 *args, int nargs);
} plat_dt_opts_t;

/*
 * Fill at most `max' attributes for `node' of `blob'; returns how many.
 * The node should be a plat_dt_candidate.
 */
udi_ubit32_t plat_dt_attrs(const void *blob, int node,
			   udi_instance_attr_list_t *attrs, udi_ubit32_t max,
			   const plat_dt_opts_t *opts);

/* 1 if the node is something a driver could bind to: enabled, has a
 * `compatible', and every ancestor bus is enabled */
int plat_dt_candidate(const void *blob, int node);

/* the node's unit address part ("10000000"), "" if none */
const char *plat_dt_unit(const void *blob, int node);

#endif
