/*
 * host/minikernel/osdep/mk_modules.h -- the static module table, generated
 * at build time from each module's udiprops.txt by tools/gen_sprops.py.
 * Entry 0 is the environment module "udi"; then metas, mappers, drivers.
 *
 * Copyright (c) 2026 the UDI-X port authors.
 * SPDX-License-Identifier: BSD-3-Clause
 */
#ifndef MK_MODULES_H
#define MK_MODULES_H

typedef struct {
	const char	*name;		/* meta: provides name; else shortname */
	void		*info;		/* &<prefix>_meta_info / _init_info */
	int		is_meta;
	const char	*sprops;	/* NUL-separated property lines */
	unsigned int	sprops_len;
	const char	*groups;	/* 0: ordinary; else the drop-in groups
					 * that load it, space separated */
} mk_module_t;

extern const mk_module_t	mk_modules[];
extern const unsigned int	mk_nmodules;
unsigned int mk_pci_match(unsigned int vendor, unsigned int device);

#endif
