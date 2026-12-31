/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* What the guest half of a drop-in test group uses besides mk.h, mk_udi.h
 * and the mapper headers. ../groups/README.md explains each part. */
#ifndef MK_GROUP_H
#define MK_GROUP_H

#include "mk.h"

/* A string attribute for a PCI function or ISA device: what a host would take
 * from the firmware's tables. A list ends with name 0. */
typedef struct {
	mk_u16	vendor, device;
	const char *name, *value;
} mk_attr_t;

typedef struct mk_group {
	const char *name;		/* the directory name */
	void	(*test)(void);		/* reports with mk_pass and mk_fail */
	void	(*setup)(void);		/* 0, or runs before UDI starts */
	const char *use;		/* 0, or ordinary modules to load that
					 * other boots leave out: names
					 * separated by spaces */
	const char *skip;		/* 0, or ordinary modules not to load */
	const mk_isa_dev_t *isa;	/* 0, or devices of the PC at fixed
					 * addresses, ended by vendor 0 */
	const char *compatible;		/* 0, or devices of the virt boards:
					 * device tree names, separated by
					 * spaces */
	const mk_attr_t *attrs;		/* 0, or attributes of PCI functions */
} mk_group_t;

/* MK_GROUP = { .name = "edu", .test = test }; once per group. */
#define MK_GROUP static const mk_group_t mk_group_entry \
	__attribute__((section("mk_groups"), used, aligned(8)))

/* ---- launcher and guest ----------------------------------------------- */
const char *mk_variant(void);		/* "" in the plain boot */
/* Copy the fw_cfg file opt/org.udi-x/<name> as a string. The full length, or
 * -1 if the launcher passed none. */
int	mk_option(const char *name, char *buf, unsigned long size);
/* Print "HOST: <request>" and wait for drive.py to answer with a line, which
 * goes to reply (may be 0). 0 after a timeout, which is also reported. Not
 * with -icount and sleep=off, where the guest's clock outruns the host. */
int	mk_host(const char *request, char *reply, unsigned long size);
/* Print the same line and go on at once. UDI does not run, so this is for what
 * the host has to do while it stands still. drive.py must not answer. */
void	mk_tell(const char *request);

/* ---- results ----------------------------------------------------------- */
int	mk_pass(const char *fmt, ...) __attribute__((format(printf, 1, 2)));	/* 1 */
int	mk_fail(const char *fmt, ...) __attribute__((format(printf, 1, 2)));	/* 0 */

/* ---- devices and drivers ----------------------------------------------- */
/* The nth function with these IDs, in bus order, or 0. */
const mk_pci_dev_t *mk_pci_by_id(unsigned vendor, unsigned device, int n);
/* Run UDI until ready() is nonzero, which is returned, or ms have passed. */
int	mk_wait(int (*ready)(void), unsigned long ms);
int	mk_bound(const char *driver);	/* instances, by manifest shortname */
/* Ask the management agent to unbind the first instance, children first.
 * mk_unbind_start returns 0 if there is none. mk_unbind also waits. */
int	mk_unbind_start(const char *driver);
int	mk_unbind_done(void);
int	mk_unbind(const char *driver, unsigned long ms);
/* Load an unloaded driver or mapper again and offer it the devices, as at the
 * start. Several modules of an image can have the same name: this takes the one
 * that belongs to this boot, or one that the group skips at the start, so do not
 * search mk_modules yourself. Returns the UDI status of the installation. */
#define MK_NO_MODULE	0xFFFFFFFFU	/* not in this boot, or out of memory */
unsigned mk_load(const char *name);
/* AArch64 with -icount and sleep=off: call from setup (see mk_idle). */
void	mk_idle_poll(void);

/* ---- test data --------------------------------------------------------- */
/* Byte i of an endless stream. pattern() in drive.py's guest object agrees. */
mk_u8	mk_pattern(mk_u32 seed, mk_u32 i);

/* ---- for the kernel and the osdep --------------------------------------- */
void	mk_group_init(void);
int	mk_group_run(void);		/* the number of failures */
int	mk_word_in(const char *word, const char *list);

#endif
