/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* See slow.c. */
#ifndef SLOW_H
#define SLOW_H

/* Milliseconds before a transaction list of the driver runs. 0: at once. */
extern unsigned slow_ms;
/* The nth list from now, counted from 1, fails without being run. 0: none. */
extern unsigned slow_fault;
/* The lists that the driver has started so far. */
extern unsigned slow_count;

#endif
