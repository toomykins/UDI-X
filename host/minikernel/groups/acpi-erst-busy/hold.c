/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* The switches between test.c and busy.c, which cannot see each other. */
#include "fault.h"

int erst_hold, erst_fault;
