/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* The checks that the groups for TPMs have in common. tpm.sh puts a software
 * TPM behind QEMU's device and tpm.py is the host's half of the test. */
#ifndef TPM_TEST_H
#define TPM_TEST_H

struct tpm_test {
	const char *driver;		/* manifest shortname */
	unsigned long base;		/* of the registers of locality 0 */
	int	crb;			/* the register interface */
	int	line;			/* the interrupt, 0: none */
	int	firmware;		/* has started the TPM before us */
};

/* TPM_TEST_PASSES, unless something fails, and one more with an interrupt. The
 * variant "tpm12" expects a TPM 1.2, and "altered" one wrong response. */
void	tpm_test(const struct tpm_test *p);

#endif
