/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * A BMC on an I2C bus in software, strictbmc.c, for what QEMU's smbus-ipmi never
 * does. It refuses reads until it has a response, as the specification wants,
 * refuses writes, takes only short requests, and damages blocks on demand. The
 * driver "strictbmc" is bound to three devices that strict.c declares and has an
 * i2c_slave child for udi_ssif on each.
 */
#ifndef STRICT_H
#define STRICT_H

#define STRICT_DEVICE	0x5AFE		/* declared with vendor MK_ISA_VENDOR */
#define STRICT_BMCS	3
#define STRICT_ADDRESS	0x20		/* of the first, the others follow */

#define STRICT_OEM	0x30		/* NetFn. The first data byte says how
					 * many to return, as with ipmi_bmc.py */
#define STRICT_ECHO	1
#define STRICT_ENDLESS	2		/* the response has no last block */

/* What happens to a block of a response */
enum {
	STRICT_GOOD,
	STRICT_REFUSED,			/* not acknowledged */
	STRICT_BUS_ERROR,
	STRICT_BAD_COUNT,
	STRICT_SHORT,			/* a middle block of 20 bytes */
	STRICT_SKIPPED			/* the block after it comes instead */
};

struct strict_bmc {
	/* The answer to Get System Interface Capabilities: 0 single blocks, 1 a
	 * first and a last one, 2 any number. Negative: no such command. */
	int	multi;
	unsigned max;			/* longest request */

	/* Only for OEM requests. The counts run down to 0. */
	int	refuse_block, refuse;	/* writes of this block, from 0 */
	int	busy;			/* reads before the response is there */
	int	fault, fault_block, faults;

	unsigned executed;		/* OEM requests */
	unsigned blocks;		/* written for the last one */
	const char *error;		/* a rule that the driver has broken */

	/* private */
	unsigned char req[256], rsp[300];
	unsigned req_len, rsp_len, block;
	int	ready, endless;
};

extern struct strict_bmc strict_bmc[STRICT_BMCS];

void	strict_setup(void);
void	strict_test(void);		/* 7 passes */

#endif
