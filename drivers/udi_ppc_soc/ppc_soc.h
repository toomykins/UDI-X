/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

#ifndef PPC_SOC_H
#define PPC_SOC_H

extern const gio_platform_kind_t qoriq_gpio, ppc4xx_iic, ppc405_gpt, bubinga_fpga;

typedef struct {
	udi_ubit32_t	watched;	/* pins whose edges the client wants, as in
					 * the registers */
} gpio_state_t;

typedef struct {
	int		step;		/* the list that runs or was the last */
	udi_boolean_t	bound;		/* the probe is over */
	udi_boolean_t	seen;		/* an interrupt since the last look */
	udi_boolean_t	expired;
	udi_boolean_t	reading;
	udi_boolean_t	counted;
	udi_ubit32_t	n_out, n_in;
	udi_ubit32_t	pos;		/* bytes sent, or received */
	udi_ubit32_t	part;		/* bytes on their way */
	udi_status_t	result;
} iic_state_t;

typedef struct {
	udi_ubit32_t	mode;
	udi_ubit32_t	expired;	/* how often */
	udi_ubit32_t	period;		/* ticks */
	udi_ubit32_t	last;		/* the counter at the start or last expiry */
} gpt_timer_t;

#define GPT_TIMERS	5
typedef struct {
	int		step;		/* what the list that runs is for */
	udi_ubit8_t	due;		/* timers whose interrupt has come */
	udi_ubit8_t	at;		/* the timer that is being looked at */
	udi_boolean_t	waiting;	/* a request, for that to end */
	udi_ubit32_t	new_mode, new_period;
	udi_ubit8_t	reply[24];
	gpt_timer_t	timer[GPT_TIMERS];
} gpt_state_t;

/* The region data */
typedef struct {
	gio_platform_t	p;		/* first */
	union {
		gpio_state_t	gpio;
		iic_state_t	iic;
		gpt_state_t	gpt;
	} u;
} ppc_soc_t;

#endif
