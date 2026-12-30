/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* The 53C8xx registers that the driver uses, and the interface between the
 * driver (lsi53c8xx.c) and the program that the chip runs (script.c). */
#ifndef LSI53C8XX_H
#define LSI53C8XX_H

/* ---- registers, in BAR 1 ----------------------------------------------- */

#define R_SCNTL0	0x00
#define  SCNTL0_INIT	0xC8	/* full arbitration, check parity */
#define R_SCNTL1	0x01
#define  SCNTL1_RST	0x08	/* drive RST/ */
#define R_SCNTL2	0x02
#define R_SCNTL3	0x03
#define  SCNTL3_40MHZ	0x03	/* asynchronous core clock from 40 MHz */
#define R_SCID		0x04
#define  SCID_RRE	0x40	/* respond to reselection */
#define R_SXFER		0x05
#define R_SSID		0x0A
#define R_DSTAT		0x0C
#define  DSTAT_MDPE	0x40	/* parity error as bus master */
#define  DSTAT_BF	0x20	/* bus fault */
#define  DSTAT_ABRT	0x10
#define  DSTAT_SSI	0x08
#define  DSTAT_SIR	0x04	/* INT instruction */
#define  DSTAT_IID	0x01	/* illegal instruction */
#define R_SSTAT0	0x0D
#define  SSTAT0_OLF	0x20	/* a byte is left in the output latch */
#define R_ISTAT		0x14	/* the only one to touch while SCRIPTS run */
#define  ISTAT_SRST	0x40
#define  ISTAT_SIGP	0x20
#define  ISTAT_SIP	0x02	/* SCSI interrupt */
#define  ISTAT_DIP	0x01	/* DMA interrupt */
#define  ISTAT_PENDING	(ISTAT_SIP | ISTAT_DIP)
#define R_CTEST2	0x1A
#define R_CTEST3	0x1B
#define  CTEST3_CLF	0x04	/* clear the DMA FIFO */
#define R_DFIFO		0x20
#define R_DBC		0x24	/* 24 bits, then DCMD */
#define R_DSP		0x2C
#define R_DSPS		0x30
#define R_SCRATCHA	0x34
#define R_DMODE		0x38
#define R_DIEN		0x39
#define R_DCNTL		0x3B
#define  DCNTL_COM	0x01	/* reselection leaves SFBR alone */
#define R_SIEN0		0x40
#define R_SIEN1		0x41
#define R_SIST0		0x42
#define  SIST0_MA	0x80	/* phase mismatch */
#define  SIST0_SGE	0x08	/* gross error */
#define  SIST0_UDC	0x04	/* unexpected disconnect */
#define  SIST0_RST	0x02	/* bus reset seen */
#define  SIST0_PAR	0x01	/* parity error */
#define R_SIST1		0x43
#define  SIST1_STO	0x04	/* selection timeout */
#define R_STIME0	0x48
#define  STIME0_SEL	0x0D	/* 409.6 ms: the first value above 250 */
#define R_STIME1	0x49
#define R_RESPID	0x4A
#define R_STEST2	0x4E
#define R_STEST3	0x4F
#define  STEST3_TE	0x80	/* TolerANT receivers and drivers */
#define  STEST3_CSF	0x02	/* clear the SCSI FIFO */
#define REG_SIZE	0x100

/* ---- memory that the chip shares --------------------------------------- */

#define MAX_TARGETS	16
#define HOST_ID		7

/* The bucket takes data that nobody asked for. The common part of the program
 * follows, then one block per target with its own copy of the rest. */
#define BUCKET_SIZE	4096
#define BLOCK_SIZE	1024
#define COMMON_AT	BUCKET_SIZE
#define BLOCK_AT(t)	(COMMON_AT + BLOCK_SIZE * (1 + (udi_ubit32_t)(t)))
#define CHIP_MEM(n)	BLOCK_AT(n)

/* data in a target's block, after the code */
#define B_CDB		0x200	/* 16 bytes */
#define B_STATUS	0x210
#define B_MSG_IN	0x211
#define B_IDENTIFY	0x212
#define B_ABORT		0x213	/* IDENTIFY and the message of S_ABORT */
#define B_SMALL		0x300	/* INQUIRY and sense data */
#define SMALL_SIZE	0x100

/* Places in the program. C_ are in the common part, the others in a target's
 * block. */
enum {
	S_NONE,
	C_IDLE,			/* wait for a target, or for SIGP */
	C_RESELECTED,		/* find out which target it is */
	C_TABLE,		/* a jump for each target that may come back */
	C_WOKEN,
	S_START,		/* select the target, send the command */
	S_COMMAND,		/* MOVE of the CDB */
	S_DISPATCH,		/* follow the target's phases */
	S_IN,			/* MOVE of data in, or S_OVER_IN's copy */
	S_OUT,			/* the same for data out */
	S_STATUS,
	S_MESSAGE,
	S_ACCEPT,		/* acknowledge the message and go on */
	S_DISCONNECT,
	S_BACK,			/* reselected */
	S_LOST,
	S_ABORT,		/* select the target for an abort message */
	S_DROP,			/* abort the command on the bus */
	S_DROPPED,
	S_OVER_IN,
	S_OVER_OUT,
	N_PLACES
};

/* Why the program stopped: DSPS has the code and, from bit 8, the target. */
enum {
	A_WOKEN = 1,		/* SIGP */
	A_STRAY,		/* reselected by a target without a command */
	A_LOST,			/* reselected instead of selecting */
	A_DONE,			/* status and COMMAND COMPLETE received */
	A_ABORTED,		/* abort message sent */
	A_PHASE,		/* a reserved phase */
	A_MESSAGE,		/* a message that the program does not know */
	A_OVER_IN,		/* the target has more data */
	A_OVER_OUT,		/* the target wants more data */
	A_SHORT_IN,		/* see STOP_IF_SHORT in script.c */
	A_SHORT_OUT
};

/* instructions that the driver writes itself */
#define OP_MOVE_OUT	0x08000000UL
#define OP_MOVE_IN	0x09000000UL
#define OP_MOVE_COMMAND	0x0A000000UL
#define OP_INT		0x98080000UL

typedef struct {
	udi_ubit8_t	*va;
	udi_ubit32_t	bus;
	udi_ubit8_t	targets;
	udi_ubit16_t	at[N_PLACES];	/* offsets in the part or the block */
} lsi_script_t;

/* Write the program for s->targets targets to s->va. FALSE if it does not
 * fit, which is a mistake in the program. */
udi_boolean_t lsi_script_load(lsi_script_t *s);
/* The place's bus address. t does not matter for C_ places. */
udi_ubit32_t lsi_script_at(const lsi_script_t *s, int place, int t);
/* Let a target reselect, or not. */
void lsi_script_expect(lsi_script_t *s, int t, udi_boolean_t yes);

void lsi_put32(udi_ubit8_t *p, udi_ubit32_t v);
udi_ubit32_t lsi_get32(const udi_ubit8_t *p);

#endif
