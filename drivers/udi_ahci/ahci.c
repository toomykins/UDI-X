/*
 * drivers/udi_ahci/ahci.c -- UDI 1.01 AHCI 1.3.1 SATA host adapter driver
 * (PCI class 01/06/01, or a platform node).  A udi_scsi HD (host adapter)
 * driver: each port with a usable ATA or ATAPI device is one SCSI child
 * (bus 0, target = port number, LUN 0), so the SCSI disk mapper and any
 * other udi_scsi PD work on it unchanged.  The SCSI translation (SAT), the
 * read-only gate, ATAPI pass-through with autosense and IDENTIFY parsing
 * are drivers/common/sat (shared with drivers/udi_ata); this file is the
 * AHCI transport under it.
 *
 *   HBA          BIOS/OS hand-off (CAP2.BOH / BOHC), GHC.AE, GHC.HR reset,
 *                CAP / PI, GHC.IE; registers in ABAR (BAR 5, MMIO).
 *   Platform     nodes that udiprops.txt names by `compatible': register
 *                set 0 is the HBA, interrupt 0 its line.  Clocks, resets
 *                and power are on (firmware or the bus did it).  DMA above
 *                4 GiB if CAP.S64A; PCI HBAs always get pages below, as
 *                some claim S64A wrongly.  The Allwinner A10's SATA PHY
 *                and port DMA register are set up here (sunxi_phy).
 *   Ports        per port with a device: one 4 KiB DMA page holding the
 *                command list (1 KiB), the received-FIS area (256 B) and up
 *                to AHCI_NSLOT command tables (384 B: CFIS, ACMD, 16 PRDs);
 *                PxCMD.FRE / ST sequencing, COMRESET, link (PxSSTS.DET)
 *                and device (PxTFD, PxSIG) detection.  ATA disks and ATAPI
 *                devices are used; port multipliers (PxSIG 96690101h) and
 *                enclosure bridges (C33C0101h) are detected and reported,
 *                not used.
 *   Data         bounce pages from one per-HBA pool (AHCI_POOL pages of
 *                4 KiB, one PRD each); OUT data copied in with
 *                udi_buf_read, IN data out with udi_buf_write.  A command
 *                moves at most AHCI_MAXPG pages (64 KiB = 128 sectors);
 *                the SAT layer splits larger requests.
 *   Commands     one non-NCQ command per port at a time; with NCQ
 *                (AHCI_NCQ build flag or instance attribute "%ahci_ncq")
 *                disks that have it get READ/WRITE FPDMA QUEUED, up to
 *                AHCI_NSLOT tags outstanding (never mixed with non-NCQ
 *                commands).
 *   Errors       AHCI 1.3.1 section 6.2.2: TFES (task file error): stop the
 *                port (ST, wait CR), clear SERR/IS, CLO (or COMRESET) if
 *                BSY/DRQ stuck, start again; the failing command ends with
 *                the device's status/error (SAT turns it into sense data).
 *                Under NCQ the failing tag comes from READ LOG EXT log 10h;
 *                the other commands are issued again.  HBFS/HBDS (host bus
 *                errors) and IFS (interface fatal): stop, COMRESET, start;
 *                the commands end with a DMA / hardware error (IFS is
 *                retried).  A command past its timeout: stop, COMRESET,
 *                start, UDI_STAT_TIMEOUT.
 *   Hot plug     not supported: PxIS.PCS / PRCS are noticed and logged; a
 *                device that goes away fails its commands with
 *                UDI_SCSI_STAT_NOT_PRESENT and stays gone; a device that
 *                arrives is logged only.
 *   Interrupts   one attachment.  The preprocessing list reads IS, masks
 *                (PxIE = 0) every port it names and clears IS, so INTx
 *                drops; the region reads and clears PxIS and restores PxIE
 *                (SNAP).  A 2 ms tick polls ports with commands
 *                outstanding (the driver also runs with no interrupt), and
 *                every port every 512 ms.
 *
 * READ-ONLY BY DEFAULT, like udi_ata and udi_umass: every SCSI command
 * off the read-only allowlist and every OUT data phase is refused with
 * 07/27/00 before anything reaches a device, unless
 *   - the HBA is QEMU's (PCI subsystem vendor 1AF4h) and the device's
 *     IDENTIFY model starts with "QEMU " (a scratch image), or
 *   - the instance attribute "%ahci_allow_writes" is nonzero, or
 *   - the driver is built with -DAHCI_ALLOW_WRITES (scratch images only).
 * MODE SENSE reports the WP bit accordingly.
 *
 * Written from the Serial ATA AHCI 1.3.1 specification (registers, the
 * command list / FIS / command table layouts, section 10 initialisation,
 * BIOS/OS hand-off, port stop/start rules, section 6 error recovery),
 * SATA 2.6 / 3.x (FIS layouts, signatures, COMRESET, SStatus / SError)
 * and ATA8-ACS (FPDMA QUEUED, READ LOG EXT, the NCQ Command Error log).
 * The structure follows OpenBSD's split between ahci(4) and atascsi(4);
 * no code was copied from any other driver.  See PROVENANCE.md.
 *
 * Copyright (c) 2026 the UDI-X port authors.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in the
 *    documentation and/or other materials provided with the distribution.
 * 3. Neither the name of the copyright holder nor the names of its
 *    contributors may be used to endorse or promote products derived from
 *    this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE AUTHORS AND CONTRIBUTORS ``AS IS'' AND
 * ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 * ARE DISCLAIMED.  IN NO EVENT SHALL THE AUTHORS OR CONTRIBUTORS BE LIABLE
 * FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
 * DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS
 * OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION)
 * HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY
 * OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF
 * SUCH DAMAGE.
 */

#ifndef UDI_VERSION
#define UDI_VERSION		0x101
#endif
#ifndef UDI_PHYSIO_VERSION
#define UDI_PHYSIO_VERSION	0x101
#endif
#ifndef UDI_PCI_VERSION
#define UDI_PCI_VERSION		0x101
#endif
#ifndef UDI_SCSI_VERSION
#define UDI_SCSI_VERSION	0x101
#endif
#include <udi.h>
#include <udi_physio.h>
#include <udi_pci.h>
#include <udi_scsi.h>
#include "../common/sat/sat.h"

#ifdef AHCI_DEBUG
#define DPRINTF(x)	udi_debug_printf x
#else
#define DPRINTF(x)	((void)0)
#endif

/* ---- indices (udiprops.txt) ----------------------------------------- */

#define AHCI_META_BUS		1
#define AHCI_META_SCSI		2

#define AHCI_OPS_DEV		1
#define AHCI_OPS_SCSI		2
#define AHCI_OPS_IRQ		3

#define AHCI_CB_BUS_BIND	1
#define AHCI_CB_INTR		2
#define AHCI_CB_INTR_EVENT	3
#define AHCI_CB_GCB		4
#define AHCI_CB_INTR_DETACH	5

/* ---- tunables -------------------------------------------------------- */

#define AHCI_MAXPORTS		32
#define AHCI_PAGE		4096
#ifndef AHCI_NSLOT
#define AHCI_NSLOT		4	/* SCSI requests in flight per port */
#endif
#define AHCI_MAXPG		16	/* bounce pages per command: 64 KiB */
#ifndef AHCI_POOL
#define AHCI_POOL		32	/* bounce pages per HBA */
#endif
#define AHCI_MAX_SECT		(AHCI_MAXPG * AHCI_PAGE / 512)
#define AHCI_QLEN		32	/* queued SCSI requests per port */
#define AHCI_TICK_MS		2
#define AHCI_WATCH_MS		512	/* idle ports: hot-plug watch */
#ifndef AHCI_MAX_TIMEOUT_MS
#define AHCI_MAX_TIMEOUT_MS	30000	/* cap on a PD's timeout */
#endif
#ifndef AHCI_DEF_TIMEOUT_MS
#define AHCI_DEF_TIMEOUT_MS	10000	/* PD gave none / internal */
#endif
#ifndef AHCI_PROBE_TIMEOUT_MS
#define AHCI_PROBE_TIMEOUT_MS	5000	/* IDENTIFY, READ LOG EXT */
#endif
#ifndef AHCI_READY_MS
#define AHCI_READY_MS		31000	/* BSY after reset (ATA: 31 s) */
#endif
#define AHCI_LINK_MS		1000	/* DET = 3 after reset / COMRESET */
#define AHCI_STOP_MS		500	/* CR / FR to clear (AHCI 10.1.2) */
#define AHCI_HR_MS		1000	/* GHC.HR to clear */
#define AHCI_PHY_MS		20	/* A10 PHY: power-up or calibration,
					   some 50 us */
#define AHCI_RETRIES		2	/* re-issues after IFS / NCQ abort */
#define AHCI_NUM_INTR_EVENT_CBS	4
#define AHCI_N_ATTR		10

/* ---- AHCI registers ---------------------------------------------------- */

/* generic host control (ABAR + x) */
#define HBA_CAP		0x00
#define HBA_GHC		0x04
#define HBA_IS		0x08
#define HBA_PI		0x0C
#define HBA_VS		0x10
#define HBA_CAP2	0x24
#define HBA_BOHC	0x28

#define CAP_NP(c)	((c) & 0x1F)
#define CAP_NCS(c)	(((c) >> 8) & 0x1F)
#define CAP_SSS		(1UL << 27)
#define CAP_SCLO	(1UL << 24)
#define CAP_SPM		(1UL << 17)
#define CAP_SNCQ	(1UL << 30)
#define CAP_S64A	(1UL << 31)

#define GHC_HR		0x00000001UL
#define GHC_IE		0x00000002UL
#define GHC_AE		0x80000000UL

#define CAP2_BOH	0x00000001UL
#define BOHC_BOS	0x00000001UL
#define BOHC_OOS	0x00000002UL
#define BOHC_BB		0x00000010UL

/* port registers (ABAR + 0x100 + port * 0x80 + x) */
#define PORT_BASE(n)	(0x100UL + 0x80UL * (n))
#define P_CLB		0x00
#define P_CLBU		0x04
#define P_FB		0x08
#define P_FBU		0x0C
#define P_IS		0x10
#define P_IE		0x14
#define P_CMD		0x18
#define P_TFD		0x20
#define P_SIG		0x24
#define P_SSTS		0x28
#define P_SCTL		0x2C
#define P_SERR		0x30
#define P_SACT		0x34
#define P_CI		0x38
#define P_DMACR		0x70		/* Synopsys cores: DMA bursts */

#define IS_DHRS		0x00000001UL
#define IS_PSS		0x00000002UL
#define IS_DSS		0x00000004UL
#define IS_SDBS		0x00000008UL
#define IS_UFS		0x00000010UL
#define IS_DPS		0x00000020UL
#define IS_PCS		0x00000040UL
#define IS_PRCS		0x00400000UL
#define IS_OFS		0x01000000UL
#define IS_INFS		0x04000000UL
#define IS_IFS		0x08000000UL
#define IS_HBDS		0x10000000UL
#define IS_HBFS		0x20000000UL
#define IS_TFES		0x40000000UL
#define IS_FATAL	(IS_IFS | IS_HBDS | IS_HBFS)
#define IS_ERRORS	(IS_FATAL | IS_TFES | IS_OFS | IS_INFS | IS_UFS)
#define IE_WANT		(IS_DHRS | IS_PSS | IS_DSS | IS_SDBS | IS_UFS | IS_DPS | \
			 IS_PCS | IS_PRCS | IS_OFS | IS_INFS | IS_IFS | \
			 IS_HBDS | IS_HBFS | IS_TFES)

#define CMD_ST		0x00000001UL
#define CMD_SUD		0x00000002UL
#define CMD_POD		0x00000004UL
#define CMD_CLO		0x00000008UL
#define CMD_FRE		0x00000010UL
#define CMD_FR		0x00004000UL
#define CMD_CR		0x00008000UL
#define CMD_ATAPI	0x01000000UL

#define TFD_STS(t)	((t) & 0xFF)
#define TFD_ERR(t)	(((t) >> 8) & 0xFF)

#define SSTS_DET(s)	((s) & 0x0F)
#define DET_NONE	0
#define DET_NOPHY	1
#define DET_OK		3
#define SCTL_COMRESET	0x301UL		/* DET = 1, IPM = 3 (no partial/
					   slumber) */
#define SCTL_IDLE	0x300UL
#define SERR_DIAG_N	0x00010000UL
#define SERR_DIAG_X	0x04000000UL

/*
 * Allwinner A10: the PHY is configured through registers of the HBA in the
 * vendor range.  The manual leaves them out; names and values are those of
 * the vendor's code, as other drivers have them.
 */
#define SX_PHYCS0	0xC0
#define SX_PHYCS1	0xC4
#define SX_PHYCS2	0xC8
#define SX_RWC		0xFC
/* PxDMACR: transactions of 8 dwords and a burst limit, both ways */
#define SX_DMACR_MASK	0x0000FFFFUL
#define SX_DMACR	0x00004433UL

/* signatures (PxSIG) */
#define SIG_ATA		0x00000101UL
#define SIG_ATAPI	0xEB140101UL
#define SIG_PM		0x96690101UL
#define SIG_SEMB	0xC33C0101UL

/* DMA layout of a port's page */
#define CL_OFF		0x000		/* command list, 32 x 32 bytes */
#define RFIS_OFF	0x400		/* received FIS, 256 bytes */
#define RF_D2H		0x40		/* D2H register FIS in it */
#define CT_OFF		0x500		/* command tables */
#define CT_SIZE		0x180		/* 0x80 + 16 PRDs */
#define CT_PRDT		0x80
#define CT_ACMD		0x40
#define CT_MAX		((AHCI_PAGE - CT_OFF) / CT_SIZE)	/* 7 */

/* ---- trans lists -------------------------------------------------------- */

#define B4	UDI_PIO_4BYTE
#define R0	UDI_PIO_R0
#define R1	UDI_PIO_R1
#define R2	UDI_PIO_R2
#define R3	UDI_PIO_R3
#define R4	UDI_PIO_R4
#define R5	UDI_PIO_R5
#define R6	UDI_PIO_R6
#define R7	UDI_PIO_R7
#define MOV(rd, rs)	{ UDI_PIO_STORE + UDI_PIO_DIRECT + (rd), B4, (rs) }
#define LDM(ra, rd)	{ UDI_PIO_LOAD + UDI_PIO_MEM + (ra), B4, (rd) }
#define STM(ra, rs)	{ UDI_PIO_STORE + UDI_PIO_MEM + (ra), B4, (rs) }
#define IMM(r, v)	{ UDI_PIO_LOAD_IMM + (r), UDI_PIO_2BYTE, (v) }
#define ADDI(r, v)	{ UDI_PIO_ADD_IMM + (r), B4, (v) }
#define ANDR(r, s)	{ UDI_PIO_AND + (r), B4, (s) }
#define ORR(r, s)	{ UDI_PIO_OR + (r), B4, (s) }
#define LABEL(n)	{ UDI_PIO_LABEL, 0, (n) }
#define BR(n)		{ UDI_PIO_BRANCH, 0, (n) }
#define SKIPNZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_NZ }
#define SKIPZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_Z }
#define ENDI(v)		{ UDI_PIO_END_IMM, UDI_PIO_2BYTE, (v) }
#define ENDR(r)		{ UDI_PIO_END, UDI_PIO_2BYTE, (r) }
/* 32-bit register at a constant offset / at the offset in register ra */
#define IN4(r, off)	{ UDI_PIO_IN + UDI_PIO_DIRECT + (r), B4, (off) }
#define OUT4(r, off)	{ UDI_PIO_OUT + UDI_PIO_DIRECT + (r), B4, (off) }
#define INI(r, ra)	{ UDI_PIO_IN_IND + (r), B4, (ra) }
#define OUTI(r, ra)	{ UDI_PIO_OUT_IND + (r), B4, (ra) }
/* r := mem[off]; mem[off] := r (R7 is the address register) */
#define LDO(r, off)	IMM(R7, off), LDM(R7, r)
#define STO(off, r)	IMM(R7, off), STM(R7, r)

/* the trans-list parameter block (mem) of the HBA and of each port */
#define M_OFF		0	/* register offset (RD / WR / RMW) */
#define M_VAL		4	/* value written / read */
#define M_MASK		8	/* RMW: kept bits */
#define M_SET		12	/* RMW: set bits */
#define M_IS		16	/* SNAP results ... */
#define M_CI		20
#define M_SACT		24
#define M_TFD		28
#define M_SERR		32
#define M_SSTS		36
#define M_CMD		40
#define M_SIG		44
#define M_IE		48	/* SNAP: PxIE to restore */
#define M_ICI		52	/* ISSUE: PxCI bits */
#define M_ISACT		56	/* ISSUE: PxSACT bits (NCQ) */
#define M_SIZE		64

/*
 * Register list, for the HBA's handle (generic host control, 0x100 bytes)
 * and for each port's handle (its 0x80 bytes):
 *
 *   1 RD     mem[M_VAL] := reg[mem[M_OFF]]
 *   2 WR     reg[mem[M_OFF]] := mem[M_VAL]
 *   3 RMW    reg[mem[M_OFF]] := (reg & mem[M_MASK]) | mem[M_SET]; the
 *            value written to mem[M_VAL]
 *   4 SNAP   (port) PxIS read and written back (cleared), then SERR, CI,
 *            SACT, TFD, SSTS, CMD, SIG read; PxIE := mem[M_IE]
 *   5 ISSUE  (port) PxSACT := mem[M_ISACT] if nonzero; PxCI := mem[M_ICI]
 */
static udi_pio_trans_t reg_list[] = {
	ENDI(0),
	LABEL(1),
	LDO(R0, M_OFF), INI(R1, R0), STO(M_VAL, R1),
	ENDI(0),
	LABEL(2),
	LDO(R0, M_OFF), LDO(R1, M_VAL), OUTI(R1, R0),
	ENDI(0),
	LABEL(3),
	LDO(R0, M_OFF), INI(R1, R0), LDO(R2, M_MASK), ANDR(R1, R2),
	LDO(R2, M_SET), ORR(R1, R2), OUTI(R1, R0), STO(M_VAL, R1),
	ENDI(0),
	LABEL(4),
	IN4(R0, P_IS), OUT4(R0, P_IS), STO(M_IS, R0),
	IN4(R0, P_SERR), STO(M_SERR, R0),
	IN4(R0, P_CI), STO(M_CI, R0),
	IN4(R0, P_SACT), STO(M_SACT, R0),
	IN4(R0, P_TFD), STO(M_TFD, R0),
	IN4(R0, P_SSTS), STO(M_SSTS, R0),
	IN4(R0, P_CMD), STO(M_CMD, R0),
	IN4(R0, P_SIG), STO(M_SIG, R0),
	LDO(R0, M_IE), OUT4(R0, P_IE),
	ENDI(0),
	LABEL(5),
	LDO(R0, M_ISACT), SKIPZ(R0), OUT4(R0, P_SACT),
	LDO(R0, M_ICI), OUT4(R0, P_CI),
	ENDI(0)
};

/*
 * Interrupt preprocessing (handle over ABAR 0 .. 0x100 + 0x80 * ports).
 * IS clear: UNCLAIMED.  Else PxIE := 0 for every port named in IS
 * (the port stops asserting), IS written back (cleared), result = IS
 * (low 16 bits; the region looks at every port anyway).  The region's
 * SNAP restores PxIE.  Label 0 (arming): NO_EVENT.
 */
static udi_pio_trans_t isr_list[] = {
	IMM(R0, UDI_INTR_NO_EVENT), IMM(R1, 0),
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, UDI_PIO_1BYTE, R0 },
	ENDI(0),
	LABEL(1), LABEL(2), LABEL(3),
	IN4(R0, HBA_IS),
	SKIPNZ(R0), BR(9),
	MOV(R1, R0),				/* IS bits left */
	IMM(R2, PORT_BASE(0) + P_IE),		/* their PxIE */
	IMM(R3, 0),
	LABEL(10),
	SKIPNZ(R1), BR(12),
	MOV(R5, R1), { UDI_PIO_AND_IMM + R5, B4, 1 }, SKIPZ(R5), OUTI(R3, R2),
	{ UDI_PIO_SHIFT_RIGHT + R1, B4, 1 }, ADDI(R2, 0x80),
	BR(10),
	LABEL(12),
	OUT4(R0, HBA_IS),
	ENDR(R0),
	LABEL(9),
	IMM(R0, UDI_INTR_UNCLAIMED), IMM(R1, 0),
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, UDI_PIO_1BYTE, R0 },
	ENDI(0)
};

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))

/* ---- state -------------------------------------------------------------- */

struct ahci_rdata;
struct ahci_port;

typedef struct {
	void		*va;
	udi_ubit32_t	bus, bus_hi;
	udi_dma_handle_t dmah;
} ahci_page_t;

/* slot states */
#define S_FREE		0	/* no ATA command (rq.io may hold a request
				   whose answer is being written) */
#define S_WAIT		1	/* built by SAT, not yet in the hardware */
#define S_READY		2	/* table built, PxCI write pending */
#define S_ISSUED	3	/* in PxCI / PxSACT */
#define S_DONE		4	/* over; IN data being copied, then done */

typedef struct ahci_slot {
	sat_req_t	rq;		/* rq.port points here */
	struct ahci_port *pt;
	udi_ubit8_t	hw;		/* command slot / NCQ tag / table */
	udi_ubit8_t	state;
	udi_boolean_t	ncq;
	udi_boolean_t	write;		/* data goes to the device */
	udi_boolean_t	in;		/* data comes from the device */
	udi_ubit8_t	npg;		/* bounce pages held */
	udi_ubit8_t	pg[AHCI_MAXPG];	/* pool indices */
	udi_ubit8_t	retries;
	int		result;		/* S_DONE: the SAT_A_* result */
	udi_ubit32_t	cp_i;		/* S_DONE: pages copied out */
	udi_ubit32_t	seq;		/* order of S_WAIT */
	udi_ubit32_t	deadline;	/* rd->now, ms */
} ahci_slot_t;

/* port phases */
#define PH_OFF		0	/* nothing to do (no link, or not usable) */
#define PH_INIT		1	/* bring-up running */
#define PH_READY	2	/* the device takes commands */
#define PH_RECOVER	3	/* error recovery running */
#define PH_GONE		4	/* the device went away */

/* device classes from PxSIG */
#define CL_NONE		0
#define CL_ATA		1
#define CL_ATAPI	2
#define CL_PM		3
#define CL_SEMB		4
#define CL_OTHER	5

/* recovery reasons */
#define RC_TFES		1
#define RC_FATAL	2
#define RC_TIMEOUT	3
#define RC_GONE		4

typedef void ahci_step_t(struct ahci_port *pt, udi_status_t st);

/* child channel context: starts like udi_child_chan_context_t */
typedef struct {
	struct ahci_rdata *rd;
	udi_ubit32_t	child_ID;	/* port number */
} ahci_child_t;

typedef struct ahci_port {
	struct ahci_rdata *rd;
	udi_ubit8_t	n;
	udi_pio_handle_t h;
	udi_ubit32_t	*mem;		/* M_* block */
	udi_cb_t	*gcb;		/* trans, timers, copies of this port */
	ahci_page_t	ctl;		/* command list, FIS area, tables */
	sat_dev_t	dev;
	udi_ubit8_t	cls;		/* CL_* */
	udi_ubit8_t	ph;
	char		tag[8];		/* "ahci<n>" for logs */

	/* the op chain */
	udi_boolean_t	busy;		/* a trans, timer or copy in flight */
	udi_boolean_t	kick;		/* run once it is over */
	ahci_step_t	*next;
	udi_boolean_t	want_snap;
	udi_boolean_t	snapping;
	udi_boolean_t	clr_diag;	/* PCS / PRCS seen: clear SERR.DIAG */
	udi_boolean_t	stopped;	/* unbind stopped the port */

	/* polling a register: until (reg & mask) == want, or the deadline */
	udi_ubit32_t	pl_off, pl_mask, pl_want, pl_deadline, pl_every;
	ahci_step_t	*pl_done;	/* st UDI_OK or UDI_STAT_TIMEOUT */

	/* last SNAP */
	udi_ubit32_t	is, ci, sact, tfd, serr, ssts, cmd, sig;

	/* commands */
	udi_ubit8_t	nslot;		/* slots used for SCSI requests */
	ahci_slot_t	slot[AHCI_NSLOT];
	ahci_slot_t	islot;		/* internal commands (hw slot 0) */
	udi_boolean_t	ncq_mode;	/* what is outstanding is NCQ */
	udi_boolean_t	use_ncq;
	udi_ubit32_t	seq;
	udi_ubit32_t	last_watch;

	/* bring-up and recovery */
	udi_ubit8_t	step;
	udi_ubit8_t	rc_reason, rc_step;
	udi_ubit32_t	rc_is;		/* PxIS that started it */
	udi_ubit32_t	rc_tfd;		/* PxTFD then */
	udi_boolean_t	rc_comreset;
	udi_boolean_t	rc_pending;	/* start when the port is not busy */
	udi_ubit8_t	rc_tf[12];	/* D2H FIS bytes 2..13 then */
	udi_ubit8_t	rc_prev;	/* phase before the recovery */
	udi_boolean_t	rc_ncq;		/* NCQ commands were outstanding */
	unsigned	n_recover, n_comreset;

	/* SCSI requests */
	udi_scsi_io_cb_t *queue[AHCI_QLEN];
	udi_ubit8_t	q_head, q_len;
	udi_scsi_bind_cb_t *unbind_wait;
	udi_boolean_t	bound;		/* a PD is bound to this child */

	udi_ubit8_t	ibuf[512];	/* IDENTIFY / log page */
} ahci_port_t;

typedef struct ahci_rdata {
	udi_init_context_t init_context;
	udi_cb_t	*bind_gcb;	/* parent bind flow */
	udi_cb_t	*active_cb;	/* parent channel event (BOUND) */
	udi_dma_constraints_t constraints;
	udi_buf_path_t	buf_path;
	sat_host_t	host;
	udi_pio_handle_t g, isr;
	udi_ubit32_t	*gmem;
	udi_cb_t	*g_gcb;
	udi_ubit32_t	cap, cap2, pi, vs, bohc;
	udi_ubit8_t	np;		/* highest implemented port + 1 */
	udi_ubit8_t	ncs;		/* command slots */
	udi_ubit32_t	pci_id, subvendor;
	udi_boolean_t	platform;	/* a node of the platform bus */
	udi_boolean_t	sunxi;		/* Allwinner's PHY and PxDMACR */
	udi_index_t	regset;		/* the HBA's registers */
	udi_ubit32_t	reg0_size;	/* platform: their size, 0 unknown */
	udi_boolean_t	qemu;
	udi_boolean_t	attr_writes, attr_ncq;
	udi_ubit8_t	attr_buf[64];
	udi_channel_t	intr_channel;
	udi_boolean_t	intr_attached;
	udi_index_t	n_intr_event_cb;
	udi_ubit32_t	init_i;
	udi_ubit8_t	hstep;		/* HBA bring-up step */
	udi_ubit8_t	phy_i;		/* row of sunxi_phy */
	udi_ubit32_t	h_deadline;
	udi_boolean_t	bohc_ext;	/* BIOS busy: waiting 2 s more */
	udi_cb_t	*tick_gcb;
	udi_boolean_t	ticking;
	udi_ubit32_t	now;		/* ms */
	ahci_port_t	*port[AHCI_MAXPORTS];
	ahci_page_t	pool[AHCI_POOL];
	udi_ubit32_t	pool_free;	/* bitmap */
	udi_ubit8_t	pool_n;
	udi_boolean_t	attached;	/* bring-up finished */
	udi_ubit8_t	n_init;		/* ports still coming up */
	udi_mgmt_cb_t	*dmgmt_cb;	/* UNBIND in progress */
	udi_ubit8_t	ub_port;	/* unbind: next port to flush / stop */
	udi_boolean_t	stopping;
	udi_enumerate_cb_t *enum_new;
	udi_ubit8_t	enum_pos;
	udi_ubit8_t	alloc_port;	/* lazy DMA allocation in progress */
} ahci_rdata_t;

static void pt_run(ahci_port_t *pt);
static void pt_dispatch(ahci_port_t *pt);
static void next_request(ahci_port_t *pt);
static void port_step(ahci_port_t *pt, udi_status_t st);
static void rc_step(ahci_port_t *pt, udi_status_t st);
static void attach_done(ahci_rdata_t *rd);
static void unbind_next(ahci_rdata_t *rd);
static void port_ready(ahci_port_t *pt);
static void kick_all(ahci_rdata_t *rd);

/* ---- small helpers ------------------------------------------------------- */

static void
put_le32(udi_ubit8_t *p, udi_ubit32_t v)
{
	p[0] = (udi_ubit8_t)v;
	p[1] = (udi_ubit8_t)(v >> 8);
	p[2] = (udi_ubit8_t)(v >> 16);
	p[3] = (udi_ubit8_t)(v >> 24);
}

static udi_ubit32_t
get_le32(const udi_ubit8_t *p)
{
	return p[0] | ((udi_ubit32_t)p[1] << 8) | ((udi_ubit32_t)p[2] << 16) |
	       ((udi_ubit32_t)p[3] << 24);
}

static udi_ubit8_t *
ctl_va(ahci_port_t *pt, udi_ubit32_t off)
{
	return (udi_ubit8_t *)pt->ctl.va + off;
}

static udi_boolean_t
expired(ahci_rdata_t *rd, udi_ubit32_t deadline)
{
	return (udi_sbit32_t)(rd->now - deadline) >= 0;
}

static void
make_tag(char *t, const char *pfx, unsigned n)
{
	udi_size_t i = udi_strlen(pfx);

	udi_strcpy(t, pfx);
	if (n >= 10)
		t[i++] = (char)('0' + n / 10);
	t[i++] = (char)('0' + n % 10);
	t[i] = 0;
}

static ahci_slot_t *
slot_of(sat_req_t *rq)
{
	return rq->port;
}

/* ---- the port op chain ---------------------------------------------------- */

static void
pt_trans_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st,
	      udi_ubit16_t res)
{
	ahci_port_t *pt = gcb->context;
	ahci_step_t *fn = pt->next;

	(void)buf; (void)res;
	pt->busy = FALSE;
	pt->next = NULL;
	fn(pt, st);
	if (!pt->busy && pt->kick) {
		pt->kick = FALSE;
		pt_run(pt);
	}
}

static void
pt_trans(ahci_port_t *pt, udi_index_t label, ahci_step_t *fn)
{
	udi_assert(!pt->busy);
	pt->busy = TRUE;
	pt->next = fn;
	udi_pio_trans(pt_trans_done, pt->gcb, pt->h, label, NULL, pt->mem);
}

static void
pt_rd(ahci_port_t *pt, udi_ubit32_t off, ahci_step_t *fn)
{
	pt->mem[M_OFF / 4] = off;
	pt_trans(pt, 1, fn);
}

static void
pt_wr(ahci_port_t *pt, udi_ubit32_t off, udi_ubit32_t v, ahci_step_t *fn)
{
	pt->mem[M_OFF / 4] = off;
	pt->mem[M_VAL / 4] = v;
	pt_trans(pt, 2, fn);
}

static void
pt_rmw(ahci_port_t *pt, udi_ubit32_t off, udi_ubit32_t clr, udi_ubit32_t set,
       ahci_step_t *fn)
{
	pt->mem[M_OFF / 4] = off;
	pt->mem[M_MASK / 4] = ~clr;
	pt->mem[M_SET / 4] = set;
	pt_trans(pt, 3, fn);
}

static udi_ubit32_t
pt_val(ahci_port_t *pt)
{
	return pt->mem[M_VAL / 4];
}

static void
pt_wait_done(udi_cb_t *gcb)
{
	ahci_port_t *pt = gcb->context;
	ahci_step_t *fn = pt->next;

	pt->busy = FALSE;
	pt->next = NULL;
	fn(pt, UDI_OK);
	if (!pt->busy && pt->kick) {
		pt->kick = FALSE;
		pt_run(pt);
	}
}

static void
pt_sleep(ahci_port_t *pt, udi_ubit32_t ms, ahci_step_t *fn)
{
	udi_time_t t;

	udi_assert(!pt->busy);
	pt->busy = TRUE;
	pt->next = fn;
	t.seconds = ms / 1000;
	t.nanoseconds = (ms % 1000) * 1000000UL;
	udi_timer_start(pt_wait_done, pt->gcb, t);
}

static void pl_read(ahci_port_t *pt, udi_status_t st);

static void
pl_check(ahci_port_t *pt, udi_status_t st)
{
	if (st == UDI_OK && (pt_val(pt) & pt->pl_mask) == pt->pl_want) {
		pt->pl_done(pt, UDI_OK);
		return;
	}
	if (st != UDI_OK || expired(pt->rd, pt->pl_deadline)) {
		pt->pl_done(pt, UDI_STAT_TIMEOUT);
		return;
	}
	pt_sleep(pt, pt->pl_every, pl_read);
}

static void
pl_read(ahci_port_t *pt, udi_status_t st)
{
	(void)st;
	pt_rd(pt, pt->pl_off, pl_check);
}

/* poll reg until (reg & mask) == want (every `every` ms, up to ms) */
static void
pt_poll(ahci_port_t *pt, udi_ubit32_t off, udi_ubit32_t mask,
	udi_ubit32_t want, udi_ubit32_t ms, udi_ubit32_t every,
	ahci_step_t *fn)
{
	pt->pl_off = off;
	pt->pl_mask = mask;
	pt->pl_want = want;
	pt->pl_deadline = pt->rd->now + ms + AHCI_TICK_MS;
	pt->pl_every = every;
	pt->pl_done = fn;
	pt_rd(pt, off, pl_check);
}

/* ---- DMA pages -------------------------------------------------------------- */

/* the page that udi_dma_mem_alloc gave, if it is usable: one aligned element */
static udi_boolean_t
page_got(ahci_page_t *g, udi_dma_handle_t h, void *mem, udi_boolean_t single,
	 udi_scgth_t *sg)
{
	udi_ubit32_t lo, hi, len;

	if (mem == NULL || !single || sg->scgth_num_elements != 1)
		return FALSE;
	if (sg->scgth_format & UDI_SCGTH_64) {
		lo = sg->scgth_elements.el64p[0].block_busaddr.first_32;
		hi = sg->scgth_elements.el64p[0].block_busaddr.second_32;
		len = sg->scgth_elements.el64p[0].block_length;
	} else {
		lo = sg->scgth_elements.el32p[0].block_busaddr;
		hi = 0;
		len = sg->scgth_elements.el32p[0].block_length;
	}
	if (len < AHCI_PAGE || (lo & (AHCI_PAGE - 1)))
		return FALSE;
	g->va = mem;
	g->dmah = h;
	g->bus = lo;
	g->bus_hi = hi;
	return TRUE;
}

/* ---- bounce pool ----------------------------------------------------------- */

static udi_ubit8_t
pool_count(ahci_rdata_t *rd)
{
	udi_ubit8_t i, n = 0;

	for (i = 0; i < rd->pool_n; i++)
		if (rd->pool_free & (1UL << i))
			n++;
	return n;
}

static void
pool_get(ahci_rdata_t *rd, ahci_slot_t *s, udi_ubit8_t n)
{
	udi_ubit8_t i;

	s->npg = 0;
	for (i = 0; i < rd->pool_n && s->npg < n; i++)
		if (rd->pool_free & (1UL << i)) {
			rd->pool_free &= ~(1UL << i);
			s->pg[s->npg++] = i;
		}
	udi_assert(s->npg == n);
}

static void
pool_put(ahci_rdata_t *rd, ahci_slot_t *s)
{
	udi_ubit8_t i;

	for (i = 0; i < s->npg; i++)
		rd->pool_free |= 1UL << s->pg[i];
	s->npg = 0;
}

/* ---- building commands ------------------------------------------------------- */

static udi_ubit8_t
pages_for(udi_ubit32_t nbytes)
{
	return (udi_ubit8_t)((nbytes + AHCI_PAGE - 1) / AHCI_PAGE);
}

static udi_boolean_t
lba28_cmd(udi_ubit8_t cmd)
{
	switch (cmd) {
	case AC_READ_SECT: case AC_WRITE_SECT: case AC_READ_DMA:
	case AC_WRITE_DMA: case AC_VERIFY:
		return TRUE;
	default:
		return FALSE;
	}
}

/* the command table and header of slot s; OUT data copied in */
static void
build(ahci_port_t *pt, ahci_slot_t *s)
{
	ahci_rdata_t *rd = pt->rd;
	sat_cmd_t *c = &s->rq.c;
	udi_ubit8_t *ct = ctl_va(pt, CT_OFF + CT_SIZE * s->hw);
	udi_ubit8_t *hd = ctl_va(pt, CL_OFF + 32 * s->hw);
	udi_ubit8_t *f = ct;
	udi_ubit32_t left = c->nbytes, n, i, dw0;
	ahci_page_t *p;

	udi_memset(ct, 0, CT_PRDT);
	f[0] = 0x27;			/* H2D register FIS */
	f[1] = 0x80;			/* C: command */
	f[2] = c->cmd;
	f[3] = c->feat;
	if (s->ncq) {
		f[3] = (udi_ubit8_t)c->nsect;
		f[11] = (udi_ubit8_t)(c->nsect >> 8);
		f[12] = (udi_ubit8_t)(s->hw << 3);	/* tag */
	} else {
		f[12] = (udi_ubit8_t)c->nsect;
		f[13] = (udi_ubit8_t)(c->nsect >> 8);
	}
	if (c->proto == SAT_P_PACKET) {
		f[3] = (udi_ubit8_t)(pt->dev.atapi_dma &&
				     c->dir != SAT_DIR_NONE ? 0x01 : 0);
		f[5] = 0xFE;		/* byte count limit 0xFFFE (PIO) */
		f[6] = 0xFF;
		f[12] = 0;
		udi_memcpy(ct + CT_ACMD, c->pkt, 12);
	} else {
		f[4] = (udi_ubit8_t)c->lba_lo;
		f[5] = (udi_ubit8_t)(c->lba_lo >> 8);
		f[6] = (udi_ubit8_t)(c->lba_lo >> 16);
		if (c->is48 || s->ncq) {
			f[7] = 0x40;
			f[8] = (udi_ubit8_t)(c->lba_lo >> 24);
			f[9] = (udi_ubit8_t)c->lba_hi;
			f[10] = (udi_ubit8_t)(c->lba_hi >> 8);
		} else if (lba28_cmd(c->cmd)) {
			f[7] = (udi_ubit8_t)(0x40 | ((c->lba_lo >> 24) & 0x0F));
		} else if (c->cmd == AC_READ_LOG_EXT || c->cmd == AC_FLUSH_EXT) {
			f[7] = 0x40;
		}
	}
	for (i = 0; left > 0; i++) {
		n = left > AHCI_PAGE ? AHCI_PAGE : left;
		p = &rd->pool[s->pg[i]];
		if (s->write) {
			sat_data_get(c, i * AHCI_PAGE, n, p->va);
			udi_dma_mem_barrier(p->dmah);
		}
		put_le32(ct + CT_PRDT + 16 * i, p->bus);
		put_le32(ct + CT_PRDT + 16 * i + 4, p->bus_hi);
		put_le32(ct + CT_PRDT + 16 * i + 8, 0);
		/* byte count - 1, even counts only */
		put_le32(ct + CT_PRDT + 16 * i + 12, ((n + 1) & ~1UL) - 1);
		left -= n;
	}
	dw0 = 5UL | (i << 16);			/* CFL 5 dwords, PRDTL */
	if (c->proto == SAT_P_PACKET)
		dw0 |= 0x20;			/* A: ATAPI */
	if (s->write)
		dw0 |= 0x40;			/* W */
	put_le32(hd, dw0);
	put_le32(hd + 4, 0);			/* PRDBC */
	put_le32(hd + 8, pt->ctl.bus + CT_OFF + CT_SIZE * s->hw);
	put_le32(hd + 12, pt->ctl.bus_hi);
	udi_dma_mem_barrier(pt->ctl.dmah);
}

/* ---- issuing --------------------------------------------------------------- */

static udi_boolean_t
slot_busy_hw(ahci_slot_t *s)
{
	return s->state == S_READY || s->state == S_ISSUED;
}

/* anything in the hardware (or about to be) */
static udi_boolean_t
hw_active(ahci_port_t *pt)
{
	udi_ubit8_t i;

	if (slot_busy_hw(&pt->islot))
		return TRUE;
	for (i = 0; i < pt->nslot; i++)
		if (slot_busy_hw(&pt->slot[i]))
			return TRUE;
	return FALSE;
}

/* can s go to the hardware now?  If so its pages are taken, it is built */
static udi_boolean_t
try_prepare(ahci_port_t *pt, ahci_slot_t *s)
{
	ahci_rdata_t *rd = pt->rd;
	udi_ubit8_t np = pages_for(s->rq.c.nbytes);

	if (hw_active(pt) && (!s->ncq || !pt->ncq_mode))
		return FALSE;
	if (np > pool_count(rd))
		return FALSE;
	pool_get(rd, s, np);
	build(pt, s);
	pt->ncq_mode = s->ncq;
	s->state = S_READY;
	return TRUE;
}

/* move waiting commands to READY (in arrival order) */
static void
pt_dispatch(ahci_port_t *pt)
{
	ahci_slot_t *s, *best;
	udi_ubit8_t i;

	if (pt->ph != PH_READY && !(pt->ph == PH_INIT &&
				    pt->islot.state == S_WAIT))
		return;
	if (pt->islot.state == S_WAIT) {
		/* internal commands go alone */
		for (i = 0; i < pt->nslot; i++)
			if (slot_busy_hw(&pt->slot[i]))
				return;
		if (try_prepare(pt, &pt->islot))
			pt_run(pt);
		return;
	}
	if (pt->ph != PH_READY)
		return;
	for (;;) {
		best = NULL;
		for (i = 0; i < pt->nslot; i++) {
			s = &pt->slot[i];
			if (s->state == S_WAIT &&
			    (best == NULL ||
			     (udi_sbit32_t)(s->seq - best->seq) < 0))
				best = s;
		}
		if (best == NULL || !try_prepare(pt, best))
			break;
	}
	pt_run(pt);
}

static void
issued(ahci_port_t *pt, udi_status_t st)
{
	ahci_rdata_t *rd = pt->rd;
	udi_ubit8_t i;
	ahci_slot_t *s;

	(void)st;
	for (i = 0; i <= pt->nslot; i++) {
		s = i < pt->nslot ? &pt->slot[i] : &pt->islot;
		if (s->state == S_READY &&
		    (pt->mem[M_ICI / 4] & (1UL << s->hw))) {
			s->state = S_ISSUED;
			s->deadline = rd->now + s->rq.c.timeout_ms +
				AHCI_TICK_MS;
		}
	}
	pt->want_snap = TRUE;		/* quick commands: look soon */
	pt_run(pt);
}

/* PxCI (and PxSACT) for every READY slot */
static void
issue(ahci_port_t *pt)
{
	udi_ubit32_t ci = 0, sact = 0;
	udi_ubit8_t i;
	ahci_slot_t *s;

	for (i = 0; i <= pt->nslot; i++) {
		s = i < pt->nslot ? &pt->slot[i] : &pt->islot;
		if (s->state != S_READY)
			continue;
		ci |= 1UL << s->hw;
		if (s->ncq)
			sact |= 1UL << s->hw;
	}
	pt->mem[M_ICI / 4] = ci;
	pt->mem[M_ISACT / 4] = sact;
	DPRINTF(("%s: issue ci 0x%x sact 0x%x\n", pt->tag, (unsigned)ci,
		 (unsigned)sact));
	pt_trans(pt, 5, issued);
}

/* ---- completion ------------------------------------------------------------- */

static void copy_next(ahci_port_t *pt, udi_status_t st);

static void
copy_put_done(udi_cb_t *gcb, udi_buf_t *new_buf)
{
	ahci_port_t *pt = gcb->context;
	ahci_slot_t *s;
	udi_ubit8_t i;

	/* the slot being copied is the first S_DONE one with cp_i set */
	for (i = 0; i <= pt->nslot; i++) {
		s = i < pt->nslot ? &pt->slot[i] : &pt->islot;
		if (s->state == S_DONE && s->cp_i & 0x80000000UL) {
			s->cp_i &= ~0x80000000UL;
			s->rq.c.io->data_buf = new_buf;
			break;
		}
	}
	pt_wait_done(gcb);
}

/* finish slot s: pages back, state FREE, SAT told */
static void
finish(ahci_port_t *pt, ahci_slot_t *s)
{
	sat_done_t *fn = s->rq.c.done;

	pool_put(pt->rd, s);
	s->state = S_FREE;
	fn(&s->rq, s->result);
}

/* copy IN data of done slots out, then finish them; one at a time */
static void
copy_next(ahci_port_t *pt, udi_status_t st)
{
	ahci_rdata_t *rd = pt->rd;
	ahci_slot_t *s = NULL;
	sat_cmd_t *c;
	udi_ubit32_t n, room, total;
	udi_ubit8_t i;
	ahci_page_t *p;

	(void)st;
	for (i = 0; i <= pt->nslot; i++) {
		s = i < pt->nslot ? &pt->slot[i] : &pt->islot;
		if (s->state == S_DONE)
			break;
		s = NULL;
	}
	if (s == NULL) {
		pt_dispatch(pt);
		return;
	}
	c = &s->rq.c;
	total = s->result == SAT_A_OK && s->in ? c->moved : 0;
	if (total > c->nbytes)
		total = c->nbytes;
	while (s->cp_i * AHCI_PAGE < total) {
		i = (udi_ubit8_t)s->cp_i++;
		n = total - i * AHCI_PAGE;
		if (n > AHCI_PAGE)
			n = AHCI_PAGE;
		p = &rd->pool[s->pg[i]];
		room = sat_data_room(c, i * AHCI_PAGE, n);
		if (room == 0)
			continue;
		if (c->io == NULL) {
			udi_memcpy(c->kbuf + i * AHCI_PAGE, p->va, room);
			continue;
		}
		pt->busy = TRUE;
		pt->next = copy_next;
		s->cp_i |= 0x80000000UL;
		udi_buf_write(copy_put_done, pt->gcb, p->va, room,
			      c->io->data_buf, c->boff + i * AHCI_PAGE, room,
			      rd->buf_path);
		return;
	}
	finish(pt, s);
	if (!pt->busy)
		copy_next(pt, UDI_OK);
}

/* slot s is over with result r (no hardware state left) */
static void
slot_over(ahci_port_t *pt, ahci_slot_t *s, int r)
{
	s->state = S_DONE;
	s->result = r;
	s->cp_i = 0;
	(void)pt;
}

/* the D2H FIS of the last non-queued command into c (task file) */
static void
tf_from_fis(ahci_port_t *pt, sat_cmd_t *c)
{
	const udi_ubit8_t *f = ctl_va(pt, RFIS_OFF + RF_D2H);

	c->tf[0] = f[12];
	c->tf[1] = f[4];
	c->tf[2] = f[5];
	c->tf[3] = f[6];
	c->tf[4] = f[7];
}

static void rc_start(ahci_port_t *pt, udi_ubit8_t reason);

static void
snapped(ahci_port_t *pt, udi_status_t st)
{
	ahci_rdata_t *rd = pt->rd;
	udi_ubit32_t *m = pt->mem;
	ahci_slot_t *s;
	udi_ubit8_t i;
	udi_ubit32_t b, det;

	pt->snapping = FALSE;
	if (st != UDI_OK)
		return;
	pt->is = m[M_IS / 4];
	pt->ci = m[M_CI / 4];
	pt->sact = m[M_SACT / 4];
	pt->tfd = m[M_TFD / 4];
	pt->serr = m[M_SERR / 4];
	pt->ssts = m[M_SSTS / 4];
	pt->cmd = m[M_CMD / 4];
	det = SSTS_DET(pt->ssts);
	DPRINTF(("%s: snap is 0x%x ci 0x%x sact 0x%x tfd 0x%x ph %d\n",
		 pt->tag, (unsigned)pt->is, (unsigned)pt->ci,
		 (unsigned)pt->sact, (unsigned)pt->tfd, pt->ph));
	if (pt->ctl.dmah != NULL)
		udi_dma_mem_barrier(pt->ctl.dmah);

	if (pt->is & (IS_PCS | IS_PRCS)) {
		if (pt->dev.present && det != DET_OK &&
		    pt->ph != PH_GONE) {
			udi_debug_printf("%s: device removed (DET %u, PxIS "
					 "0x%08x)\n", pt->tag, (unsigned)det,
					 (unsigned)pt->is);
			rc_start(pt, RC_GONE);
			return;
		}
		if (!pt->dev.present && det == DET_OK && pt->cls == CL_NONE)
			udi_debug_printf("%s: device attached: hot plug is not "
					 "supported (rebind the HBA)\n",
					 pt->tag);
		/* PCS / PRCS follow SERR.DIAG.X / N: clear those */
		pt->clr_diag = TRUE;
	}
	if (pt->ph != PH_READY && pt->ph != PH_INIT)
		return;
	if (pt->is & (IS_FATAL | IS_OFS)) {
		rc_start(pt, RC_FATAL);
		return;
	}
	/* PxIS.TFES only: PxTFD keeps the last error's status until the
	   next status FIS, so its ERR bit says nothing about a new command */
	if (pt->is & IS_TFES) {
		rc_start(pt, RC_TFES);
		return;
	}
	for (i = 0; i <= pt->nslot; i++) {
		s = i < pt->nslot ? &pt->slot[i] : &pt->islot;
		if (s->state != S_ISSUED)
			continue;
		b = 1UL << s->hw;
		if ((pt->ci & b) || (s->ncq && (pt->sact & b)))
			continue;
		/* done without error */
		s->rq.c.status = (udi_ubit8_t)TFD_STS(pt->tfd);
		s->rq.c.error = (udi_ubit8_t)TFD_ERR(pt->tfd);
		if (s->ncq)
			s->rq.c.moved = s->rq.c.nbytes;
		else {
			tf_from_fis(pt, &s->rq.c);
			s->rq.c.moved = get_le32(ctl_va(pt, CL_OFF +
						 32 * s->hw + 4));
			if (s->rq.c.proto != SAT_P_PACKET)
				s->rq.c.moved = s->rq.c.nbytes;
		}
		slot_over(pt, s, SAT_A_OK);
	}
	(void)rd;
	pt_run(pt);
}

static void
diag_cleared(ahci_port_t *pt, udi_status_t st)
{
	(void)pt; (void)st;
}

/* the next thing the port should do */
static void
pt_run(ahci_port_t *pt)
{
	udi_ubit8_t i;
	ahci_slot_t *s;

	if (pt->busy) {
		pt->kick = TRUE;
		return;
	}
	if (pt->stopped)
		return;
	if (pt->rc_pending) {
		pt->rc_pending = FALSE;
		rc_step(pt, UDI_OK);
		return;
	}
	if (pt->clr_diag) {
		pt->clr_diag = FALSE;
		pt_wr(pt, P_SERR, SERR_DIAG_N | SERR_DIAG_X, diag_cleared);
		return;
	}
	if (pt->ph == PH_RECOVER)
		return;
	for (i = 0; i <= pt->nslot; i++) {
		s = i < pt->nslot ? &pt->slot[i] : &pt->islot;
		if (s->state == S_DONE) {
			copy_next(pt, UDI_OK);
			if (pt->busy)
				return;
			break;
		}
	}
	if (pt->busy)
		return;
	for (i = 0; i <= pt->nslot; i++) {
		s = i < pt->nslot ? &pt->slot[i] : &pt->islot;
		if (s->state == S_READY) {
			issue(pt);
			return;
		}
	}
	if (pt->want_snap && pt->h != UDI_NULL_PIO_HANDLE) {
		pt->want_snap = FALSE;
		pt->snapping = TRUE;
		pt->mem[M_IE / 4] = pt->ph == PH_OFF ? IS_PCS | IS_PRCS :
			IE_WANT;
		pt_trans(pt, 4, snapped);
		return;
	}
	if (pt->rd->dmgmt_cb != NULL)
		unbind_next(pt->rd);
}

/* ---- the SAT transport ---------------------------------------------------- */

static void
sat_start(sat_req_t *rq)
{
	ahci_slot_t *s = slot_of(rq);
	ahci_port_t *pt = s->pt;
	sat_cmd_t *c = &rq->c;

	if (pt->ph == PH_GONE) {
		c->done(rq, SAT_A_GONE);
		return;
	}
	if (pages_for(c->nbytes) > AHCI_MAXPG) {
		/* only an ATAPI CDB with a huge buffer gets here */
		sat_check(rq, 0x05, 0x24, 0x00);
		return;
	}
	s->ncq = c->proto == SAT_P_NCQ_IN || c->proto == SAT_P_NCQ_OUT;
	s->write = c->proto == SAT_P_PIO_OUT || c->proto == SAT_P_DMA_OUT ||
		c->proto == SAT_P_NCQ_OUT ||
		(c->proto == SAT_P_PACKET && c->dir == SAT_DIR_OUT);
	s->in = c->proto == SAT_P_PIO_IN || c->proto == SAT_P_DMA_IN ||
		c->proto == SAT_P_NCQ_IN ||
		(c->proto == SAT_P_PACKET && c->dir == SAT_DIR_IN);
	c->moved = 0;
	s->retries = 0;
	s->seq = pt->seq++;
	s->state = S_WAIT;
	DPRINTF(("%s: start cmd 0x%02x proto %d ph %d\n", pt->tag, c->cmd,
		 c->proto, pt->ph));
	pt_dispatch(pt);
}

static void
unbind_release(ahci_port_t *pt)
{
	udi_scsi_bind_cb_t *cb = pt->unbind_wait;
	udi_ubit8_t i;

	if (cb == NULL)
		return;
	for (i = 0; i < pt->nslot; i++)
		if (pt->slot[i].rq.io != NULL)
			return;
	pt->unbind_wait = NULL;
	pt->bound = FALSE;
	udi_scsi_unbind_ack(cb);
}

static void
sat_over(sat_req_t *rq)
{
	ahci_port_t *pt = slot_of(rq)->pt;

	unbind_release(pt);
	next_request(pt);
}

static const sat_ops_t ahci_sat_ops = { sat_start, sat_over };

/* an internal command on the port (no SCSI request) */
static void
internal(ahci_port_t *pt, udi_ubit8_t proto, udi_ubit8_t cmd,
	 sat_done_t *done)
{
	sat_cmd_init(&pt->islot.rq, proto, cmd, done);
	pt->islot.rq.c.timeout_ms = AHCI_PROBE_TIMEOUT_MS;
}

static void
internal_go(ahci_port_t *pt)
{
	sat_start(&pt->islot.rq);
}

/* ---- request queue ------------------------------------------------------------- */

static void
next_request(ahci_port_t *pt)
{
	ahci_rdata_t *rd = pt->rd;
	udi_scsi_io_cb_t *io;
	ahci_slot_t *s;
	udi_ubit8_t i;

	if (rd->dmgmt_cb != NULL) {
		unbind_next(rd);
		return;
	}
	while (pt->q_len > 0 && pt->ph == PH_READY && rd->attached &&
	       !rd->stopping) {
		s = NULL;
		for (i = 0; i < pt->nslot; i++)
			if (pt->slot[i].rq.io == NULL &&
			    pt->slot[i].state == S_FREE) {
				s = &pt->slot[i];
				break;
			}
		if (s == NULL)
			return;
		io = pt->queue[pt->q_head];
		pt->q_head = (udi_ubit8_t)((pt->q_head + 1) % AHCI_QLEN);
		pt->q_len--;
		sat_exec(&s->rq, io);
	}
	if (pt->ph == PH_GONE) {
		while (pt->q_len > 0) {
			io = pt->queue[pt->q_head];
			pt->q_head = (udi_ubit8_t)((pt->q_head + 1) %
						   AHCI_QLEN);
			pt->q_len--;
			udi_scsi_io_nak(io, UDI_SCSI_STAT_NOT_PRESENT, 0, UDI_OK,
					NULL);
		}
	}
}

/* ---- error recovery (AHCI 1.3.1 section 6.2.2) ------------------------------ */

enum {
	RS_STOP, RS_STOPPED, RS_CLO, RS_CLO_DONE, RS_COMRESET, RS_CR_HOLD,
	RS_CR_RELEASE, RS_LINK_WAIT, RS_LINK_DONE, RS_BSY_WAIT, RS_BSY_DONE,
	RS_CLEAR, RS_CLEAR_IS, RS_START, RS_ST, RS_STARTED, RS_LOG, RS_FINISH
};

static void
rc_start(ahci_port_t *pt, udi_ubit8_t reason)
{
	ahci_slot_t *s;
	udi_ubit8_t i;
	const udi_ubit8_t *f;

	if (pt->ph == PH_RECOVER) {
		if (reason == RC_GONE)
			pt->rc_reason = RC_GONE;
		return;
	}
	pt->n_recover++;
	pt->rc_reason = reason;
	pt->rc_is = pt->is;
	pt->rc_tfd = pt->tfd;
	f = ctl_va(pt, RFIS_OFF + RF_D2H);
	for (i = 0; i < 12; i++)
		pt->rc_tf[i] = f[i + 2];
	pt->rc_comreset = reason != RC_TFES;
	if (pt->n_recover <= 16 || (pt->n_recover & 63) == 0) {
		/* two lines: the env cuts a call at about 96 bytes */
		udi_debug_printf("%s: recovery #%u: %s\n", pt->tag,
				 pt->n_recover,
				 reason == RC_TFES ? "task file error" :
				 reason == RC_FATAL ? "fatal error" :
				 reason == RC_TIMEOUT ? "timeout" : "gone");
		udi_debug_printf("%s:   PxIS 0x%08x TFD 0x%04x SERR 0x%08x "
				 "CI 0x%x SACT 0x%x\n", pt->tag,
				 (unsigned)pt->is, (unsigned)pt->tfd,
				 (unsigned)pt->serr, (unsigned)pt->ci,
				 (unsigned)pt->sact);
	}
	(void)s;
	pt->rc_prev = pt->ph;
	pt->rc_ncq = pt->ncq_mode && pt->islot.state != S_ISSUED;
	pt->ph = PH_RECOVER;
	pt->rc_step = RS_STOP;
	if (pt->busy) {
		pt->rc_pending = TRUE;
		pt->kick = TRUE;
		return;
	}
	rc_step(pt, UDI_OK);
}

/* every command in the hardware is over: fail / requeue per the reason */
static void
rc_settle(ahci_port_t *pt)
{
	ahci_slot_t *s;
	udi_ubit8_t i;
	sat_cmd_t *c;
	int r;

	for (i = 0; i <= pt->nslot; i++) {
		s = i < pt->nslot ? &pt->slot[i] : &pt->islot;
		if (s->state != S_ISSUED && s->state != S_READY)
			continue;
		c = &s->rq.c;
		pool_put(pt->rd, s);
		switch (pt->rc_reason) {
		case RC_GONE:
			r = SAT_A_GONE;
			break;
		case RC_TIMEOUT:
			r = expired(pt->rd, s->deadline) ? SAT_A_TIMEOUT : -1;
			break;
		case RC_FATAL:
			r = (pt->rc_is & (IS_HBFS | IS_HBDS)) ? SAT_A_DMAERR :
				SAT_A_HWERR;
			if (!(pt->rc_is & (IS_HBFS | IS_HBDS)))
				r = -1;		/* IFS / OFS: retry */
			break;
		default:			/* TFES */
			if (s->ncq) {
				r = -1;		/* the log names the culprit */
				break;
			}
			c->status = (udi_ubit8_t)TFD_STS(pt->rc_tfd);
			c->error = (udi_ubit8_t)TFD_ERR(pt->rc_tfd);
			c->tf[0] = pt->rc_tf[10];
			c->tf[1] = pt->rc_tf[2];
			c->tf[2] = pt->rc_tf[3];
			c->tf[3] = pt->rc_tf[4];
			c->tf[4] = pt->rc_tf[5];
			c->moved = get_le32(ctl_va(pt, CL_OFF + 32 * s->hw +
						   4));
			r = (c->status & (ST_ERR | ST_DF)) ? SAT_A_ERR :
				SAT_A_HWERR;
			break;
		}
		if (r == -1 && s->retries++ >= AHCI_RETRIES)
			r = SAT_A_HWERR;
		if (r == -1 && s == &pt->islot)
			r = SAT_A_HWERR;
		if (r == -1) {
			s->state = S_WAIT;	/* again, in its old order */
			continue;
		}
		slot_over(pt, s, r);
	}
	pt->ncq_mode = FALSE;
}

static void rc_log_done(sat_req_t *rq, int r);

static void
rc_step(ahci_port_t *pt, udi_status_t st)
{
	ahci_rdata_t *rd = pt->rd;
	ahci_slot_t *s;
	udi_ubit8_t i;
	udi_boolean_t any_ncq;

	switch (pt->rc_step) {
	case RS_STOP:
		/* ST off: the HBA clears PxCI / PxSACT; wait for CR */
		pt->rc_step = RS_STOPPED;
		pt_rmw(pt, P_CMD, CMD_ST, 0, rc_step);
		return;
	case RS_STOPPED:
		pt->rc_step = RS_CLO;
		pt_poll(pt, P_CMD, CMD_CR, 0, AHCI_STOP_MS, 1, rc_step);
		return;
	case RS_CLO:
		if (st != UDI_OK) {
			/* CR stuck: only a COMRESET (then HBA reset) helps */
			udi_debug_printf("%s: PxCMD.CR does not clear\n",
					 pt->tag);
			pt->rc_comreset = TRUE;
		}
		if (pt->rc_reason == RC_GONE) {
			pt->rc_step = RS_CLEAR;
			rc_step(pt, UDI_OK);
			return;
		}
		if (!pt->rc_comreset &&
		    (TFD_STS(pt->rc_tfd) & (ST_BSY | ST_DRQ))) {
			if (!(rd->cap & CAP_SCLO)) {
				pt->rc_comreset = TRUE;
			} else {
				pt->rc_step = RS_CLO_DONE;
				pt_rmw(pt, P_CMD, 0, CMD_CLO, rc_step);
				return;
			}
		}
		pt->rc_step = RS_COMRESET;
		rc_step(pt, UDI_OK);
		return;
	case RS_CLO_DONE:
		pt->rc_step = RS_COMRESET;
		pt_poll(pt, P_CMD, CMD_CLO, 0, AHCI_STOP_MS, 1, rc_step);
		return;
	case RS_COMRESET:
		if (st != UDI_OK)		/* CLO did not clear */
			pt->rc_comreset = TRUE;
		if (!pt->rc_comreset) {
			pt->rc_step = RS_CLEAR;
			rc_step(pt, UDI_OK);
			return;
		}
		pt->n_comreset++;
		pt->rc_step = RS_CR_HOLD;
		pt_wr(pt, P_SCTL, SCTL_COMRESET, rc_step);
		return;
	case RS_CR_HOLD:
		/* DET = 1 for at least 1 ms (AHCI 10.4.2) */
		pt->rc_step = RS_CR_RELEASE;
		pt_sleep(pt, 2, rc_step);
		return;
	case RS_CR_RELEASE:
		pt->rc_step = RS_LINK_WAIT;
		pt_wr(pt, P_SCTL, SCTL_IDLE, rc_step);
		return;
	case RS_LINK_WAIT:
		pt->rc_step = RS_LINK_DONE;
		pt_poll(pt, P_SSTS, 0x0F, DET_OK, AHCI_LINK_MS, 2, rc_step);
		return;
	case RS_LINK_DONE:
		if (st != UDI_OK) {
			udi_debug_printf("%s: no link after COMRESET: the "
					 "device is gone\n", pt->tag);
			pt->rc_reason = RC_GONE;
			pt->rc_step = RS_CLEAR;
			rc_step(pt, UDI_OK);
			return;
		}
		/* SERR.DIAG.X set by the link change: clear it, then the
		   signature FIS ends BSY */
		pt->rc_step = RS_BSY_WAIT;
		pt_wr(pt, P_SERR, 0xFFFFFFFFUL, rc_step);
		return;
	case RS_BSY_WAIT:
		pt->rc_step = RS_BSY_DONE;
		pt_poll(pt, P_TFD, ST_BSY | ST_DRQ, 0, AHCI_READY_MS, 10,
			rc_step);
		return;
	case RS_BSY_DONE:
		if (st != UDI_OK) {
			udi_debug_printf("%s: device stays busy after "
					 "COMRESET: gone\n", pt->tag);
			pt->rc_reason = RC_GONE;
		}
		pt->rc_step = RS_CLEAR;
		/* FALLTHROUGH */
	case RS_CLEAR:
		pt->rc_step = RS_CLEAR_IS;
		pt_wr(pt, P_SERR, 0xFFFFFFFFUL, rc_step);
		return;
	case RS_CLEAR_IS:
		pt->rc_step = RS_START;
		pt_wr(pt, P_IS, 0xFFFFFFFFUL, rc_step);
		return;
	case RS_START:
		rc_settle(pt);
		if (pt->rc_reason == RC_GONE) {
			pt->ph = PH_GONE;
			pt->dev.present = FALSE;
			pt->rc_step = RS_FINISH;
			/* FRE off too: nothing more comes from this port */
			pt_rmw(pt, P_CMD, CMD_FRE, 0, rc_step);
			return;
		}
		pt->rc_step = RS_ST;
		if (rd->sunxi) {
			pt_rmw(pt, P_DMACR, SX_DMACR_MASK, SX_DMACR, rc_step);
			return;
		}
		/* FALLTHROUGH */
	case RS_ST:
		pt->rc_step = RS_STARTED;
		pt_rmw(pt, P_CMD, 0, CMD_ST, rc_step);
		return;
	case RS_STARTED:
		any_ncq = FALSE;
		for (i = 0; i < pt->nslot; i++)
			if (pt->slot[i].state == S_WAIT && pt->slot[i].ncq)
				any_ncq = TRUE;
		if (pt->rc_reason == RC_TFES && pt->rc_ncq && any_ncq) {
			/* NCQ error: READ LOG EXT, log 10h page 0 (the device
			   takes nothing else until it is read) */
			internal(pt, SAT_P_PIO_IN, AC_READ_LOG_EXT,
				 rc_log_done);
			pt->islot.rq.c.lba_lo = 0x10;
			pt->islot.rq.c.nsect = 1;
			pt->islot.rq.c.nbytes = 512;
			pt->islot.rq.c.kbuf = pt->ibuf;
			pt->islot.rq.c.is48 = TRUE;
			pt->ph = PH_INIT;	/* internal commands only */
			pt->rc_step = RS_LOG;
			internal_go(pt);
			return;
		}
		pt->rc_step = RS_FINISH;
		rc_step(pt, UDI_OK);
		return;
	case RS_FINISH:
	default:
		if (pt->ph != PH_GONE)
			pt->ph = pt->rc_prev == PH_INIT ? PH_INIT : PH_READY;
		pt->is = 0;
		for (i = 0; i < pt->nslot; i++) {
			s = &pt->slot[i];
			if (pt->ph == PH_GONE && s->state == S_WAIT)
				slot_over(pt, s, SAT_A_GONE);
		}
		if (pt->ph == PH_GONE && pt->islot.state == S_WAIT)
			slot_over(pt, &pt->islot, SAT_A_GONE);
		pt->want_snap = TRUE;
		next_request(pt);
		pt_dispatch(pt);
		pt_run(pt);
		return;
	}
}

/* the NCQ Command Error log: fail its tag, re-issue the others */
static void
rc_log_done(sat_req_t *rq, int r)
{
	ahci_slot_t *is = slot_of(rq);
	ahci_port_t *pt = is->pt;
	const udi_ubit8_t *lg = pt->ibuf;
	ahci_slot_t *s;
	udi_ubit8_t i, tag = (udi_ubit8_t)(lg[0] & 0x1F);
	udi_boolean_t found = FALSE;

	pt->ph = PH_RECOVER;
	(void)is;
	if (r == SAT_A_OK && !(lg[0] & 0x80)) {
		for (i = 0; i < pt->nslot; i++) {
			s = &pt->slot[i];
			if (s->state != S_WAIT || !s->ncq || s->hw != tag)
				continue;
			s->rq.c.status = lg[2];
			s->rq.c.error = lg[3];
			s->rq.c.tf[0] = lg[12];
			s->rq.c.tf[1] = lg[4];
			s->rq.c.tf[2] = lg[5];
			s->rq.c.tf[3] = lg[6];
			s->rq.c.tf[4] = lg[7];
			pool_put(pt->rd, s);
			slot_over(pt, s, SAT_A_ERR);
			found = TRUE;
		}
	}
	if (!found)
		udi_debug_printf("%s: NCQ error log %s (result %d, byte 0 "
				 "0x%02x): commands are retried\n", pt->tag,
				 r == SAT_A_OK ? "names no queued command" :
				 "unreadable", r, lg[0]);
	pt->rc_step = RS_FINISH;
	pt->rc_prev = PH_READY;		/* the log ran in PH_INIT */
	if (!found) {
		/* the device may still hold its error state (QEMU 8.2 has no
		   log 10h): COMRESET, then the queued commands go again
		   (each at most AHCI_RETRIES times) */
		pt->rc_comreset = TRUE;
		pt->rc_ncq = FALSE;
		pt->rc_reason = RC_FATAL;
		pt->rc_is = 0;
		pt->rc_step = RS_STOP;
	}
	if (pt->busy)
		pt->rc_pending = TRUE;
	else
		rc_step(pt, UDI_OK);
}

/* ---- bring-up of a port ---------------------------------------------------- */

enum {
	PS_CMD, PS_STOP_ST, PS_WAIT_CR, PS_STOP_FRE, PS_WAIT_FR, PS_SPINUP,
	PS_LINK, PS_LINKED, PS_ALLOC, PS_CLB, PS_CLBU, PS_FB, PS_FBU,
	PS_SERR, PS_IS, PS_FRE, PS_BSY, PS_BSY_DONE, PS_SIG, PS_IE, PS_DMACR,
	PS_ST, PS_IDENT, PS_DONE
};

static void port_ident_done(sat_req_t *rq, int r);
static void port_dma_got(udi_cb_t *gcb, udi_dma_handle_t h, void *mem,
			 udi_size_t gap, udi_boolean_t single,
			 udi_scgth_t *sg, udi_boolean_t must_swap);

static void
port_end(ahci_port_t *pt)
{
	ahci_rdata_t *rd = pt->rd;

	if (pt->ph == PH_INIT)
		pt->ph = PH_OFF;
	if (rd->n_init > 0 && --rd->n_init == 0)
		attach_done(rd);
}

static void
port_step(ahci_port_t *pt, udi_status_t st)
{
	ahci_rdata_t *rd = pt->rd;
	udi_ubit32_t v = pt_val(pt);

	DPRINTF(("%s: step %d st %d val 0x%08x\n", pt->tag, pt->step, (int)st,
		 (unsigned)v));
	switch (pt->step) {
	case PS_CMD:
		pt->step = PS_STOP_ST;
		pt_rd(pt, P_CMD, port_step);
		return;
	case PS_STOP_ST:
		/* left running (by firmware): stop it before touching CLB/FB */
		if (!(v & (CMD_ST | CMD_CR | CMD_FRE | CMD_FR))) {
			pt->step = PS_SPINUP;
			port_step(pt, UDI_OK);
			return;
		}
		udi_debug_printf("%s: port was running (PxCMD 0x%08x): "
				 "stopping it\n", pt->tag, (unsigned)v);
		pt->step = PS_WAIT_CR;
		pt_rmw(pt, P_CMD, CMD_ST, 0, port_step);
		return;
	case PS_WAIT_CR:
		pt->step = PS_STOP_FRE;
		pt_poll(pt, P_CMD, CMD_CR, 0, AHCI_STOP_MS, 1, port_step);
		return;
	case PS_STOP_FRE:
		if (st != UDI_OK)
			udi_debug_printf("%s: CR stays set\n", pt->tag);
		pt->step = PS_WAIT_FR;
		pt_rmw(pt, P_CMD, CMD_FRE, 0, port_step);
		return;
	case PS_WAIT_FR:
		pt->step = PS_SPINUP;
		pt_poll(pt, P_CMD, CMD_FR, 0, AHCI_STOP_MS, 1, port_step);
		return;
	case PS_SPINUP:
		if (st != UDI_OK) {
			udi_debug_printf("%s: FR stays set: port not used\n",
					 pt->tag);
			port_end(pt);
			return;
		}
		pt->step = PS_LINK;
		if (rd->cap & CAP_SSS) {
			pt_rmw(pt, P_CMD, 0, CMD_SUD | CMD_POD, port_step);
			return;
		}
		port_step(pt, UDI_OK);
		return;
	case PS_LINK:
		pt->step = PS_LINKED;
		pt_poll(pt, P_SSTS, 0x0F, DET_OK, AHCI_LINK_MS, 5, port_step);
		return;
	case PS_LINKED:
		pt->ssts = v;
		if (st != UDI_OK) {
			if (SSTS_DET(v) == DET_NOPHY)
				udi_debug_printf("%s: device present, no "
						 "communication (SSTS 0x%x)\n",
						 pt->tag, (unsigned)v);
			pt->ph = PH_OFF;
			port_end(pt);
			return;
		}
		pt->step = PS_CLB;
		if (pt->ctl.va == NULL) {
			pt->busy = TRUE;
			pt->next = port_step;
			pt->step = PS_ALLOC;
			udi_dma_mem_alloc(port_dma_got, pt->gcb, rd->constraints,
					  UDI_DMA_IN | UDI_DMA_OUT |
					  UDI_DMA_LITTLE_ENDIAN, 1, AHCI_PAGE,
					  0);
			return;
		}
		port_step(pt, UDI_OK);
		return;
	case PS_ALLOC:
		if (pt->ctl.va == NULL) {
			udi_debug_printf("%s: no DMA page\n", pt->tag);
			pt->ph = PH_OFF;
			port_end(pt);
			return;
		}
		pt->step = PS_CLB;
		/* FALLTHROUGH */
	case PS_CLB:
		udi_memset(pt->ctl.va, 0, AHCI_PAGE);
		udi_dma_mem_barrier(pt->ctl.dmah);
		pt->step = PS_CLBU;
		pt_wr(pt, P_CLB, pt->ctl.bus + CL_OFF, port_step);
		return;
	case PS_CLBU:
		pt->step = PS_FB;
		pt_wr(pt, P_CLBU, pt->ctl.bus_hi, port_step);
		return;
	case PS_FB:
		pt->step = PS_FBU;
		pt_wr(pt, P_FB, pt->ctl.bus + RFIS_OFF, port_step);
		return;
	case PS_FBU:
		pt->step = PS_SERR;
		pt_wr(pt, P_FBU, pt->ctl.bus_hi, port_step);
		return;
	case PS_SERR:
		pt->step = PS_IS;
		pt_wr(pt, P_SERR, 0xFFFFFFFFUL, port_step);
		return;
	case PS_IS:
		pt->step = PS_FRE;
		pt_wr(pt, P_IS, 0xFFFFFFFFUL, port_step);
		return;
	case PS_FRE:
		pt->step = PS_BSY;
		pt_rmw(pt, P_CMD, 0, CMD_FRE, port_step);
		return;
	case PS_BSY:
		/* the device's signature FIS ends BSY */
		pt->step = PS_BSY_DONE;
		pt_poll(pt, P_TFD, ST_BSY | ST_DRQ, 0, AHCI_READY_MS, 10,
			port_step);
		return;
	case PS_BSY_DONE:
		if (st != UDI_OK) {
			udi_debug_printf("%s: device stays busy (TFD 0x%04x): "
					 "not used\n", pt->tag, (unsigned)v);
			pt->ph = PH_OFF;
			port_end(pt);
			return;
		}
		pt->step = PS_SIG;
		pt_rd(pt, P_SIG, port_step);
		return;
	case PS_SIG:
		pt->sig = v;
		switch (v) {
		case SIG_ATA:
			pt->cls = CL_ATA;
			pt->dev.kind = SAT_K_ATA;
			break;
		case SIG_ATAPI:
			pt->cls = CL_ATAPI;
			pt->dev.kind = SAT_K_ATAPI;
			break;
		case SIG_PM:
			pt->cls = CL_PM;
			udi_debug_printf("%s: port multiplier (signature "
					 "0x%08x%s): not supported, not used\n",
					 pt->tag, (unsigned)v,
					 (rd->cap & CAP_SPM) ? "" :
					 ", and the HBA has no CAP.SPM");
			break;
		case SIG_SEMB:
			pt->cls = CL_SEMB;
			udi_debug_printf("%s: enclosure management bridge "
					 "(signature 0x%08x): not used\n",
					 pt->tag, (unsigned)v);
			break;
		default:
			pt->cls = CL_OTHER;
			udi_debug_printf("%s: unknown signature 0x%08x: not "
					 "used\n", pt->tag, (unsigned)v);
			break;
		}
		if (pt->cls != CL_ATA && pt->cls != CL_ATAPI) {
			pt->ph = PH_OFF;
			port_end(pt);
			return;
		}
		pt->step = PS_IE;
		pt_wr(pt, P_IE, IE_WANT, port_step);
		return;
	case PS_IE:
		pt->step = PS_DMACR;
		if (rd->sunxi) {
			/* only while ST is off */
			pt_rmw(pt, P_DMACR, SX_DMACR_MASK, SX_DMACR, port_step);
			return;
		}
		/* FALLTHROUGH */
	case PS_DMACR:
		pt->step = PS_ST;
		pt_rmw(pt, P_CMD, 0, CMD_ST | (pt->cls == CL_ATAPI ?
					     CMD_ATAPI : 0), port_step);
		return;
	case PS_ST:
		pt->step = PS_IDENT;
		internal(pt, SAT_P_PIO_IN, pt->dev.kind == SAT_K_ATAPI ?
			 AC_IDENTIFY_PKT : AC_IDENTIFY, port_ident_done);
		pt->islot.rq.c.nsect = 1;
		pt->islot.rq.c.nbytes = 512;
		pt->islot.rq.c.kbuf = pt->ibuf;
		internal_go(pt);
		return;
	default:
		return;
	}
}

static udi_boolean_t
model_is_qemu(const char *m)
{
	return m[0] == 'Q' && m[1] == 'E' && m[2] == 'M' && m[3] == 'U' &&
	       m[4] == ' ';
}

static void
port_ident_done(sat_req_t *rq, int r)
{
	ahci_port_t *pt = slot_of(rq)->pt;
	ahci_rdata_t *rd = pt->rd;
	sat_dev_t *d = &pt->dev;
	udi_ubit8_t i, n;

	if (r == SAT_A_ERR && d->kind == SAT_K_ATA &&
	    rq->c.tf[2] == 0x14 && rq->c.tf[3] == 0xEB) {
		/* IDENTIFY DEVICE aborted with the PACKET signature */
		d->kind = SAT_K_ATAPI;
		pt->cls = CL_ATAPI;
		pt->step = PS_ST;
		port_step(pt, UDI_OK);
		return;
	}
	if (r != SAT_A_OK || !sat_parse_identify(d, pt->ibuf, TRUE, pt->tag)) {
		udi_debug_printf("%s: IDENTIFY failed (%d, status 0x%02x error "
				 "0x%02x): not used\n", pt->tag, r,
				 rq->c.status, rq->c.error);
		pt->ph = PH_OFF;
		port_end(pt);
		return;
	}
	if (d->kind == SAT_K_ATA && !d->dma)
		d->dma = TRUE;		/* AHCI moves PIO data by DMA too */
	d->present = TRUE;
	d->wr_ok = rd->qemu && model_is_qemu(d->model);
	pt->use_ncq = d->kind == SAT_K_ATA && d->ncq && d->lba48 &&
		(rd->cap & CAP_SNCQ) && rd->host.ncq;
	n = rd->ncs < AHCI_NSLOT ? rd->ncs : AHCI_NSLOT;
	if (n > CT_MAX)
		n = CT_MAX;
	if (pt->use_ncq && d->ncq_depth < n)
		n = d->ncq_depth;
	pt->nslot = n;
	for (i = 0; i < n; i++)
		pt->slot[i].hw = i;
	sat_dev_log(d, pt->tag);
	udi_debug_printf("%s: SATA gen %u, %u slot%s%s%s\n", pt->tag,
			 (unsigned)((pt->ssts >> 4) & 0x0F), (unsigned)n,
			 n == 1 ? "" : "s", pt->use_ncq ? ", NCQ" : "",
			 d->wr_ok && !rd->host.writable ?
			 ", writable (QEMU scratch disk)" : "");
	port_ready(pt);
}

static void
port_ready(ahci_port_t *pt)
{
	pt->ph = PH_READY;
	pt->step = PS_DONE;
	pt->want_snap = TRUE;
	port_end(pt);
}

static void
port_dma_got(udi_cb_t *gcb, udi_dma_handle_t h, void *mem, udi_size_t gap,
	     udi_boolean_t single, udi_scgth_t *sg, udi_boolean_t must_swap)
{
	ahci_port_t *pt = gcb->context;

	(void)gap; (void)must_swap;
	if (!page_got(&pt->ctl, h, mem, single, sg) && h != NULL)
		udi_dma_free(h);
	pt_wait_done(gcb);
}

static void
port_start(ahci_port_t *pt)
{
	pt->ph = PH_INIT;
	pt->step = PS_CMD;
	port_step(pt, UDI_OK);
}

/* ---- udi_scsi HD ops (child channels) ---------------------------------------- */

static ahci_port_t *
port_of(ahci_rdata_t *rd, udi_ubit32_t child)
{
	return child < AHCI_MAXPORTS ? rd->port[child] : NULL;
}

static void
ahci_scsi_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

static void
ahci_scsi_bind_req(udi_scsi_bind_cb_t *cb, udi_ubit16_t bind_flags,
		   udi_ubit16_t queue_depth, udi_ubit16_t max_sense_len,
		   udi_ubit16_t aen_buf_size)
{
	ahci_child_t *k = UDI_GCB(cb)->context;
	ahci_port_t *pt = port_of(k->rd, k->child_ID);

	(void)bind_flags;
	(void)queue_depth;
	(void)aen_buf_size;
	if (pt == NULL || !pt->dev.present) {
		udi_scsi_bind_ack(cb, 0, UDI_STAT_CANNOT_BIND);
		return;
	}
	pt->dev.max_sense = max_sense_len;
	pt->bound = TRUE;
	udi_scsi_bind_ack(cb, 0, UDI_OK);
}

/*
 * Unbind: the PD's queued requests fail now; those in flight finish first
 * (the unbind_ack waits for them).
 */
static void
ahci_scsi_unbind_req(udi_scsi_bind_cb_t *cb)
{
	ahci_child_t *k = UDI_GCB(cb)->context;
	ahci_port_t *pt = port_of(k->rd, k->child_ID);
	udi_scsi_io_cb_t *io;

	if (pt == NULL) {
		udi_scsi_unbind_ack(cb);
		return;
	}
	udi_debug_printf("%s: SCSI unbind\n", pt->tag);
	while (pt->q_len > 0) {
		io = pt->queue[pt->q_head];
		pt->q_head = (udi_ubit8_t)((pt->q_head + 1) % AHCI_QLEN);
		pt->q_len--;
		udi_scsi_io_nak(io, UDI_SCSI_STAT_NOT_PRESENT, 0, UDI_OK, NULL);
	}
	if (pt->unbind_wait == NULL) {
		pt->unbind_wait = cb;
		unbind_release(pt);
		return;
	}
	udi_scsi_unbind_ack(cb);
}

static void
ahci_scsi_io_req(udi_scsi_io_cb_t *cb)
{
	ahci_child_t *k = UDI_GCB(cb)->context;
	ahci_rdata_t *rd = k->rd;
	ahci_port_t *pt = port_of(rd, k->child_ID);

	if (pt == NULL || !pt->dev.present || pt->ph == PH_GONE ||
	    rd->stopping) {
		udi_scsi_io_nak(cb, UDI_SCSI_STAT_NOT_PRESENT, 0, UDI_OK, NULL);
		return;
	}
	/* the gate: before queueing, so nothing refused is ever sent */
	if (!sat_gate(&rd->host, &pt->dev, cb))
		return;
	if (pt->q_len == AHCI_QLEN) {
		udi_scsi_io_nak(cb, UDI_STAT_RESOURCE_UNAVAIL, 0, UDI_OK, NULL);
		return;
	}
	pt->queue[(pt->q_head + pt->q_len) % AHCI_QLEN] = cb;
	pt->q_len++;
	next_request(pt);
}

static void
ahci_scsi_ctl_req(udi_scsi_ctl_cb_t *cb)
{
	/*
	 * Aborts: a command that hangs is reset by its timeout.  Resets are
	 * acknowledged as done.
	 */
	udi_scsi_ctl_ack(cb, UDI_OK);
}

static void
ahci_scsi_event_res(udi_scsi_event_cb_t *cb)
{
	udi_cb_free(UDI_GCB(cb));
}

/* ---- interrupts and the tick ----------------------------------------------- */

static void
ahci_intr_event_ind(udi_intr_event_cb_t *cb, udi_ubit8_t flags)
{
	ahci_rdata_t *rd = UDI_GCB(cb)->context;
	ahci_port_t *pt;
	udi_ubit8_t i;

	(void)flags;
	udi_intr_event_rdy(cb);
	for (i = 0; i < rd->np; i++) {
		pt = rd->port[i];
		if (pt == NULL || pt->h == UDI_NULL_PIO_HANDLE || pt->stopped)
			continue;
		pt->want_snap = TRUE;	/* restores PxIE */
		pt_run(pt);
	}
}

static void
ahci_intr_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

static void
ahci_tick(void *context, udi_ubit32_t nmissed)
{
	ahci_rdata_t *rd = context;
	ahci_port_t *pt;
	ahci_slot_t *s;
	udi_ubit8_t i, j;
	udi_boolean_t watch;

	rd->now += (1 + nmissed) * AHCI_TICK_MS;
	for (i = 0; i < rd->np; i++) {
		pt = rd->port[i];
		if (pt == NULL || pt->h == UDI_NULL_PIO_HANDLE || pt->stopped)
			continue;
		watch = rd->attached &&
			(udi_sbit32_t)(rd->now - pt->last_watch) >=
			AHCI_WATCH_MS;
		if (watch)
			pt->last_watch = rd->now;
		if (pt->ph == PH_READY || pt->ph == PH_INIT) {
			for (j = 0; j <= pt->nslot; j++) {
				s = j < pt->nslot ? &pt->slot[j] : &pt->islot;
				if (s->state != S_ISSUED)
					continue;
				if (expired(rd, s->deadline) && !pt->busy) {
					rc_start(pt, RC_TIMEOUT);
					break;
				}
				pt->want_snap = TRUE;
			}
		}
		if (watch && pt->ph != PH_RECOVER)
			pt->want_snap = TRUE;
		if (pt->want_snap)
			pt_run(pt);
	}
}

/* ---- enumeration and management ---------------------------------------------- */

static void
set_attr(udi_instance_attr_list_t *a, const char *name,
	 udi_instance_attr_type_t t, const void *v, udi_ubit8_t len)
{
	udi_strcpy(a->attr_name, name);
	udi_memcpy(a->attr_value, v, len);
	a->attr_length = len;
	a->attr_type = t;
}

static void
attr32(udi_instance_attr_list_t *a, const char *name, udi_ubit32_t v)
{
	udi_strcpy(a->attr_name, name);
	UDI_ATTR32_SET(a->attr_value, v);
	a->attr_length = sizeof (udi_ubit32_t);
	a->attr_type = UDI_ATTR_UBIT32;
}

static void
attr_str(udi_instance_attr_list_t *a, const char *name, const char *s,
	 udi_size_t max)
{
	char t[41];
	udi_size_t n = udi_strlen(s);

	if (n > max)
		n = max;
	udi_memcpy(t, s, n);
	t[n] = 0;
	set_attr(a, name, UDI_ATTR_STRING, t, (udi_ubit8_t)(n + 1));
}

static void
dev_attrs(ahci_port_t *pt, udi_enumerate_cb_t *cb)
{
	sat_dev_t *d = &pt->dev;
	udi_instance_attr_list_t *a = cb->attr_list;
	udi_ubit8_t sl[8];
	char loc[4];
	udi_size_t n;

	attr32(a++, "scsi_bus", 0);
	attr32(a++, "scsi_target", pt->n);
	udi_memset(sl, 0, sizeof sl);
	set_attr(a++, "scsi_lun", UDI_ATTR_ARRAY8, sl, 8);
	attr32(a++, "scsi_dev_type", d->pdt);
	attr32(a++, "scsi_dev_pqual", 0);
	attr_str(a++, "scsi_vendor_id", "ATA", 8);
	attr_str(a++, "scsi_product_id", d->model, 16);
	n = udi_strlen(d->fw);
	attr_str(a++, "scsi_product_rev", d->fw + (n > 4 ? n - 4 : 0), 4);
	attr_str(a++, "identifier", d->model, 40);
	make_tag(loc, "", pt->n);
	set_attr(a++, "address_locator", UDI_ATTR_STRING, loc,
		 (udi_ubit8_t)(udi_strlen(loc) + 1));
	cb->attr_valid_length = (udi_ubit8_t)(a - cb->attr_list);
	cb->child_ID = pt->n;
}

static void
ahci_enumerate_req(udi_enumerate_cb_t *cb, udi_ubit8_t level)
{
	ahci_rdata_t *rd = UDI_GCB(cb)->context;
	ahci_port_t *pt;
	udi_ubit8_t i;

	switch (level) {
	case UDI_ENUMERATE_START:
	case UDI_ENUMERATE_START_RESCAN:
		rd->enum_pos = 0;
		/* FALLTHROUGH */
	case UDI_ENUMERATE_NEXT:
		for (i = rd->enum_pos; i < rd->np; i++) {
			pt = rd->port[i];
			if (pt != NULL && pt->dev.present &&
			    pt->ph == PH_READY) {
				rd->enum_pos = (udi_ubit8_t)(i + 1);
				dev_attrs(pt, cb);
				udi_enumerate_ack(cb, UDI_ENUMERATE_OK,
						  AHCI_OPS_SCSI);
				return;
			}
		}
		rd->enum_pos = rd->np;
		udi_enumerate_ack(cb, UDI_ENUMERATE_DONE, 0);
		return;
	case UDI_ENUMERATE_NEW:
		/* no hot plug: park it until unbind */
		if (rd->enum_new != NULL) {
			udi_enumerate_ack(cb, UDI_ENUMERATE_FAILED, 0);
			return;
		}
		rd->enum_new = cb;
		return;
	case UDI_ENUMERATE_RELEASE:
		udi_enumerate_ack(cb, UDI_ENUMERATE_RELEASED, 0);
		return;
	default:
		udi_enumerate_ack(cb, UDI_ENUMERATE_FAILED, 0);
		return;
	}
}

static void
ahci_usage_ind(udi_usage_cb_t *cb, udi_ubit8_t level)
{
	(void)level;
	udi_usage_res(cb);
}

/*
 * UNBIND: per port, wait until idle, FLUSH CACHE a disk written since its
 * last flush, then stop the port (ST, CR, FRE, FR off, PxIE 0) so the
 * HBA never touches the DMA pages again; then GHC.IE off, the interrupt
 * detached (its line may be shared), unbind from the bridge, and the ack.
 */
enum { UB_FLUSH, UB_FLUSHED, UB_ST, UB_CR, UB_FRE, UB_FR, UB_IE, UB_NEXT };

static void unbind_port(ahci_port_t *pt, udi_status_t st);

static void
unbind_flush_done(sat_req_t *rq, int r)
{
	ahci_port_t *pt = slot_of(rq)->pt;

	if (r != SAT_A_OK)
		udi_debug_printf("%s: FLUSH CACHE at unbind failed (%d)\n",
				 pt->tag, r);
	pt->dev.dirty = FALSE;
	pt->step = UB_ST;
	/* the stop sequence starts once copy_next / pt_run are done */
}

static udi_boolean_t
port_idle(ahci_port_t *pt)
{
	udi_ubit8_t i;

	if (pt->busy || pt->ph == PH_RECOVER || pt->ph == PH_INIT ||
	    pt->q_len > 0 || pt->islot.state != S_FREE)
		return FALSE;
	for (i = 0; i < pt->nslot; i++)
		if (pt->slot[i].state != S_FREE || pt->slot[i].rq.io != NULL)
			return FALSE;
	return TRUE;
}

static void
unbind_port(ahci_port_t *pt, udi_status_t st)
{
	(void)st;
	switch (pt->step) {
	case UB_ST:
		pt->step = UB_CR;
		pt_rmw(pt, P_CMD, CMD_ST, 0, unbind_port);
		return;
	case UB_CR:
		pt->step = UB_FRE;
		pt_poll(pt, P_CMD, CMD_CR, 0, AHCI_STOP_MS, 1, unbind_port);
		return;
	case UB_FRE:
		pt->step = UB_FR;
		pt_rmw(pt, P_CMD, CMD_FRE, 0, unbind_port);
		return;
	case UB_FR:
		pt->step = UB_IE;
		pt_poll(pt, P_CMD, CMD_FR, 0, AHCI_STOP_MS, 1, unbind_port);
		return;
	case UB_IE:
		pt->step = UB_NEXT;
		pt_wr(pt, P_IE, 0, unbind_port);
		return;
	default:
		pt->ph = PH_OFF;
		pt->stopped = TRUE;
		pt->rd->ub_port++;
		unbind_next(pt->rd);
		return;
	}
}

static void ub_ghc_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st,
			udi_ubit16_t res);
static void detach_cb_got(udi_cb_t *gcb, udi_cb_t *new_cb);

static void
unbind_next(ahci_rdata_t *rd)
{
	ahci_port_t *pt;

	if (rd->dmgmt_cb == NULL)
		return;
	while (rd->ub_port < rd->np) {
		pt = rd->port[rd->ub_port];
		if (pt == NULL || pt->ctl.va == NULL || pt->stopped) {
			rd->ub_port++;
			continue;
		}
		if (pt->step == UB_FLUSH) {
			if (!port_idle(pt))
				return;		/* pt_run comes back */
			pt->step = UB_ST;
			if (pt->ph == PH_READY && pt->dev.present &&
			    pt->dev.kind == SAT_K_ATA && pt->dev.dirty &&
			    (pt->dev.flush || pt->dev.flush_ext)) {
				pt->step = UB_FLUSHED;
				internal(pt, SAT_P_NODATA, pt->dev.lba48 &&
					 pt->dev.flush_ext ? AC_FLUSH_EXT :
					 AC_FLUSH, unbind_flush_done);
				pt->islot.rq.c.timeout_ms =
					AHCI_MAX_TIMEOUT_MS;
				internal_go(pt);
				return;
			}
		}
		if (pt->step != UB_ST || pt->busy || pt->ph == PH_RECOVER)
			return;			/* running, or pt_run comes back */
		rd->stopping = TRUE;
		unbind_port(pt, UDI_OK);
		return;
	}
	if (rd->hstep == 0xFF)
		return;
	rd->hstep = 0xFF;
	rd->stopping = TRUE;
	rd->gmem[M_OFF / 4] = HBA_GHC;
	rd->gmem[M_MASK / 4] = (udi_ubit32_t)~GHC_IE;
	rd->gmem[M_SET / 4] = 0;
	udi_pio_trans(ub_ghc_done, rd->g_gcb, rd->g, 3, NULL, rd->gmem);
}

static void
ub_ghc_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t res)
{
	ahci_rdata_t *rd = gcb->context;

	(void)buf; (void)st; (void)res;
	if (rd->intr_attached)
		udi_cb_alloc(detach_cb_got, rd->bind_gcb, AHCI_CB_INTR_DETACH,
			     rd->bind_gcb->channel);
	else
		udi_bus_unbind_req(UDI_MCB(rd->bind_gcb, udi_bus_bind_cb_t));
}

static void
detach_cb_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	udi_intr_detach_cb_t *d = UDI_MCB(new_cb, udi_intr_detach_cb_t);

	new_cb->context = gcb->context;
	d->interrupt_idx = 0;
	udi_intr_detach_req(d);
}

static void
ahci_devmgmt_req(udi_mgmt_cb_t *cb, udi_ubit8_t op, udi_ubit8_t parent_id)
{
	ahci_rdata_t *rd = UDI_GCB(cb)->context;
	udi_ubit8_t i;

	(void)parent_id;
	if (op != UDI_DMGMT_UNBIND || !rd->attached || rd->dmgmt_cb != NULL) {
		udi_devmgmt_ack(cb, 0, UDI_OK);
		return;
	}
	udi_debug_printf("ahci: unbind\n");
	if (rd->enum_new != NULL) {
		udi_enumerate_cb_t *e = rd->enum_new;

		rd->enum_new = NULL;
		udi_enumerate_ack(e, UDI_ENUMERATE_FAILED, 0);
	}
	rd->dmgmt_cb = cb;
	rd->ub_port = 0;
	for (i = 0; i < rd->np; i++)
		if (rd->port[i] != NULL)
			rd->port[i]->step = UB_FLUSH;
	unbind_next(rd);
}

/*
 * Free what the driver allocated.  The bridge unmapped the preprocessing
 * handle when the interrupt was detached.
 */
static void
ahci_final_cleanup_req(udi_mgmt_cb_t *cb)
{
	ahci_rdata_t *rd = UDI_GCB(cb)->context;
	ahci_port_t *pt;
	udi_ubit8_t i;

	if (rd->ticking) {
		udi_timer_cancel(rd->tick_gcb);
		rd->ticking = FALSE;
	}
	/* The environment closes only bind channels by itself. */
	if (rd->intr_channel != UDI_NULL_CHANNEL)
		udi_channel_close(rd->intr_channel);
	for (i = 0; i < AHCI_MAXPORTS; i++) {
		pt = rd->port[i];
		if (pt == NULL)
			continue;
		if (pt->ctl.dmah != NULL)
			udi_dma_free(pt->ctl.dmah);
		if (pt->h != UDI_NULL_PIO_HANDLE)
			udi_pio_unmap(pt->h);
		if (pt->mem != NULL)
			udi_mem_free(pt->mem);
		if (pt->gcb != NULL)
			udi_cb_free(pt->gcb);
		udi_mem_free(pt);
		rd->port[i] = NULL;
	}
	for (i = 0; i < rd->pool_n; i++)
		if (rd->pool[i].dmah != NULL)
			udi_dma_free(rd->pool[i].dmah);
	if (rd->g != UDI_NULL_PIO_HANDLE)
		udi_pio_unmap(rd->g);
	if (rd->gmem != NULL)
		udi_mem_free(rd->gmem);
	if (rd->g_gcb != NULL)
		udi_cb_free(rd->g_gcb);
	if (rd->tick_gcb != NULL)
		udi_cb_free(rd->tick_gcb);
	udi_buf_path_free(rd->buf_path);
	udi_dma_constraints_free(rd->constraints);
	if (rd->bind_gcb != NULL)
		udi_cb_free(rd->bind_gcb);
	udi_final_cleanup_ack(cb);
}

/* ---- HBA bring-up ------------------------------------------------------------ */

/*
 * The steps, each one register access on the HBA handle (rd->g):
 * read CAP2 (BIOS/OS hand-off if BOH: OOS, wait for BOS clear, 25 ms then
 * 2 s if BB), GHC.AE, GHC.HR and wait for it to clear, GHC.AE again,
 * read CAP, PI, VS.  Then the DMA pages are allocated, and the ports are
 * mapped and started in parallel.  The Allwinner PHY comes before all this.
 */
enum {
	HS_PHY, HS_PHY_WAIT, HS_PHY_READ, HS_PHY_CHECK,
	HS_CAP2, HS_BOHC_OOS, HS_BOHC_WAIT, HS_BOHC_READ, HS_AE, HS_HR,
	HS_HR_WAIT, HS_HR_READ, HS_AE2, HS_CAP, HS_PI, HS_VS, HS_IE,
	HS_PORTS
};

static void h_step(ahci_rdata_t *rd);
static void bind_fail(ahci_rdata_t *rd, udi_status_t st);
static void bind_dma(ahci_rdata_t *rd);

/*
 * Each row: reg := (reg & ~clr) | set, a pause, then wait until
 * (reg & mask) == want.  The order matters.
 */
static const struct {
	udi_ubit8_t	off, ms;
	udi_ubit32_t	clr, set, mask, want;
} sunxi_phy[] = {
	{ SX_RWC, 5, 0xFFFFFFFFUL, 0, 0, 0 },
	{ SX_PHYCS1, 0, 0, 0x00080000UL, 0, 0 },
	{ SX_PHYCS0, 0, 0x07000000UL, 0x05840000UL, 0, 0 },
	{ SX_PHYCS1, 0, 0x00031FC0UL, 0x00020680UL, 0, 0 },
	{ SX_PHYCS1, 0, 0, 0x10008000UL, 0, 0 },
	{ SX_PHYCS1, 0, 0x00080000UL, 0, 0, 0 },
	{ SX_PHYCS0, 0, 0x00700000UL, 0x00300000UL, 0, 0 },
	{ SX_PHYCS2, 5, 0x000003E0UL, 0x00000320UL, 0, 0 },
	/* power up: bits 30:28 become 2 */
	{ SX_PHYCS0, 0, 0, 0x00080000UL, 0x70000000UL, 0x20000000UL },
	/* calibrate: bit 24 clears itself */
	{ SX_PHYCS2, 0, 0, 0x01000000UL, 0x01000000UL, 0 },
	{ SX_PHYCS2, 15, 0, 0, 0, 0 },
	{ SX_RWC, 0, 0xFFFFFFFFUL, 0x00000007UL, 0, 0 }
};

static void
h_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t res)
{
	ahci_rdata_t *rd = gcb->context;

	(void)buf; (void)res;
	if (st != UDI_OK)
		udi_debug_printf("ahci: HBA register access failed (%d)\n",
				 (int)st);
	h_step(rd);
}

static void
h_timer_done(udi_cb_t *gcb)
{
	h_step(gcb->context);
}

static void
h_rd(ahci_rdata_t *rd, udi_ubit32_t off)
{
	rd->gmem[M_OFF / 4] = off;
	udi_pio_trans(h_done, rd->g_gcb, rd->g, 1, NULL, rd->gmem);
}

static void
h_rmw(ahci_rdata_t *rd, udi_ubit32_t off, udi_ubit32_t clr, udi_ubit32_t set)
{
	rd->gmem[M_OFF / 4] = off;
	rd->gmem[M_MASK / 4] = ~clr;
	rd->gmem[M_SET / 4] = set;
	udi_pio_trans(h_done, rd->g_gcb, rd->g, 3, NULL, rd->gmem);
}

static void
h_sleep(ahci_rdata_t *rd, udi_ubit32_t ms)
{
	udi_time_t t;

	t.seconds = ms / 1000;
	t.nanoseconds = (ms % 1000) * 1000000UL;
	udi_timer_start(h_timer_done, rd->g_gcb, t);
}

static void
h_step(ahci_rdata_t *rd)
{
	udi_ubit32_t v = rd->gmem[M_VAL / 4];
	udi_ubit8_t i;

	switch (rd->hstep) {
	case HS_PHY:
		if (rd->phy_i == NELEM(sunxi_phy)) {
			rd->hstep = HS_CAP2;
			h_step(rd);
			return;
		}
		rd->hstep = HS_PHY_WAIT;
		h_rmw(rd, sunxi_phy[rd->phy_i].off, sunxi_phy[rd->phy_i].clr,
		      sunxi_phy[rd->phy_i].set);
		return;
	case HS_PHY_WAIT:
		rd->hstep = HS_PHY_READ;
		rd->h_deadline = rd->now + AHCI_PHY_MS + AHCI_TICK_MS;
		if (sunxi_phy[rd->phy_i].ms != 0) {
			h_sleep(rd, sunxi_phy[rd->phy_i].ms);
			return;
		}
		/* FALLTHROUGH */
	case HS_PHY_READ:
		if (sunxi_phy[rd->phy_i].mask == 0) {
			rd->phy_i++;
			rd->hstep = HS_PHY;
			h_step(rd);
			return;
		}
		rd->hstep = HS_PHY_CHECK;
		h_rd(rd, sunxi_phy[rd->phy_i].off);
		return;
	case HS_PHY_CHECK:
		if ((v & sunxi_phy[rd->phy_i].mask) ==
		    sunxi_phy[rd->phy_i].want) {
			rd->phy_i++;
			rd->hstep = HS_PHY;
			h_step(rd);
			return;
		}
		if (expired(rd, rd->h_deadline)) {
			udi_debug_printf("ahci: SATA PHY does not come up "
					 "(0x%02x: 0x%08x)\n",
					 sunxi_phy[rd->phy_i].off, (unsigned)v);
			bind_fail(rd, UDI_STAT_NOT_RESPONDING);
			return;
		}
		rd->hstep = HS_PHY_READ;
		h_sleep(rd, 1);
		return;
	case HS_CAP2:
		rd->hstep = HS_BOHC_OOS;
		h_rd(rd, HBA_CAP2);
		return;
	case HS_BOHC_OOS:
		rd->cap2 = v;
		if (!(rd->cap2 & CAP2_BOH)) {
			rd->hstep = HS_AE;
			h_step(rd);
			return;
		}
		udi_debug_printf("ahci: BIOS/OS hand-off: requesting "
				 "ownership\n");
		rd->hstep = HS_BOHC_WAIT;
		rd->h_deadline = rd->now + 25;
		h_rmw(rd, HBA_BOHC, 0, BOHC_OOS);
		return;
	case HS_BOHC_WAIT:
		rd->hstep = HS_BOHC_READ;
		h_rd(rd, HBA_BOHC);
		return;
	case HS_BOHC_READ:
		rd->bohc = v;
		if (!(v & BOHC_BOS)) {
			udi_debug_printf("ahci: BIOS released the HBA (BOHC "
					 "0x%x)\n", (unsigned)v);
			rd->hstep = HS_AE;
			h_step(rd);
			return;
		}
		if (expired(rd, rd->h_deadline)) {
			if ((v & BOHC_BB) && !rd->bohc_ext) {
				/* BIOS busy: at least 2 s more (AHCI
				   10.6.3) */
				rd->h_deadline = rd->now + 2000;
				rd->bohc_ext = TRUE;
			} else {
				udi_debug_printf("ahci: BIOS keeps the HBA "
						 "(BOHC 0x%x): taking it\n",
						 (unsigned)v);
				rd->hstep = HS_AE;
				h_step(rd);
				return;
			}
		}
		rd->hstep = HS_BOHC_WAIT;
		h_sleep(rd, 5);
		return;
	case HS_AE:
		rd->hstep = HS_HR;
		h_rmw(rd, HBA_GHC, 0, GHC_AE);
		return;
	case HS_HR:
		rd->hstep = HS_HR_WAIT;
		rd->h_deadline = rd->now + AHCI_HR_MS;
		h_rmw(rd, HBA_GHC, 0, GHC_HR | GHC_AE);
		return;
	case HS_HR_WAIT:
		rd->hstep = HS_HR_READ;
		h_sleep(rd, 2);
		return;
	case HS_HR_READ:
		rd->hstep = HS_AE2;
		h_rd(rd, HBA_GHC);
		return;
	case HS_AE2:
		if (v & GHC_HR) {
			if (!expired(rd, rd->h_deadline)) {
				rd->hstep = HS_HR_READ;
				h_sleep(rd, 5);
				return;
			}
			udi_debug_printf("ahci: GHC.HR does not clear\n");
		}
		/* HR clears AE on some HBAs: set it again */
		rd->hstep = HS_CAP;
		h_rmw(rd, HBA_GHC, 0, GHC_AE);
		return;
	case HS_CAP:
		rd->hstep = HS_PI;
		h_rd(rd, HBA_CAP);
		return;
	case HS_PI:
		rd->cap = v;
		rd->hstep = HS_VS;
		h_rd(rd, HBA_PI);
		return;
	case HS_VS:
		rd->pi = v;
		rd->hstep = HS_IE;
		h_rd(rd, HBA_VS);
		return;
	case HS_IE:
		rd->vs = v;
		rd->ncs = (udi_ubit8_t)(CAP_NCS(rd->cap) + 1);
		if (rd->pi == 0) {
			/* AHCI: PI has at least one bit; trust NP */
			rd->pi = (2UL << CAP_NP(rd->cap)) - 1;
		}
		if (rd->reg0_size != 0 &&
		    rd->reg0_size < PORT_BASE(AHCI_MAXPORTS))
			/* never map ports beyond the registers there are */
			rd->pi &= (1UL << ((rd->reg0_size - PORT_BASE(0)) /
					   0x80)) - 1;
		for (i = AHCI_MAXPORTS; i > 0 && !(rd->pi & (1UL << (i - 1)));
		     i--)
			;
		rd->np = i;
		if (rd->platform)
			udi_debug_printf("ahci: platform ");
		else
			udi_debug_printf("ahci: %04x:%04x ",
					 (unsigned)(rd->pci_id & 0xFFFF),
					 (unsigned)(rd->pci_id >> 16));
		udi_debug_printf("AHCI %x.%x%x, %u port%s "
				 "(PI 0x%08x), %u slots%s%s%s%s\n",
				 (unsigned)(rd->vs >> 16),
				 (unsigned)((rd->vs >> 8) & 0xFF),
				 (unsigned)(rd->vs & 0xFF),
				 (unsigned)(CAP_NP(rd->cap) + 1),
				 CAP_NP(rd->cap) ? "s" : "",
				 (unsigned)rd->pi, (unsigned)rd->ncs,
				 (rd->cap & CAP_SNCQ) ? ", NCQ" : "",
				 (rd->cap & CAP_SPM) ? ", PM" : "",
				 (rd->cap & CAP_SSS) ? ", SSS" : "",
				 (rd->cap & CAP_S64A) ? ", 64-bit" : "");
		rd->hstep = HS_PORTS;
		h_rmw(rd, HBA_GHC, 0, GHC_AE |
		      (rd->intr_attached ? GHC_IE : 0));
		return;
	case HS_PORTS:
		bind_dma(rd);
		return;
	default:
		return;
	}
}

/* ---- parent (bus) bind ----------------------------------------------------- */

static void bind_gcb_got(udi_cb_t *gcb, udi_cb_t *new_cb);
static void bind_path_got(udi_cb_t *gcb, udi_buf_path_t path);
static void bind_mem_got(udi_cb_t *gcb, void *mem);
static void bind_pio_got(udi_cb_t *gcb, udi_pio_handle_t h);
static void bind_constraints(udi_cb_t *gcb, udi_dma_constraints_t c,
			     udi_status_t st);
static void bind_dma_got(udi_cb_t *gcb, udi_dma_handle_t h, void *mem,
			 udi_size_t gap, udi_boolean_t single,
			 udi_scgth_t *sg, udi_boolean_t must_swap);
static void bind_port_alloc(ahci_rdata_t *rd);
static void bind_intr(ahci_rdata_t *rd);
static void bind_intr_channel(udi_cb_t *gcb, udi_channel_t ch);
static void bind_intr_attach(udi_cb_t *gcb, udi_cb_t *new_cb);
static void bind_event_cb(udi_cb_t *gcb, udi_cb_t *new_cb);
static void bind_attr_got(udi_cb_t *gcb, udi_instance_attr_type_t type,
			  udi_size_t len);
static void bind_port_mem(udi_cb_t *gcb, void *mem);
static void bind_port_gcb(udi_cb_t *gcb, udi_cb_t *new_cb);
static void bind_port_pio(udi_cb_t *gcb, udi_pio_handle_t h);
static void bind_isr_pio(udi_cb_t *gcb, udi_pio_handle_t h);

static void
bind_fail(ahci_rdata_t *rd, udi_status_t st)
{
	udi_channel_event_complete(UDI_MCB(rd->active_cb,
				   udi_channel_event_cb_t), st);
	rd->active_cb = NULL;
}

/* the instance attributes read at bind, in order */
static const char *const bind_attrs[] = {
	"bus_type", "compatible", "plat_reg0_size",
	"pci_vendor_id", "pci_device_id", "pci_subsystem_vendor_id",
	"%ahci_allow_writes", "%ahci_ncq"
};

static void
bind_attr_next(udi_cb_t *gcb)
{
	ahci_rdata_t *rd = gcb->context;

	/* one byte less: a string always ends */
	udi_memset(rd->attr_buf, 0, sizeof rd->attr_buf);
	udi_instance_attr_get(bind_attr_got, gcb, bind_attrs[rd->init_i], 0,
			      rd->attr_buf, sizeof rd->attr_buf - 1);
}

static void
ahci_bus_channel_event_ind(udi_channel_event_cb_t *cb)
{
	ahci_rdata_t *rd = UDI_GCB(cb)->context;

	switch (cb->event) {
	case UDI_CHANNEL_BOUND:
		rd->active_cb = UDI_GCB(cb);
		rd->host.ops = &ahci_sat_ops;
		rd->host.name = "ahci";
		rd->host.max_sect = AHCI_MAX_SECT;
		rd->host.def_timeout_ms = AHCI_DEF_TIMEOUT_MS;
		rd->host.max_timeout_ms = AHCI_MAX_TIMEOUT_MS;
		rd->host.have_dma = TRUE;
		rd->init_i = 0;
		bind_attr_next(UDI_GCB(cb));
		return;
	default:
		udi_channel_event_complete(cb, UDI_OK);
		return;
	}
}

static udi_ubit32_t
attr_value(ahci_rdata_t *rd, udi_instance_attr_type_t type, udi_size_t len)
{
	if (type == UDI_ATTR_UBIT32 && len == 4)
		return UDI_ATTR32_GET(rd->attr_buf);
	if (type == UDI_ATTR_BOOLEAN && len >= 1)
		return rd->attr_buf[0] != 0;
	return 0;
}

static void
bind_attr_got(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t len)
{
	ahci_rdata_t *rd = gcb->context;
	udi_channel_event_cb_t *cb = UDI_MCB(gcb, udi_channel_event_cb_t);
	udi_ubit32_t v = attr_value(rd, type, len);

	switch (rd->init_i++) {
	case 0:
		rd->platform = type == UDI_ATTR_STRING &&
			udi_strcmp((char *)rd->attr_buf, "platform") == 0;
		rd->regset = rd->platform ? 0 : UDI_PCI_BAR_5;
		break;
	case 1:
		rd->sunxi = rd->platform && type == UDI_ATTR_STRING &&
			udi_strcmp((char *)rd->attr_buf,
				   "allwinner,sun4i-a10-ahci") == 0;
		break;
	case 2:
		rd->reg0_size = rd->platform ? v : 0;
		break;
	case 3:
		rd->pci_id = v;
		break;
	case 4:
		rd->pci_id |= v << 16;
		break;
	case 5:
		rd->subvendor = v;
		rd->qemu = v == 0x1AF4;
		break;
	case 6:
		rd->attr_writes = type != UDI_ATTR_NONE && v != 0;
		break;
	default:
		rd->attr_ncq = type != UDI_ATTR_NONE && v != 0;
		break;
	}
	if (rd->init_i < NELEM(bind_attrs)) {
		bind_attr_next(gcb);
		return;
	}
#ifdef AHCI_ALLOW_WRITES
	rd->host.writable = TRUE;
#else
	rd->host.writable = rd->attr_writes;
#endif
#if defined(AHCI_NCQ) && AHCI_NCQ
	rd->host.ncq = TRUE;
#else
	rd->host.ncq = rd->attr_ncq;
#endif
	udi_bus_bind_req(UDI_MCB(cb->params.parent_bound.bind_cb,
				 udi_bus_bind_cb_t));
}

static void
ahci_bus_bind_ack(udi_bus_bind_cb_t *cb, udi_dma_constraints_t constraints,
		  udi_ubit8_t endianness, udi_status_t st)
{
	ahci_rdata_t *rd = UDI_GCB(cb)->context;

	(void)endianness;
	if (st != UDI_OK) {
		bind_fail(rd, st);
		return;
	}
	rd->bind_gcb = UDI_GCB(cb);
	rd->constraints = constraints;
	rd->init_i = 0;
	udi_cb_alloc(bind_gcb_got, rd->bind_gcb, AHCI_CB_GCB, UDI_NULL_CHANNEL);
}

/* GCBs: the tick, the HBA registers */
static void
bind_gcb_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	ahci_rdata_t *rd = gcb->context;

	new_cb->context = rd;
	if (rd->init_i++ == 0) {
		rd->tick_gcb = new_cb;
		udi_cb_alloc(bind_gcb_got, gcb, AHCI_CB_GCB, UDI_NULL_CHANNEL);
		return;
	}
	rd->g_gcb = new_cb;
	udi_buf_path_alloc(bind_path_got, gcb);
}

static void
bind_path_got(udi_cb_t *gcb, udi_buf_path_t path)
{
	ahci_rdata_t *rd = gcb->context;

	rd->buf_path = path;
	rd->host.buf_path = path;
	udi_mem_alloc(bind_mem_got, gcb, M_SIZE, UDI_MEM_MOVABLE);
}

static void
bind_mem_got(udi_cb_t *gcb, void *mem)
{
	ahci_rdata_t *rd = gcb->context;

	rd->gmem = mem;
	if (rd->reg0_size != 0 && rd->reg0_size < PORT_BASE(1)) {
		udi_debug_printf("ahci: no room for a port in 0x%x bytes of "
				 "registers\n", (unsigned)rd->reg0_size);
		bind_fail(rd, UDI_STAT_CANNOT_BIND);
		return;
	}
	udi_pio_map(bind_pio_got, gcb, rd->regset, 0, 0x100, reg_list,
		    NELEM(reg_list), UDI_PIO_LITTLE_ENDIAN, 0, 0);
}

/* the tick and the HBA bring-up */
static void
bind_pio_got(udi_cb_t *gcb, udi_pio_handle_t h)
{
	ahci_rdata_t *rd = gcb->context;
	udi_time_t t;

	rd->g = h;
	t.seconds = 0;
	t.nanoseconds = AHCI_TICK_MS * 1000000UL;
	udi_timer_start_repeating(ahci_tick, rd->tick_gcb, t);
	rd->ticking = TRUE;
	rd->phy_i = 0;
	rd->hstep = rd->sunxi ? HS_PHY : HS_CAP2;
	h_step(rd);
}

/* after the HBA steps, as CAP.S64A decides which memory it can reach */
static void
bind_dma(ahci_rdata_t *rd)
{
	udi_dma_constraints_attr_spec_t attrs[5];
	udi_boolean_t wide = rd->platform && !rd->sunxi &&
		(rd->cap & CAP_S64A);

	attrs[0].attr_type = UDI_DMA_ADDRESSABLE_BITS;
	attrs[0].attr_value = wide ? 64 : 32;
	attrs[1].attr_type = UDI_DMA_SCGTH_MAX_ELEMENTS;
	attrs[1].attr_value = 1;
	attrs[2].attr_type = UDI_DMA_SCGTH_FORMAT;
	attrs[2].attr_value = UDI_SCGTH_32 | UDI_SCGTH_DRIVER_MAPPED |
		(wide ? UDI_SCGTH_64 : 0);
	attrs[3].attr_type = UDI_DMA_ELEMENT_ALIGNMENT_BITS;
	attrs[3].attr_value = 12;
	attrs[4].attr_type = UDI_DMA_ELEMENT_LENGTH_BITS;
	attrs[4].attr_value = 13;
	udi_dma_constraints_attr_set(bind_constraints, rd->bind_gcb,
				     rd->constraints, attrs, NELEM(attrs), 0);
}

static void
bind_constraints(udi_cb_t *gcb, udi_dma_constraints_t c, udi_status_t st)
{
	ahci_rdata_t *rd = gcb->context;

	if (st != UDI_OK) {
		bind_fail(rd, st);
		return;
	}
	rd->constraints = c;
	rd->pool_n = 0;
	udi_dma_mem_alloc(bind_dma_got, gcb, c, UDI_DMA_IN | UDI_DMA_OUT |
			  UDI_DMA_LITTLE_ENDIAN, 1, AHCI_PAGE, 0);
}

/* the bounce pool; then the ports */
static void
bind_dma_got(udi_cb_t *gcb, udi_dma_handle_t h, void *mem, udi_size_t gap,
	     udi_boolean_t single, udi_scgth_t *sg, udi_boolean_t must_swap)
{
	ahci_rdata_t *rd = gcb->context;
	ahci_page_t *g = &rd->pool[rd->pool_n];

	(void)gap; (void)must_swap;
	if (!page_got(g, h, mem, single, sg)) {
		udi_debug_printf("ahci: DMA page %d unusable\n",
				 (int)rd->pool_n);
		if (h != NULL)
			udi_dma_free(h);
		bind_fail(rd, UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	rd->pool_free |= 1UL << rd->pool_n;
	if (++rd->pool_n < AHCI_POOL) {
		udi_dma_mem_alloc(bind_dma_got, gcb, rd->constraints,
				  UDI_DMA_IN | UDI_DMA_OUT |
				  UDI_DMA_LITTLE_ENDIAN, 1, AHCI_PAGE, 0);
		return;
	}
	rd->init_i = 0;
	bind_port_alloc(rd);
}

/* after the HBA steps: one port structure per implemented port */
static void
bind_port_got(udi_cb_t *gcb, void *mem)
{
	ahci_rdata_t *rd = gcb->context;
	ahci_port_t *pt = mem;
	udi_ubit8_t i;

	pt->rd = rd;
	pt->n = (udi_ubit8_t)rd->init_i;
	make_tag(pt->tag, "ahci", pt->n);
	pt->islot.pt = pt;
	pt->islot.hw = 0;
	pt->islot.rq.host = &rd->host;
	pt->islot.rq.port = &pt->islot;
	pt->islot.rq.dev = &pt->dev;
	pt->islot.rq.child = pt->n;
	for (i = 0; i < AHCI_NSLOT; i++) {
		pt->slot[i].pt = pt;
		pt->slot[i].hw = i;
		pt->slot[i].rq.host = &rd->host;
		pt->slot[i].rq.port = &pt->slot[i];
		pt->slot[i].rq.dev = &pt->dev;
		pt->slot[i].rq.child = pt->n;
	}
	pt->nslot = 1;
	rd->port[pt->n] = pt;
	udi_mem_alloc(bind_port_mem, gcb, M_SIZE, UDI_MEM_MOVABLE);
}

static void
bind_port_mem(udi_cb_t *gcb, void *mem)
{
	ahci_rdata_t *rd = gcb->context;

	rd->port[rd->init_i]->mem = mem;
	udi_cb_alloc(bind_port_gcb, gcb, AHCI_CB_GCB, UDI_NULL_CHANNEL);
}

static void
bind_port_gcb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	ahci_rdata_t *rd = gcb->context;
	ahci_port_t *pt = rd->port[rd->init_i];

	new_cb->context = pt;
	pt->gcb = new_cb;
	udi_pio_map(bind_port_pio, gcb, rd->regset, PORT_BASE(pt->n), 0x80,
		    reg_list, NELEM(reg_list), UDI_PIO_LITTLE_ENDIAN, 0, 0);
}

static void
bind_port_pio(udi_cb_t *gcb, udi_pio_handle_t h)
{
	ahci_rdata_t *rd = gcb->context;

	rd->port[rd->init_i]->h = h;
	rd->init_i++;
	bind_port_alloc(rd);
}

static void
bind_port_alloc(ahci_rdata_t *rd)
{
	while (rd->init_i < rd->np && !(rd->pi & (1UL << rd->init_i)))
		rd->init_i++;
	if (rd->init_i < rd->np) {
		udi_mem_alloc(bind_port_got, rd->bind_gcb,
			      sizeof (ahci_port_t), 0);
		return;
	}
	/* the interrupt preprocessing handle covers every port */
	udi_pio_map(bind_isr_pio, rd->bind_gcb, rd->regset, 0,
		    PORT_BASE(rd->np), isr_list, NELEM(isr_list),
		    UDI_PIO_LITTLE_ENDIAN, 0, 0);
}

static void
bind_isr_pio(udi_cb_t *gcb, udi_pio_handle_t h)
{
	ahci_rdata_t *rd = gcb->context;

	DPRINTF(("ahci: isr mapped\n"));
	rd->isr = h;
	bind_intr(rd);
}

static void
bind_intr(ahci_rdata_t *rd)
{
	udi_channel_spawn(bind_intr_channel, rd->bind_gcb,
			  rd->bind_gcb->channel, 0, AHCI_OPS_IRQ, rd);
}

static void
bind_intr_channel(udi_cb_t *gcb, udi_channel_t ch)
{
	ahci_rdata_t *rd = gcb->context;

	rd->intr_channel = ch;
	udi_cb_alloc(bind_intr_attach, gcb, AHCI_CB_INTR, gcb->channel);
}

static void
bind_intr_attach(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	ahci_rdata_t *rd = gcb->context;
	udi_intr_attach_cb_t *a = UDI_MCB(new_cb, udi_intr_attach_cb_t);

	a->interrupt_idx = 0;
	a->min_event_pend = 2;
	a->preprocessing_handle = rd->isr;
	udi_intr_attach_req(a);
}

static void
ahci_intr_attach_ack(udi_intr_attach_cb_t *cb, udi_status_t st)
{
	ahci_rdata_t *rd = UDI_GCB(cb)->context;

	udi_cb_free(UDI_GCB(cb));
	if (st != UDI_OK) {
		/* the tick finds every completion: run polled */
		udi_debug_printf("ahci: no interrupt (%d), polling\n", (int)st);
		bind_event_cb(rd->bind_gcb, NULL);
		return;
	}
	rd->intr_attached = TRUE;
	rd->n_intr_event_cb = 0;
	udi_cb_alloc(bind_event_cb, rd->bind_gcb, AHCI_CB_INTR_EVENT,
		     rd->intr_channel);
}

static void
ports_start(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st,
	    udi_ubit16_t res)
{
	ahci_rdata_t *rd = gcb->context;
	udi_ubit8_t i;

	(void)buf; (void)st; (void)res;
	DPRINTF(("ahci: ports start\n"));
	rd->n_init = 1;			/* held until every port started */
	for (i = 0; i < rd->np; i++)
		if (rd->port[i] != NULL) {
			rd->n_init++;
			port_start(rd->port[i]);
		}
	if (--rd->n_init == 0)
		attach_done(rd);
}

/* interrupt event CBs, then GHC.IE and the ports */
static void
bind_event_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	ahci_rdata_t *rd = gcb->context;

	if (new_cb != NULL) {
		udi_intr_event_rdy(UDI_MCB(new_cb, udi_intr_event_cb_t));
		if (++rd->n_intr_event_cb < AHCI_NUM_INTR_EVENT_CBS) {
			udi_cb_alloc(bind_event_cb, gcb, AHCI_CB_INTR_EVENT,
				     rd->intr_channel);
			return;
		}
	}
	rd->gmem[M_OFF / 4] = HBA_GHC;
	rd->gmem[M_MASK / 4] = 0xFFFFFFFFUL;
	rd->gmem[M_SET / 4] = rd->intr_attached ? GHC_IE : 0;
	udi_pio_trans(ports_start, rd->g_gcb, rd->g, 3, NULL, rd->gmem);
}

static void
attach_done(ahci_rdata_t *rd)
{
	ahci_port_t *pt;
	udi_ubit8_t i, n = 0;

	for (i = 0; i < rd->np; i++) {
		pt = rd->port[i];
		if (pt != NULL && pt->dev.present)
			n++;
		if (pt != NULL)
			pt->last_watch = rd->now;
	}
	rd->attached = TRUE;
	udi_debug_printf("ahci: %u device%s, %s, %s\n", (unsigned)n,
			 n == 1 ? "" : "s",
			 rd->intr_attached ? "interrupts" : "polled",
			 rd->host.writable ? "WRITES ALLOWED" :
			 rd->qemu ? "read-only (QEMU disks writable)" :
			 "read-only");
	udi_channel_event_complete(UDI_MCB(rd->active_cb,
				   udi_channel_event_cb_t), UDI_OK);
	rd->active_cb = NULL;
	kick_all(rd);
}

static void
kick_all(ahci_rdata_t *rd)
{
	udi_ubit8_t i;

	for (i = 0; i < rd->np; i++)
		if (rd->port[i] != NULL)
			next_request(rd->port[i]);
}

static void
ahci_bus_unbind_ack(udi_bus_bind_cb_t *cb)
{
	ahci_rdata_t *rd = UDI_GCB(cb)->context;
	udi_mgmt_cb_t *m = rd->dmgmt_cb;

	rd->dmgmt_cb = NULL;
	udi_debug_printf("ahci: unbound\n");
	udi_devmgmt_ack(m, 0, UDI_OK);
}

static void
ahci_intr_detach_ack(udi_intr_detach_cb_t *cb)
{
	ahci_rdata_t *rd = UDI_GCB(cb)->context;

	udi_cb_free(UDI_GCB(cb));
	rd->intr_attached = FALSE;
	udi_bus_unbind_req(UDI_MCB(rd->bind_gcb, udi_bus_bind_cb_t));
}

/* ---- init tables ----------------------------------------------------------- */

static udi_mgmt_ops_t ahci_mgmt_ops = {
	ahci_usage_ind,
	ahci_enumerate_req,
	ahci_devmgmt_req,
	ahci_final_cleanup_req
};

static udi_bus_device_ops_t ahci_bus_dev_ops = {
	ahci_bus_channel_event_ind,
	ahci_bus_bind_ack,
	ahci_bus_unbind_ack,
	ahci_intr_attach_ack,
	ahci_intr_detach_ack
};

static udi_intr_handler_ops_t ahci_intr_ops = {
	ahci_intr_channel_event_ind,
	ahci_intr_event_ind
};

static udi_scsi_hd_ops_t ahci_scsi_ops = {
	ahci_scsi_channel_event_ind,
	ahci_scsi_bind_req,
	ahci_scsi_unbind_req,
	ahci_scsi_io_req,
	ahci_scsi_ctl_req,
	ahci_scsi_event_res
};

static const udi_ubit8_t ahci_flags[8] = { 0 };

static udi_primary_init_t ahci_primary_init = {
	&ahci_mgmt_ops,
	ahci_flags,		/* mgmt op flags */
	0,			/* mgmt scratch */
	AHCI_N_ATTR,		/* enumeration attr list length */
	sizeof (ahci_rdata_t),
	0,			/* child data */
	0			/* per-parent paths */
};

static udi_ops_init_t ahci_ops_init_list[] = {
	{ AHCI_OPS_DEV, AHCI_META_BUS, UDI_BUS_DEVICE_OPS_NUM, 0,
	  (udi_ops_vector_t *)&ahci_bus_dev_ops, ahci_flags },
	{ AHCI_OPS_SCSI, AHCI_META_SCSI, UDI_SCSI_HD_OPS_NUM,
	  sizeof (ahci_child_t), (udi_ops_vector_t *)&ahci_scsi_ops,
	  ahci_flags },
	{ AHCI_OPS_IRQ, AHCI_META_BUS, UDI_BUS_INTR_HANDLER_OPS_NUM, 0,
	  (udi_ops_vector_t *)&ahci_intr_ops, ahci_flags },
	{ 0 }
};

static udi_cb_init_t ahci_cb_init_list[] = {
	{ AHCI_CB_BUS_BIND, AHCI_META_BUS, UDI_BUS_BIND_CB_NUM, 0, 0, NULL },
	{ AHCI_CB_INTR, AHCI_META_BUS, UDI_BUS_INTR_ATTACH_CB_NUM, 0, 0, NULL },
	{ AHCI_CB_INTR_EVENT, AHCI_META_BUS, UDI_BUS_INTR_EVENT_CB_NUM, 0, 0,
	  NULL },
	{ AHCI_CB_INTR_DETACH, AHCI_META_BUS, UDI_BUS_INTR_DETACH_CB_NUM, 0, 0,
	  NULL },
	{ 0 }
};

static udi_gcb_init_t ahci_gcb_init_list[] = {
	{ AHCI_CB_GCB, 0 },
	{ 0 }
};

udi_init_t udi_init_info = {
	&ahci_primary_init,
	NULL,			/* secondary regions */
	ahci_ops_init_list,
	ahci_cb_init_list,
	ahci_gcb_init_list,
	NULL			/* cb_select_list */
};
