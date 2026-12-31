/*
 * drivers/udi_ata/ata.c -- UDI 1.01 IDE host adapter driver: Intel
 * PIIX/ICH IDE functions and the ICH7-M SATA controller in IDE mode
 * (8086:27c4, the EeePC 901's boot SSD), an IDE channel on the ISA bus, and
 * one whose registers are in memory (a platform bus node).  A udi_scsi HD
 * (host adapter) driver: each ATA or ATAPI device found is one SCSI child
 * (bus = channel, target = device 0/1, LUN 0), so the SCSI disk mapper and
 * any other udi_scsi PD work on it unchanged.
 *
 *   ATA disks    SCSI is translated to ATA the way SAT (T10 SCSI/ATA
 *                Translation) describes: INQUIRY and READ CAPACITY from
 *                IDENTIFY DEVICE; READ/WRITE(6/10/12/16) to READ/WRITE DMA
 *                (EXT) or READ/WRITE SECTORS (EXT); SYNCHRONIZE CACHE to
 *                FLUSH CACHE (EXT); VERIFY(10/16) to READ VERIFY SECTORS
 *                (EXT); TEST UNIT READY, REQUEST SENSE, MODE SENSE(6/10)
 *                (caching and control pages), START STOP UNIT, PREVENT
 *                ALLOW MEDIUM REMOVAL and REPORT LUNS answered here.  ATA
 *                errors become fixed-format sense data (error_sense).
 *                LBA48 is used when the device has it and the transfer
 *                needs it (an address or count past the 28-bit limits).
 *   ATAPI        the CDB goes to the device through PACKET (PIO data with
 *                the byte-count protocol); a CHECK CONDITION is followed by
 *                REQUEST SENSE (autosense).
 *
 * Written from the ATA/ATAPI-7 specification (T13 1532D: register
 * protocols, PIO data-in/out, DMA, PACKET, software reset, signatures,
 * IDENTIFY words), SFF-8038i (bus master IDE), the Intel ICH7 datasheet
 * (D31:F2 IDE mode: PCI programming interface, BMIDE registers, PCI
 * interrupt status/disable) and T10 SAT/SPC/SBC for the translation.  The
 * structure follows the split OpenBSD makes between wdc(4)/pciide(4) (the
 * channel engine) and atascsi(4) (the SCSI translation); no code was
 * copied from any other driver.  See PROVENANCE.md.
 *
 * READ-ONLY BY DEFAULT, exactly like udi_umass: on the EeePC 901 this is
 * the boot disk.  Every SCSI command not on the read-only allowlist
 * (cdb_allowed) and every command with an OUT data phase is refused before
 * anything reaches the device, with CHECK CONDITION / DATA PROTECT /
 * WRITE PROTECTED (07/27/00), unless the driver is built with
 * -DATA_ALLOW_WRITES (scratch images only).  The driver itself never
 * issues an ATA command that writes the medium in a read-only build.
 * MODE SENSE reports the WP bit accordingly.
 *
 * Structure (one region)
 *
 *   Register blocks.  Each channel has a command block (8 ports: BAR 0/2,
 *   or 0x1F0/0x170 in legacy mode) and a control block (Alternate Status /
 *   Device Control: BAR 1/3 offset 2, or 0x3F6/0x376); the bus master
 *   registers of both channels are BAR 4 (16 ports).  In legacy mode the
 *   driver still names BARs 0-3: the environment's PCI binding reports the
 *   ISA addresses for them (as Linux does for a legacy-mode IDE function:
 *   BAR 0/2 = 0x1F0/0x170 x 8, BAR 1/3 = 0x3F6/0x376 x 1), so the driver
 *   maps the control port at offset 0 there and at offset 2 in native mode.
 *   A trans list can touch only one register block, so each block has its
 *   own list (cmd_list, ctl_list, bm_list) with entry points (labels 1-7)
 *   for the register sequences, parameters and results in a per-channel
 *   memory block (M_* offsets) that also holds the PIO staging buffer.
 *
 *   ISA and platform bus.  One channel without a bus master, so PIO only.
 *   Register set 0 is the command block, 1 the control block (one register).
 *   A platform node may space the registers of the command block
 *   (plat_reg_shift): the driver then uses a copy of its lists with the
 *   offsets shifted (lists_shift).  Nothing enumerated these devices, so the
 *   bind fails if every register reads as FFh.  A channel without a drive
 *   is bound and has no children.
 *
 *   Engine.  One ATA command per channel at a time (ata_cmd_t): issue,
 *   then a phase (wait for completion, PIO data in/out, PACKET, ATAPI data)
 *   advanced by "service" calls that come from the interrupt event, from
 *   the 2 ms tick (the fallback when no interrupt arrives), or directly
 *   when the device may already be ready.  Inside a trans list, waits for
 *   BSY/DRQ are bounded spins (ATA_POLL reads); a spin that runs out ends
 *   the trans with RC_WAIT and the next service resumes.  A command that
 *   outlives its timeout gets a channel reset (SRST), the devices are set
 *   up again, and the command fails (UDI_STAT_TIMEOUT).
 *
 *   DMA.  Data goes through per-channel bounce pages (ATA_NBB pages of
 *   4 KiB from udi_dma_mem_alloc, one PRD entry each, so no entry crosses
 *   64 KiB) and a PRD page; OUT data is copied in with udi_buf_read, IN
 *   data out with udi_buf_write.  A command moves at most ATA_MAX_SECT
 *   sectors; larger SCSI transfers are split.  PIO uses the staging buffer
 *   (ATA_STAGE bytes) the same way.
 *
 *   Interrupts.  One attachment (interrupt_idx 0).  The preprocessing list
 *   can reach one register block only, so: in legacy mode (edge-triggered
 *   IRQ 14/15) it reads both channels' BMIS, claims on the interrupt bit
 *   and clears it (isr_bm_list); in native mode (level INTx) it claims on
 *   the PCI status Interrupt Status bit and masks the function with the
 *   PCI command Interrupt Disable bit (isr_cfg_list); the region reads the
 *   channels' Status registers (deasserting INTRQ) and unmasks.  A channel
 *   on the ISA or a platform bus has no register that tells whether it
 *   interrupts: the list reads its Status, which ends the interrupt, and
 *   claims it unless the device is busy (isr_cmd_list).  Without
 *   an interrupt the 2 ms tick drives everything.
 *
 *   The tick (rd->now, command deadlines, the interrupt's safety net)
 *   runs only while it has work: until attach, without an interrupt, or
 *   while a channel has a command, a reset or an op in flight, or INTx is
 *   masked.  Idle with interrupts it stops, and cmd_start / reset_start
 *   restart it.  rd->now stands still meanwhile; only differences taken
 *   while it runs are used.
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

#ifdef ATA_DEBUG
#define DPRINTF(x)	udi_debug_printf x
#else
#define DPRINTF(x)	((void)0)
#endif

/* ---- indices (udiprops.txt) ----------------------------------------- */

#define ATA_META_BUS		1
#define ATA_META_SCSI		2

#define ATA_OPS_DEV		1
#define ATA_OPS_SCSI		2
#define ATA_OPS_IRQ		3

#define ATA_CB_BUS_BIND		1
#define ATA_CB_INTR		2
#define ATA_CB_INTR_EVENT	3
#define ATA_CB_GCB		4
#define ATA_CB_INTR_DETACH	5

/* ---- tunables -------------------------------------------------------- */

#define ATA_NCH			2
#define ATA_NDEV		(2 * ATA_NCH)
#define ATA_PAGE		4096
#define ATA_NBB			16		/* bounce pages per channel */
#define ATA_MAX_SECT		128		/* sectors per ATA command */
#define ATA_STAGE		8192		/* PIO staging bytes */
#define ATA_STAGE_SECT		(ATA_STAGE / 512)
#define ATA_QLEN		32		/* SCSI requests per channel */
#define ATA_POLL		200		/* status reads per spin */
#define ATA_TICK_MS		2
#ifndef ATA_MAX_TIMEOUT_MS
#define ATA_MAX_TIMEOUT_MS	30000		/* cap on a PD's timeout */
#endif
#ifndef ATA_DEF_TIMEOUT_MS
#define ATA_DEF_TIMEOUT_MS	10000		/* PD gave none / internal */
#endif
#ifndef ATA_PROBE_TIMEOUT_MS
#define ATA_PROBE_TIMEOUT_MS	3000		/* IDENTIFY at bring-up */
#endif
#ifndef ATA_RESET_MS
#define ATA_RESET_MS		31000		/* ATA-7: BSY after SRST */
#endif
#define ATA_DMA_ERR_MAX		SAT_DMA_ERR_MAX	/* then that device runs PIO */
#define ATA_NUM_INTR_EVENT_CBS	4
#define ATA_N_ATTR		10
#define ATA_MAX_REG_SHIFT	8

/* The vendor ID that the bus bridge gives to ISA devices ("PC"). */
#define ISA_VENDOR		0x5043

/* register sets of an ISA or platform device */
#define REGSET_CMD		0
#define REGSET_CTL		1

/* ---- ATA registers and bits (ATA/ATAPI-7) ----------------------------- */

#define REG_DATA	0
#define REG_ERR		1	/* read: Error, write: Features */
#define REG_CNT		2	/* ATAPI: Interrupt Reason */
#define REG_LBAL	3
#define REG_LBAM	4	/* ATAPI: Byte Count low */
#define REG_LBAH	5	/* ATAPI: Byte Count high */
#define REG_DEV		6
#define REG_STAT	7	/* read: Status, write: Command */

#define DC_NIEN		0x02
#define DC_SRST		0x04

#define IR_COD		0x01
#define IR_IO		0x02

/* bus master IDE (SFF-8038i), per channel at 0 / 8 */
#define BM_CMD		0
#define BM_STS		2
#define BM_PRD		4
#define BMC_START	0x01
#define BMC_READ	0x08	/* bus master writes memory (device to host) */
#define BMS_ACTIVE	0x01
#define BMS_ERR		0x02
#define BMS_INT		0x04
#define BMS_CAP		0x60

/* PCI */
#define PCI_CMD_INTX_DIS	0x0400
#define PCI_STS_INTX		0x0008
#define PROGIF_NATIVE(c)	(0x01 << (2 * (c)))

/* ---- per-channel memory block (trans-list parameters + staging) ------- */

#define M_DEV		0	/* Device register value (ISSUE, TFREAD) */
#define M_FEAT		4
#define M_CNT		8
#define M_LBAL		12
#define M_LBAM		16
#define M_LBAH		20
#define M_HFEAT		24	/* the "previous" (HOB) values, LBA48 */
#define M_HCNT		28
#define M_HLBAL		32
#define M_HLBAM		36
#define M_HLBAH		40
#define M_IS48		44
#define M_CMD		48
#define M_NBLK		52	/* PIO: sectors left in this staging run */
#define M_POS		56	/* PIO / raw: byte offset into this block */
#define M_STAT		60	/* out: last Status */
#define M_ERR		64	/* out: Error */
#define M_OCNT		68	/* out: Sector Count / Interrupt Reason */
#define M_OLBAL		72
#define M_OLBAM		76	/* out: LBA Mid / ATAPI byte count low */
#define M_OLBAH		80	/* out: LBA High / ATAPI byte count high */
#define M_ODEV		84
#define M_SEL		88	/* TFREAD: write M_DEV first */
#define M_DEVCTL	92	/* Device Control value (nIEN) */
#define M_ALT		96
#define M_BMBASE	100	/* 0 or 8 */
#define M_PRD		104	/* PRD table bus address */
#define M_BMDIR		108	/* BMC_READ or 0 */
#define M_BMSTAT	112	/* out: BMIS */
#define M_FORCE		116	/* BM finish: stop even if still active */
#define M_NWORDS	120	/* raw data transfer: 16-bit words */
#define M_RAWDIR	124	/* 0 in, 1 out, 2 drain (in, discard),
				   3 pad (out, zeros) */
#define M_DUMMY		128	/* sink / zero source for drain / pad */
#define M_PKT		132	/* ATAPI packet, 12 bytes */
#define M_STAGE		160	/* PIO staging buffer */
#define M_SIZE		(M_STAGE + ATA_STAGE)

/* trans-list return codes */
#define RC_OK		0
#define RC_WAIT		1	/* BSY (or not yet DRQ): service again */
#define RC_ERR		2	/* ERR or DF in Status */
#define RC_NODRQ	3	/* not busy, no DRQ */
#define RC_DRQ		4	/* ATAPI: DRQ, see M_OCNT / byte count */
#define RC_PHASE	5	/* ATAPI: unexpected interrupt reason */
#define RC_BUSY		6	/* could not select the device */

/* ---- trans lists ---------------------------------------------------------- */

#define B1	UDI_PIO_1BYTE
#define B2	UDI_PIO_2BYTE
#define B4	UDI_PIO_4BYTE
#define R0	UDI_PIO_R0
#define R1	UDI_PIO_R1
#define R2	UDI_PIO_R2
#define R3	UDI_PIO_R3
#define R4	UDI_PIO_R4
#define R5	UDI_PIO_R5
#define R6	UDI_PIO_R6
#define R7	UDI_PIO_R7
#define MINUS(n)	((udi_ubit16_t)(0x10000L - (n)))
#define MOV(rd, rs)	{ UDI_PIO_STORE + UDI_PIO_DIRECT + (rd), B4, (rs) }
#define LDM(ra, rd)	{ UDI_PIO_LOAD + UDI_PIO_MEM + (ra), B4, (rd) }
#define STM(ra, rs)	{ UDI_PIO_STORE + UDI_PIO_MEM + (ra), B4, (rs) }
#define IMM(r, v)	{ UDI_PIO_LOAD_IMM + (r), B2, (v) }
#define ADDI(r, v)	{ UDI_PIO_ADD_IMM + (r), B4, (v) }
#define ANDI(r, v)	{ UDI_PIO_AND_IMM + (r), B4, (v) }
#define ORI(r, v)	{ UDI_PIO_OR_IMM + (r), B4, (v) }
#define LABEL(n)	{ UDI_PIO_LABEL, 0, (n) }
#define BR(n)		{ UDI_PIO_BRANCH, 0, (n) }
#define SKIPNZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_NZ }
#define SKIPZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_Z }
#define ENDI(v)		{ UDI_PIO_END_IMM, B2, (v) }
#define ENDR(r)		{ UDI_PIO_END, B2, (r) }
#define DELAY(us)	{ UDI_PIO_DELAY, 0, (us) }
/* register r := byte register `reg` (zero-extended) */
#define IN1(r, reg)	IMM(r, 0), { UDI_PIO_IN + UDI_PIO_DIRECT + (r), B1, (reg) }
#define OUT1(r, reg)	{ UDI_PIO_OUT + UDI_PIO_DIRECT + (r), B1, (reg) }
/* r := mem[off]; mem[off] := r (R6 is the address register) */
#define LDO(r, off)	IMM(R6, off), LDM(R6, r)
#define STO(off, r)	IMM(R6, off), STM(R6, r)
/* 16-bit data transfers between port R2 and mem at R3, R7 words */
#define REPIN(st)	{ UDI_PIO_REP_IN_IND, B2, \
			  UDI_PIO_REP_ARGS(UDI_PIO_MEM, R3, (st), R2, 0, R7) }
#define REPOUT(st)	{ UDI_PIO_REP_OUT_IND, B2, \
			  UDI_PIO_REP_ARGS(UDI_PIO_MEM, R3, (st), R2, 0, R7) }

/*
 * Command block list (8 byte registers, Data 16 bits).  Entry points:
 *
 *   1 ISSUE    wait until the selected device is !BSY !DRQ, select M_DEV,
 *              wait again, write the (HOB, then current) task file and the
 *              command.  RC_BUSY if a wait runs out.
 *   2 PIO_IN   for each of M_NBLK sectors: wait !BSY; ERR/DF: RC_ERR; no
 *              DRQ: RC_NODRQ; else read 256 words to mem[M_POS].  RC_WAIT
 *              if BSY outlasts the spin (M_POS / M_NBLK say where).
 *   3 PIO_OUT  the same, writing sectors from mem[M_POS].
 *   4 TFREAD   (select M_DEV if M_SEL) read Status (this deasserts INTRQ),
 *              Error and the task file into M_STAT..M_ODEV.
 *   5 PACKET   wait !BSY; ERR: RC_ERR; DRQ with CoD=1 IO=0: write the 12
 *              packet bytes; no DRQ yet: RC_WAIT; wrong phase: RC_PHASE.
 *   6 ASTEP    ATAPI step: Status; BSY: RC_WAIT; interrupt reason and byte
 *              count to M_OCNT, M_OLBAM/H; DRQ: RC_DRQ; else (status phase)
 *              Error to M_ERR and RC_NODRQ.
 *   7 RAW      M_NWORDS data words in (M_RAWDIR 0) or out (1) at M_POS,
 *              drained (2) or padded with zeros (3).
 *
 * Every Status read is of the Status register itself, never Alternate
 * Status: reading it is what deasserts INTRQ (ATA-7 5.14).
 */
static udi_pio_trans_t cmd_list[] = {
	ENDI(RC_OK),

	/* 1: ISSUE */
	LABEL(1),
	IMM(R5, ATA_POLL),
	LABEL(10),
	IN1(R0, REG_STAT),
	MOV(R1, R0), ANDI(R1, ST_BSY | ST_DRQ), SKIPNZ(R1), BR(11),
	ADDI(R5, MINUS(1)), SKIPZ(R5), BR(10),
	STO(M_STAT, R0), ENDI(RC_BUSY),
	LABEL(11),
	LDO(R1, M_DEV), OUT1(R1, REG_DEV),
	DELAY(1),				/* 400 ns after select */
	IMM(R5, ATA_POLL),
	LABEL(12),
	IN1(R0, REG_STAT),
	MOV(R1, R0), ANDI(R1, ST_BSY | ST_DRQ), SKIPNZ(R1), BR(13),
	ADDI(R5, MINUS(1)), SKIPZ(R5), BR(12),
	STO(M_STAT, R0), ENDI(RC_BUSY),
	LABEL(13),
	LDO(R1, M_IS48), SKIPNZ(R1), BR(14),
	LDO(R1, M_HFEAT), OUT1(R1, REG_ERR),
	LDO(R1, M_HCNT), OUT1(R1, REG_CNT),
	LDO(R1, M_HLBAL), OUT1(R1, REG_LBAL),
	LDO(R1, M_HLBAM), OUT1(R1, REG_LBAM),
	LDO(R1, M_HLBAH), OUT1(R1, REG_LBAH),
	LABEL(14),
	LDO(R1, M_FEAT), OUT1(R1, REG_ERR),
	LDO(R1, M_CNT), OUT1(R1, REG_CNT),
	LDO(R1, M_LBAL), OUT1(R1, REG_LBAL),
	LDO(R1, M_LBAM), OUT1(R1, REG_LBAM),
	LDO(R1, M_LBAH), OUT1(R1, REG_LBAH),
	LDO(R1, M_CMD), OUT1(R1, REG_STAT),
	DELAY(1),				/* 400 ns until BSY is valid */
	STO(M_STAT, R0),
	ENDI(RC_OK),

	/* 2: PIO_IN */
	LABEL(2),
	LDO(R3, M_POS), LDO(R4, M_NBLK), IMM(R0, 0),
	LABEL(20),
	SKIPNZ(R4), BR(29),
	IMM(R5, ATA_POLL),
	LABEL(21),
	IN1(R0, REG_STAT),
	MOV(R1, R0), ANDI(R1, ST_BSY), SKIPNZ(R1), BR(22),
	ADDI(R5, MINUS(1)), SKIPZ(R5), BR(21),
	STO(M_POS, R3), STO(M_NBLK, R4), STO(M_STAT, R0), ENDI(RC_WAIT),
	LABEL(22),
	MOV(R1, R0), ANDI(R1, ST_ERR | ST_DF), SKIPZ(R1), BR(27),
	MOV(R1, R0), ANDI(R1, ST_DRQ), SKIPNZ(R1), BR(26),
	IMM(R2, REG_DATA), IMM(R7, 256), REPIN(1),
	DELAY(1),				/* until Status is valid again */
	ADDI(R3, 512), ADDI(R4, MINUS(1)), BR(20),
	LABEL(26),
	STO(M_POS, R3), STO(M_NBLK, R4), STO(M_STAT, R0), ENDI(RC_NODRQ),
	LABEL(27),
	STO(M_POS, R3), STO(M_NBLK, R4), STO(M_STAT, R0), ENDI(RC_ERR),
	LABEL(29),
	STO(M_POS, R3), STO(M_NBLK, R4), STO(M_STAT, R0), ENDI(RC_OK),

	/* 3: PIO_OUT */
	LABEL(3),
	LDO(R3, M_POS), LDO(R4, M_NBLK), IMM(R0, 0),
	LABEL(30),
	SKIPNZ(R4), BR(39),
	IMM(R5, ATA_POLL),
	LABEL(31),
	IN1(R0, REG_STAT),
	MOV(R1, R0), ANDI(R1, ST_BSY), SKIPNZ(R1), BR(32),
	ADDI(R5, MINUS(1)), SKIPZ(R5), BR(31),
	STO(M_POS, R3), STO(M_NBLK, R4), STO(M_STAT, R0), ENDI(RC_WAIT),
	LABEL(32),
	MOV(R1, R0), ANDI(R1, ST_ERR | ST_DF), SKIPZ(R1), BR(37),
	MOV(R1, R0), ANDI(R1, ST_DRQ), SKIPNZ(R1), BR(36),
	IMM(R2, REG_DATA), IMM(R7, 256), REPOUT(1),
	DELAY(1),
	ADDI(R3, 512), ADDI(R4, MINUS(1)), BR(30),
	LABEL(36),
	STO(M_POS, R3), STO(M_NBLK, R4), STO(M_STAT, R0), ENDI(RC_NODRQ),
	LABEL(37),
	STO(M_POS, R3), STO(M_NBLK, R4), STO(M_STAT, R0), ENDI(RC_ERR),
	LABEL(39),
	STO(M_POS, R3), STO(M_NBLK, R4), STO(M_STAT, R0), ENDI(RC_OK),

	/* 4: TFREAD */
	LABEL(4),
	LDO(R1, M_SEL), SKIPNZ(R1), BR(40),
	LDO(R1, M_DEV), OUT1(R1, REG_DEV), DELAY(1),
	LABEL(40),
	IN1(R0, REG_STAT), STO(M_STAT, R0),
	IN1(R1, REG_ERR), STO(M_ERR, R1),
	IN1(R1, REG_CNT), STO(M_OCNT, R1),
	IN1(R1, REG_LBAL), STO(M_OLBAL, R1),
	IN1(R1, REG_LBAM), STO(M_OLBAM, R1),
	IN1(R1, REG_LBAH), STO(M_OLBAH, R1),
	IN1(R1, REG_DEV), STO(M_ODEV, R1),
	ENDI(RC_OK),

	/* 5: PACKET */
	LABEL(5),
	IMM(R5, ATA_POLL),
	LABEL(50),
	IN1(R0, REG_STAT),
	MOV(R1, R0), ANDI(R1, ST_BSY), SKIPNZ(R1), BR(51),
	ADDI(R5, MINUS(1)), SKIPZ(R5), BR(50),
	STO(M_STAT, R0), ENDI(RC_WAIT),
	LABEL(51),
	STO(M_STAT, R0),
	MOV(R1, R0), ANDI(R1, ST_ERR | ST_DF), SKIPZ(R1), ENDI(RC_ERR),
	MOV(R1, R0), ANDI(R1, ST_DRQ), SKIPNZ(R1), ENDI(RC_WAIT),
	IN1(R1, REG_CNT), ANDI(R1, IR_COD | IR_IO), ADDI(R1, MINUS(IR_COD)),
	SKIPZ(R1), ENDI(RC_PHASE),
	IMM(R3, M_PKT), IMM(R2, REG_DATA), IMM(R7, 6), REPOUT(1),
	DELAY(1),				/* 400 ns until BSY is valid */
	ENDI(RC_OK),

	/* 6: ASTEP */
	LABEL(6),
	IN1(R0, REG_STAT), STO(M_STAT, R0),
	MOV(R1, R0), ANDI(R1, ST_BSY), SKIPZ(R1), ENDI(RC_WAIT),
	IN1(R1, REG_CNT), STO(M_OCNT, R1),
	IN1(R1, REG_LBAM), STO(M_OLBAM, R1),
	IN1(R1, REG_LBAH), STO(M_OLBAH, R1),
	MOV(R1, R0), ANDI(R1, ST_DRQ), SKIPZ(R1), ENDI(RC_DRQ),
	IN1(R1, REG_ERR), STO(M_ERR, R1),
	ENDI(RC_NODRQ),

	/* 7: RAW */
	LABEL(7),
	LDO(R3, M_POS), LDO(R7, M_NWORDS), IMM(R2, REG_DATA),
	LDO(R1, M_RAWDIR),
	SKIPNZ(R1), BR(70),
	ADDI(R1, MINUS(1)), SKIPNZ(R1), BR(71),
	ADDI(R1, MINUS(1)), SKIPNZ(R1), BR(72),
	IMM(R3, M_DUMMY), REPOUT(0), BR(73),		/* 3: pad */
	LABEL(70), REPIN(1), BR(73),
	LABEL(71), REPOUT(1), BR(73),
	LABEL(72), IMM(R3, M_DUMMY), REPIN(0),		/* 2: drain */
	LABEL(73), DELAY(1), ENDI(RC_OK)	/* until Status is valid again */
};

/*
 * Control block list (1 byte: Alternate Status / Device Control).
 *   1 write M_DEVCTL (an SRST pulse is two of these, a 1 ms timer apart);
 *   3 Alternate Status to M_ALT.
 */
static udi_pio_trans_t ctl_list[] = {
	ENDI(RC_OK),
	LABEL(1),
	LDO(R1, M_DEVCTL), OUT1(R1, 0), ENDI(RC_OK),
	LABEL(3),
	IN1(R0, 0), STO(M_ALT, R0), ENDI(RC_OK)
};

/*
 * Bus master list (BAR 4, both channels; R7 = channel base 0 / 8).
 *   1 SETUP   stop, clear interrupt + error, PRD pointer := M_PRD.
 *   2 START   BMIC := M_BMDIR | START.
 *   3 FINISH  BMIS to M_BMSTAT; if only ACTIVE is set (the transfer is
 *             still running) and not M_FORCE: RC_WAIT; else stop and
 *             clear interrupt + error.
 */
static udi_pio_trans_t bm_list[] = {
	ENDI(RC_OK),
	LABEL(1),
	LDO(R7, M_BMBASE),
	IMM(R1, 0), { UDI_PIO_OUT_IND + R1, B1, R7 },
	MOV(R2, R7), ADDI(R2, BM_STS),
	IMM(R0, 0), { UDI_PIO_IN_IND + R0, B1, R2 },
	MOV(R1, R0), ANDI(R1, BMS_CAP), ORI(R1, BMS_INT | BMS_ERR),
	{ UDI_PIO_OUT_IND + R1, B1, R2 },
	MOV(R2, R7), ADDI(R2, BM_PRD),
	LDO(R1, M_PRD), { UDI_PIO_OUT_IND + R1, B4, R2 },
	ENDI(RC_OK),
	LABEL(2),
	LDO(R7, M_BMBASE),
	LDO(R1, M_BMDIR), ORI(R1, BMC_START),
	{ UDI_PIO_OUT_IND + R1, B1, R7 },
	ENDI(RC_OK),
	LABEL(3),
	LDO(R7, M_BMBASE),
	MOV(R2, R7), ADDI(R2, BM_STS),
	IMM(R0, 0), { UDI_PIO_IN_IND + R0, B1, R2 },
	STO(M_BMSTAT, R0),
	LDO(R1, M_FORCE), SKIPZ(R1), BR(30),
	MOV(R1, R0), ANDI(R1, BMS_ACTIVE | BMS_ERR | BMS_INT),
	ADDI(R1, MINUS(BMS_ACTIVE)), SKIPNZ(R1), ENDI(RC_WAIT),
	LABEL(30),
	IMM(R1, 0), { UDI_PIO_OUT_IND + R1, B1, R7 },
	MOV(R1, R0), ANDI(R1, BMS_CAP), ORI(R1, BMS_INT | BMS_ERR),
	{ UDI_PIO_OUT_IND + R1, B1, R2 },
	ENDI(RC_OK)
};

/*
 * Interrupt preprocessing, legacy mode (BAR 4).  Label 0 arms (no event).
 * Labels 1-3: read both BMIS; neither has the interrupt bit: UNCLAIMED.
 * Else write the interrupt bits back (W1C; error and capability bits are
 * left alone) and return (BMIS0 & 7) | (BMIS1 & 7) << 4 | 0x100.
 */
#define ISR_LEGACY	0x0100
#define ISR_NATIVE	0x0200

static udi_pio_trans_t isr_bm_list[] = {
	IMM(R0, UDI_INTR_NO_EVENT), IMM(R1, 0),
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 },
	ENDI(0),
	LABEL(1), LABEL(2), LABEL(3),
	IN1(R0, BM_STS), IN1(R1, 8 + BM_STS),
	MOV(R2, R0), { UDI_PIO_OR + R2, B4, R1 }, ANDI(R2, BMS_INT),
	SKIPNZ(R2), BR(9),
	MOV(R2, R0), ANDI(R2, BMS_CAP | BMS_INT), OUT1(R2, BM_STS),
	MOV(R2, R1), ANDI(R2, BMS_CAP | BMS_INT), OUT1(R2, 8 + BM_STS),
	ANDI(R0, 7), ANDI(R1, 7), { UDI_PIO_SHIFT_LEFT + R1, B4, 4 },
	{ UDI_PIO_OR + R0, B4, R1 }, ORI(R0, ISR_LEGACY),
	ENDR(R0),
	LABEL(9),
	IMM(R0, UDI_INTR_UNCLAIMED), IMM(R1, 0),
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 },
	ENDI(0)
};

/*
 * Interrupt preprocessing, native mode (PCI configuration space).
 * Already masked (Interrupt Disable set): UNCLAIMED.  Interrupt Status
 * clear: UNCLAIMED.  Else set Interrupt Disable (INTx deasserts) and
 * return ISR_NATIVE; the region unmasks after reading the Status
 * registers (cfg_list 1).
 */
static udi_pio_trans_t isr_cfg_list[] = {
	IMM(R0, UDI_INTR_NO_EVENT), IMM(R1, 0),
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 },
	ENDI(0),
	LABEL(1), LABEL(2), LABEL(3),
	IMM(R0, 0), { UDI_PIO_IN + UDI_PIO_DIRECT + R0, B2, 0x04 },
	MOV(R1, R0), ANDI(R1, PCI_CMD_INTX_DIS), SKIPZ(R1), BR(9),
	IMM(R2, 0), { UDI_PIO_IN + UDI_PIO_DIRECT + R2, B2, 0x06 },
	ANDI(R2, PCI_STS_INTX), SKIPNZ(R2), BR(9),
	ORI(R0, PCI_CMD_INTX_DIS),
	{ UDI_PIO_OUT + UDI_PIO_DIRECT + R0, B2, 0x04 },
	ENDI(ISR_NATIVE),
	LABEL(9),
	IMM(R0, UDI_INTR_UNCLAIMED), IMM(R1, 0),
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 },
	ENDI(0)
};

/*
 * Interrupt preprocessing without a bus master (command block of the only
 * channel).  A busy device asserts no interrupt, and FFh means that there is
 * none.
 */
#define ISR_STATUS	0x0400

static udi_pio_trans_t isr_cmd_list[] = {
	IMM(R0, UDI_INTR_NO_EVENT), IMM(R1, 0),
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 },
	ENDI(0),
	LABEL(1), LABEL(2), LABEL(3),
	IN1(R0, REG_STAT),
	ANDI(R0, ST_BSY), SKIPZ(R0), BR(9),
	ENDI(ISR_STATUS),
	LABEL(9),
	IMM(R0, UDI_INTR_UNCLAIMED), IMM(R1, 0),
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 },
	ENDI(0)
};

/*
 * PCI configuration space list (region use; mem is rd->cfgmem):
 *   1 clear Interrupt Disable;  2 read ID, class, BAR 4, subsystem.
 */
#define CM_ID		0
#define CM_CLASS	4
#define CM_BAR4		8
#define CM_SUB		12
#define CM_SIZE		16

static udi_pio_trans_t cfg_list[] = {
	ENDI(RC_OK),
	LABEL(1),
	IMM(R0, 0), { UDI_PIO_IN + UDI_PIO_DIRECT + R0, B2, 0x04 },
	ANDI(R0, 0xFFFF & ~PCI_CMD_INTX_DIS),
	{ UDI_PIO_OUT + UDI_PIO_DIRECT + R0, B2, 0x04 },
	ENDI(RC_OK),
	LABEL(2),
	{ UDI_PIO_IN + UDI_PIO_DIRECT + R0, B4, 0x00 }, STO(CM_ID, R0),
	{ UDI_PIO_IN + UDI_PIO_DIRECT + R0, B4, 0x08 }, STO(CM_CLASS, R0),
	{ UDI_PIO_IN + UDI_PIO_DIRECT + R0, B4, 0x20 }, STO(CM_BAR4, R0),
	{ UDI_PIO_IN + UDI_PIO_DIRECT + R0, B4, 0x2C }, STO(CM_SUB, R0),
	ENDI(RC_OK)
};

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))

/* udi_pio_trans_t is const: a copy of cmd_list, then of isr_cmd_list */
typedef struct {
	udi_ubit8_t	pio_op;
	udi_ubit8_t	tran_size;
	udi_ubit16_t	operand;
} ata_trans_t;
#define ATA_LISTS_SIZE \
	((NELEM(cmd_list) + NELEM(isr_cmd_list)) * sizeof (ata_trans_t))

/* ---- state -------------------------------------------------------------- */

struct ata_rdata;
struct ata_chan;

/* device kinds, protocols, results, commands: drivers/common/sat */
#define K_NONE		SAT_K_NONE
#define K_ATA		SAT_K_ATA
#define K_ATAPI		SAT_K_ATAPI

#define P_NODATA	SAT_P_NODATA
#define P_PIO_IN	SAT_P_PIO_IN
#define P_PIO_OUT	SAT_P_PIO_OUT
#define P_DMA_IN	SAT_P_DMA_IN
#define P_DMA_OUT	SAT_P_DMA_OUT
#define P_PACKET	SAT_P_PACKET

#define A_OK		SAT_A_OK
#define A_ERR		SAT_A_ERR	/* Status ERR/DF: c.status, c.error */
#define A_TIMEOUT	SAT_A_TIMEOUT	/* reset done */
#define A_DMAERR	SAT_A_DMAERR	/* bus master error */
#define A_HWERR		SAT_A_HWERR	/* protocol trouble (phase, no DRQ) */

typedef sat_dev_t ata_dev_t;
typedef sat_cmd_t ata_cmd_t;
typedef sat_done_t ata_done_t;

/* channel phases */
#define PH_IDLE		0
#define PH_WAIT		1	/* until !BSY !DRQ (non-data, DMA, PIO out
				   after the last sector) */
#define PH_PIO_IN	2
#define PH_PIO_OUT	3
#define PH_PACKET	4
#define PH_ATAPI	5
#define PH_RESET	6
#define PH_PROBE	7

typedef struct {
	void		*va;
	udi_ubit32_t	bus;
	udi_dma_handle_t dmah;
} ata_page_t;

/* child channel context: starts like udi_child_chan_context_t */
typedef struct {
	struct ata_rdata *rd;
	udi_ubit32_t	child_ID;	/* channel * 2 + device */
} ata_child_t;

typedef struct ata_chan {
	struct ata_rdata *rd;
	udi_ubit8_t	n;
	udi_boolean_t	native;
	udi_pio_handle_t cmd, ctl;
	udi_ubit32_t	*mem;		/* M_* block, M_SIZE bytes */
	udi_cb_t	*gcb;		/* trans, copies, waits of this channel */
	ata_page_t	prd;
	ata_page_t	bb[ATA_NBB];

	/* engine */
	udi_ubit8_t	ph;
	udi_boolean_t	busy;		/* a trans, copy or wait in flight */
	udi_boolean_t	kick;		/* service once the op is over */
	udi_boolean_t	bm_int;		/* the ISR consumed our BMIS int */
	void		(*next)(struct ata_chan *, udi_status_t, udi_ubit16_t);
	sat_req_t	rq;		/* SCSI request + its current ATA command */
	udi_boolean_t	have_cmd;
	udi_boolean_t	timed;
	udi_ubit32_t	deadline;	/* rd->now, ms */
	udi_ubit32_t	step_pos;	/* PIO: sectors staged / copy index */
	udi_ubit32_t	run;		/* PIO: sectors in this staging run */
	udi_ubit32_t	cp_i, cp_n;	/* DMA IN: page copy progress */
	udi_ubit8_t	waits;		/* services that found nothing */
	udi_ubit8_t	devctl;

	/* reset */
	udi_ubit8_t	rs_step;
	udi_ubit8_t	rs_drv;
	udi_ubit32_t	rs_deadline;
	ata_cmd_t	rs_saved;	/* the command that timed out */
	int		rs_failed;	/* its result, 0: none */
	udi_boolean_t	in_reset;
	udi_ubit8_t	rs_setup;	/* re-init: next device to set up */
	unsigned	n_resets;

	/* SCSI requests */
	udi_scsi_io_cb_t *queue[ATA_QLEN];
	udi_ubit8_t	q_head, q_len;

	/* probe */
	udi_ubit8_t	pb_step, pb_drv;
	udi_ubit8_t	pb_sig[ATA_NCH][6];	/* status + 5 task file regs */
	udi_ubit8_t	idbuf[512];
} ata_chan_t;

/* what the parent is */
#define BUS_PCI		0
#define BUS_ISA		1
#define BUS_PLATFORM	2

typedef struct ata_rdata {
	udi_init_context_t init_context;
	udi_ubit8_t	bus;		/* BUS_* */
	udi_ubit8_t	n_ch;		/* channels: 2 on PCI, else 1 */
	udi_ubit32_t	reg_shift;	/* platform: register N at N << shift */
	udi_ubit32_t	n_reg, reg_size; /* its register sets, size of set 0 */
	ata_trans_t	*lists;		/* shifted lists, or NULL */
	udi_ubit8_t	attr[64];	/* udi_instance_attr_get buffer */
	udi_cb_t	*bind_gcb;	/* parent bind flow */
	udi_cb_t	*active_cb;	/* parent channel event (BOUND) */
	udi_dma_constraints_t constraints;
	udi_buf_path_t	buf_path;
	udi_pio_handle_t bm, isr, cfg;
	udi_boolean_t	have_bm, native_isr;
	udi_ubit32_t	*cfgmem;
	udi_cb_t	*cfg_gcb;
	udi_boolean_t	cfg_busy;
	udi_boolean_t	masked;		/* native: INTx disabled by the ISR */
	udi_channel_t	intr_channel;
	udi_boolean_t	intr_attached;
	udi_index_t	n_intr_event_cb;
	udi_index_t	init_i, init_j;
	udi_cb_t	*tick_gcb;
	udi_boolean_t	ticking;
	udi_ubit32_t	now;		/* ms */
	udi_ubit8_t	progif;
	udi_ubit32_t	pci_id;
	ata_chan_t	*ch[ATA_NCH];
	ata_dev_t	dev[ATA_NDEV];
	sat_host_t	host;		/* the SCSI translation (sat.c) */
	udi_boolean_t	attached;	/* probe finished */
	udi_ubit8_t	probe_ch;
	udi_scsi_bind_cb_t *unbind_wait[ATA_NDEV];
	udi_mgmt_cb_t	*dmgmt_cb;	/* UNBIND waiting for the flush */
	udi_ubit8_t	fl_dev;
	udi_ubit8_t	ub_ch;		/* then: next channel to silence */
	udi_enumerate_cb_t *enum_new;
	udi_ubit8_t	enum_pos;
} ata_rdata_t;

static void svc(ata_chan_t *ch);
static void cmd_start(ata_chan_t *ch);
static void cmd_end(ata_chan_t *ch, int result);
static void next_request(ata_chan_t *ch);
static void reset_start(ata_chan_t *ch);
static void probe_step(ata_chan_t *ch);
static void attach_done(ata_rdata_t *rd);
static void unmask_check(ata_rdata_t *rd);
static void unbind_flush(ata_rdata_t *rd);
static void unbind_quiet(ata_rdata_t *rd);
static void tick_run(ata_rdata_t *rd);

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
mword(ata_chan_t *ch, udi_ubit32_t off)
{
	return ch->mem[off / 4];
}

static void
mset(ata_chan_t *ch, udi_ubit32_t off, udi_ubit32_t v)
{
	ch->mem[off / 4] = v;
}

static udi_ubit8_t *
stage(ata_chan_t *ch)
{
	return (udi_ubit8_t *)ch->mem + M_STAGE;
}

/*
 * The data register is little-endian, so a list leaves each word in the
 * CPU's order.  Turn n words into the bytes of the device, and back.
 */
static void
from_words(udi_ubit8_t *p, udi_ubit32_t n)
{
	udi_ubit16_t w;

	for (; n > 0; n--, p += 2) {
		udi_memcpy(&w, p, 2);
		p[0] = (udi_ubit8_t)w;
		p[1] = (udi_ubit8_t)(w >> 8);
	}
}

static void
to_words(udi_ubit8_t *p, udi_ubit32_t n)
{
	udi_ubit16_t w;

	for (; n > 0; n--, p += 2) {
		w = (udi_ubit16_t)(p[0] | (p[1] << 8));
		udi_memcpy(p, &w, 2);
	}
}

static ata_dev_t *
cdev(ata_chan_t *ch)
{
	return &ch->rd->dev[ch->n * 2 + ch->rq.c.drv];
}

static udi_ubit8_t
dev_sel(udi_ubit8_t drv)
{
	return (udi_ubit8_t)(0xA0 | (drv << 4));
}

/* ---- running trans lists ---------------------------------------------------- */

typedef void ata_step_t(ata_chan_t *ch, udi_status_t st, udi_ubit16_t rc);

static void
ch_trans_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st,
	      udi_ubit16_t result)
{
	ata_chan_t *ch = gcb->context;
	ata_step_t *fn = ch->next;

	(void)buf;
	ch->busy = FALSE;
	ch->next = NULL;
	fn(ch, st, result);
	if (!ch->busy && ch->kick) {
		ch->kick = FALSE;
		svc(ch);
	}
	unmask_check(ch->rd);
}

static void
ch_run(ata_chan_t *ch, udi_pio_handle_t h, udi_index_t label, ata_step_t *fn)
{
	udi_assert(!ch->busy);
	ch->busy = TRUE;
	ch->next = fn;
	udi_pio_trans(ch_trans_done, ch->gcb, h, label, NULL, ch->mem);
}

static void
ch_wait_done(udi_cb_t *gcb)
{
	ata_chan_t *ch = gcb->context;
	ata_step_t *fn = ch->next;

	ch->busy = FALSE;
	ch->next = NULL;
	fn(ch, UDI_OK, 0);
	if (!ch->busy && ch->kick) {
		ch->kick = FALSE;
		svc(ch);
	}
	unmask_check(ch->rd);
}

/* sleep ms, then fn(ch, UDI_OK, 0) */
static void
ch_sleep(ata_chan_t *ch, udi_ubit32_t ms, ata_step_t *fn)
{
	udi_time_t t;

	udi_assert(!ch->busy);
	ch->busy = TRUE;
	ch->next = fn;
	t.seconds = ms / 1000;
	t.nanoseconds = (ms % 1000) * 1000000UL;
	udi_timer_start(ch_wait_done, ch->gcb, t);
}

/* ---- data movement between the command's buffer and staging / bounce ----- */

/* OUT data: bytes [off, off+n) of the command's data into dst */
static void
data_get(ata_chan_t *ch, udi_ubit32_t off, udi_ubit32_t n, void *dst)
{
	sat_data_get(&ch->rq.c, off, n, dst);
}

static void
put_done(udi_cb_t *gcb, udi_buf_t *new_buf)
{
	ata_chan_t *ch = gcb->context;

	ch->rq.c.io->data_buf = new_buf;
	ch_wait_done(gcb);
}

/*
 * IN data: n bytes from src to [off, off+n) of the command's data (clipped
 * to the buffer); then fn(ch, UDI_OK, 0).  Asynchronous for a udi_buf.
 */
static void
data_put(ata_chan_t *ch, udi_ubit32_t off, const void *src, udi_ubit32_t n,
	 ata_step_t *fn)
{
	ata_cmd_t *c = &ch->rq.c;
	udi_buf_t *b;
	udi_ubit32_t room = 0;

	if (c->io != NULL && (b = c->io->data_buf) != NULL) {
		if (b->buf_size > c->boff + off)
			room = (udi_ubit32_t)b->buf_size - (c->boff + off);
		if (room > n)
			room = n;
		if (room > 0) {
			udi_assert(!ch->busy);
			ch->busy = TRUE;
			ch->next = fn;
			udi_buf_write(put_done, ch->gcb, src, room, b,
				      c->boff + off, room, ch->rd->buf_path);
			return;
		}
	} else if (c->io == NULL && c->kbuf != NULL) {
		if (off < c->nbytes) {
			room = c->nbytes - off;
			if (room > n)
				room = n;
			udi_memcpy(c->kbuf + off, src, room);
		}
	}
	fn(ch, UDI_OK, 0);
}

/* ---- the command engine --------------------------------------------------- */

/* an internal command for device drv (the request's device is kept) */
static void
cmd_init(ata_chan_t *ch, udi_ubit8_t drv, udi_ubit8_t proto,
	 udi_ubit8_t cmd, ata_done_t *done)
{
	sat_cmd_init(&ch->rq, proto, cmd, done);
	ch->rq.c.drv = drv;
	ch->rq.c.timeout_ms = ATA_DEF_TIMEOUT_MS;
}

static void
tf_save(ata_chan_t *ch)
{
	ata_cmd_t *c = &ch->rq.c;

	c->status = (udi_ubit8_t)mword(ch, M_STAT);
	c->error = (udi_ubit8_t)mword(ch, M_ERR);
	c->tf[0] = (udi_ubit8_t)mword(ch, M_OCNT);
	c->tf[1] = (udi_ubit8_t)mword(ch, M_OLBAL);
	c->tf[2] = (udi_ubit8_t)mword(ch, M_OLBAM);
	c->tf[3] = (udi_ubit8_t)mword(ch, M_OLBAH);
	c->tf[4] = (udi_ubit8_t)mword(ch, M_ODEV);
}

static void
cmd_end(ata_chan_t *ch, int result)
{
	ata_done_t *fn = ch->rq.c.done;

	ch->ph = PH_IDLE;
	ch->timed = FALSE;
	ch->have_cmd = FALSE;
	if ((result == A_HWERR || result == A_DMAERR) && !ch->in_reset) {
		/* the device's state is unknown: reset, then report */
		ch->have_cmd = TRUE;
		reset_start(ch);
		ch->rs_failed = result;
		return;
	}
	fn(&ch->rq, result);
}

/* -- DMA -- */

static void dma_copy_next(ata_chan_t *ch, udi_status_t st, udi_ubit16_t rc);

static void
dma_finish(ata_chan_t *ch, udi_status_t st, udi_ubit16_t rc)
{
	ata_cmd_t *c = &ch->rq.c;

	if (st != UDI_OK) {
		cmd_end(ch, A_HWERR);
		return;
	}
	if (rc == RC_WAIT) {
		/* device done, engine still active: FIFO; look again */
		ch->waits++;
		return;
	}
	c->bmis = (udi_ubit8_t)mword(ch, M_BMSTAT);
	if (c->status & (ST_ERR | ST_DF)) {
		cmd_end(ch, A_ERR);
		return;
	}
	if (c->bmis & BMS_ERR) {
		cdev(ch)->dma_errs++;
		udi_debug_printf("ata%d.%d: bus master error (BMIS 0x%02x)\n",
				 ch->n, c->drv, c->bmis);
		cmd_end(ch, A_DMAERR);
		return;
	}
	if (c->proto == P_DMA_IN) {
		ch->cp_i = 0;
		ch->cp_n = (c->nbytes + ATA_PAGE - 1) / ATA_PAGE;
		dma_copy_next(ch, UDI_OK, 0);
		return;
	}
	c->moved = c->nbytes;
	cmd_end(ch, A_OK);
}

static void
dma_copy_next(ata_chan_t *ch, udi_status_t st, udi_ubit16_t rc)
{
	ata_cmd_t *c = &ch->rq.c;
	udi_ubit32_t i, n;

	(void)st; (void)rc;
	if (ch->cp_i < ch->cp_n) {
		i = ch->cp_i++;
		n = c->nbytes - i * ATA_PAGE;
		if (n > ATA_PAGE)
			n = ATA_PAGE;
		data_put(ch, i * ATA_PAGE, ch->bb[i].va, n, dma_copy_next);
		return;
	}
	c->moved = c->nbytes;
	cmd_end(ch, A_OK);
}

static void
dma_started(ata_chan_t *ch, udi_status_t st, udi_ubit16_t rc)
{
	(void)rc;
	if (st != UDI_OK) {
		cmd_end(ch, A_HWERR);
		return;
	}
	ch->ph = PH_WAIT;
}

static void
dma_issued(ata_chan_t *ch, udi_status_t st, udi_ubit16_t rc)
{
	if (st != UDI_OK || rc != RC_OK) {
		/* BSY/DRQ stuck before the command: as a timeout */
		reset_start(ch);
		return;
	}
	ch_run(ch, ch->rd->bm, 2, dma_started);
}

static void
dma_ready(ata_chan_t *ch, udi_status_t st, udi_ubit16_t rc)
{
	(void)rc;
	if (st != UDI_OK) {
		cmd_end(ch, A_HWERR);
		return;
	}
	ch_run(ch, ch->cmd, 1, dma_issued);
}

/* PRD table for c->nbytes over the bounce pages; OUT data copied in */
static void
dma_prepare(ata_chan_t *ch)
{
	ata_cmd_t *c = &ch->rq.c;
	udi_ubit8_t *prd = ch->prd.va;
	udi_ubit32_t left = c->nbytes, n, i;

	udi_assert(left > 0 && left <= ATA_NBB * ATA_PAGE);
	for (i = 0; left > 0; i++) {
		n = left > ATA_PAGE ? ATA_PAGE : left;
		if (c->proto == P_DMA_OUT) {
			data_get(ch, i * ATA_PAGE, n, ch->bb[i].va);
			udi_dma_mem_barrier(ch->bb[i].dmah);
		}
		put_le32(prd + 8 * i, ch->bb[i].bus);
		put_le32(prd + 8 * i + 4, (n & 0xFFFF) |
			 (left == n ? 0x80000000UL : 0));
		left -= n;
	}
	udi_dma_mem_barrier(ch->prd.dmah);
	mset(ch, M_BMBASE, 8 * ch->n);
	mset(ch, M_PRD, ch->prd.bus);
	mset(ch, M_BMDIR, c->proto == P_DMA_IN ? BMC_READ : 0);
	mset(ch, M_FORCE, 0);
}

/* -- PIO -- */

static void
pio_run_setup(ata_chan_t *ch)
{
	ata_cmd_t *c = &ch->rq.c;
	udi_ubit32_t left = c->nsect - c->moved / 512;

	ch->run = left > ATA_STAGE_SECT ? ATA_STAGE_SECT : left;
	mset(ch, M_POS, M_STAGE);
	mset(ch, M_NBLK, ch->run);
	if (c->proto == P_PIO_OUT) {
		data_get(ch, c->moved, ch->run * 512, stage(ch));
		to_words(stage(ch), ch->run * 256);
	}
}

static void
pio_in_copied(ata_chan_t *ch, udi_status_t st, udi_ubit16_t rc)
{
	ata_cmd_t *c = &ch->rq.c;

	(void)st; (void)rc;
	c->moved += ch->run * 512;
	if (c->moved < c->nsect * 512) {
		pio_run_setup(ch);
		svc(ch);
		return;
	}
	ch->ph = PH_WAIT;	/* ending status: !BSY !DRQ, no interrupt */
	svc(ch);
}

static void
pio_in_step(ata_chan_t *ch, udi_status_t st, udi_ubit16_t rc)
{
	ata_cmd_t *c = &ch->rq.c;

	if (st != UDI_OK) {
		cmd_end(ch, A_HWERR);
		return;
	}
	switch (rc) {
	case RC_WAIT:
		return;
	case RC_OK:
		from_words(stage(ch), ch->run * 256);
		data_put(ch, c->moved, stage(ch), ch->run * 512, pio_in_copied);
		return;
	case RC_ERR:
		ch->ph = PH_WAIT;	/* read Error, end with A_ERR */
		svc(ch);
		return;
	default:			/* !BSY, !DRQ, no ERR: short */
		cmd_end(ch, A_HWERR);
		return;
	}
}

static void
pio_out_step(ata_chan_t *ch, udi_status_t st, udi_ubit16_t rc)
{
	ata_cmd_t *c = &ch->rq.c;

	if (st != UDI_OK) {
		cmd_end(ch, A_HWERR);
		return;
	}
	switch (rc) {
	case RC_WAIT:
		return;
	case RC_OK:
		c->moved += ch->run * 512;
		if (c->moved < c->nsect * 512) {
			pio_run_setup(ch);
			svc(ch);
			return;
		}
		ch->ph = PH_WAIT;	/* completion interrupt follows */
		return;
	case RC_ERR:
		ch->ph = PH_WAIT;
		svc(ch);
		return;
	default:
		cmd_end(ch, A_HWERR);
		return;
	}
}

/* -- ATAPI -- */

static void atapi_step(ata_chan_t *ch, udi_status_t st, udi_ubit16_t rc);

static void
atapi_data_done(ata_chan_t *ch, udi_status_t st, udi_ubit16_t rc)
{
	(void)st; (void)rc;
	ch->rq.c.moved += ch->run;
	ch->ph = PH_ATAPI;	/* the device moves on; INTRQ follows */
}

static void
atapi_drain(ata_chan_t *ch, udi_status_t st, udi_ubit16_t rc)
{
	(void)rc;
	if (st != UDI_OK) {
		cmd_end(ch, A_HWERR);
		return;
	}
	if (ch->step_pos > 0) {
		/* the device sent more than the stage holds: drain / pad */
		mset(ch, M_NWORDS, ch->step_pos);
		mset(ch, M_RAWDIR, mword(ch, M_RAWDIR) == 0 ? 2 : 3);
		ch->step_pos = 0;
		ch_run(ch, ch->cmd, 7, atapi_drain);
		return;
	}
	if (mword(ch, M_RAWDIR) == 0 || mword(ch, M_RAWDIR) == 2) {
		udi_ubit32_t n = ch->run;

		if (n > ATA_STAGE)
			n = ATA_STAGE;
		from_words(stage(ch), (n + 1) / 2);
		data_put(ch, ch->rq.c.moved, stage(ch), n, atapi_data_done);
		return;
	}
	atapi_data_done(ch, UDI_OK, 0);
}

static void
atapi_step(ata_chan_t *ch, udi_status_t st, udi_ubit16_t rc)
{
	ata_cmd_t *c = &ch->rq.c;
	udi_ubit32_t bc, words, w1;
	udi_ubit8_t ir;

	if (st != UDI_OK) {
		cmd_end(ch, A_HWERR);
		return;
	}
	switch (rc) {
	case RC_WAIT:
		return;
	case RC_NODRQ:			/* status phase */
		c->status = (udi_ubit8_t)mword(ch, M_STAT);
		c->error = (udi_ubit8_t)mword(ch, M_ERR);
		cmd_end(ch, (c->status & (ST_ERR | ST_DF)) ? A_ERR : A_OK);
		return;
	case RC_DRQ:
		break;
	default:
		cmd_end(ch, A_HWERR);
		return;
	}
	ir = (udi_ubit8_t)mword(ch, M_OCNT);
	bc = mword(ch, M_OLBAM) | (mword(ch, M_OLBAH) << 8);
	if ((ir & IR_COD) || bc == 0) {
		udi_debug_printf("ata%d.%d: ATAPI phase error (reason 0x%02x, "
				 "count %u)\n", ch->n, c->drv, ir, (unsigned)bc);
		cmd_end(ch, A_HWERR);
		return;
	}
	words = (bc + 1) / 2;
	w1 = words > ATA_STAGE / 2 ? ATA_STAGE / 2 : words;
	ch->run = bc;			/* bytes this DRQ block */
	ch->step_pos = words - w1;	/* left to drain / pad */
	mset(ch, M_POS, M_STAGE);
	mset(ch, M_NWORDS, w1);
	if (ir & IR_IO) {
		mset(ch, M_RAWDIR, 0);
	} else {
		udi_ubit32_t n = bc > ATA_STAGE ? ATA_STAGE : bc;

		if (n > 0)
			data_get(ch, c->moved, n, stage(ch));
		if (bc & 1)
			stage(ch)[bc < ATA_STAGE ? bc : ATA_STAGE - 1] = 0;
		to_words(stage(ch), w1);
		mset(ch, M_RAWDIR, 1);
	}
	ch_run(ch, ch->cmd, 7, atapi_drain);
}

static void
packet_step(ata_chan_t *ch, udi_status_t st, udi_ubit16_t rc)
{
	if (st != UDI_OK) {
		cmd_end(ch, A_HWERR);
		return;
	}
	switch (rc) {
	case RC_WAIT:
		return;
	case RC_OK:
		ch->ph = PH_ATAPI;
		return;
	case RC_ERR:
		ch->ph = PH_ATAPI;	/* the status phase says why */
		svc(ch);
		return;
	default:
		cmd_end(ch, A_HWERR);
		return;
	}
}

/* -- completion by status -- */

static void
wait_tf(ata_chan_t *ch, udi_status_t st, udi_ubit16_t rc)
{
	ata_cmd_t *c = &ch->rq.c;

	(void)rc;
	if (st != UDI_OK) {
		cmd_end(ch, A_HWERR);
		return;
	}
	tf_save(ch);
	if (c->status & ST_BSY)
		return;
	if ((c->status & ST_DRQ) && !(c->status & (ST_ERR | ST_DF)))
		return;			/* DMA data phase (or about to end) */
	if (c->proto == P_DMA_IN || c->proto == P_DMA_OUT) {
		mset(ch, M_FORCE, (c->status & (ST_ERR | ST_DF)) ||
		     ch->bm_int || ch->waits > 2);
		ch_run(ch, ch->rd->bm, 3, dma_finish);
		return;
	}
	if (c->status & (ST_ERR | ST_DF)) {
		cmd_end(ch, A_ERR);
		return;
	}
	if ((c->proto == P_PIO_IN || c->proto == P_PIO_OUT) &&
	    c->moved < c->nsect * 512) {
		cmd_end(ch, A_HWERR);
		return;
	}
	cmd_end(ch, A_OK);
}

/* one look at the device, for the phase the channel is in */
static void
svc(ata_chan_t *ch)
{
	if (ch->busy) {
		ch->kick = TRUE;
		return;
	}
	switch (ch->ph) {
	case PH_WAIT:
		mset(ch, M_SEL, 0);
		ch_run(ch, ch->cmd, 4, wait_tf);
		return;
	case PH_PIO_IN:
		ch_run(ch, ch->cmd, 2, pio_in_step);
		return;
	case PH_PIO_OUT:
		ch_run(ch, ch->cmd, 3, pio_out_step);
		return;
	case PH_PACKET:
		ch_run(ch, ch->cmd, 5, packet_step);
		return;
	case PH_ATAPI:
		ch_run(ch, ch->cmd, 6, atapi_step);
		return;
	default:
		return;
	}
}

static void
issued(ata_chan_t *ch, udi_status_t st, udi_ubit16_t rc)
{
	ata_cmd_t *c = &ch->rq.c;

	if (st != UDI_OK || rc != RC_OK) {
		reset_start(ch);
		return;
	}
	switch (c->proto) {
	case P_PIO_IN:
		pio_run_setup(ch);
		ch->ph = PH_PIO_IN;
		svc(ch);
		return;
	case P_PIO_OUT:
		pio_run_setup(ch);
		ch->ph = PH_PIO_OUT;
		svc(ch);		/* DRQ comes without an interrupt */
		return;
	case P_PACKET:
		ch->ph = PH_PACKET;
		svc(ch);
		return;
	default:
		ch->ph = PH_WAIT;
		return;
	}
}

/* start ch->rq.c (built with cmd_init and the task-file fields below) */
static void
cmd_start(ata_chan_t *ch)
{
	ata_cmd_t *c = &ch->rq.c;
	ata_rdata_t *rd = ch->rd;

	ch->have_cmd = TRUE;
	ch->waits = 0;
	ch->bm_int = FALSE;
	c->moved = 0;
	ch->timed = TRUE;
	tick_run(rd);
	ch->deadline = rd->now + c->timeout_ms + ATA_TICK_MS;
	if (c->is48) {
		mset(ch, M_HFEAT, 0);
		mset(ch, M_HCNT, (c->nsect >> 8) & 0xFF);
		mset(ch, M_HLBAL, (c->lba_lo >> 24) & 0xFF);
		mset(ch, M_HLBAM, c->lba_hi & 0xFF);
		mset(ch, M_HLBAH, (c->lba_hi >> 8) & 0xFF);
		mset(ch, M_DEV, 0xE0 | (c->drv << 4));
	} else if (c->proto == P_PACKET || c->cmd == AC_IDENTIFY ||
		   c->cmd == AC_IDENTIFY_PKT || c->cmd == AC_SET_FEATURES) {
		mset(ch, M_DEV, dev_sel(c->drv));
	} else {
		mset(ch, M_DEV, 0xE0 | (c->drv << 4) |
		     ((c->lba_lo >> 24) & 0x0F));
	}
	mset(ch, M_IS48, c->is48);
	mset(ch, M_FEAT, c->feat);
	mset(ch, M_CMD, c->cmd);
	if (c->proto == P_PACKET) {
		/* byte count limit: the staging buffer */
		mset(ch, M_CNT, 0);
		mset(ch, M_LBAL, 0);
		mset(ch, M_LBAM, ATA_STAGE & 0xFF);
		mset(ch, M_LBAH, (ATA_STAGE >> 8) & 0xFF);
		udi_memcpy((udi_ubit8_t *)ch->mem + M_PKT, c->pkt, 12);
		to_words((udi_ubit8_t *)ch->mem + M_PKT, 6);
	} else {
		mset(ch, M_CNT, c->nsect & 0xFF);
		mset(ch, M_LBAL, c->lba_lo & 0xFF);
		mset(ch, M_LBAM, (c->lba_lo >> 8) & 0xFF);
		mset(ch, M_LBAH, (c->lba_lo >> 16) & 0xFF);
	}
	if (c->proto == P_DMA_IN || c->proto == P_DMA_OUT) {
		dma_prepare(ch);
		ch_run(ch, rd->bm, 1, dma_ready);
		return;
	}
	ch_run(ch, ch->cmd, 1, issued);
}

/* ---- channel reset (SRST) ------------------------------------------------- */

/*
 * A command timed out (or the protocol went wrong, or the device never got
 * ready for a command): stop the bus master, pulse SRST with nIEN set,
 * wait for BSY to clear on every device (ATA-7: up to 31 s), enable
 * interrupts again, set the transfer mode of each device again, and fail
 * the command.  The devices keep their identity (signatures are not read
 * again).
 */
enum { RS_SRST_HOLD, RS_SRST_OFF, RS_SRST, RS_POLL, RS_SETUP, RS_DONE };

static void rs_next(ata_chan_t *ch, udi_status_t st, udi_ubit16_t rc);

static void
rs_setup_done(sat_req_t *rq, int result)
{
	ata_chan_t *ch = rq->port;
	if (result != A_OK)
		udi_debug_printf("ata%d.%d: SET FEATURES after reset failed "
				 "(%d)\n", ch->n, ch->rq.c.drv, result);
	ch->rs_setup++;
	rs_next(ch, UDI_OK, 0);
}

static void
rs_next(ata_chan_t *ch, udi_status_t st, udi_ubit16_t rc)
{
	ata_rdata_t *rd = ch->rd;
	ata_dev_t *d;
	udi_ubit8_t s;

	(void)st; (void)rc;
	switch (ch->rs_step) {
	case RS_SRST_HOLD:
		/* SRST held >= 5 us (a timer: no busy-wait), then released */
		ch->rs_step = RS_SRST_OFF;
		ch_sleep(ch, 1, rs_next);
		return;
	case RS_SRST_OFF:
		mset(ch, M_DEVCTL, DC_NIEN);
		ch->rs_step = RS_SRST;
		ch_run(ch, ch->ctl, 1, rs_next);
		return;
	case RS_SRST:
		ch->rs_step = RS_POLL;
		ch->rs_drv = 0;
		ch->rs_deadline = rd->now + ATA_RESET_MS;
		ch_sleep(ch, 3, rs_next);	/* >= 2 ms (ATA-7 11.2) */
		return;
	case RS_POLL:
		if (mword(ch, M_SEL) == 1) {
			/* a status read came back */
			s = (udi_ubit8_t)mword(ch, M_STAT);
			mset(ch, M_SEL, 0);
			if ((s & ST_BSY) && s != 0xFF &&
			    (udi_sbit32_t)(rd->now - ch->rs_deadline) < 0) {
				ch_sleep(ch, 10, rs_next);
				return;
			}
			ch->rs_drv++;
		}
		/* devices found, or (bring-up) candidates */
		while (ch->rs_drv < 2 &&
		       rd->dev[ch->n * 2 + ch->rs_drv].kind == K_NONE)
			ch->rs_drv++;
		if (ch->rs_drv < 2) {
			mset(ch, M_SEL, 1);
			mset(ch, M_DEV, dev_sel(ch->rs_drv));
			ch_run(ch, ch->cmd, 4, rs_next);
			return;
		}
		/* interrupts on again */
		ch->devctl = 0;
		mset(ch, M_DEVCTL, 0);
		ch->rs_step = RS_SETUP;
		ch->rs_setup = 0;
		ch_run(ch, ch->ctl, 1, rs_next);
		return;
	case RS_SETUP:
		while (ch->rs_setup < 2) {
			d = &rd->dev[ch->n * 2 + ch->rs_setup];
			if (d->present && d->kind == K_ATA && d->xfer != 0)
				break;
			ch->rs_setup++;
		}
		if (ch->rs_setup < 2) {
			d = &rd->dev[ch->n * 2 + ch->rs_setup];
			cmd_init(ch, ch->rs_setup, P_NODATA, AC_SET_FEATURES,
				 rs_setup_done);
			ch->rq.c.feat = SF_XFER_MODE;
			ch->rq.c.nsect = d->xfer;
			ch->rq.c.timeout_ms = ATA_PROBE_TIMEOUT_MS;
			cmd_start(ch);
			return;
		}
		ch->rs_step = RS_DONE;
		/* FALLTHROUGH */
	default:
		ch->ph = PH_IDLE;
		ch->have_cmd = FALSE;
		ch->in_reset = FALSE;
		if (ch->rs_failed) {
			int r = ch->rs_failed;
			ata_done_t *fn;

			ch->rs_failed = 0;
			ch->rq.c = ch->rs_saved;
			fn = ch->rq.c.done;
			fn(&ch->rq, r);
		}
		next_request(ch);
		return;
	}
}

static void
reset_bm_stopped(ata_chan_t *ch, udi_status_t st, udi_ubit16_t rc)
{
	(void)st; (void)rc;
	ch->devctl = DC_NIEN;
	mset(ch, M_DEVCTL, DC_NIEN | DC_SRST);
	ch->rs_step = RS_SRST_HOLD;
	ch_run(ch, ch->ctl, 1, rs_next);
}

static void
reset_start(ata_chan_t *ch)
{
	ata_rdata_t *rd = ch->rd;

	tick_run(rd);
	ch->timed = FALSE;
	if (ch->in_reset) {
		/* SET FEATURES after a reset failed: give up on the re-init */
		ch->rs_setup = 2;
		ch->rs_step = RS_SETUP;
		ch->have_cmd = FALSE;
		rs_next(ch, UDI_OK, 0);
		return;
	}
	ch->n_resets++;
	if (ch->n_resets <= 8 || (ch->n_resets & 63) == 0)
		udi_debug_printf("ata%d: channel reset #%u (command 0x%02x, "
				 "phase %d)\n", ch->n, ch->n_resets,
				 ch->have_cmd ? ch->rq.c.cmd : 0, ch->ph);
	if (ch->have_cmd) {
		/* fails once the channel is up again (A_TIMEOUT, or what
		   cmd_end puts here) */
		ch->rs_saved = ch->rq.c;
		ch->rs_failed = A_TIMEOUT;
	}
	ch->have_cmd = FALSE;
	ch->in_reset = TRUE;
	ch->ph = PH_RESET;
	mset(ch, M_SEL, 0);
	if (rd->have_bm) {
		mset(ch, M_BMBASE, 8 * ch->n);
		mset(ch, M_FORCE, 1);
		ch_run(ch, rd->bm, 3, reset_bm_stopped);
		return;
	}
	reset_bm_stopped(ch, UDI_OK, 0);
}

/* ---- the SCSI translation's transport (drivers/common/sat) --------------- */

static ata_chan_t *
chan_of(ata_rdata_t *rd, udi_ubit32_t child)
{
	return rd->ch[child / 2];
}

static void
unbind_release(ata_rdata_t *rd, udi_ubit32_t child)
{
	udi_scsi_bind_cb_t *cb = rd->unbind_wait[child];

	if (cb == NULL)
		return;
	rd->unbind_wait[child] = NULL;
	udi_scsi_unbind_ack(cb);
}

static udi_ubit32_t
child_of(udi_scsi_io_cb_t *io)
{
	return ((ata_child_t *)UDI_GCB(io)->context)->child_ID;
}

/* run rq->c */
static void
sat_start(sat_req_t *rq)
{
	cmd_start(rq->port);
}

/* the request has been answered: the channel takes the next one */
static void
sat_over(sat_req_t *rq)
{
	ata_chan_t *ch = rq->port;

	unbind_release(ch->rd, rq->child);
	next_request(ch);
}

static const sat_ops_t ata_sat_ops = { sat_start, sat_over };

/* ---- request queue ------------------------------------------------------------- */

static void
next_request(ata_chan_t *ch)
{
	ata_rdata_t *rd = ch->rd;
	udi_scsi_io_cb_t *io;

	if (ch->rq.io != NULL || ch->have_cmd || ch->busy || ch->in_reset ||
	    ch->ph != PH_IDLE || !rd->attached)
		return;
	if (rd->dmgmt_cb != NULL) {
		unbind_flush(rd);
		return;
	}
	if (ch->q_len == 0)
		return;
	io = ch->queue[ch->q_head];
	ch->q_head = (udi_ubit8_t)((ch->q_head + 1) % ATA_QLEN);
	ch->q_len--;
	ch->rq.child = child_of(io);
	ch->rq.drv = (udi_ubit8_t)(ch->rq.child & 1);
	ch->rq.dev = &rd->dev[ch->rq.child];
	sat_exec(&ch->rq, io);
}

/* ---- udi_scsi HD ops (child channels) ---------------------------------------- */

static void
ata_scsi_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

static void
ata_scsi_bind_req(udi_scsi_bind_cb_t *cb, udi_ubit16_t bind_flags,
		  udi_ubit16_t queue_depth, udi_ubit16_t max_sense_len,
		  udi_ubit16_t aen_buf_size)
{
	ata_child_t *k = UDI_GCB(cb)->context;
	ata_rdata_t *rd = k->rd;

	(void)bind_flags;
	(void)queue_depth;
	(void)aen_buf_size;
	if (k->child_ID >= ATA_NDEV || !rd->dev[k->child_ID].present) {
		udi_scsi_bind_ack(cb, 0, UDI_STAT_CANNOT_BIND);
		return;
	}
	rd->dev[k->child_ID].max_sense = max_sense_len;
	udi_scsi_bind_ack(cb, 0, UDI_OK);
}

/*
 * Unbind: the PD's queued requests fail now; one in flight finishes first
 * (the unbind_ack waits for it), so the PD gets every answer before its
 * channel goes.
 */
static void
ata_scsi_unbind_req(udi_scsi_bind_cb_t *cb)
{
	ata_child_t *k = UDI_GCB(cb)->context;
	ata_rdata_t *rd = k->rd;
	ata_chan_t *ch = chan_of(rd, k->child_ID);
	int i, n = ch->q_len;

	udi_debug_printf("ata%d.%d: SCSI unbind\n", (int)(k->child_ID / 2),
			 (int)(k->child_ID & 1));
	for (i = 0; i < n; i++) {
		udi_scsi_io_cb_t *io = ch->queue[ch->q_head];

		ch->q_head = (udi_ubit8_t)((ch->q_head + 1) % ATA_QLEN);
		ch->q_len--;
		if (child_of(io) == k->child_ID)
			udi_scsi_io_nak(io, UDI_SCSI_STAT_NOT_PRESENT, 0,
					UDI_OK, NULL);
		else {
			ch->queue[(ch->q_head + ch->q_len) % ATA_QLEN] = io;
			ch->q_len++;
		}
	}
	if (ch->rq.io != NULL && child_of(ch->rq.io) == k->child_ID &&
	    rd->unbind_wait[k->child_ID] == NULL) {
		rd->unbind_wait[k->child_ID] = cb;
		return;
	}
	udi_scsi_unbind_ack(cb);
}

static void
ata_scsi_io_req(udi_scsi_io_cb_t *cb)
{
	ata_child_t *k = UDI_GCB(cb)->context;
	ata_rdata_t *rd = k->rd;
	ata_dev_t *d;
	ata_chan_t *ch;

	if (k->child_ID >= ATA_NDEV || !rd->dev[k->child_ID].present) {
		udi_scsi_io_nak(cb, UDI_SCSI_STAT_NOT_PRESENT, 0, UDI_OK, NULL);
		return;
	}
	d = &rd->dev[k->child_ID];
	ch = chan_of(rd, k->child_ID);
	/* the gate: before queueing, so nothing refused is ever sent */
	if (!sat_gate(&rd->host, d, cb))
		return;
	if (ch->q_len == ATA_QLEN) {
		udi_scsi_io_nak(cb, UDI_STAT_RESOURCE_UNAVAIL, 0, UDI_OK, NULL);
		return;
	}
	ch->queue[(ch->q_head + ch->q_len) % ATA_QLEN] = cb;
	ch->q_len++;
	next_request(ch);
}

static void
ata_scsi_ctl_req(udi_scsi_ctl_cb_t *cb)
{
	/*
	 * One command per channel at a time and nothing queued in the
	 * device: aborts have nothing to do, and a command that hangs is
	 * reset by its timeout.  Resets are acknowledged as done.
	 */
	udi_scsi_ctl_ack(cb, UDI_OK);
}

static void
ata_scsi_event_res(udi_scsi_event_cb_t *cb)
{
	udi_cb_free(UDI_GCB(cb));
}

/* ---- bring-up: probe each channel ------------------------------------------ */

enum { PB_DEVCTL, PB_SRST, PB_SRST_HOLD, PB_SRST_OFF, PB_SLEPT, PB_POLL, PB_POLLED, PB_IDENT, PB_XFER,
       PB_DONE };

static void
probe_next(ata_chan_t *ch, udi_status_t st, udi_ubit16_t rc)
{
	(void)st; (void)rc;
	probe_step(ch);
}

/* the device type from the signature after reset (ATA-7 9.12) */
static udi_ubit8_t
classify(const udi_ubit8_t *sg)
{
	udi_ubit8_t s = sg[0], mid = sg[3], high = sg[4];

	if (s == 0xFF || s == 0x7F)
		return K_NONE;			/* nothing drives the bus */
	if ((mid == 0x14 && high == 0xEB) || (mid == 0x69 && high == 0x96))
		return K_ATAPI;
	if (mid == 0 && high == 0 && s != 0 && !(s & ST_BSY))
		return K_ATA;			/* status 0: device 0 answering
						   for an absent device 1 */
	return K_NONE;
}

/* "ata<ch>.<drv>" */
static void
dev_tag(char *t, int ch, int drv)
{
	udi_strcpy(t, "ata0.0");
	t[3] = (char)('0' + ch);
	t[5] = (char)('0' + drv);
}

static void
probe_ident_done(sat_req_t *rq, int r)
{
	ata_chan_t *ch = rq->port;
	ata_rdata_t *rd = ch->rd;
	udi_ubit8_t drv = ch->rq.c.drv;
	ata_dev_t *d = &rd->dev[ch->n * 2 + drv];
	ata_cmd_t *c = &ch->rq.c;
	char tag[8];

	dev_tag(tag, ch->n, drv);
	if (r == A_OK && sat_parse_identify(d, ch->idbuf, rd->have_bm, tag)) {
		d->present = TRUE;
		sat_dev_log(d, tag);
		ch->pb_drv++;
	} else if (r == A_ERR && d->kind == K_ATA &&
		   ((c->tf[2] == 0x14 && c->tf[3] == 0xEB) ||
		    (c->tf[2] == 0x69 && c->tf[3] == 0x96))) {
		/* IDENTIFY DEVICE aborted with the PACKET signature */
		d->kind = K_ATAPI;
	} else {
		udi_debug_printf("ata%d.%d: IDENTIFY failed (%d, status 0x%02x "
				 "error 0x%02x): no device\n", ch->n, drv, r,
				 c->status, c->error);
		d->kind = K_NONE;
		d->present = FALSE;
		ch->pb_drv++;
	}
	ch->ph = PH_PROBE;
	ch->pb_step = PB_IDENT;
	probe_step(ch);
}

static void
probe_xfer_done(sat_req_t *rq, int r)
{
	ata_chan_t *ch = rq->port;
	ata_dev_t *d = &ch->rd->dev[ch->n * 2 + ch->rq.c.drv];

	if (r != A_OK) {
		udi_debug_printf("ata%d.%d: SET FEATURES transfer mode 0x%02x "
				 "failed: PIO\n", ch->n, ch->rq.c.drv, d->xfer);
		d->dma = FALSE;
		d->xfer = 0;
	}
	ch->pb_drv++;
	ch->ph = PH_PROBE;
	ch->pb_step = PB_XFER;
	probe_step(ch);
}

static void
probe_step(ata_chan_t *ch)
{
	ata_rdata_t *rd = ch->rd;
	ata_dev_t *d;
	udi_ubit8_t s, *sg;
	int i;

	switch (ch->pb_step) {
	case PB_DEVCTL:
		ch->ph = PH_PROBE;
		ch->devctl = DC_NIEN;
		mset(ch, M_DEVCTL, DC_NIEN);
		ch->pb_step = PB_SRST;
		ch_run(ch, ch->ctl, 1, probe_next);
		return;
	case PB_SRST:
		mset(ch, M_DEVCTL, DC_NIEN | DC_SRST);
		ch->pb_step = PB_SRST_HOLD;
		ch_run(ch, ch->ctl, 1, probe_next);
		return;
	case PB_SRST_HOLD:
		ch->pb_step = PB_SRST_OFF;
		ch_sleep(ch, 1, probe_next);
		return;
	case PB_SRST_OFF:
		mset(ch, M_DEVCTL, DC_NIEN);
		ch->pb_step = PB_SLEPT;
		ch_run(ch, ch->ctl, 1, probe_next);
		return;
	case PB_SLEPT:
		ch->pb_step = PB_POLL;
		ch->pb_drv = 0;
		ch->rs_deadline = rd->now + ATA_RESET_MS;
		ch_sleep(ch, 3, probe_next);
		return;
	case PB_POLL:
		mset(ch, M_SEL, 1);
		mset(ch, M_DEV, dev_sel(ch->pb_drv));
		ch->pb_step = PB_POLLED;
		ch_run(ch, ch->cmd, 4, probe_next);
		return;
	case PB_POLLED:
		s = (udi_ubit8_t)mword(ch, M_STAT);
		if ((s & ST_BSY) && s != 0xFF &&
		    (udi_sbit32_t)(rd->now - ch->rs_deadline) < 0) {
			ch->pb_step = PB_POLL;
			ch_sleep(ch, 10, probe_next);
			return;
		}
		sg = ch->pb_sig[ch->pb_drv];
		sg[0] = s;
		sg[1] = (udi_ubit8_t)mword(ch, M_OCNT);
		sg[2] = (udi_ubit8_t)mword(ch, M_OLBAL);
		sg[3] = (udi_ubit8_t)mword(ch, M_OLBAM);
		sg[4] = (udi_ubit8_t)mword(ch, M_OLBAH);
		sg[5] = (udi_ubit8_t)mword(ch, M_ERR);
		if (++ch->pb_drv < 2) {
			ch->pb_step = PB_POLL;
			probe_step(ch);
			return;
		}
		for (i = 0; i < 2; i++) {
			d = &rd->dev[ch->n * 2 + i];
			sg = ch->pb_sig[i];
			d->kind = classify(sg);
			DPRINTF(("ata%d.%d: signature %02x %02x %02x %02x %02x "
				 "err %02x: kind %d\n", ch->n, i, sg[0], sg[1],
				 sg[2], sg[3], sg[4], sg[5], d->kind));
		}
		/* interrupts on: IDENTIFY and the rest use the engine */
		ch->devctl = 0;
		mset(ch, M_DEVCTL, 0);
		mset(ch, M_SEL, 0);
		ch->pb_step = PB_IDENT;
		ch->pb_drv = 0;
		ch_run(ch, ch->ctl, 1, probe_next);
		return;
	case PB_IDENT:
		while (ch->pb_drv < 2 &&
		       rd->dev[ch->n * 2 + ch->pb_drv].kind == K_NONE)
			ch->pb_drv++;
		if (ch->pb_drv < 2) {
			d = &rd->dev[ch->n * 2 + ch->pb_drv];
			cmd_init(ch, ch->pb_drv, P_PIO_IN, d->kind == K_ATAPI ?
				 AC_IDENTIFY_PKT : AC_IDENTIFY,
				 probe_ident_done);
			ch->rq.c.nsect = 1;
			ch->rq.c.nbytes = 512;
			ch->rq.c.kbuf = ch->idbuf;
			ch->rq.c.timeout_ms = ATA_PROBE_TIMEOUT_MS;
			cmd_start(ch);
			return;
		}
		ch->pb_step = PB_XFER;
		ch->pb_drv = 0;
		/* FALLTHROUGH */
	case PB_XFER:
		while (ch->pb_drv < 2) {
			d = &rd->dev[ch->n * 2 + ch->pb_drv];
			if (d->present && d->kind == K_ATA && d->xfer != 0)
				break;
			ch->pb_drv++;
		}
		if (ch->pb_drv < 2) {
			d = &rd->dev[ch->n * 2 + ch->pb_drv];
			cmd_init(ch, ch->pb_drv, P_NODATA, AC_SET_FEATURES,
				 probe_xfer_done);
			ch->rq.c.feat = SF_XFER_MODE;
			ch->rq.c.nsect = d->xfer;
			ch->rq.c.timeout_ms = ATA_PROBE_TIMEOUT_MS;
			cmd_start(ch);
			return;
		}
		ch->pb_step = PB_DONE;
		ch->ph = PH_IDLE;
		if (++rd->probe_ch < rd->n_ch) {
			rd->ch[rd->probe_ch]->pb_step = PB_DEVCTL;
			probe_step(rd->ch[rd->probe_ch]);
			return;
		}
		attach_done(rd);
		return;
	default:
		return;
	}
}

static void
attach_done(ata_rdata_t *rd)
{
	int i, n = 0;

	for (i = 0; i < ATA_NDEV; i++)
		if (rd->dev[i].present)
			n++;
	rd->attached = TRUE;
	udi_debug_printf("ata: %d device%s, %s, %s\n", n, n == 1 ? "" : "s",
			 rd->intr_attached ? "interrupts" : "polled",
			 rd->host.writable ? "WRITES ALLOWED (scratch build)" :
			 "read-only");
	udi_channel_event_complete(UDI_MCB(rd->active_cb,
				   udi_channel_event_cb_t), UDI_OK);
	rd->active_cb = NULL;
	for (i = 0; i < rd->n_ch; i++)
		next_request(rd->ch[i]);
}

/* ---- interrupts and the tick ----------------------------------------------- */

static void
unmask_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st,
	    udi_ubit16_t result)
{
	ata_rdata_t *rd = gcb->context;

	(void)buf; (void)st; (void)result;
	rd->cfg_busy = FALSE;
	if (rd->dmgmt_cb != NULL)
		unbind_flush(rd);
}

/* native mode: INTx back on once every channel has read its Status */
static void
unmask_check(ata_rdata_t *rd)
{
	int i;

	if (!rd->masked || rd->cfg_busy)
		return;
	for (i = 0; i < ATA_NCH; i++)
		if (rd->ch[i] != NULL && rd->ch[i]->busy)
			return;
	rd->masked = FALSE;
	rd->cfg_busy = TRUE;
	udi_pio_trans(unmask_done, rd->cfg_gcb, rd->cfg, 1, NULL, rd->cfgmem);
}

/* a request (or the unbind) that came during the Status read goes on */
static void
clear_done(ata_chan_t *ch, udi_status_t st, udi_ubit16_t rc)
{
	(void)st; (void)rc;
	next_request(ch);
}

static void
ata_intr_event_ind(udi_intr_event_cb_t *cb, udi_ubit8_t flags)
{
	ata_rdata_t *rd = UDI_GCB(cb)->context;
	udi_ubit16_t r = cb->intr_result;
	ata_chan_t *ch;
	int i;

	(void)flags;
	if (r & ISR_NATIVE) {
		rd->masked = TRUE;
		tick_run(rd);	/* the unmask's safety net while masked */
	}
	for (i = 0; i < ATA_NCH; i++) {
		ch = rd->ch[i];
		if (ch == NULL)
			continue;
		if ((r & ISR_LEGACY) && ((r >> (4 * i)) & BMS_INT) &&
		    ch->have_cmd)
			ch->bm_int = TRUE;
		if (ch->have_cmd) {
			svc(ch);
		} else if ((r & ISR_NATIVE) && !ch->busy &&
			   (rd->dev[2 * i].kind != K_NONE ||
			    rd->dev[2 * i + 1].kind != K_NONE)) {
			/* not ours to wait for: read Status, INTRQ drops */
			mset(ch, M_SEL, 0);
			ch_run(ch, ch->cmd, 4, clear_done);
		}
	}
	udi_intr_event_rdy(cb);
	unmask_check(rd);
}

static void
ata_intr_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

/* does the tick have work?  (see "The tick" at the top) */
static udi_boolean_t
tick_needed(ata_rdata_t *rd)
{
	ata_chan_t *ch;
	int i;

	if (!rd->attached || !rd->intr_attached || rd->masked || rd->cfg_busy)
		return TRUE;
	for (i = 0; i < ATA_NCH; i++) {
		ch = rd->ch[i];
		if (ch != NULL && (ch->have_cmd || ch->timed || ch->in_reset ||
				   ch->busy || ch->q_len != 0))
			return TRUE;
	}
	return FALSE;
}

static void ata_tick(void *context, udi_ubit32_t nmissed);

/* (re)start the tick if it is stopped (after bind: tick_gcb exists) */
static void
tick_run(ata_rdata_t *rd)
{
	udi_time_t t;

	if (rd->ticking || rd->tick_gcb == NULL)
		return;
	t.seconds = 0;
	t.nanoseconds = ATA_TICK_MS * 1000000UL;
	udi_timer_start_repeating(ata_tick, rd->tick_gcb, t);
	rd->ticking = TRUE;
}

static void
ata_tick(void *context, udi_ubit32_t nmissed)
{
	ata_rdata_t *rd = context;
	ata_chan_t *ch;
	int i;

	rd->now += (1 + nmissed) * ATA_TICK_MS;
	for (i = 0; i < ATA_NCH; i++) {
		ch = rd->ch[i];
		if (ch == NULL)
			continue;
		if (ch->timed && !ch->busy &&
		    (udi_sbit32_t)(rd->now - ch->deadline) >= 0) {
			reset_start(ch);
			continue;
		}
		if (ch->have_cmd)
			svc(ch);	/* the interrupt's safety net */
	}
	unmask_check(rd);
	if (rd->ticking && !tick_needed(rd)) {
		udi_timer_cancel(rd->tick_gcb);	/* idle: interrupts wake us */
		rd->ticking = FALSE;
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
dev_attrs(ata_rdata_t *rd, int i, udi_enumerate_cb_t *cb)
{
	ata_dev_t *d = &rd->dev[i];
	udi_instance_attr_list_t *a = cb->attr_list;
	udi_ubit8_t sl[8];
	char loc[4];
	udi_size_t n;

	attr32(a++, "scsi_bus", (udi_ubit32_t)(i / 2));
	attr32(a++, "scsi_target", (udi_ubit32_t)(i & 1));
	udi_memset(sl, 0, sizeof sl);
	set_attr(a++, "scsi_lun", UDI_ATTR_ARRAY8, sl, 8);
	attr32(a++, "scsi_dev_type", d->pdt);
	attr32(a++, "scsi_dev_pqual", 0);
	attr_str(a++, "scsi_vendor_id", "ATA", 8);
	attr_str(a++, "scsi_product_id", d->model, 16);
	n = udi_strlen(d->fw);
	attr_str(a++, "scsi_product_rev", d->fw + (n > 4 ? n - 4 : 0), 4);
	attr_str(a++, "identifier", d->model, 40);
	loc[0] = (char)('0' + i / 2);
	loc[1] = '.';
	loc[2] = (char)('0' + (i & 1));
	loc[3] = 0;
	set_attr(a++, "address_locator", UDI_ATTR_STRING, loc, 4);
	cb->attr_valid_length = (udi_ubit8_t)(a - cb->attr_list);
	cb->child_ID = (udi_ubit32_t)i;
}

static void
ata_enumerate_req(udi_enumerate_cb_t *cb, udi_ubit8_t level)
{
	ata_rdata_t *rd = UDI_GCB(cb)->context;
	int i;

	switch (level) {
	case UDI_ENUMERATE_START:
	case UDI_ENUMERATE_START_RESCAN:
		rd->enum_pos = 0;
		/* FALLTHROUGH */
	case UDI_ENUMERATE_NEXT:
		for (i = rd->enum_pos; i < ATA_NDEV; i++)
			if (rd->dev[i].present) {
				rd->enum_pos = (udi_ubit8_t)(i + 1);
				dev_attrs(rd, i, cb);
				udi_enumerate_ack(cb, UDI_ENUMERATE_OK,
						  ATA_OPS_SCSI);
				return;
			}
		rd->enum_pos = ATA_NDEV;
		udi_enumerate_ack(cb, UDI_ENUMERATE_DONE, 0);
		return;
	case UDI_ENUMERATE_NEW:
		/* devices do not come and go (no hot plug): park it */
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
ata_usage_ind(udi_usage_cb_t *cb, udi_ubit8_t level)
{
	(void)level;
	udi_usage_res(cb);
}

static void
unbind_flush_done(sat_req_t *rq, int r)
{
	ata_chan_t *ch = rq->port;
	ata_rdata_t *rd = ch->rd;

	if (r != A_OK)
		udi_debug_printf("ata%d.%d: FLUSH CACHE at unbind failed (%d)\n",
				 ch->n, ch->rq.c.drv, r);
	rd->dev[ch->n * 2 + ch->rq.c.drv].dirty = FALSE;
	rd->fl_dev++;
	unbind_flush(rd);
}

/* UNBIND: write back the caches of disks written to, then leave the bus */
static void
unbind_flush(ata_rdata_t *rd)
{
	ata_dev_t *d;
	ata_chan_t *ch;

	while (rd->fl_dev < ATA_NDEV) {
		d = &rd->dev[rd->fl_dev];
		if (d->present && d->kind == K_ATA && d->dirty &&
		    (d->flush || d->flush_ext))
			break;
		rd->fl_dev++;
	}
	if (rd->fl_dev < ATA_NDEV) {
		ch = chan_of(rd, rd->fl_dev);
		if (ch->rq.io != NULL || ch->have_cmd || ch->busy ||
		    ch->in_reset || ch->ph != PH_IDLE)
			return;			/* next_request comes back */
		d = &rd->dev[rd->fl_dev];
		cmd_init(ch, (udi_ubit8_t)(rd->fl_dev & 1), P_NODATA,
			 d->lba48 && d->flush_ext ? AC_FLUSH_EXT : AC_FLUSH,
			 unbind_flush_done);
		ch->rq.c.timeout_ms = ATA_MAX_TIMEOUT_MS;
		cmd_start(ch);
		return;
	}
	unbind_quiet(rd);
}

static void
unbind_quieted(ata_chan_t *ch, udi_status_t st, udi_ubit16_t rc)
{
	(void)st; (void)rc;
	ch->rd->ub_ch++;
	unbind_quiet(ch->rd);
}

static void
detach_cb_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	udi_intr_detach_cb_t *d = UDI_MCB(new_cb, udi_intr_detach_cb_t);

	new_cb->context = gcb->context;
	d->interrupt_idx = 0;
	udi_intr_detach_req(d);
}

/*
 * UNBIND, after the flushes: set nIEN on each channel, detach the
 * interrupt and unbind from the bridge.  Whatever is still in flight
 * (a Status read, the unmask, the detach) calls again when it is over.
 */
static void
unbind_quiet(ata_rdata_t *rd)
{
	ata_chan_t *ch;
	int i;

	if (rd->ub_ch < rd->n_ch) {
		ch = rd->ch[rd->ub_ch];
		if (ch->busy)
			return;
		ch->devctl = DC_NIEN;
		mset(ch, M_DEVCTL, DC_NIEN);
		ch_run(ch, ch->ctl, 1, unbind_quieted);
		return;
	}
	if (rd->masked || rd->cfg_busy)
		return;
	if (rd->ub_ch == rd->n_ch) {
		rd->ub_ch++;
		if (rd->intr_attached) {
			udi_cb_alloc(detach_cb_got, rd->bind_gcb,
				     ATA_CB_INTR_DETACH,
				     rd->bind_gcb->channel);
			return;
		}
	}
	/* an event sent before the detach may have come in between */
	if (rd->ub_ch > rd->n_ch + 1 || rd->intr_attached)
		return;
	for (i = 0; i < rd->n_ch; i++)
		if (rd->ch[i]->busy)
			return;
	rd->ub_ch++;
	udi_bus_unbind_req(UDI_MCB(rd->bind_gcb, udi_bus_bind_cb_t));
}

static void
ata_devmgmt_req(udi_mgmt_cb_t *cb, udi_ubit8_t op, udi_ubit8_t parent_id)
{
	ata_rdata_t *rd = UDI_GCB(cb)->context;

	(void)parent_id;
	if (op == UDI_DMGMT_UNBIND && !rd->attached && rd->bind_gcb != NULL &&
	    rd->dmgmt_cb == NULL) {
		/* the bind failed, before there was an interrupt */
		rd->dmgmt_cb = cb;
		udi_bus_unbind_req(UDI_MCB(rd->bind_gcb, udi_bus_bind_cb_t));
		return;
	}
	if (op != UDI_DMGMT_UNBIND || !rd->attached || rd->dmgmt_cb != NULL) {
		udi_devmgmt_ack(cb, 0, UDI_OK);
		return;
	}
	udi_debug_printf("ata: unbind\n");
	if (rd->enum_new != NULL) {
		udi_enumerate_cb_t *e = rd->enum_new;

		rd->enum_new = NULL;
		udi_enumerate_ack(e, UDI_ENUMERATE_FAILED, 0);
	}
	rd->dmgmt_cb = cb;
	rd->fl_dev = 0;
	rd->ub_ch = 0;
	unbind_flush(rd);
}

/*
 * Free what the driver allocated.  The bridge unmaps a preprocessing handle
 * that it took when the interrupt is detached; rd->isr is one that it did not
 * take.
 */
static void
ata_final_cleanup_req(udi_mgmt_cb_t *cb)
{
	ata_rdata_t *rd = UDI_GCB(cb)->context;
	ata_chan_t *ch;
	int i, j;

	if (rd->ticking) {
		udi_timer_cancel(rd->tick_gcb);
		rd->ticking = FALSE;
	}
	for (i = 0; i < ATA_NCH; i++) {
		ch = rd->ch[i];
		if (ch == NULL)
			continue;
		if (ch->prd.dmah != NULL)
			udi_dma_free(ch->prd.dmah);
		for (j = 0; j < ATA_NBB; j++)
			if (ch->bb[j].dmah != NULL)
				udi_dma_free(ch->bb[j].dmah);
		if (ch->cmd != UDI_NULL_PIO_HANDLE)
			udi_pio_unmap(ch->cmd);
		if (ch->ctl != UDI_NULL_PIO_HANDLE)
			udi_pio_unmap(ch->ctl);
		if (ch->mem != NULL)
			udi_mem_free(ch->mem);
		if (ch->gcb != NULL)
			udi_cb_free(ch->gcb);
		udi_mem_free(ch);
		rd->ch[i] = NULL;
	}
	if (rd->bm != UDI_NULL_PIO_HANDLE)
		udi_pio_unmap(rd->bm);
	if (rd->cfg != UDI_NULL_PIO_HANDLE)
		udi_pio_unmap(rd->cfg);
	if (rd->isr != UDI_NULL_PIO_HANDLE)
		udi_pio_unmap(rd->isr);
	if (rd->cfgmem != NULL)
		udi_mem_free(rd->cfgmem);
	if (rd->lists != NULL)
		udi_mem_free(rd->lists);
	if (rd->cfg_gcb != NULL)
		udi_cb_free(rd->cfg_gcb);
	if (rd->tick_gcb != NULL)
		udi_cb_free(rd->tick_gcb);
	/* The environment closes only bind channels by itself. */
	if (rd->intr_channel != UDI_NULL_CHANNEL)
		udi_channel_close(rd->intr_channel);
	if (rd->buf_path != UDI_NULL_BUF_PATH)
		udi_buf_path_free(rd->buf_path);
	if (rd->bind_gcb != NULL) {
		udi_dma_constraints_free(rd->constraints);
		udi_cb_free(rd->bind_gcb);
	}
	udi_final_cleanup_ack(cb);
}

/* ---- parent (bus) bind ----------------------------------------------------- */

/* the attributes to read; all but the first two are for a platform bus */
static const char *const attr_names[] = {
	"bus_type", "pci_vendor_id", "plat_reg_shift", "plat_nreg",
	"plat_reg0_size"
};

/* A memory-mapped channel needs its accesses in order. */
#define ONE_PIO_ATTRS	(UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER)

static void bind_attr_got(udi_cb_t *gcb, udi_instance_attr_type_t type,
			  udi_size_t len);
static void bind_lists_got(udi_cb_t *gcb, void *mem);
static void chan_alloc(udi_cb_t *gcb, void *mem);
static void one_pio_got(udi_cb_t *gcb, udi_pio_handle_t h);
static void one_looked(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st,
		       udi_ubit16_t result);
static void bind_gcb_got(udi_cb_t *gcb, udi_cb_t *new_cb);
static void bind_path_got(udi_cb_t *gcb, udi_buf_path_t path);
static void bind_mem_got(udi_cb_t *gcb, void *mem);
static void bind_pio_got(udi_cb_t *gcb, udi_pio_handle_t h);
static void bind_cfg_read(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st,
			  udi_ubit16_t result);
static void bind_constraints(udi_cb_t *gcb, udi_dma_constraints_t c,
			     udi_status_t st);
static void bind_dma_got(udi_cb_t *gcb, udi_dma_handle_t h, void *mem,
			 udi_size_t gap, udi_boolean_t single,
			 udi_scgth_t *sg, udi_boolean_t must_swap);
static void bind_intr(ata_rdata_t *rd);
static void bind_intr_channel(udi_cb_t *gcb, udi_channel_t ch);
static void bind_intr_attach(udi_cb_t *gcb, udi_cb_t *new_cb);
static void bind_event_cb(udi_cb_t *gcb, udi_cb_t *new_cb);

/* bytes of the command block */
static udi_ubit32_t
cmd_size(const ata_rdata_t *rd)
{
	return ((udi_ubit32_t)REG_STAT << rd->reg_shift) + 1;
}

static void
bind_fail(ata_rdata_t *rd, udi_status_t st)
{
	/* the management agent unbinds next */
	udi_channel_event_complete(UDI_MCB(rd->active_cb,
				   udi_channel_event_cb_t), st);
	rd->active_cb = NULL;
}

static void
ata_bus_channel_event_ind(udi_channel_event_cb_t *cb)
{
	ata_rdata_t *rd = UDI_GCB(cb)->context;

	switch (cb->event) {
	case UDI_CHANNEL_BOUND:
		rd->active_cb = UDI_GCB(cb);
		rd->host.ops = &ata_sat_ops;
		rd->host.name = "ata";
		rd->host.max_sect = ATA_MAX_SECT;
		rd->host.def_timeout_ms = ATA_DEF_TIMEOUT_MS;
		rd->host.max_timeout_ms = ATA_MAX_TIMEOUT_MS;
		rd->host.ncq = FALSE;
#ifdef ATA_ALLOW_WRITES
		rd->host.writable = TRUE;
#else
		rd->host.writable = FALSE;
#endif
		udi_bus_bind_req(UDI_MCB(cb->params.parent_bound.bind_cb,
					 udi_bus_bind_cb_t));
		return;
	default:
		udi_channel_event_complete(cb, UDI_OK);
		return;
	}
}

static void
ata_bus_bind_ack(udi_bus_bind_cb_t *cb, udi_dma_constraints_t constraints,
		 udi_ubit8_t endianness, udi_status_t st)
{
	ata_rdata_t *rd = UDI_GCB(cb)->context;

	(void)endianness;
	if (st != UDI_OK) {
		udi_dma_constraints_free(constraints);
		udi_cb_free(UDI_GCB(cb));
		bind_fail(rd, st);
		return;
	}
	rd->bind_gcb = UDI_GCB(cb);
	rd->constraints = constraints;
	rd->init_i = 0;
	udi_instance_attr_get(bind_attr_got, rd->bind_gcb, attr_names[0], 0,
			      rd->attr, sizeof (rd->attr));
}

/* which bus this is, and the layout that a platform node gives */
static void
bind_attr_got(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t len)
{
	ata_rdata_t *rd = gcb->context;
	udi_ubit32_t v = type == UDI_ATTR_UBIT32 && len == 4 ?
		UDI_ATTR32_GET(rd->attr) : 0;

	switch (rd->init_i) {
	case 0:
		rd->bus = type == UDI_ATTR_STRING &&
			udi_strcmp((char *)rd->attr, "platform") == 0 ?
			BUS_PLATFORM : BUS_PCI;
		break;
	case 1:
		if (rd->bus == BUS_PCI && v == ISA_VENDOR)
			rd->bus = BUS_ISA;
		break;
	case 2:
		rd->reg_shift = v;
		break;
	case 3:
		rd->n_reg = v;
		break;
	default:
		rd->reg_size = v;
		break;
	}
	if (++rd->init_i < (rd->bus == BUS_PLATFORM ? NELEM(attr_names) : 2)) {
		udi_instance_attr_get(bind_attr_got, gcb,
				      attr_names[rd->init_i], 0, rd->attr,
				      sizeof (rd->attr));
		return;
	}
	rd->n_ch = rd->bus == BUS_PCI ? ATA_NCH : 1;
	if (rd->bus == BUS_PLATFORM) {
		if (rd->reg_shift > ATA_MAX_REG_SHIFT || rd->n_reg < 2 ||
		    rd->reg_size < cmd_size(rd)) {
			udi_debug_printf("ata: unusable registers: %u sets, the "
					 "first of %u bytes, shift %u\n",
					 (unsigned)rd->n_reg,
					 (unsigned)rd->reg_size,
					 (unsigned)rd->reg_shift);
			bind_fail(rd, UDI_STAT_CANNOT_BIND);
			return;
		}
		if (rd->reg_shift != 0) {
			udi_mem_alloc(bind_lists_got, gcb, ATA_LISTS_SIZE,
				      UDI_MEM_NOZERO);
			return;
		}
	}
	chan_alloc(gcb, NULL);
}

/*
 * dst := src with the registers reg_shift bits apart.  Only the byte
 * registers have an offset in the list: the data register is at 0.
 */
static void
lists_shift(ata_rdata_t *rd, ata_trans_t *dst, udi_pio_trans_t *src,
	    udi_size_t n)
{
	udi_ubit8_t op;

	for (; n > 0; n--, dst++, src++) {
		op = src->pio_op;
		dst->pio_op = op;
		dst->tran_size = src->tran_size;
		dst->operand = src->operand;
		if (((op & 0xE0) == UDI_PIO_IN || (op & 0xE0) == UDI_PIO_OUT) &&
		    (op & 0x18) == UDI_PIO_DIRECT)
			dst->operand = (udi_ubit16_t)(src->operand <<
						      rd->reg_shift);
	}
}

static void
bind_lists_got(udi_cb_t *gcb, void *mem)
{
	ata_rdata_t *rd = gcb->context;

	rd->lists = mem;
	lists_shift(rd, rd->lists, cmd_list, NELEM(cmd_list));
	lists_shift(rd, rd->lists + NELEM(cmd_list), isr_cmd_list,
		    NELEM(isr_cmd_list));
	chan_alloc(gcb, NULL);
}

/* the channel structures, then the control blocks */
static void
chan_alloc(udi_cb_t *gcb, void *mem)
{
	ata_rdata_t *rd = gcb->context;
	int i;

	if (mem != NULL) {
		for (i = 0; i < ATA_NCH && rd->ch[i] != NULL; i++)
			;
		rd->ch[i] = mem;
		rd->ch[i]->rd = rd;
		rd->ch[i]->n = (udi_ubit8_t)i;
		rd->ch[i]->rq.host = &rd->host;
		rd->ch[i]->rq.port = rd->ch[i];
	}
	for (i = 0; i < rd->n_ch; i++)
		if (rd->ch[i] == NULL) {
			udi_mem_alloc(chan_alloc, gcb, sizeof (ata_chan_t), 0);
			return;
		}
	rd->init_i = 0;
	udi_cb_alloc(bind_gcb_got, gcb, ATA_CB_GCB, UDI_NULL_CHANNEL);
}

/* GCBs: the tick, config space, one per channel */
static void
bind_gcb_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	ata_rdata_t *rd = gcb->context;

	switch (rd->init_i++) {
	case 0:
		new_cb->context = rd;
		rd->tick_gcb = new_cb;
		break;
	case 1:
		new_cb->context = rd;
		rd->cfg_gcb = new_cb;
		break;
	default:
		new_cb->context = rd->ch[rd->init_i - 3];
		rd->ch[rd->init_i - 3]->gcb = new_cb;
		break;
	}
	if (rd->init_i < 2 + rd->n_ch) {
		udi_cb_alloc(bind_gcb_got, gcb, ATA_CB_GCB, UDI_NULL_CHANNEL);
		return;
	}
	udi_buf_path_alloc(bind_path_got, gcb);
}

static void
bind_path_got(udi_cb_t *gcb, udi_buf_path_t path)
{
	ata_rdata_t *rd = gcb->context;

	rd->buf_path = path;
	rd->host.buf_path = path;
	rd->init_i = 0;
	udi_mem_alloc(bind_mem_got, gcb, CM_SIZE, UDI_MEM_MOVABLE);
}

/* config-space scratch, then each channel's M_* block */
static void
bind_mem_got(udi_cb_t *gcb, void *mem)
{
	ata_rdata_t *rd = gcb->context;

	if (rd->init_i == 0)
		rd->cfgmem = mem;
	else
		rd->ch[rd->init_i - 1]->mem = mem;
	if (++rd->init_i <= rd->n_ch) {
		udi_mem_alloc(bind_mem_got, gcb, M_SIZE, UDI_MEM_MOVABLE);
		return;
	}
	rd->init_i = 0;
	if (rd->bus != BUS_PCI) {
		udi_pio_map(one_pio_got, gcb, REGSET_CMD, 0, cmd_size(rd),
			    rd->lists != NULL ? (udi_pio_trans_t *)rd->lists :
			    cmd_list, NELEM(cmd_list), ONE_PIO_ATTRS, 0, 0);
		return;
	}
	udi_pio_map(bind_pio_got, gcb, UDI_PCI_CONFIG_SPACE, 0, 256,
		    cfg_list, NELEM(cfg_list), UDI_PIO_LITTLE_ENDIAN, 0, 0);
}

static void
bind_cfg_read(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st,
	      udi_ubit16_t result)
{
	ata_rdata_t *rd = gcb->context;
	udi_ubit32_t bar4;
	int i;

	(void)buf; (void)result;
	if (st != UDI_OK) {
		bind_fail(rd, UDI_STAT_HW_PROBLEM);
		return;
	}
	rd->pci_id = rd->cfgmem[CM_ID / 4];
	rd->progif = (udi_ubit8_t)(rd->cfgmem[CM_CLASS / 4] >> 8);
	bar4 = rd->cfgmem[CM_BAR4 / 4];
	rd->have_bm = (bar4 & 1) && (bar4 & 0xFFFC) != 0;
#ifdef ATA_NO_DMA
	rd->have_bm = FALSE;
#endif
	rd->host.have_dma = rd->have_bm;
	for (i = 0; i < ATA_NCH; i++)
		rd->ch[i]->native = (rd->progif & PROGIF_NATIVE(i)) != 0;
	rd->native_isr = rd->ch[0]->native && rd->ch[1]->native;
	udi_debug_printf("ata: %04x:%04x prog-if 0x%02x: primary %s, secondary "
			 "%s, bus master %s\n", (unsigned)(rd->pci_id & 0xFFFF),
			 (unsigned)(rd->pci_id >> 16), rd->progif,
			 rd->ch[0]->native ? "native" : "legacy",
			 rd->ch[1]->native ? "native" : "legacy",
			 rd->have_bm ? "IDE DMA" : "none (PIO only)");
	rd->init_i = 1;
	udi_pio_map(bind_pio_got, gcb, UDI_PCI_BAR_0, 0, 8, cmd_list,
		    NELEM(cmd_list), UDI_PIO_LITTLE_ENDIAN, 0, 0);
}

/*
 * The only channel of an ISA or platform device: the command block, the
 * control block and the command block again for the preprocessing.
 */
static void
one_pio_got(udi_cb_t *gcb, udi_pio_handle_t h)
{
	ata_rdata_t *rd = gcb->context;
	ata_chan_t *ch = rd->ch[0];

	switch (rd->init_i++) {
	case 0:
		ch->cmd = h;
		udi_pio_map(one_pio_got, gcb, REGSET_CTL, 0, 1, ctl_list,
			    NELEM(ctl_list), ONE_PIO_ATTRS, 0, 0);
		return;
	case 1:
		ch->ctl = h;
		udi_pio_map(one_pio_got, gcb, REGSET_CMD, 0, cmd_size(rd),
			    rd->lists != NULL ? (udi_pio_trans_t *)(rd->lists +
			    NELEM(cmd_list)) : isr_cmd_list,
			    NELEM(isr_cmd_list), ONE_PIO_ATTRS, 0, 0);
		return;
	default:
		rd->isr = h;
		mset(ch, M_SEL, 0);
		udi_pio_trans(one_looked, gcb, ch->cmd, 4, NULL, ch->mem);
		return;
	}
}

/* No bus found this device by itself: is there anything at these addresses? */
static void
one_looked(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	ata_rdata_t *rd = gcb->context;
	ata_chan_t *ch = rd->ch[0];

	(void)buf; (void)result;
	if (st != UDI_OK || (mword(ch, M_STAT) == 0xFF &&
	    mword(ch, M_OCNT) == 0xFF && mword(ch, M_OLBAL) == 0xFF &&
	    mword(ch, M_OLBAM) == 0xFF && mword(ch, M_OLBAH) == 0xFF)) {
		udi_debug_printf("ata: no IDE channel at these registers\n");
		bind_fail(rd, UDI_STAT_CANNOT_BIND);
		return;
	}
	udi_debug_printf("ata: one channel on %s, registers %u apart, PIO "
			 "only\n", rd->bus == BUS_ISA ? "ISA" :
			 "the platform bus", 1U << rd->reg_shift);
	bind_intr(rd);
}

/*
 * The register blocks of a PCI function, in order: config space; per channel
 * the command block (BAR 0/2) and the control block (BAR 1/3: offset 2 of the
 * 4-byte native BAR, offset 0 of the one-port legacy range); BAR 4 for the bus
 * master; the preprocessing handle.
 */
static void
bind_pio_got(udi_cb_t *gcb, udi_pio_handle_t h)
{
	ata_rdata_t *rd = gcb->context;
	ata_chan_t *ch;
	static const udi_dma_constraints_attr_spec_t attrs[] = {
		{ UDI_DMA_ADDRESSABLE_BITS, 32 },
		{ UDI_DMA_SCGTH_MAX_ELEMENTS, 1 },
		{ UDI_DMA_SCGTH_FORMAT, UDI_SCGTH_32 | UDI_SCGTH_DRIVER_MAPPED },
		{ UDI_DMA_ELEMENT_ALIGNMENT_BITS, 12 },
		{ UDI_DMA_ELEMENT_LENGTH_BITS, 13 }
	};
	udi_ubit8_t step = (udi_ubit8_t)rd->init_i++;

	switch (step) {
	case 0:
		rd->cfg = h;
		udi_pio_trans(bind_cfg_read, gcb, rd->cfg, 2, NULL, rd->cfgmem);
		return;
	case 1: case 3:				/* command block mapped */
		ch = rd->ch[step / 2];
		ch->cmd = h;
		udi_pio_map(bind_pio_got, gcb, (udi_ubit32_t)(UDI_PCI_BAR_0 +
			    2 * ch->n + 1), ch->native ? 2 : 0, 1, ctl_list,
			    NELEM(ctl_list), UDI_PIO_LITTLE_ENDIAN, 0, 0);
		return;
	case 2:					/* control block 0 */
		rd->ch[0]->ctl = h;
		udi_pio_map(bind_pio_got, gcb, UDI_PCI_BAR_0 + 2, 0, 8,
			    cmd_list, NELEM(cmd_list), UDI_PIO_LITTLE_ENDIAN,
			    0, 0);
		return;
	case 4:					/* control block 1 */
		rd->ch[1]->ctl = h;
		if (rd->have_bm) {
			udi_pio_map(bind_pio_got, gcb, UDI_PCI_BAR_0 + 4, 0, 16,
				    bm_list, NELEM(bm_list),
				    UDI_PIO_LITTLE_ENDIAN, 0, 0);
			return;
		}
		rd->init_i++;
		h = UDI_NULL_PIO_HANDLE;
		/* FALLTHROUGH */
	case 5:
		rd->bm = h;
		if (rd->native_isr) {
			udi_pio_map(bind_pio_got, gcb, UDI_PCI_CONFIG_SPACE, 0,
				    256, isr_cfg_list, NELEM(isr_cfg_list),
				    UDI_PIO_LITTLE_ENDIAN, 0, 0);
			return;
		}
		if (rd->have_bm) {
			udi_pio_map(bind_pio_got, gcb, UDI_PCI_BAR_0 + 4, 0, 16,
				    isr_bm_list, NELEM(isr_bm_list),
				    UDI_PIO_LITTLE_ENDIAN, 0, 0);
			return;
		}
		rd->init_i++;
		h = UDI_NULL_PIO_HANDLE;
		/* FALLTHROUGH */
	default:
		rd->isr = h;
		if (!rd->have_bm) {
			bind_intr(rd);
			return;
		}
		udi_dma_constraints_attr_set(bind_constraints, gcb,
			rd->constraints, attrs, NELEM(attrs), 0);
		return;
	}
}

static void
bind_constraints(udi_cb_t *gcb, udi_dma_constraints_t c, udi_status_t st)
{
	ata_rdata_t *rd = gcb->context;

	if (st != UDI_OK) {
		bind_fail(rd, st);
		return;
	}
	rd->constraints = c;
	rd->init_i = 0;
	udi_dma_mem_alloc(bind_dma_got, gcb, c, UDI_DMA_IN | UDI_DMA_OUT |
			  UDI_DMA_LITTLE_ENDIAN, 1, ATA_PAGE, 0);
}

/* per channel: the PRD page, then ATA_NBB bounce pages */
static void
bind_dma_got(udi_cb_t *gcb, udi_dma_handle_t h, void *mem, udi_size_t gap,
	     udi_boolean_t single, udi_scgth_t *sg, udi_boolean_t must_swap)
{
	ata_rdata_t *rd = gcb->context;
	ata_chan_t *ch = rd->ch[rd->init_i / (1 + ATA_NBB)];
	udi_ubit32_t k = rd->init_i % (1 + ATA_NBB);
	ata_page_t *g = k == 0 ? &ch->prd : &ch->bb[k - 1];

	(void)gap; (void)must_swap;
	g->dmah = h;			/* the final cleanup frees it */
	if (mem == NULL || !single || sg->scgth_num_elements != 1 ||
	    !(sg->scgth_format & UDI_SCGTH_32) ||
	    sg->scgth_elements.el32p[0].block_length < ATA_PAGE ||
	    (sg->scgth_elements.el32p[0].block_busaddr & (ATA_PAGE - 1))) {
		udi_debug_printf("ata: DMA page %d unusable\n",
				 (int)rd->init_i);
		bind_fail(rd, UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	g->va = mem;
	g->bus = sg->scgth_elements.el32p[0].block_busaddr;
	if (++rd->init_i < ATA_NCH * (1 + ATA_NBB)) {
		udi_dma_mem_alloc(bind_dma_got, gcb, rd->constraints,
				  UDI_DMA_IN | UDI_DMA_OUT |
				  UDI_DMA_LITTLE_ENDIAN, 1, ATA_PAGE, 0);
		return;
	}
	bind_intr(rd);
}

static void
bind_intr(ata_rdata_t *rd)
{
	if (rd->isr == UDI_NULL_PIO_HANDLE) {
		bind_event_cb(rd->bind_gcb, NULL);
		return;
	}
	udi_channel_spawn(bind_intr_channel, rd->bind_gcb,
			  rd->bind_gcb->channel, 0, ATA_OPS_IRQ, rd);
}

static void
bind_intr_channel(udi_cb_t *gcb, udi_channel_t ch)
{
	ata_rdata_t *rd = gcb->context;

	rd->intr_channel = ch;
	udi_cb_alloc(bind_intr_attach, gcb, ATA_CB_INTR, gcb->channel);
}

static void
bind_intr_attach(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	ata_rdata_t *rd = gcb->context;
	udi_intr_attach_cb_t *a = UDI_MCB(new_cb, udi_intr_attach_cb_t);

	a->interrupt_idx = 0;
	a->min_event_pend = 2;
	a->preprocessing_handle = rd->isr;
	udi_intr_attach_req(a);
}

static void
ata_intr_attach_ack(udi_intr_attach_cb_t *cb, udi_status_t st)
{
	ata_rdata_t *rd = UDI_GCB(cb)->context;

	udi_cb_free(UDI_GCB(cb));
	if (st != UDI_OK) {
		/* the tick finds every completion: run polled */
		udi_debug_printf("ata: no interrupt (%d), polling\n", (int)st);
		bind_event_cb(rd->bind_gcb, NULL);
		return;
	}
	rd->isr = UDI_NULL_PIO_HANDLE;	/* the bridge's now */
	rd->intr_attached = TRUE;
	rd->n_intr_event_cb = 0;
	udi_cb_alloc(bind_event_cb, rd->bind_gcb, ATA_CB_INTR_EVENT,
		     rd->intr_channel);
}

/* interrupt event CBs, then the tick, then the probe */
static void
bind_event_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	ata_rdata_t *rd = gcb->context;

	if (new_cb != NULL) {
		udi_intr_event_rdy(UDI_MCB(new_cb, udi_intr_event_cb_t));
		if (++rd->n_intr_event_cb < ATA_NUM_INTR_EVENT_CBS) {
			udi_cb_alloc(bind_event_cb, gcb, ATA_CB_INTR_EVENT,
				     rd->intr_channel);
			return;
		}
	}
	tick_run(rd);
	rd->probe_ch = 0;
	rd->ch[0]->pb_step = PB_DEVCTL;
	probe_step(rd->ch[0]);
}

static void
ata_bus_unbind_ack(udi_bus_bind_cb_t *cb)
{
	ata_rdata_t *rd = UDI_GCB(cb)->context;
	udi_mgmt_cb_t *m = rd->dmgmt_cb;

	rd->dmgmt_cb = NULL;
	udi_debug_printf("ata: unbound\n");
	udi_devmgmt_ack(m, 0, UDI_OK);
}

static void
ata_intr_detach_ack(udi_intr_detach_cb_t *cb)
{
	ata_rdata_t *rd = UDI_GCB(cb)->context;

	udi_cb_free(UDI_GCB(cb));
	rd->intr_attached = FALSE;
	unbind_quiet(rd);
}

/* ---- init tables ----------------------------------------------------------- */

static udi_mgmt_ops_t ata_mgmt_ops = {
	ata_usage_ind,
	ata_enumerate_req,
	ata_devmgmt_req,
	ata_final_cleanup_req
};

static udi_bus_device_ops_t ata_bus_dev_ops = {
	ata_bus_channel_event_ind,
	ata_bus_bind_ack,
	ata_bus_unbind_ack,
	ata_intr_attach_ack,
	ata_intr_detach_ack
};

static udi_intr_handler_ops_t ata_intr_ops = {
	ata_intr_channel_event_ind,
	ata_intr_event_ind
};

static udi_scsi_hd_ops_t ata_scsi_ops = {
	ata_scsi_channel_event_ind,
	ata_scsi_bind_req,
	ata_scsi_unbind_req,
	ata_scsi_io_req,
	ata_scsi_ctl_req,
	ata_scsi_event_res
};

static const udi_ubit8_t ata_flags[8] = { 0 };

static udi_primary_init_t ata_primary_init = {
	&ata_mgmt_ops,
	ata_flags,		/* mgmt op flags */
	0,			/* mgmt scratch */
	ATA_N_ATTR,		/* enumeration attr list length */
	sizeof (ata_rdata_t),
	0,			/* child data */
	0			/* per-parent paths */
};

static udi_ops_init_t ata_ops_init_list[] = {
	{ ATA_OPS_DEV, ATA_META_BUS, UDI_BUS_DEVICE_OPS_NUM, 0,
	  (udi_ops_vector_t *)&ata_bus_dev_ops, ata_flags },
	{ ATA_OPS_SCSI, ATA_META_SCSI, UDI_SCSI_HD_OPS_NUM,
	  sizeof (ata_child_t), (udi_ops_vector_t *)&ata_scsi_ops, ata_flags },
	{ ATA_OPS_IRQ, ATA_META_BUS, UDI_BUS_INTR_HANDLER_OPS_NUM, 0,
	  (udi_ops_vector_t *)&ata_intr_ops, ata_flags },
	{ 0 }
};

static udi_cb_init_t ata_cb_init_list[] = {
	{ ATA_CB_BUS_BIND, ATA_META_BUS, UDI_BUS_BIND_CB_NUM, 0, 0, NULL },
	{ ATA_CB_INTR, ATA_META_BUS, UDI_BUS_INTR_ATTACH_CB_NUM, 0, 0, NULL },
	{ ATA_CB_INTR_EVENT, ATA_META_BUS, UDI_BUS_INTR_EVENT_CB_NUM, 0, 0,
	  NULL },
	{ ATA_CB_INTR_DETACH, ATA_META_BUS, UDI_BUS_INTR_DETACH_CB_NUM, 0, 0,
	  NULL },
	{ 0 }
};

static udi_gcb_init_t ata_gcb_init_list[] = {
	{ ATA_CB_GCB, 0 },
	{ 0 }
};

udi_init_t udi_init_info = {
	&ata_primary_init,
	NULL,			/* secondary regions */
	ata_ops_init_list,
	ata_cb_init_list,
	ata_gcb_init_list,
	NULL			/* cb_select_list */
};
