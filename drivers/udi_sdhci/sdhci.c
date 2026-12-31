/*
 * drivers/udi_sdhci/sdhci.c -- UDI driver for SD Host Controllers
 * (SD Host Controller Simplified Specification 3.00, "SDHCI"), as a
 * udi_x_mmc host (meta/mmc/udi_x_mmc.h, 0.9 draft).
 *
 * Parent: the bus bridge (udi_bridge).  PCI (class 08:05, QEMU
 *         sdhci-pci 1b36:0007): register set UDI_PCI_BAR_0 is slot 0's
 *         256-byte register file, interrupt 0 its line.  Or the platform
 *         bus (meta/platform/udi_x_platform.h, 0.9 draft): register set 0
 *         is the node's first `reg' entry, interrupt 0 its first
 *         interrupt; plat_clock_frequency gives the base clock when the
 *         capabilities do not (required on Tegra20 SDMMC1, uSDHC and
 *         Aspeed).
 * Child:  one per slot (only slot 0 is driven): mmc_kind "slot",
 *         mmc_slot 0, mmc_removable TRUE; the slot's driver binds with
 *         udi_x_mmc and this driver serves cmd_req, ios_req and
 *         event_ind.
 *
 * Written from the SD Host Controller Simplified Specification 3.00
 * and the SD Physical Layer Simplified Specification.  The BCM2835
 * quirks were confirmed against NetBSD's bcm2835_emmc.c / sdhc.c and
 * Linux's sdhci-iproc.c (hardware facts and quirk names only); no code
 * was copied from any of them (PROVENANCE.md).  Strict ISO C90, one
 * region, no busy loops: every wait is a udi_timer callback or a
 * bounded PIO-list poll of a few register reads.
 *
 * Register access.  All register traffic goes through one PIO trans list
 * (vm_list) that interprets a small script the region writes into its
 * memory: 32/16/8-bit writes, 32-bit reads, read-modify-write, read and
 * write-1-to-clear, POLL ((reg & mask) == value, a few reads per round,
 * a 1 ms timer between rounds, bounded), WAIT n ms, and the PIO data
 * moves (REP_IN / REP_OUT of whole blocks between the Buffer Data Port
 * and a 2 KiB area of the same memory).  Every read is a 32-bit read of
 * the containing word (the region shifts), so only writes differ between
 * ordinary controllers and the BCM2835.
 *
 * Transfer modes (bind-time choice, -DSDHCI_FORCE_PIO /
 * -DSDHCI_FORCE_SDMA override): ADMA2 with 32-bit descriptors when the
 * capabilities offer it, else SDMA, else PIO.  DMA never touches the
 * client's buffers: SD_DATA_PAGES (16) own 4 KiB DMA pages are the
 * bounce area (64 KiB per command), filled with udi_buf_read before a
 * write and copied out with udi_buf_write after a read; udi_dma_sync is
 * called on each page around the transfer.  ADMA2: one descriptor per
 * page (the pages are not contiguous) in a 17th page.  SDMA: one page
 * per command (max_blocks 8 at 512 bytes), with the buffer boundary at
 * 512 KiB so a transfer never pauses: resuming a paused SDMA transfer
 * by rewriting the system address did not work on QEMU 8.2's
 * sdhci-pci (the address write was ignored and a DAT reset did not
 * clear the paused transfer), and with 4 KiB DMA objects the boundary
 * pause is the only way to span pages.  PIO: Buffer Read/Write Ready, a
 * few blocks per trans.
 *
 * Commands run one at a time from a FIFO (max_req SD_QD cmd_reqs,
 * ios_reqs in the same queue).  Every phase has a udi_timer bound
 * (command 1 s; data/busy timeout_ms or 1 s read / 3 s write and R1b,
 * plus the transfer time at the current clock).  After any error the
 * CMD and/or DAT state machines are reset (bounded); a data command with
 * DATA_F_STOP (or SET_COUNT) then gets a CMD12 of its own.  DATA_F_STOP
 * is Auto CMD12; DATA_F_SET_COUNT is Auto CMD23 (spec 3.00, ADMA2 or
 * PIO: ARGUMENT2 is the SDMA address register) or a CMD23 of our own.
 *
 * Interrupts.  The preprocessing list reads the Normal and Error
 * Interrupt Status (one 32-bit read at 0x30), clears what it read
 * (write 1 to clear) and returns a 16-bit summary: normal status bits
 * 7..0 in 7..0, error bits 6..0 in 14..8, bit 15 = any other error.
 * The overrun entry (no event cb) masks the signal enables instead, so
 * no status is lost.  A 10 ms tick (100 ms while idle) runs a status
 * scan (read-and-clear 0x30, Present State, signal enables restored), so
 * the driver also works with a polled ISR or no interrupt at all.
 *
 * Card detect: Present State Card Inserted (and Card State Stable, once
 * the controller has shown it implements it), debounced: a level must
 * hold SD_CD_DEBOUNCE_MS (100 ms) before it counts.  Every edge
 * increments slot_gen and sends (or coalesces) the one event cb.  A
 * removal aborts the running command (CMD/DAT reset, STAT_NO_CARD) and
 * fails the queued ones (STAT_CARD_CHANGED, or STAT_NO_CARD for
 * slot_gen 0).  Write protect: Present State
 * bit 19 (0 = protected).
 *
 * BCM2835 (compatible "brcm,bcm2835-sdhci": the Arasan SDHCI of the
 * Raspberry Pi 1 / Zero, often called "emmc").  Each quirk is a bit of
 * sd_rdata_t.quirks, chosen by compatible; -DSDHCI_QUIRKS_ADD=mask and
 * -DSDHCI_QUIRKS_DEL=mask add or remove bits for tests.
 *   QK_32BIT    (a) only 32-bit register accesses work.  8/16-bit
 *               writes become a read-modify-write of the containing
 *               word; Transfer Mode (0x0C) is never written alone: it
 *               is held and written with Command (0x0E) as one 32-bit
 *               write to 0x0C, and Block Size + Block Count as one
 *               write to 0x04.  (Reads are 32-bit for every controller.)
 *   QK_WDELAY   (b) back-to-back register writes can be lost while the
 *               card clock is slow: a UDI_PIO_DELAY of SD_WDELAY_US
 *               (6 us, > 2 SD clocks at 400 kHz) follows every register
 *               write while the clock is <= 400 kHz (or stopped).
 *   QK_HOSTCAPS (c) the capability registers are not to be trusted: the
 *               base clock is plat_clock_frequency (50 MHz if absent),
 *               3.3 V only, 4-bit, high speed, max block 512, no DMA
 *               (PIO only; the BCM2835's SDHCI has no usable internal
 *               DMA and its external DMA engine is not driven here).
 *   QK_NO_HS_BIT (d) the high-speed enable bit must never be set (the
 *               timing is accepted, the bit is not written).
 *   QK_TMO_SDCLK (e) the data timeout counter counts SD clocks, not
 *               TMCLK: the counter is programmed to its maximum (0xE),
 *               as for every controller here, and the driver's own
 *               timers bound every data phase.
 *   QK_NO_CD    (f) card detect is not wired on the Pi 1 (CD is GPIO 47,
 *               not the controller's pin): no CAP_CD, no CAP_WP, the
 *               insertion/removal interrupts are not enabled, and
 *               ST_PRESENT is always reported.
 *   QK_NO_PWR0  (from NetBSD's SDHC_FLAG_NO_PWR0) Power Control is never
 *               written to 0 (bus power off); powering off stops the
 *               clock and reports the slot unpowered.
 *   QK_NO_WP    (every platform node, not only the BCM2835) Present
 *               State write protect is not trusted: no CAP_WP, ST_WP
 *               never set (DT disable-wp / wp-inverted / wp-gpios
 *               would be the proper source once they reach drivers).
 *   (g)         note only: the SD pins (GPIO 48-53) are shared with the
 *               bcm2835-sdhost controller; the firmware / device tree
 *               must route them to ALT3 for this controller.  Nothing
 *               here changes pin muxing.
 *
 * Other platform controllers (sd_compat[]):
 *   QK_USDHC    (NXP i.MX6 / i.MX7 uSDHC) the SDHCI registers with the
 *               differences listed in sdhci_reg.h: only 32-bit accesses,
 *               Transfer Mode in a register of its own (MIX_CTRL), other
 *               Host Control bits, another clock divider and no Power
 *               Control (the board supplies the slot at 3.3 V).  All of
 *               them are in s_pair, s_hctl, s_power, s_reset, s_clk_on,
 *               s_clk_off, clk_div and the enables.  ADMA2 only.
 *   QK_CDNS     (Cadence SD4HC) the slot's registers start at 0x200,
 *               behind the controller's own.  The PHY is put in SD and
 *               legacy MMC mode (HRS06), so MMC high speed is not
 *               offered.
 *   QK_NO_BUSY_IRQ no Transfer Complete is guaranteed after a command
 *               with busy: DAT0 and Command Inhibit (DAT) in Present
 *               State tell, at once and then on every tick.  If one
 *               does come, the next command may be under way: that of a
 *               data command counts once Present State agrees.
 *   QK_PLAT_CLOCK plat_clock_frequency overrides the base clock of the
 *               capabilities.
 *   QK_DIV_V2, QK_DIV_V3 (Aspeed) the divider is that of SDHCI 2.00, but
 *               at least 2, or that of 3.00, whatever the version says.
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
 * THIS SOFTWARE IS PROVIDED BY THE AUTHORS ``AS IS'' AND ANY EXPRESS OR
 * IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED
 * WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
 * DISCLAIMED.  IN NO EVENT SHALL THE AUTHORS BE LIABLE FOR ANY DIRECT,
 * INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES
 * (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
 * SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION)
 * HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT,
 * STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING
 * IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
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
#ifndef UDI_X_MMC_VERSION
#define UDI_X_MMC_VERSION	0x091
#endif
#include <udi.h>
#include <udi_physio.h>
#include <udi_pci.h>
#include <udi_x_mmc.h>
#include "sdhci_reg.h"

/* ---- configuration ---------------------------------------------------- */

#ifndef SDHCI_QUIRKS_ADD
#define SDHCI_QUIRKS_ADD	0
#endif
#ifndef SDHCI_QUIRKS_DEL
#define SDHCI_QUIRKS_DEL	0
#endif

#define SD_QD			4	/* cmd_reqs accepted outstanding */
#define SD_QMAX			8	/* queue slots (cmd + ios) */
#define SD_PAGE			4096
#define SD_DATA_PAGES		16	/* 64 KiB bounce area */
#define SD_NPAGES		(SD_DATA_PAGES + 1)	/* + ADMA2 table */
#define SD_MAX_BLK_LEN		512
#define SD_TICK_MS		10
#define SD_IDLE_TICKS		10	/* scan every 100 ms when idle */
#define SD_CD_DEBOUNCE_MS	100
#define SD_CMD_TMO_MS		1000	/* command phase */
#define SD_READ_TMO_MS		1000	/* defaults */
#define SD_WRITE_TMO_MS		3000
#define SD_RESET_MS		100	/* CMD/DAT/ALL reset */
#define SD_INHIBIT_MS		500	/* CMD/DAT inhibit before a command */
#define SD_CLK_STABLE_MS	150
#define SD_POWER_MS		20	/* supply ramp after bus power */
#define SD_WDELAY_US		6	/* QK_WDELAY */
#define SD_PIO_POLLS		16	/* buffer-ready reads per block */
#define SD_BCM_CLOCK		50000000UL

/* meta, ops and cb indices (udiprops.txt) */
#define SD_META_BUS		1
#define SD_META_MMC		2
#define SD_OPS_BUS		1
#define SD_OPS_MMC		2
#define SD_OPS_IRQ		3
#define SD_CB_BUSBIND		1
#define SD_CB_INTR		2
#define SD_CB_INTR_EVENT	3
#define SD_CB_DETACH		4
#define SD_CB_MMC_EVENT		5
#define SD_CB_GCB		6
#define SD_N_INTR_EVENT		4

/* quirks */
#define QK_32BIT		0x0001
#define QK_WDELAY		0x0002
#define QK_HOSTCAPS		0x0004
#define QK_NO_HS_BIT		0x0008
#define QK_TMO_SDCLK		0x0010
#define QK_NO_CD		0x0020
#define QK_NO_PWR0		0x0040
#define QK_NO_WP		0x0080	/* write protect not trusted */
#define QK_TEGRA20		0x0100	/* Paz00 platform slot policy */
#define QK_USDHC		0x0200
#define QK_CDNS			0x0400
#define QK_NO_BUSY_IRQ		0x0800
#define QK_PLAT_CLOCK		0x1000
#define QK_DIV_V2		0x2000
#define QK_DIV_V3		0x4000
#define QK_ERR004536		0x8000	/* i.MX6Q, see bind_regs */
#define QK_BCM2835		(QK_32BIT | QK_WDELAY | QK_HOSTCAPS | \
				 QK_NO_HS_BIT | QK_TMO_SDCLK | QK_NO_CD | \
				 QK_NO_PWR0)
#define QK_IMX			(QK_USDHC | QK_NO_BUSY_IRQ | QK_PLAT_CLOCK | \
				 QK_TMO_SDCLK | QK_NO_HS_BIT | QK_NO_PWR0)

/* platform controllers, by `compatible' or `compatible1' */
static const struct {
	const char	*name;
	unsigned	quirks;
} sd_compat[] = {
	{ "brcm,bcm2835-sdhci", QK_BCM2835 },
	{ "fsl,imx6q-usdhc", QK_IMX | QK_ERR004536 },
	{ "fsl,imx6ul-usdhc", QK_IMX },
	{ "fsl,imx7d-usdhc", QK_IMX },
	/* The timeout counter runs on the SD clock, and Transfer Complete
	 * does not follow a command whose card was never busy. */
	{ "samsung,exynos4210-sdhci", QK_NO_BUSY_IRQ | QK_TMO_SDCLK |
	  QK_NO_HS_BIT | QK_PLAT_CLOCK },
	{ "aspeed,ast2400-sdhci", QK_PLAT_CLOCK | QK_DIV_V2 },
	{ "aspeed,ast2500-sdhci", QK_PLAT_CLOCK | QK_DIV_V2 },
	{ "aspeed,ast2600-sdhci", QK_PLAT_CLOCK | QK_DIV_V3 },
	{ "nuvoton,npcm750-sdhci", QK_PLAT_CLOCK },
	{ "microchip,mpfs-sd4hc", QK_CDNS }
};

/* transfer modes */
#define M_PIO			0
#define M_SDMA			1
#define M_ADMA2			2

/* interrupt enables */
#define SD_NIS_EN		(SDHCI_NIS_CC | SDHCI_NIS_TC | SDHCI_NIS_DMA | \
				 SDHCI_NIS_BWR | SDHCI_NIS_BRR | \
				 SDHCI_NIS_INS | SDHCI_NIS_REM)
#define SD_EIS_OTHER		0x8000	/* summary bit from the ISR */
/* status bits a command start clears (normal 5..0, every error) */
#define SD_CLR_CMD		(((udi_ubit32_t)(SDHCI_EIS_ALL | \
				 USDHC_EIS_DMA) << 16) | 0x003F)

/* ---- PIO register script engine ---------------------------------------- */

/* script ops (entry: op, offset, a, b; 16 bytes) */
#define OP_END		0
#define OP_W32		1	/* [off] = a */
#define OP_W16		2
#define OP_W8		3
#define OP_R32		4	/* a = [off] */
#define OP_POLL		5	/* until ([off] & a) == b */
#define OP_RMW		6	/* [off] = [off] & a | b (32-bit) */
#define OP_WAIT		7	/* back to the region for a ms */
#define OP_RCLR		8	/* a = [off]; [off] = a & b */
#define OP_PIORD	9	/* b blocks of a words: data port -> mem[off] */
#define OP_PIOWR	10	/* b blocks of a words: mem[off] -> data port */

#define VM_HDR		16	/* pc, poll reads, write delay, spare */
#define VM_MAXENT	24
#define VM_DATA		512	/* PIO data area */
#define VM_DATA_LEN	2048
#define VM_MEMSIZE	(VM_DATA + VM_DATA_LEN)
#define VM_POLL_LOOPS	8

#define VM_DONE		0
#define VM_WAITING	1
#define VM_POLL_OUT	2
#define VM_PIO_WAIT	3
#define VM_BADOP	4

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
#define AND(r, s)	{ UDI_PIO_AND + (r), B4, (s) }
#define OR(r, s)	{ UDI_PIO_OR + (r), B4, (s) }
#define ADD(r, s)	{ UDI_PIO_ADD + (r), B4, (s) }
#define SUB(r, s)	{ UDI_PIO_SUB + (r), B4, (s) }
#define SHL(r, n)	{ UDI_PIO_SHIFT_LEFT + (r), B4, (n) }
#define SHR(r, n)	{ UDI_PIO_SHIFT_RIGHT + (r), B4, (n) }
#define LABEL(n)	{ UDI_PIO_LABEL, 0, (n) }
#define BR(n)		{ UDI_PIO_BRANCH, 0, (n) }
#define SKIPNZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_NZ }
#define SKIPZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_Z }
#define ENDI(v)		{ UDI_PIO_END_IMM, B2, (v) }
#define ENDR(r)		{ UDI_PIO_END, B2, (r) }
#define INI(r, ra)	{ UDI_PIO_IN_IND + (r), B4, (ra) }
#define OUTI(r, ra, sz)	{ UDI_PIO_OUT_IND + (r), (sz), (ra) }
#define DELAY(us)	{ UDI_PIO_DELAY, 0, (us) }
#define STSCR(r)	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, (r) }

/* labels of vm_list */
#define L_FETCH		10
#define L_W32		11
#define L_W16		12
#define L_W8		13
#define L_R32		14
#define L_POLL		15
#define L_POLL1		16
#define L_RMW		17
#define L_WAIT		18
#define L_RCLR		19
#define L_PIORD		20
#define L_PRPOLL	21
#define L_PRGO		22
#define L_PIOWR		23
#define L_PWPOLL	24
#define L_PWGO		25
#define L_PIOSAVE	26
#define L_POSTW		27
#define L_END		28

/*
 * R7 = pc (byte offset of the next entry), R6 = memory address, R0 op,
 * R1 offset, R2 a, R3 b, R4 and R5 scratch.  The header: [0] pc, [1]
 * reads per POLL round, [2] nonzero: delay after each register write.
 */
static udi_pio_trans_t vm_list[] = {
	IMM(R6, 0), LDM(R6, R7),
	LABEL(L_FETCH),
	MOV(R6, R7), LDM(R6, R0),
	ADDI(R6, 4), LDM(R6, R1),
	ADDI(R6, 4), LDM(R6, R2),
	ADDI(R6, 4), LDM(R6, R3),
	ADDI(R7, 16), ADDI(R6, MINUS(4)),	/* R6 = &entry.a */
	SKIPNZ(R0), BR(L_END),
	ADDI(R0, MINUS(1)), SKIPNZ(R0), BR(L_W32),
	ADDI(R0, MINUS(1)), SKIPNZ(R0), BR(L_W16),
	ADDI(R0, MINUS(1)), SKIPNZ(R0), BR(L_W8),
	ADDI(R0, MINUS(1)), SKIPNZ(R0), BR(L_R32),
	ADDI(R0, MINUS(1)), SKIPNZ(R0), BR(L_POLL),
	ADDI(R0, MINUS(1)), SKIPNZ(R0), BR(L_RMW),
	ADDI(R0, MINUS(1)), SKIPNZ(R0), BR(L_WAIT),
	ADDI(R0, MINUS(1)), SKIPNZ(R0), BR(L_RCLR),
	ADDI(R0, MINUS(1)), SKIPNZ(R0), BR(L_PIORD),
	ADDI(R0, MINUS(1)), SKIPNZ(R0), BR(L_PIOWR),
	ENDI(VM_BADOP),

	LABEL(L_W32), OUTI(R2, R1, B4), BR(L_POSTW),
	LABEL(L_W16), OUTI(R2, R1, B2), BR(L_POSTW),
	LABEL(L_W8), OUTI(R2, R1, B1), BR(L_POSTW),
	LABEL(L_R32), INI(R2, R1), STM(R6, R2), BR(L_FETCH),

	LABEL(L_POLL),
	IMM(R6, 4), LDM(R6, R5),
	LABEL(L_POLL1),
	INI(R4, R1), AND(R4, R2), SUB(R4, R3),
	SKIPNZ(R4), BR(L_FETCH),
	ADDI(R5, MINUS(1)), SKIPZ(R5), BR(L_POLL1),
	IMM(R6, 0), STM(R6, R7), ENDI(VM_POLL_OUT),

	LABEL(L_RMW),
	INI(R4, R1), AND(R4, R2), OR(R4, R3), OUTI(R4, R1, B4),
	BR(L_POSTW),

	LABEL(L_WAIT),
	IMM(R6, 0), STM(R6, R7), ENDI(VM_WAITING),

	LABEL(L_RCLR),
	INI(R4, R1), STM(R6, R4), AND(R4, R3), OUTI(R4, R1, B4),
	BR(L_POSTW),

	/* PIO read: per block, wait (a few reads) for Buffer Read Enable,
	 * then a words from the data port to mem[R1] */
	LABEL(L_PIORD),
	SKIPNZ(R3), BR(L_FETCH),
	IMM(R5, SD_PIO_POLLS),
	LABEL(L_PRPOLL),
	IMM(R0, SDHCI_PRESENT_STATE), INI(R4, R0),
	ANDI(R4, SDHCI_PS_BUF_RD_EN), SKIPZ(R4), BR(L_PRGO),
	ADDI(R5, MINUS(1)), SKIPZ(R5), BR(L_PRPOLL),
	BR(L_PIOSAVE),
	LABEL(L_PRGO),
	IMM(R0, SDHCI_BUFFER), MOV(R4, R2),
	{ UDI_PIO_REP_IN_IND, B4,
	  UDI_PIO_REP_ARGS(UDI_PIO_MEM, R1, 1, R0, 0, R4) },
	MOV(R5, R2), SHL(R5, 2), ADD(R1, R5),
	ADDI(R3, MINUS(1)), BR(L_PIORD),

	LABEL(L_PIOWR),
	SKIPNZ(R3), BR(L_FETCH),
	IMM(R5, SD_PIO_POLLS),
	LABEL(L_PWPOLL),
	IMM(R0, SDHCI_PRESENT_STATE), INI(R4, R0),
	ANDI(R4, SDHCI_PS_BUF_WR_EN), SKIPZ(R4), BR(L_PWGO),
	ADDI(R5, MINUS(1)), SKIPZ(R5), BR(L_PWPOLL),
	BR(L_PIOSAVE),
	LABEL(L_PWGO),
	IMM(R0, SDHCI_BUFFER), MOV(R4, R2),
	{ UDI_PIO_REP_OUT_IND, B4,
	  UDI_PIO_REP_ARGS(UDI_PIO_MEM, R1, 1, R0, 0, R4) },
	MOV(R5, R2), SHL(R5, 2), ADD(R1, R5),
	ADDI(R3, MINUS(1)), BR(L_PIOWR),

	/* not ready: progress back into the entry, pc back to it */
	LABEL(L_PIOSAVE),
	ADDI(R6, MINUS(4)), STM(R6, R1),
	ADDI(R6, 8), STM(R6, R3),
	ADDI(R7, MINUS(16)), IMM(R6, 0), STM(R6, R7),
	ENDI(VM_PIO_WAIT),

	LABEL(L_POSTW),
	IMM(R6, 8), LDM(R6, R4),
	SKIPNZ(R4), BR(L_FETCH),
	DELAY(SD_WDELAY_US),
	BR(L_FETCH),

	LABEL(L_END),
	ENDI(VM_DONE)
};

/*
 * Interrupt preprocessing.  0: arm (no event).  1, 2: read both status
 * registers at once; 0 or all ones (gone) is not ours; else clear what
 * was read and hand the summary (see the top comment) to the region.
 * 3 (overrun, no event cb): mask the signal enables so the line drops,
 * clear nothing; the region's next scan reads the status and restores
 * the enables.
 */
static udi_pio_trans_t isr_list[] = {
	IMM(R0, UDI_INTR_NO_EVENT), IMM(R1, 0), STSCR(R0),
	ENDI(0),
	LABEL(1), LABEL(2),
	IMM(R1, SDHCI_INT_STATUS), IMM(R0, 0), INI(R0, R1),
	SKIPNZ(R0), BR(9),
	MOV(R2, R0), ADDI(R2, 1), SKIPNZ(R2), BR(9),
	OUTI(R0, R1, B4),
	MOV(R2, R0), ANDI(R2, 0x00FF),
	MOV(R3, R0), SHR(R3, 8), ANDI(R3, 0x7F00), OR(R2, R3),
	MOV(R3, R0), SHR(R3, 23), SKIPZ(R3), ORI(R2, SD_EIS_OTHER),
	SKIPNZ(R2), BR(8),
	ENDR(R2),
	LABEL(3),
	IMM(R1, SDHCI_INT_STATUS), IMM(R0, 0), INI(R0, R1),
	SKIPNZ(R0), BR(9),
	MOV(R2, R0), ADDI(R2, 1), SKIPNZ(R2), BR(9),
	IMM(R1, SDHCI_SIGNAL_ENABLE), IMM(R0, 0), OUTI(R0, R1, B4),
	LABEL(8),
	IMM(R0, UDI_INTR_NO_EVENT), IMM(R1, 0), STSCR(R0),
	ENDI(0),
	LABEL(9),
	IMM(R0, UDI_INTR_UNCLAIMED), IMM(R1, 0), STSCR(R0),
	ENDI(0)
};

/* QK_CDNS: the card mode back to SD, which boot code may have changed */
static udi_pio_trans_t cdns_list[] = {
	IMM(R1, 0),
	INI(R0, R1),
	SHR(R0, CDNS_HRS06_MODE_BITS), SHL(R0, CDNS_HRS06_MODE_BITS),
	OUTI(R0, R1, B4),
	ENDI(0)
};

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))

/* ---- state ---------------------------------------------------------------- */

struct sd_rdata;
typedef void sd_next_t(struct sd_rdata *rd, udi_status_t st);

typedef struct {
	struct sd_rdata	*rd;
	udi_ubit32_t	child_ID;
} sd_chan_t;

typedef struct {
	udi_dma_handle_t h;
	udi_ubit8_t	*va;
	udi_ubit32_t	bus;
} sd_page_t;

/* request phases */
enum {
	P_NONE, P_PREP, P_SBC, P_SBC_WAIT, P_ISSUE, P_CMD_WAIT, P_RESP,
	P_DATA_WAIT, P_RESET, P_STOP, P_STOP_WAIT, P_FINISH, P_IOS
};

/* the request in progress */
typedef struct {
	udi_x_mmc_cmd_cb_t *cmd;
	udi_x_mmc_ios_cb_t *ios;
	int		ph;
	udi_status_t	st;		/* first error */
	udi_status_t	abort_st;	/* NO_CARD / TERMINATED wanted */
	udi_boolean_t	aborted;	/* abort_st applied */
	udi_boolean_t	in_cb;		/* sync / buf_write chain running */
	udi_boolean_t	sent;		/* the main command was issued */
	udi_boolean_t	data, write, busy, multi;
	udi_boolean_t	auto12, auto23, sbc, stop, stop_on_err;
	udi_boolean_t	data_err;	/* error in the data phase */
	udi_boolean_t	no_stop;
	udi_boolean_t	tc_seen, stop_cc, in_stop;
	udi_boolean_t	tc_sure;	/* Present State confirms it */
	udi_boolean_t	tmr_on, expired;
	udi_boolean_t	pio_stall;
	udi_ubit16_t	tm, cr;
	udi_ubit32_t	total;
	udi_ubit32_t	data_ms;
	int		npg, sync_i;
	udi_ubit32_t	remain;		/* Block Count after an error */
	udi_boolean_t	remain_ok;
	/* PIO */
	udi_ubit32_t	pio_next;	/* blocks given to chunks */
	udi_ubit32_t	pio_done;	/* blocks through the data port */
	udi_ubit32_t	ck_n, ck_left, ck_off;
	udi_ubit32_t	buf_off;	/* bytes put into data_buf */
	udi_ubit32_t	put_n;
	sd_next_t	*put_next;
	udi_ubit16_t	ent;		/* script entry of interest */
	/* ios: the new settings */
	udi_boolean_t	n_powered;
	udi_ubit8_t	n_pwr, n_hctl;
	udi_ubit32_t	n_clk_hz;
	udi_ubit16_t	n_clk_bits;
	udi_boolean_t	n_need74;
	udi_ubit16_t	ent_pwr;
} sd_req_t;

enum { C_NONE, C_BINDING, C_BOUND, C_UNBINDING };

typedef struct sd_rdata {
	udi_init_context_t init_context;

	/* parent, bring-up */
	udi_cb_t	*active_cb;
	udi_bus_bind_cb_t *bind_cb;
	udi_dma_constraints_t constraints;
	udi_boolean_t	have_constraints;
	udi_buf_path_t	path;
	udi_boolean_t	have_path;
	udi_pio_handle_t pio, isr, cdns;
	udi_ubit32_t	*vm;			/* script + PIO data area */
	udi_cb_t	*eng_gcb, *tick_gcb, *tmo_gcb, *aux_gcb;
	udi_channel_t	intr_chan;
	udi_boolean_t	intr_attached;
	int		n_event;
	int		init_i;
	udi_boolean_t	hw_up;			/* bind finished */
	udi_ubit8_t	attr[64];

	/* platform */
	udi_boolean_t	platform;
	udi_ubit32_t	plat_clock;
	udi_ubit32_t	reg0_size;
	udi_ubit32_t	reg_base;		/* the slot in register set 0 */
	udi_ubit32_t	pci_id;
	unsigned	quirks;

	/* hardware */
	udi_ubit32_t	ver, caps, caps_hi;
	unsigned	spec;			/* SDHCI_SPEC_* */
	udi_ubit32_t	base_hz, tmo_khz;
	udi_boolean_t	dto_off;		/* DATA_TIMEOUT error disabled */
	int		mode;			/* M_* */
	udi_ubit32_t	ocr_avail, f_min, f_max;
	udi_ubit32_t	mmc_caps;
	sd_page_t	pg[SD_NPAGES];
	int		npages;			/* allocated */

	/* the engine */
	udi_boolean_t	eng_busy;
	udi_ubit16_t	n_ent;
	udi_ubit32_t	poll_ms;
	udi_ubit16_t	eng_result;
	sd_next_t	*eng_next;

	/* slot */
	udi_boolean_t	powered;
	udi_ubit8_t	pwr;			/* Power Control value */
	udi_ubit8_t	hctl;			/* Host Control 1 */
	udi_ubit32_t	clk_hz;			/* 0: SD clock stopped */
	udi_ubit16_t	clk_bits;		/* Clock Control divider bits */
	udi_ubit8_t	width;
	udi_boolean_t	need74;			/* clocks owed after power-on */
	udi_boolean_t	present, wp;
	udi_ubit32_t	slot_gen;
	udi_boolean_t	cds_works;		/* Card State Stable seen */
	udi_boolean_t	cd_pending;
	udi_boolean_t	cd_level;
	udi_ubit32_t	cd_t0;
	udi_ubit32_t	pstate;
	udi_ubit16_t	nis, eis;		/* accumulated status */
	udi_ubit32_t	detail;

	/* ticks and scans */
	udi_boolean_t	tick_on;
	udi_ubit32_t	ticks;
	udi_boolean_t	scan_due;
	udi_boolean_t	in_kick, kick_again;

	/* requests */
	udi_cb_t	*q[SD_QMAX];
	udi_boolean_t	q_ios[SD_QMAX];
	int		qh, qn;
	int		n_cmd;			/* cmd_reqs not yet acked */
	sd_req_t	r;

	/* child */
	int		child;
	udi_channel_t	child_chan;
	udi_x_mmc_info_cb_t *child_cb;		/* bind or unbind waiting */
	udi_x_mmc_event_cb_t *ev_cb;		/* home; NULL while out */
	udi_boolean_t	ev_out, ev_pending;
	udi_boolean_t	unb_off;		/* unbind power-off done */

	/* management */
	udi_mgmt_cb_t	*unbind_mgmt;
	int		td;			/* teardown stage */
	int		enum_pos;
} sd_rdata_t;

/* region data within UDI_MIN_ALLOC_LIMIT */
typedef char sd_rdata_fits[sizeof (sd_rdata_t) <= 4000 ? 1 : -1];

static void kick(sd_rdata_t *rd);
static void sd_scan_done(sd_rdata_t *rd, udi_status_t st);

/* ---- small helpers -------------------------------------------------------- */

static void
put16le(udi_ubit8_t *p, udi_ubit32_t v)
{
	p[0] = (udi_ubit8_t)v;
	p[1] = (udi_ubit8_t)(v >> 8);
}

static void
put32le(udi_ubit8_t *p, udi_ubit32_t v)
{
	put16le(p, v);
	put16le(p + 2, v >> 16);
}

static const char *
mode_name(int m)
{
	return m == M_ADMA2 ? "ADMA2" : m == M_SDMA ? "SDMA" : "PIO";
}

static udi_ubit8_t
slot_state(sd_rdata_t *rd)
{
	return (udi_ubit8_t)((rd->present ? UDI_X_MMC_ST_PRESENT : 0) |
			     (rd->wp ? UDI_X_MMC_ST_WP : 0) |
			     (rd->powered ? UDI_X_MMC_ST_POWERED : 0));
}

/* ---- script building --------------------------------------------------------- */

static void
s_begin(sd_rdata_t *rd)
{
	rd->n_ent = 0;
}

static udi_ubit16_t
s_op(sd_rdata_t *rd, udi_ubit32_t op, udi_ubit32_t off, udi_ubit32_t a,
     udi_ubit32_t b)
{
	udi_ubit32_t *w;

	udi_assert(rd->n_ent < VM_MAXENT - 1);
	w = rd->vm + VM_HDR / 4 + 4 * rd->n_ent;
	w[0] = op;
	w[1] = off;
	w[2] = a;
	w[3] = b;
	return rd->n_ent++;
}

static udi_ubit32_t
s_val(sd_rdata_t *rd, udi_ubit16_t i)
{
	return rd->vm[VM_HDR / 4 + 4 * i + 2];
}

static udi_ubit32_t
s_valb(sd_rdata_t *rd, udi_ubit16_t i)
{
	return rd->vm[VM_HDR / 4 + 4 * i + 3];
}

#define W32(rd, o, v)	s_op((rd), OP_W32, (o), (v), 0)
#define R32(rd, o)	s_op((rd), OP_R32, (o), 0, 0)
#define POLL(rd, o, m, x) s_op((rd), OP_POLL, (o), (m), (x))
#define WAIT(rd, ms)	s_op((rd), OP_WAIT, 0, (ms), 0)

/* an 8- or 16-bit register write: a read-modify-write of the word on
 * controllers that only take 32-bit accesses (QK_32BIT) */
static void
s_wn(sd_rdata_t *rd, udi_ubit32_t off, udi_ubit32_t v, int bytes)
{
	udi_ubit32_t sh = 8 * (off & 3);
	udi_ubit32_t m = (bytes == 1 ? 0xFFUL : 0xFFFFUL) << sh;

	if (rd->quirks & QK_32BIT) {
		s_op(rd, OP_RMW, off & ~3UL, ~m, (v << sh) & m);
		return;
	}
	s_op(rd, bytes == 1 ? OP_W8 : OP_W16, off, v, 0);
}

#define W16(rd, o, v)	s_wn((rd), (o), (v), 2)
#define W8(rd, o, v)	s_wn((rd), (o), (v), 1)

/* Block Size + Block Count, Transfer Mode + Command (the last write
 * starts the command): one 32-bit write each under QK_32BIT */
static void
s_pair(sd_rdata_t *rd, udi_ubit32_t off, udi_ubit16_t lo, udi_ubit16_t hi)
{
	if (rd->quirks & QK_USDHC) {
		if (off == SDHCI_TRANSFER_MODE) {
			W32(rd, USDHC_MIX_CTRL, USDHC_MIX_ONE | lo);
			lo = 0;
			/* this one wants to be told that CMD12 is an abort */
			if ((hi & SDHCI_CMD_IDX(63)) == SDHCI_CMD_IDX(12))
				hi |= SDHCI_CMD_TYPE_ABORT;
		}
		W32(rd, off, (udi_ubit32_t)lo | ((udi_ubit32_t)hi << 16));
		return;
	}
	if (rd->quirks & QK_32BIT) {
		W32(rd, off, (udi_ubit32_t)lo | ((udi_ubit32_t)hi << 16));
		return;
	}
	s_op(rd, OP_W16, off, lo, 0);
	s_op(rd, OP_W16, off + 2, hi, 0);
}

/* Host Control 1, v in the standard layout */
static void
s_hctl(sd_rdata_t *rd, udi_ubit8_t v)
{
	if (rd->quirks & QK_USDHC) {
		W32(rd, SDHCI_HOST_CONTROL, USDHC_PROT_BASE |
		    ((v & SDHCI_HCTL_4BIT) ? USDHC_PROT_4BIT : 0) |
		    ((v & SDHCI_HCTL_DMA_MASK) == SDHCI_HCTL_ADMA32 ?
		     USDHC_PROT_ADMA2 : 0));
		return;
	}
	W8(rd, SDHCI_HOST_CONTROL, v);
}

static void
s_power(sd_rdata_t *rd, udi_ubit8_t v)
{
	if (!(rd->quirks & QK_USDHC))
		W8(rd, SDHCI_POWER_CONTROL, v);
}

/* Software Reset; the caller polls for its end */
static void
s_reset(sd_rdata_t *rd, udi_ubit32_t bits)
{
	if (rd->quirks & QK_USDHC) {
		W32(rd, SDHCI_CLOCK_CONTROL, USDHC_SYS_BASE | rd->clk_bits |
		    bits << 24);
		return;
	}
	W8(rd, SDHCI_SOFTWARE_RESET, bits);
}

/* the SD clock off, the divider kept */
static void
s_clk_off(sd_rdata_t *rd)
{
	if (rd->quirks & QK_USDHC) {
		s_op(rd, OP_RMW, USDHC_VEND_SPEC,
		     ~(udi_ubit32_t)USDHC_VEND_FRC_SDCLK, 0);
		POLL(rd, SDHCI_PRESENT_STATE, USDHC_PS_SDOFF, USDHC_PS_SDOFF);
		return;
	}
	W16(rd, SDHCI_CLOCK_CONTROL, rd->clk_bits | SDHCI_CLK_INT_EN);
}

/* the SD clock on, with these divider bits */
static void
s_clk_on(sd_rdata_t *rd, udi_ubit16_t bits)
{
	if (rd->quirks & QK_USDHC) {
		W32(rd, SDHCI_CLOCK_CONTROL, USDHC_SYS_BASE | bits);
		POLL(rd, SDHCI_PRESENT_STATE, USDHC_PS_SDSTB, USDHC_PS_SDSTB);
		/* Without this it only runs during commands, and a card needs
		 * clocks before the first. */
		s_op(rd, OP_RMW, USDHC_VEND_SPEC, 0xFFFFFFFFUL,
		     USDHC_VEND_FRC_SDCLK);
		return;
	}
	W16(rd, SDHCI_CLOCK_CONTROL, bits | SDHCI_CLK_INT_EN);
	POLL(rd, SDHCI_CLOCK_CONTROL, SDHCI_CLK_INT_STABLE,
	     SDHCI_CLK_INT_STABLE);
	W16(rd, SDHCI_CLOCK_CONTROL, bits | SDHCI_CLK_INT_EN | SDHCI_CLK_SD_EN);
}

/* ---- the engine ----------------------------------------------------------------- */

static void eng_trans_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st,
			   udi_ubit16_t result);

static void
eng_resume(udi_cb_t *gcb)
{
	sd_rdata_t *rd = gcb->context;

	udi_pio_trans(eng_trans_done, gcb, rd->pio, 0, NULL, rd->vm);
}

static void
eng_wait(sd_rdata_t *rd, udi_ubit32_t ms)
{
	udi_time_t t;

	t.seconds = ms / 1000;
	t.nanoseconds = (ms % 1000) * 1000000UL;
	udi_timer_start(eng_resume, rd->eng_gcb, t);
}

static void
eng_trans_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st,
	       udi_ubit16_t result)
{
	sd_rdata_t *rd = gcb->context;
	sd_next_t *next;

	(void)buf;
	rd->eng_result = VM_DONE;
	if (st == UDI_OK && result == VM_WAITING) {
		eng_wait(rd, rd->vm[rd->vm[0] / 4 - 2]);
		return;
	}
	if (st == UDI_OK && result == VM_POLL_OUT) {
		if (rd->poll_ms > 0) {
			rd->poll_ms--;
			rd->vm[0] -= 16;		/* that POLL again */
			eng_wait(rd, 1);
			return;
		}
		st = UDI_STAT_TIMEOUT;
	} else if (st == UDI_OK && result == VM_PIO_WAIT) {
		rd->eng_result = VM_PIO_WAIT;
	} else if (st == UDI_OK && result != VM_DONE) {
		udi_debug_printf("sdhci: register script failed (%u)\n",
				 (unsigned)result);
		st = UDI_STAT_HW_PROBLEM;
	}
	next = rd->eng_next;
	rd->eng_busy = FALSE;
	rd->eng_next = NULL;
	next(rd, st);
}

/* run the built script: next(rd, status) when it ends; POLLs may take
 * poll_ms 1 ms rounds in all */
static void
eng_run(sd_rdata_t *rd, udi_ubit32_t poll_ms, sd_next_t *next)
{
	udi_assert(!rd->eng_busy);
	s_op(rd, OP_END, 0, 0, 0);
	rd->vm[0] = VM_HDR;
	rd->vm[1] = VM_POLL_LOOPS;
	rd->vm[2] = (rd->quirks & QK_WDELAY) && rd->clk_hz <= 400000;
	rd->vm[3] = 0;
	rd->eng_busy = TRUE;
	rd->poll_ms = poll_ms;
	rd->eng_next = next;
	udi_pio_trans(eng_trans_done, rd->eng_gcb, rd->pio, 0, NULL, rd->vm);
}

/* ---- interrupt status bookkeeping ----------------------------------------------- */

/* the preprocessing summary to raw bits */
static void
merge_packed(sd_rdata_t *rd, udi_ubit16_t r)
{
	rd->nis |= (udi_ubit16_t)(r & 0xFF);
	rd->eis |= (udi_ubit16_t)((r >> 8) & 0x7F);
	if (r & SD_EIS_OTHER)
		rd->eis |= SD_EIS_OTHER;
}

static void
merge_raw(sd_rdata_t *rd, udi_ubit32_t v)
{
	rd->nis |= (udi_ubit16_t)(v & 0x7FFF);
	rd->eis |= (udi_ubit16_t)((v >> 16) & SDHCI_EIS_ALL);
	if ((v >> 16) & ~(udi_ubit32_t)SDHCI_EIS_ALL & 0xFFFF)
		rd->eis |= SD_EIS_OTHER;	/* vendor bits */
}

/* Status enables stay active during polling. */
static udi_ubit32_t
int_enables(sd_rdata_t *rd)
{
	udi_ubit32_t n = SD_NIS_EN;
	udi_ubit32_t e = (rd->quirks & QK_USDHC) ? USDHC_EIS_ALL :
		SDHCI_EIS_ALL;

	if (rd->quirks & QK_NO_CD)
		n &= ~(udi_ubit32_t)(SDHCI_NIS_INS | SDHCI_NIS_REM);
	return n | ((e &
		~(rd->dto_off ? SDHCI_EIS_DATA_TIMEOUT : 0)) << 16);
}

static udi_ubit32_t
sig_enables(sd_rdata_t *rd)
{
	udi_ubit32_t n = int_enables(rd);

	if (!rd->intr_attached)
		return 0;
	/* Mask spurious Tegra20 signals only. Keep the corresponding
	 * status bits enabled for polling and software deadlines. */
	if (rd->quirks & QK_TEGRA20)
		n &= ~((udi_ubit32_t)(SDHCI_EIS_CMD_CRC |
				      SDHCI_EIS_CMD_TIMEOUT) << 16);
	return n;
}

/*
 * The longest data/busy phase the hardware data timeout counter allows
 * at its maximum (0xE: 2^27 cycles of TMCLK, or of the SD clock with
 * QK_TMO_SDCLK), in ms; 0 if unknown.
 */
static udi_ubit32_t
hw_dto_ms(sd_rdata_t *rd)
{
	udi_ubit32_t khz = (rd->quirks & QK_TMO_SDCLK) ? rd->clk_hz / 1000 :
		rd->tmo_khz;

	return khz == 0 ? 0 : (udi_ubit32_t)(1UL << 27) / khz;
}

/* ---- events and card detect --------------------------------------------------------- */

static void
ev_send(sd_rdata_t *rd)
{
	udi_x_mmc_event_cb_t *cb;

	if (rd->child != C_BOUND)
		return;
	if (rd->ev_cb == NULL) {
		rd->ev_pending = TRUE;		/* coalesced */
		return;
	}
	cb = rd->ev_cb;
	rd->ev_cb = NULL;
	rd->ev_out = TRUE;
	rd->ev_pending = FALSE;
	cb->event = UDI_X_MMC_EV_CARD;
	cb->state = slot_state(rd);
	cb->reserved[0] = cb->reserved[1] = 0;
	cb->slot_gen = rd->slot_gen;
	udi_x_mmc_event_ind(cb);
}

static void q_fail_removed(sd_rdata_t *rd);

/* a Present State reading: debounce card detect, track write protect */
static void
cd_update(sd_rdata_t *rd, udi_ubit32_t ps)
{
	udi_boolean_t raw, wp;

	rd->pstate = ps;
	if (rd->quirks & QK_NO_CD)
		return;
	if (ps & SDHCI_PS_CARD_STABLE)
		rd->cds_works = TRUE;
	raw = (ps & SDHCI_PS_CARD_INSERTED) != 0;
	if (rd->cds_works && !(ps & SDHCI_PS_CARD_STABLE)) {
		rd->cd_pending = TRUE;		/* bouncing: wait */
		rd->cd_t0 = rd->ticks;
	} else if (raw == rd->present) {
		rd->cd_pending = FALSE;
	} else if (!rd->cd_pending || raw != rd->cd_level) {
		rd->cd_pending = TRUE;
		rd->cd_level = raw;
		rd->cd_t0 = rd->ticks;
	} else if ((rd->ticks - rd->cd_t0) * SD_TICK_MS >=
		   SD_CD_DEBOUNCE_MS) {
		rd->cd_pending = FALSE;
		rd->present = raw;
		if (++rd->slot_gen == 0)
			rd->slot_gen = 1;
		udi_debug_printf("sdhci: card %s (slot_gen %u)\n",
				 raw ? "inserted" : "removed",
				 (unsigned)rd->slot_gen);
		rd->wp = raw && !(rd->quirks & QK_NO_WP) &&
			!(ps & SDHCI_PS_WP_LEVEL);
		if (!raw) {
			if (rd->r.cmd != NULL && rd->r.abort_st == UDI_OK)
				rd->r.abort_st = UDI_X_MMC_STAT_NO_CARD;
			q_fail_removed(rd);
		}
		ev_send(rd);
		return;
	}
	wp = rd->present && !(rd->quirks & QK_NO_WP) &&
		!(ps & SDHCI_PS_WP_LEVEL);
	if (wp != rd->wp) {
		rd->wp = wp;
		ev_send(rd);
	}
}

/* ---- ticks and scans ------------------------------------------------------------------ */

static void
scan_start(sd_rdata_t *rd)
{
	rd->scan_due = FALSE;
	s_begin(rd);
	s_op(rd, OP_RCLR, SDHCI_INT_STATUS, 0, 0xFFFFFFFFUL);
	R32(rd, SDHCI_PRESENT_STATE);
	if (rd->intr_attached)
		W32(rd, SDHCI_SIGNAL_ENABLE, sig_enables(rd));
	eng_run(rd, 0, sd_scan_done);
}

static void
sd_scan_done(sd_rdata_t *rd, udi_status_t st)
{
	udi_boolean_t was = rd->in_kick;

	/* cd_update may ack requests and send the event: the client's
	 * re-entrant calls only flag a kick until the state is settled */
	rd->in_kick = TRUE;
	if (st == UDI_OK) {
		merge_raw(rd, s_val(rd, 0));
		cd_update(rd, s_val(rd, 1));
	}
	rd->r.pio_stall = FALSE;
	rd->in_kick = was;
	if (was)
		rd->kick_again = TRUE;
	else
		kick(rd);
}

static void
tick(void *context, udi_ubit32_t nmissed)
{
	sd_rdata_t *rd = context;
	udi_boolean_t active = rd->r.cmd != NULL || rd->r.ios != NULL ||
		rd->qn > 0 || rd->cd_pending;

	rd->ticks += 1 + nmissed;
	if (active || rd->ticks % SD_IDLE_TICKS == 0) {
		rd->scan_due = TRUE;
		rd->r.pio_stall = FALSE;
		kick(rd);
	}
}

/* ---- requests: common ------------------------------------------------------------------ */

static void
tmr_fire(udi_cb_t *gcb)
{
	sd_rdata_t *rd = gcb->context;

	rd->r.tmr_on = FALSE;
	rd->r.expired = TRUE;
	kick(rd);
}

static void
tmr_stop(sd_rdata_t *rd)
{
	if (rd->r.tmr_on) {
		udi_timer_cancel(rd->tmo_gcb);
		rd->r.tmr_on = FALSE;
	}
	rd->r.expired = FALSE;
}

static void
tmr_arm(sd_rdata_t *rd, udi_ubit32_t ms)
{
	udi_time_t t;

	tmr_stop(rd);
	t.seconds = ms / 1000;
	t.nanoseconds = (ms % 1000) * 1000000UL;
	rd->r.tmr_on = TRUE;
	udi_timer_start(tmr_fire, rd->tmo_gcb, t);
}

static void
q_push(sd_rdata_t *rd, udi_cb_t *gcb, udi_boolean_t ios)
{
	int i = (rd->qh + rd->qn) % SD_QMAX;

	rd->q[i] = gcb;
	rd->q_ios[i] = ios;
	rd->qn++;
}

/* complete a command that was never started (nothing sent) */
static void
cmd_ack_now(sd_rdata_t *rd, udi_x_mmc_cmd_cb_t *cb, udi_status_t st)
{
	cb->resp[0] = cb->resp[1] = cb->resp[2] = cb->resp[3] = 0;
	cb->done = 0;
	cb->stop_resp = 0;
	cb->detail = 0;
	rd->n_cmd--;
	udi_x_mmc_cmd_ack(cb, st);
}

static void
ios_ack_now(sd_rdata_t *rd, udi_x_mmc_ios_cb_t *cb, udi_status_t st)
{
	cb->clock = rd->clk_hz;
	cb->state = slot_state(rd);
	cb->slot_gen = rd->slot_gen;
	udi_x_mmc_ios_ack(cb, st);
}

/*
 * A removal edge: queued commands fail: the old
 * generation -> CARD_CHANGED, generation 0 -> NO_CARD.  ios requests
 * stay queued.
 */
static void
q_fail_removed(sd_rdata_t *rd)
{
	udi_cb_t *keep[SD_QMAX];
	udi_boolean_t keep_ios[SD_QMAX];
	udi_x_mmc_cmd_cb_t *fail[SD_QMAX];
	int nk = 0, nf = 0, i;

	while (rd->qn > 0) {
		udi_cb_t *g = rd->q[rd->qh];
		udi_boolean_t io = rd->q_ios[rd->qh];

		rd->qh = (rd->qh + 1) % SD_QMAX;
		rd->qn--;
		if (io) {
			keep_ios[nk] = TRUE;
			keep[nk++] = g;
		} else {
			fail[nf++] = UDI_MCB(g, udi_x_mmc_cmd_cb_t);
		}
	}
	for (i = 0; i < nk; i++)
		q_push(rd, keep[i], keep_ios[i]);
	for (i = 0; i < nf; i++)
		cmd_ack_now(rd, fail[i], fail[i]->slot_gen != 0 ?
			    UDI_X_MMC_STAT_CARD_CHANGED :
			    UDI_X_MMC_STAT_NO_CARD);
}

/* every queued request fails (unbind) */
static void
q_fail_all(sd_rdata_t *rd, udi_status_t st)
{
	while (rd->qn > 0) {
		udi_cb_t *g = rd->q[rd->qh];
		udi_boolean_t io = rd->q_ios[rd->qh];

		rd->qh = (rd->qh + 1) % SD_QMAX;
		rd->qn--;
		if (io)
			ios_ack_now(rd, UDI_MCB(g, udi_x_mmc_ios_cb_t), st);
		else
			cmd_ack_now(rd, UDI_MCB(g, udi_x_mmc_cmd_cb_t), st);
	}
}

/* ---- clock --------------------------------------------------------------------------- */

static udi_boolean_t
div_v3(sd_rdata_t *rd)
{
	return (rd->quirks & QK_DIV_V3) ||
		(rd->spec >= SDHCI_SPEC_300 && !(rd->quirks & QK_DIV_V2));
}

/* the divider for at most `hz': Clock Control bits, *actual set */
static udi_ubit16_t
clk_div(sd_rdata_t *rd, udi_ubit32_t hz, udi_ubit32_t *actual)
{
	udi_ubit32_t n, d;

	if (rd->quirks & QK_USDHC) {
		/* base / (n * d), n a power of two 1..256, d 1..16.  The
		 * whole divider rounded up, then the smallest n that leaves
		 * d in its range: it has the finest steps. */
		udi_ubit32_t all = rd->base_hz / hz +
			(rd->base_hz % hz != 0);

		for (n = 1; n < 256 && all > 16 * n; n <<= 1)
			;
		d = all / n + (all % n != 0);
		if (d > 16)
			d = 16;
		*actual = rd->base_hz / (n * d);
		return USDHC_SYS_DIV(n, d);
	}
	if (div_v3(rd)) {
		/* 10-bit divided clock: base / 2N (N = 0: base) */
		if (hz >= rd->base_hz) {
			*actual = rd->base_hz;
			return 0;
		}
		n = (rd->base_hz + 2 * hz - 1) / (2 * hz);
		if (n > SDHCI_DIV_MAX_V3)
			n = SDHCI_DIV_MAX_V3;
		*actual = rd->base_hz / (2 * n);
		return (udi_ubit16_t)(SDHCI_CLK_DIV_LO(n) | SDHCI_CLK_DIV_HI(n));
	}
	/* 8-bit: base / d, d a power of two 1..256, written as d / 2 */
	for (n = (rd->quirks & QK_DIV_V2) ? 2 : 1;
	     n < SDHCI_DIV_MAX_V2 && rd->base_hz / n > hz; n <<= 1)
		;
	*actual = rd->base_hz / n;
	return SDHCI_CLK_DIV_LO(n >> 1);
}

/* ---- commands: validation and preparation ------------------------------------------------ */

/* the data limit: SDMA moves one page per command (see the top) */
static udi_ubit32_t
max_bytes(sd_rdata_t *rd)
{
	return rd->mode == M_SDMA ? SD_PAGE :
		(udi_ubit32_t)SD_DATA_PAGES * SD_PAGE;
}

static udi_status_t
cmd_check(sd_rdata_t *rd, udi_x_mmc_cmd_cb_t *cb)
{
	udi_ubit32_t total;

	if (rd->child != C_BOUND)
		return UDI_STAT_TERMINATED;
	if (cb->slot_gen != 0 && cb->slot_gen != rd->slot_gen)
		return UDI_X_MMC_STAT_CARD_CHANGED;
	if ((rd->mmc_caps & UDI_X_MMC_CAP_CD) && !rd->present)
		return UDI_X_MMC_STAT_NO_CARD;
	if (!rd->powered || rd->clk_hz == 0)
		return UDI_STAT_INVALID_STATE;
	/* malformed (or beyond the bind ack's limits): NOT_UNDERSTOOD; a
	 * response type or mode this host lacks: NOT_SUPPORTED
	 * (META_CATALOGUE.md 1.3) */
#ifdef TEGRA_EMMC_RO
	/* Privileged commands and extra data phases are never forwarded,
	 * even if a future slot client requests them. */
	if (cb->data_flags & ~UDI_X_MMC_DATA_F_STOP)
		return UDI_STAT_NOT_SUPPORTED;
	switch (cb->opcode) {
	case 0: case 1: case 2: case 3: case 7: case 9: case 12: case 13:
		if (cb->data != UDI_X_MMC_DATA_NONE || cb->data_flags ||
		    (!cb->opcode && cb->arg))
			return UDI_STAT_NOT_SUPPORTED;
		break;
	case 6:
		/* the 8-bit bus, high speed and power class 3: volatile, and nothing else */
		if (cb->data != UDI_X_MMC_DATA_NONE || cb->data_flags ||
		    cb->resp_type != UDI_X_MMC_RSP_R1B ||
		    (cb->arg != 0x03b70200UL && cb->arg != 0x03b90100UL &&
		     cb->arg != 0x03bb0300UL))
			return UDI_STAT_NOT_SUPPORTED;
		break;
	case 8: case 17: case 18:
		if (cb->data != UDI_X_MMC_DATA_READ || cb->blksz != 512 ||
		    (cb->opcode != 18 && (cb->blocks != 1 || cb->data_flags)) ||
		    (cb->opcode == 8 && cb->arg))
			return UDI_STAT_NOT_SUPPORTED;
		break;
#ifdef TEGRA_EMMC_RW
	case 24: case 25:
		/* the platform decides which sectors may be written */
		if (cb->data != UDI_X_MMC_DATA_WRITE || cb->blksz != 512 ||
		    (cb->opcode == 24 && (cb->blocks != 1 || cb->data_flags)))
			return UDI_STAT_NOT_SUPPORTED;
		break;
#endif
	default:
		return UDI_STAT_NOT_SUPPORTED;
	}
#endif
	if (cb->opcode > 63 || cb->data > UDI_X_MMC_DATA_WRITE)
		return UDI_STAT_NOT_UNDERSTOOD;
	if (cb->resp_type > UDI_X_MMC_RSP_R7)
		return UDI_STAT_NOT_SUPPORTED;
	if (cb->data == UDI_X_MMC_DATA_NONE)
		return UDI_OK;
	total = (udi_ubit32_t)cb->blocks * cb->blksz;
	if (cb->blksz == 0 || cb->blksz > SD_MAX_BLK_LEN ||
	    cb->blocks == 0 || cb->blocks > max_bytes(rd) / SD_MAX_BLK_LEN ||
	    total > max_bytes(rd) ||
	    cb->resp_type == UDI_X_MMC_RSP_NONE)
		return UDI_STAT_NOT_UNDERSTOOD;
	if (rd->mode == M_PIO && (cb->blksz & 3) != 0)
		return UDI_STAT_NOT_SUPPORTED;
	if (cb->data == UDI_X_MMC_DATA_WRITE &&
	    (cb->data_buf == NULL || cb->data_buf->buf_size != total))
		return UDI_STAT_NOT_UNDERSTOOD;
	return UDI_OK;
}

static udi_ubit16_t
cmd_reg(udi_ubit8_t opcode, udi_ubit8_t rt, udi_boolean_t data)
{
	udi_ubit16_t c = SDHCI_CMD_IDX(opcode);

	switch (rt) {
	case UDI_X_MMC_RSP_NONE:
		break;
	case UDI_X_MMC_RSP_R2:
		c |= SDHCI_CMD_RESP_136 | SDHCI_CMD_CRC;
		break;
	case UDI_X_MMC_RSP_R3:
		c |= SDHCI_CMD_RESP_48;
		break;
	case UDI_X_MMC_RSP_R1B:
		c |= SDHCI_CMD_RESP_48B | SDHCI_CMD_CRC | SDHCI_CMD_INDEX;
		break;
	default:	/* R1, R5, R6, R7 */
		c |= SDHCI_CMD_RESP_48 | SDHCI_CMD_CRC | SDHCI_CMD_INDEX;
		break;
	}
	if (data)
		c |= SDHCI_CMD_DATA;
	return c;
}

static void prep_sync(udi_cb_t *gcb);

/* set up a validated command; the data copied in and synced */
static void
cmd_prep(sd_rdata_t *rd, udi_x_mmc_cmd_cb_t *cb)
{
	sd_req_t *q = &rd->r;
	udi_ubit32_t k, n, est;
	udi_ubit8_t *d;

	udi_memset(q, 0, sizeof (*q));
	q->cmd = cb;
	q->st = UDI_OK;
	q->abort_st = UDI_OK;
	cb->resp[0] = cb->resp[1] = cb->resp[2] = cb->resp[3] = 0;
	cb->done = cb->stop_resp = cb->detail = 0;
	q->data = cb->data != UDI_X_MMC_DATA_NONE;
	q->write = cb->data == UDI_X_MMC_DATA_WRITE;
	q->busy = cb->resp_type == UDI_X_MMC_RSP_R1B;
	q->cr = cmd_reg(cb->opcode, cb->resp_type, q->data);
	if (q->data) {
		q->total = (udi_ubit32_t)cb->blocks * cb->blksz;
		q->multi = cb->blocks > 1 || (cb->data_flags &
			(UDI_X_MMC_DATA_F_STOP | UDI_X_MMC_DATA_F_SET_COUNT));
		q->tm = (udi_ubit16_t)(SDHCI_TM_BCNT |
			(q->multi ? SDHCI_TM_MULTI : 0) |
			(q->write ? 0 : SDHCI_TM_READ) |
			(rd->mode != M_PIO ? SDHCI_TM_DMA : 0));
		q->stop_on_err = (cb->data_flags & (UDI_X_MMC_DATA_F_STOP |
				  UDI_X_MMC_DATA_F_SET_COUNT)) != 0;
		if (cb->data_flags & UDI_X_MMC_DATA_F_SET_COUNT) {
#ifndef SDHCI_NO_AUTO_CMD23
			if (rd->spec >= SDHCI_SPEC_300 && rd->mode != M_SDMA &&
			    !(rd->quirks & QK_USDHC)) {
				q->auto23 = TRUE;
				q->tm |= SDHCI_TM_ACMD23;
			} else
#endif
				q->sbc = TRUE;
		} else if (cb->data_flags & UDI_X_MMC_DATA_F_STOP) {
#ifndef SDHCI_NO_AUTO_CMD12
			q->auto12 = TRUE;
			q->tm |= SDHCI_TM_ACMD12;
#else
			q->stop = TRUE;
#endif
		}
		/* data timeout: the client's (or the default) plus twice the
		 * transfer time at the current clock and width */
		q->data_ms = cb->timeout_ms != 0 ? cb->timeout_ms :
			q->write ? SD_WRITE_TMO_MS : SD_READ_TMO_MS;
		est = rd->clk_hz / 1000 * rd->width;
		est = est == 0 ? 60000 : q->total * 8 / est + 1;
		q->data_ms += 2 * est;
	} else if (q->busy) {
		q->data_ms = cb->timeout_ms != 0 ? cb->timeout_ms :
			SD_WRITE_TMO_MS;
	}
	q->ph = q->sbc ? P_SBC : P_ISSUE;
	if (!q->data || rd->mode == M_PIO)
		return;

	/* DMA: the pages, the ADMA2 table, then sync */
	q->npg = (int)((q->total + SD_PAGE - 1) / SD_PAGE);
	if (q->write)
		for (k = 0; k < (udi_ubit32_t)q->npg; k++) {
			n = q->total - k * SD_PAGE;
			udi_buf_read(cb->data_buf, k * SD_PAGE,
				     n > SD_PAGE ? SD_PAGE : n, rd->pg[k].va);
		}
	if (rd->mode == M_ADMA2) {
		d = rd->pg[SD_DATA_PAGES].va;
		for (k = 0; k < (udi_ubit32_t)q->npg; k++, d += 8) {
			n = q->total - k * SD_PAGE;
			put16le(d, SDHCI_ADMA2_VALID | SDHCI_ADMA2_ACT_TRAN |
				(k + 1 == (udi_ubit32_t)q->npg ?
				 SDHCI_ADMA2_END : 0));
			put16le(d + 2, n > SD_PAGE ? SD_PAGE : n);
			put32le(d + 4, rd->pg[k].bus);
		}
	}
	q->ph = P_PREP;
	q->in_cb = TRUE;
	q->sync_i = 0;
	prep_sync(rd->aux_gcb);
}

/* udi_dma_sync each page the device will read, then the table */
static void
prep_sync(udi_cb_t *gcb)
{
	sd_rdata_t *rd = gcb->context;
	sd_req_t *q = &rd->r;
	int i = q->sync_i++;

	if (q->write && i < q->npg) {
		udi_dma_sync(prep_sync, gcb, rd->pg[i].h, 0, SD_PAGE,
			     UDI_DMA_OUT);
		return;
	}
	if (i <= q->npg && rd->mode == M_ADMA2) {
		q->sync_i = q->npg + 1;
		udi_dma_sync(prep_sync, gcb, rd->pg[SD_DATA_PAGES].h, 0,
			     SD_PAGE, UDI_DMA_OUT);
		return;
	}
	q->in_cb = FALSE;
	q->ph = q->sbc ? P_SBC : P_ISSUE;
	kick(rd);
}

/* ---- commands: issue ---------------------------------------------------------------------- */

static void issued(sd_rdata_t *rd, udi_status_t st);

/* the CMD23 of our own (DATA_F_SET_COUNT without Auto CMD23) */
static void
issue_sbc(sd_rdata_t *rd)
{
	sd_req_t *q = &rd->r;

	s_begin(rd);
	POLL(rd, SDHCI_PRESENT_STATE, SDHCI_PS_CMD_INHIBIT, 0);
	W32(rd, SDHCI_INT_STATUS, SD_CLR_CMD);
	W32(rd, SDHCI_ARGUMENT, q->cmd->sbc_arg);
	s_pair(rd, SDHCI_TRANSFER_MODE, 0,
	       cmd_reg(23, UDI_X_MMC_RSP_R1, FALSE));
	rd->nis &= ~(SDHCI_NIS_CC | SDHCI_NIS_TC);
	rd->eis = 0;
	eng_run(rd, SD_INHIBIT_MS, issued);
}

static void
issue_main(sd_rdata_t *rd)
{
	sd_req_t *q = &rd->r;
	udi_x_mmc_cmd_cb_t *cb = q->cmd;
	udi_ubit32_t inh = SDHCI_PS_CMD_INHIBIT;

	if (q->data || q->busy)
		inh |= SDHCI_PS_DAT_INHIBIT;
	s_begin(rd);
	POLL(rd, SDHCI_PRESENT_STATE, inh, 0);
	if (q->data || q->busy) {
		/*
		 * A data/busy phase allowed longer than the hardware data
		 * timeout counter reaches ("at least this
		 * long"): the DATA_TIMEOUT error is disabled for it and our
		 * own timer bounds it; the next data/busy command that fits
		 * enables it again.
		 */
		udi_ubit32_t lim = hw_dto_ms(rd);
		udi_boolean_t off = lim == 0 || q->data_ms + 100 > lim;

		if (off != rd->dto_off) {
			rd->dto_off = off;
			W32(rd, SDHCI_INT_ENABLE, int_enables(rd));
			W32(rd, SDHCI_SIGNAL_ENABLE, sig_enables(rd));
		}
	}
	W32(rd, SDHCI_INT_STATUS, SD_CLR_CMD);
	if (q->data) {
		if (rd->mode == M_SDMA) {
			W32(rd, SDHCI_SDMA_ADDR, rd->pg[0].bus);
		} else if (rd->mode == M_ADMA2) {
			W32(rd, SDHCI_ADMA_ADDR, rd->pg[SD_DATA_PAGES].bus);
		}
		if (q->auto23)
			W32(rd, SDHCI_ARGUMENT2, cb->sbc_arg);
		/* (uSDHC has no boundary: the size field is wider) */
		s_pair(rd, SDHCI_BLOCK_SIZE, (udi_ubit16_t)
		       (((rd->quirks & QK_USDHC) ? 0 : SDHCI_SDMA_BOUND_512K) |
		       (cb->blksz & SDHCI_BLKSZ_MASK)),
		       (udi_ubit16_t)cb->blocks);
	}
	W32(rd, SDHCI_ARGUMENT, cb->arg);
	s_pair(rd, SDHCI_TRANSFER_MODE, q->data ? q->tm : 0, q->cr);
	rd->nis &= ~(SDHCI_NIS_CC | SDHCI_NIS_TC | SDHCI_NIS_DMA |
		     SDHCI_NIS_BRR | SDHCI_NIS_BWR);
	rd->eis = 0;
	q->sent = TRUE;
	eng_run(rd, SD_INHIBIT_MS, issued);
}

static void
issue_stop(sd_rdata_t *rd)
{
	sd_req_t *q = &rd->r;

	s_begin(rd);
	POLL(rd, SDHCI_PRESENT_STATE, SDHCI_PS_CMD_INHIBIT, 0);
	W32(rd, SDHCI_INT_STATUS, SD_CLR_CMD);
	W32(rd, SDHCI_ARGUMENT, 0);
	s_pair(rd, SDHCI_TRANSFER_MODE, 0,
	       cmd_reg(12, UDI_X_MMC_RSP_R1B, FALSE));
	rd->nis &= ~(SDHCI_NIS_CC | SDHCI_NIS_TC);
	rd->eis = 0;
	q->stop_cc = FALSE;
	q->in_stop = TRUE;
	eng_run(rd, SD_INHIBIT_MS, issued);
}

static void
rq_fail(sd_rdata_t *rd, udi_status_t st, udi_boolean_t data_phase)
{
	sd_req_t *q = &rd->r;

	if (q->st == UDI_OK) {
		q->st = st;
		q->cmd->detail = ((udi_ubit32_t)rd->eis << 16) | rd->nis;
	}
	if (data_phase)
		q->data_err = TRUE;
	q->ph = P_RESET;
}

static void
issued(sd_rdata_t *rd, udi_status_t st)
{
	sd_req_t *q = &rd->r;

	if (st != UDI_OK) {
		/* CMD/DAT inhibit never cleared */
		udi_debug_printf("sdhci: CMD%u: lines busy (present state "
				 "0x%08x), reset\n", (unsigned)(q->ph == P_SBC ?
				 23 : q->ph == P_STOP ? 12 : q->cmd->opcode),
				 (unsigned)rd->pstate);
		if (q->ph == P_STOP)
			q->no_stop = TRUE;
		if (q->ph == P_ISSUE)
			q->sent = FALSE;	/* the POLL came first */
		rq_fail(rd, UDI_STAT_HW_PROBLEM, FALSE);
		kick(rd);
		return;
	}
	switch (q->ph) {
	case P_SBC:
		q->ph = P_SBC_WAIT;
		tmr_arm(rd, SD_CMD_TMO_MS);
		break;
	case P_STOP:
		q->ph = P_STOP_WAIT;
		tmr_arm(rd, SD_WRITE_TMO_MS);
		break;
	default:
		q->ph = P_CMD_WAIT;
		tmr_arm(rd, SD_CMD_TMO_MS);
		break;
	}
	kick(rd);
}

/* ---- commands: completion steps ---------------------------------------------------------- */

static udi_status_t
map_cmd_err(udi_ubit16_t e)
{
	if ((e & (SDHCI_EIS_CMD_TIMEOUT | SDHCI_EIS_CMD_CRC)) ==
	    (SDHCI_EIS_CMD_TIMEOUT | SDHCI_EIS_CMD_CRC))
		return UDI_X_MMC_STAT_CMD_ERROR;	/* conflict */
	if (e & SDHCI_EIS_CMD_TIMEOUT)
		return UDI_X_MMC_STAT_CMD_TIMEOUT;
	if (e & SDHCI_EIS_CMD_CRC)
		return UDI_X_MMC_STAT_CMD_CRC;
	return UDI_X_MMC_STAT_CMD_ERROR;
}

static udi_status_t
map_err(udi_ubit16_t e)
{
	if (e & SDHCI_EIS_CMD_MASK)
		return map_cmd_err(e);
	if (e & SDHCI_EIS_DATA_TIMEOUT)
		return UDI_X_MMC_STAT_DATA_TIMEOUT;
	if (e & SDHCI_EIS_DATA_CRC)
		return UDI_X_MMC_STAT_DATA_CRC;
	if (e & SDHCI_EIS_CUR_LIMIT)
		return UDI_STAT_HW_PROBLEM;
	return UDI_X_MMC_STAT_DATA_ERROR;	/* end bit, ACMD, ADMA, other */
}

/* QK_NO_BUSY_IRQ: the last Present State shows that the card has let go
 * of DAT0 */
static udi_boolean_t
busy_over(sd_rdata_t *rd)
{
	udi_ubit32_t dat0 = (rd->quirks & QK_USDHC) ? USDHC_PS_DAT0 :
		SDHCI_PS_DAT0;

	return (rd->quirks & QK_NO_BUSY_IRQ) &&
		(rd->pstate & (SDHCI_PS_DAT_INHIBIT | dat0)) == dat0;
}

static void
resp_done(sd_rdata_t *rd, udi_status_t st)
{
	sd_req_t *q = &rd->r;
	udi_x_mmc_cmd_cb_t *cb = q->cmd;
	udi_ubit32_t w0, w1, w2, w3;

	if (st != UDI_OK) {
		rq_fail(rd, UDI_STAT_HW_PROBLEM, FALSE);
		kick(rd);
		return;
	}
	w0 = s_val(rd, 0);
	w1 = s_val(rd, 1);
	w2 = s_val(rd, 2);
	w3 = s_val(rd, 3);
	if (rd->quirks & QK_NO_BUSY_IRQ)
		rd->pstate = s_val(rd, 4);	/* later than the command */
	switch (cb->resp_type) {
	case UDI_X_MMC_RSP_NONE:
		break;
	case UDI_X_MMC_RSP_R2:
		/* the registers hold response bits 127..8 (CRC dropped):
		 * shift left 8 so resp[0] is bits 127..96, resp[3] bits
		 * 31..0 with 7..0 zero */
		cb->resp[0] = (w3 << 8) | (w2 >> 24);
		cb->resp[1] = (w2 << 8) | (w1 >> 24);
		cb->resp[2] = (w1 << 8) | (w0 >> 24);
		cb->resp[3] = w0 << 8;
		break;
	default:
		cb->resp[0] = w0;
		break;
	}
	if (q->data || q->busy) {
		q->ph = P_DATA_WAIT;
		tmr_arm(rd, q->data_ms + 100);
	} else {
		q->ph = P_FINISH;
	}
	kick(rd);
}

static void
read_resp(sd_rdata_t *rd)
{
	s_begin(rd);
	R32(rd, SDHCI_RESPONSE);
	R32(rd, SDHCI_RESPONSE + 4);
	R32(rd, SDHCI_RESPONSE + 8);
	R32(rd, SDHCI_RESPONSE + 12);
	if (rd->quirks & QK_NO_BUSY_IRQ)
		R32(rd, SDHCI_PRESENT_STATE);
	eng_run(rd, 0, resp_done);
}

static void
acmd_resp_done(sd_rdata_t *rd, udi_status_t st)
{
	sd_req_t *q = &rd->r;

	if (st == UDI_OK && q->auto12)
		q->cmd->stop_resp = s_val(rd, 0);
	q->ph = q->stop ? P_STOP : P_FINISH;
	kick(rd);
}

static void
stop_resp_done(sd_rdata_t *rd, udi_status_t st)
{
	if (st == UDI_OK) {
		rd->r.cmd->stop_resp = s_val(rd, 0);
		rd->pstate = s_val(rd, 1);
	} else {
		rd->pstate = 0;		/* unknown: busy_over waits for a scan */
	}
	kick(rd);
}

/* ---- PIO data -------------------------------------------------------------------------- */

static void pio_ran(sd_rdata_t *rd, udi_status_t st);
static void buf_put(sd_rdata_t *rd, const void *src, udi_ubit32_t n,
		    sd_next_t *next);

static void
pio_run(sd_rdata_t *rd)
{
	sd_req_t *q = &rd->r;
	udi_x_mmc_cmd_cb_t *cb = q->cmd;
	udi_ubit32_t per = VM_DATA_LEN / cb->blksz, n;

	if (q->ck_left == 0) {
		/* a new chunk */
		n = cb->blocks - q->pio_next;
		if (n > per)
			n = per;
		q->ck_n = q->ck_left = n;
		q->ck_off = VM_DATA;
		if (q->write)
			udi_buf_read(cb->data_buf, q->pio_next * cb->blksz,
				     n * cb->blksz, (udi_ubit8_t *)rd->vm +
				     VM_DATA);
		q->pio_next += n;
	}
	s_begin(rd);
	q->ent = s_op(rd, q->write ? OP_PIOWR : OP_PIORD, q->ck_off,
		      cb->blksz / 4, q->ck_left);
	eng_run(rd, 0, pio_ran);
}

static void
pio_put_done(sd_rdata_t *rd, udi_status_t st)
{
	(void)st;
	kick(rd);
}

static void
pio_ran(sd_rdata_t *rd, udi_status_t st)
{
	sd_req_t *q = &rd->r;
	udi_ubit32_t left, moved;

	if (st != UDI_OK) {
		rq_fail(rd, UDI_STAT_HW_PROBLEM, TRUE);
		kick(rd);
		return;
	}
	left = rd->eng_result == VM_PIO_WAIT ? s_valb(rd, q->ent) : 0;
	moved = q->ck_left - left;
#ifdef SDHCI_DEBUG
	{
		static unsigned dbg_n;

		if (dbg_n++ < 40)
			udi_debug_printf("sdhci: pio %s left %u moved %u "
					 "next %u nis %x\n", q->write ? "W" : "R",
					 (unsigned)left, (unsigned)moved,
					 (unsigned)q->pio_next, rd->nis);
	}
#endif
	q->pio_done += moved;
	q->ck_left = left;
	if (left != 0) {
		q->ck_off = rd->vm[VM_HDR / 4 + 4 * q->ent + 1];
		q->pio_stall = TRUE;	/* until an interrupt or a scan */
		kick(rd);
		return;
	}
	if (!q->write) {
		/* a chunk read: into the client's buffer */
		buf_put(rd, (udi_ubit8_t *)rd->vm + VM_DATA,
			q->ck_n * q->cmd->blksz, pio_put_done);
		return;
	}
	kick(rd);
}

/* ---- buffer output ------------------------------------------------------------------------ */

static void
buf_put_done(udi_cb_t *gcb, udi_buf_t *new_buf)
{
	sd_rdata_t *rd = gcb->context;
	sd_req_t *q = &rd->r;
	sd_next_t *next = q->put_next;

	q->cmd->data_buf = new_buf;
	q->buf_off += q->put_n;
	q->in_cb = FALSE;
	q->put_next = NULL;
	next(rd, UDI_OK);
}

/* write n bytes at buf_off of the read buffer (replacing a buffer of
 * the wrong size); next() when done */
static void
buf_put(sd_rdata_t *rd, const void *src, udi_ubit32_t n, sd_next_t *next)
{
	sd_req_t *q = &rd->r;
	udi_x_mmc_cmd_cb_t *cb = q->cmd;
	udi_buf_t *b = cb->data_buf;
	udi_size_t dlen = 0;

	if (q->buf_off == 0 && b != NULL && b->buf_size != q->total) {
		udi_buf_free(b);
		cb->data_buf = b = NULL;
	}
	if (b != NULL && b->buf_size > q->buf_off) {
		dlen = b->buf_size - q->buf_off;
		if (dlen > n)
			dlen = n;
	}
	q->put_n = n;
	q->put_next = next;
	q->in_cb = TRUE;
	udi_buf_write(buf_put_done, rd->aux_gcb, src, n, b, q->buf_off, dlen,
		      rd->path);
}

/* ---- finish ------------------------------------------------------------------------------- */

static void fin_copy(sd_rdata_t *rd, udi_status_t st);

static void
fin_ack(sd_rdata_t *rd)
{
	sd_req_t *q = &rd->r;
	udi_x_mmc_cmd_cb_t *cb = q->cmd;
	udi_status_t st = q->st;
	udi_ubit32_t hw;

	if (st == UDI_OK) {
		cb->done = q->data ? cb->blocks : 0;
	} else if (!q->data || !q->sent) {
		cb->done = 0;
	} else {
		hw = q->tc_seen ? cb->blocks : q->remain_ok &&
			q->remain <= cb->blocks ? cb->blocks - q->remain : 0;
		if (rd->mode == M_PIO) {
			udi_ubit32_t p = q->write ? q->pio_done :
				q->buf_off / cb->blksz;

			if (p < hw)
				hw = p;
		}
		/* the block in flight at the error may be bad */
		cb->done = q->tc_seen ? hw : hw > 0 ? hw - 1 : 0;
	}
	udi_memset(q, 0, sizeof (*q));
	rd->n_cmd--;
	udi_x_mmc_cmd_ack(cb, st);
}

static void
fin_sync(udi_cb_t *gcb)
{
	sd_rdata_t *rd = gcb->context;
	sd_req_t *q = &rd->r;
	int i = q->sync_i++;

	if (i < q->npg) {
		udi_dma_sync(fin_sync, gcb, rd->pg[i].h, 0, SD_PAGE,
			     UDI_DMA_IN);
		return;
	}
	q->in_cb = FALSE;
	q->sync_i = 0;
	fin_copy(rd, UDI_OK);
}

/* read data out: the DMA pages, or (PIO) zeros to the full length */
static void
fin_copy(sd_rdata_t *rd, udi_status_t st)
{
	sd_req_t *q = &rd->r;
	udi_ubit32_t n = q->total - q->buf_off;

	(void)st;
	if (n == 0) {
		fin_ack(rd);
		kick(rd);
		return;
	}
	if (rd->mode == M_PIO) {
		if (n > VM_DATA_LEN)
			n = VM_DATA_LEN;
		udi_memset((udi_ubit8_t *)rd->vm + VM_DATA, 0, n);
		buf_put(rd, (udi_ubit8_t *)rd->vm + VM_DATA, n, fin_copy);
		return;
	}
	if (n > SD_PAGE)
		n = SD_PAGE;
	buf_put(rd, rd->pg[q->buf_off / SD_PAGE].va, n, fin_copy);
}

static void
finish(sd_rdata_t *rd)
{
	sd_req_t *q = &rd->r;

	tmr_stop(rd);
	if (q->cmd->data != UDI_X_MMC_DATA_READ || q->total == 0) {
		fin_ack(rd);
		return;
	}
	if (rd->mode != M_PIO) {
		if (q->npg == 0)
			q->npg = (int)((q->total + SD_PAGE - 1) / SD_PAGE);
		q->in_cb = TRUE;
		q->sync_i = 0;
		fin_sync(rd->aux_gcb);
		return;
	}
	fin_copy(rd, UDI_OK);
}

/* ---- error recovery ------------------------------------------------------------------------ */

static void restore_start(sd_rdata_t *rd, sd_next_t *next);

static void
restore_done(sd_rdata_t *rd, udi_status_t st)
{
	if (st != UDI_OK)
		udi_debug_printf("sdhci: controller does not come back from "
				 "a reset\n");
	rd->nis = rd->eis = 0;
	rd->r.ph = P_FINISH;
	kick(rd);
}

static void
reset_done(sd_rdata_t *rd, udi_status_t st)
{
	sd_req_t *q = &rd->r;

	if (st != UDI_OK) {
		udi_debug_printf("sdhci: CMD/DAT reset did not free the lines: "
				 "full reset\n");
		q->st = UDI_STAT_HW_PROBLEM;
		restore_start(rd, restore_done);
		return;
	}
	q->remain = s_val(rd, 0) >> 16;
	q->remain_ok = TRUE;
	rd->nis &= ~(SDHCI_NIS_CC | SDHCI_NIS_TC | SDHCI_NIS_DMA |
		     SDHCI_NIS_BRR | SDHCI_NIS_BWR);
	rd->eis = 0;
	if (q->data && q->stop_on_err && q->data_err && !q->no_stop &&
	    q->abort_st == UDI_OK && !q->stop_cc) {
		q->no_stop = TRUE;	/* one CMD12 */
		q->ph = P_STOP;
	} else {
		q->ph = P_FINISH;
	}
	kick(rd);
}

static void
do_reset(sd_rdata_t *rd)
{
	sd_req_t *q = &rd->r;
	udi_ubit32_t bits = SDHCI_RESET_CMD;

	/* DAT too after anything that used (or may hold) the DAT lines */
	if (q->data || q->busy || q->data_err || q->in_stop ||
	    q->st == UDI_STAT_HW_PROBLEM)
		bits |= SDHCI_RESET_DAT;
	s_begin(rd);
	R32(rd, SDHCI_BLOCK_SIZE);
	/* one after the other: QEMU 8.2 ignores the two bits set together */
	s_reset(rd, SDHCI_RESET_CMD);
	POLL(rd, SDHCI_CLOCK_CONTROL, (udi_ubit32_t)SDHCI_RESET_CMD << 24, 0);
	if (bits & SDHCI_RESET_DAT) {
		s_reset(rd, SDHCI_RESET_DAT);
		POLL(rd, SDHCI_CLOCK_CONTROL,
		     (udi_ubit32_t)SDHCI_RESET_DAT << 24, 0);
	}
	/* the reset must leave the lines free; if not, reset everything */
	POLL(rd, SDHCI_PRESENT_STATE, (bits & SDHCI_RESET_DAT) ?
	     SDHCI_PS_CMD_INHIBIT | SDHCI_PS_DAT_INHIBIT :
	     SDHCI_PS_CMD_INHIBIT, 0);
	eng_run(rd, SD_RESET_MS, reset_done);
}

/* ---- the command state machine ------------------------------------------------------------- */

/* waiting phases: TRUE if the phase changed (look again) */
static udi_boolean_t
wait_sbc(sd_rdata_t *rd)
{
	sd_req_t *q = &rd->r;

	if (rd->eis) {
		rq_fail(rd, map_err(rd->eis), FALSE);
		return TRUE;
	}
	if (rd->nis & SDHCI_NIS_CC) {
		rd->nis &= ~SDHCI_NIS_CC;
		tmr_stop(rd);
		q->ph = P_ISSUE;
		return TRUE;
	}
	if (q->expired) {
		rd->eis |= SDHCI_EIS_CMD_TIMEOUT;
		rq_fail(rd, UDI_X_MMC_STAT_CMD_TIMEOUT, FALSE);
		return TRUE;
	}
	return FALSE;
}

static udi_boolean_t
wait_cmd(sd_rdata_t *rd)
{
	sd_req_t *q = &rd->r;

	if (rd->eis & SDHCI_EIS_CMD_MASK) {
		/* a response error on a data command: the card may have
		 * started the data phase */
		rq_fail(rd, map_cmd_err(rd->eis), q->data &&
			!(rd->eis & SDHCI_EIS_CMD_TIMEOUT));
		return TRUE;
	}
	if (rd->eis) {
		rq_fail(rd, map_err(rd->eis), TRUE);
		return TRUE;
	}
	if (rd->nis & SDHCI_NIS_CC) {
		rd->nis &= ~SDHCI_NIS_CC;
		q->ph = P_RESP;
		return TRUE;
	}
	if (q->expired) {
		udi_debug_printf("sdhci: CMD%u: no command complete in %u ms\n",
				 (unsigned)q->cmd->opcode, SD_CMD_TMO_MS);
		rq_fail(rd, UDI_X_MMC_STAT_CMD_TIMEOUT, FALSE);
		return TRUE;
	}
	return FALSE;
}

/* Present State after a Transfer Complete: that of a command with busy
 * which ended without it leaves the DAT lines in use by this one */
static void
tc_checked(sd_rdata_t *rd, udi_status_t st)
{
	if (st != UDI_OK) {
		rq_fail(rd, UDI_STAT_HW_PROBLEM, TRUE);
	} else if (!(s_val(rd, 0) & SDHCI_PS_DAT_INHIBIT)) {
		rd->nis |= SDHCI_NIS_TC;
		rd->r.tc_sure = TRUE;
	}
	kick(rd);
}

static udi_boolean_t
wait_data(sd_rdata_t *rd)
{
	sd_req_t *q = &rd->r;
	udi_x_mmc_cmd_cb_t *cb = q->cmd;
	udi_boolean_t pio_left;

	if (rd->eis) {
		rq_fail(rd, map_err(rd->eis), TRUE);
		return TRUE;
	}
	/* Some controllers (Tegra20) complete the transfer while the last
	 * block still waits in the buffer.  Move the data first: finishing
	 * early would hand out zeros as good data. */
	pio_left = q->data && rd->mode == M_PIO &&
		(q->ck_left > 0 || q->pio_next < cb->blocks);
	if (pio_left && !q->pio_stall) {
		rd->nis &= ~(SDHCI_NIS_BRR | SDHCI_NIS_BWR);
		pio_run(rd);
		return FALSE;
	}
	if (q->data && !q->tc_sure && (rd->nis & SDHCI_NIS_TC) &&
	    (rd->quirks & QK_NO_BUSY_IRQ)) {
		rd->nis &= ~SDHCI_NIS_TC;	/* our own sets it again */
		s_begin(rd);
		R32(rd, SDHCI_PRESENT_STATE);
		eng_run(rd, 0, tc_checked);
		return FALSE;
	}
	if (!pio_left && ((rd->nis & SDHCI_NIS_TC) ||
			  (!q->data && busy_over(rd)))) {
		rd->nis &= ~(SDHCI_NIS_TC | SDHCI_NIS_DMA);
		q->tc_seen = TRUE;
		tmr_stop(rd);
		if (q->auto12) {
			s_begin(rd);
			R32(rd, SDHCI_RESPONSE_ACMD);
			eng_run(rd, 0, acmd_resp_done);
			return FALSE;
		}
		q->ph = q->stop ? P_STOP : P_FINISH;
		return TRUE;
	}
	if (q->expired) {
		udi_debug_printf("sdhci: CMD%u: %s not done in %u ms\n",
				 (unsigned)cb->opcode, q->data ? "data" :
				 "busy", (unsigned)q->data_ms);
		rq_fail(rd, UDI_X_MMC_STAT_DATA_TIMEOUT, TRUE);
		return TRUE;
	}
	return FALSE;
}

static udi_boolean_t
wait_stop(sd_rdata_t *rd)
{
	sd_req_t *q = &rd->r;

	if (rd->eis || q->expired) {
		/* the CMD12 failed: no stop status */
		q->cmd->stop_resp = 0;
		q->no_stop = TRUE;
		q->stop_cc = TRUE;
		rq_fail(rd, UDI_X_MMC_STAT_DATA_ERROR, FALSE);
		return TRUE;
	}
	if (!q->stop_cc && (rd->nis & SDHCI_NIS_CC)) {
		rd->nis &= ~SDHCI_NIS_CC;
		q->stop_cc = TRUE;
		s_begin(rd);
		R32(rd, SDHCI_RESPONSE);
		R32(rd, SDHCI_PRESENT_STATE);
		eng_run(rd, 0, stop_resp_done);
		return FALSE;
	}
	if (q->stop_cc && ((rd->nis & SDHCI_NIS_TC) || busy_over(rd))) {
		rd->nis &= ~SDHCI_NIS_TC;
		q->ph = P_FINISH;
		return TRUE;
	}
	return FALSE;
}

/* abort (card removed, client unbinding): stop what is running */
static void
apply_abort(sd_rdata_t *rd)
{
	sd_req_t *q = &rd->r;

	if (q->ph == P_PREP)
		return;			/* (rq_step waits for the sync chain) */
	q->aborted = TRUE;
	q->no_stop = TRUE;
	switch (q->ph) {
	case P_SBC:
	case P_ISSUE:
		if (!q->sent && q->ph == P_ISSUE && !q->sbc) {
			q->st = q->abort_st;
			q->ph = P_FINISH;
			break;
		}
		if (q->ph == P_SBC) {
			q->st = q->abort_st;
			q->ph = P_FINISH;
			break;
		}
		/* CMD23 went out: a reset is cheap */
		rq_fail(rd, q->abort_st, FALSE);
		break;
	case P_SBC_WAIT:
	case P_CMD_WAIT:
	case P_RESP:
	case P_DATA_WAIT:
	case P_STOP_WAIT:
		q->st = UDI_OK;		/* the abort status wins */
		rq_fail(rd, q->abort_st, FALSE);
		break;
	case P_STOP:
		if (q->st == UDI_OK)
			q->st = q->abort_st;
		q->ph = P_FINISH;
		break;
	default:			/* P_PREP, P_RESET, P_FINISH */
		break;
	}
}

static udi_boolean_t ios_validate(sd_rdata_t *rd, udi_x_mmc_ios_cb_t *cb,
				  udi_status_t *st);
static void ios_start(sd_rdata_t *rd);

/* the next queued request; FALSE if none */
static udi_boolean_t
rq_next(sd_rdata_t *rd)
{
	while (rd->qn > 0) {
		udi_cb_t *g = rd->q[rd->qh];
		udi_boolean_t io = rd->q_ios[rd->qh];
		udi_status_t st;

		rd->qh = (rd->qh + 1) % SD_QMAX;
		rd->qn--;
		if (io) {
			udi_x_mmc_ios_cb_t *cb = UDI_MCB(g, udi_x_mmc_ios_cb_t);

			if (!ios_validate(rd, cb, &st)) {
				ios_ack_now(rd, cb, st);
				continue;
			}
			rd->r.ios = cb;
			rd->r.ph = P_IOS;
			return TRUE;
		} else {
			udi_x_mmc_cmd_cb_t *cb = UDI_MCB(g, udi_x_mmc_cmd_cb_t);

			st = cmd_check(rd, cb);
			if (st != UDI_OK) {
				cmd_ack_now(rd, cb, st);
				continue;
			}
			cmd_prep(rd, cb);
			return TRUE;
		}
	}
	return FALSE;
}

static void
rq_step(sd_rdata_t *rd)
{
	sd_req_t *q = &rd->r;

	for (;;) {
		if (rd->eng_busy || q->in_cb)
			return;
		if (q->cmd == NULL && q->ios == NULL) {
			if (rd->child != C_BOUND || !rq_next(rd))
				return;
			continue;
		}
		if (q->ios != NULL) {
			ios_start(rd);
			return;
		}
		if (q->abort_st != UDI_OK && !q->aborted) {
			apply_abort(rd);
			continue;
		}
		switch (q->ph) {
		case P_SBC:
			issue_sbc(rd);
			return;
		case P_SBC_WAIT:
			if (!wait_sbc(rd))
				return;
			continue;
		case P_ISSUE:
			issue_main(rd);
			return;
		case P_CMD_WAIT:
			if (!wait_cmd(rd))
				return;
			continue;
		case P_RESP:
			read_resp(rd);
			return;
		case P_DATA_WAIT:
			if (!wait_data(rd))
				return;
			continue;
		case P_STOP:
			issue_stop(rd);
			return;
		case P_STOP_WAIT:
			if (!wait_stop(rd))
				return;
			continue;
		case P_RESET:
			tmr_stop(rd);
			do_reset(rd);
			return;
		case P_FINISH:
			finish(rd);
			continue;
		default:	/* P_PREP: the sync chain runs */
			return;
		}
	}
}

/* ---- bus parameters (ios) ------------------------------------------------------------------- */

static udi_boolean_t
ios_validate(sd_rdata_t *rd, udi_x_mmc_ios_cb_t *cb, udi_status_t *st)
{
	sd_req_t *q = &rd->r;
	udi_ubit32_t hz;
	udi_ubit8_t h;

	*st = UDI_STAT_NOT_SUPPORTED;
	if (rd->child != C_BOUND) {
		*st = UDI_STAT_TERMINATED;
		return FALSE;
	}
	if (cb->power > UDI_X_MMC_POWER_ON ||
	    cb->signal != UDI_X_MMC_SIGNAL_330)
		return FALSE;
	if (cb->bus_width != 1 && cb->bus_width != 4 &&
	    !(cb->bus_width == 8 && (rd->mmc_caps & UDI_X_MMC_CAP_8BIT)))
		return FALSE;
	if (cb->timing > UDI_X_MMC_TIMING_MMC_HS ||
	    (cb->timing != UDI_X_MMC_TIMING_LEGACY &&
	     !(rd->mmc_caps & (cb->timing == UDI_X_MMC_TIMING_MMC_HS ?
			       UDI_X_MMC_CAP_MMC_HS : UDI_X_MMC_CAP_SD_HS))))
		return FALSE;
	udi_memset(q, 0, sizeof (*q));
	if (cb->power == UDI_X_MMC_POWER_ON) {
		if (cb->vdd < 7 || cb->vdd > 23 ||
		    !(rd->ocr_avail & (1UL << cb->vdd)))
			return FALSE;
		q->n_pwr = cb->vdd == 7 ? SDHCI_PWR_180 :
			cb->vdd <= 18 ? SDHCI_PWR_300 : SDHCI_PWR_330;
		q->n_powered = TRUE;
	}
	if (cb->power == UDI_X_MMC_POWER_ON && cb->clock != 0) {
		if (cb->clock < rd->f_min)
			return FALSE;
		hz = cb->clock > rd->f_max ? rd->f_max : cb->clock;
		q->n_clk_bits = clk_div(rd, hz, &q->n_clk_hz);
	}
	h = (udi_ubit8_t)(rd->hctl & ~(SDHCI_HCTL_4BIT | SDHCI_HCTL_8BIT |
				       SDHCI_HCTL_HS));
	if (cb->bus_width == 4)
		h |= SDHCI_HCTL_4BIT;
	else if (cb->bus_width == 8)
		h |= SDHCI_HCTL_8BIT;
	if (cb->timing != UDI_X_MMC_TIMING_LEGACY &&
	    !(rd->quirks & QK_NO_HS_BIT))
		h |= SDHCI_HCTL_HS;
	q->n_hctl = h;
	*st = UDI_OK;
	return TRUE;
}

static void
ios_done(sd_rdata_t *rd, udi_status_t st)
{
	sd_req_t *q = &rd->r;
	udi_x_mmc_ios_cb_t *cb = q->ios;
	udi_ubit8_t w;

	if (st == UDI_OK && q->n_powered && q->ent_pwr != 0xFFFF &&
	    !(rd->quirks & QK_NO_PWR0) &&
	    !((s_val(rd, q->ent_pwr) >> 8) & SDHCI_PWR_ON)) {
		udi_debug_printf("sdhci: the slot refused bus power\n");
		st = UDI_STAT_HW_PROBLEM;
	}
	w = cb->bus_width;
	if (st == UDI_OK) {
		rd->powered = q->n_powered;
		rd->pwr = q->n_powered ? q->n_pwr : 0;
		rd->hctl = q->n_hctl;
		rd->clk_hz = q->n_clk_hz;
		rd->clk_bits = q->n_clk_bits;
		rd->width = w;
		if (q->n_need74)
			rd->need74 = FALSE;
	} else {
		/* unknown: say the clock is stopped */
		rd->clk_hz = 0;
	}
	udi_memset(q, 0, sizeof (*q));
	ios_ack_now(rd, cb, st);
	kick(rd);
}

/* power, (voltage), width and timing, clock, in that order */
static void
ios_start(sd_rdata_t *rd)
{
	sd_req_t *q = &rd->r;
	udi_ubit32_t ms;
	udi_boolean_t pwr_change = q->n_powered != rd->powered ||
		(q->n_powered && q->n_pwr != rd->pwr);

	s_begin(rd);
	q->ent_pwr = 0xFFFF;
	/* the SD clock off before a power or divider change */
	if (rd->clk_hz != 0 && (pwr_change || q->n_clk_hz == 0 ||
				q->n_clk_bits != rd->clk_bits))
		s_clk_off(rd);
	if (pwr_change) {
		if (!q->n_powered && !(rd->quirks & QK_USDHC))
			W16(rd, SDHCI_CLOCK_CONTROL, 0);
		if (!(rd->quirks & QK_NO_PWR0) &&
		    (!q->n_powered || !(rd->quirks & QK_TEGRA20)))
			W8(rd, SDHCI_POWER_CONTROL, 0);
		if (q->n_powered) {
			if (!(rd->quirks & QK_TEGRA20))
				s_power(rd, q->n_pwr);
			s_power(rd, q->n_pwr | SDHCI_PWR_ON);
			WAIT(rd, SD_POWER_MS);
			q->ent_pwr = R32(rd, SDHCI_HOST_CONTROL);
			rd->need74 = TRUE;
		}
	}
	if (q->n_hctl != rd->hctl)
		s_hctl(rd, q->n_hctl);
	if (q->n_clk_hz != 0 && (pwr_change || rd->clk_hz == 0 ||
				 q->n_clk_bits != rd->clk_bits)) {
		s_clk_on(rd, q->n_clk_bits);
		if (rd->need74) {
			/* >= 74 clocks before the first command */
			ms = 74000UL / (q->n_clk_hz / 1000 + 1) / 1000 + 1;
			WAIT(rd, ms);
			q->n_need74 = TRUE;
		}
	}
	if (!q->n_powered)
		rd->need74 = FALSE;
	eng_run(rd, SD_CLK_STABLE_MS, ios_done);
}

/* power off and default bus settings (child bind and unbind) */
static void
s_slot_off(sd_rdata_t *rd)
{
	if (rd->quirks & QK_USDHC) {
		s_op(rd, OP_RMW, USDHC_VEND_SPEC,
		     ~(udi_ubit32_t)USDHC_VEND_FRC_SDCLK, 0);
		W32(rd, SDHCI_CLOCK_CONTROL, USDHC_SYS_BASE);
	} else {
		W16(rd, SDHCI_CLOCK_CONTROL, 0);
	}
	if (!(rd->quirks & QK_NO_PWR0))
		s_power(rd, 0);
	rd->hctl &= SDHCI_HCTL_DMA_MASK;
	s_hctl(rd, rd->hctl);
	rd->powered = FALSE;
	rd->pwr = 0;
	rd->clk_hz = 0;
	rd->clk_bits = 0;
	rd->width = 1;
	rd->need74 = FALSE;
}

/* RESET_ALL and everything programmed again from the shadows */
static void
restore_start(sd_rdata_t *rd, sd_next_t *next)
{
	s_begin(rd);
	s_reset(rd, SDHCI_RESET_ALL);
	POLL(rd, SDHCI_CLOCK_CONTROL, (udi_ubit32_t)SDHCI_RESET_ALL << 24, 0);
	W32(rd, SDHCI_INT_ENABLE, int_enables(rd));
	W32(rd, SDHCI_SIGNAL_ENABLE, sig_enables(rd));
	if (!(rd->quirks & QK_USDHC))		/* in USDHC_SYS_BASE */
		W8(rd, SDHCI_TIMEOUT_CONTROL, SDHCI_TIMEOUT_MAX);
	s_hctl(rd, rd->hctl);
	if (rd->powered) {
		s_power(rd, rd->pwr);
		s_power(rd, rd->pwr | SDHCI_PWR_ON);
		WAIT(rd, SD_POWER_MS);
	}
	if (rd->clk_hz != 0) {
		s_clk_on(rd, rd->clk_bits);
		WAIT(rd, 1);
	}
	eng_run(rd, SD_RESET_MS + SD_CLK_STABLE_MS, next);
}

/* ---- kick: what the engine does next ------------------------------------------------------- */

static void child_bind_off(sd_rdata_t *rd);
static void child_unbind_try(sd_rdata_t *rd);
static void teardown_try(sd_rdata_t *rd);

static void
kick1(sd_rdata_t *rd)
{
	if (!rd->hw_up || rd->eng_busy)
		return;
	if (rd->child == C_BINDING) {
		child_bind_off(rd);
		return;
	}
	rq_step(rd);
	if (rd->eng_busy)
		return;
	if (rd->scan_due && rd->unbind_mgmt == NULL) {
		scan_start(rd);
		return;
	}
	if (rd->child == C_UNBINDING)
		child_unbind_try(rd);
	if (!rd->eng_busy && rd->unbind_mgmt != NULL)
		teardown_try(rd);
}

static void
kick(sd_rdata_t *rd)
{
	if (rd->in_kick) {
		rd->kick_again = TRUE;
		return;
	}
	rd->in_kick = TRUE;
	do {
		rd->kick_again = FALSE;
		kick1(rd);
	} while (rd->kick_again);
	rd->in_kick = FALSE;
}

/* ---- udi_x_mmc provider ops ---------------------------------------------------------------- */

static void
sd_mmc_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

static void
fill_info(sd_rdata_t *rd, udi_x_mmc_info_cb_t *cb)
{
	cb->slot = 0;
	cb->state = slot_state(rd);
	cb->caps = rd->mmc_caps;
	cb->ocr_avail = rd->ocr_avail;
	cb->f_min = rd->f_min;
	cb->f_max = rd->f_max;
	cb->max_blocks = max_bytes(rd) / SD_MAX_BLK_LEN;
	cb->max_blk_len = SD_MAX_BLK_LEN;
	cb->slot_gen = rd->slot_gen;
	cb->meta_version = UDI_X_MMC_VERSION;
	cb->max_req = SD_QD;
	cb->n_ind = (cb->caps & UDI_X_MMC_CAP_CD) ? 1 : 0;
	cb->instance_flags = (cb->caps & UDI_X_MMC_CAP_NONREMOVABLE) ? 0 :
		UDI_X_INST_REMOVABLE;
	cb->reserved = cb->reserved2 = 0;
}

static void
child_bound(sd_rdata_t *rd, udi_status_t st)
{
	udi_x_mmc_info_cb_t *cb = rd->child_cb;

	(void)st;			/* the slot is off either way */
	rd->child_cb = NULL;
	rd->child = C_BOUND;
	rd->ev_pending = FALSE;
	rd->nis = rd->eis = 0;
	fill_info(rd, cb);
	udi_debug_printf("sdhci: slot 0 bound (caps 0x%x, card %s)\n",
			 (unsigned)rd->mmc_caps, rd->present ? "present" :
			 "absent");
	udi_x_mmc_bind_ack(cb, UDI_OK);
	kick(rd);
}

/* at bind the slot is powered off with the clock stopped */
static void
child_bind_off(sd_rdata_t *rd)
{
	s_begin(rd);
	s_slot_off(rd);
	eng_run(rd, 0, child_bound);
}

static void
child_ev_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	sd_chan_t *ch = gcb->context;
	sd_rdata_t *rd = ch->rd;

	new_cb->context = ch;
	rd->ev_cb = UDI_MCB(new_cb, udi_x_mmc_event_cb_t);
	rd->ev_out = FALSE;
	rd->child = C_BINDING;
	kick(rd);
}

static void
sd_bind_req(udi_x_mmc_info_cb_t *cb)
{
	sd_chan_t *ch = UDI_GCB(cb)->context;
	sd_rdata_t *rd = ch->rd;

	if (cb->meta_version != UDI_X_MMC_VERSION) {
		cb->meta_version = UDI_X_MMC_VERSION;
		udi_x_mmc_bind_ack(cb, UDI_STAT_ATTR_MISMATCH);
		return;
	}
	if (rd->child != C_NONE || rd->child_cb != NULL || !rd->hw_up ||
	    rd->unbind_mgmt != NULL || ch->child_ID != 0) {
		cb->meta_version = UDI_X_MMC_VERSION;
		udi_x_mmc_bind_ack(cb, UDI_STAT_CANNOT_BIND);
		return;
	}
	rd->child_chan = UDI_GCB(cb)->channel;
	rd->child_cb = cb;		/* C_BINDING once the event cb is here */
	rd->unb_off = FALSE;
	rd->ev_cb = NULL;
	udi_cb_alloc(child_ev_got, UDI_GCB(cb), SD_CB_MMC_EVENT,
		     UDI_GCB(cb)->channel);
}

static void
child_unbind_off_done(sd_rdata_t *rd, udi_status_t st)
{
	(void)st;
	rd->unb_off = TRUE;
	kick(rd);
}

static void
child_unbind_try(sd_rdata_t *rd)
{
	udi_x_mmc_info_cb_t *cb = rd->child_cb;

	if (rd->child != C_UNBINDING || rd->eng_busy || rd->r.cmd != NULL ||
	    rd->r.ios != NULL || rd->r.in_cb || rd->qn > 0)
		return;
	if (!rd->unb_off) {
		s_begin(rd);
		s_slot_off(rd);
		eng_run(rd, 0, child_unbind_off_done);
		return;
	}
	if (rd->ev_out)
		return;			/* event_res brings it back */
	if (rd->ev_cb != NULL)
		udi_cb_free(UDI_GCB(rd->ev_cb));
	rd->ev_cb = NULL;
	rd->child_cb = NULL;
	rd->child = C_NONE;
	rd->ev_pending = FALSE;
	udi_debug_printf("sdhci: slot 0 unbound\n");
	udi_x_mmc_unbind_ack(cb);
}

static void
sd_unbind_req(udi_x_mmc_info_cb_t *cb)
{
	sd_chan_t *ch = UDI_GCB(cb)->context;
	sd_rdata_t *rd = ch->rd;

	if (rd->child != C_BOUND) {
		udi_x_mmc_unbind_ack(cb);
		return;
	}
	rd->child = C_UNBINDING;
	rd->child_cb = cb;
	rd->unb_off = FALSE;
	q_fail_all(rd, UDI_STAT_TERMINATED);
	if (rd->r.cmd != NULL && rd->r.abort_st == UDI_OK)
		rd->r.abort_st = UDI_STAT_TERMINATED;
	kick(rd);
}

static void
sd_cmd_req(udi_x_mmc_cmd_cb_t *cb)
{
	sd_chan_t *ch = UDI_GCB(cb)->context;
	sd_rdata_t *rd = ch->rd;

	rd->n_cmd++;
	if (rd->child != C_BOUND) {
		cmd_ack_now(rd, cb, UDI_STAT_TERMINATED);
		return;
	}
	if (rd->n_cmd > SD_QD || rd->qn == SD_QMAX) {
		cmd_ack_now(rd, cb, UDI_STAT_BUSY);
		return;
	}
	q_push(rd, UDI_GCB(cb), FALSE);
	kick(rd);
}

static void
sd_ios_req(udi_x_mmc_ios_cb_t *cb)
{
	sd_chan_t *ch = UDI_GCB(cb)->context;
	sd_rdata_t *rd = ch->rd;

	if (rd->child != C_BOUND) {
		ios_ack_now(rd, cb, UDI_STAT_TERMINATED);
		return;
	}
	if (rd->qn == SD_QMAX) {
		ios_ack_now(rd, cb, UDI_STAT_BUSY);
		return;
	}
	q_push(rd, UDI_GCB(cb), TRUE);
	kick(rd);
}

static void
sd_event_res(udi_x_mmc_event_cb_t *cb)
{
	sd_chan_t *ch = UDI_GCB(cb)->context;
	sd_rdata_t *rd = ch->rd;

	rd->ev_cb = cb;
	rd->ev_out = FALSE;
	if (rd->child == C_BOUND && rd->ev_pending)
		ev_send(rd);
	kick(rd);
}

/* ---- interrupts ------------------------------------------------------------------------------ */

static void
sd_intr_event_ind(udi_intr_event_cb_t *cb, udi_ubit8_t flags)
{
	sd_rdata_t *rd = UDI_GCB(cb)->context;
	udi_ubit16_t r = cb->intr_result;

	if (flags & UDI_INTR_PREPROCESSED)
		merge_packed(rd, r);
	else
		rd->scan_due = TRUE;
	if (r & (SDHCI_NIS_INS | SDHCI_NIS_REM))
		rd->scan_due = TRUE;
	udi_intr_event_rdy(cb);
	rd->r.pio_stall = FALSE;
	kick(rd);
}

static void
sd_intr_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

/* ---- parent (bridge) bind ------------------------------------------------------------------- */

static void bind_attr_got(udi_cb_t *gcb, udi_instance_attr_type_t type,
			  udi_size_t len);
static void bind_mem_got(udi_cb_t *gcb, void *mem);
static void bind_gcb_got(udi_cb_t *gcb, udi_cb_t *new_cb);
static void bind_path_got(udi_cb_t *gcb, udi_buf_path_t path);
static void bind_pio_got(udi_cb_t *gcb, udi_pio_handle_t h);
static void bind_cdns_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st,
			   udi_ubit16_t result);
static void bind_reset(sd_rdata_t *rd);
static void bind_reset_done(sd_rdata_t *rd, udi_status_t st);
static void bind_constraints(udi_cb_t *gcb, udi_dma_constraints_t c,
			     udi_status_t st);
static void bind_dma_got(udi_cb_t *gcb, udi_dma_handle_t h, void *mem,
			 udi_size_t gap, udi_boolean_t single,
			 udi_scgth_t *sg, udi_boolean_t must_swap);
static void bind_regs(sd_rdata_t *rd);
static void bind_regs_done(sd_rdata_t *rd, udi_status_t st);
static void bind_intr_chan(udi_cb_t *gcb, udi_channel_t ch);
static void bind_intr_attach(udi_cb_t *gcb, udi_cb_t *new_cb);
static void bind_event_cb(udi_cb_t *gcb, udi_cb_t *new_cb);
static void bind_sig_done(sd_rdata_t *rd, udi_status_t st);

static void
bind_fail(sd_rdata_t *rd, const char *why)
{
	udi_debug_printf("sdhci: bind failed: %s\n", why);
	udi_channel_event_complete(UDI_MCB(rd->active_cb,
				   udi_channel_event_cb_t),
				   UDI_STAT_CANNOT_BIND);
	rd->active_cb = NULL;
}

static void
sd_bus_channel_event_ind(udi_channel_event_cb_t *cb)
{
	sd_rdata_t *rd = UDI_GCB(cb)->context;
	int i;

	if (cb->event != UDI_CHANNEL_BOUND) {
		udi_channel_event_complete(cb, UDI_OK);
		return;
	}
	rd->active_cb = UDI_GCB(cb);
	rd->bind_cb = UDI_MCB(cb->params.parent_bound.bind_cb,
			      udi_bus_bind_cb_t);
	rd->pio = rd->isr = UDI_NULL_PIO_HANDLE;
	for (i = 0; i < SD_NPAGES; i++)
		rd->pg[i].h = UDI_NULL_DMA_HANDLE;
	rd->slot_gen = 1;
	rd->width = 1;
	udi_bus_bind_req(rd->bind_cb);
}

/* the attributes read at bind, in order */
static const char *const bind_attr_names[] = {
	"bus_type", "compatible", "compatible1", "plat_clock_frequency",
	"plat_reg0_size", "pci_vendor_id", "pci_device_id", "plat_reg0_base"
};

static void
bind_attr_next(udi_cb_t *gcb)
{
	sd_rdata_t *rd = gcb->context;

	udi_memset(rd->attr, 0, sizeof (rd->attr));
	udi_instance_attr_get(bind_attr_got, gcb, bind_attr_names[rd->init_i],
			      0, rd->attr, sizeof (rd->attr) - 1);
}

static void
sd_bus_bind_ack(udi_bus_bind_cb_t *cb, udi_dma_constraints_t constraints,
		udi_ubit8_t endianness, udi_status_t st)
{
	sd_rdata_t *rd = UDI_GCB(cb)->context;

	(void)endianness;
	if (st != UDI_OK) {
		udi_dma_constraints_free(constraints);
		udi_debug_printf("sdhci: bus bind failed (%d)\n", (int)st);
		udi_channel_event_complete(UDI_MCB(rd->active_cb,
					   udi_channel_event_cb_t), st);
		rd->active_cb = NULL;
		rd->bind_cb = NULL;
		udi_cb_free(UDI_GCB(cb));
		return;
	}
	rd->constraints = constraints;
	rd->have_constraints = TRUE;
	rd->init_i = 0;
	bind_attr_next(UDI_GCB(cb));
}

static void
bind_attr_got(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t len)
{
	sd_rdata_t *rd = gcb->context;
	udi_ubit32_t v = (type == UDI_ATTR_UBIT32 && len == 4) ?
		UDI_ATTR32_GET(rd->attr) : 0;
	const char *s = (const char *)rd->attr;
	int i;

	switch (rd->init_i) {
	case 0:
		rd->platform = type == UDI_ATTR_STRING &&
			udi_strcmp(s, "platform") == 0;
		break;
	case 1:
	case 2:
		for (i = 0; type == UDI_ATTR_STRING &&
		     i < (int)NELEM(sd_compat); i++)
			if (udi_strcmp(s, sd_compat[i].name) == 0)
				rd->quirks |= sd_compat[i].quirks;
		if (rd->platform && type == UDI_ATTR_STRING &&
		    udi_strcmp(s, "nvidia,tegra20-sdhci") == 0)
			rd->quirks |= QK_TEGRA20 | QK_NO_CD | QK_NO_HS_BIT;
		break;
	case 3:
		rd->plat_clock = v;
		break;
	case 4:
		rd->reg0_size = v;
		break;
	case 5:
		rd->pci_id = v << 16;
		break;
	case 6:
		rd->pci_id |= v & 0xFFFF;
		break;
	case 7:
		/* All four controllers share the compatible. Each profile
		 * owns exactly one, selected before PIO mapping or reset. */
#ifdef TEGRA_EMMC_RO
		if (!(rd->quirks & QK_TEGRA20) || type != UDI_ATTR_ARRAY8 ||
		    len != 8 || UDI_ATTR32_GET(rd->attr) != 0xc8000600UL ||
		    UDI_ATTR32_GET(rd->attr + 4) || rd->reg0_size != 0x200) {
			bind_fail(rd, "Tegra20 eMMC requires SDMMC4");
			return;
		}
		if (!rd->plat_clock || rd->plat_clock > 400000UL * SDHCI_DIV_MAX_V2) {
			bind_fail(rd, "invalid Tegra20 input clock");
			return;
		}
#else
		if (rd->quirks & QK_TEGRA20) {
			if (type != UDI_ATTR_ARRAY8 || len != 8 ||
			    UDI_ATTR32_GET(rd->attr) != 0xc8000000UL ||
			    UDI_ATTR32_GET(rd->attr + 4) != 0 ||
			    rd->reg0_size != 0x200) {
				bind_fail(rd, "Tegra20 requires SDMMC1");
				return;
			}
			if (!rd->plat_clock || rd->plat_clock >
			    400000UL * SDHCI_DIV_MAX_V2) {
				bind_fail(rd, "invalid Tegra20 input clock");
				return;
			}
		}
#endif
		break;
	}
	if (++rd->init_i < (int)NELEM(bind_attr_names)) {
		bind_attr_next(gcb);
		return;
	}
	/*
	 * Write protect: Present State bit 19 is trusted on PCI hosts only.
	 * On platform nodes the WP pin is often not wired (microSD slots
	 * read "protected"); the proper source is the DT disable-wp /
	 * wp-inverted / wp-gpios properties, once the platform bus passes
	 * them to drivers.
	 */
	if (rd->platform)
		rd->quirks |= QK_NO_WP;
	rd->quirks = (rd->quirks | (SDHCI_QUIRKS_ADD)) &
		~(unsigned)(SDHCI_QUIRKS_DEL);
	rd->reg_base = (rd->quirks & QK_CDNS) ? CDNS_SRS : 0;
	if (rd->platform && rd->reg0_size != 0 &&
	    rd->reg0_size < rd->reg_base + SDHCI_REGS_LEN) {
		bind_fail(rd, "register set 0 is too small");
		return;
	}
	udi_mem_alloc(bind_mem_got, gcb, VM_MEMSIZE, UDI_MEM_MOVABLE);
}

static void
bind_mem_got(udi_cb_t *gcb, void *mem)
{
	sd_rdata_t *rd = gcb->context;

	rd->vm = mem;
	rd->init_i = 0;
	udi_cb_alloc(bind_gcb_got, gcb, SD_CB_GCB, UDI_NULL_CHANNEL);
}

static void
bind_gcb_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	sd_rdata_t *rd = gcb->context;

	new_cb->context = rd;
	switch (rd->init_i++) {
	case 0:
		rd->eng_gcb = new_cb;
		break;
	case 1:
		rd->tick_gcb = new_cb;
		break;
	case 2:
		rd->tmo_gcb = new_cb;
		break;
	default:
		rd->aux_gcb = new_cb;
		udi_buf_path_alloc(bind_path_got, gcb);
		return;
	}
	udi_cb_alloc(bind_gcb_got, gcb, SD_CB_GCB, UDI_NULL_CHANNEL);
}

static void
bind_path_got(udi_cb_t *gcb, udi_buf_path_t path)
{
	sd_rdata_t *rd = gcb->context;

	rd->path = path;
	rd->have_path = TRUE;
	rd->init_i = 0;
	udi_pio_map(bind_pio_got, gcb, UDI_PCI_BAR_0, rd->reg_base,
		    SDHCI_REGS_LEN,
		    vm_list, NELEM(vm_list),
		    UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER, 0, 0);
}

static void
bind_pio_got(udi_cb_t *gcb, udi_pio_handle_t h)
{
	sd_rdata_t *rd = gcb->context;

	switch (rd->init_i++) {
	case 0:
		rd->pio = h;
		udi_pio_map(bind_pio_got, gcb, UDI_PCI_BAR_0, rd->reg_base,
			    SDHCI_REGS_LEN, isr_list, NELEM(isr_list),
			    UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER, 0, 0);
		return;
	case 1:
		rd->isr = h;
		if (rd->quirks & QK_CDNS) {
			udi_pio_map(bind_pio_got, gcb, UDI_PCI_BAR_0,
				    CDNS_HRS06, 4, cdns_list, NELEM(cdns_list),
				    UDI_PIO_LITTLE_ENDIAN |
				    UDI_PIO_STRICTORDER, 0, 0);
			return;
		}
		break;
	default:
		rd->cdns = h;
		udi_pio_trans(bind_cdns_done, gcb, h, 0, NULL, NULL);
		return;
	}
	bind_reset(rd);
}

static void
bind_cdns_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st,
	       udi_ubit16_t result)
{
	sd_rdata_t *rd = gcb->context;

	(void)buf;
	(void)result;
	udi_pio_unmap(rd->cdns);
	if (st != UDI_OK) {
		bind_fail(rd, "register access");
		return;
	}
	bind_reset(rd);
}

/* reset the controller, then read what it is */
static void
bind_reset(sd_rdata_t *rd)
{
	s_begin(rd);
	s_reset(rd, SDHCI_RESET_ALL);
	POLL(rd, SDHCI_CLOCK_CONTROL, (udi_ubit32_t)SDHCI_RESET_ALL << 24, 0);
	R32(rd, SDHCI_SLOT_INT_VERSION);
	R32(rd, SDHCI_CAPABILITIES);
	R32(rd, SDHCI_CAPABILITIES_HI);
	R32(rd, SDHCI_PRESENT_STATE);
	eng_run(rd, SD_RESET_MS, bind_reset_done);
}

static void
bind_reset_done(sd_rdata_t *rd, udi_status_t st)
{
	udi_ubit32_t c;
	udi_ubit32_t blk;

	if (st != UDI_OK) {
		bind_fail(rd, "the controller does not come out of reset");
		return;
	}
	rd->ver = s_val(rd, 2);
	rd->caps = c = s_val(rd, 3);
	rd->caps_hi = s_val(rd, 4);
	rd->pstate = s_val(rd, 5);
	if (rd->ver == 0xFFFFFFFFUL && c == 0xFFFFFFFFUL) {
		bind_fail(rd, "no controller (registers read all ones)");
		return;
	}
	rd->spec = SDHCI_SPEC_VER(rd->ver);
	if (rd->quirks & QK_TEGRA20) {
		/* Unreliable version and base clock. Start with standard
		 * speed, 3.3 V and PIO (no ADMA zero-length descriptors). */
		rd->spec = SDHCI_SPEC_200;
		rd->base_hz = rd->plat_clock;
		c = SDHCI_CAP_330;
#ifdef TEGRA_EMMC_RO
		/* No descriptor here is ever zero bytes long, the one ADMA
		 * case that this controller gets wrong. */
		c |= SDHCI_CAP_ADMA2;
#endif
	} else if (rd->quirks & QK_HOSTCAPS) {
		/* (c): 3.3 V, 4-bit, high speed, 512-byte blocks, no DMA */
		c = SDHCI_CAP_330 | SDHCI_CAP_HS;
		rd->base_hz = rd->plat_clock != 0 ? rd->plat_clock :
			SDHCI_CAP_BASE_V3(rd->caps) != 0 ?
			SDHCI_CAP_BASE_V3(rd->caps) * 1000000UL :
			SD_BCM_CLOCK;
	} else if (rd->quirks & QK_USDHC) {
		/* The version register is laid out differently and the low
		 * half of the capabilities is not the standard's.  The slot
		 * supply is the board's: 3.3 V. */
		rd->spec = SDHCI_SPEC_300;
		rd->base_hz = rd->plat_clock;
		c = (c & (SDHCI_CAP_HS | SDHCI_CAP_330)) |
			((c & USDHC_CAP_ADMA) ? SDHCI_CAP_ADMA2 : 0);
		if (!(c & SDHCI_CAP_ADMA2)) {
			bind_fail(rd, "no uSDHC (no ADMA2)");
			return;
		}
	} else {
		rd->base_hz = (rd->spec >= SDHCI_SPEC_300 ?
			       SDHCI_CAP_BASE_V3(c) : SDHCI_CAP_BASE_V2(c)) *
			1000000UL;
		if (rd->base_hz == 0 || (rd->plat_clock != 0 &&
					 (rd->quirks & QK_PLAT_CLOCK)))
			rd->base_hz = rd->plat_clock;
	}
	if (rd->base_hz == 0) {
		bind_fail(rd, "no base clock (capabilities 0, no "
			  "plat_clock_frequency)");
		return;
	}
	rd->tmo_khz = SDHCI_CAP_TMO_FREQ(c) *
		((c & SDHCI_CAP_TMO_MHZ) ? 1000 : 1);
	if (rd->quirks & QK_CDNS)
		rd->tmo_khz = rd->base_hz / 1000;
	rd->ocr_avail = 0;
	if (c & SDHCI_CAP_330)
		rd->ocr_avail |= (1UL << 20) | (1UL << 21);
	if (c & SDHCI_CAP_300)
		rd->ocr_avail |= (1UL << 17) | (1UL << 18);
	if (c & SDHCI_CAP_180)
		rd->ocr_avail |= 1UL << 7;
	if (rd->ocr_avail == 0) {
		/* no voltage capability: assume the usual 3.3 V slot */
		c |= SDHCI_CAP_330;
		rd->ocr_avail = (1UL << 20) | (1UL << 21);
	}
	if (rd->quirks & QK_USDHC) {
		rd->f_min = (rd->base_hz + 4095) / 4096;
	} else if (div_v3(rd)) {
		rd->f_min = rd->base_hz / (2 * SDHCI_DIV_MAX_V3);
		if (rd->f_min * 2 * SDHCI_DIV_MAX_V3 < rd->base_hz)
			rd->f_min++;
	} else {
		rd->f_min = (rd->base_hz + SDHCI_DIV_MAX_V2 - 1) /
			SDHCI_DIV_MAX_V2;
	}
	rd->f_max = (c & SDHCI_CAP_HS) ? 52000000UL : 26000000UL;
	if (rd->quirks & QK_TEGRA20)
#ifdef TEGRA_EMMC_RO
		rd->f_max = 52000000UL;
#else
		rd->f_max = 25000000UL;
#endif
	if (rd->f_max > rd->base_hz)
		rd->f_max = rd->base_hz;
	if ((rd->quirks & QK_DIV_V2) && rd->f_max > rd->base_hz / 2)
		rd->f_max = rd->base_hz / 2;
	if (rd->f_min > 400000UL) {
		bind_fail(rd, "the base clock is too fast for 400 kHz");
		return;
	}
	/* transfer mode */
#if defined(SDHCI_FORCE_PIO)
	rd->mode = M_PIO;
#elif defined(SDHCI_FORCE_SDMA)
	rd->mode = (c & SDHCI_CAP_SDMA) ? M_SDMA : M_PIO;
#else
	rd->mode = (c & SDHCI_CAP_ADMA2) && rd->spec >= SDHCI_SPEC_200 ?
		M_ADMA2 : (c & SDHCI_CAP_SDMA) ? M_SDMA : M_PIO;
#endif
	if (rd->quirks & QK_HOSTCAPS)
		rd->mode = M_PIO;
	if (rd->quirks & QK_USDHC)
		rd->mode = M_ADMA2;
	rd->hctl = rd->mode == M_ADMA2 ? SDHCI_HCTL_ADMA32 : SDHCI_HCTL_SDMA;
	rd->mmc_caps = UDI_X_MMC_CAP_4BIT | UDI_X_MMC_CAP_AUTO_STOP |
		UDI_X_MMC_CAP_SET_COUNT | UDI_X_MMC_CAP_BUSY_DETECT;
	if ((c & SDHCI_CAP_8BIT) && rd->spec >= SDHCI_SPEC_300)
		rd->mmc_caps |= UDI_X_MMC_CAP_8BIT;
	if (c & SDHCI_CAP_HS)
		rd->mmc_caps |= UDI_X_MMC_CAP_SD_HS |
			((rd->quirks & QK_CDNS) ? 0 : UDI_X_MMC_CAP_MMC_HS);
	if (rd->quirks & QK_NO_CD) {
		rd->present = TRUE;
		if (rd->quirks & QK_TEGRA20) {
#ifdef TEGRA_EMMC_RO
			/* cmd_check passes the three SWITCH values these need. */
			rd->mmc_caps = UDI_X_MMC_CAP_NONREMOVABLE |
				UDI_X_MMC_CAP_8BIT | UDI_X_MMC_CAP_MMC_HS |
				UDI_X_MMC_CAP_AUTO_STOP | UDI_X_MMC_CAP_BUSY_DETECT;
#endif
#ifndef TEGRA_EMMC_RW
			rd->mmc_caps |= UDI_X_MMC_CAP_WP;
			rd->wp = TRUE;
#endif
		}
	} else {
		rd->mmc_caps |= UDI_X_MMC_CAP_CD;
		if (!(rd->quirks & QK_NO_WP))
			rd->mmc_caps |= UDI_X_MMC_CAP_WP;
		rd->present = (rd->pstate & SDHCI_PS_CARD_INSERTED) != 0;
		rd->wp = rd->present && !(rd->quirks & QK_NO_WP) &&
			!(rd->pstate & SDHCI_PS_WP_LEVEL);
		if (rd->pstate & SDHCI_PS_CARD_STABLE)
			rd->cds_works = TRUE;
	}
	blk = 512U << SDHCI_CAP_MAXBLK(c);
	udi_debug_printf("sdhci: SDHCI spec %s (version 0x%02x, vendor "
			 "0x%02x), caps 0x%08x 0x%08x\n",
			 rd->spec == SDHCI_SPEC_100 ? "1.00" :
			 rd->spec == SDHCI_SPEC_200 ? "2.00" :
			 rd->spec == SDHCI_SPEC_300 ? "3.00" : ">3.00",
			 (unsigned)rd->spec, (unsigned)SDHCI_VENDOR_VER(rd->ver),
			 (unsigned)rd->caps, (unsigned)rd->caps_hi);
	udi_debug_printf("sdhci: base clock %u Hz, timeout clock %u kHz, "
			 "max block %u\n", (unsigned)rd->base_hz,
			 (unsigned)rd->tmo_khz, (unsigned)blk);
	udi_debug_printf("sdhci: mode %s, quirks 0x%x, %s %s\n",
			 mode_name(rd->mode), (unsigned)rd->quirks,
			 rd->platform ? "platform" : "pci",
			 rd->quirks & QK_TEGRA20 ? "tegra20" :
			 rd->quirks & QK_HOSTCAPS ? "bcm2835" :
			 rd->quirks & QK_USDHC ? "usdhc" :
			 rd->quirks & QK_CDNS ? "sd4hc" : "generic");
	if (rd->mode == M_PIO) {
		bind_regs(rd);
		return;
	}
	{
		static const udi_dma_constraints_attr_spec_t attrs[] = {
			{ UDI_DMA_ADDRESSABLE_BITS, 32 },
			{ UDI_DMA_SCGTH_MAX_ELEMENTS, 1 },
			{ UDI_DMA_SCGTH_FORMAT,
			  UDI_SCGTH_32 | UDI_SCGTH_DRIVER_MAPPED },
			{ UDI_DMA_ELEMENT_ALIGNMENT_BITS, 12 },
			{ UDI_DMA_ELEMENT_LENGTH_BITS, 13 }
		};

		udi_dma_constraints_attr_set(bind_constraints, rd->active_cb,
					     rd->constraints, attrs,
					     NELEM(attrs), 0);
	}
}

static void
bind_constraints(udi_cb_t *gcb, udi_dma_constraints_t c, udi_status_t st)
{
	sd_rdata_t *rd = gcb->context;

	rd->constraints = c;
	if (st != UDI_OK) {
		bind_fail(rd, "DMA constraints");
		return;
	}
	rd->npages = 0;
	udi_dma_mem_alloc(bind_dma_got, gcb, c, UDI_DMA_IN | UDI_DMA_OUT |
			  UDI_DMA_LITTLE_ENDIAN, 1, SD_PAGE, 0);
}

static void
bind_dma_got(udi_cb_t *gcb, udi_dma_handle_t h, void *mem, udi_size_t gap,
	     udi_boolean_t single, udi_scgth_t *sg, udi_boolean_t must_swap)
{
	sd_rdata_t *rd = gcb->context;
	sd_page_t *p = &rd->pg[rd->npages++];
	int want = rd->mode == M_ADMA2 ? SD_NPAGES : 1;

	(void)gap;
	(void)must_swap;
	p->h = h;
	if (mem == NULL || !single || sg->scgth_num_elements != 1 ||
	    !(sg->scgth_format & UDI_SCGTH_32) ||
	    sg->scgth_elements.el32p[0].block_length < SD_PAGE ||
	    (sg->scgth_elements.el32p[0].block_busaddr & (SD_PAGE - 1)) != 0) {
		bind_fail(rd, "unusable DMA page");
		return;
	}
	p->va = mem;
	p->bus = sg->scgth_elements.el32p[0].block_busaddr;
	if (rd->npages < want) {
		udi_dma_mem_alloc(bind_dma_got, gcb, rd->constraints,
				  UDI_DMA_IN | UDI_DMA_OUT |
				  UDI_DMA_LITTLE_ENDIAN, 1, SD_PAGE, 0);
		return;
	}
	bind_regs(rd);
}

/* interrupt enables, timeout, host control, slot off */
static void
bind_regs(sd_rdata_t *rd)
{
	s_begin(rd);
	W32(rd, SDHCI_INT_ENABLE, int_enables(rd));
	W32(rd, SDHCI_SIGNAL_ENABLE, 0);
	W32(rd, SDHCI_INT_STATUS, 0xFFFFFFFFUL);
	if (rd->quirks & QK_USDHC)	/* boot code changes the FIFO levels */
		W32(rd, USDHC_WTMK_LVL, USDHC_WTMK_RESET);
	else
		W8(rd, SDHCI_TIMEOUT_CONTROL, SDHCI_TIMEOUT_MAX);
	if (rd->quirks & QK_ERR004536)	/* ADMA length errors on slow buses */
		s_op(rd, OP_RMW, USDHC_REG27,
		     ~(udi_ubit32_t)USDHC_REG27_ERR004536, 0);
	s_slot_off(rd);
	eng_run(rd, 0, bind_regs_done);
}

static void
bind_regs_done(sd_rdata_t *rd, udi_status_t st)
{
	if (st != UDI_OK) {
		bind_fail(rd, "register setup");
		return;
	}
	udi_channel_spawn(bind_intr_chan, rd->active_cb,
			  rd->active_cb->channel, 0, SD_OPS_IRQ, rd);
}

static void
bind_intr_chan(udi_cb_t *gcb, udi_channel_t ch)
{
	sd_rdata_t *rd = gcb->context;

	rd->intr_chan = ch;
	udi_cb_alloc(bind_intr_attach, gcb, SD_CB_INTR,
		     UDI_GCB(rd->bind_cb)->channel);
}

static void
bind_intr_attach(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	sd_rdata_t *rd = gcb->context;
	udi_intr_attach_cb_t *a = UDI_MCB(new_cb, udi_intr_attach_cb_t);

	new_cb->context = rd;
	a->interrupt_idx = 0;
	a->min_event_pend = 2;
	a->preprocessing_handle = rd->isr;
	udi_intr_attach_req(a);
}

static void
sd_intr_attach_ack(udi_intr_attach_cb_t *cb, udi_status_t st)
{
	sd_rdata_t *rd = UDI_GCB(cb)->context;

	udi_cb_free(UDI_GCB(cb));
	if (st != UDI_OK) {
		udi_debug_printf("sdhci: interrupt attach failed (%d): "
				 "polling\n", (int)st);
		udi_channel_close(rd->intr_chan);
		rd->intr_chan = UDI_NULL_CHANNEL;
		bind_event_cb(rd->active_cb, NULL);
		return;
	}
	rd->intr_attached = TRUE;
	rd->isr = UDI_NULL_PIO_HANDLE;	/* the bridge's now */
	rd->n_event = 0;
	udi_cb_alloc(bind_event_cb, rd->active_cb, SD_CB_INTR_EVENT,
		     rd->intr_chan);
}

static void
bind_event_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	sd_rdata_t *rd = gcb->context;

	if (new_cb != NULL) {
		new_cb->context = rd;
		udi_intr_event_rdy(UDI_MCB(new_cb, udi_intr_event_cb_t));
		if (++rd->n_event < SD_N_INTR_EVENT) {
			udi_cb_alloc(bind_event_cb, gcb, SD_CB_INTR_EVENT,
				     rd->intr_chan);
			return;
		}
	}
	s_begin(rd);
	W32(rd, SDHCI_SIGNAL_ENABLE, sig_enables(rd));
	eng_run(rd, 0, bind_sig_done);
}

static void
bind_sig_done(sd_rdata_t *rd, udi_status_t st)
{
	udi_time_t t;

	(void)st;
	t.seconds = 0;
	t.nanoseconds = SD_TICK_MS * 1000000UL;
	rd->tick_on = TRUE;
	udi_timer_start_repeating(tick, rd->tick_gcb, t);
	rd->hw_up = TRUE;
	rd->scan_due = TRUE;
	udi_debug_printf("sdhci: slot 0: card %s, ocr 0x%06x, %s\n",
			 rd->present ? "present" : "absent",
			 (unsigned)rd->ocr_avail,
			 rd->intr_attached ? "interrupts" : "polled");
	udi_debug_printf("sdhci: f_min %u Hz, f_max %u Hz, max_blocks %u\n",
			 (unsigned)rd->f_min, (unsigned)rd->f_max,
			 (unsigned)(max_bytes(rd) / SD_MAX_BLK_LEN));
	udi_channel_event_complete(UDI_MCB(rd->active_cb,
				   udi_channel_event_cb_t), UDI_OK);
	rd->active_cb = NULL;
	kick(rd);
}

/* ---- teardown ----------------------------------------------------------------------------- */

enum { TD_NONE, TD_SHUT, TD_DETACH, TD_DETACHED, TD_UNBIND };

/* everything the region holds (idempotent: teardown and final cleanup) */
static void
free_all(sd_rdata_t *rd)
{
	int i;

	for (i = 0; i < SD_NPAGES; i++)
		if (rd->pg[i].h != UDI_NULL_DMA_HANDLE) {
			udi_dma_free(rd->pg[i].h);
			rd->pg[i].h = UDI_NULL_DMA_HANDLE;
		}
	rd->npages = 0;
	if (rd->have_constraints) {
		udi_dma_constraints_free(rd->constraints);
		rd->have_constraints = FALSE;
	}
	if (rd->have_path) {
		udi_buf_path_free(rd->path);
		rd->have_path = FALSE;
	}
	if (rd->pio != UDI_NULL_PIO_HANDLE)
		udi_pio_unmap(rd->pio);
	if (rd->isr != UDI_NULL_PIO_HANDLE)
		udi_pio_unmap(rd->isr);
	rd->pio = rd->isr = UDI_NULL_PIO_HANDLE;
	if (rd->vm != NULL) {
		udi_mem_free(rd->vm);
		rd->vm = NULL;
	}
	if (rd->eng_gcb != NULL)
		udi_cb_free(rd->eng_gcb);
	if (rd->tick_gcb != NULL)
		udi_cb_free(rd->tick_gcb);
	if (rd->tmo_gcb != NULL)
		udi_cb_free(rd->tmo_gcb);
	if (rd->aux_gcb != NULL)
		udi_cb_free(rd->aux_gcb);
	rd->eng_gcb = rd->tick_gcb = rd->tmo_gcb = rd->aux_gcb = NULL;
}

static void
td_shut_done(sd_rdata_t *rd, udi_status_t st)
{
	(void)st;
	rd->td = TD_DETACH;
	kick(rd);
}

static void
detach_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	sd_rdata_t *rd = gcb->context;
	udi_intr_detach_cb_t *d = UDI_MCB(new_cb, udi_intr_detach_cb_t);

	new_cb->context = rd;
	d->interrupt_idx = 0;
	udi_intr_detach_req(d);
}

static void
sd_intr_detach_ack(udi_intr_detach_cb_t *cb)
{
	sd_rdata_t *rd = UDI_GCB(cb)->context;

	udi_cb_free(UDI_GCB(cb));
	rd->intr_attached = FALSE;
	rd->td = TD_DETACHED;
	kick(rd);
}

/*
 * UDI_DMGMT_UNBIND, with the child gone and nothing running: the
 * controller is reset with every interrupt off, the interrupt detached
 * (the bridge closes its channel and frees the event cbs), everything
 * freed, and the bridge unbound; devmgmt_ack at bus_unbind_ack.
 */
static void
teardown_try(sd_rdata_t *rd)
{
	if (rd->unbind_mgmt == NULL || rd->child != C_NONE ||
	    rd->eng_busy || rd->r.cmd != NULL || rd->r.ios != NULL ||
	    rd->r.in_cb)
		return;
	switch (rd->td) {
	case TD_NONE:
		if (rd->tick_on) {
			udi_timer_cancel(rd->tick_gcb);
			rd->tick_on = FALSE;
		}
		rd->td = TD_SHUT;
		s_begin(rd);
		W32(rd, SDHCI_SIGNAL_ENABLE, 0);
		W32(rd, SDHCI_INT_ENABLE, 0);
		s_slot_off(rd);
		s_reset(rd, SDHCI_RESET_ALL);
		POLL(rd, SDHCI_CLOCK_CONTROL,
		     (udi_ubit32_t)SDHCI_RESET_ALL << 24, 0);
		eng_run(rd, SD_RESET_MS, td_shut_done);
		return;
	case TD_DETACH:
		if (rd->intr_attached) {
			rd->td = TD_SHUT;	/* until the detach ack */
			udi_cb_alloc(detach_got, rd->aux_gcb, SD_CB_DETACH,
				     UDI_GCB(rd->bind_cb)->channel);
			return;
		}
		/* FALLTHROUGH */
	case TD_DETACHED:
		rd->td = TD_UNBIND;
		rd->hw_up = FALSE;
		free_all(rd);
		udi_bus_unbind_req(rd->bind_cb);
		return;
	default:
		return;
	}
}

static void
sd_bus_unbind_ack(udi_bus_bind_cb_t *cb)
{
	sd_rdata_t *rd = UDI_GCB(cb)->context;
	udi_mgmt_cb_t *m = rd->unbind_mgmt;

	rd->unbind_mgmt = NULL;
	rd->bind_cb = NULL;
	udi_cb_free(UDI_GCB(cb));
	if (m != NULL)
		udi_devmgmt_ack(m, 0, UDI_OK);
}

/* ---- management ------------------------------------------------------------------------------ */

static void
sd_usage_ind(udi_usage_cb_t *cb, udi_ubit8_t level)
{
	(void)level;
	udi_usage_res(cb);
}

static void
attr_str(udi_instance_attr_list_t *a, const char *name, const char *s)
{
	udi_strcpy(a->attr_name, name);
	udi_strcpy((char *)a->attr_value, s);
	a->attr_length = (udi_ubit8_t)(udi_strlen(s) + 1);
	a->attr_type = UDI_ATTR_STRING;
}

static void
attr_u32(udi_instance_attr_list_t *a, const char *name, udi_ubit32_t v)
{
	udi_strcpy(a->attr_name, name);
	UDI_ATTR32_SET(a->attr_value, v);
	a->attr_length = 4;
	a->attr_type = UDI_ATTR_UBIT32;
}

static void
attr_bool(udi_instance_attr_list_t *a, const char *name, udi_boolean_t v)
{
	udi_strcpy(a->attr_name, name);
	a->attr_value[0] = (udi_ubit8_t)(v ? 1 : 0);
	a->attr_length = 1;
	a->attr_type = UDI_ATTR_BOOLEAN;
}

static void
sd_enumerate_req(udi_enumerate_cb_t *cb, udi_ubit8_t level)
{
	sd_rdata_t *rd = UDI_GCB(cb)->context;
	udi_instance_attr_list_t *a = cb->attr_list;

	switch (level) {
	case UDI_ENUMERATE_START:
	case UDI_ENUMERATE_START_RESCAN:
		rd->enum_pos = 0;
		/* FALLTHROUGH */
	case UDI_ENUMERATE_NEXT:
		if (rd->enum_pos == 0 && rd->hw_up) {
			rd->enum_pos = 1;
			attr_str(a++, UDI_X_MMC_A_KIND, UDI_X_MMC_KIND_SLOT);
			attr_u32(a++, UDI_X_MMC_A_SLOT, 0);
			attr_bool(a++, UDI_X_MMC_A_REMOVABLE, TRUE);
			attr_str(a++, "identifier", "mmc-slot");
			attr_str(a++, "address_locator", "0");
			cb->attr_valid_length = (udi_ubit8_t)(a - cb->attr_list);
			cb->child_ID = 0;
			udi_enumerate_ack(cb, UDI_ENUMERATE_OK, SD_OPS_MMC);
			return;
		}
		rd->enum_pos = 1;
		udi_enumerate_ack(cb, UDI_ENUMERATE_DONE, 0);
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
sd_devmgmt_req(udi_mgmt_cb_t *cb, udi_ubit8_t op, udi_ubit8_t parent_id)
{
	sd_rdata_t *rd = UDI_GCB(cb)->context;

	(void)parent_id;
	if (op != UDI_DMGMT_UNBIND || rd->unbind_mgmt != NULL ||
	    rd->bind_cb == NULL || !rd->hw_up) {
		udi_devmgmt_ack(cb, 0, UDI_OK);
		return;
	}
	rd->unbind_mgmt = cb;
	rd->td = TD_NONE;
	kick(rd);
}

static void
sd_final_cleanup_req(udi_mgmt_cb_t *cb)
{
	sd_rdata_t *rd = UDI_GCB(cb)->context;

	if (rd->tick_on) {
		udi_timer_cancel(rd->tick_gcb);
		rd->tick_on = FALSE;
	}
	free_all(rd);
	if (rd->bind_cb != NULL) {
		/* a bind that failed after the bus bind: the parent bind cb
		 * is still ours */
		udi_cb_free(UDI_GCB(rd->bind_cb));
		rd->bind_cb = NULL;
	}
	udi_final_cleanup_ack(cb);
}

/* ---- init tables ------------------------------------------------------------------------------ */

static udi_mgmt_ops_t sd_mgmt_ops = {
	sd_usage_ind,
	sd_enumerate_req,
	sd_devmgmt_req,
	sd_final_cleanup_req
};

static udi_bus_device_ops_t sd_bus_ops = {
	sd_bus_channel_event_ind,
	sd_bus_bind_ack,
	sd_bus_unbind_ack,
	sd_intr_attach_ack,
	sd_intr_detach_ack
};

static udi_intr_handler_ops_t sd_intr_ops = {
	sd_intr_channel_event_ind,
	sd_intr_event_ind
};

static udi_x_mmc_provider_ops_t sd_mmc_ops = {
	sd_mmc_channel_event_ind,
	sd_bind_req,
	sd_unbind_req,
	sd_cmd_req,
	sd_ios_req,
	sd_event_res
};

static udi_ubit8_t sd_flags[6] = { 0 };

static udi_primary_init_t sd_primary_init = {
	&sd_mgmt_ops,
	sd_flags,
	0,			/* mgmt scratch */
	5,			/* enumeration attributes */
	sizeof (sd_rdata_t),
	0,			/* child data */
	0			/* per-parent paths */
};

static udi_ops_init_t sd_ops_init_list[] = {
	{ SD_OPS_BUS, SD_META_BUS, UDI_BUS_DEVICE_OPS_NUM, 0,
	  (udi_ops_vector_t *)&sd_bus_ops, sd_flags },
	{ SD_OPS_MMC, SD_META_MMC, UDI_X_MMC_PROVIDER_OPS_NUM,
	  sizeof (sd_chan_t), (udi_ops_vector_t *)&sd_mmc_ops, sd_flags },
	{ SD_OPS_IRQ, SD_META_BUS, UDI_BUS_INTR_HANDLER_OPS_NUM, 0,
	  (udi_ops_vector_t *)&sd_intr_ops, sd_flags },
	{ 0 }
};

static udi_cb_init_t sd_cb_init_list[] = {
	{ SD_CB_BUSBIND, SD_META_BUS, UDI_BUS_BIND_CB_NUM, 0, 0, NULL },
	{ SD_CB_INTR, SD_META_BUS, UDI_BUS_INTR_ATTACH_CB_NUM, 0, 0, NULL },
	{ SD_CB_INTR_EVENT, SD_META_BUS, UDI_BUS_INTR_EVENT_CB_NUM, 0, 0,
	  NULL },
	{ SD_CB_DETACH, SD_META_BUS, UDI_BUS_INTR_DETACH_CB_NUM, 0, 0, NULL },
	{ SD_CB_MMC_EVENT, SD_META_MMC, UDI_X_MMC_EVENT_CB_NUM, 0, 0, NULL },
	{ 0 }
};

static udi_gcb_init_t sd_gcb_init_list[] = {
	{ SD_CB_GCB, 0 },
	{ 0 }
};

udi_init_t udi_init_info = {
	&sd_primary_init,
	NULL,			/* secondary regions */
	sd_ops_init_list,
	sd_cb_init_list,
	sd_gcb_init_list,
	NULL			/* cb_select_list */
};
