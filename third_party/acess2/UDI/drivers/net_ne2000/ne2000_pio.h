/*
 * UDI Ne2000 NIC Driver
 * Altered (2026) for the UDI port: see third_party/acess2/PROVENANCE.md
 */
#define PIO_op_RI(op, reg, sz, val)	{UDI_PIO_##op+UDI_PIO_DIRECT+UDI_PIO_##reg, UDI_PIO_##sz##BYTE, val}
#define PIO_MOV_RI1(reg, val)	PIO_op_RI(LOAD_IMM, reg, 2, val)
#define PIO_OUT_RI1(reg, ofs)	PIO_op_RI(OUT, reg, 1, ofs)
#define PIO_IN_RI1(reg, ofs)	PIO_op_RI(IN, reg, 1, ofs)

// [UDI port fix 17] Station address and group filter (page 1), from movable
// memory: RCR, PAR0-5, MAR0-7. cmd is 1 (stop) or 2 (start)
#define PIO_NE2K_FILTER(cmd) \
	PIO_MOV_RI1(R0, 0x60|(cmd)), \
	PIO_OUT_RI1(R0, NE2K_REG_CMD), \
	PIO_MOV_RI1(R0, NE2K_CFG_PAR), \
	PIO_MOV_RI1(R1, NE2K_REG_PAR0), \
	PIO_MOV_RI1(R2, 6), \
	{UDI_PIO_REP_OUT_IND, UDI_PIO_1BYTE, \
		UDI_PIO_REP_ARGS(UDI_PIO_MEM, UDI_PIO_R0, 1, UDI_PIO_R1, 1, UDI_PIO_R2)}, \
	PIO_MOV_RI1(R0, NE2K_CFG_MAR), \
	PIO_MOV_RI1(R1, NE2K_REG_MAR0), \
	PIO_MOV_RI1(R2, 8), \
	{UDI_PIO_REP_OUT_IND, UDI_PIO_1BYTE, \
		UDI_PIO_REP_ARGS(UDI_PIO_MEM, UDI_PIO_R0, 1, UDI_PIO_R1, 1, UDI_PIO_R2)}

//
// Ne2000 reset operation (reads MAC address too)
// 
udi_pio_trans_t	ne2k_pio_reset[] = {
	// - Reset card
	PIO_IN_RI1(R0, NE2K_REG_RESET),
	PIO_OUT_RI1(R0, NE2K_REG_RESET),
	// While ISR bit 7 is unset, spin
	// [UDI port fix 13] at most 300 times 10 us; the chip needs 1.6 ms
	PIO_MOV_RI1(R7, 300),
	{UDI_PIO_LABEL, 0, 1},
		{UDI_PIO_DELAY, 0, 10},
		{UDI_PIO_ADD_IMM+UDI_PIO_R7, UDI_PIO_2BYTE, (udi_ubit16_t)-1},
		{UDI_PIO_CSKIP+UDI_PIO_R7, UDI_PIO_2BYTE, UDI_PIO_NZ},
		{UDI_PIO_END_IMM, UDI_PIO_2BYTE, 1},
		PIO_IN_RI1(R0, NE2K_REG_ISR),
		{UDI_PIO_AND_IMM+UDI_PIO_R0, UDI_PIO_1BYTE, 0x80},
	{UDI_PIO_CSKIP+UDI_PIO_R0, UDI_PIO_1BYTE, UDI_PIO_NZ},
	{UDI_PIO_BRANCH, 0, 1},
	// ISR = 0x80 [Clear reset]
	PIO_OUT_RI1(R0, NE2K_REG_ISR),
	// - Init pass 1
	// CMD = 0x40|0x21 [Page1, NoDMA, Stop]
	PIO_MOV_RI1(R0, 0x40|0x21),
	PIO_OUT_RI1(R0, NE2K_REG_CMD),
	// CURR = First RX page
	PIO_MOV_RI1(R0, NE2K_RX_FIRST_PG),
	PIO_OUT_RI1(R0, NE2K_REG_CURR),
	// [UDI port fix 13] a register that does not hold its value: no card
	PIO_IN_RI1(R0, NE2K_REG_CURR),
	{UDI_PIO_ADD_IMM+UDI_PIO_R0, UDI_PIO_1BYTE, (udi_ubit16_t)-NE2K_RX_FIRST_PG},
	{UDI_PIO_CSKIP+UDI_PIO_R0, UDI_PIO_1BYTE, UDI_PIO_Z},
	{UDI_PIO_END_IMM, UDI_PIO_2BYTE, 1},
	// CMD = 0x21 [Page0, NoDMA, Stop]
	PIO_MOV_RI1(R0, 0x21),
	PIO_OUT_RI1(R0, NE2K_REG_CMD),
	// DCR = ? [WORD, ...]
	PIO_MOV_RI1(R0, 0x49),
	PIO_OUT_RI1(R0, NE2K_REG_DCR),
	// IMR = 0 [Disable all]
	PIO_MOV_RI1(R0, 0x00),
	PIO_OUT_RI1(R0, NE2K_REG_IMR),
	// ISR = 0xFF [ACK all]
	PIO_MOV_RI1(R0, 0xFF),
	PIO_OUT_RI1(R0, NE2K_REG_ISR),
	// RCR = 0x20 [Monitor]
	PIO_MOV_RI1(R0, 0x20),
	PIO_OUT_RI1(R0, NE2K_REG_RCR),
	// TCR = 0x02 [TX Off, Loopback]
	PIO_MOV_RI1(R0, 0x02),
	PIO_OUT_RI1(R0, NE2K_REG_TCR),
	// - Read MAC address from EEPROM (24 bytes from 0)
	PIO_MOV_RI1(R0, 0),
	PIO_MOV_RI1(R1, 0),
	PIO_OUT_RI1(R0, NE2K_REG_RSAR0),
	PIO_OUT_RI1(R1, NE2K_REG_RSAR1),
	PIO_MOV_RI1(R0, 6*4),
	PIO_MOV_RI1(R1, 0),
	PIO_OUT_RI1(R0, NE2K_REG_RBCR0),
	PIO_OUT_RI1(R1, NE2K_REG_RBCR1),
	// CMD = 0x0A [Start remote DMA]
	PIO_MOV_RI1(R0, 0x0A),
	PIO_OUT_RI1(R0, NE2K_REG_CMD),
	// Read MAC address
	PIO_MOV_RI1(R0, 0),	// - Buffer offset (incremented by 1 each iteration)
	PIO_MOV_RI1(R1, NE2K_REG_MEM),	// - Reg offset (no increment)
	PIO_MOV_RI1(R2, 6),	// - Six iterations
	{UDI_PIO_REP_IN_IND, UDI_PIO_1BYTE,
		UDI_PIO_REP_ARGS(UDI_PIO_MEM, UDI_PIO_R0, 1, UDI_PIO_R1, 0, UDI_PIO_R2)},
	// CMD = 0x21 [the rest of the 24 bytes is not wanted]
	PIO_MOV_RI1(R0, 0x21),
	PIO_OUT_RI1(R0, NE2K_REG_CMD),
	// End
	{UDI_PIO_END_IMM, UDI_PIO_2BYTE, 0}
};
//
// Enable the card
// [UDI port fix 17] Rewritten to start a card in any state
//
udi_pio_trans_t	ne2k_pio_enable[] = {
	// CMD = 0x21 [Page0, NoDMA, Stop]
	PIO_MOV_RI1(R0, 0x21),
	PIO_OUT_RI1(R0, NE2K_REG_CMD),
	// PSTART = First RX page [Receive area start]
	PIO_MOV_RI1(R0, NE2K_RX_FIRST_PG),
	PIO_OUT_RI1(R0, NE2K_REG_PSTART),
	// BNRY = Last RX page, one before CURR: empty
	PIO_MOV_RI1(R0, NE2K_RX_LAST_PG),
	PIO_OUT_RI1(R0, NE2K_REG_BNRY),
	// PSTOP = Last RX page + 1  [UDI port fix 9: was Last RX page, so the
	// chip wrapped one page before ne2k_pio_rx does]
	PIO_MOV_RI1(R0, NE2K_RX_LAST_PG+1),
	PIO_OUT_RI1(R0, NE2K_REG_PSTOP),
	// ISR = 0xFF [ACK all]
	PIO_MOV_RI1(R0, 0xFF),
	PIO_OUT_RI1(R0, NE2K_REG_ISR),
	PIO_NE2K_FILTER(1),
	// CURR = First RX page
	PIO_MOV_RI1(R0, NE2K_RX_FIRST_PG),
	PIO_OUT_RI1(R0, NE2K_REG_CURR),
	// CMD = 0x22 [Page0, NoDMA, Start]
	PIO_MOV_RI1(R0, 0x21),
	PIO_OUT_RI1(R0, NE2K_REG_CMD),
	PIO_MOV_RI1(R0, 0x22),
	PIO_OUT_RI1(R0, NE2K_REG_CMD),
	// TCR = 0x00 [Normal]
	PIO_MOV_RI1(R0, 0x00),
	PIO_OUT_RI1(R0, NE2K_REG_TCR),
	// RCR
	PIO_MOV_RI1(R0, NE2K_CFG_RCR),
	{UDI_PIO_LOAD|UDI_PIO_MEM|UDI_PIO_R0, UDI_PIO_1BYTE, UDI_PIO_R1},
	PIO_OUT_RI1(R1, NE2K_REG_RCR),
	// The reset cleared IMR, and the dispatcher does not know
	PIO_MOV_RI1(R0, NE2K_IRQS),
	PIO_OUT_RI1(R0, NE2K_REG_IMR),
	// End
	{UDI_PIO_END_IMM, UDI_PIO_2BYTE, 0}
};
//
// [UDI port fix 17] Change the filter while the card runs
//
udi_pio_trans_t	ne2k_pio_filter[] = {
	PIO_NE2K_FILTER(2),
	PIO_MOV_RI1(R0, 0x22),
	PIO_OUT_RI1(R0, NE2K_REG_CMD),
	PIO_MOV_RI1(R0, NE2K_CFG_RCR),
	{UDI_PIO_LOAD|UDI_PIO_MEM|UDI_PIO_R0, UDI_PIO_1BYTE, UDI_PIO_R1},
	PIO_OUT_RI1(R1, NE2K_REG_RCR),
	{UDI_PIO_END_IMM, UDI_PIO_2BYTE, 0}
};
//
//
// Read a packet
// - Expects an output buffer
//
// [UDI port fix 10] Result: 0 = ring empty (CURR == next page), 1 = frame
// of a bad length skipped, 2 = the header makes no sense, else the header's
// byte count.  The original read one
// frame per call with no empty check and no header check, and set BNRY to
// the last page it read rather than one before the next frame.
udi_pio_trans_t ne2k_pio_rx[] = {
	// Get current page into R7
	PIO_MOV_RI1(R0, 0),
	{UDI_PIO_LOAD|UDI_PIO_MEM|UDI_PIO_R0, UDI_PIO_1BYTE, UDI_PIO_R7},
	// [fix 10] Empty if CURR (page 1) == next page
	PIO_MOV_RI1(R0, 0x62),	PIO_OUT_RI1(R0, NE2K_REG_CMD),
	PIO_IN_RI1(R1, NE2K_REG_CURR),
	PIO_MOV_RI1(R0, 0x22),	PIO_OUT_RI1(R0, NE2K_REG_CMD),
	{UDI_PIO_SUB|UDI_PIO_R1, UDI_PIO_1BYTE, UDI_PIO_R7},
	{UDI_PIO_CSKIP|UDI_PIO_R1, UDI_PIO_1BYTE, UDI_PIO_Z},
	{UDI_PIO_BRANCH, 0, 3},	// 3: not empty
	{UDI_PIO_END_IMM, UDI_PIO_2BYTE, 0},
	{UDI_PIO_LABEL, 0, 3},
	// Read header into regs, then data into buffer
	// - CMD = 0x22
	PIO_MOV_RI1(R0, 0x22),	PIO_OUT_RI1(R0, NE2K_REG_CMD),
	// - Clear RDMA flag
	PIO_MOV_RI1(R0, 0x40),	PIO_OUT_RI1(R0, NE2K_REG_ISR),
	// - Set up transaction for 1 page from CurRX
	PIO_MOV_RI1(R0, 0),
	PIO_MOV_RI1(R1, 1),
	PIO_OUT_RI1(R0, NE2K_REG_RSAR0),
	PIO_OUT_RI1(R7, NE2K_REG_RSAR1),	// Current RX page
	PIO_OUT_RI1(R0, NE2K_REG_RBCR0),
	PIO_OUT_RI1(R1, NE2K_REG_RBCR1),
	// - Start read
	PIO_MOV_RI1(R0, 0x0A),	PIO_OUT_RI1(R0, NE2K_REG_CMD),
	{UDI_PIO_DELAY, 0, 0},
	//  > Header to registers
	{UDI_PIO_IN|UDI_PIO_DIRECT|UDI_PIO_R6, UDI_PIO_2BYTE, NE2K_REG_MEM},	// Status,NextPacketPage
	{UDI_PIO_IN|UDI_PIO_DIRECT|UDI_PIO_R5, UDI_PIO_2BYTE, NE2K_REG_MEM},	// Length (bytes)
	{UDI_PIO_STORE|UDI_PIO_DIRECT|UDI_PIO_R4, UDI_PIO_2BYTE, UDI_PIO_R5},	// save length until return
	// [UDI port fix 16] The chip stores only good frames, and the next page
	// lies in the ring and is not this one. Otherwise the place in the ring
	// is lost.
	{UDI_PIO_STORE|UDI_PIO_DIRECT|UDI_PIO_R0, UDI_PIO_2BYTE, UDI_PIO_R6},
	{UDI_PIO_AND_IMM|UDI_PIO_R0, UDI_PIO_1BYTE, 0x01},
	{UDI_PIO_CSKIP|UDI_PIO_R0, UDI_PIO_1BYTE, UDI_PIO_NZ},
	{UDI_PIO_END_IMM, UDI_PIO_2BYTE, 2},
	{UDI_PIO_STORE|UDI_PIO_DIRECT|UDI_PIO_R0, UDI_PIO_2BYTE, UDI_PIO_R6},
	{UDI_PIO_SHIFT_RIGHT|UDI_PIO_DIRECT|UDI_PIO_R0, UDI_PIO_2BYTE, 8},
	{UDI_PIO_STORE|UDI_PIO_DIRECT|UDI_PIO_R1, UDI_PIO_2BYTE, UDI_PIO_R0},
	{UDI_PIO_SUB|UDI_PIO_R1, UDI_PIO_1BYTE, UDI_PIO_R7},
	{UDI_PIO_CSKIP|UDI_PIO_R1, UDI_PIO_1BYTE, UDI_PIO_NZ},
	{UDI_PIO_END_IMM, UDI_PIO_2BYTE, 2},
	{UDI_PIO_STORE|UDI_PIO_DIRECT|UDI_PIO_R1, UDI_PIO_2BYTE, UDI_PIO_R0},
	{UDI_PIO_ADD_IMM|UDI_PIO_R1, UDI_PIO_2BYTE, (udi_ubit16_t)-NE2K_RX_FIRST_PG},
	{UDI_PIO_CSKIP|UDI_PIO_R1, UDI_PIO_2BYTE, UDI_PIO_NNEG},
	{UDI_PIO_END_IMM, UDI_PIO_2BYTE, 2},
	{UDI_PIO_ADD_IMM|UDI_PIO_R0, UDI_PIO_2BYTE, (udi_ubit16_t)-(NE2K_RX_LAST_PG+1)},
	{UDI_PIO_CSKIP|UDI_PIO_R0, UDI_PIO_2BYTE, UDI_PIO_NEG},
	{UDI_PIO_END_IMM, UDI_PIO_2BYTE, 2},
	// [fix 10] Skip the frame unless 4+14 <= count <= 4+1518
	// [UDI port fix 16] as unsigned numbers: 0x8000 and more is too long
	{UDI_PIO_CSKIP|UDI_PIO_R5, UDI_PIO_2BYTE, UDI_PIO_NNEG},
	{UDI_PIO_BRANCH, 0, 4},
	{UDI_PIO_STORE|UDI_PIO_DIRECT|UDI_PIO_R0, UDI_PIO_2BYTE, UDI_PIO_R5},
	{UDI_PIO_ADD_IMM|UDI_PIO_R0, UDI_PIO_2BYTE, (udi_ubit16_t)-(4+14)},
	{UDI_PIO_CSKIP|UDI_PIO_R0, UDI_PIO_2BYTE, UDI_PIO_NNEG},
	{UDI_PIO_BRANCH, 0, 4},
	{UDI_PIO_STORE|UDI_PIO_DIRECT|UDI_PIO_R0, UDI_PIO_2BYTE, UDI_PIO_R5},
	{UDI_PIO_ADD_IMM|UDI_PIO_R0, UDI_PIO_2BYTE, (udi_ubit16_t)-(4+1518+1)},
	{UDI_PIO_CSKIP|UDI_PIO_R0, UDI_PIO_2BYTE, UDI_PIO_NEG},
	{UDI_PIO_BRANCH, 0, 4},
	//  > Data to buffer (126 words)
	PIO_MOV_RI1(R0, 0),	// - Buffer offset (incremented by 1 each iteration)
	PIO_MOV_RI1(R1, NE2K_REG_MEM),	// - Reg offset (no increment)
	PIO_MOV_RI1(R2, 256/2-2),
	{UDI_PIO_REP_IN_IND, UDI_PIO_2BYTE,
		UDI_PIO_REP_ARGS(UDI_PIO_BUF, UDI_PIO_R0, 1, UDI_PIO_R1, 0, UDI_PIO_R2)},
	PIO_MOV_RI1(R3, 256-4),
	// - Subtract 256-4 from length, if <=0 we've grabbed the entire packet
	{UDI_PIO_ADD_IMM|UDI_PIO_R5, UDI_PIO_2BYTE, -(256-4)},
	{UDI_PIO_LABEL, 0, 2},
	{UDI_PIO_CSKIP|UDI_PIO_R5, UDI_PIO_2BYTE, UDI_PIO_NZ},
	{UDI_PIO_BRANCH, 0, 1},	// 1: End if ==0
	{UDI_PIO_CSKIP|UDI_PIO_R5, UDI_PIO_2BYTE, UDI_PIO_NNEG},
	{UDI_PIO_BRANCH, 0, 1},	// 1: End if <0
	// - Read pages until all of packet RXd
	{UDI_PIO_ADD_IMM|UDI_PIO_DIRECT|UDI_PIO_R7, UDI_PIO_1BYTE, 1},
	{UDI_PIO_STORE|UDI_PIO_DIRECT|UDI_PIO_R0, UDI_PIO_1BYTE, UDI_PIO_R7},
	{UDI_PIO_ADD_IMM|UDI_PIO_R0, UDI_PIO_1BYTE, -(NE2K_RX_LAST_PG+1)},
	{UDI_PIO_CSKIP|UDI_PIO_R0, UDI_PIO_1BYTE, UDI_PIO_NZ},	// if R7-RX_LAST == 0
	{UDI_PIO_LOAD_IMM|UDI_PIO_R7, UDI_PIO_2BYTE, NE2K_RX_FIRST_PG},	// R7 = RX_FIRST
	//  > Transaction start
	PIO_MOV_RI1(R0, 0),
	PIO_MOV_RI1(R1, 1),
	PIO_OUT_RI1(R0, NE2K_REG_RSAR0),
	PIO_OUT_RI1(R7, NE2K_REG_RSAR1),	// Current RX page
	PIO_OUT_RI1(R0, NE2K_REG_RBCR0),
	PIO_OUT_RI1(R1, NE2K_REG_RBCR1),
	PIO_MOV_RI1(R0, 0x0A),	PIO_OUT_RI1(R0, NE2K_REG_CMD),
	{UDI_PIO_DELAY, 0, 0},
	//  > Data to buffer (128 words)
	// buffer offset maintained in R3
	PIO_MOV_RI1(R1, NE2K_REG_MEM),	// - Reg offset (no increment)
	PIO_MOV_RI1(R2, 256/2),	// - Six iterations
	{UDI_PIO_REP_IN_IND, UDI_PIO_2BYTE,
		UDI_PIO_REP_ARGS(UDI_PIO_BUF, UDI_PIO_R3, 1, UDI_PIO_R1, 0, UDI_PIO_R2)},
	{UDI_PIO_ADD_IMM|UDI_PIO_R3, UDI_PIO_2BYTE, 256},
	// - Jump to length check
	{UDI_PIO_ADD_IMM|UDI_PIO_R5, UDI_PIO_2BYTE, -256},
	{UDI_PIO_BRANCH, 0, 2},	// 2: Check against length
	
	// [fix 10] Bad frame: result 1, then on as for a good one
	{UDI_PIO_LABEL, 0, 4},
	PIO_MOV_RI1(R4, 1),
	// Cleanup
	{UDI_PIO_LABEL, 0, 1},
	// - Update next RX page, return status
	{UDI_PIO_STORE|UDI_PIO_DIRECT|UDI_PIO_R7, UDI_PIO_2BYTE, UDI_PIO_R6},	// Status,Next
	{UDI_PIO_SHIFT_RIGHT|UDI_PIO_DIRECT|UDI_PIO_R7, UDI_PIO_2BYTE, 8},	// Next
	PIO_MOV_RI1(R0, 0),
	{UDI_PIO_STORE|UDI_PIO_MEM|UDI_PIO_R0, UDI_PIO_1BYTE, UDI_PIO_R7},	// Store to mem[0]
	// [fix 10] BNRY = next - 1, wrapping to the last page
	{UDI_PIO_ADD_IMM|UDI_PIO_R7, UDI_PIO_1BYTE, (udi_ubit16_t)-1},
	{UDI_PIO_STORE|UDI_PIO_DIRECT|UDI_PIO_R0, UDI_PIO_1BYTE, UDI_PIO_R7},
	{UDI_PIO_ADD_IMM|UDI_PIO_R0, UDI_PIO_1BYTE, (udi_ubit16_t)-(NE2K_RX_FIRST_PG-1)},
	{UDI_PIO_CSKIP|UDI_PIO_R0, UDI_PIO_1BYTE, UDI_PIO_NZ},
	{UDI_PIO_LOAD_IMM|UDI_PIO_R7, UDI_PIO_2BYTE, NE2K_RX_LAST_PG},
	{UDI_PIO_OUT|UDI_PIO_DIRECT|UDI_PIO_R7, UDI_PIO_1BYTE, NE2K_REG_BNRY},
	
	{UDI_PIO_END, UDI_PIO_2BYTE, UDI_PIO_R4}	// Length
};
//
//
//
// [UDI port fix 12] Rewritten. Label 0 cleared all status, also of frames
// that came while the dispatcher had too few event CBs. An interrupt of
// another device on the line was answered with UDI_INTR_NO_EVENT, which
// claims it. Labels 2 and 3 did nothing, so the line stayed active.
udi_pio_trans_t	ne2k_pio_irqack[] = {
	// 0: Enable interrupts, then look for those that wait already
	PIO_MOV_RI1(R0, NE2K_IRQS),
	PIO_OUT_RI1(R0, NE2K_REG_IMR),
	// 1: Normal
	{UDI_PIO_LABEL, 0, 1},
	PIO_MOV_RI1(R6, 0),
	{UDI_PIO_LABEL, 0, 10},
	PIO_IN_RI1(R0, NE2K_REG_ISR),
	// - All ones: the card is gone
	{UDI_PIO_LOAD|UDI_PIO_DIRECT|UDI_PIO_R0, UDI_PIO_1BYTE, UDI_PIO_R1},
	{UDI_PIO_ADD_IMM|UDI_PIO_R1, UDI_PIO_1BYTE, 1},
	{UDI_PIO_CSKIP|UDI_PIO_R1, UDI_PIO_1BYTE, UDI_PIO_NZ},
	{UDI_PIO_BRANCH, 0, 4},
	{UDI_PIO_AND_IMM|UDI_PIO_R0, UDI_PIO_1BYTE, NE2K_IRQS},
	{UDI_PIO_CSKIP|UDI_PIO_R0, UDI_PIO_1BYTE, UDI_PIO_NZ},
	{UDI_PIO_BRANCH, 0, 4},
	PIO_OUT_RI1(R0, NE2K_REG_ISR),
	// - Reading the error counters clears them, and with them ISR.CNT
	PIO_IN_RI1(R1, NE2K_REG_CNTR0),
	PIO_IN_RI1(R1, NE2K_REG_CNTR1),
	PIO_IN_RI1(R1, NE2K_REG_CNTR2),
	// - IMR = 0. From label 2 it stays so until label 0 comes
	PIO_MOV_RI1(R1, 0),
	PIO_OUT_RI1(R1, NE2K_REG_IMR),
	{UDI_PIO_CSKIP|UDI_PIO_R6, UDI_PIO_1BYTE, UDI_PIO_Z},
	{UDI_PIO_END, UDI_PIO_2BYTE, UDI_PIO_R0},
	// - [UDI port fix 21] ISA interrupts are edges. A reason that came since
	// ISR was read kept the line active. Now it goes low and rises again.
	PIO_MOV_RI1(R1, NE2K_IRQS),
	PIO_OUT_RI1(R1, NE2K_REG_IMR),
	{UDI_PIO_END, UDI_PIO_2BYTE, UDI_PIO_R0},
	// 2: This takes the last event CB
	{UDI_PIO_LABEL, 0, 2},
	PIO_MOV_RI1(R6, 1),
	{UDI_PIO_BRANCH, 0, 10},
	// 3: No event CB. IMR is 0, unless ne2k_pio_enable has set it since:
	// clear it again, or the line stays active. ISR keeps the status for
	// label 0. [UDI port fix 19]
	{UDI_PIO_LABEL, 0, 3},
	PIO_MOV_RI1(R1, 0),
	PIO_OUT_RI1(R1, NE2K_REG_IMR),
	// Another device
	{UDI_PIO_LABEL, 0, 4},
	PIO_MOV_RI1(R0, UDI_INTR_UNCLAIMED),
	PIO_MOV_RI1(R1, 0),	// scratch offset
	{UDI_PIO_STORE|UDI_PIO_SCRATCH|UDI_PIO_R1, UDI_PIO_1BYTE, UDI_PIO_R0},
	{UDI_PIO_END_IMM, UDI_PIO_2BYTE, 0},
};
//
//
//
udi_pio_trans_t ne2k_pio_tx[] = {
	// [UDI port fix 19] The chip may still send: an interrupt from before a
	// reset can come after it, and then seems to belong to a later frame.
	// 1514 bytes take 1.2 ms; wait at most 200 times 10 us.
	PIO_MOV_RI1(R7, 200),
	{UDI_PIO_LABEL, 0, 3},
		PIO_IN_RI1(R0, NE2K_REG_CMD),
		{UDI_PIO_AND_IMM|UDI_PIO_R0, UDI_PIO_1BYTE, 0x04},
	{UDI_PIO_CSKIP|UDI_PIO_R0, UDI_PIO_1BYTE, UDI_PIO_NZ},
	{UDI_PIO_BRANCH, 0, 4},
		{UDI_PIO_DELAY, 0, 10},
		{UDI_PIO_ADD_IMM|UDI_PIO_R7, UDI_PIO_2BYTE, (udi_ubit16_t)-1},
		{UDI_PIO_CSKIP|UDI_PIO_R7, UDI_PIO_2BYTE, UDI_PIO_NZ},
		{UDI_PIO_END_IMM, UDI_PIO_2BYTE, 1},
	{UDI_PIO_BRANCH, 0, 3},
	{UDI_PIO_LABEL, 0, 4},
	// Switch to page 0
	// CMD = 0x40|0x21 [Page1, NoDMA, Stop]
	PIO_MOV_RI1(R0, 0x22),
	PIO_OUT_RI1(R0, NE2K_REG_CMD),
	// Clear RDMA
	PIO_MOV_RI1(R0, 0x40),
	PIO_OUT_RI1(R0, NE2K_REG_ISR),
	// Send size (TBCR, RBCR)
	PIO_MOV_RI1(R1, 0x00),
	{UDI_PIO_LOAD|UDI_PIO_MEM|UDI_PIO_R1, UDI_PIO_2BYTE, UDI_PIO_R0},
	PIO_OUT_RI1(R0, NE2K_REG_TBCR0),
	{UDI_PIO_SHIFT_RIGHT|UDI_PIO_R0, UDI_PIO_2BYTE, 8},
	PIO_OUT_RI1(R0, NE2K_REG_TBCR1),
	// [UDI port fix 19] the chip gets words, so its count must be even
	{UDI_PIO_LOAD|UDI_PIO_MEM|UDI_PIO_R1, UDI_PIO_2BYTE, UDI_PIO_R0},
	{UDI_PIO_ADD_IMM|UDI_PIO_R0, UDI_PIO_2BYTE, 1},
	{UDI_PIO_AND_IMM|UDI_PIO_R0, UDI_PIO_2BYTE, 0xFFFE},
	PIO_OUT_RI1(R0, NE2K_REG_RBCR0),
	{UDI_PIO_SHIFT_RIGHT|UDI_PIO_R0, UDI_PIO_2BYTE, 8},
	PIO_OUT_RI1(R0, NE2K_REG_RBCR1),
	// Set up transfer
	PIO_MOV_RI1(R0, 0x00),
	PIO_OUT_RI1(R0, NE2K_REG_RSAR0),
	PIO_MOV_RI1(R0, NE2K_TX_FIRST_PG),	// single TX memory range
	PIO_OUT_RI1(R0, NE2K_REG_RSAR1),
	// Start
	PIO_MOV_RI1(R0, 0x12),
	PIO_OUT_RI1(R0, NE2K_REG_CMD),
	// Send data
	PIO_MOV_RI1(R1, 0x00),
	{UDI_PIO_LOAD|UDI_PIO_MEM|UDI_PIO_R1, UDI_PIO_2BYTE, UDI_PIO_R0},
	{UDI_PIO_SHIFT_RIGHT|UDI_PIO_R0, UDI_PIO_2BYTE, 1},	// - Iterations
	PIO_MOV_RI1(R1, NE2K_REG_MEM),	// - Reg offset (no increment)
	PIO_MOV_RI1(R2, 0),	// - Offset (inc by 2 bytes)
	{UDI_PIO_REP_OUT_IND, UDI_PIO_2BYTE,
		UDI_PIO_REP_ARGS(UDI_PIO_BUF, UDI_PIO_R2, 1, UDI_PIO_R1, 0, UDI_PIO_R0)},
	// [UDI port fix 6] odd length: the words above leave one byte, so the
	// remote byte count never reaches 0 and the RDC wait below spun
	// forever.  Send the last byte (buffer offset len-1) as one more word.
	PIO_MOV_RI1(R1, 0x00),
	{UDI_PIO_LOAD|UDI_PIO_MEM|UDI_PIO_R1, UDI_PIO_2BYTE, UDI_PIO_R0},	// R0 = len
	{UDI_PIO_LOAD|UDI_PIO_DIRECT|UDI_PIO_R0, UDI_PIO_2BYTE, UDI_PIO_R3},	// R3 = len
	{UDI_PIO_AND_IMM|UDI_PIO_R3, UDI_PIO_2BYTE, 1},
	{UDI_PIO_CSKIP|UDI_PIO_R3, UDI_PIO_2BYTE, UDI_PIO_NZ},		// odd: go on
	{UDI_PIO_BRANCH, 0, 2},						// even: skip
	{UDI_PIO_ADD_IMM|UDI_PIO_R0, UDI_PIO_2BYTE, (udi_ubit16_t)-1},	// R0 = len-1
	{UDI_PIO_LOAD|UDI_PIO_BUF|UDI_PIO_R0, UDI_PIO_1BYTE, UDI_PIO_R4},	// last byte
	{UDI_PIO_OUT|UDI_PIO_DIRECT|UDI_PIO_R4, UDI_PIO_2BYTE, NE2K_REG_MEM},
	{UDI_PIO_LABEL, 0, 2},
	// Wait for completion (TODO: IRQ quit and wait for IRQ)
	// [UDI port fix 13] at most 1000 times 1 us
	PIO_MOV_RI1(R7, 1000),
	{UDI_PIO_LABEL, 0, 1},
		{UDI_PIO_DELAY, 0, 1},
		{UDI_PIO_ADD_IMM|UDI_PIO_R7, UDI_PIO_2BYTE, (udi_ubit16_t)-1},
		{UDI_PIO_CSKIP|UDI_PIO_R7, UDI_PIO_2BYTE, UDI_PIO_NZ},
		{UDI_PIO_END_IMM, UDI_PIO_2BYTE, 1},
		PIO_IN_RI1(R0, NE2K_REG_ISR),
		{UDI_PIO_AND_IMM|UDI_PIO_R0, UDI_PIO_1BYTE, 0x40},
	{UDI_PIO_CSKIP+UDI_PIO_R0, UDI_PIO_1BYTE, UDI_PIO_NZ},
	{UDI_PIO_BRANCH, 0, 1},
	
	// Request send
	PIO_MOV_RI1(R0, NE2K_TX_FIRST_PG),
	PIO_OUT_RI1(R0, NE2K_REG_TPSR),
	PIO_MOV_RI1(R0, 0x10|0x04|0x02),
	PIO_OUT_RI1(R0, NE2K_REG_CMD),
	{UDI_PIO_END_IMM, UDI_PIO_2BYTE, 0},
};

struct {
	udi_pio_trans_t	*trans_list;
	udi_ubit16_t	list_length;
	udi_ubit16_t	pio_attributes;
} ne2k_pio_ops[] = {
	[NE2K_PIO_RESET]  = {ne2k_pio_reset, ARRAY_SIZEOF(ne2k_pio_reset), 0},
	[NE2K_PIO_ENABLE] = {ne2k_pio_enable, ARRAY_SIZEOF(ne2k_pio_enable), 0},
	[NE2K_PIO_RX]     = {ne2k_pio_rx, ARRAY_SIZEOF(ne2k_pio_rx), 0},
	[NE2K_PIO_IRQACK] = {ne2k_pio_irqack, ARRAY_SIZEOF(ne2k_pio_irqack), 0},
	[NE2K_PIO_FILTER] = {ne2k_pio_filter, ARRAY_SIZEOF(ne2k_pio_filter), 0},
	[NE2K_PIO_TX]     = {ne2k_pio_tx, ARRAY_SIZEOF(ne2k_pio_tx), 0},
};
const int NE2K_NUM_PIO_OPS = ARRAY_SIZEOF(ne2k_pio_ops);
