/*
 * drivers/udi_i8042/i8042.c -- UDI driver for the PC keyboard controller
 * (Intel 8042 and its chipset successors, e.g. the EC's emulation on
 * laptops) with a PS/2 keyboard and a PS/2 mouse behind it, as a
 * udi_x_input provider (meta/input/udi_x_input.h), like drivers/udi_uhid.
 *
 * Parent: the bus bridge (udi_bridge): register set UDI_PCI_BAR_0 covers
 *         the data port (offset 0, port 0x60) and the status/command port
 *         (offset 4, port 0x64); interrupt 0 is the keyboard's (IRQ 1),
 *         interrupt 1 the auxiliary port's (IRQ 12).  The controller has
 *         no PCI function: the OS presents it with the fake identity in
 *         udiprops.txt (as the reference bridges do for the PC CMOS).
 * Children: 0 the keyboard, 1 the mouse, each through udi_x_input, for
 *         the devices that answered at bind.
 *
 * Written from the IBM PS/2 Hardware Interface Technical Reference
 * (keyboard/auxiliary device controller: status register, command byte,
 * controller commands 20/60/A7/A8/A9/AA/AB/AD/AE/D4; keyboard and
 * auxiliary device command sets: FF reset and the BAT codes, F0 scan
 * set, ED LEDs, F4 enable, F3 sample rate, F2 identify, E8 resolution,
 * FA acknowledge and FE resend; the 3-byte mouse packet), the Microsoft
 * Keyboard Scan Code Specification 1.3a (scan code set 2 and its mapping
 * to HID usages, the Print Screen and Pause sequences), Microsoft's
 * IntelliMouse PS/2 notes (sample rates 200, 100, 80 then ID 3: a
 * fourth packet byte for the wheel) and the HID Usage Tables.  No code
 * was taken from any other driver.
 *
 * The controller runs with translation off, so the keyboard's scan code
 * set 2 reaches the driver as it is (the controller's set 1 translation
 * loses information).  Initialisation is polled, with UDI timers between
 * polls; the interrupts are attached only once the devices are set up,
 * and only then are the controller's IRQ bits turned on, so no byte can
 * sit unannounced in the output buffer.  At run time every byte comes
 * through the interrupt preprocessing (status and data read together;
 * the status's AUXB bit says which port it came from).
 *
 * Touchpads: the EeePC 901's touchpad (Elantech; Synaptics on other
 * machines) starts in plain PS/2 mode and is handled here as a standard
 * mouse (it answers the IntelliMouse knock or not, depending on the
 * firmware).  Absolute/multi-finger modes need the vendor's own
 * knock sequences and packet formats; they are not implemented.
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

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_PCI_VERSION		0x101
#ifndef UDI_X_INPUT_VERSION
#define UDI_X_INPUT_VERSION	0x091
#endif
#include <udi.h>
#include <udi_physio.h>
#include <udi_pci.h>
#include <udi_x_input.h>

#define K_META_BUS	1	/* udi_bridge: parent */
#define K_META_IN	2	/* udi_x_input: children */

#define K_OPS_BUS	1
#define K_OPS_IN	2
#define K_OPS_IRQ	3

#define K_CB_GCB	1
#define K_CB_EVENT	2
#define K_CB_INTR	3
#define K_CB_INTR_EVENT	4
#define K_CB_DETACH	5

#define K_REGSET	UDI_PCI_BAR_0
#define P_DATA		0
#define P_STATUS	4	/* read: status; write: command */

#define N_EV		4	/* event cbs per child */
#define N_INTR_EV	4	/* interrupt event cbs per attachment */
#define N_CMD		24	/* command queue */
#define N_LEDQ		8	/* SET_LEDS requests queued */
#define T_CMD_MS	100	/* response timeout */
#define T_RESET_MS	1500	/* BAT after reset */
#define T_PKT_MS	60	/* a mouse packet must complete within */
#define IBF_TRIES	2000
#define ACC_MAX		0x00FFFFFFL

/* status register */
#define ST_OBF		0x01
#define ST_IBF		0x02
#define ST_AUXB		0x20
#define ST_TIMEOUT	0x40
#define ST_PARITY	0x80

/* command byte */
#define CFG_IRQ1	0x01
#define CFG_IRQ12	0x02
#define CFG_KBD_OFF	0x10
#define CFG_AUX_OFF	0x20
#define CFG_XLATE	0x40

/* controller commands */
#define C_READ_CFG	0x20
#define C_WRITE_CFG	0x60
#define C_AUX_OFF	0xA7
#define C_AUX_ON	0xA8
#define C_AUX_TEST	0xA9
#define C_SELF_TEST	0xAA
#define C_KBD_TEST	0xAB
#define C_KBD_OFF	0xAD
#define C_KBD_ON	0xAE

/* device bytes */
#define D_ACK		0xFA
#define D_RESEND	0xFE
#define D_BAT_OK	0xAA
#define D_BAT_FAIL	0xFC

/* usage pages */
#define PAGE_GD		0x01
#define PAGE_KEY	0x07
#define PAGE_BUTTON	0x09
#define PAGE_CONSUMER	0x0C
#define GD_X		0x30
#define GD_Y		0x31
#define GD_WHEEL	0x38
#define KEY_PAUSE	0x48

/* ---- PIO -------------------------------------------------------------- */

#define B1	UDI_PIO_1BYTE
#define B2	UDI_PIO_2BYTE
#define B4	UDI_PIO_4BYTE
#define R0	UDI_PIO_R0
#define R1	UDI_PIO_R1
#define R2	UDI_PIO_R2
#define R5	UDI_PIO_R5
#define R6	UDI_PIO_R6
#define MINUS(n)	((udi_ubit16_t)(0x10000L - (n)))
#define MOV(rd, rs)	{ UDI_PIO_STORE + UDI_PIO_DIRECT + (rd), B4, (rs) }
#define IMM(r, v)	{ UDI_PIO_LOAD_IMM + (r), B2, (v) }
#define LABEL(n)	{ UDI_PIO_LABEL, 0, (n) }
#define BR(n)		{ UDI_PIO_BRANCH, 0, (n) }
#define SKIPZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_Z }
#define SKIPNZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_NZ }
#define ENDI(v)		{ UDI_PIO_END_IMM, B2, (v) }
#define IN(r, p)	{ UDI_PIO_IN + UDI_PIO_DIRECT + (r), B1, (p) }
#define OUT(r, p)	{ UDI_PIO_OUT + UDI_PIO_DIRECT + (r), B1, (p) }
#define LDM0(r)		IMM(R6, 0), { UDI_PIO_LOAD + UDI_PIO_MEM + R6, B1, (r) }
/* wait for the input buffer to empty; on timeout end with 1 */
#define IBF_WAIT(l)	IMM(R5, IBF_TRIES), \
			LABEL(l), \
			IN(R1, P_STATUS), \
			{ UDI_PIO_AND_IMM + R1, B4, ST_IBF }, \
			SKIPNZ(R1), BR((l) + 1), \
			{ UDI_PIO_ADD_IMM + R5, B4, MINUS(1) }, \
			SKIPZ(R5), BR(l), \
			ENDI(1), \
			LABEL((l) + 1)

/*
 * Entry labels (results: 0 done, 1 input buffer never emptied):
 *   1  controller command mem[0]
 *   2  data byte mem[0] (keyboard, or a controller command's argument)
 *   3  auxiliary device byte: D4 then mem[0]
 *   4  read one byte if there is one: ends with status << 8 | data, or 0
 *   5  read and drop whatever is waiting (at most 32 bytes)
 */
static udi_pio_trans_t io_list[] = {
	LABEL(1),
	IBF_WAIT(10),
	LDM0(R0), OUT(R0, P_STATUS),
	ENDI(0),

	LABEL(2),
	IBF_WAIT(12),
	LDM0(R0), OUT(R0, P_DATA),
	ENDI(0),

	LABEL(3),
	IBF_WAIT(14),
	IMM(R0, 0xD4), OUT(R0, P_STATUS),
	IBF_WAIT(16),
	LDM0(R0), OUT(R0, P_DATA),
	ENDI(0),

	LABEL(4),
	IN(R0, P_STATUS),
	MOV(R1, R0), { UDI_PIO_AND_IMM + R1, B4, ST_OBF },
	SKIPNZ(R1), BR(20),
	IN(R2, P_DATA),
	{ UDI_PIO_SHIFT_LEFT + R0, B4, 8 },
	{ UDI_PIO_OR + R0, B4, R2 },
	{ UDI_PIO_END, B2, R0 },
	LABEL(20),
	ENDI(0),

	LABEL(5),
	IMM(R5, 32),
	LABEL(22),
	IN(R0, P_STATUS),
	{ UDI_PIO_AND_IMM + R0, B4, ST_OBF },
	SKIPNZ(R0), BR(23),
	IN(R0, P_DATA),
	{ UDI_PIO_ADD_IMM + R5, B4, MINUS(1) },
	SKIPZ(R5), BR(22),
	LABEL(23),
	ENDI(0)
};

#define L_CMD		1
#define L_DATA		2
#define L_AUX		3
#define L_POLL		4
#define L_FLUSH		5

/*
 * Interrupt preprocessing: a byte waiting from this list's port ->
 * status << 8 | data.  IRQ 1 claims keyboard-side bytes (AUXB clear),
 * IRQ 12 auxiliary bytes (AUXB set), so neither handler takes the
 * other's byte when the lines are polled or shared.
 */
static udi_pio_trans_t isr_kbd_list[] = {
	IMM(R0, UDI_INTR_NO_EVENT), IMM(R1, 0),
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 },
	ENDI(0),
	LABEL(1), LABEL(2), LABEL(3),
	IN(R0, P_STATUS),
	MOV(R1, R0), { UDI_PIO_AND_IMM + R1, B4, ST_OBF },
	SKIPNZ(R1), BR(9),
	MOV(R1, R0), { UDI_PIO_AND_IMM + R1, B4, ST_AUXB },
	SKIPZ(R1), BR(9),
	IN(R2, P_DATA),
	{ UDI_PIO_SHIFT_LEFT + R0, B4, 8 },
	{ UDI_PIO_OR + R0, B4, R2 },
	{ UDI_PIO_END, B2, R0 },
	LABEL(9),
	IMM(R0, UDI_INTR_UNCLAIMED), IMM(R1, 0),
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 },
	ENDI(0)
};

static udi_pio_trans_t isr_aux_list[] = {
	IMM(R0, UDI_INTR_NO_EVENT), IMM(R1, 0),
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 },
	ENDI(0),
	LABEL(1), LABEL(2), LABEL(3),
	IN(R0, P_STATUS),
	MOV(R1, R0), { UDI_PIO_AND_IMM + R1, B4, ST_OBF },
	SKIPNZ(R1), BR(9),
	MOV(R1, R0), { UDI_PIO_AND_IMM + R1, B4, ST_AUXB },
	SKIPNZ(R1), BR(9),
	IN(R2, P_DATA),
	{ UDI_PIO_SHIFT_LEFT + R0, B4, 8 },
	{ UDI_PIO_OR + R0, B4, R2 },
	{ UDI_PIO_END, B2, R0 },
	LABEL(9),
	IMM(R0, UDI_INTR_UNCLAIMED), IMM(R1, 0),
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 },
	ENDI(0)
};

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))

/* ---- scan code set 2 -> HID usages -------------------------------------- */

typedef struct {
	udi_ubit8_t	code;
	udi_ubit8_t	usage;
} sc_map_t;

/* single-byte codes: keyboard page */
static const sc_map_t sc2[] = {
	{ 0x01, 0x42 }, { 0x03, 0x3E }, { 0x04, 0x3C }, { 0x05, 0x3A },
	{ 0x06, 0x3B }, { 0x07, 0x45 }, { 0x09, 0x43 }, { 0x0A, 0x41 },
	{ 0x0B, 0x3F }, { 0x0C, 0x3D }, { 0x0D, 0x2B }, { 0x0E, 0x35 },
	{ 0x11, 0xE2 }, { 0x12, 0xE1 }, { 0x13, 0x88 }, { 0x14, 0xE0 },
	{ 0x15, 0x14 }, { 0x16, 0x1E }, { 0x1A, 0x1D }, { 0x1B, 0x16 },
	{ 0x1C, 0x04 }, { 0x1D, 0x1A }, { 0x1E, 0x1F }, { 0x21, 0x06 },
	{ 0x22, 0x1B }, { 0x23, 0x07 }, { 0x24, 0x08 }, { 0x25, 0x21 },
	{ 0x26, 0x20 }, { 0x29, 0x2C }, { 0x2A, 0x19 }, { 0x2B, 0x09 },
	{ 0x2C, 0x17 }, { 0x2D, 0x15 }, { 0x2E, 0x22 }, { 0x31, 0x11 },
	{ 0x32, 0x05 }, { 0x33, 0x0B }, { 0x34, 0x0A }, { 0x35, 0x1C },
	{ 0x36, 0x23 }, { 0x3A, 0x10 }, { 0x3B, 0x0D }, { 0x3C, 0x18 },
	{ 0x3D, 0x24 }, { 0x3E, 0x25 }, { 0x41, 0x36 }, { 0x42, 0x0E },
	{ 0x43, 0x0C }, { 0x44, 0x12 }, { 0x45, 0x27 }, { 0x46, 0x26 },
	{ 0x49, 0x37 }, { 0x4A, 0x38 }, { 0x4B, 0x0F }, { 0x4C, 0x33 },
	{ 0x4D, 0x13 }, { 0x4E, 0x2D }, { 0x51, 0x87 }, { 0x52, 0x34 },
	{ 0x54, 0x2F }, { 0x55, 0x2E }, { 0x58, 0x39 }, { 0x59, 0xE5 },
	{ 0x5A, 0x28 }, { 0x5B, 0x30 }, { 0x5D, 0x31 }, { 0x61, 0x64 },
	{ 0x64, 0x8A }, { 0x66, 0x2A }, { 0x67, 0x8B }, { 0x69, 0x59 },
	{ 0x6A, 0x89 }, { 0x6B, 0x5C }, { 0x6C, 0x5F }, { 0x70, 0x62 },
	{ 0x71, 0x63 }, { 0x72, 0x5A }, { 0x73, 0x5D }, { 0x74, 0x5E },
	{ 0x75, 0x60 }, { 0x76, 0x29 }, { 0x77, 0x53 }, { 0x78, 0x44 },
	{ 0x79, 0x57 }, { 0x7A, 0x5B }, { 0x7B, 0x56 }, { 0x7C, 0x55 },
	{ 0x7D, 0x61 }, { 0x7E, 0x47 }, { 0x83, 0x40 },
	{ 0x84, 0x46 }		/* Alt + Print Screen (SysRq) */
};

typedef struct {
	udi_ubit8_t	code;		/* after E0 */
	udi_ubit8_t	page;
	udi_ubit16_t	usage;
} sc_e0_t;

/* E0-prefixed codes (E0 12 and E0 59 are Print Screen's fake shifts) */
static const sc_e0_t sc2_e0[] = {
	{ 0x11, PAGE_KEY, 0xE6 }, { 0x14, PAGE_KEY, 0xE4 },
	{ 0x1F, PAGE_KEY, 0xE3 }, { 0x27, PAGE_KEY, 0xE7 },
	{ 0x2F, PAGE_KEY, 0x65 }, { 0x4A, PAGE_KEY, 0x54 },
	{ 0x5A, PAGE_KEY, 0x58 }, { 0x69, PAGE_KEY, 0x4D },
	{ 0x6B, PAGE_KEY, 0x50 }, { 0x6C, PAGE_KEY, 0x4A },
	{ 0x70, PAGE_KEY, 0x49 }, { 0x71, PAGE_KEY, 0x4C },
	{ 0x72, PAGE_KEY, 0x51 }, { 0x74, PAGE_KEY, 0x4F },
	{ 0x75, PAGE_KEY, 0x52 }, { 0x7A, PAGE_KEY, 0x4E },
	{ 0x7D, PAGE_KEY, 0x4B }, { 0x7C, PAGE_KEY, 0x46 },
	{ 0x7E, PAGE_KEY, KEY_PAUSE },	/* Ctrl + Pause (Break) */
	{ 0x37, PAGE_GD, 0x81 }, { 0x3F, PAGE_GD, 0x82 },
	{ 0x5E, PAGE_GD, 0x83 },
	{ 0x4D, PAGE_CONSUMER, 0xB5 }, { 0x15, PAGE_CONSUMER, 0xB6 },
	{ 0x3B, PAGE_CONSUMER, 0xB7 }, { 0x34, PAGE_CONSUMER, 0xCD },
	{ 0x23, PAGE_CONSUMER, 0xE2 }, { 0x32, PAGE_CONSUMER, 0xE9 },
	{ 0x21, PAGE_CONSUMER, 0xEA }, { 0x50, PAGE_CONSUMER, 0x183 },
	{ 0x48, PAGE_CONSUMER, 0x18A }, { 0x2B, PAGE_CONSUMER, 0x192 },
	{ 0x40, PAGE_CONSUMER, 0x194 }, { 0x10, PAGE_CONSUMER, 0x221 },
	{ 0x3A, PAGE_CONSUMER, 0x223 }, { 0x38, PAGE_CONSUMER, 0x224 },
	{ 0x30, PAGE_CONSUMER, 0x225 }, { 0x28, PAGE_CONSUMER, 0x226 },
	{ 0x20, PAGE_CONSUMER, 0x227 }, { 0x18, PAGE_CONSUMER, 0x22A }
};

/* key index: keyboard page usage 0..255, else 256 + index in sc2_e0 */
#define N_E0		(sizeof sc2_e0 / sizeof sc2_e0[0])
#define N_KEYS		(256 + 48)
#define KEY_BYTES	(N_KEYS / 8)

/* ---- state -------------------------------------------------------------- */

struct k_rdata;

typedef struct {
	struct k_rdata	*rd;
	udi_ubit32_t	child_ID;
} k_chan_t;

enum { C_NONE, C_BOUND, C_UNBINDING };
enum { PORT_KBD, PORT_AUX };
enum { T_CTRL, T_KBD, T_AUX };	/* command targets */

struct k_cmd;
typedef void k_done_t(struct k_rdata *rd, struct k_cmd *c, udi_status_t st);

typedef struct k_cmd {
	udi_ubit8_t	target;		/* T_* */
	udi_ubit8_t	b[2];		/* bytes to send */
	udi_ubit8_t	nb;
	udi_ubit8_t	nresp;		/* bytes expected after the ACK(s) */
	udi_ubit8_t	resp[3];
	udi_ubit8_t	nr;
	udi_ubit16_t	timeout_ms;
	k_done_t	*done;
	void		*arg;
} k_cmd_t;

/* one input device (a child) */
typedef struct {
	udi_boolean_t	present;	/* answered at bind: a child */
	udi_boolean_t	running;	/* set up: its bytes are input */
	int		child;		/* C_* */
	udi_channel_t	chan;
	udi_x_input_bind_cb_t *unbind_cb;
	udi_x_input_event_cb_t *ev_free[N_EV];
	int		n_ev, n_ev_free;
	udi_boolean_t	dropped;
	unsigned	n_dropped;
	udi_boolean_t	gone_sent;
	udi_boolean_t	state_lost;	/* next batch: STATE_LOST */
	udi_ubit16_t	frame_seq;
} k_dev_t;

typedef struct k_rdata {
	udi_init_context_t init_context;

	/* parent */
	udi_cb_t	*active_cb;
	udi_bus_bind_cb_t *bind_cb;
	udi_pio_handle_t pio, isr[2];
	udi_ubit8_t	*mem;
	udi_cb_t	*io_gcb, *tmo_gcb;
	udi_channel_t	intr_chan[2];
	udi_boolean_t	intr_attached[2];
	int		n_intr_ev;
	int		attach_i;
	int		detach_left;
	int		init_i;
	udi_boolean_t	bound;
	udi_boolean_t	irq_mode;	/* bytes come as interrupts */

	/* controller */
	udi_ubit8_t	cfg;
	udi_boolean_t	dual;
	udi_boolean_t	kbd_port, aux_port;
	int		init_step;
	udi_boolean_t	wheel;		/* reported to the client */
	udi_boolean_t	pkt4;		/* the mouse sends 4-byte packets */
	udi_ubit8_t	mouse_id;

	/* command engine */
	k_cmd_t		q[N_CMD];
	int		q_head, q_len;
	int		sent;		/* bytes of q[q_head] sent */
	udi_boolean_t	resp_phase;	/* all sent (and acked): responses */
	unsigned	cmd_seq;	/* counts finished commands */
	int		detach_i;
	int		tries;
	udi_boolean_t	io_busy;	/* a trans on io_gcb */
	udi_boolean_t	waiting;	/* for a response */
	udi_boolean_t	tmo_on;
	udi_timestamp_t	wait_start;

	/* keyboard */
	k_dev_t		dev[2];
	udi_ubit8_t	cur[KEY_BYTES], seen[KEY_BYTES];
	udi_boolean_t	e0, f0;
	int		e1_left;	/* Pause sequence bytes to swallow */
	udi_ubit8_t	leds;		/* HID LED bits */
	udi_x_input_ctrl_cb_t *ledq[N_LEDQ];
	int		led_head, led_len;
	udi_boolean_t	led_busy;
	udi_boolean_t	kbd_reinit;

	/* mouse */
	udi_ubit8_t	pkt[4];
	int		pkt_n;
	udi_timestamp_t	pkt_ts;
	udi_ubit8_t	cur_btn, seen_btn;
	udi_sbit32_t	acc_x, acc_y, acc_w;
	udi_boolean_t	mouse_reinit;

	/* management */
	udi_mgmt_cb_t	*unbind_mgmt;
	int		enum_pos;
	udi_boolean_t	quiescing;
	udi_boolean_t	suspended;	/* UDI_DMGMT_SUSPEND .. RESUME */
	udi_mgmt_cb_t	*suspend_mgmt;	/* SUSPEND waits for the engine */
	udi_boolean_t	resuming;	/* set-ups re-run after RESUME */
} k_rdata_t;

static void eng_kick(k_rdata_t *rd);
static void init_next(k_rdata_t *rd);
static void dev_flush(k_rdata_t *rd, int port);
static void child_unbind_try(k_rdata_t *rd, int port);
static void teardown_try(k_rdata_t *rd);
static void led_next(k_rdata_t *rd);
static void suspend_try(k_rdata_t *rd);

/* ---- key state ------------------------------------------------------------ */

static void
key_set(udi_ubit8_t *map, int k, int down)
{
	if (down)
		map[k >> 3] |= (udi_ubit8_t)(1 << (k & 7));
	else
		map[k >> 3] &= (udi_ubit8_t)~(1 << (k & 7));
}

static int
key_get(const udi_ubit8_t *map, int k)
{
	return (map[k >> 3] >> (k & 7)) & 1;
}

static void
key_usage(int k, udi_ubit16_t *page, udi_ubit16_t *usage)
{
	if (k < 256) {
		*page = PAGE_KEY;
		*usage = (udi_ubit16_t)k;
	} else {
		*page = sc2_e0[k - 256].page;
		*usage = sc2_e0[k - 256].usage;
	}
}

static void
ev_put(udi_x_input_event_t *ev, int *n, udi_ubit16_t page,
       udi_ubit16_t usage, udi_ubit8_t flags, udi_sbit32_t value)
{
	udi_x_input_event_t *e;

	if (*n >= UDI_X_INPUT_MAX_EVENTS)
		return;
	e = &ev[(*n)++];
	e->page = page;
	e->usage = usage;
	e->flags = flags;
	e->slot = 0;
	e->reserved[0] = e->reserved[1] = 0;
	e->value = value;
}

/*
 * The keyboard's changes the client has not seen, releases first: each
 * event marks its key seen, so a batch cut at MAX_EVENTS leaves the
 * rest for the next one.
 */
static int
kbd_batch(k_rdata_t *rd, udi_x_input_event_t *ev)
{
	int n = 0, k, pass;
	udi_ubit16_t page, usage;

	for (pass = 0; pass < 2; pass++)
		for (k = 0; k < N_KEYS && n < UDI_X_INPUT_MAX_EVENTS; k++) {
			int c = key_get(rd->cur, k), s = key_get(rd->seen, k);

			if (c == s || c != pass)
				continue;
			key_usage(k, &page, &usage);
			ev_put(ev, &n, page, usage, 0, c);
			key_set(rd->seen, k, c);
		}
	return n;
}

static int
mouse_batch(k_rdata_t *rd, udi_x_input_event_t *ev)
{
	int n = 0, i, pass;
	udi_ubit8_t bit;

	for (pass = 0; pass < 2; pass++)
		for (i = 0; i < 3; i++) {
			bit = (udi_ubit8_t)(1 << i);
			if (((rd->cur_btn ^ rd->seen_btn) & bit) &&
			    ((rd->cur_btn & bit) != 0) == pass)
				ev_put(ev, &n, PAGE_BUTTON,
				       (udi_ubit16_t)(i + 1), 0, pass);
		}
	rd->seen_btn = rd->cur_btn;
	if (rd->acc_x != 0)
		ev_put(ev, &n, PAGE_GD, GD_X, UDI_X_INPUT_REL, rd->acc_x);
	if (rd->acc_y != 0)
		ev_put(ev, &n, PAGE_GD, GD_Y, UDI_X_INPUT_REL, rd->acc_y);
	if (rd->acc_w != 0)
		ev_put(ev, &n, PAGE_GD, GD_WHEEL, UDI_X_INPUT_REL, rd->acc_w);
	rd->acc_x = rd->acc_y = rd->acc_w = 0;
	return n;
}

/* send what the client of `port` has not seen; FALSE if no cb was free */
static udi_boolean_t
flush_port(k_rdata_t *rd, int port)
{
	k_dev_t *d = &rd->dev[port];
	udi_x_input_event_t ev[UDI_X_INPUT_MAX_EVENTS];
	udi_x_input_event_cb_t *cb;
	int n;

	while (d->child == C_BOUND && !d->gone_sent) {
		if (d->n_ev_free == 0)
			return FALSE;
		n = port == PORT_KBD ? kbd_batch(rd, ev) : mouse_batch(rd, ev);
		if (n == 0 && !d->state_lost)
			return TRUE;
		cb = d->ev_free[--d->n_ev_free];
		udi_memcpy(cb->ev, ev, (udi_size_t)n * sizeof ev[0]);
		cb->count = (udi_ubit8_t)n;
		cb->flags = (udi_ubit8_t)((d->dropped ? UDI_X_INPUT_DROPPED : 0) |
			(d->state_lost ? UDI_X_INPUT_STATE_LOST : 0));
		cb->frame_seq = d->frame_seq++;
		cb->ev_time.sec = cb->ev_time.nsec = 0;	/* no env clock */
		d->dropped = FALSE;
		d->state_lost = FALSE;
		udi_x_input_event_ind(cb);
	}
	return TRUE;
}

/*
 * A report changed the device's state.  If the client cannot take it
 * now the state difference waits (keys: cur vs seen; mouse: summed
 * motion) and the next batch says DROPPED.
 */
static void
dev_flush(k_rdata_t *rd, int port)
{
	k_dev_t *d = &rd->dev[port];

	if (d->child != C_BOUND)
		return;
	if (!flush_port(rd, port)) {
		if (d->n_dropped++ < 4)
			udi_debug_printf("i8042: %s report held, client "
					 "slow\n", port ? "mouse" : "keyboard");
		d->dropped = TRUE;
	}
}

/* ---- keyboard bytes --------------------------------------------------------- */

static int
sc2_key(udi_ubit8_t code)
{
	unsigned i;

	for (i = 0; i < NELEM(sc2); i++)
		if (sc2[i].code == code)
			return sc2[i].usage;
	return -1;
}

static int
sc2_e0_key(udi_ubit8_t code)
{
	unsigned i;

	for (i = 0; i < N_E0; i++)
		if (sc2_e0[i].code == code)
			return sc2_e0[i].page == PAGE_KEY ?
				sc2_e0[i].usage : (int)(256 + i);
	return -1;
}

static void kbd_setup(k_rdata_t *rd);

static void
kbd_byte(k_rdata_t *rd, udi_ubit8_t b)
{
	int k, down;

	if (rd->e1_left > 0) {
		/* Pause: E1 14 77 E1 F0 14 F0 77, make only */
		if (--rd->e1_left == 0) {
			key_set(rd->cur, KEY_PAUSE, 1);
			dev_flush(rd, PORT_KBD);
			key_set(rd->cur, KEY_PAUSE, 0);
			dev_flush(rd, PORT_KBD);
		}
		return;
	}
	switch (b) {
	case 0xE0:
		rd->e0 = TRUE;
		return;
	case 0xF0:
		rd->f0 = TRUE;
		return;
	case 0xE1:
		rd->e1_left = 7;
		rd->e0 = rd->f0 = FALSE;
		return;
	case D_BAT_OK:
	case D_BAT_FAIL:
		if (!rd->f0 && !rd->e0) {
			/* the keyboard was (re)plugged or reset itself:
			   every key is up, and it is back in its defaults */
			udi_memset(rd->cur, 0, sizeof rd->cur);
			rd->dev[PORT_KBD].state_lost = TRUE;
			dev_flush(rd, PORT_KBD);
			if (b == D_BAT_OK && rd->irq_mode && !rd->kbd_reinit) {
				udi_debug_printf("i8042: keyboard reset "
						 "itself: setting it up\n");
				kbd_setup(rd);
			}
			return;
		}
		break;
	case 0x00:
	case 0xFF:		/* key detection error / overrun */
		rd->e0 = rd->f0 = FALSE;
		return;
	default:
		break;
	}
	down = !rd->f0;
	if (rd->e0) {
		if (b == 0x12 || b == 0x59)
			k = -1;		/* Print Screen's fake shifts */
		else
			k = sc2_e0_key(b);
	} else {
		k = sc2_key(b);
	}
	rd->e0 = rd->f0 = FALSE;
	if (k < 0 || key_get(rd->cur, k) == down)
		return;		/* unknown, or typematic repeat */
	key_set(rd->cur, k, down);
	dev_flush(rd, PORT_KBD);
}

/* ---- mouse bytes ------------------------------------------------------------- */

static udi_sbit32_t
acc_add(udi_sbit32_t acc, long d)
{
	acc += d;
	if (acc > ACC_MAX)
		acc = ACC_MAX;
	if (acc < -ACC_MAX)
		acc = -ACC_MAX;
	return acc;
}

static void mouse_setup(k_rdata_t *rd);

static void
mouse_byte(k_rdata_t *rd, udi_ubit8_t b)
{
	int len = rd->pkt4 ? 4 : 3;
	long dx, dy;

	if (rd->pkt_n > 0 &&
	    udi_time_since(rd->pkt_ts).seconds == 0 &&
	    udi_time_since(rd->pkt_ts).nanoseconds > T_PKT_MS * 1000000UL)
		rd->pkt_n = 0;		/* a stale partial packet */
	if (rd->pkt_n > 0 && udi_time_since(rd->pkt_ts).seconds > 0)
		rd->pkt_n = 0;
	/* AA 00 where a packet starts: the mouse was (re)plugged */
	if (rd->pkt_n == 1 && rd->pkt[0] == D_BAT_OK && b == 0x00) {
		rd->pkt_n = 0;
		rd->cur_btn = 0;
		rd->dev[PORT_AUX].state_lost = TRUE;
		dev_flush(rd, PORT_AUX);
		if (rd->irq_mode && !rd->mouse_reinit) {
			udi_debug_printf("i8042: mouse reset itself: setting "
					 "it up\n");
			mouse_setup(rd);
		}
		return;
	}
	if (rd->pkt_n == 0) {
		if (!(b & 0x08))
			return;		/* not a first byte: resynchronise */
		rd->pkt_ts = udi_time_current();
	}
	rd->pkt[rd->pkt_n++] = b;
	if (rd->pkt_n < len)
		return;
	rd->pkt_n = 0;
	b = rd->pkt[0];
	dx = (long)rd->pkt[1] - ((b & 0x10) ? 256 : 0);
	dy = (long)rd->pkt[2] - ((b & 0x20) ? 256 : 0);
	rd->cur_btn = (udi_ubit8_t)(b & 0x07);
	rd->acc_x = acc_add(rd->acc_x, dx);
	rd->acc_y = acc_add(rd->acc_y, -dy);	/* PS/2 Y grows upwards */
	if (len == 4 && rd->wheel) {
		/* IntelliMouse: positive toward the user; HID: away */
		long dz = (long)(signed char)rd->pkt[3];

		rd->acc_w = acc_add(rd->acc_w, -dz);
	}
	dev_flush(rd, PORT_AUX);
}

/* ---- the command engine -------------------------------------------------------- */

static udi_boolean_t
cmd_add(k_rdata_t *rd, int target, int b0, int b1, int nresp,
	int timeout_ms, k_done_t *done, void *arg)
{
	k_cmd_t *c;

	if (rd->q_len == N_CMD)
		return FALSE;
	c = &rd->q[(rd->q_head + rd->q_len) % N_CMD];
	c->target = (udi_ubit8_t)target;
	c->b[0] = (udi_ubit8_t)b0;
	c->b[1] = (udi_ubit8_t)(b1 < 0 ? 0 : b1);
	c->nb = (udi_ubit8_t)(b1 < 0 ? 1 : 2);
	c->nresp = (udi_ubit8_t)nresp;
	c->nr = 0;
	c->timeout_ms = (udi_ubit16_t)timeout_ms;
	c->done = done;
	c->arg = arg;
	rd->q_len++;
	eng_kick(rd);
	return TRUE;
}

static void trans_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st,
		       udi_ubit16_t result);
static void on_byte(k_rdata_t *rd, udi_ubit8_t status, udi_ubit8_t data);

static void
tmo_stop(k_rdata_t *rd)
{
	if (rd->tmo_on) {
		rd->tmo_on = FALSE;
		udi_timer_cancel(rd->tmo_gcb);
	}
}

static void
cmd_finish(k_rdata_t *rd, udi_status_t st)
{
	k_cmd_t c = rd->q[rd->q_head];

	tmo_stop(rd);
	rd->waiting = FALSE;
	rd->q_head = (rd->q_head + 1) % N_CMD;
	rd->q_len--;
	rd->sent = 0;
	rd->tries = 0;
	rd->resp_phase = FALSE;
	rd->cmd_seq++;
	if (c.done != NULL)
		c.done(rd, &c, st);
	eng_kick(rd);
	suspend_try(rd);
}

static void tmo_fire(udi_cb_t *gcb);

/* (re)arm the response timeout; in poll mode the poll loop runs on */
static void
wait_again(k_rdata_t *rd)
{
	k_cmd_t *c = &rd->q[rd->q_head];
	udi_time_t t;

	tmo_stop(rd);
	rd->waiting = TRUE;
	rd->wait_start = udi_time_current();
	if (rd->irq_mode) {
		t.seconds = c->timeout_ms / 1000;
		t.nanoseconds = (c->timeout_ms % 1000) * 1000000UL;
		rd->tmo_on = TRUE;
		udi_timer_start(tmo_fire, rd->tmo_gcb, t);
	}
}

/* wait for a response: in poll mode poll now and every 1 ms */
static void
wait_start(k_rdata_t *rd)
{
	k_cmd_t *c = &rd->q[rd->q_head];
	udi_time_t t;

	rd->waiting = TRUE;
	rd->wait_start = udi_time_current();
	if (rd->irq_mode) {
		t.seconds = c->timeout_ms / 1000;
		t.nanoseconds = (c->timeout_ms % 1000) * 1000000UL;
		rd->tmo_on = TRUE;
		udi_timer_start(tmo_fire, rd->tmo_gcb, t);
		return;
	}
	rd->io_busy = TRUE;
	udi_pio_trans(trans_done, rd->io_gcb, rd->pio, L_POLL, NULL, rd->mem);
}

static udi_boolean_t
timed_out(k_rdata_t *rd)
{
	k_cmd_t *c = &rd->q[rd->q_head];
	udi_time_t e = udi_time_since(rd->wait_start);

	return e.seconds * 1000UL + e.nanoseconds / 1000000UL >= c->timeout_ms;
}

static void
tmo_fire(udi_cb_t *gcb)
{
	k_rdata_t *rd = gcb->context;

	rd->tmo_on = FALSE;
	if (!rd->waiting)
		return;
	if (rd->irq_mode) {
		cmd_finish(rd, UDI_STAT_TIMEOUT);
		return;
	}
	if (timed_out(rd)) {
		cmd_finish(rd, UDI_STAT_TIMEOUT);
		return;
	}
	rd->io_busy = TRUE;
	udi_pio_trans(trans_done, rd->io_gcb, rd->pio, L_POLL, NULL, rd->mem);
}

/* send byte `sent` of the head command */
static void
send_next(k_rdata_t *rd)
{
	k_cmd_t *c = &rd->q[rd->q_head];
	udi_index_t l;

	rd->mem[0] = c->b[rd->sent];
	if (c->target == T_CTRL)
		l = rd->sent == 0 ? L_CMD : L_DATA;
	else if (c->target == T_KBD)
		l = L_DATA;
	else
		l = L_AUX;
	rd->io_busy = TRUE;
	udi_pio_trans(trans_done, rd->io_gcb, rd->pio, l, NULL, rd->mem);
}

/* suspended: a command on the wire finishes, the next waits for RESUME */
static void
eng_kick(k_rdata_t *rd)
{
	if (rd->io_busy || rd->waiting || rd->q_len == 0 || rd->mem == NULL ||
	    rd->suspended)
		return;
	send_next(rd);
}

/* SUSPEND is acked once no command is on the wire (nor polled for) */
static void
suspend_try(k_rdata_t *rd)
{
	udi_mgmt_cb_t *m = rd->suspend_mgmt;

	if (m == NULL || rd->io_busy || rd->waiting || rd->sent > 0)
		return;
	rd->suspend_mgmt = NULL;
	udi_devmgmt_ack(m, 0, UDI_OK);
}

static void
trans_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st,
	   udi_ubit16_t result)
{
	k_rdata_t *rd = gcb->context;
	k_cmd_t *c;
	udi_time_t t;

	(void)buf;
	rd->io_busy = FALSE;
	if (rd->q_len == 0)
		return;
	c = &rd->q[rd->q_head];
	if (rd->waiting) {
		unsigned seq = rd->cmd_seq;
		int sent = rd->sent;

		/* a poll (L_POLL) */
		if (st == UDI_OK && result != 0)
			on_byte(rd, (udi_ubit8_t)(result >> 8),
				(udi_ubit8_t)result);
		if (!rd->waiting || rd->io_busy || rd->cmd_seq != seq ||
		    rd->sent != sent)
			return;		/* on_byte moved the engine on */
		if (timed_out(rd)) {
			cmd_finish(rd, UDI_STAT_TIMEOUT);
			return;
		}
		if (st == UDI_OK && result != 0) {
			/* more may be waiting: poll again at once */
			rd->io_busy = TRUE;
			udi_pio_trans(trans_done, rd->io_gcb, rd->pio, L_POLL,
				      NULL, rd->mem);
			return;
		}
		t.seconds = 0;
		t.nanoseconds = 1000000UL;
		rd->tmo_on = TRUE;
		udi_timer_start(tmo_fire, rd->tmo_gcb, t);
		return;
	}
	/* a byte went out (or the input buffer never emptied) */
	if (st != UDI_OK || result != 0) {
		cmd_finish(rd, UDI_STAT_HW_PROBLEM);
		return;
	}
	rd->sent++;
	if (c->target == T_CTRL && rd->sent < c->nb) {
		send_next(rd);		/* the command's argument */
		return;
	}
	if (c->target == T_CTRL) {
		if (c->nresp == 0) {
			cmd_finish(rd, UDI_OK);
			return;
		}
		rd->resp_phase = TRUE;
	}
	wait_start(rd);		/* the ACK, or the responses */
}

/*
 * A byte from the controller.  If the head command is waiting for one
 * from that source it is its response; anything else is input.
 */
static void
on_byte(k_rdata_t *rd, udi_ubit8_t status, udi_ubit8_t data)
{
	int port = (status & ST_AUXB) ? PORT_AUX : PORT_KBD;
	k_cmd_t *c = rd->q_len > 0 ? &rd->q[rd->q_head] : NULL;
	udi_boolean_t mine;

	mine = c != NULL && rd->waiting &&
	       (c->target == T_CTRL ? port == PORT_KBD :
		c->target == T_KBD ? port == PORT_KBD : port == PORT_AUX);
	if (status & (ST_TIMEOUT | ST_PARITY)) {
		/* no device answered, or a garbled byte */
		if (mine)
			cmd_finish(rd, UDI_STAT_NOT_RESPONDING);
		return;
	}
	if (mine && !rd->resp_phase) {
		/* a device command byte is out: ACK or RESEND */
		if (data == D_ACK) {
			tmo_stop(rd);
			rd->waiting = FALSE;
			if (rd->sent < c->nb) {
				eng_kick(rd);	/* its argument */
				return;
			}
			if (c->nresp == 0) {
				cmd_finish(rd, UDI_OK);
				return;
			}
			rd->resp_phase = TRUE;
			wait_again(rd);
			return;
		}
		if (data == D_RESEND) {
			tmo_stop(rd);
			rd->waiting = FALSE;
			if (++rd->tries > 3) {
				cmd_finish(rd, UDI_STAT_HW_PROBLEM);
				return;
			}
			rd->sent--;
			eng_kick(rd);
			return;
		}
		/* anything else is input that was on its way */
	} else if (mine && c->nr < c->nresp) {
		c->resp[c->nr++] = data;
		if (c->nr == c->nresp)
			cmd_finish(rd, UDI_OK);
		else
			wait_again(rd);
		return;
	}
	/* input */
	if (!rd->dev[port].running)
		return;
	if (port == PORT_KBD)
		kbd_byte(rd, data);
	else
		mouse_byte(rd, data);
}

/* ---- device set-up (also re-run when a device resets itself) -------------------- */

static void
kbd_setup_done(k_rdata_t *rd, k_cmd_t *c, udi_status_t st)
{
	(void)c;
	(void)st;
	if (c->b[0] == 0xF4) {
		rd->kbd_reinit = FALSE;
		rd->dev[PORT_KBD].running = TRUE;
		if (rd->resuming) {
			if (!rd->mouse_reinit)
				rd->resuming = FALSE;
			return;
		}
		if (!rd->irq_mode)
			init_next(rd);
	}
}

static udi_ubit8_t
ps2_leds(udi_ubit8_t hid)
{
	return (udi_ubit8_t)(((hid & UDI_X_INPUT_LED_SCROLL_LOCK) ? 1 : 0) |
			     ((hid & UDI_X_INPUT_LED_NUM_LOCK) ? 2 : 0) |
			     ((hid & UDI_X_INPUT_LED_CAPS_LOCK) ? 4 : 0));
}

/* scan set 2, the LEDs as the client last set them, scanning on */
static void
kbd_setup(k_rdata_t *rd)
{
	rd->kbd_reinit = TRUE;
	rd->e0 = rd->f0 = FALSE;
	rd->e1_left = 0;
	cmd_add(rd, T_KBD, 0xF0, 0x02, 0, T_CMD_MS, NULL, NULL);
	cmd_add(rd, T_KBD, 0xED, ps2_leds(rd->leds), 0, T_CMD_MS, NULL,
		NULL);
	cmd_add(rd, T_KBD, 0xF4, -1, 0, T_CMD_MS, kbd_setup_done, NULL);
}

static void
mouse_setup_done(k_rdata_t *rd, k_cmd_t *c, udi_status_t st)
{
	if (c->b[0] == 0xF2) {
		rd->mouse_id = st == UDI_OK ? c->resp[0] : 0;
		/* the packet length follows the ID; a mouse that gained
		   a wheel at a replug is decoded as 4 bytes but its wheel
		   is not reported (the client was told no wheel) */
		rd->pkt4 = rd->mouse_id == 3;
		if (!rd->pkt4)
			rd->wheel = FALSE;
		return;
	}
	if (c->b[0] == 0xF4) {
		rd->mouse_reinit = FALSE;
		rd->pkt_n = 0;
		rd->dev[PORT_AUX].running = TRUE;
		if (rd->resuming) {
			if (!rd->kbd_reinit)
				rd->resuming = FALSE;
			return;
		}
		if (!rd->irq_mode)
			init_next(rd);
	}
}

/* the IntelliMouse knock, then 100 samples/s, 4 counts/mm, streaming */
static void
mouse_setup(k_rdata_t *rd)
{
	rd->mouse_reinit = TRUE;
	rd->pkt_n = 0;
	cmd_add(rd, T_AUX, 0xF3, 200, 0, T_CMD_MS, NULL, NULL);
	cmd_add(rd, T_AUX, 0xF3, 100, 0, T_CMD_MS, NULL, NULL);
	cmd_add(rd, T_AUX, 0xF3, 80, 0, T_CMD_MS, NULL, NULL);
	cmd_add(rd, T_AUX, 0xF2, -1, 1, T_CMD_MS, mouse_setup_done, NULL);
	cmd_add(rd, T_AUX, 0xF3, 100, 0, T_CMD_MS, NULL, NULL);
	cmd_add(rd, T_AUX, 0xE8, 0x02, 0, T_CMD_MS, NULL, NULL);
	cmd_add(rd, T_AUX, 0xF4, -1, 0, T_CMD_MS, mouse_setup_done, NULL);
}

/* ---- bind-time initialisation ------------------------------------------------------ */

enum {
	I_START, I_KBD_OFF, I_AUX_OFF, I_FLUSH, I_READ_CFG, I_WRITE_CFG,
	I_SELF_TEST, I_WRITE_CFG2, I_DUAL_ON, I_DUAL_READ, I_DUAL_OFF,
	I_KBD_TEST, I_AUX_TEST, I_PORTS_ON, I_KBD_RESET, I_KBD_SETUP,
	I_AUX_RESET, I_AUX_SETUP, I_ATTACH, I_DONE, I_FAILED
};

static void init_fail(k_rdata_t *rd, const char *why);
static void bind_attach(k_rdata_t *rd);

static void
init_cb(k_rdata_t *rd, k_cmd_t *c, udi_status_t st)
{
	int step = rd->init_step;

	switch (step) {
	case I_READ_CFG:
		if (st != UDI_OK) {
			init_fail(rd, "no answer to READ COMMAND BYTE");
			return;
		}
		rd->cfg = c->resp[0];
		/* after A7, an 8042 with an aux port shows it disabled */
		rd->dual = (rd->cfg & CFG_AUX_OFF) != 0;
		rd->cfg &= (udi_ubit8_t)~(CFG_IRQ1 | CFG_IRQ12 | CFG_XLATE);
		break;
	case I_SELF_TEST:
		if (st != UDI_OK || c->resp[0] != 0x55) {
			init_fail(rd, "controller self-test failed");
			return;
		}
		break;
	case I_DUAL_READ:
		if (st != UDI_OK || (c->resp[0] & CFG_AUX_OFF))
			rd->dual = FALSE;
		break;
	case I_KBD_TEST:
		rd->kbd_port = st == UDI_OK && c->resp[0] == 0x00;
		break;
	case I_AUX_TEST:
		rd->aux_port = st == UDI_OK && c->resp[0] == 0x00;
		break;
	case I_KBD_RESET:
		rd->dev[PORT_KBD].present = st == UDI_OK &&
			c->resp[0] == D_BAT_OK;
		break;
	case I_AUX_RESET:
		rd->dev[PORT_AUX].present = st == UDI_OK &&
			c->resp[0] == D_BAT_OK;
		break;
	default:
		if (st != UDI_OK && step <= I_PORTS_ON) {
			init_fail(rd, "controller command failed");
			return;
		}
		break;
	}
	init_next(rd);
}

static void
init_cmd(k_rdata_t *rd, int target, int b0, int b1, int nresp, int tmo)
{
	cmd_add(rd, target, b0, b1, nresp, tmo, init_cb, NULL);
}

static void
init_next(k_rdata_t *rd)
{
	for (;;) {
		switch (++rd->init_step) {
		case I_KBD_OFF:
			init_cmd(rd, T_CTRL, C_KBD_OFF, -1, 0, T_CMD_MS);
			return;
		case I_AUX_OFF:
			init_cmd(rd, T_CTRL, C_AUX_OFF, -1, 0, T_CMD_MS);
			return;
		case I_FLUSH:
			/* bytes left from the firmware: dropped by the
			   polls of the next command, which are not input */
			continue;
		case I_READ_CFG:
			init_cmd(rd, T_CTRL, C_READ_CFG, -1, 1, T_CMD_MS);
			return;
		case I_WRITE_CFG:
		case I_WRITE_CFG2:
			init_cmd(rd, T_CTRL, C_WRITE_CFG, rd->cfg, 0,
				 T_CMD_MS);
			return;
		case I_SELF_TEST:
			init_cmd(rd, T_CTRL, C_SELF_TEST, -1, 1, 500);
			return;
		case I_DUAL_ON:
			if (!rd->dual) {
				rd->init_step = I_DUAL_OFF;
				continue;
			}
			init_cmd(rd, T_CTRL, C_AUX_ON, -1, 0, T_CMD_MS);
			return;
		case I_DUAL_READ:
			init_cmd(rd, T_CTRL, C_READ_CFG, -1, 1, T_CMD_MS);
			return;
		case I_DUAL_OFF:
			init_cmd(rd, T_CTRL, C_AUX_OFF, -1, 0, T_CMD_MS);
			return;
		case I_KBD_TEST:
			init_cmd(rd, T_CTRL, C_KBD_TEST, -1, 1, T_CMD_MS);
			return;
		case I_AUX_TEST:
			if (!rd->dual)
				continue;
			init_cmd(rd, T_CTRL, C_AUX_TEST, -1, 1, T_CMD_MS);
			return;
		case I_PORTS_ON:
			if (rd->kbd_port) {
				rd->cfg &= (udi_ubit8_t)~CFG_KBD_OFF;
				cmd_add(rd, T_CTRL, C_KBD_ON, -1, 0, T_CMD_MS,
					NULL, NULL);
			}
			if (rd->aux_port) {
				rd->cfg &= (udi_ubit8_t)~CFG_AUX_OFF;
				cmd_add(rd, T_CTRL, C_AUX_ON, -1, 0, T_CMD_MS,
					NULL, NULL);
			}
			udi_debug_printf("i8042: %s-channel controller, "
					 "keyboard port %s, aux port %s\n",
					 rd->dual ? "dual" : "single",
					 rd->kbd_port ? "ok" : "failed",
					 rd->aux_port ? "ok" :
					 rd->dual ? "failed" : "none");
			continue;
		case I_KBD_RESET:
			if (!rd->kbd_port) {
				rd->init_step = I_KBD_SETUP;
				continue;
			}
			init_cmd(rd, T_KBD, 0xFF, -1, 1, T_RESET_MS);
			return;
		case I_KBD_SETUP:
			if (!rd->dev[PORT_KBD].present)
				continue;
			kbd_setup(rd);	/* its last done calls init_next */
			return;
		case I_AUX_RESET:
			if (!rd->aux_port) {
				rd->init_step = I_AUX_SETUP;
				continue;
			}
			/* AA then the ID 00 */
			init_cmd(rd, T_AUX, 0xFF, -1, 2, T_RESET_MS);
			return;
		case I_AUX_SETUP:
			if (!rd->dev[PORT_AUX].present)
				continue;
			rd->wheel = TRUE;	/* until the ID says no */
			mouse_setup(rd);
			return;
		case I_ATTACH:
			if (!rd->dev[PORT_AUX].present)
				rd->wheel = FALSE;
			else
				rd->wheel = rd->mouse_id == 3;
			udi_debug_printf("i8042: keyboard %s, mouse %s%s\n",
					 rd->dev[PORT_KBD].present ? "present" :
					 "absent",
					 rd->dev[PORT_AUX].present ? "present" :
					 "absent",
					 rd->wheel ? " (IntelliMouse wheel)" :
					 "");
			bind_attach(rd);
			return;
		default:
			return;
		}
	}
}

/* ---- interrupts ----------------------------------------------------------------- */

static void
k_intr_event_ind(udi_intr_event_cb_t *cb, udi_ubit8_t flags)
{
	k_rdata_t *rd = UDI_GCB(cb)->context;
	udi_ubit16_t r = cb->intr_result;

	(void)flags;
	udi_intr_event_rdy(cb);
	on_byte(rd, (udi_ubit8_t)(r >> 8), (udi_ubit8_t)r);
}

static void
k_intr_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

/* ---- udi_x_input provider ops ------------------------------------------------------ */

static int
port_of(udi_cb_t *gcb)
{
	k_chan_t *ch = gcb->context;

	return ch->child_ID == 0 ? PORT_KBD : PORT_AUX;
}

static void
k_in_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

static void
ev_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	k_chan_t *ch = gcb->context;
	k_rdata_t *rd = ch->rd;
	int port = port_of(gcb);
	k_dev_t *d = &rd->dev[port];
	udi_x_input_bind_cb_t *b = UDI_MCB(gcb, udi_x_input_bind_cb_t);

	if (new_cb != NULL) {
		new_cb->context = ch;
		d->ev_free[d->n_ev_free++] =
			UDI_MCB(new_cb, udi_x_input_event_cb_t);
		d->n_ev++;
	}
	if (d->n_ev < N_EV) {
		udi_cb_alloc(ev_got, gcb, K_CB_EVENT, d->chan);
		return;
	}
	if (port == PORT_KBD) {
		b->kinds = UDI_X_INPUT_KIND_KEYBOARD;
		b->n_buttons = 0;
		b->leds = UDI_X_INPUT_LED_NUM_LOCK |
			UDI_X_INPUT_LED_CAPS_LOCK |
			UDI_X_INPUT_LED_SCROLL_LOCK;
		/* the client starts from "nothing down" */
		udi_memset(rd->seen, 0, sizeof rd->seen);
	} else {
		b->kinds = (udi_ubit8_t)(UDI_X_INPUT_KIND_POINTER |
					 (rd->wheel ? UDI_X_INPUT_KIND_WHEEL :
					  0));
		b->n_buttons = 3;
		b->leds = 0;
		rd->seen_btn = 0;
		rd->acc_x = rd->acc_y = rd->acc_w = 0;
	}
	b->meta_version = UDI_X_INPUT_VERSION;
	b->max_req = (udi_ubit8_t)(port == PORT_KBD ? N_LEDQ : 0);
	b->n_ind = N_EV;
	b->instance_flags = 0;
	b->max_contacts = 0;
	b->vendor_id = b->product_id = 0;
	b->version = 0;
	b->bus_type = UDI_X_INPUT_BUS_LEGACY;
	b->props = (udi_ubit16_t)(port == PORT_AUX ? UDI_X_INPUT_PROP_POINTER :
				  0);
	b->n_desc = 0;
	d->dropped = FALSE;
	d->gone_sent = FALSE;
	d->state_lost = FALSE;
	d->frame_seq = 0;
	d->child = C_BOUND;
	udi_debug_printf("i8042: %s bound to its input client\n",
			 port == PORT_KBD ? "keyboard" : "mouse");
	udi_x_input_bind_ack(b, UDI_OK);
	dev_flush(rd, port);
}

static void
k_in_bind_req(udi_x_input_bind_cb_t *cb)
{
	k_chan_t *ch = UDI_GCB(cb)->context;
	k_rdata_t *rd = ch->rd;
	int port = port_of(UDI_GCB(cb));
	k_dev_t *d = &rd->dev[port];

	if (cb->meta_version != UDI_X_INPUT_VERSION) {
		cb->meta_version = UDI_X_INPUT_VERSION;
		udi_x_input_bind_ack(cb, UDI_STAT_ATTR_MISMATCH);
		return;
	}
	if (ch->child_ID > 1 || d->child != C_NONE || !d->present ||
	    !rd->bound || rd->unbind_mgmt != NULL) {
		udi_x_input_bind_ack(cb, UDI_STAT_CANNOT_BIND);
		return;
	}
	d->chan = UDI_GCB(cb)->channel;
	d->n_ev = d->n_ev_free = 0;
	ev_got(UDI_GCB(cb), NULL);
}

static void
child_unbind_try(k_rdata_t *rd, int port)
{
	k_dev_t *d = &rd->dev[port];
	udi_x_input_bind_cb_t *cb = d->unbind_cb;

	if (cb == NULL || d->n_ev_free < d->n_ev ||
	    (port == PORT_KBD && (rd->led_busy || rd->led_len > 0)))
		return;
	d->unbind_cb = NULL;
	while (d->n_ev_free > 0)
		udi_cb_free(UDI_GCB(d->ev_free[--d->n_ev_free]));
	d->n_ev = 0;
	d->child = C_NONE;
	udi_x_input_unbind_ack(cb);
	if (rd->unbind_mgmt != NULL)
		teardown_try(rd);
}

static void
k_in_unbind_req(udi_x_input_bind_cb_t *cb)
{
	k_chan_t *ch = UDI_GCB(cb)->context;
	k_rdata_t *rd = ch->rd;
	int port = port_of(UDI_GCB(cb));
	k_dev_t *d = &rd->dev[port];

	if (d->child != C_BOUND) {
		udi_x_input_unbind_ack(cb);
		return;
	}
	d->child = C_UNBINDING;
	d->unbind_cb = cb;
	if (port == PORT_KBD)
		while (rd->led_len > 0) {
			udi_x_input_ctrl_cb_t *c = rd->ledq[rd->led_head];

			rd->led_head = (rd->led_head + 1) % N_LEDQ;
			rd->led_len--;
			/* META_CATALOGUE.md 1.5 */
			udi_x_input_ctrl_ack(c, UDI_STAT_TERMINATED);
		}
	child_unbind_try(rd, port);
}

/* SET_LEDS: ED <bits>, one request on the wire at a time */
static void
led_done(k_rdata_t *rd, k_cmd_t *c, udi_status_t st)
{
	udi_x_input_ctrl_cb_t *cb = c->arg;

	rd->led_busy = FALSE;
	if (st == UDI_OK)
		rd->leds = cb->arg;
	udi_x_input_ctrl_ack(cb, st == UDI_OK ? UDI_OK :
			     UDI_STAT_NOT_RESPONDING);
	if (rd->dev[PORT_KBD].child == C_UNBINDING)
		child_unbind_try(rd, PORT_KBD);
	else
		led_next(rd);
}

static void
led_next(k_rdata_t *rd)
{
	udi_x_input_ctrl_cb_t *cb;

	if (rd->led_busy || rd->led_len == 0 || rd->suspended)
		return;
	cb = rd->ledq[rd->led_head];
	rd->led_head = (rd->led_head + 1) % N_LEDQ;
	rd->led_len--;
	rd->led_busy = TRUE;
	if (!cmd_add(rd, T_KBD, 0xED, ps2_leds(cb->arg), 0, T_CMD_MS,
		     led_done, cb)) {
		rd->led_busy = FALSE;
		udi_x_input_ctrl_ack(cb, UDI_STAT_BUSY);
	}
}

static void
k_in_ctrl_req(udi_x_input_ctrl_cb_t *cb)
{
	k_chan_t *ch = UDI_GCB(cb)->context;
	k_rdata_t *rd = ch->rd;
	int port = port_of(UDI_GCB(cb));

	if (cb->op != UDI_X_INPUT_CTRL_SET_LEDS || port != PORT_KBD) {
		udi_x_input_ctrl_ack(cb, UDI_STAT_NOT_SUPPORTED);
		return;
	}
	if (rd->dev[port].child != C_BOUND || rd->quiescing) {
		udi_x_input_ctrl_ack(cb, UDI_STAT_INVALID_STATE);
		return;
	}
	if (rd->led_len == N_LEDQ) {
		udi_x_input_ctrl_ack(cb, UDI_STAT_BUSY);
		return;
	}
	rd->ledq[(rd->led_head + rd->led_len) % N_LEDQ] = cb;
	rd->led_len++;
	led_next(rd);
}

static void
k_in_event_res(udi_x_input_event_cb_t *cb)
{
	int port = port_of(UDI_GCB(cb));
	k_chan_t *ch = UDI_GCB(cb)->context;
	k_rdata_t *rd = ch->rd;
	k_dev_t *d = &rd->dev[port];

	if (d->n_ev_free < N_EV)
		d->ev_free[d->n_ev_free++] = cb;
	else
		udi_cb_free(UDI_GCB(cb));
	if (d->child == C_UNBINDING) {
		child_unbind_try(rd, port);
		return;
	}
	if (d->dropped)
		dev_flush(rd, port);
}

/* ---- parent (bridge) bind ------------------------------------------------------- */

static void bind_gcb_got(udi_cb_t *gcb, udi_cb_t *new_cb);
static void bind_intr_chan(udi_cb_t *gcb, udi_channel_t ch);
static void bind_intr_attach(udi_cb_t *gcb, udi_cb_t *new_cb);
static void bind_event_cb(udi_cb_t *gcb, udi_cb_t *new_cb);

static void
bind_fail(k_rdata_t *rd, udi_status_t st)
{
	udi_channel_event_complete(UDI_MCB(rd->active_cb,
				   udi_channel_event_cb_t), st);
	rd->active_cb = NULL;
}

static void
init_fail(k_rdata_t *rd, const char *why)
{
	udi_debug_printf("i8042: %s\n", why);
	rd->init_step = I_FAILED;
	bind_fail(rd, UDI_STAT_CANNOT_BIND);
}

static void
k_bus_channel_event_ind(udi_channel_event_cb_t *cb)
{
	k_rdata_t *rd = UDI_GCB(cb)->context;

	switch (cb->event) {
	case UDI_CHANNEL_BOUND:
		rd->active_cb = UDI_GCB(cb);
		rd->bind_cb = UDI_MCB(cb->params.parent_bound.bind_cb,
				      udi_bus_bind_cb_t);
		udi_bus_bind_req(rd->bind_cb);
		return;
	default:
		udi_channel_event_complete(cb, UDI_OK);
		return;
	}
}

static void
bind_mem_got(udi_cb_t *gcb, void *mem)
{
	k_rdata_t *rd = gcb->context;

	rd->mem = mem;
	rd->init_i = 0;
	udi_cb_alloc(bind_gcb_got, gcb, K_CB_GCB, UDI_NULL_CHANNEL);
}

static void
bind_pio_got(udi_cb_t *gcb, udi_pio_handle_t h)
{
	k_rdata_t *rd = gcb->context;

	switch (rd->init_i++) {
	case 0:
		rd->pio = h;
		udi_pio_map(bind_pio_got, gcb, K_REGSET, 0, 5, isr_kbd_list,
			    NELEM(isr_kbd_list),
			    UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER, 0, 0);
		return;
	case 1:
		rd->isr[0] = h;
		udi_pio_map(bind_pio_got, gcb, K_REGSET, 0, 5, isr_aux_list,
			    NELEM(isr_aux_list),
			    UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER, 0, 0);
		return;
	default:
		break;
	}
	rd->isr[1] = h;
	udi_mem_alloc(bind_mem_got, gcb, 8, UDI_MEM_MOVABLE);
}

static void
k_bus_bind_ack(udi_bus_bind_cb_t *cb, udi_dma_constraints_t constraints,
	       udi_ubit8_t endianness, udi_status_t st)
{
	k_rdata_t *rd = UDI_GCB(cb)->context;

	(void)endianness;
	udi_dma_constraints_free(constraints);
	if (st != UDI_OK) {
		bind_fail(rd, st);
		return;
	}
	rd->init_i = 0;
	udi_pio_map(bind_pio_got, UDI_GCB(cb), K_REGSET, 0, 5, io_list,
		    NELEM(io_list), UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER,
		    0, 0);
}

static void
bind_gcb_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	k_rdata_t *rd = gcb->context;

	new_cb->context = rd;
	if (rd->init_i++ == 0) {
		rd->io_gcb = new_cb;
		udi_cb_alloc(bind_gcb_got, gcb, K_CB_GCB, UDI_NULL_CHANNEL);
		return;
	}
	rd->tmo_gcb = new_cb;
	rd->init_step = I_START;
	init_next(rd);
}

/* the devices are set up: attach IRQ 1 (and IRQ 12) */
static void
bind_attach(k_rdata_t *rd)
{
	rd->attach_i = 0;
	udi_channel_spawn(bind_intr_chan, rd->active_cb,
			  rd->active_cb->channel, 0, K_OPS_IRQ, rd);
}

static void
bind_intr_chan(udi_cb_t *gcb, udi_channel_t ch)
{
	k_rdata_t *rd = gcb->context;

	rd->intr_chan[rd->attach_i] = ch;
	udi_cb_alloc(bind_intr_attach, gcb, K_CB_INTR,
		     UDI_GCB(rd->bind_cb)->channel);
}

static void
bind_intr_attach(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	k_rdata_t *rd = gcb->context;
	udi_intr_attach_cb_t *a = UDI_MCB(new_cb, udi_intr_attach_cb_t);

	new_cb->context = rd;
	a->interrupt_idx = (udi_index_t)rd->attach_i;
	a->min_event_pend = 2;
	a->preprocessing_handle = rd->isr[rd->attach_i];
	udi_intr_attach_req(a);
}

static void
cfg_written(k_rdata_t *rd, k_cmd_t *c, udi_status_t st)
{
	(void)c;
	if (st != UDI_OK)
		udi_debug_printf("i8042: could not enable interrupts (%d)\n",
				 (int)st);
	if (rd->active_cb != NULL) {
		rd->bound = TRUE;
		udi_channel_event_complete(UDI_MCB(rd->active_cb,
					   udi_channel_event_cb_t), UDI_OK);
		rd->active_cb = NULL;
	}
}

/* both attached (or the aux one not wanted): interrupts on */
static void
bind_irq_on(k_rdata_t *rd)
{
	rd->irq_mode = TRUE;
	rd->init_step = I_DONE;
	rd->cfg &= (udi_ubit8_t)~(CFG_IRQ1 | CFG_IRQ12 | CFG_XLATE);
	if (rd->kbd_port && rd->intr_attached[0])
		rd->cfg |= CFG_IRQ1;
	if (rd->aux_port && rd->intr_attached[1])
		rd->cfg |= CFG_IRQ12;
	cmd_add(rd, T_CTRL, C_WRITE_CFG, rd->cfg, 0, T_CMD_MS, cfg_written,
		NULL);
}

static void
k_intr_attach_ack(udi_intr_attach_cb_t *cb, udi_status_t st)
{
	k_rdata_t *rd = UDI_GCB(cb)->context;

	udi_cb_free(UDI_GCB(cb));
	if (st != UDI_OK) {
		udi_debug_printf("i8042: interrupt %d attach failed (%d)\n",
				 rd->attach_i, (int)st);
		udi_channel_close(rd->intr_chan[rd->attach_i]);
		rd->intr_chan[rd->attach_i] = UDI_NULL_CHANNEL;
		bind_event_cb(rd->active_cb, NULL);
		return;
	}
	rd->intr_attached[rd->attach_i] = TRUE;
	/* the bridge owns the preprocessing handle now (unmaps it at
	   detach); after a failed attach it stays ours */
	rd->isr[rd->attach_i] = UDI_NULL_PIO_HANDLE;
	rd->n_intr_ev = 0;
	udi_cb_alloc(bind_event_cb, rd->active_cb, K_CB_INTR_EVENT,
		     rd->intr_chan[rd->attach_i]);
}

static void
bind_event_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	k_rdata_t *rd = gcb->context;

	if (new_cb != NULL) {
		new_cb->context = rd;
		udi_intr_event_rdy(UDI_MCB(new_cb, udi_intr_event_cb_t));
		if (++rd->n_intr_ev < N_INTR_EV) {
			udi_cb_alloc(bind_event_cb, gcb, K_CB_INTR_EVENT,
				     rd->intr_chan[rd->attach_i]);
			return;
		}
	}
	if (rd->attach_i == 0 && rd->aux_port) {
		rd->attach_i = 1;
		/* the bridge spawns its end with spawn_idx = interrupt_idx */
		udi_channel_spawn(bind_intr_chan, rd->active_cb,
				  rd->active_cb->channel, 1, K_OPS_IRQ, rd);
		return;
	}
	if (!rd->intr_attached[0] && !rd->intr_attached[1]) {
		init_fail(rd, "no interrupt could be attached");
		return;
	}
	bind_irq_on(rd);
}

static void
k_bus_unbind_ack(udi_bus_bind_cb_t *cb)
{
	k_rdata_t *rd = UDI_GCB(cb)->context;
	udi_mgmt_cb_t *m = rd->unbind_mgmt;

	rd->unbind_mgmt = NULL;
	if (m != NULL)
		udi_devmgmt_ack(m, 0, UDI_OK);
}

static void
k_intr_detach_ack(udi_intr_detach_cb_t *cb)
{
	k_rdata_t *rd = UDI_GCB(cb)->context;

	rd->intr_attached[cb->interrupt_idx] = FALSE;
	udi_cb_free(UDI_GCB(cb));
	if (--rd->detach_left == 0)
		teardown_try(rd);
}

/* ---- management ------------------------------------------------------------------ */

static void
detach_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	k_rdata_t *rd = gcb->context;
	udi_intr_detach_cb_t *d = UDI_MCB(new_cb, udi_intr_detach_cb_t);
	int i = rd->detach_i;

	new_cb->context = rd;
	d->interrupt_idx = (udi_index_t)i;
	udi_intr_detach_req(d);
	if (i == 0 && rd->intr_attached[1]) {
		rd->detach_i = 1;
		udi_cb_alloc(detach_got, gcb, K_CB_DETACH,
			     UDI_GCB(rd->bind_cb)->channel);
	}
}

static void
quiesced(k_rdata_t *rd, k_cmd_t *c, udi_status_t st)
{
	(void)c;
	(void)st;
	rd->dev[PORT_KBD].running = rd->dev[PORT_AUX].running = FALSE;
	teardown_try(rd);
}

/*
 * UDI_DMGMT_UNBIND: interrupts off in the controller, children gone and
 * the engine idle; detach the interrupts (the bridge closes their
 * channels and frees their event cbs), free ours and unbind from the
 * bridge; devmgmt_ack at bus_unbind_ack.
 */
static void
teardown_try(k_rdata_t *rd)
{
	int n;

	if (rd->unbind_mgmt == NULL || rd->dev[0].child != C_NONE ||
	    rd->dev[1].child != C_NONE || rd->q_len > 0 || rd->io_busy ||
	    rd->waiting || rd->detach_left > 0 || rd->bind_cb == NULL)
		return;
	if (!rd->quiescing) {
		rd->quiescing = TRUE;
		rd->cfg &= (udi_ubit8_t)~(CFG_IRQ1 | CFG_IRQ12);
		cmd_add(rd, T_CTRL, C_WRITE_CFG, rd->cfg, 0, T_CMD_MS,
			quiesced, NULL);
		return;
	}
	n = (rd->intr_attached[0] ? 1 : 0) + (rd->intr_attached[1] ? 1 : 0);
	if (n > 0) {
		rd->detach_left = n;
		rd->detach_i = rd->intr_attached[0] ? 0 : 1;
		udi_cb_alloc(detach_got, rd->tmo_gcb, K_CB_DETACH,
			     UDI_GCB(rd->bind_cb)->channel);
		return;
	}
	udi_cb_free(rd->io_gcb);
	udi_cb_free(rd->tmo_gcb);
	rd->io_gcb = rd->tmo_gcb = NULL;
	udi_mem_free(rd->mem);
	rd->mem = NULL;
	udi_pio_unmap(rd->pio);
	udi_pio_unmap(rd->isr[0]);	/* those never handed over */
	udi_pio_unmap(rd->isr[1]);
	rd->bound = FALSE;
	udi_bus_unbind_req(rd->bind_cb);
	rd->bind_cb = NULL;
}

static void
k_usage_ind(udi_usage_cb_t *cb, udi_ubit8_t level)
{
	(void)level;
	udi_usage_res(cb);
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
attrstr(udi_instance_attr_list_t *a, const char *name, const char *s)
{
	udi_strcpy(a->attr_name, name);
	udi_strcpy((char *)a->attr_value, s);
	a->attr_length = (udi_ubit8_t)(udi_strlen(s) + 1);
	a->attr_type = UDI_ATTR_STRING;
}

static void
k_enumerate_req(udi_enumerate_cb_t *cb, udi_ubit8_t level)
{
	k_rdata_t *rd = UDI_GCB(cb)->context;
	udi_instance_attr_list_t *a = cb->attr_list;

	switch (level) {
	case UDI_ENUMERATE_START:
	case UDI_ENUMERATE_START_RESCAN:
		rd->enum_pos = 0;
		/* FALLTHROUGH */
	case UDI_ENUMERATE_NEXT:
		while (rd->enum_pos < 2 && rd->bound) {
			int p = rd->enum_pos++;

			if (!rd->dev[p].present)
				continue;
			attr32(a++, "input_kinds", p == PORT_KBD ?
			       UDI_X_INPUT_KIND_KEYBOARD :
			       UDI_X_INPUT_KIND_POINTER |
			       (rd->wheel ? UDI_X_INPUT_KIND_WHEEL : 0));
			attrstr(a++, "identifier", p == PORT_KBD ?
				"ps2-keyboard" : "ps2-mouse");
			attrstr(a++, "address_locator", p == PORT_KBD ?
				"0" : "1");
			cb->attr_valid_length = (udi_ubit8_t)(a - cb->attr_list);
			cb->child_ID = (udi_ubit32_t)p;
			udi_enumerate_ack(cb, UDI_ENUMERATE_OK, K_OPS_IN);
			return;
		}
		rd->enum_pos = 2;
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

/*
 * RESUME (REVIEW_SMALL C5): the controller and the devices may have
 * lost power.  Write the configuration byte again, re-run both device
 * set-ups unconditionally (scan set, the LEDs the client set, the
 * mouse's knock and rate; recovery no longer depends on seeing BAT),
 * and tell each client every key is up (STATE_LOST).
 */
static void
k_resume(k_rdata_t *rd)
{
	udi_debug_printf("i8042: resume: re-initialising\n");
	(void)cmd_add(rd, T_CTRL, C_WRITE_CFG, rd->cfg, 0, T_CMD_MS, NULL,
		      NULL);
	if (rd->dev[PORT_KBD].present && !rd->kbd_reinit) {
		rd->resuming = TRUE;
		udi_memset(rd->cur, 0, sizeof rd->cur);
		kbd_setup(rd);
	}
	if (rd->dev[PORT_AUX].present && !rd->mouse_reinit) {
		rd->resuming = TRUE;
		rd->cur_btn = 0;
		rd->acc_x = rd->acc_y = rd->acc_w = 0;
		mouse_setup(rd);
	}
	rd->dev[PORT_KBD].state_lost = rd->dev[PORT_KBD].child == C_BOUND;
	rd->dev[PORT_AUX].state_lost = rd->dev[PORT_AUX].child == C_BOUND;
	dev_flush(rd, PORT_KBD);
	dev_flush(rd, PORT_AUX);
	eng_kick(rd);
}

static void
k_devmgmt_req(udi_mgmt_cb_t *cb, udi_ubit8_t op, udi_ubit8_t parent_id)
{
	k_rdata_t *rd = UDI_GCB(cb)->context;

	(void)parent_id;
	switch (op) {
	case UDI_DMGMT_SUSPEND:
		/* LED requests and queued commands wait for RESUME; the
		   command on the wire finishes first, then the ack (no
		   polling while suspended); bytes that still come are
		   input as usual (a key released on the way down) */
		if (rd->suspend_mgmt != NULL) {
			udi_devmgmt_ack(cb, 0, UDI_STAT_INVALID_STATE);
			return;
		}
		rd->suspended = TRUE;
		rd->suspend_mgmt = cb;
		suspend_try(rd);
		return;
	case UDI_DMGMT_RESUME:
		if (rd->suspended && rd->bound && rd->unbind_mgmt == NULL) {
			/* not suspended any more first: led_next and
			   eng_kick hold their work while suspended */
			rd->suspended = FALSE;
			k_resume(rd);
			led_next(rd);
		}
		rd->suspended = FALSE;
		eng_kick(rd);
		udi_devmgmt_ack(cb, 0, UDI_OK);
		return;
	case UDI_DMGMT_UNBIND:
		break;
	default:
		udi_devmgmt_ack(cb, 0, UDI_OK);
		return;
	}
	if (rd->unbind_mgmt != NULL || rd->bind_cb == NULL || !rd->bound) {
		udi_devmgmt_ack(cb, 0, UDI_OK);
		return;
	}
	rd->suspended = FALSE;
	rd->unbind_mgmt = cb;
	eng_kick(rd);			/* commands held by a SUSPEND */
	teardown_try(rd);
}

static void
k_final_cleanup_req(udi_mgmt_cb_t *cb)
{
	udi_final_cleanup_ack(cb);
}

/* ---- init tables ------------------------------------------------------------------ */

static udi_mgmt_ops_t k_mgmt_ops = {
	k_usage_ind,
	k_enumerate_req,
	k_devmgmt_req,
	k_final_cleanup_req
};

static udi_bus_device_ops_t k_bus_ops = {
	k_bus_channel_event_ind,
	k_bus_bind_ack,
	k_bus_unbind_ack,
	k_intr_attach_ack,
	k_intr_detach_ack
};

static udi_intr_handler_ops_t k_intr_ops = {
	k_intr_channel_event_ind,
	k_intr_event_ind
};

static udi_x_input_provider_ops_t k_in_ops = {
	k_in_channel_event_ind,
	k_in_bind_req,
	k_in_unbind_req,
	k_in_ctrl_req,
	k_in_event_res
};

static udi_ubit8_t k_flags[8] = { 0 };

static udi_primary_init_t k_primary_init = {
	&k_mgmt_ops,
	k_flags,
	0,
	3,			/* enumeration attrs */
	sizeof (k_rdata_t),
	0,
	0
};

static udi_ops_init_t k_ops_init_list[] = {
	{ K_OPS_BUS, K_META_BUS, UDI_BUS_DEVICE_OPS_NUM, 0,
	  (udi_ops_vector_t *)&k_bus_ops, k_flags },
	{ K_OPS_IN, K_META_IN, UDI_X_INPUT_PROVIDER_OPS_NUM,
	  sizeof (k_chan_t), (udi_ops_vector_t *)&k_in_ops, k_flags },
	{ K_OPS_IRQ, K_META_BUS, UDI_BUS_INTR_HANDLER_OPS_NUM, 0,
	  (udi_ops_vector_t *)&k_intr_ops, k_flags },
	{ 0 }
};

static udi_cb_init_t k_cb_init_list[] = {
	{ K_CB_GCB, 0, 0, 0, 0, NULL },
	{ K_CB_EVENT, K_META_IN, UDI_X_INPUT_EVENT_CB_NUM, 0, 0, NULL },
	{ K_CB_INTR, K_META_BUS, UDI_BUS_INTR_ATTACH_CB_NUM, 0, 0, NULL },
	{ K_CB_INTR_EVENT, K_META_BUS, UDI_BUS_INTR_EVENT_CB_NUM, 0, 0, NULL },
	{ K_CB_DETACH, K_META_BUS, UDI_BUS_INTR_DETACH_CB_NUM, 0, 0, NULL },
	{ 0 }
};

udi_init_t udi_init_info = {
	&k_primary_init,
	NULL,
	k_ops_init_list,
	k_cb_init_list,
	NULL,
	NULL
};
