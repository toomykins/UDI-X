/*
 * meta/serial/udi_x_serial.h -- Serial Line Metalanguage (udi_x_serial)
 * DRAFT 0.91 (META_CATALOGUE.md Part 1): layouts may change between
 * minors until 1.00.
 *
 * An extension to UDI 1.01 for this project (not a Project UDI
 * specification; UDI 1.01 has no serial class).  See DRIVER_SPLIT.md,
 * "Extending UDI": new metalanguages live in the udi_x_* namespace.
 *
 * Roles (same orientation as udi_x_input):
 *   provider  the UART driver (e.g. drivers/udi_uart16550): the parent
 *   client    the OS's tty / console mapper, or a driver for a device on
 *             the line (a GNSS, a BT HCI UART, a Modbus slave: Linux's
 *             serdev case): the child; it initiates the bind.  Nothing
 *             here assumes a tty.
 *
 * What crosses the channel is a byte stream each way plus line control:
 *   - line settings (baud, data bits, parity, stop bits, flow control),
 *     the modem output lines (DTR, RTS), break, flush and drain, as
 *     ctrl_req / ctrl_ack;
 *   - counters, as info_req / info_ack;
 *   - transmit: the client sends tx_req with up to UDI_X_SERIAL_DATA_MAX
 *     bytes; the provider queues it (up to max_req tx_reqs, in order) and
 *     answers tx_ack once every byte has been handed to the hardware.
 *     UDI_STAT_ABORTED: flushed (FLUSH TX) before all were sent;
 *     TERMINATED: the client unbound; count then says how many were sent;
 *   - receive: the provider owns the rx cbs (n_ind, allocated at bind)
 *     and sends rx_ind with the bytes received; the client returns each
 *     with rx_res.  While no rx cb is free the provider buffers, and
 *     applies flow control (below) as its buffer fills;
 *   - errors and modem input changes ride on rx_ind (flags, modem,
 *     modem_delta).
 *
 * Flow control is the provider's job, so it reacts at interrupt speed
 * (flow is a bit mask):
 *   RTS_CTS   transmit only while CTS is asserted; RTS is dropped when the
 *             provider's receive buffer reaches xoff_limit (default 3/4)
 *             and raised again at xon_limit (default 1/4); RTS is then
 *             not the client's to set.
 *   XON_OUT   a received XOFF stops transmission and XON restarts it;
 *             neither is delivered.
 *   XON_IN    the provider sends XOFF at xoff_limit and XON at xon_limit.
 *   (XON_XOFF = both.)  The characters are xoff_char/xon_char (0: the
 *   defaults 0x13/0x11).
 *
 * Control requests are carried out in order, except the IMMEDIATE ones
 * (FLUSH, SET_MODEM, GET_MODEM, SEND_XCHAR), which never wait behind a
 * DRAIN or BREAK.  A FLUSH TX completes a DRAIN or a BREAK that is
 * waiting for the queue to drain with UDI_STAT_ABORTED.  DRAIN takes a
 * timeout (arg, ms; 0 = none) and acks UDI_STAT_TIMEOUT when it expires;
 * a BREAK's drain is bounded the same way (UDI_X_SERIAL_BREAK_DRAIN_MS).
 * The provider honours udi_channel_op_abort on a queued or running ctrl
 * req (DRAIN, BREAK: completed ABORTED, the break cut short) and on a
 * tx_req that has not started.
 *
 * Status (META_CATALOGUE.md 1.3): UDI_OK; NOT_SUPPORTED (unknown op, or
 * a capability absent: RS-485, 9 bits, DTR/DSR flow, wake);
 * INVALID_STATE (a field out of range for this hardware); TIMEOUT
 * (DRAIN); ABORTED (flushed / op_abort); TERMINATED (the client
 * unbound); BUSY (more than max_req outstanding); NOT_RESPONDING (the
 * device is gone: every later request).
 *
 * Power (META_CATALOGUE.md 1.8): on UDI_DMGMT_SUSPEND the provider
 * stops the transmitter after the byte batch in flight and holds every
 * request; the receiver is off.  On RESUME it re-programs the line
 * (divisor, LCR, FIFO, MCR, IER) from its own copy and carries on; the
 * first rx_ind after a resume in which bytes may have been lost carries
 * UDI_X_SERIAL_RX_STATE_LOST.  SET_WAKE (RI/DCD wake) is
 * NOT_SUPPORTED until a provider sets UDI_X_INST_WAKE_CAPABLE.
 *
 * Polled console (open question Q3): a kernel console needs a polled,
 * synchronous writer, which a UDI region cannot be.  The plan is that
 * the bind ack will describe the register set for the OS's own polled
 * writer and CTRL_CONSOLE_HANDOFF will tell the provider to leave the
 * FIFO and LCR alone; the op code is reserved and answers
 * NOT_SUPPORTED today.
 *
 * Text: the stream is bytes (no encoding).  Nothing here is
 * user-visible text.
 *
 * Ownership (META_CATALOGUE.md 1.10):
 *   op            cb     allocated by  returned by   buffers
 *   bind_req      bind   client (env)  bind_ack      -
 *   unbind_req    bind   client        unbind_ack    -
 *   ctrl_req      ctrl   client        ctrl_ack      -
 *   info_req      info   client        info_ack      -
 *   tx_req        data   client        tx_ack        data[] inline
 *   rx_ind        data   provider      rx_res        data[] inline
 *     (n_ind rx cbs, allocated at bind, freed by the provider at unbind
 *      once all are back)
 *
 * Copyright (c) 2026 the UDI-X port authors.  BSD 2-clause.
 */

#ifndef _UDI_X_SERIAL_H
#define _UDI_X_SERIAL_H

/* ---- BEGIN udi_x_common 0.91 ---- */
#ifndef _UDI_X_COMMON_BLOCK
#define _UDI_X_COMMON_BLOCK	0x091
/*
 * udi_x_* common block 0.91 (META_CATALOGUE.md Part 1).
 * Versions: a draft is 0x09m; a draft header accepts exactly its own
 * UDI_X_<NAME>_VERSION_CURRENT (no promise between draft minors); any
 * visible/marshal layout or op change bumps the minor.
 * Status: UDI_OK; TERMINATED = completed by unbind/channel close;
 * ABORTED = explicit cancel; NOT_RESPONDING = device gone (and every
 * later request); TIMEOUT = one transaction timed out; BUSY = only when
 * the client exceeds max_req; NOT_SUPPORTED = unknown op/sub-op or
 * capability absent; NOT_UNDERSTOOD = malformed request.
 * Every ack/res-carrying status takes it as its udi_status_t parameter.
 */

/*
 * Bind header: the first fields of the visible part of every udi_x_*
 * bind cb, spelled out in each meta's cb (not nested: env/common sizes
 * nested layouts wrongly).  Layout: UDI_X_BIND_HDR_LAYOUT.
 *   meta_version	req: client's version; ack: provider's (0x09m)
 *   max_req		ack: requests the provider accepts outstanding at
 *			once on this channel (it never answers BUSY below
 *			that); 0 = no stated limit
 *   n_ind		ack: indication cbs the provider will have
 *			outstanding at most (provider-owned events)
 *   instance_flags	ack: UDI_X_INST_*
 */
#define UDI_X_BIND_HDR_LAYOUT \
	UDI_DL_UBIT16_T, UDI_DL_UBIT8_T, UDI_DL_UBIT8_T, UDI_DL_UBIT32_T

#define UDI_X_INST_WAKE_CAPABLE	0x0001	/* SET_WAKE can arm a wake source */
#define UDI_X_INST_REMOVABLE	0x0002	/* may report GONE (hot-unplug) */
#define UDI_X_INST_SHARED_HW	0x0004	/* firmware/SMM also drives it */
#define UDI_X_INST_SUSPEND_LATE	0x0008	/* suspend after / resume before
					   the other devices */

/*
 * Buffer preserve forms (META_CATALOGUE.md 1.7).  The preserve triple
 * after UDI_DL_BUF is (offset, mask, match): the buffer travels when
 * (visible[offset] & mask) == match; mask 0 means "always".  A buffer
 * that must never travel in an op (a consumed OUT buffer in its ack, an
 * empty IN buffer in its req) uses UDI_X_DL_BUF_NEVER, a test that can
 * never match.  Direction-dependent buffers use the meta's own flag.
 */
#define UDI_X_DL_BUF_ALWAYS	UDI_DL_BUF, 0, 0, 0
#define UDI_X_DL_BUF_NEVER	UDI_DL_BUF, 0, 0x01, 0x02

/*
 * Time.  Monotonic time since an env-defined epoch shared by every
 * process of one machine (META_CATALOGUE.md 1.6).  Layout:
 * UDI_X_MONO_LAYOUT.  Wall-clock (calendar) time is always UTC.
 *
 * udi_x_mono_now (Q2; an env addition outside UDI 1.01) fills *t with
 * the current instant: never backwards, not counting system suspend,
 * at least 1 us resolution.  Any region, interrupt preprocessing
 * included; never blocks or allocates.  {0, 0} still means "unknown"
 * (an env without the clock, a provider with nothing to stamp), and
 * clients must accept it.
 */
typedef struct {
	udi_ubit32_t	sec;
	udi_ubit32_t	nsec;		/* 0..999999999 */
} udi_x_mono_t;
#define UDI_X_MONO_LAYOUT	UDI_DL_UBIT32_T, UDI_DL_UBIT32_T
void udi_x_mono_now(udi_x_mono_t *t);

/*
 * Mapped-region handle (META_CATALOGUE.md 1.7): a ubit32 the env will
 * translate across processes like a channel.  Until the env supports it
 * (open question Q3) it travels as UDI_DL_UBIT32_T and must be 0.
 */
typedef udi_ubit32_t udi_x_region_t;
#define UDI_X_REGION_NONE	0

/*
 * Return and replay table (PIECEMEAL_OS_PLAN.md 2.5).  One row per op
 * that hands a cb to the peer; plain data next to udi_meta_info in each
 * meta's .c, named udi_x_<meta>_ret_tbl[] and ended by a row with
 * ops_num 0.  Not on the wire.
 *   ops_num, op_idx	the op (ops vector number and index in it)
 *   ret_ops_num,	the op that returns this cb to the sender; 0, 0 if
 *   ret_idx		the cb is not returned (an ack or res itself)
 *   synth		UDI_X_SYNTH_*: what the env passes when it must
 *			synthesize the return op for a dead peer
 *   replay		UDI_X_REPLAY_*: whether the client env's shadow log
 *			replays this op into a restarted provider
 *   key_off		REPLAY_BY_KEY: byte offset, in the visible part, of
 *			the ubit8 sub-op code that keys "last value"
 *   n_keys, keys	REPLAY_BY_KEY: the state-setting sub-op codes
 *   groups		REPLAY_BY_KEY: NULL (each key is its own state), or
 *			n_keys group ids: keys with the same id set the same
 *			state, so only the last of them is replayed (rtc
 *			SET_ALARM / ALARM_OFF)
 *   inst_off, inst_len	0 bytes, or up to 8 bytes of the visible part that
 *			name the object the op sets (a station slot, a
 *			connector, a clock index): "last value" is then kept
 *			per (key, instance)
 * Rows written with the first nine fields only get no groups and no
 * instance (zero-initialised).
 */
#define UDI_X_SYNTH_NONE	0	/* return op has no status argument */
#define UDI_X_SYNTH_STATUS	1	/* status arg = UDI_STAT_TERMINATED */

#define UDI_X_REPLAY_NEVER	0	/* not state-setting, or unsafe */
#define UDI_X_REPLAY_LAST	1	/* replay the last value of this op */
#define UDI_X_REPLAY_BY_KEY	2	/* last value per listed sub-op code */

typedef struct {
	udi_index_t		ops_num;
	udi_index_t		op_idx;
	udi_index_t		ret_ops_num;
	udi_index_t		ret_idx;
	udi_ubit8_t		synth;
	udi_ubit8_t		replay;
	udi_ubit16_t		key_off;
	udi_ubit8_t		n_keys;
	const udi_ubit8_t	*keys;
	const udi_ubit8_t	*groups;
	udi_ubit16_t		inst_off;
	udi_ubit8_t		inst_len;
} udi_x_ret_entry_t;

#endif /* _UDI_X_COMMON_BLOCK */
/* ---- END udi_x_common ---- */

#ifndef UDI_X_SERIAL_VERSION
#error "UDI_X_SERIAL_VERSION must be defined."
#endif
#define UDI_X_SERIAL_VERSION_CURRENT	0x091	/* DRAFT 0.91 */
#if UDI_X_SERIAL_VERSION != UDI_X_SERIAL_VERSION_CURRENT
#error "Unsupported UDI_X_SERIAL_VERSION: this draft header is UDI_X_SERIAL_VERSION_CURRENT only (META_CATALOGUE.md 1.1)."
#endif

#define UDI_X_SERIAL_PROVIDER_OPS_NUM	1
#define UDI_X_SERIAL_CLIENT_OPS_NUM	2

#define UDI_X_SERIAL_BIND_CB_NUM	1
#define UDI_X_SERIAL_CTRL_CB_NUM	2
#define UDI_X_SERIAL_DATA_CB_NUM	3	/* tx_req and rx_ind */
#define UDI_X_SERIAL_INFO_CB_NUM	4

/* ---- bind --------------------------------------------------------------
 * The client sends bind_req (meta_version); the provider answers
 * bind_ack with the hardware's description filled in.  The line starts
 * at 9600 8N1, no flow control, DTR and RTS asserted (the provider raises
 * them when the client binds and drops them at unbind).  Policy needs
 * only kind and caps; type is informational (a quirk key), never a
 * capability.
 */
#define UDI_X_SERIAL_KIND_OTHER		0
#define UDI_X_SERIAL_KIND_UART		1	/* a local UART */
#define UDI_X_SERIAL_KIND_USB_BRIDGE	2	/* CDC-ACM, FTDI, ... */
#define UDI_X_SERIAL_KIND_VIRTUAL	3	/* virtio-console, ... */

/* type (KIND_UART, 8250 family; informational) */
#define UDI_X_SERIAL_TYPE_OTHER		0
#define UDI_X_SERIAL_TYPE_8250		1	/* no scratch, no FIFO */
#define UDI_X_SERIAL_TYPE_16450		2	/* no FIFO */
#define UDI_X_SERIAL_TYPE_16550		3	/* FIFO broken, unused */
#define UDI_X_SERIAL_TYPE_16550A	4	/* 16-byte FIFOs */
#define UDI_X_SERIAL_TYPE_16750		5	/* 64-byte FIFOs */

/* capability bits */
#define UDI_X_SERIAL_CAP_RTS_CTS	0x0001
#define UDI_X_SERIAL_CAP_XON_XOFF	0x0002
#define UDI_X_SERIAL_CAP_MODEM		0x0004	/* DTR/RTS out, CTS/DSR/RI/DCD
						   in */
#define UDI_X_SERIAL_CAP_BREAK		0x0008
#define UDI_X_SERIAL_CAP_ERR_PRECISE	0x0010	/* receive errors pinpoint the
						   byte (else see
						   RX_ERR_IMPRECISE) */
#define UDI_X_SERIAL_CAP_RS485		0x0020	/* SET_RS485 */
#define UDI_X_SERIAL_CAP_9BIT		0x0040	/* data_bits 9 */
#define UDI_X_SERIAL_CAP_RS485_TERM	0x0080	/* switchable termination */
#define UDI_X_SERIAL_CAP_DTR_DSR	0x0100	/* FLOW_DTR_DSR */

typedef struct {
	udi_cb_t	gcb;
	/* bind header (UDI_X_BIND_HDR_LAYOUT) */
	udi_ubit16_t	meta_version;	/* req: client's; ack: provider's */
	udi_ubit8_t	max_req;	/* ack: tx_reqs queued at most */
	udi_ubit8_t	n_ind;		/* ack: rx cbs the provider uses */
	udi_ubit32_t	instance_flags;	/* ack: UDI_X_INST_* */
	/* serial */
	udi_ubit8_t	kind;		/* ack: UDI_X_SERIAL_KIND_* */
	udi_ubit8_t	type;		/* ack: UDI_X_SERIAL_TYPE_* */
	udi_ubit16_t	caps;		/* ack: UDI_X_SERIAL_CAP_* */
	udi_ubit16_t	fifo_size;	/* ack: transmit FIFO bytes (1: none) */
	udi_ubit16_t	max_xfer;	/* ack: bytes per data cb
					   (UDI_X_SERIAL_DATA_MAX) */
	udi_ubit32_t	max_baud;	/* ack: highest rate */
	udi_ubit32_t	min_baud;	/* ack: lowest rate */
} udi_x_serial_bind_cb_t;		/* visible 24 bytes */

/* ---- control (client -> provider) ---------------------------------------
 * ctrl_req: up to UDI_X_SERIAL_CTRL_MAX outstanding; see the top comment
 * for ordering.
 */
#define UDI_X_SERIAL_CTRL_SET_LINE	0	/* baud, data_bits, parity,
						   stop_bits, flow, xon/xoff
						   chars and limits */
#define UDI_X_SERIAL_CTRL_SET_MODEM	1	/* IMMEDIATE: modem under
						   modem_mask */
#define UDI_X_SERIAL_CTRL_GET_MODEM	2	/* IMMEDIATE: ack: modem */
#define UDI_X_SERIAL_CTRL_BREAK		3	/* arg: milliseconds (1..10000)
						   of break, after the queue
						   drained; ack when over.
						   Transmission waits. */
#define UDI_X_SERIAL_CTRL_FLUSH		4	/* IMMEDIATE: arg: FLUSH_RX |
						   FLUSH_TX */
#define UDI_X_SERIAL_CTRL_DRAIN		5	/* arg: timeout ms (0: none).
						   ack UDI_OK when every byte
						   queued before it has left
						   the wire; TIMEOUT when arg
						   expires */
	/* 6: was GET_STATS (0.90): now info_req; NOT_SUPPORTED */
#define UDI_X_SERIAL_CTRL_SET_RS485	7	/* rs485_*; CAP_RS485 */
#define UDI_X_SERIAL_CTRL_SEND_XCHAR	8	/* IMMEDIATE: arg: a byte sent
						   ahead of the queue */
#define UDI_X_SERIAL_CTRL_BREAK_ON	9	/* break as a level (Linux
						   break_ctl); reserved */
#define UDI_X_SERIAL_CTRL_BREAK_OFF	10	/* reserved */
#define UDI_X_SERIAL_CTRL_SET_WAKE	11	/* arg: modem input bits that
						   wake (RI, DCD); 0 off */
#define UDI_X_SERIAL_CTRL_CONSOLE_HANDOFF 12	/* reserved (D3) */

#define UDI_X_SERIAL_CTRL_MAX		8	/* ctrl_reqs outstanding */
#define UDI_X_SERIAL_BREAK_DRAIN_MS	2000	/* a BREAK's drain bound */

#define UDI_X_SERIAL_PARITY_NONE	0
#define UDI_X_SERIAL_PARITY_ODD		1
#define UDI_X_SERIAL_PARITY_EVEN	2
#define UDI_X_SERIAL_PARITY_MARK	3
#define UDI_X_SERIAL_PARITY_SPACE	4

/* stop_bits: the CDC bCharFormat encoding */
#define UDI_X_SERIAL_STOP_1		0
#define UDI_X_SERIAL_STOP_1_5		1	/* with 5 data bits */
#define UDI_X_SERIAL_STOP_2		2

/* flow: a bit mask */
#define UDI_X_SERIAL_FLOW_NONE		0x00
#define UDI_X_SERIAL_FLOW_RTS_CTS	0x01
#define UDI_X_SERIAL_FLOW_XON_OUT	0x02	/* obey a received XOFF */
#define UDI_X_SERIAL_FLOW_XON_IN	0x04	/* send XOFF as the buffer
						   fills */
#define UDI_X_SERIAL_FLOW_XON_XOFF	0x06	/* both */
#define UDI_X_SERIAL_FLOW_DTR_DSR	0x08	/* CAP_DTR_DSR */

#define UDI_X_SERIAL_FLUSH_RX		0x01
#define UDI_X_SERIAL_FLUSH_TX		0x02

/* modem line bits: outputs 0..1, inputs 4..7 (the 16550 MSR layout) */
#define UDI_X_SERIAL_DTR	0x01
#define UDI_X_SERIAL_RTS	0x02
#define UDI_X_SERIAL_CTS	0x10
#define UDI_X_SERIAL_DSR	0x20
#define UDI_X_SERIAL_RI		0x40
#define UDI_X_SERIAL_DCD	0x80

/* rs485_flags (the Linux serial_rs485 names) */
#define UDI_X_SERIAL_RS485_ENABLED	0x0001
#define UDI_X_SERIAL_RS485_RTS_ON_SEND	0x0002
#define UDI_X_SERIAL_RS485_RTS_AFTER_SEND 0x0004
#define UDI_X_SERIAL_RS485_RX_DURING_TX	0x0010
#define UDI_X_SERIAL_RS485_TERMINATE_BUS 0x0020
#define UDI_X_SERIAL_RS485_ADDRB	0x0040
#define UDI_X_SERIAL_RS485_ADDR_RECV	0x0080
#define UDI_X_SERIAL_RS485_ADDR_DEST	0x0100
#define UDI_X_SERIAL_RS485_MODE_RS422	0x0200

typedef struct {
	udi_cb_t	gcb;
	udi_ubit8_t	op;		/* UDI_X_SERIAL_CTRL_* */
	udi_ubit8_t	data_bits;	/* SET_LINE: 5..8 (9: CAP_9BIT) */
	udi_ubit8_t	parity;		/* SET_LINE: UDI_X_SERIAL_PARITY_* */
	udi_ubit8_t	stop_bits;	/* SET_LINE: UDI_X_SERIAL_STOP_* */
	udi_ubit8_t	flow;		/* SET_LINE: UDI_X_SERIAL_FLOW_* */
	udi_ubit8_t	modem;		/* SET_MODEM: lines; ack: present
					   outputs and inputs */
	udi_ubit8_t	modem_mask;	/* SET_MODEM: which outputs to set */
	udi_ubit8_t	xon_char;	/* SET_LINE: 0 = 0x11 */
	udi_ubit8_t	xoff_char;	/* SET_LINE: 0 = 0x13 */
	udi_ubit8_t	addr_recv;	/* SET_RS485: 9-bit multidrop */
	udi_ubit8_t	addr_dest;
	udi_ubit8_t	reserved;	/* 0 */
	udi_ubit16_t	xoff_limit;	/* SET_LINE: receive buffer fill
					   (bytes) for XOFF / RTS off; 0 =
					   the provider's default */
	udi_ubit16_t	xon_limit;	/* ... for XON / RTS on */
	udi_ubit32_t	baud;		/* SET_LINE: bits/s; ack: the rate
					   the divisor gives */
	udi_ubit32_t	arg;		/* BREAK, FLUSH, DRAIN, SEND_XCHAR,
					   SET_WAKE */
	udi_ubit16_t	rs485_flags;	/* SET_RS485 */
	udi_ubit16_t	rts_before_us;	/* SET_RS485: microseconds */
	udi_ubit16_t	rts_after_us;
	udi_ubit16_t	reserved2;	/* 0 */
} udi_x_serial_ctrl_cb_t;		/* visible 32 bytes */

/* ---- counters (info_req client -> provider, info_ack) ------------------ *
 * Totals since bind (the Linux serial_icounter_struct set).
 */
typedef struct {
	udi_cb_t	gcb;
	udi_ubit32_t	rx_bytes;
	udi_ubit32_t	tx_bytes;
	udi_ubit32_t	overruns;	/* hardware overruns */
	udi_ubit32_t	sw_overruns;	/* bytes the provider had no room
					   for */
	udi_ubit32_t	parity_errs;
	udi_ubit32_t	framing_errs;
	udi_ubit32_t	breaks;
	udi_ubit32_t	cts;		/* modem input edges */
	udi_ubit32_t	dsr;
	udi_ubit32_t	rng;
	udi_ubit32_t	dcd;
} udi_x_serial_info_cb_t;		/* visible 44 bytes */

/* ---- data (tx_req client -> provider, rx_ind provider -> client) ---------
 * rx_ind flags.  An error flag (PARITY, FRAMING, BREAK) applies to the
 * last byte in data[] (the provider ends a batch at every bad byte; a
 * received break is a 0x00 byte), unless ERR_IMPRECISE is set: then it
 * applies to some byte(s) of data[] or just before it (a USB bridge
 * that reports line status per packet; CAP_ERR_PRECISE clear).
 * OVERRUN: the hardware lost bytes just before the last byte;
 * SW_OVERRUN: the provider's buffer was full and bytes were lost before
 * the first byte of this batch.  MODEM: the modem input lines changed
 * (modem holds them now, modem_delta the lines that changed since the
 * last rx_ind, so a short RI or DCD pulse is not lost; count may be
 * 0).  STATE_LOST: after a resume, bytes may have been lost.  GONE
 * (count 0): the hardware went away; the last rx_ind.  `time`: when
 * the first byte arrived ({0, 0}: unknown).
 */
#define UDI_X_SERIAL_DATA_MAX		64

#define UDI_X_SERIAL_RX_OVERRUN		0x0001
#define UDI_X_SERIAL_RX_SW_OVERRUN	0x0002
#define UDI_X_SERIAL_RX_PARITY		0x0004
#define UDI_X_SERIAL_RX_FRAMING		0x0008
#define UDI_X_SERIAL_RX_BREAK		0x0010
#define UDI_X_SERIAL_RX_MODEM		0x0020
#define UDI_X_SERIAL_RX_GONE		0x0040
#define UDI_X_SERIAL_RX_ERR_IMPRECISE	0x0080
#define UDI_X_SERIAL_RX_STATE_LOST	0x0100
#define UDI_X_SERIAL_RX_ADDR		0x0200	/* reserved: 9-bit address */

typedef struct {
	udi_cb_t	gcb;
	udi_ubit8_t	count;		/* bytes used in data[] */
	udi_ubit8_t	modem;		/* rx: modem lines now */
	udi_ubit16_t	flags;		/* rx: UDI_X_SERIAL_RX_*; tx: 0 */
	udi_ubit8_t	modem_delta;	/* rx: lines changed since the last
					   rx_ind */
	udi_ubit8_t	reserved[3];	/* 0 */
	udi_x_mono_t	time;		/* rx: first byte's arrival */
	udi_ubit8_t	data[UDI_X_SERIAL_DATA_MAX];
} udi_x_serial_data_cb_t;		/* visible 80 bytes */

/* ---- operations ------------------------------------------------------ */

typedef void udi_x_serial_bind_req_op_t(udi_x_serial_bind_cb_t *cb);
typedef void udi_x_serial_bind_ack_op_t(udi_x_serial_bind_cb_t *cb,
					udi_status_t status);
typedef void udi_x_serial_unbind_req_op_t(udi_x_serial_bind_cb_t *cb);
typedef void udi_x_serial_unbind_ack_op_t(udi_x_serial_bind_cb_t *cb);
typedef void udi_x_serial_ctrl_req_op_t(udi_x_serial_ctrl_cb_t *cb);
typedef void udi_x_serial_ctrl_ack_op_t(udi_x_serial_ctrl_cb_t *cb,
					udi_status_t status);
typedef void udi_x_serial_tx_req_op_t(udi_x_serial_data_cb_t *cb);
typedef void udi_x_serial_tx_ack_op_t(udi_x_serial_data_cb_t *cb,
				      udi_status_t status);
typedef void udi_x_serial_rx_ind_op_t(udi_x_serial_data_cb_t *cb);
typedef void udi_x_serial_rx_res_op_t(udi_x_serial_data_cb_t *cb);
typedef void udi_x_serial_info_req_op_t(udi_x_serial_info_cb_t *cb);
typedef void udi_x_serial_info_ack_op_t(udi_x_serial_info_cb_t *cb,
					udi_status_t status);

udi_x_serial_bind_req_op_t	udi_x_serial_bind_req;
udi_x_serial_bind_ack_op_t	udi_x_serial_bind_ack;
udi_x_serial_unbind_req_op_t	udi_x_serial_unbind_req;
udi_x_serial_unbind_ack_op_t	udi_x_serial_unbind_ack;
udi_x_serial_ctrl_req_op_t	udi_x_serial_ctrl_req;
udi_x_serial_ctrl_ack_op_t	udi_x_serial_ctrl_ack;
udi_x_serial_tx_req_op_t	udi_x_serial_tx_req;
udi_x_serial_tx_ack_op_t	udi_x_serial_tx_ack;
udi_x_serial_rx_ind_op_t	udi_x_serial_rx_ind;
udi_x_serial_rx_res_op_t	udi_x_serial_rx_res;
udi_x_serial_info_req_op_t	udi_x_serial_info_req;
udi_x_serial_info_ack_op_t	udi_x_serial_info_ack;

/* provider (UART driver) ops vector */
typedef const struct {
	udi_channel_event_ind_op_t	*channel_event_ind_op;
	udi_x_serial_bind_req_op_t	*bind_req_op;
	udi_x_serial_unbind_req_op_t	*unbind_req_op;
	udi_x_serial_ctrl_req_op_t	*ctrl_req_op;
	udi_x_serial_tx_req_op_t	*tx_req_op;
	udi_x_serial_rx_res_op_t	*rx_res_op;
	udi_x_serial_info_req_op_t	*info_req_op;
} udi_x_serial_provider_ops_t;

/* client (OS mapper) ops vector */
typedef const struct {
	udi_channel_event_ind_op_t	*channel_event_ind_op;
	udi_x_serial_bind_ack_op_t	*bind_ack_op;
	udi_x_serial_unbind_ack_op_t	*unbind_ack_op;
	udi_x_serial_ctrl_ack_op_t	*ctrl_ack_op;
	udi_x_serial_tx_ack_op_t	*tx_ack_op;
	udi_x_serial_rx_ind_op_t	*rx_ind_op;
	udi_x_serial_info_ack_op_t	*info_ack_op;
} udi_x_serial_client_ops_t;

#endif /* _UDI_X_SERIAL_H */
