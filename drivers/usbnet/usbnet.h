/*
 * drivers/usbnet/usbnet.h -- the shared core of the USB Ethernet drivers
 * (udi_cdce, udi_ure, udi_smsc): a udi_usbdi client (parent: udi_usbd)
 * that is a udi_nic network device (ND) for its child, the NSR.
 *
 * The core owns everything that is the same for every USB NIC: the
 * attach (interface claim/open, alternate setting), the bulk IN
 * transfers in flight and their parsing loop, the bulk OUT transfers,
 * the interrupt pipe, a serialised "sequence" engine for the chip's
 * control requests (register reads, writes, read-modify-writes, polls,
 * sleeps, raw class/vendor requests), link reporting, the udi_nic ND
 * side (bind, enable, disable, ctrl, info, tx, rx), hot-unplug and
 * unbind.  A driver is one C file that defines un_chip_t and the chip_*
 * hooks below, then includes usbnet_core.h, the core's code (a header
 * so that no tool compiles it on its own): every function is static, so
 * the driver is one translation unit and one module.
 *
 * The driver includes this file, defines un_chip_t, defines
 * UN_HAVE_CHIP and includes it again.  Before the first include it
 * defines:
 *   UN_NAME        "ure" (log prefix)
 *   un_chip_t      a struct type with its own state (in region data)
 * and may define (defaults below):
 *   UN_NRX, UN_RXSZ    bulk IN transfers in flight and their length
 *   UN_NTX, UN_TXSZ    bulk OUT transfers in flight and the largest one
 *   UN_TXHDR           bytes reserved in front of a frame for its header
 *   UN_NTXCB           udi_nic Tx cbs handed to the NSR
 *   UN_RXQ             frames one bulk IN transfer may hold
 *   UN_SBUF            bytes of a sequence control transfer's data
 *   UN_TICK_MS         period of chip_tick()
 *   UN_MAX_MC          multicast addresses kept for chip filters
 *
 * Hooks the driver defines (all static, called in the region):
 *   chip_attach(rd, d, n)   d = device descriptor (18) + configuration;
 *       pick the endpoints and the interfaces (rd->ep_*, rd->claim_intfc,
 *       rd->data_alt...), return UDI_OK or a failure (wrong device).
 *   chip_seq(rd)            run the next step of sequence rd->seq (see
 *       the sequence engine in usbnet_core.h); ends with un_seq_end().
 *   chip_reg_enc / chip_reg_dec   the chip's register request encoding
 *       (only needed by un_rd/un_wr/un_rmw/un_poll users).
 *   chip_rx(rd, p, n)       one bulk IN transfer's n bytes at p: call
 *       un_rx_frame(rd, off, len, status) for every frame in it.
 *   chip_tx(rd, n, &off)    the frame is at rd->txmem + UN_TXHDR, n
 *       bytes; add the chip's header in front of it (and padding after);
 *       return the transfer's length, its start in *off (0 = drop).
 *   chip_intr(rd, p, n)     an interrupt IN transfer.
 *   chip_tick(rd)           every UN_TICK_MS while attached.
 *
 * Copyright (c) 2026 the UDI-X port authors.  BSD 3-clause.
 */
/*
 * Included twice: first for the UDI headers and the defaults (before
 * the driver defines un_chip_t), then, with UN_HAVE_CHIP defined, for
 * the region data and the hook prototypes.
 */
#ifndef UN_USBNET_BASE_H
#define UN_USBNET_BASE_H

#ifndef UDI_VERSION
#define UDI_VERSION 0x101
#endif
#ifndef UDI_USBDI_VERSION
#define UDI_USBDI_VERSION 0x091
#endif
#ifndef UDI_NIC_VERSION
#define UDI_NIC_VERSION 0x101
#endif
#include <udi.h>
#include <udi_nic.h>
#include <udi_usbdi.h>

#ifndef UN_NRX
#define UN_NRX		4
#endif
#ifndef UN_RXSZ
#define UN_RXSZ		16384
#endif
#ifndef UN_NTX
#define UN_NTX		4
#endif
#ifndef UN_TXSZ
#define UN_TXSZ		2048
#endif
#ifndef UN_TXHDR
#define UN_TXHDR	64
#endif
#ifndef UN_NTXCB
#define UN_NTXCB	16
#endif
#ifndef UN_RXQ
#define UN_RXQ		256	/* 16 KiB of minimum-size frames */
#endif
#ifndef UN_SBUF
#define UN_SBUF		64
#endif
#ifndef UN_TICK_MS
#define UN_TICK_MS	1000
#endif
#ifndef UN_MAX_MC
#define UN_MAX_MC	32
#endif

/* metas, ops, cbs (the same numbers in every driver's udiprops.txt) */
#define UN_META_DI		1	/* udi_usbdi: parent */
#define UN_META_NIC		2	/* udi_nic: child (the NSR) */

#define UN_OPS_DI		1
#define UN_OPS_CTRL		2
#define UN_OPS_TX		3
#define UN_OPS_RX		4

#define UN_CB_DI_BIND		1	/* parent bind cb (udiprops) */
#define UN_CB_DI_INTFC		2
#define UN_CB_DI_XFER		3
#define UN_CB_DI_PIPE		4
#define UN_CB_NIC_STATUS	5
#define UN_CB_NIC_TX		6
#define UN_CB_GCB		7

/* sequences: bits of rd->seq_want, lowest bit first */
#define UN_SEQ_ATTACH	0x0001	/* identify, read the MAC (attach) */
#define UN_SEQ_DOWN	0x0002	/* stop RX/TX (disable, unbind) */
#define UN_SEQ_UP	0x0004	/* init, RX/TX on, filters (enable) */
#define UN_SEQ_FILTER	0x0008	/* program rd->promisc/allmulti/mc */
#define UN_SEQ_LINK	0x0010	/* read the link state (driver use) */
#define UN_SEQ_DRV1	0x0100	/* the driver's own */
#define UN_SEQ_DRV2	0x0200

#endif /* UN_USBNET_BASE_H */

#if defined(UN_HAVE_CHIP) && !defined(UN_USBNET_H)
#define UN_USBNET_H

/* attach steps */
enum { UN_A_NONE, UN_A_BIND, UN_A_CLAIM, UN_A_OPEN, UN_A_SEQ, UN_A_DATA,
       UN_A_DONE, UN_A_FAILED };

/* teardown (UDI_DMGMT_UNBIND) */
enum { UN_T_RUN, UN_T_STOP, UN_T_DRAIN, UN_T_CLOSE_DATA, UN_T_CLOSE,
       UN_T_UNBIND, UN_T_DONE };

/* what the one sequence control transfer in flight is doing */
enum { UN_C_IDLE, UN_C_CTL, UN_C_RD, UN_C_WR, UN_C_RMW_RD, UN_C_POLL };

typedef struct un_rdata {
	udi_init_context_t init_context;

	/* parent (udi_usbdi) */
	udi_cb_t	*bound_cb;	/* parent channel event (BOUND) */
	udi_channel_t	di_chan;
	udi_buf_path_t	buf_path;
	udi_boolean_t	have_path;
	udi_usbdi_bind_cb_t *bind_cb;
	udi_usbdi_intfc_cb_t *intfc_cb;
	udi_usbdi_pipe_cb_t *pipe_cb;
	udi_usbdi_xfer_cb_t *ctl_cb;	/* default pipe (sequences) */
	udi_usbdi_xfer_cb_t *rx_x[UN_NRX];
	udi_usbdi_xfer_cb_t *tx_x[UN_NTX];
	udi_usbdi_xfer_cb_t *in_x;	/* interrupt IN */
	udi_cb_t	*tick_gcb;	/* the repeating tick */
	udi_cb_t	*sleep_gcb;	/* un_sleep, poll intervals */
	udi_cb_t	*misc_gcb;	/* backoff timer */
	udi_cb_t	*stat_gcb;	/* status cb allocation */
	int		attach;		/* UN_A_* */
	int		teardown;	/* UN_T_* */
	udi_boolean_t	di_bound, opened, data_opened, gone;
	udi_boolean_t	tick_on, sleep_on, misc_on;
	udi_boolean_t	td_sent;	/* teardown: its CLOSE/unbind is out */

	/* the device (from the bind) */
	udi_ubit8_t	speed, intfc, alt, addr;
	udi_ubit16_t	vid, pid, bcd;

	/* chosen by chip_attach */
	udi_ubit8_t	claim_intfc;	/* 0xFF: none */
	udi_ubit8_t	data_alt;	/* data interface (claimed or own):
					   0xFF only OPEN, else SET_ALT */
	udi_ubit8_t	ep_in, ep_out, ep_intr;	/* 0: none */
	udi_ubit16_t	mps_in, mps_out, mps_intr;
	udi_ubit16_t	intr_len;	/* interrupt IN length asked for */
	udi_ubit32_t	rx_len;		/* bulk IN length asked for */
	udi_boolean_t	tx_zlp;		/* end a transfer of n * mps with a
					   zero-length one (CDC) */
	udi_ubit8_t	media;		/* UDI_NIC_* media type */
	udi_ubit32_t	max_pdu;	/* 0: the media default */
	udi_ubit8_t	mac[6];		/* set by the attach sequence */

	/* bulk IN: in flight at the HC, or done and waiting for parsing */
	udi_boolean_t	rx_busy[UN_NRX];
	udi_ubit8_t	rx_done[UN_NRX];	/* FIFO of rx_x indices */
	int		rx_dh, rx_dn;
	int		rx_cur;		/* being parsed: rx_x index, -1 */
	udi_ubit8_t	*rxmem;		/* UN_RXSZ (+ 8) bytes */
	udi_ubit32_t	rxq_off[UN_RXQ];	/* frames of rx_cur */
	udi_ubit16_t	rxq_len[UN_RXQ];
	udi_ubit8_t	rxq_st[UN_RXQ];
	int		rxq_h, rxq_n;
	udi_boolean_t	rx_copy;	/* udi_buf_write to an NSR cb on */
	unsigned	rx_err_run;	/* consecutive bulk IN errors */
	udi_boolean_t	rx_halted;	/* CLEAR_HALT pending/in flight */

	/* bulk OUT */
	udi_boolean_t	tx_busy[UN_NTX];
	udi_boolean_t	tx_copy;	/* txmem -> a transfer's buffer */
	udi_ubit8_t	*txmem;		/* UN_TXHDR + UN_TXSZ + 64 */
	int		tx_slot;	/* the slot being written */
	udi_boolean_t	tx_slot_zlp;	/* ... and a ZLP after it */
	udi_boolean_t	tx_halted;
	udi_boolean_t	tx_hold;	/* no new frame until the sequence ends */
	udi_nic_tx_cb_t	*txq_head, *txq_tail;	/* frames from the NSR */
	udi_nic_tx_cb_t	*tx_free;	/* ours, not with the NSR */
	int		n_tx_cbs;

	/* interrupt IN */
	udi_boolean_t	in_busy, in_halted;

	/* pipe requests (CLEAR_HALT / ABORT), one at a time */
	udi_boolean_t	pipe_busy;
	udi_ubit8_t	ep_flags[3];	/* UN_EPF_*: in, out, interrupt */

	/* the sequence engine */
	udi_ubit16_t	seq;		/* running UN_SEQ_* bit, 0 idle */
	udi_ubit16_t	seq_want;
	int		s_pc;		/* the sequence's step */
	udi_status_t	s_st;		/* last op's result */
	udi_status_t	seq_st;		/* the result to hand on */
	udi_ubit32_t	s_val;		/* last register value read */
	udi_ubit8_t	s_buf[UN_SBUF];	/* data of the last control xfer */
	udi_ubit16_t	s_len;		/* its length (IN: actual) */
	int		c_op;		/* UN_C_* */
	udi_ubit8_t	c_sp;		/* register op in flight */
	udi_ubit16_t	c_addr;
	udi_ubit8_t	c_width;
	udi_ubit32_t	c_clr, c_set, c_mask, c_want;
	udi_ubit32_t	c_left;		/* poll: ms left */
	udi_ubit32_t	c_ivl;		/* poll interval, ms */
	udi_boolean_t	c_quiet;	/* poll: a timeout is not logged */
	udi_boolean_t	s_tolerate;	/* the next op's transfer failure is
					   returned in s_st (STALL:
					   NOT_SUPPORTED) instead of ending
					   the sequence */

	/* NIC side */
	udi_channel_t	nic_ctrl_ch, tx_ch, rx_ch;
	udi_index_t	rx_chan_index;
	udi_boolean_t	nic_bound, enabled;
	udi_nic_cb_t	*enable_cb, *unbind_cb;
	udi_nic_ctrl_cb_t *ctrl_cb;	/* acked when SEQ_FILTER is done */
	udi_nic_rx_cb_t	*rx_head, *rx_tail;	/* NSR rx cbs */
	udi_boolean_t	link_up, link_reported, link_fdx, status_busy;
	udi_ubit32_t	link_mbps;
	udi_boolean_t	promisc, allmulti, mc_overflow;
	udi_ubit8_t	n_mc;
	udi_ubit8_t	mc[UN_MAX_MC][6];
	udi_ubit32_t	tx_packets, rx_packets, rx_errors, tx_discards,
			rx_discards, rx_overruns, tx_errors;
	unsigned	n_logged;	/* rate limit for transfer errors */

	/* management */
	udi_mgmt_cb_t	*unbind_mgmt;
	udi_enumerate_cb_t *enum_new;
	int		enum_pos;

	un_chip_t	c;		/* the driver's own state */
} un_rdata_t;

/* hooks: defined by the driver before it includes usbnet_core.h */
static udi_status_t chip_attach(un_rdata_t *rd, const udi_ubit8_t *d,
				udi_size_t n);
static void chip_seq(un_rdata_t *rd);
#ifndef UN_NO_REGS
static void chip_reg_enc(un_rdata_t *rd, int wr, udi_ubit8_t sp,
			 udi_ubit16_t addr, int width, udi_ubit32_t val,
			 udi_ubit8_t *setup, udi_ubit8_t *data,
			 udi_ubit16_t *len);
static udi_ubit32_t chip_reg_dec(un_rdata_t *rd, udi_ubit8_t sp,
				 udi_ubit16_t addr, int width,
				 const udi_ubit8_t *data);
#endif
static void chip_rx(un_rdata_t *rd, udi_ubit8_t *p, udi_size_t n);
static udi_size_t chip_tx(un_rdata_t *rd, udi_size_t n, udi_size_t *off);
static void chip_intr(un_rdata_t *rd, const udi_ubit8_t *p, udi_size_t n);
static void chip_tick(un_rdata_t *rd);

/* the core's services to the hooks */
static void un_seq_req(un_rdata_t *rd, udi_ubit16_t seq);
static void un_seq_end(un_rdata_t *rd, udi_status_t st);
static void un_ctl(un_rdata_t *rd, udi_ubit8_t type, udi_ubit8_t req,
		   udi_ubit16_t value, udi_ubit16_t index,
		   const void *data, udi_ubit16_t len);
#ifndef UN_NO_REGS
static void un_rd(un_rdata_t *rd, udi_ubit8_t sp, udi_ubit16_t addr,
		  int width);
static void un_wr(un_rdata_t *rd, udi_ubit8_t sp, udi_ubit16_t addr,
		  int width, udi_ubit32_t val);
static void un_rmw(un_rdata_t *rd, udi_ubit8_t sp, udi_ubit16_t addr,
		   int width, udi_ubit32_t clr, udi_ubit32_t set);
static void un_poll(un_rdata_t *rd, udi_ubit8_t sp, udi_ubit16_t addr,
		    int width, udi_ubit32_t mask, udi_ubit32_t want,
		    udi_ubit32_t ms);
#endif
static void un_sleep(un_rdata_t *rd, udi_ubit32_t ms);
static void un_step(un_rdata_t *rd);
static void un_rx_frame(un_rdata_t *rd, udi_size_t off, udi_size_t len,
			udi_ubit8_t status);
static void un_link(un_rdata_t *rd, udi_boolean_t up, udi_ubit32_t mbps,
		    udi_boolean_t fdx);
static udi_ubit16_t un_le16(const udi_ubit8_t *p);
static udi_ubit32_t un_le32(const udi_ubit8_t *p);
static void un_put_le16(udi_ubit8_t *p, udi_ubit32_t v);
static void un_put_le32(udi_ubit8_t *p, udi_ubit32_t v);

#endif /* UN_HAVE_CHIP, UN_USBNET_H */
