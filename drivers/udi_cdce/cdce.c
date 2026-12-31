/*
 * drivers/udi_cdce/cdce.c -- USB CDC Ethernet: CDC-ECM, CDC-NCM and
 * RNDIS functions, a udi_nic network device over udi_usbdi.
 *
 * Written from the specifications (USB CDC 1.2, CDC ECM 1.2, CDC NCM
 * 1.0, Microsoft's Remote NDIS 1.0), on the shared core in
 * drivers/usbnet.  OpenBSD's if_cdce.c (ECM only) was read for its
 * structure; no code of it is used and its vendor quirks (Zaurus CRC32
 * trailer, swapped Union descriptors) are not carried (see
 * PROVENANCE.md).
 *
 * The driver binds to the communications interface (udiprops: class 02
 * subclass 06 ECM, 0D NCM; RNDIS as E0/01/03 or 02/02/FF) and CLAIMs
 * the data interface its Union descriptor names (udi_usbdi INTFC_CLAIM,
 * draft 0.9).
 *
 *  ECM   MAC from the iMACAddress string; one frame per bulk transfer,
 *        ended by a short packet (a zero-length transfer after a frame
 *        of n * wMaxPacketSize); SET_ETHERNET_PACKET_FILTER and
 *        SET_ETHERNET_MULTICAST_FILTERS (perfect filters, when the
 *        function has enough of them, else all-multicast); link from
 *        NETWORK_CONNECTION / CONNECTION_SPEED_CHANGE notifications
 *        (assumed up 2 s after the data interface went to its active
 *        setting if the function never sends one).
 *  NCM   as ECM for the MAC, filters and notifications; GET_NTB_
 *        PARAMETERS and SET_NTB_INPUT_SIZE while the data interface is
 *        still in alternate setting 0; NTB16 only: every received NTB
 *        is walked (NTH16, NDP16 chain), every frame sent is one NTB16
 *        with one datagram.
 *  RNDIS INITIALIZE, QUERY of the permanent address and the media
 *        state, SET of the packet filter (and the multicast list) over
 *        SEND_ENCAPSULATED_COMMAND / GET_ENCAPSULATED_RESPONSE (the
 *        response is polled; RESPONSE_AVAILABLE is not waited for);
 *        REMOTE_NDIS_PACKET_MSG framing both ways; the media state
 *        queried every tick.
 *
 * Copyright (c) 2026 the UDI-X port authors.  BSD 3-clause.
 */

#define UN_NAME		"cdce"
#define UN_NRX		4
#define UN_RXSZ		8192	/* NCM: our NTB input size */
#define UN_NTX		4
#define UN_TXSZ		1536
#define UN_TXHDR	64
#define UN_SBUF		128
#define UN_NO_REGS

#include "usbnet.h"

#define CDCE_ECM	0
#define CDCE_NCM	1
#define CDCE_RNDIS	2

typedef struct {
	int		kind;		/* CDCE_* */
	udi_ubit8_t	ctl_intfc;	/* the communications interface */
	udi_ubit8_t	imac;		/* iMACAddress string index */
	udi_ubit16_t	n_mcf;		/* perfect multicast filters */
	udi_ubit16_t	max_seg;
	udi_ubit8_t	ncm_caps;
	/* NCM parameters (GET_NTB_PARAMETERS) */
	udi_ubit32_t	ntb_in_max, ntb_out_max;
	udi_ubit16_t	out_div, out_rem, out_align;
	udi_ubit16_t	seq;		/* NTH16 wSequence */
	/* RNDIS */
	udi_ubit32_t	reqid;
	udi_ubit32_t	r_type;		/* the completion awaited */
	int		r_tries;
	/* link */
	udi_boolean_t	notified;	/* a NETWORK_CONNECTION arrived */
	unsigned	ticks_up;	/* ticks since the data alt is on */
	udi_ubit32_t	mbps;
	udi_boolean_t	link_poll;	/* RNDIS: a media query is wanted */
} un_chip_t;

#define UN_HAVE_CHIP
#include "usbnet.h"

#define UDESC_INTERFACE		4
#define UDESC_ENDPOINT		5
#define UDESC_CS_INTERFACE	0x24
#define CDC_UNION		0x06
#define CDC_ETHERNET		0x0F
#define CDC_NCM			0x1A

/* class requests (CDC 1.2 table 19, ECM 1.2 6.2, NCM 1.0 6.2) */
#define CDC_SEND_ENCAP		0x00
#define CDC_GET_ENCAP		0x01
#define CDC_SET_MC_FILTERS	0x40
#define CDC_SET_PKT_FILTER	0x43
#define NCM_GET_NTB_PARAMS	0x80
#define NCM_SET_NTB_INPUT_SIZE	0x86

#define PF_PROMISC		0x01
#define PF_ALL_MULTICAST	0x02
#define PF_DIRECTED		0x04
#define PF_BROADCAST		0x08
#define PF_MULTICAST		0x10

/* notifications */
#define CDC_N_NETWORK_CONNECTION 0x00
#define CDC_N_SPEED_CHANGE	0x2A

/* NCM 1.0 3.2.1 / 3.3.1 */
#define NTH16_SIG		0x484D434EUL	/* "NCMH" */
#define NDP16_SIG0		0x304D434EUL	/* "NCM0" */
#define NDP16_SIG1		0x314D434EUL	/* "NCM1" (CRC) */

/* RNDIS 1.0 */
#define RNDIS_PACKET_MSG	0x00000001UL
#define RNDIS_INIT_MSG		0x00000002UL
#define RNDIS_QUERY_MSG		0x00000004UL
#define RNDIS_SET_MSG		0x00000005UL
#define RNDIS_INIT_CMPLT	0x80000002UL
#define RNDIS_QUERY_CMPLT	0x80000004UL
#define RNDIS_SET_CMPLT		0x80000005UL
#define RNDIS_INDICATE		0x00000007UL
#define OID_GEN_CURRENT_PACKET_FILTER	0x0001010EUL
#define OID_GEN_MEDIA_CONNECT_STATUS	0x00010114UL
#define OID_GEN_LINK_SPEED		0x00010107UL
#define OID_802_3_PERMANENT_ADDRESS	0x01010101UL
#define OID_802_3_MULTICAST_LIST	0x01010103UL
#define RNDIS_PF_DIRECTED	0x01
#define RNDIS_PF_MULTICAST	0x02
#define RNDIS_PF_ALL_MULTICAST	0x04
#define RNDIS_PF_BROADCAST	0x08
#define RNDIS_PF_PROMISC	0x20
#define RNDIS_PKT_HDR		44
#define RNDIS_TRIES		200	/* response polls, 2 ms apart */

/* ---- attach: the descriptors ------------------------------------------- */

static int
cdce_is_rndis(const udi_ubit8_t *c)
{
	return (c[5] == 0xE0 && c[6] == 0x01 && c[7] == 0x03) ||
	       (c[5] == 0x02 && c[6] == 0x02 && c[7] == 0xFF);
}

static udi_status_t
chip_attach(un_rdata_t *rd, const udi_ubit8_t *d, udi_size_t n)
{
	un_chip_t *c = &rd->c;
	udi_size_t o;
	int ours = 0, data = 0, found = 0;
	udi_ubit8_t slave = 0xFF, cur_alt = 0;
	udi_boolean_t have_union = FALSE;
	udi_ubit8_t ei = 0, eo = 0;
	udi_ubit16_t mi = 0, mo = 0;

	c->kind = -1;
	/* our interface, its functional descriptors, the interrupt pipe */
	for (o = 18; o + 2 <= n && d[o] >= 2 && o + d[o] <= n; o += d[o]) {
		const udi_ubit8_t *p = d + o;

		if (p[1] == UDESC_INTERFACE && p[0] >= 9) {
			ours = p[2] == rd->intfc && p[3] == rd->alt;
			if (ours) {
				if (p[5] == 0x02 && p[6] == 0x06)
					c->kind = CDCE_ECM;
				else if (p[5] == 0x02 && p[6] == 0x0D)
					c->kind = CDCE_NCM;
				else if (cdce_is_rndis(p))
					c->kind = CDCE_RNDIS;
			}
			continue;
		}
		if (!ours)
			continue;
		if (p[1] == UDESC_CS_INTERFACE && p[0] >= 5 &&
		    p[2] == CDC_UNION && !have_union) {
			have_union = TRUE;
			c->ctl_intfc = p[3];
			slave = p[4];
		} else if (p[1] == UDESC_CS_INTERFACE && p[0] >= 13 &&
			   p[2] == CDC_ETHERNET) {
			c->imac = p[3];
			c->max_seg = un_le16(p + 8);
			c->n_mcf = (udi_ubit16_t)(un_le16(p + 10) & 0x7FFF);
			if (un_le16(p + 10) & 0x8000)
				c->n_mcf = 0;	/* imperfect: hash only */
		} else if (p[1] == UDESC_CS_INTERFACE && p[0] >= 6 &&
			   p[2] == CDC_NCM) {
			c->ncm_caps = p[5];
		} else if (p[1] == UDESC_ENDPOINT && p[0] >= 7 &&
			   (p[2] & 0x80) && (p[3] & 3) == 3 &&
			   rd->ep_intr == 0) {
			rd->ep_intr = p[2];
			rd->mps_intr = (udi_ubit16_t)(un_le16(p + 4) & 0x7FF);
		}
	}
	if (c->kind < 0 || !have_union || slave == rd->intfc) {
		udi_debug_printf("cdce: interface %d is not a CDC Ethernet "
				 "function with a Union descriptor\n",
				 (int)rd->intfc);
		return UDI_STAT_NOT_UNDERSTOOD;
	}
	/* the data interface: the alt that has a bulk IN and a bulk OUT */
	for (o = 18; o + 2 <= n && d[o] >= 2 && o + d[o] <= n; o += d[o]) {
		const udi_ubit8_t *p = d + o;

		if (p[1] == UDESC_INTERFACE && p[0] >= 9) {
			if (data && ei != 0 && eo != 0) {
				found = 1;
				break;
			}
			data = p[2] == slave;
			cur_alt = p[3];
			ei = eo = 0;
			continue;
		}
		if (data && p[1] == UDESC_ENDPOINT && p[0] >= 7 &&
		    (p[3] & 3) == 2) {
			if (p[2] & 0x80) {
				ei = p[2];
				mi = (udi_ubit16_t)(un_le16(p + 4) & 0x7FF);
			} else {
				eo = p[2];
				mo = (udi_ubit16_t)(un_le16(p + 4) & 0x7FF);
			}
		}
	}
	if (!found && data && ei != 0 && eo != 0)
		found = 1;
	if (!found || mi == 0 || mo == 0) {
		udi_debug_printf("cdce: data interface %d has no bulk pair\n",
				 (int)slave);
		return UDI_STAT_NOT_UNDERSTOOD;
	}
	rd->claim_intfc = slave;
	/* alt 0 of an ECM/NCM data interface has no endpoints: SET_ALT */
	rd->data_alt = cur_alt == 0 ? 0xFF : cur_alt;
	rd->ep_in = ei;
	rd->ep_out = eo;
	rd->mps_in = mi;
	rd->mps_out = mo;
	rd->tx_zlp = TRUE;
	rd->intr_len = rd->mps_intr < 16 ? 16 : rd->mps_intr;
	switch (c->kind) {
	case CDCE_ECM:
		rd->rx_len = 2048;	/* one frame, ended short */
		break;
	case CDCE_NCM:
		rd->rx_len = UN_RXSZ;	/* set to the NTB input size */
		break;
	default:
		rd->rx_len = UN_RXSZ;
		break;
	}
	udi_debug_printf("cdce: %s function, control interface %d, data "
			 "interface %d (alt %d)\n", c->kind == CDCE_ECM ?
			 "CDC-ECM" : c->kind == CDCE_NCM ? "CDC-NCM" :
			 "RNDIS", (int)rd->intfc, (int)slave, (int)cur_alt);
	return UDI_OK;
}

/* ---- class requests ------------------------------------------------------- */

static void
cdc_out(un_rdata_t *rd, udi_ubit8_t req, udi_ubit16_t value,
	const void *data, udi_ubit16_t len)
{
	un_ctl(rd, 0x21, req, value, rd->intfc, data, len);
}

static int
hexval(udi_ubit8_t ch)
{
	if (ch >= '0' && ch <= '9')
		return ch - '0';
	if (ch >= 'A' && ch <= 'F')
		return ch - 'A' + 10;
	if (ch >= 'a' && ch <= 'f')
		return ch - 'a' + 10;
	return -1;
}

/* the iMACAddress string (ECM 1.2 5.4: 12 hex digits) into rd->mac */
static int
mac_from_string(un_rdata_t *rd)
{
	udi_ubit8_t m[6];
	int i, h, l;

	if (rd->s_len < 2 + 24 || rd->s_buf[1] != 3)
		return 0;
	for (i = 0; i < 6; i++) {
		h = hexval(rd->s_buf[2 + 4 * i]);
		l = hexval(rd->s_buf[2 + 4 * i + 2]);
		if (h < 0 || l < 0 || rd->s_buf[3 + 4 * i] != 0 ||
		    rd->s_buf[5 + 4 * i] != 0)
			return 0;
		m[i] = (udi_ubit8_t)(h << 4 | l);
	}
	udi_memcpy(rd->mac, m, 6);
	return 1;
}

/* no usable MAC from the device: a locally administered one */
static void
mac_make_up(un_rdata_t *rd)
{
	rd->mac[0] = 0x02;
	rd->mac[1] = 0x55;
	rd->mac[2] = (udi_ubit8_t)(rd->vid >> 8);
	rd->mac[3] = (udi_ubit8_t)rd->vid;
	rd->mac[4] = (udi_ubit8_t)rd->pid;
	rd->mac[5] = rd->addr;
	udi_debug_printf("cdce: no MAC address from the device; using a "
			 "locally administered one\n");
}

static udi_ubit16_t
ecm_filter(un_rdata_t *rd)
{
	udi_ubit16_t f = PF_DIRECTED | PF_BROADCAST;

	if (rd->promisc)
		f |= PF_PROMISC;
	if (rd->allmulti || rd->mc_overflow ||
	    (rd->n_mc > 0 && (rd->n_mc > rd->c.n_mcf ||
			      rd->n_mc > UN_SBUF / 6)))
		f |= PF_ALL_MULTICAST;
	else if (rd->n_mc > 0)
		f |= PF_MULTICAST;
	return f;
}

/* ---- RNDIS messages -------------------------------------------------------- */

static void
rndis_send(un_rdata_t *rd, udi_ubit32_t type, udi_ubit16_t len,
	   udi_ubit32_t awaited)
{
	un_put_le32(rd->s_buf, type);
	un_put_le32(rd->s_buf + 4, len);
	un_put_le32(rd->s_buf + 8, ++rd->c.reqid);
	rd->c.r_type = awaited;
	rd->c.r_tries = 0;
	cdc_out(rd, CDC_SEND_ENCAP, 0, rd->s_buf, len);
}

static void
rndis_query(un_rdata_t *rd, udi_ubit32_t oid)
{
	/*
	 * A 4-byte (zero) input buffer: some devices (QEMU's usb-net)
	 * refuse a query whose buffer offset points past its end, which
	 * an empty buffer does; Linux sends one too.
	 */
	udi_memset(rd->s_buf, 0, 32);
	un_put_le32(rd->s_buf + 12, oid);
	un_put_le32(rd->s_buf + 16, 4);		/* InformationBufferLength */
	un_put_le32(rd->s_buf + 20, 20);	/* ...Offset (from reqid) */
	rndis_send(rd, RNDIS_QUERY_MSG, 32, RNDIS_QUERY_CMPLT);
}

static void
rndis_set(un_rdata_t *rd, udi_ubit32_t oid, const udi_ubit8_t *v,
	  udi_ubit16_t n)
{
	udi_memset(rd->s_buf, 0, 28);
	un_put_le32(rd->s_buf + 12, oid);
	un_put_le32(rd->s_buf + 16, n);
	un_put_le32(rd->s_buf + 20, 20);
	udi_memcpy(rd->s_buf + 28, v, n);
	rndis_send(rd, RNDIS_SET_MSG, (udi_ubit16_t)(28 + n),
		   RNDIS_SET_CMPLT);
}

static void
rndis_get(un_rdata_t *rd)
{
	rd->s_tolerate = TRUE;
	un_ctl(rd, 0xA1, CDC_GET_ENCAP, 0, rd->intfc, NULL, UN_SBUF);
}

/*
 * The response is in s_buf: 1 it is the completion awaited (status
 * success), 0 poll again (sleep first), -1 failed.
 */
static int
rndis_check(un_rdata_t *rd)
{
	udi_ubit32_t t;

	if (rd->s_st != UDI_OK || rd->s_len < 16) {
		if (++rd->c.r_tries >= RNDIS_TRIES) {
			udi_debug_printf("cdce: RNDIS: no response to "
					 "request %u\n", (unsigned)rd->c.reqid);
			return -1;
		}
		return 0;
	}
	t = un_le32(rd->s_buf);
	if (t != rd->c.r_type || un_le32(rd->s_buf + 8) != rd->c.reqid) {
		/* an indication, or a stale answer: read on */
		if (++rd->c.r_tries >= RNDIS_TRIES)
			return -1;
		return 0;
	}
	if (un_le32(rd->s_buf + 12) != 0) {
		udi_debug_printf("cdce: RNDIS: request %u: status %x\n",
				 (unsigned)rd->c.reqid,
				 (unsigned)un_le32(rd->s_buf + 12));
		return -1;
	}
	return 1;
}

/* QUERY_CMPLT information buffer: pointer and length, NULL if bad */
static const udi_ubit8_t *
rndis_info(un_rdata_t *rd, udi_ubit32_t *n)
{
	udi_ubit32_t len = un_le32(rd->s_buf + 16);
	udi_ubit32_t off = un_le32(rd->s_buf + 20) + 8;

	if (off < 24 || off > rd->s_len || len > rd->s_len - off)
		return NULL;		/* (no wrap-around) */
	*n = len;
	return rd->s_buf + off;
}

/* ---- sequences ------------------------------------------------------------- *
 * Each is a step function resumed at rd->s_pc (usbnet_core.h).  The RNDIS
 * request/response pairs are three steps: send, GET (re-entered with a
 * sleep until the completion is there), use it.
 */

static void
seq_attach(un_rdata_t *rd)
{
	un_chip_t *c = &rd->c;
	const udi_ubit8_t *p;
	udi_ubit32_t n;
	int r;

	for (;;)
		switch (rd->s_pc++) {
		case 0:
			if (c->kind == CDCE_RNDIS) {
				rd->s_pc = 10;
				continue;
			}
			if (c->imac == 0) {
				mac_make_up(rd);
				rd->s_pc = 2;
				continue;
			}
			rd->s_tolerate = TRUE;
			un_ctl(rd, 0x80, 6, (udi_ubit16_t)(0x0300 | c->imac),
			       0x0409, NULL, 2 + 24);
			return;
		case 1:
			if (rd->s_st != UDI_OK || !mac_from_string(rd))
				mac_make_up(rd);
			continue;
		case 2:
			if (c->kind != CDCE_NCM) {
				un_seq_end(rd, UDI_OK);
				return;
			}
			un_ctl(rd, 0xA1, NCM_GET_NTB_PARAMS, 0, rd->intfc,
			       NULL, 28);
			return;
		case 3:
			if (rd->s_len < 28 || !(un_le16(rd->s_buf + 2) & 1)) {
				udi_debug_printf("cdce: NCM: bad NTB "
						 "parameters\n");
				un_seq_end(rd, UDI_STAT_NOT_UNDERSTOOD);
				return;
			}
			c->ntb_in_max = un_le32(rd->s_buf + 4);
			c->ntb_out_max = un_le32(rd->s_buf + 16);
			c->out_div = un_le16(rd->s_buf + 20);
			c->out_rem = un_le16(rd->s_buf + 22);
			c->out_align = un_le16(rd->s_buf + 24);
			if (c->out_div == 0)
				c->out_div = 4;
			if (c->out_align == 0)
				c->out_align = 4;
			if (c->out_div > 16 || c->out_align > 16 ||
			    c->ntb_out_max < 64) {
				udi_debug_printf("cdce: NCM: NTB out "
						 "parameters not supported\n");
				un_seq_end(rd, UDI_STAT_NOT_SUPPORTED);
				return;
			}
			rd->rx_len = c->ntb_in_max < UN_RXSZ ? c->ntb_in_max :
				     UN_RXSZ;
			if (rd->rx_len < 2048) {
				un_seq_end(rd, UDI_STAT_NOT_SUPPORTED);
				return;
			}
			{
				udi_ubit8_t v[4];

				un_put_le32(v, rd->rx_len);
				cdc_out(rd, NCM_SET_NTB_INPUT_SIZE, 0, v, 4);
			}
			return;
		case 4:
			udi_debug_printf("cdce: NCM: NTB16, in %u (max %u), "
					 "out max %u, divisor %u\n",
					 (unsigned)rd->rx_len,
					 (unsigned)c->ntb_in_max,
					 (unsigned)c->ntb_out_max,
					 (unsigned)c->out_div);
			un_seq_end(rd, UDI_OK);
			return;
		/* RNDIS */
		case 10:
			udi_memset(rd->s_buf, 0, 24);
			un_put_le32(rd->s_buf + 12, 1);	/* major */
			un_put_le32(rd->s_buf + 16, 0);	/* minor */
			un_put_le32(rd->s_buf + 20, UN_RXSZ);
			rndis_send(rd, RNDIS_INIT_MSG, 24, RNDIS_INIT_CMPLT);
			return;
		case 11:
		case 13:
		case 15:
			rndis_get(rd);
			return;
		case 12:
		case 14:
		case 16:
			r = rndis_check(rd);
			if (r < 0) {
				un_seq_end(rd, UDI_STAT_HW_PROBLEM);
				return;
			}
			if (r == 0) {
				rd->s_pc -= 2;
				un_sleep(rd, 2);
				return;
			}
			if (rd->s_pc == 13) {
				if (rd->s_len >= 52)
					udi_debug_printf("cdce: RNDIS %u.%u, "
						"medium %u, max transfer %u\n",
						(unsigned)un_le32(rd->s_buf + 16),
						(unsigned)un_le32(rd->s_buf + 20),
						(unsigned)un_le32(rd->s_buf + 28),
						(unsigned)un_le32(rd->s_buf + 36));
				rndis_query(rd, OID_802_3_PERMANENT_ADDRESS);
				return;
			}
			if (rd->s_pc == 15) {
				p = rndis_info(rd, &n);
				if (p != NULL && n >= 6)
					udi_memcpy(rd->mac, p, 6);
				else
					mac_make_up(rd);
				rndis_query(rd, OID_GEN_MEDIA_CONNECT_STATUS);
				return;
			}
			p = rndis_info(rd, &n);
			if (p != NULL && n >= 4)
				un_link(rd, un_le32(p) == 0, 0, TRUE);
			un_seq_end(rd, UDI_OK);
			return;
		default:
			un_seq_end(rd, UDI_STAT_INVALID_STATE);
			return;
		}
}

/* UP and FILTER: the packet filter (and the multicast list) */
static void
seq_filter(un_rdata_t *rd, udi_boolean_t on)
{
	un_chip_t *c = &rd->c;
	udi_ubit8_t v[4];
	udi_ubit32_t f;
	int r, i;

	for (;;)
		switch (rd->s_pc++) {
		case 0:
			if (c->kind == CDCE_RNDIS) {
				rd->s_pc = 10;
				continue;
			}
			if (!on || !(ecm_filter(rd) & PF_MULTICAST)) {
				rd->s_pc = 2;
				continue;
			}
			for (i = 0; i < rd->n_mc && 6 * (i + 1) <= UN_SBUF;
			     i++)
				udi_memcpy(rd->s_buf + 6 * i, rd->mc[i], 6);
			rd->s_tolerate = TRUE;
			cdc_out(rd, CDC_SET_MC_FILTERS, (udi_ubit16_t)i,
				rd->s_buf, (udi_ubit16_t)(6 * i));
			return;
		case 1:
			if (rd->s_st != UDI_OK)
				c->n_mcf = 0;	/* refused: all-multicast */
			continue;
		case 2:
			/* ECM 6.2.4: optional; a STALL means unsupported */
			rd->s_tolerate = TRUE;
			cdc_out(rd, CDC_SET_PKT_FILTER,
				(udi_ubit16_t)(on ? ecm_filter(rd) : 0), NULL,
				0);
			return;
		case 3:
			if (rd->s_st != UDI_OK && on)
				udi_debug_printf("cdce: SET_ETHERNET_PACKET_"
						 "FILTER refused\n");
			un_seq_end(rd, UDI_OK);
			return;
		/* RNDIS */
		case 10:
			f = 0;
			if (on) {
				f = RNDIS_PF_DIRECTED | RNDIS_PF_BROADCAST;
				if (rd->promisc)
					f |= RNDIS_PF_PROMISC;
				if (rd->allmulti || rd->mc_overflow ||
				    rd->n_mc > 0)
					f |= RNDIS_PF_ALL_MULTICAST;
			}
			un_put_le32(v, f);
			rndis_set(rd, OID_GEN_CURRENT_PACKET_FILTER, v, 4);
			return;
		case 11:
			rndis_get(rd);
			return;
		case 12:
			r = rndis_check(rd);
			if (r == 0) {
				rd->s_pc -= 2;
				un_sleep(rd, 2);
				return;
			}
			un_seq_end(rd, r > 0 ? UDI_OK : UDI_STAT_HW_PROBLEM);
			return;
		default:
			un_seq_end(rd, UDI_STAT_INVALID_STATE);
			return;
		}
}

/* RNDIS: the media state */
static void
seq_link(un_rdata_t *rd)
{
	const udi_ubit8_t *p;
	udi_ubit32_t n;
	int r;

	for (;;)
		switch (rd->s_pc++) {
		case 0:
			if (rd->c.kind != CDCE_RNDIS) {
				un_seq_end(rd, UDI_OK);
				return;
			}
			rndis_query(rd, OID_GEN_MEDIA_CONNECT_STATUS);
			return;
		case 1:
			rndis_get(rd);
			return;
		case 2:
			r = rndis_check(rd);
			if (r == 0) {
				rd->s_pc -= 2;
				un_sleep(rd, 2);
				return;
			}
			if (r > 0 && (p = rndis_info(rd, &n)) != NULL &&
			    n >= 4)
				un_link(rd, un_le32(p) == 0, 0, TRUE);
			un_seq_end(rd, UDI_OK);
			return;
		default:
			un_seq_end(rd, UDI_STAT_INVALID_STATE);
			return;
		}
}

static void
chip_seq(un_rdata_t *rd)
{
	switch (rd->seq) {
	case UN_SEQ_ATTACH:
		seq_attach(rd);
		return;
	case UN_SEQ_UP:
	case UN_SEQ_FILTER:
		seq_filter(rd, TRUE);
		return;
	case UN_SEQ_DOWN:
		seq_filter(rd, FALSE);
		return;
	case UN_SEQ_LINK:
		seq_link(rd);
		return;
	default:
		un_seq_end(rd, UDI_OK);
		return;
	}
}

/* ---- data path ---------------------------------------------------------------- */

static void
ncm_rx(un_rdata_t *rd, udi_ubit8_t *p, udi_size_t n)
{
	udi_size_t blk, ndp, nd = 0, e, end;
	udi_ubit16_t ndl;
	udi_ubit32_t di, dl;

	if (n < 12 || un_le32(p) != NTH16_SIG || un_le16(p + 4) != 12) {
		rd->rx_errors++;
		return;
	}
	blk = un_le16(p + 8);
	if (blk == 0 || blk > n)
		blk = n;
	ndp = un_le16(p + 10);
	while (ndp != 0 && nd++ < 8) {
		if (ndp + 8 > blk || (ndp & 3) != 0) {
			rd->rx_errors++;
			return;
		}
		if (un_le32(p + ndp) != NDP16_SIG0 &&
		    un_le32(p + ndp) != NDP16_SIG1) {
			rd->rx_errors++;
			return;
		}
		ndl = un_le16(p + ndp + 4);
		if (ndl < 16 || ndp + ndl > blk) {
			rd->rx_errors++;
			return;
		}
		end = ndp + ndl;
		for (e = ndp + 8; e + 4 <= end; e += 4) {
			di = un_le16(p + e);
			dl = un_le16(p + e + 2);
			if (di == 0 || dl == 0)
				break;
			if (di + dl > blk) {
				rd->rx_errors++;
				continue;
			}
			un_rx_frame(rd, di, dl, 0);
		}
		ndp = un_le16(p + ndp + 6);
	}
}

static void
rndis_rx(un_rdata_t *rd, udi_ubit8_t *p, udi_size_t n)
{
	udi_size_t o = 0;
	udi_ubit32_t len, doff, dlen;

	while (o + 16 <= n) {
		len = un_le32(p + o + 4);
		if (un_le32(p + o) != RNDIS_PACKET_MSG || len < RNDIS_PKT_HDR ||
		    o + len > n) {
			if (un_le32(p + o) == 0 && len == 0)
				return;		/* padding */
			rd->rx_errors++;
			return;
		}
		doff = un_le32(p + o + 8) + 8;
		dlen = un_le32(p + o + 12);
		if (doff + dlen <= len)
			un_rx_frame(rd, o + doff, dlen, 0);
		else
			rd->rx_errors++;
		o += len;
	}
}

static void
chip_rx(un_rdata_t *rd, udi_ubit8_t *p, udi_size_t n)
{
	switch (rd->c.kind) {
	case CDCE_ECM:
		if (n >= 14)
			un_rx_frame(rd, 0, n, 0);
		else if (n > 0)
			rd->rx_errors++;
		return;
	case CDCE_NCM:
		ncm_rx(rd, p, n);
		return;
	default:
		rndis_rx(rd, p, n);
		return;
	}
}

static udi_size_t
chip_tx(un_rdata_t *rd, udi_size_t n, udi_size_t *off)
{
	un_chip_t *c = &rd->c;
	udi_ubit8_t *f = rd->txmem + UN_TXHDR, *h;
	udi_size_t ndp, dg, blk;

	switch (c->kind) {
	case CDCE_ECM:
		*off = UN_TXHDR;
		return n;
	case CDCE_RNDIS:
		h = f - RNDIS_PKT_HDR;
		udi_memset(h, 0, RNDIS_PKT_HDR);
		un_put_le32(h, RNDIS_PACKET_MSG);
		un_put_le32(h + 4, RNDIS_PKT_HDR + n);
		un_put_le32(h + 8, RNDIS_PKT_HDR - 8);	/* DataOffset */
		un_put_le32(h + 12, n);
		*off = UN_TXHDR - RNDIS_PKT_HDR;
		return RNDIS_PKT_HDR + n;
	default:
		break;
	}
	/* NCM: NTH16, one NDP16, the datagram (NCM 1.0 3.2-3.3) */
	ndp = 12;
	while (ndp % c->out_align)
		ndp++;
	dg = ndp + 16;
	while (dg % c->out_div != c->out_rem % c->out_div)
		dg++;
	if (dg > (udi_size_t)UN_TXHDR || dg + n > c->ntb_out_max)
		return 0;
	h = f - dg;
	udi_memset(h, 0, dg);
	blk = dg + n;
	un_put_le32(h, NTH16_SIG);
	un_put_le16(h + 4, 12);
	un_put_le16(h + 6, c->seq++);
	un_put_le16(h + 8, blk);
	un_put_le16(h + 10, ndp);
	un_put_le32(h + ndp, NDP16_SIG0);
	un_put_le16(h + ndp + 4, 16);
	un_put_le16(h + ndp + 6, 0);
	un_put_le16(h + ndp + 8, dg);
	un_put_le16(h + ndp + 10, n);
	/* entries 2: 0/0 terminator (memset) */
	*off = UN_TXHDR - dg;
	return blk;
}

/* notifications (CDC 1.2 6.3, ECM 6.3, NCM 6.3) */
static void
chip_intr(un_rdata_t *rd, const udi_ubit8_t *p, udi_size_t n)
{
	un_chip_t *c = &rd->c;
	udi_size_t o = 0;

	if (c->kind == CDCE_RNDIS)
		return;		/* RESPONSE_AVAILABLE: we poll */
	while (o + 8 <= n) {
		const udi_ubit8_t *q = p + o;
		udi_ubit16_t wl = un_le16(q + 6);

		if (q[0] != 0xA1)
			return;
		if (q[1] == CDC_N_NETWORK_CONNECTION) {
			c->notified = TRUE;
			un_link(rd, un_le16(q + 2) != 0, c->mbps, TRUE);
		} else if (q[1] == CDC_N_SPEED_CHANGE && wl >= 8 &&
			   o + 16 <= n) {
			c->mbps = un_le32(q + 8) / 1000000UL;
			if (rd->link_up)
				rd->link_mbps = c->mbps;
		}
		o += 8 + wl;
	}
}

static void
chip_tick(un_rdata_t *rd)
{
	un_chip_t *c = &rd->c;

	if (c->kind == CDCE_RNDIS) {
		un_seq_req(rd, UN_SEQ_LINK);
		return;
	}
	/* a function that never notifies: its link is taken as up */
	if (!c->notified && ++c->ticks_up == 2 && !rd->link_up) {
		udi_debug_printf("cdce: no link notification: assuming "
				 "the link is up\n");
		un_link(rd, TRUE, 0, TRUE);
	}
}

#include "usbnet_core.h"
