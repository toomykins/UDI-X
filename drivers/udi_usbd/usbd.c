/*
 * drivers/udi_usbd/usbd.c -- UDI USB bus driver
 *
 * One instance per host controller.  Below: the HC driver through the
 * udi_usbhc metalanguage (we are its client/child).  Above: one UDI child
 * per USB interface, served through the udi_usbdi metalanguage (we are
 * its provider/parent).
 *
 * Scope: root-hub ports and external hubs (USB 2.0 ch. 11; up to
 * USBD_MAX_DEPTH deep), configuration 1 (the first one), alternate
 * settings (SET_ALT, SELECT_ALT by bandwidth), and
 * control, bulk, interrupt and isochronous pipes.  Full/low-speed devices
 * behind a high-speed hub: every endpoint opened at the HC names the
 * hub's transaction translator (tt_hub/tt_port, USB 2.0 11.14) for EHCI
 * split transactions; a multi-TT hub is switched to its multi-TT
 * alternate setting; aborted or halted bulk pipes behind a TT get a
 * CLEAR_TT_BUFFER (11.17.5).
 *
 * Enumeration follows USB 2.0 ch. 9.1.2 / 9.2.6 and the order used by
 * OpenBSD's usbd_new_device() (sys/dev/usb/usb_subr.c): reset, read the
 * first 8 bytes of the device descriptor at address 0 to learn
 * bMaxPacketSize0, SET_ADDRESS, read the full device descriptor, the
 * configuration descriptor, SET_CONFIGURATION.  No code from usb_subr.c
 * is copied; see PROVENANCE.md.
 *
 * Copyright (c) 2026 the UDI-X port authors.  BSD 2-clause.
 */

#define UDI_VERSION 0x101
#ifndef UDI_USBHC_VERSION
#define UDI_USBHC_VERSION 0x091
#endif
#ifndef UDI_USBDI_VERSION
#define UDI_USBDI_VERSION 0x091
#endif
#include <udi.h>
#include <udi_usbhc.h>
#include <udi_usbdi.h>

/* udiprops.txt indexes */
#define USBD_META_HC		1	/* udi_usbhc: parent */
#define USBD_META_DI		2	/* udi_usbdi: children */

#define USBD_OPS_HC		1
#define USBD_OPS_CHILD		2

#define USBD_CB_HC_BIND		1	/* parent bind cb (udiprops) */
#define USBD_CB_HC_PORT		2
#define USBD_CB_HC_EP		3
#define USBD_CB_HC_XFER		4
#define USBD_CB_DI_EVENT	5
#define USBD_CB_GCB		6

#define USBD_MAX_PORTS		31	/* root ports (rd->pending bits) */
#define USBD_MAX_DEV		16	/* devices, hubs included */
#define USBD_HUB_MAX_PORTS	15
#define USBD_MAX_DEPTH		5	/* hubs below the root (11.1.2.1) */
#define USBD_MAX_KIDS		16
#define USBD_MAX_PIPES		8	/* per interface */
#define USBD_POOL		16	/* HC xfer cbs for children */
#define USBD_QUEUE		32	/* child xfers waiting for a pool cb */
#define USBD_MAX_BOUNCES	10	/* debounce restarts, 100 ms each */
#define USBD_MAX_CFG		1024	/* config descriptor bytes we keep */
#define USBD_N_ATTR		14

/* standard requests (USB 2.0 table 9-4) */
#define UR_GET_STATUS		0
#define UR_CLEAR_FEATURE	1
#define UR_SET_FEATURE		3
#define UR_SET_ADDRESS		5
#define UR_GET_DESCRIPTOR	6
#define UR_SET_CONFIGURATION	9
#define UR_SET_INTERFACE	11
#define UDESC_DEVICE		1
#define UDESC_CONFIG		2
#define UDESC_INTERFACE		4
#define UDESC_ENDPOINT		5
#define UDESC_SS_EP_COMP	0x30	/* SuperSpeed endpoint companion */
#define UF_ENDPOINT_HALT	0
/* hubs (USB 2.0 ch. 11) */
#define UDCLASS_HUB		9
#define UDESC_HUB		0x29
#define UHF_PORT_RESET		4
#define UHF_PORT_POWER		8
#define UHF_C_PORT_CONNECTION	16	/* + bit: C_ENABLE 17 ... C_RESET 20 */
#define UHF_C_PORT_RESET	20
#define UR_CLEAR_TT_BUFFER	8	/* 11.24.2.3 */
#define UDPROTO_HSHUBMTT	2	/* bDeviceProtocol: multiple TTs */

#ifdef USBD_DEBUG
#define DPRINTF(args) udi_debug_printf args
#else
#define DPRINTF(args) ((void)0)
#endif

/* ---- state ------------------------------------------------------------- */

typedef struct {
	udi_boolean_t	in_use;
	udi_ubit8_t	ep_addr;
	udi_ubit8_t	type;		/* UDI_USB_EP_* */
	udi_ubit8_t	intfc;		/* bInterfaceNumber it belongs to */
	udi_ubit32_t	handle;
} usbd_pipe_t;

struct usbd_rdata;

/* child-bind channel context: must start like udi_child_chan_context_t */
typedef struct {
	struct usbd_rdata *rd;
	udi_ubit32_t	child_ID;
	int		kid;		/* index, -1 when unbound */
} usbd_chan_t;

typedef struct {
	udi_boolean_t	in_use;
	udi_boolean_t	gone;		/* device detached */
	udi_boolean_t	reported;	/* enumerated to the env */
	udi_boolean_t	removed;	/* REMOVED reported */
	udi_boolean_t	released;	/* RELEASEd: free once idle */
	udi_ubit32_t	child_ID;
	int		dev;
	udi_ubit8_t	intfc, alt, cls, sub, proto;
	usbd_chan_t	*chan;		/* bound class driver, or NULL */
	udi_usbdi_event_cb_t *ev_cb;	/* for DETACHED */
	udi_usbhc_ep_cb_t *ep_cb;	/* pipe open/close/abort */
	udi_status_t	ep_st;		/* ep_cb's last ep_ack status */
	udi_boolean_t	detach_pend;	/* EV_DETACHED waits for the
					   child's requests (X6) */
	udi_usbhc_xfer_cb_t *ctl_cb;	/* CLEAR_FEATURE for CLEAR_HALT */
	int		pipe_stage;	/* 0 CLEAR_FEATURE, 1 HC ep op,
					   2 CLEAR_TT_BUFFER */
	udi_ubit8_t	pipe_res;	/* result kept over CLEAR_TT_BUFFER */
	unsigned	n_pipe_fail;	/* failed pipe requests (log limit) */
	udi_usbdi_intfc_cb_t *intfc_cb;	/* intfc_req in progress */
	udi_usbdi_pipe_cb_t *pipe_cb;	/* pipe_req in progress */
	udi_usbdi_bind_cb_t *bind_cb;	/* bind_req in progress */
	udi_usbdi_bind_cb_t *unbind_cb;	/* unbind_req waiting (1.5) */
	udi_boolean_t	ub_closing;	/* ep_cb closes a pipe for it */
	int		pipe_i;		/* intfc open/close cursor */
	int		ip_phase;	/* intfc request phase (IP_*) */
	udi_ubit8_t	ip_alt;		/* the alt being opened */
	udi_ubit8_t	ip_res;		/* IP_UNDO: the result to ack */
	int		ip_t;		/* kids[] of the interface the request
					   is for: this one, or one it claimed
					   (UDI_USBDI_INTFC_F_OTHER) */
	udi_boolean_t	claimed;	/* INTFC_CLAIMed by another kid ... */
	int		claimer;	/* ... this one (kids[] index) */
	udi_boolean_t	ip_stray;	/* closing a pipe that got no slot */
	usbd_pipe_t	pipes[USBD_MAX_PIPES];	/* also the claimed
						   interfaces' pipes */
} usbd_kid_t;

typedef struct {
	udi_boolean_t	in_use;
	udi_boolean_t	dying;		/* detached; slot freed once closed */
	int		parent;		/* hub's devs[] index, -1 root */
	udi_ubit8_t	depth;		/* hubs above it */
	char		path[24];	/* "2", "1.3", ... for the log */
	udi_ubit8_t	port, speed, addr;
	udi_ubit16_t	mp0;		/* default pipe wMaxPacketSize */
	udi_ubit32_t	ep0;		/* HC handle of the default pipe */
	udi_ubit8_t	dd[18];		/* device descriptor */
	udi_ubit8_t	*cfg;		/* configuration descriptor (all) */
	udi_ubit16_t	cfg_len;
	/* a hub */
	udi_boolean_t	is_hub, hub_armed;
	udi_boolean_t	hub_mtt;	/* high-speed hub in multi-TT mode */
	udi_ubit8_t	hub_nports, hub_pwr, hub_ep, hub_ival, hub_errs;
	udi_ubit16_t	hub_mps;
	udi_ubit32_t	hub_eph;	/* status-change pipe */
	udi_ubit16_t	hub_pending;	/* bit 0 hub, bit n port n */
	udi_usbhc_xfer_cb_t *hub_cb;	/* status-change transfer */
	udi_ubit8_t	hub_fails[USBD_HUB_MAX_PORTS + 1];
} usbd_dev_t;

/* enumeration engine steps */
enum {
	E_IDLE, E_STATUS, E_CLEAR, E_DEBOUNCE, E_STABLE, E_RESET, E_RECOVER,
	E_EP0_OPEN, E_DESC8, E_SETADDR, E_ADDR_WAIT, E_EP0_CLOSE,
	E_EP0_REOPEN, E_DESC18, E_CFG9, E_CFGALL, E_SETCFG, E_DETACH_PIPES,
	E_DETACH_CLOSE,
	/* hub ports and hubs */
	E_HCLEAR, E_HRESET, E_HRESET_WAIT, E_HRESET_POLL, E_HRESET_CLEAR,
	E_HUBDESC, E_HUBPOWER, E_HUBPOWER_WAIT, E_HUBEP, E_HUBCB,
	E_HUB_STATUS, E_HUB_CLEAR, E_HUBMTT, E_HUBINFO
};

typedef struct usbd_rdata {
	udi_init_context_t init_context;
	udi_channel_t	hc_chan;
	udi_cb_t	*bound_cb;	/* parent channel_event, completed
					   once the HC bind is done */
	udi_ubit8_t	hc_type, n_ports, speeds;
	udi_ubit8_t	hc_flags;	/* UDI_USBHC_F_*: SLOTS (xHCI) */
	udi_ubit32_t	max_xfer;	/* the HC's bind ack limits */
	udi_ubit16_t	max_ctrl, max_isoc_pkts;
	udi_ubit32_t	next_eph;	/* last ep_handle chosen (X4) */
	udi_ubit32_t	next_child_ID;
	udi_ubit8_t	addr_used[16];	/* bitmap 0..127 */

	/* enumeration engine (one port at a time) */
	int		e_step, e_port, e_dev, e_tries;
	int		e_bounces;	/* debounce periods cut short */
	int		e_hub;		/* -1 root hub, else devs[] index */
	udi_ubit8_t	e_cfgi;		/* configuration index being read */
	udi_ubit16_t	e_clear;	/* hub change bits left to clear */
	char		e_path[24];	/* the port, for the log */
	udi_ubit32_t	e_change;
	udi_ubit32_t	e_status;
	udi_ubit32_t	pending;	/* ports waiting (bit = port) */
	udi_usbhc_port_cb_t *e_port_cb;
	udi_usbhc_ep_cb_t *e_ep_cb;
	udi_status_t	e_ep_st;	/* e_ep_cb's last ep_ack status */
	udi_usbhc_xfer_cb_t *e_xfer_cb;
	udi_cb_t	*e_timer;
	udi_buf_path_t	buf_path;
	udi_boolean_t	have_path;
	udi_ubit8_t	fails[USBD_MAX_PORTS + 1];	/* enumeration failures */
	udi_usbhc_event_cb_t *ev_cb[USBD_MAX_PORTS + 1];
	udi_ubit8_t	*e_buf;		/* USBD_MAX_CFG bytes */

	/* child xfer forwarding */
	udi_usbhc_xfer_cb_t *pool[USBD_POOL];
	udi_usbdi_xfer_cb_t *pool_owner[USBD_POOL];
	udi_boolean_t	pool_orphan[USBD_POOL];	/* at the HC for a child
						   that was released */
	int		pool_kid[USBD_POOL];	/* kids[] of the owner */
	int		n_pool;
	udi_usbdi_xfer_cb_t *queue[USBD_QUEUE];
	int		queue_kid[USBD_QUEUE];
	int		q_head, q_len;

	udi_usbhc_bind_cb_t *bind_cb;	/* the HC bind, for its unbind */
	udi_mgmt_cb_t	*unbind_mgmt;	/* UNBIND in progress */

	udi_enumerate_cb_t *enum_new;	/* parked UDI_ENUMERATE_NEW */
	int		enum_pos;
	udi_boolean_t	enum_scan;	/* a START walk is in progress */

	/* allocated at bind: rdata must stay under UDI_MIN_ALLOC_LIMIT */
	usbd_dev_t	*devs;		/* [USBD_MAX_DEV] */
	usbd_kid_t	*kids;		/* [USBD_MAX_KIDS] */
} usbd_rdata_t;

static void engine(usbd_rdata_t *rd);
static void engine_next(usbd_rdata_t *rd);
static void engine_kick(usbd_rdata_t *rd);
static void enum_notify(usbd_rdata_t *rd);
static void pool_kick(usbd_rdata_t *rd);
static int engine_stopped(usbd_rdata_t *rd);
static void kid_intfc_step(usbd_rdata_t *rd, usbd_kid_t *k);
static void kid_setif_done(usbd_rdata_t *rd, usbd_kid_t *k);
static void claims_release(usbd_rdata_t *rd, usbd_kid_t *k);

/* interface request phases (usbd_kid_t.ip_phase; see kid_intfc_step) */
#define IP_CLOSE	0
#define IP_OPEN		1
#define IP_SETIF	2
#define IP_UNDO		3

/* ---- small helpers ------------------------------------------------------ */

static udi_ubit16_t
le16(const udi_ubit8_t *p)
{
	return (udi_ubit16_t)(p[0] | (p[1] << 8));
}

static const char *
speed_name(udi_ubit8_t s)
{
	return s == UDI_USB_SPEED_LOW ? "low" :
	       s == UDI_USB_SPEED_HIGH ? "high" :
	       s == UDI_USB_SPEED_SUPER ? "super" :
	       s == UDI_USB_SPEED_SUPER_PLUS ? "super-plus" : "full";
}

static int
addr_alloc(usbd_rdata_t *rd)
{
	int a;

	for (a = 1; a < 128; a++)
		if (!(rd->addr_used[a >> 3] & (1 << (a & 7)))) {
			rd->addr_used[a >> 3] |= (udi_ubit8_t)(1 << (a & 7));
			return a;
		}
	return -1;
}

static void
addr_free(usbd_rdata_t *rd, int a)
{
	if (a > 0 && a < 128)
		rd->addr_used[a >> 3] &= (udi_ubit8_t)~(1 << (a & 7));
}

static void
setup_pkt(udi_ubit8_t *s, udi_ubit8_t type, udi_ubit8_t req,
	  udi_ubit16_t value, udi_ubit16_t index, udi_ubit16_t len)
{
	s[0] = type;
	s[1] = req;
	s[2] = (udi_ubit8_t)value;
	s[3] = (udi_ubit8_t)(value >> 8);
	s[4] = (udi_ubit8_t)index;
	s[5] = (udi_ubit8_t)(index >> 8);
	s[6] = (udi_ubit8_t)len;
	s[7] = (udi_ubit8_t)(len >> 8);
}

/*
 * Walk a configuration descriptor: find interface (intfc, alt) and
 * return a pointer to it, or NULL.  *end is the offset just past its
 * endpoint descriptors (up to the next interface descriptor).
 */
static const udi_ubit8_t *
cfg_find_intfc(const udi_ubit8_t *c, udi_ubit16_t len, udi_ubit8_t intfc,
	       udi_ubit8_t alt, udi_ubit16_t *end)
{
	udi_ubit16_t o = 0, start = 0;
	const udi_ubit8_t *found = NULL;

	while (o + 2 <= len && c[o] >= 2 && o + c[o] <= len) {
		if (c[o + 1] == UDESC_INTERFACE && c[o] >= 9) {
			if (found != NULL)
				break;
			if (c[o + 2] == intfc && c[o + 3] == alt) {
				found = c + o;
				start = o;
			}
		}
		o = (udi_ubit16_t)(o + c[o]);
	}
	(void)start;
	*end = o;
	return found;
}

/* ---- enumeration engine --------------------------------------------------
 *
 * One port at a time.  Each step issues one asynchronous request on the
 * engine's own cbs; the ack handlers store the result and call engine().
 *
 * A port is (e_hub, e_port): e_hub -1 is the root hub (the HC's port
 * requests), else the index of a hub device in devs[], whose ports are
 * driven with USB 2.0 ch. 11 class requests on its default pipe.  The
 * hub's wPortStatus/wPortChange bits are the UDI_USBHC_PS_* bits.
 */

static void
e_timer_done(udi_cb_t *gcb)
{
	usbd_rdata_t *rd = gcb->context;

	engine(rd);
}

static void
e_wait(usbd_rdata_t *rd, udi_ubit32_t ms)
{
	udi_time_t t;

	t.seconds = ms / 1000;
	t.nanoseconds = (ms % 1000) * 1000000UL;
	udi_timer_start(e_timer_done, rd->e_timer, t);
}

static void
e_port_op(usbd_rdata_t *rd, udi_ubit8_t op, udi_ubit16_t change)
{
	udi_usbhc_port_cb_t *pc = rd->e_port_cb;

	pc->port = (udi_ubit8_t)rd->e_port;
	pc->op = op;
	pc->status = 0;
	pc->change = change;
	udi_usbhc_port_req(pc);
}

/*
 * The transaction translator serving device d (USB 2.0 11.14): a LS/FS
 * device below a high-speed hub is reached through the TT of the nearest
 * high-speed hub upstream, on the port of that hub its path goes through
 * (EHCI split transactions).  Returns that hub's devs[] index, -1 when
 * no TT is involved (a high-speed device, or none above it: the root
 * ports of a UHCI, or an EHCI's companion routing).
 */
static int
dev_tt(usbd_rdata_t *rd, const usbd_dev_t *d, udi_usbhc_ep_cb_t *ec)
{
	const usbd_dev_t *c = d, *h;

	ec->tt_hub = ec->tt_port = ec->tt_flags = 0;
	ec->reserved = 0;
	if (d->speed >= UDI_USB_SPEED_HIGH)
		return -1;
	while (c->parent >= 0) {
		h = &rd->devs[c->parent];
		if (h->speed == UDI_USB_SPEED_HIGH) {
			ec->tt_hub = h->addr;
			ec->tt_port = c->port;
			if (h->hub_mtt)
				ec->tt_flags = UDI_USBHC_TT_MULTI;
			return c->parent;
		}
		c = h;
	}
	return -1;
}

/*
 * Where device d is, for an HC with device slots (xHCI):
 * the root port its path starts at and the USB 3 route string
 * (USB 3.2 10.16.2.6: the hub port of tier n+1 in bits 4n+3..4n, ports
 * above 15 as 15).  Also clears the endpoint-companion fields.
 */
static void
dev_route(usbd_rdata_t *rd, const usbd_dev_t *d, udi_usbhc_ep_cb_t *ec)
{
	const usbd_dev_t *c = d;
	udi_ubit32_t route = 0;

	while (c->parent >= 0) {
		route = (route << 4) | (c->port > 15 ? 15U : c->port);
		c = &rd->devs[c->parent];
	}
	ec->route = route;
	ec->root_port = c->port;
	ec->ss_max_burst = ec->ss_attr = ec->hub_nports = ec->hub_ttt = 0;
	ec->ss_bpi = 0;
	ec->reserved3 = 0;
}

/*
 * A new ep_handle for an EP_OPEN (udi_usbhc 0.91: the client chooses
 * it): a running non-zero counter per HC binding; at
 * most a few hundred endpoints are open at once, so a wrapped counter
 * cannot meet a live one.
 */
static udi_ubit32_t
new_eph(usbd_rdata_t *rd)
{
	if (++rd->next_eph == 0)
		rd->next_eph = 1;
	return rd->next_eph;
}

/* usbdi acks whose status is the mapping of their result (0.91: X5) */
#define DI_XFER_ACK(cb) \
	udi_usbdi_xfer_ack(cb, UDI_USB_RESULT_STATUS((cb)->result))
#define DI_INTFC_ACK(cb) \
	udi_usbdi_intfc_ack(cb, UDI_USB_RESULT_STATUS((cb)->result))
#define DI_PIPE_ACK(cb) \
	udi_usbdi_pipe_ack(cb, UDI_USB_RESULT_STATUS((cb)->result))

/* open/close an endpoint of the device being enumerated (e_dev) */
static void
e_ep_req(usbd_rdata_t *rd, udi_ubit8_t op, udi_ubit8_t addr,
	 udi_ubit8_t ep_addr, udi_ubit8_t type, udi_ubit16_t mp,
	 udi_ubit8_t interval, udi_ubit32_t handle)
{
	udi_usbhc_ep_cb_t *ec = rd->e_ep_cb;
	usbd_dev_t *d = &rd->devs[rd->e_dev];

	ec->op = op;
	ec->dev_addr = addr;
	ec->ep_addr = ep_addr;
	ec->ep_type = type;
	ec->speed = d->speed;
	ec->interval = interval;
	ec->max_packet = mp;
	(void)dev_tt(rd, d, ec);		/* EHCI split transactions */
	dev_route(rd, d, ec);			/* xHCI device slots */
	ec->ep_handle = op == UDI_USBHC_EP_OPEN ? new_eph(rd) : handle;
	udi_usbhc_ep_req(ec);
}

static void
e_ep_op(usbd_rdata_t *rd, udi_ubit8_t op, udi_ubit8_t addr,
	udi_ubit16_t mp, udi_ubit32_t handle)
{
	e_ep_req(rd, op, addr, 0, UDI_USB_EP_CONTROL, mp, 0, handle);
}

/* a control transfer on default pipe ep0 */
static void
e_ctl_on(usbd_rdata_t *rd, udi_ubit32_t ep0, udi_ubit8_t type,
	 udi_ubit8_t req, udi_ubit16_t value, udi_ubit16_t index,
	 udi_ubit16_t len)
{
	udi_usbhc_xfer_cb_t *xc = rd->e_xfer_cb;

	xc->ep_handle = ep0;
	xc->flags = (udi_ubit8_t)(UDI_USBHC_XFER_SETUP |
				  ((type & 0x80) ? UDI_USBHC_XFER_IN |
				   UDI_USBHC_XFER_SHORT_OK : 0));
	xc->result = UDI_USB_OK;
	setup_pkt(xc->setup, type, req, value, index, len);
	if (xc->data_buf != NULL) {
		udi_buf_free(xc->data_buf);
		xc->data_buf = NULL;
	}
	xc->length = len;
	xc->actual = 0;
	xc->timeout_ms = 1000;
	udi_usbhc_xfer_req(xc);
}

/* ... of the device being enumerated */
static void
e_ctl(usbd_rdata_t *rd, udi_ubit8_t type, udi_ubit8_t req,
      udi_ubit16_t value, udi_ubit16_t index, udi_ubit16_t len)
{
	e_ctl_on(rd, rd->devs[rd->e_dev].ep0, type, req, value, index, len);
}

/* ... of the hub that owns the port being worked on (e_hub) */
static void
e_hub_ctl(usbd_rdata_t *rd, udi_ubit8_t type, udi_ubit8_t req,
	  udi_ubit16_t value, udi_ubit16_t len)
{
	e_ctl_on(rd, rd->devs[rd->e_hub].ep0, type, req, value,
		 (udi_ubit16_t)rd->e_port, len);
}

/* GET_STATUS of the current port: root (port cb) or hub (xfer) */
static void
e_port_status(usbd_rdata_t *rd)
{
	if (rd->e_hub < 0)
		e_port_op(rd, UDI_USBHC_PORT_STATUS, 0);
	else
		e_hub_ctl(rd, 0xA3, UR_GET_STATUS, 0, 4);
}

/* copy the engine xfer's IN data into e_buf; returns bytes copied */
static udi_ubit32_t
e_take(usbd_rdata_t *rd)
{
	udi_usbhc_xfer_cb_t *xc = rd->e_xfer_cb;
	udi_ubit32_t n = xc->actual;

	if (xc->data_buf == NULL)
		return 0;
	if (n > USBD_MAX_CFG)
		n = USBD_MAX_CFG;
	if (n > xc->data_buf->buf_size)
		n = xc->data_buf->buf_size;
	udi_buf_read(xc->data_buf, 0, n, rd->e_buf);
	udi_buf_free(xc->data_buf);
	xc->data_buf = NULL;
	return n;
}

/* the hub port status a GET_STATUS just returned (0/0 if it failed) */
static void
e_hub_status(usbd_rdata_t *rd)
{
	if (rd->e_xfer_cb->result != UDI_USB_OK || e_take(rd) < 4) {
		DPRINTF(("usbd: port %s: GET_STATUS failed (%d)\n",
			 rd->e_path, (int)rd->e_xfer_cb->result));
		rd->e_status = rd->e_change = 0;
		return;
	}
	rd->e_status = le16(rd->e_buf);
	rd->e_change = (udi_ubit16_t)(le16(rd->e_buf + 2) & 0x1F);
}

/* enumeration failure counter of the current port */
static udi_ubit8_t *
e_fails(usbd_rdata_t *rd)
{
	return rd->e_hub < 0 ? &rd->fails[rd->e_port] :
		&rd->devs[rd->e_hub].hub_fails[rd->e_port];
}

static void
e_fail(usbd_rdata_t *rd, const char *what)
{
	usbd_dev_t *d = &rd->devs[rd->e_dev];
	udi_usbhc_xfer_cb_t *xc = rd->e_xfer_cb;
	udi_ubit8_t *f = e_fails(rd);

	udi_debug_printf("usbd: port %s: enumeration failed at %s "
			 "(result %d)\n", rd->e_path, what, (int)xc->result);
	if (*f < 255)
		(*f)++;
	if (d->addr != 0)
		addr_free(rd, d->addr);
	d->in_use = FALSE;
	if (d->cfg != NULL) {
		udi_mem_free(d->cfg);
		d->cfg = NULL;
	}
	/* the next connect change starts over */
	rd->e_step = E_DETACH_CLOSE;
	if (d->ep0 != 0) {
		e_ep_op(rd, UDI_USBHC_EP_CLOSE, 0, 0, d->ep0);
		d->ep0 = 0;
		return;
	}
	engine(rd);
}

#ifdef USBD_HUBS_ONLY
/* Enumeration-only build. Only an unambiguous single-interface hub may
 * leave the Address state. Inspect all alternate settings before allowing
 * SET_CONFIGURATION, including on devices advertising class 9. */
static int
inventory_hub(const usbd_dev_t *d)
{
	const udi_ubit8_t *c = d->cfg;
	unsigned o = 0, alt0 = 0;

	if (d->dd[4] != UDCLASS_HUB || c[0] != 9 || c[1] != UDESC_CONFIG ||
	    le16(c + 2) != d->cfg_len || c[4] != 1 || !c[5])
		return 0;
	while (o < d->cfg_len) {
		const udi_ubit8_t *p = c + o;
		if (o + 2 > d->cfg_len || p[0] < 2 || o + p[0] > d->cfg_len)
			return 0;
		if (p[1] == UDESC_INTERFACE) {
			if (p[0] < 9 || p[2] || p[5] != UDCLASS_HUB)
				return 0;
			if (!p[3]) alt0++;
		}
		o += p[0];
	}
	return alt0 == 1;
}

#ifdef USBD_MOUSE
/* The leaves this build may configure: boot mice and nothing else. */
static int
inventory_mouse(const usbd_dev_t *d)
{
	const udi_ubit8_t *c = d->cfg, *p;
	unsigned o, n = 0;

	if (d->cfg_len < 9 || c[0] != 9 || c[1] != UDESC_CONFIG ||
	    le16(c + 2) != d->cfg_len || c[4] != 1 || !c[5])
		return 0;
	for (o = 0; o < d->cfg_len; o += p[0]) {
		p = c + o;
		if (o + 2 > d->cfg_len || p[0] < 2 || o + p[0] > d->cfg_len)
			return 0;
		if (p[1] == UDESC_INTERFACE) {
			if (p[0] < 9 || p[3] || p[5] != 3 || p[6] != 1 ||
			    p[7] != 2)
				return 0;
			n++;
		}
	}
	return n == 1;
}
#endif

#ifdef USBD_BLUETOOTH
/* The one leaf this build may configure: the AC100's own Bluetooth. */
static int
inventory_bluetooth(const usbd_dev_t *d)
{
	return le16(d->dd + 8) == 0x0db0 && le16(d->dd + 10) == 0xa871 &&
	       d->cfg_len >= 9 && d->cfg[0] == 9 && d->cfg[1] == UDESC_CONFIG &&
	       le16(d->cfg + 2) == d->cfg_len && d->cfg[5];
}
#endif

#ifdef USBD_WIFI
/* The one leaf this build may configure: the AC100's own Wi-Fi. */
static int
inventory_wifi(const usbd_dev_t *d)
{
	return le16(d->dd + 8) == 0x0db0 && le16(d->dd + 10) == 0x871b &&
	       d->cfg_len >= 9 && d->cfg[0] == 9 && d->cfg[1] == UDESC_CONFIG &&
	       le16(d->cfg + 2) == d->cfg_len && d->cfg[5];
}
#endif

#ifdef USBD_CAMERA
/* The one leaf this build may configure: the AC100's own camera. */
static int
inventory_camera(const usbd_dev_t *d)
{
	return le16(d->dd + 8) == 0x0bda && le16(d->dd + 10) == 0x58f2 &&
	       d->cfg_len >= 9 && d->cfg[0] == 9 && d->cfg[1] == UDESC_CONFIG &&
	       le16(d->cfg + 2) == d->cfg_len && d->cfg[5];
}
#endif

static void
inventory_leaf(const usbd_dev_t *d)
{
	unsigned o = 0;

	udi_debug_printf("usbd: port %s: %s speed %04x:%04x rev %04x "
			 "address %d unconfigured\n", d->path, speed_name(d->speed),
			 (int)le16(d->dd + 8), (int)le16(d->dd + 10),
			 (int)le16(d->dd + 12), (int)d->addr);
	while (o + 2 <= d->cfg_len) {
		const udi_ubit8_t *p = d->cfg + o;
		if (p[0] < 2 || o + p[0] > d->cfg_len) break;
		if (p[1] == UDESC_INTERFACE && p[0] >= 9)
			udi_debug_printf("usbd:   interface %d alt %d class %02x/%02x/%02x\n",
			    (int)p[2], (int)p[3], (int)p[5], (int)p[6], (int)p[7]);
		if (p[1] == UDESC_ENDPOINT && p[0] >= 7)
			udi_debug_printf("usbd:   ep %02x attr %02x max %d interval %d\n",
			    (int)p[2], (int)p[3], (int)le16(p+4), (int)p[6]);
		o += p[0];
	}
	if (o != d->cfg_len || le16(d->cfg + 2) != d->cfg_len)
		udi_debug_printf("usbd:   incomplete configuration descriptor\n");
}
#endif


static void
cfg_got(usbd_rdata_t *rd, void *mem)
{
	usbd_dev_t *d = &rd->devs[rd->e_dev];

	d->cfg = mem;
	if (engine_stopped(rd))
		return;
	udi_memcpy(d->cfg, rd->e_buf, d->cfg_len);
#ifdef USBD_HUBS_ONLY
	if (!inventory_hub(d)
#ifdef USBD_CAMERA
	    && !inventory_camera(d)
#endif
#ifdef USBD_MOUSE
	    && !inventory_mouse(d)
#endif
#ifdef USBD_BLUETOOTH
	    && !inventory_bluetooth(d)
#endif
#ifdef USBD_WIFI
	    && !inventory_wifi(d)
#endif
	    ) {
		inventory_leaf(d);
		*e_fails(rd) = 0;
		engine_next(rd);
		return;
	}
#endif
	rd->e_step = E_SETCFG;
	e_ctl(rd, 0x00, UR_SET_CONFIGURATION, d->cfg[5], 0, 0);
}

static void
cfg_mem_got(udi_cb_t *gcb, void *mem)
{
	cfg_got(gcb->context, mem);
}

#ifndef USBD_RNDIS_FIRST
/* the first interface descriptor of configuration c is RNDIS */
static int
cfg_is_rndis(const udi_ubit8_t *c, udi_ubit16_t len)
{
	udi_ubit16_t o = 0;

	while (o + 2 <= len && c[o] >= 2 && o + c[o] <= len) {
		if (c[o + 1] == UDESC_INTERFACE && c[o] >= 9)
			return (c[o + 5] == 0xE0 && c[o + 6] == 0x01 &&
				c[o + 7] == 0x03) ||
			       (c[o + 5] == 0x02 && c[o + 6] == 0x02 &&
				c[o + 7] == 0xFF);
		o = (udi_ubit16_t)(o + c[o]);
	}
	return 0;
}
#endif

/* create one child per interface (alternate setting 0) */
static void
make_kids(usbd_rdata_t *rd)
{
	usbd_dev_t *d = &rd->devs[rd->e_dev];
	udi_ubit16_t o = 0;
	int n = 0, i;

	while (o + 2 <= d->cfg_len && d->cfg[o] >= 2 &&
	       o + d->cfg[o] <= d->cfg_len) {
		const udi_ubit8_t *c = d->cfg + o;

		if (c[1] == UDESC_INTERFACE && c[0] >= 9 && c[3] == 0) {
			for (i = 0; i < USBD_MAX_KIDS; i++)
				if (!rd->kids[i].in_use)
					break;
			if (i == USBD_MAX_KIDS) {
				udi_debug_printf("usbd: too many interfaces\n");
				break;
			}
			udi_memset(&rd->kids[i], 0, sizeof rd->kids[i]);
			rd->kids[i].in_use = TRUE;
			rd->kids[i].child_ID = rd->next_child_ID++;
			rd->kids[i].dev = rd->e_dev;
			rd->kids[i].intfc = c[2];
			rd->kids[i].alt = 0;
			rd->kids[i].cls = c[5];
			rd->kids[i].sub = c[6];
			rd->kids[i].proto = c[7];
			udi_debug_printf("usbd:   interface %d: class "
					 "%02x/%02x/%02x\n", (int)c[2],
					 (int)c[5], (int)c[6], (int)c[7]);
			n++;
		}
		o = (udi_ubit16_t)(o + d->cfg[o]);
	}
	if (n == 0)
		udi_debug_printf("usbd:   no interfaces\n");
}

/* a hub: device class 9, or interface 0 of class 9 */
static int
is_hub(usbd_dev_t *d)
{
	udi_ubit16_t end;
	const udi_ubit8_t *i;

	if (d->dd[4] == UDCLASS_HUB)
		return 1;
	i = cfg_find_intfc(d->cfg, d->cfg_len, 0, 0, &end);
	return i != NULL && i[5] == UDCLASS_HUB;
}

/* a high-speed multi-TT hub whose interface 0 has the multi-TT
   alternate setting 1 (bInterfaceProtocol 2, USB 2.0 11.23.1) */
static int
hub_mtt_alt(usbd_dev_t *d)
{
	udi_ubit16_t end;
	const udi_ubit8_t *i;

	if (d->speed != UDI_USB_SPEED_HIGH ||
	    d->dd[6] != UDPROTO_HSHUBMTT)
		return 0;
	i = cfg_find_intfc(d->cfg, d->cfg_len, 0, 1, &end);
	return i != NULL && i[7] == UDPROTO_HSHUBMTT;
}

/* the hub's status-change endpoint (interrupt IN): 1 found */
static int
hub_find_ep(usbd_dev_t *d)
{
	udi_ubit16_t o = 0;

	while (o + 2 <= d->cfg_len && d->cfg[o] >= 2 &&
	       o + d->cfg[o] <= d->cfg_len) {
		const udi_ubit8_t *c = d->cfg + o;

		if (c[1] == UDESC_ENDPOINT && c[0] >= 7 && (c[2] & 0x80) &&
		    (c[3] & 3) == 3) {
			d->hub_ep = c[2];
			d->hub_mps = le16(c + 4);
			d->hub_ival = c[6] ? c[6] : 1;
			return 1;
		}
		o = (udi_ubit16_t)(o + d->cfg[o]);
	}
	return 0;
}

/* the device on (hub, port), or -1 */
static int
dev_at(usbd_rdata_t *rd, int hub, int port)
{
	int i;

	for (i = 0; i < USBD_MAX_DEV; i++)
		if (rd->devs[i].in_use && !rd->devs[i].dying &&
		    rd->devs[i].parent == hub && rd->devs[i].port == port)
			return i;
	return -1;
}

/*
 * Device gone (udi_usbdi.h, X6): the child's transfers still queued here
 * are acked NOT_RESPONDING (result NO_DEVICE) now, one at a time (an ack
 * may queue more: those fail at once in pool_start, the kid being gone).
 * On the child's unbind they are acked TERMINATED (result ABORTED).
 */
static void
kid_fail_queued(usbd_rdata_t *rd, int kid, udi_ubit8_t result,
		udi_status_t st)
{
	udi_usbdi_xfer_cb_t *xc;
	int i, j, d;

	for (;;) {
		for (i = 0; i < rd->q_len; i++)
			if (rd->queue_kid[(rd->q_head + i) % USBD_QUEUE] ==
			    kid)
				break;
		if (i == rd->q_len)
			return;
		xc = rd->queue[(rd->q_head + i) % USBD_QUEUE];
		for (; i + 1 < rd->q_len; i++) {	/* close the gap */
			j = (rd->q_head + i + 1) % USBD_QUEUE;
			d = (rd->q_head + i) % USBD_QUEUE;
			rd->queue[d] = rd->queue[j];
			rd->queue_kid[d] = rd->queue_kid[j];
		}
		rd->q_len--;
		xc->result = result;
		xc->actual = 0;
		udi_usbdi_xfer_ack(xc, st);
	}
}

/*
 * The final EV_DETACHED of a gone child, once nothing of it is
 * outstanding: no transfer queued here or at the HC, no interface or
 * pipe request running.
 */
static void
kid_detach_check(usbd_rdata_t *rd, usbd_kid_t *k)
{
	udi_usbdi_event_cb_t *ev;
	int i, ki = (int)(k - rd->kids);

	if (!k->in_use || !k->detach_pend || k->unbind_cb != NULL)
		return;		/* unbinding: kid_unbind_check calls again */
	if (k->chan == NULL || k->ev_cb == NULL) {	/* unbound meanwhile */
		k->detach_pend = FALSE;
		enum_notify(rd);
		return;
	}
	if (k->intfc_cb != NULL || k->pipe_cb != NULL)
		return;
	for (i = 0; i < rd->n_pool; i++)
		if (rd->pool_owner[i] != NULL && rd->pool_kid[i] == ki)
			return;
	for (i = 0; i < rd->q_len; i++)
		if (rd->queue_kid[(rd->q_head + i) % USBD_QUEUE] == ki)
			return;
	k->detach_pend = FALSE;
	ev = k->ev_cb;
	k->ev_cb = NULL;
	ev->event = UDI_USBDI_EV_DETACHED;
	ev->flags = 0;
	ev->reserved = 0;
	udi_usbdi_event_ind(ev);
	/* only now may the env learn the child is REMOVED (and unbind it:
	   no indication may follow its unbind) */
	enum_notify(rd);
}

static void kid_unbind_check(usbd_rdata_t *rd, usbd_kid_t *k);

static void
kids_detach_check(usbd_rdata_t *rd)
{
	int i;

	for (i = 0; i < USBD_MAX_KIDS; i++) {
		kid_detach_check(rd, &rd->kids[i]);
		kid_unbind_check(rd, &rd->kids[i]);
	}
}

static void
detach_dev(usbd_rdata_t *rd, int di)
{
	int i;

	for (i = 0; i < USBD_MAX_KIDS; i++) {
		usbd_kid_t *k = &rd->kids[i];

		if (!k->in_use || k->dev != di || k->gone)
			continue;
		k->gone = TRUE;
		if (k->chan != NULL && k->ev_cb != NULL) {
			/* X6: DETACHED once every request of the child is
			   back; the queued ones now, the ones at the HC as
			   the closes of the device's endpoints end them */
			k->detach_pend = TRUE;
			kid_fail_queued(rd, i, UDI_USB_NO_DEVICE,
					UDI_STAT_NOT_RESPONDING);
			kid_detach_check(rd, k);
		}
		if (!k->reported)	/* never told the env: just drop */
			k->in_use = FALSE;
	}
	addr_free(rd, rd->devs[di].addr);
	enum_notify(rd);
}

/* device di and everything behind it (a hub) is gone */
static void
mark_dying(usbd_rdata_t *rd, int di)
{
	usbd_dev_t *d = &rd->devs[di];
	int i;

	if (d->dying)
		return;
	if (d->is_hub)
		udi_debug_printf("usbd: port %s: hub gone\n", d->path);
	else
		udi_debug_printf("usbd: port %s: device at address %d gone\n",
				 d->path, (int)d->addr);
	d->dying = TRUE;
	d->hub_pending = 0;
	detach_dev(rd, di);
	for (i = 0; i < USBD_MAX_DEV; i++)
		if (rd->devs[i].in_use && rd->devs[i].parent == di)
			mark_dying(rd, i);
}

/*
 * Close what the dying devices still have open, one request per pass:
 * the class drivers' pipes (the HC completes what is queued on them,
 * reported to the class driver as NO_DEVICE), a hub's status-change
 * pipe, then ep0.  Returns 1 if a request went out.
 */
static int
detach_step(usbd_rdata_t *rd)
{
	int i, p;

	for (i = 0; i < USBD_MAX_KIDS; i++) {
		usbd_kid_t *k = &rd->kids[i];

		if (!k->in_use || !k->gone || !rd->devs[k->dev].dying)
			continue;
		for (p = 0; p < USBD_MAX_PIPES; p++)
			if (k->pipes[p].in_use) {
				k->pipes[p].in_use = FALSE;
				rd->e_dev = k->dev;
				e_ep_op(rd, UDI_USBHC_EP_CLOSE, 0, 0,
					k->pipes[p].handle);
				return 1;
			}
	}
	for (i = 0; i < USBD_MAX_DEV; i++) {
		usbd_dev_t *d = &rd->devs[i];
		udi_ubit32_t h;

		if (!d->in_use || !d->dying)
			continue;
		rd->e_dev = i;
		if (d->hub_eph != 0) {
			h = d->hub_eph;
			d->hub_eph = 0;
			e_ep_req(rd, UDI_USBHC_EP_CLOSE, 0, 0, 0, 0, 0, h);
			return 1;
		}
		if (d->ep0 != 0) {
			h = d->ep0;
			d->ep0 = 0;
			e_ep_op(rd, UDI_USBHC_EP_CLOSE, 0, 0, h);
			return 1;
		}
	}
	/* nothing open any more: free the slots */
	for (i = 0; i < USBD_MAX_DEV; i++) {
		usbd_dev_t *d = &rd->devs[i];

		if (!d->in_use || !d->dying)
			continue;
		if (d->cfg != NULL) {
			udi_mem_free(d->cfg);
			d->cfg = NULL;
		}
		if (d->hub_armed)	/* freed when its xfer comes back */
			continue;
		if (d->hub_cb != NULL) {
			if (d->hub_cb->data_buf != NULL)
				udi_buf_free(d->hub_cb->data_buf);
			udi_cb_free(UDI_GCB(d->hub_cb));
			d->hub_cb = NULL;
		}
		d->in_use = FALSE;
	}
	return 0;
}

/* what to do with the port now that its changes are acknowledged */
static void
e_port_settled(usbd_rdata_t *rd)
{
	udi_ubit8_t *f = e_fails(rd);
	int i;

	if (rd->e_change & UDI_USBHC_PS_CONNECT)
		*f = 0;
	/* the root port's event cb can go back now: changes are clear */
	if (rd->e_hub < 0 && rd->ev_cb[rd->e_port] != NULL) {
		udi_usbhc_event_cb_t *ev = rd->ev_cb[rd->e_port];

		rd->ev_cb[rd->e_port] = NULL;
		udi_usbhc_event_res(ev);
	}
	i = dev_at(rd, rd->e_hub, rd->e_port);
	if (i >= 0 && (rd->e_status & UDI_USBHC_PS_CONNECT) &&
	    !(rd->e_change & UDI_USBHC_PS_CONNECT) &&
	    !(rd->e_status & UDI_USBHC_PS_ENABLE) && rd->devs[i].addr != 0) {
		/*
		 * The port lost its enable with the device still connected
		 * (the HC disables a port on babble or a bus error; some
		 * card readers do it when a card goes in): nothing reaches
		 * the device any more.  Detach it and enumerate it again.
		 */
		udi_debug_printf("usbd: port %s: disabled under the device "
				 "at address %d (status 0x%x): re-enumerating\n",
				 rd->e_path, (int)rd->devs[i].addr,
				 (unsigned)rd->e_status);
		mark_dying(rd, i);
		rd->e_step = E_DETACH_PIPES;
		engine(rd);
		return;
	}
	if (i >= 0 && (!(rd->e_status & UDI_USBHC_PS_CONNECT) ||
		       (rd->e_change & UDI_USBHC_PS_CONNECT))) {
		mark_dying(rd, i);
		rd->e_step = E_DETACH_PIPES;
		engine(rd);
		return;
	}
	if (i < 0 && (rd->e_status & UDI_USBHC_PS_CONNECT) && *f < 3) {
		/* USB 2.0 7.1.7.3: 100 ms debounce before reset; E_DEBOUNCE
		   checks that the connection held all that time */
		rd->e_step = E_DEBOUNCE;
		e_wait(rd, 100);
		return;
	}
	engine_next(rd);
}

/* clear the next hub port change bit (C_PORT_* = 16 + bit) */
static int
e_hub_clear_next(usbd_rdata_t *rd)
{
	int b;

	for (b = 0; b < 5; b++)
		if (rd->e_clear & (1 << b)) {
			rd->e_clear &= (udi_ubit16_t)~(1 << b);
			rd->e_step = E_HCLEAR;
			e_hub_ctl(rd, 0x23, UR_CLEAR_FEATURE,
				  (udi_ubit16_t)(UHF_C_PORT_CONNECTION + b), 0);
			return 1;
		}
	return 0;
}

/* the port status just asked for, from the root port cb or the hub's reply */
static void
e_port_read(usbd_rdata_t *rd)
{
	if (rd->e_hub < 0) {
		rd->e_status = rd->e_port_cb->status;
		rd->e_change = rd->e_port_cb->change;
	} else {
		e_hub_status(rd);
	}
}

/* acknowledge the changes, then act on the port */
static void
e_port_changes(usbd_rdata_t *rd)
{
	if (rd->e_change != 0) {
		if (rd->e_hub < 0) {
			rd->e_step = E_CLEAR;
			e_port_op(rd, UDI_USBHC_PORT_CLEAR_CHANGE,
				  rd->e_change);
			return;
		}
		rd->e_clear = rd->e_change;
		if (e_hub_clear_next(rd))
			return;
	}
	e_port_settled(rd);
}

/* a port came out of reset with status e_status */
static void
e_reset_done(usbd_rdata_t *rd)
{
	usbd_dev_t *d = &rd->devs[rd->e_dev];

	if (rd->e_status & UDI_USBHC_PS_OWNER) {
		/* an EHCI handed the device to its companion controller:
		   that controller's bus enumerates it; nothing failed */
		d->in_use = FALSE;
		udi_debug_printf("usbd: port %s: device handed to the "
				 "companion controller\n", rd->e_path);
		engine_next(rd);
		return;
	}
	if (!(rd->e_status & UDI_USBHC_PS_ENABLE) ||
	    !(rd->e_status & UDI_USBHC_PS_CONNECT)) {
		d->in_use = FALSE;
		udi_debug_printf("usbd: port %s: not enabled after reset "
				 "(status 0x%x)\n", rd->e_path,
				 (int)rd->e_status);
		if (*e_fails(rd) < 255)
			(*e_fails(rd))++;
		engine_next(rd);
		return;
	}
	d->speed = (rd->e_status & UDI_USBHC_PS_SUPER_PLUS) ?
		UDI_USB_SPEED_SUPER_PLUS :
		(rd->e_status & UDI_USBHC_PS_SUPER_SPEED) ?
		UDI_USB_SPEED_SUPER :
		(rd->e_status & UDI_USBHC_PS_LOW_SPEED) ?
		UDI_USB_SPEED_LOW :
		(rd->e_status & UDI_USBHC_PS_HIGH_SPEED) ?
		UDI_USB_SPEED_HIGH : UDI_USB_SPEED_FULL;
	/* USB 3.2 9.6.1: bMaxPacketSize0 is 512 at SuperSpeed */
	d->mp0 = (udi_ubit16_t)(d->speed >= UDI_USB_SPEED_SUPER ? 512 :
				d->speed == UDI_USB_SPEED_HIGH ? 64 : 8);
	rd->e_step = E_RECOVER;
	e_wait(rd, 10);		/* 9.2.6.2 reset recovery */
}

static void
hub_cb_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	usbd_rdata_t *rd = gcb->context;

	new_cb->context = rd;
	rd->devs[rd->e_dev].hub_cb = UDI_MCB(new_cb, udi_usbhc_xfer_cb_t);
	rd->devs[rd->e_dev].hub_cb->data_buf = NULL;
	engine(rd);
}

/*
 * The engine.  Called after every completed step; e_step names the step
 * that just completed.
 */
static void
engine(usbd_rdata_t *rd)
{
	usbd_dev_t *d = &rd->devs[rd->e_dev];
	udi_usbhc_port_cb_t *pc = rd->e_port_cb;
	udi_usbhc_xfer_cb_t *xc = rd->e_xfer_cb;
	udi_ubit32_t n;
	int i;

	if (engine_stopped(rd))
		return;
	switch (rd->e_step) {
	case E_STATUS:
		e_port_read(rd);
		e_port_changes(rd);
		return;
	case E_HCLEAR:
		if (e_hub_clear_next(rd))
			return;
		e_port_settled(rd);
		return;
	case E_CLEAR:
		e_port_settled(rd);
		return;
	case E_DETACH_PIPES:
		if (detach_step(rd))
			return;
		/* FALLTHROUGH */
	case E_DETACH_CLOSE:
		/* re-check the port: a new device may be there already */
		if (rd->e_hub >= 0 && (!rd->devs[rd->e_hub].in_use ||
				       rd->devs[rd->e_hub].dying)) {
			engine_next(rd);
			return;
		}
		rd->e_step = E_STATUS;
		e_port_status(rd);
		return;
	case E_DEBOUNCE:
		rd->e_step = E_STABLE;
		e_port_status(rd);
		return;
	case E_STABLE:
		e_port_read(rd);
		if (rd->e_bounces < USBD_MAX_BOUNCES &&
		    ((rd->e_change & UDI_USBHC_PS_CONNECT) ||
		     !(rd->e_status & UDI_USBHC_PS_CONNECT))) {
			/* a plug still moving: acknowledge the change and
			   wait again, or stop if it is gone */
			rd->e_bounces++;
			e_port_changes(rd);
			return;
		}
		if (rd->e_bounces != 0)
			udi_debug_printf("usbd: port %s: connection settled "
					 "after %d more waits\n", rd->e_path,
					 rd->e_bounces);
		for (i = 0; i < USBD_MAX_DEV; i++)
			if (!rd->devs[i].in_use)
				break;
		if (i == USBD_MAX_DEV) {
			udi_debug_printf("usbd: port %s: too many devices\n",
					 rd->e_path);
			engine_next(rd);
			return;
		}
		rd->e_dev = i;
		d = &rd->devs[i];
		udi_memset(d, 0, sizeof *d);
		d->in_use = TRUE;
		d->port = (udi_ubit8_t)rd->e_port;
		d->parent = rd->e_hub;
		d->depth = (udi_ubit8_t)(rd->e_hub < 0 ? 0 :
					 rd->devs[rd->e_hub].depth + 1);
		udi_strcpy(d->path, rd->e_path);
		if (rd->e_hub < 0) {
			rd->e_step = E_RESET;
			e_port_op(rd, UDI_USBHC_PORT_RESET, 0);
			return;
		}
		rd->e_tries = 0;
		rd->e_step = E_HRESET;
		e_hub_ctl(rd, 0x23, UR_SET_FEATURE, UHF_PORT_RESET, 0);
		return;
	case E_RESET:
		rd->e_status = pc->status;
		e_reset_done(rd);
		return;
	case E_HRESET:
		if (xc->result != UDI_USB_OK) {
			e_fail(rd, "hub port reset");
			return;
		}
		rd->e_step = E_HRESET_WAIT;
		e_wait(rd, 20);		/* 7.1.7.5: 10-20 ms of reset */
		return;
	case E_HRESET_WAIT:
		rd->e_step = E_HRESET_POLL;
		e_hub_ctl(rd, 0xA3, UR_GET_STATUS, 0, 4);
		return;
	case E_HRESET_POLL:
		e_hub_status(rd);
		if (!(rd->e_change & UDI_USBHC_PS_RESET) &&
		    (rd->e_status & UDI_USBHC_PS_CONNECT) &&
		    ++rd->e_tries < 25) {
			rd->e_step = E_HRESET_WAIT;
			e_wait(rd, 10);
			return;
		}
		rd->e_step = E_HRESET_CLEAR;
		e_hub_ctl(rd, 0x23, UR_CLEAR_FEATURE, UHF_C_PORT_RESET, 0);
		return;
	case E_HRESET_CLEAR:
		e_reset_done(rd);
		return;
	case E_RECOVER:
		rd->e_step = E_EP0_OPEN;
		e_ep_op(rd, UDI_USBHC_EP_OPEN, 0, d->mp0, 0);
		return;
	case E_EP0_OPEN:
		if (rd->e_ep_st != UDI_OK) {
			e_fail(rd, "ep0 open");
			return;
		}
		d->ep0 = rd->e_ep_cb->ep_handle;
		rd->e_step = E_DESC8;
		e_ctl(rd, 0x80, UR_GET_DESCRIPTOR, UDESC_DEVICE << 8, 0, 8);
		return;
	case E_DESC8:
		if (xc->result != UDI_USB_OK || (n = e_take(rd)) < 8 ||
		    rd->e_buf[1] != UDESC_DEVICE) {
			e_fail(rd, "device descriptor (8)");
			return;
		}
		if (d->speed >= UDI_USB_SPEED_SUPER) {
			/* an exponent: 2^9 = 512 (USB 3.2 9.6.1) */
			if (rd->e_buf[7] != 9) {
				e_fail(rd, "bMaxPacketSize0");
				return;
			}
			d->mp0 = 512;
		} else {
			d->mp0 = rd->e_buf[7];
			if (d->mp0 != 8 && d->mp0 != 16 && d->mp0 != 32 &&
			    d->mp0 != 64) {
				e_fail(rd, "bMaxPacketSize0");
				return;
			}
		}
		i = addr_alloc(rd);
		if (i < 0) {
			e_fail(rd, "address allocation");
			return;
		}
		d->addr = (udi_ubit8_t)i;
		rd->e_step = E_SETADDR;
		if (rd->hc_flags & UDI_USBHC_F_SLOTS) {
			/* the HC addresses the device (xHCI Address Device);
			   d->addr is the name the HC knows it by from now */
			xc->result = UDI_USB_OK;
			e_ep_op(rd, UDI_USBHC_EP_SET_ADDRESS, d->addr, d->mp0,
				d->ep0);
			return;
		}
		e_ctl(rd, 0x00, UR_SET_ADDRESS, d->addr, 0, 0);
		return;
	case E_SETADDR:
		if (xc->result != UDI_USB_OK ||
		    ((rd->hc_flags & UDI_USBHC_F_SLOTS) &&
		     rd->e_ep_st != UDI_OK)) {
			e_fail(rd, "SET_ADDRESS");
			return;
		}
		rd->e_step = E_ADDR_WAIT;
		e_wait(rd, 10);		/* 9.2.6.3: 2 ms set-address recovery */
		return;
	case E_ADDR_WAIT:
		rd->e_step = E_EP0_CLOSE;
		e_ep_op(rd, UDI_USBHC_EP_CLOSE, 0, 0, d->ep0);
		d->ep0 = 0;
		return;
	case E_EP0_CLOSE:
		rd->e_step = E_EP0_REOPEN;
		e_ep_op(rd, UDI_USBHC_EP_OPEN, d->addr, d->mp0, 0);
		return;
	case E_EP0_REOPEN:
		if (rd->e_ep_st != UDI_OK) {
			e_fail(rd, "ep0 reopen");
			return;
		}
		d->ep0 = rd->e_ep_cb->ep_handle;
		rd->e_step = E_DESC18;
		e_ctl(rd, 0x80, UR_GET_DESCRIPTOR, UDESC_DEVICE << 8, 0, 18);
		return;
	case E_DESC18:
		if (xc->result != UDI_USB_OK || e_take(rd) < 18) {
			e_fail(rd, "device descriptor");
			return;
		}
		udi_memcpy(d->dd, rd->e_buf, 18);
		rd->e_cfgi = 0;
		rd->e_step = E_CFG9;
		e_ctl(rd, 0x80, UR_GET_DESCRIPTOR, UDESC_CONFIG << 8, 0, 9);
		return;
	case E_CFG9:
		if (xc->result != UDI_USB_OK || e_take(rd) < 9 ||
		    rd->e_buf[1] != UDESC_CONFIG) {
			e_fail(rd, "configuration descriptor (9)");
			return;
		}
		d->cfg_len = le16(rd->e_buf + 2);
		if (d->cfg_len < 9)
			d->cfg_len = 9;
		if (d->cfg_len > USBD_MAX_CFG)
			d->cfg_len = USBD_MAX_CFG;
		rd->e_step = E_CFGALL;
		e_ctl(rd, 0x80, UR_GET_DESCRIPTOR,
		      (udi_ubit16_t)(UDESC_CONFIG << 8 | rd->e_cfgi), 0,
		      d->cfg_len);
		return;
	case E_CFGALL:
		if (xc->result != UDI_USB_OK ||
		    (n = e_take(rd)) < 9) {
			e_fail(rd, "configuration descriptor");
			return;
		}
		if (n < d->cfg_len)
			d->cfg_len = (udi_ubit16_t)n;
#ifndef USBD_RNDIS_FIRST
		/*
		 * A configuration whose first interface is RNDIS (Microsoft's
		 * CDC variant: E0/01/03 or 02/02/FF) is passed over when the
		 * device has another one (typically CDC-ECM): the standard
		 * class is preferred, as Linux and the BSDs do.
		 */
		if (cfg_is_rndis(rd->e_buf, d->cfg_len) &&
		    rd->e_cfgi + 1 < d->dd[17]) {
			udi_debug_printf("usbd: port %s: configuration index %d "
					 "is RNDIS: trying index %d\n",
					 d->path, (int)rd->e_cfgi,
					 (int)rd->e_cfgi + 1);
			rd->e_cfgi++;
			rd->e_step = E_CFG9;
			e_ctl(rd, 0x80, UR_GET_DESCRIPTOR,
			      (udi_ubit16_t)(UDESC_CONFIG << 8 | rd->e_cfgi),
			      0, 9);
			return;
		}
#endif
		udi_mem_alloc(cfg_mem_got, rd->e_timer, d->cfg_len, 0);
		return;
	case E_SETCFG:
		if (xc->result != UDI_USB_OK) {
			e_fail(rd, "SET_CONFIGURATION");
			return;
		}
		udi_debug_printf("usbd: port %s: %s speed device %04x:%04x "
				 "(class %02x/%02x/%02x) at address %d, "
				 "configuration %d\n", d->path,
				 speed_name(d->speed), (int)le16(d->dd + 8),
				 (int)le16(d->dd + 10), (int)d->dd[4],
				 (int)d->dd[5], (int)d->dd[6], (int)d->addr,
				 (int)d->cfg[5]);
		*e_fails(rd) = 0;
		if (is_hub(d)) {
			if (d->depth >= USBD_MAX_DEPTH) {
				udi_debug_printf("usbd: port %s: hubs nested "
						 "too deep; hub not used\n",
						 d->path);
				engine_next(rd);
				return;
			}
			if (!hub_find_ep(d)) {
				e_fail(rd, "hub status-change endpoint");
				return;
			}
			d->is_hub = TRUE;
			if (hub_mtt_alt(d)) {
				/* 11.23.1: alternate setting 1 of a multi-TT
				   hub's interface runs one TT per port */
				rd->e_step = E_HUBMTT;
				e_ctl(rd, 0x01, UR_SET_INTERFACE, 1, 0, 0);
				return;
			}
			rd->e_step = E_HUBDESC;
			e_ctl(rd, 0xA0, UR_GET_DESCRIPTOR, UDESC_HUB << 8, 0,
			      9);
			return;
		}
		make_kids(rd);
		enum_notify(rd);
		engine_next(rd);
		return;
	case E_HUBMTT:
		/* a hub that refuses stays in single-TT mode (alt 0) */
		d->hub_mtt = xc->result == UDI_USB_OK;
		udi_debug_printf("usbd: port %s: hub %s\n", d->path,
				 d->hub_mtt ? "in multi-TT mode" :
				 "refused multi-TT mode: single TT");
		rd->e_step = E_HUBDESC;
		e_ctl(rd, 0xA0, UR_GET_DESCRIPTOR, UDESC_HUB << 8, 0, 9);
		return;
	case E_HUBDESC:
		if (xc->result != UDI_USB_OK || e_take(rd) < 7 ||
		    rd->e_buf[1] != UDESC_HUB || rd->e_buf[2] == 0) {
			e_fail(rd, "hub descriptor");
			return;
		}
		d->hub_nports = rd->e_buf[2] > USBD_HUB_MAX_PORTS ?
			USBD_HUB_MAX_PORTS : rd->e_buf[2];
		d->hub_pwr = rd->e_buf[5];
		udi_debug_printf("usbd: port %s: hub, %d ports\n", d->path,
				 (int)d->hub_nports);
		rd->e_tries = 0;
		if (rd->hc_flags & UDI_USBHC_F_SLOTS) {
			/* the HC's slot must know it is a hub (xHCI 6.2.2:
			   Hub, Number of Ports, TTT, MTT) before devices
			   behind it are addressed */
			udi_usbhc_ep_cb_t *ec = rd->e_ep_cb;

			rd->e_step = E_HUBINFO;
			ec->op = UDI_USBHC_EP_HUB;
			ec->dev_addr = d->addr;
			ec->ep_addr = 0;
			ec->ep_type = UDI_USB_EP_CONTROL;
			ec->speed = d->speed;
			ec->interval = 0;
			ec->max_packet = d->mp0;
			(void)dev_tt(rd, d, ec);
			dev_route(rd, d, ec);
			ec->tt_flags = d->hub_mtt ? UDI_USBHC_TT_MULTI : 0;
			ec->hub_nports = d->hub_nports;
			ec->hub_ttt = (udi_ubit8_t)((rd->e_buf[3] >> 5) & 3);
			ec->ep_handle = d->ep0;
			udi_usbhc_ep_req(ec);
			return;
		}
		/* FALLTHROUGH */
	case E_HUBINFO:
		if (rd->e_step == E_HUBINFO && rd->e_ep_st != UDI_OK) {
			e_fail(rd, "hub data to the HC");
			return;
		}
		/* FALLTHROUGH */
	case E_HUBPOWER:
		if (rd->e_step == E_HUBPOWER && xc->result != UDI_USB_OK) {
			e_fail(rd, "hub port power");
			return;
		}
		if (rd->e_tries < d->hub_nports) {
			rd->e_tries++;
			rd->e_step = E_HUBPOWER;
			e_ctl(rd, 0x23, UR_SET_FEATURE, UHF_PORT_POWER,
			      (udi_ubit16_t)rd->e_tries, 0);
			return;
		}
		/* 11.23.2.1: bPwrOn2PwrGood is in 2 ms units */
		rd->e_step = E_HUBPOWER_WAIT;
		e_wait(rd, 2UL * d->hub_pwr + 20);
		return;
	case E_HUBPOWER_WAIT:
		rd->e_step = E_HUBEP;
		e_ep_req(rd, UDI_USBHC_EP_OPEN, d->addr, d->hub_ep,
			 UDI_USB_EP_INTR, d->hub_mps, d->hub_ival, 0);
		return;
	case E_HUBEP:
		if (rd->e_ep_st != UDI_OK) {
			e_fail(rd, "hub status-change pipe");
			return;
		}
		d->hub_eph = rd->e_ep_cb->ep_handle;
		if (d->hub_cb == NULL) {
			rd->e_step = E_HUBCB;
			udi_cb_alloc(hub_cb_got, rd->e_timer, USBD_CB_HC_XFER,
				     rd->hc_chan);
			return;
		}
		/* FALLTHROUGH */
	case E_HUB_STATUS:
		/* hub-level changes (11.24.2.6): acknowledge them */
		rd->e_clear = 0;
		if (xc->result == UDI_USB_OK && e_take(rd) >= 4)
			rd->e_clear = (udi_ubit16_t)(le16(rd->e_buf + 2) & 3);
		/* FALLTHROUGH */
	case E_HUB_CLEAR:
		for (i = 0; i < 2; i++)
			if (rd->e_clear & (1 << i)) {
				rd->e_clear &= (udi_ubit16_t)~(1 << i);
				rd->e_step = E_HUB_CLEAR;
				e_ctl_on(rd, rd->devs[rd->e_hub].ep0, 0x20,
					 UR_CLEAR_FEATURE, (udi_ubit16_t)i, 0,
					 0);
				return;
			}
		engine_next(rd);
		return;
	case E_HUBCB:
		/* look at every port once; then the status-change pipe */
		for (i = 1; i <= d->hub_nports; i++)
			d->hub_pending |= (udi_ubit16_t)(1 << i);
		engine_next(rd);
		return;
	default:
		engine_next(rd);
		return;
	}
}

/* queue the hub's status-change interrupt transfer */
static void
hub_arm(usbd_rdata_t *rd, usbd_dev_t *d)
{
	udi_usbhc_xfer_cb_t *xc = d->hub_cb;

	xc->ep_handle = d->hub_eph;
	xc->flags = UDI_USBHC_XFER_IN | UDI_USBHC_XFER_SHORT_OK;
	xc->result = UDI_USB_OK;
	if (xc->data_buf != NULL) {
		udi_buf_free(xc->data_buf);
		xc->data_buf = NULL;
	}
	xc->length = (udi_ubit32_t)(d->hub_nports / 8 + 1);
	xc->actual = 0;
	xc->timeout_ms = 0;
	d->hub_armed = TRUE;
	(void)rd;
	udi_usbhc_xfer_req(xc);
}

/* a hub's status-change transfer came back */
static void
hub_xfer_done(usbd_rdata_t *rd, usbd_dev_t *d)
{
	udi_usbhc_xfer_cb_t *xc = d->hub_cb;
	udi_ubit8_t b[2];
	udi_ubit32_t n = xc->actual;
	int p;

	d->hub_armed = FALSE;
	if (rd->unbind_mgmt != NULL)
		return;			/* the HC unbind's abort */
	if (d->dying) {			/* the slot waited for this */
		if (xc->data_buf != NULL)
			udi_buf_free(xc->data_buf);
		udi_cb_free(UDI_GCB(xc));
		d->hub_cb = NULL;
		if (d->hub_eph == 0 && d->ep0 == 0)
			d->in_use = FALSE;
		return;
	}
	if (xc->result == UDI_USB_OK && xc->data_buf != NULL && n > 0) {
		if (n > sizeof b)
			n = sizeof b;
		b[1] = 0;
		udi_buf_read(xc->data_buf, 0, n, b);
		for (p = 0; p <= d->hub_nports; p++)	/* 0: the hub */
			if (b[p / 8] & (1 << (p % 8)))
				d->hub_pending |= (udi_ubit16_t)(1 << p);
		d->hub_errs = 0;
	} else if (xc->result != UDI_USB_OK) {
		/*
		 * Usually the hub was unplugged: look at its own port first
		 * (that port's check finds it gone).  If it is still there,
		 * the pipe is re-armed; after 3 failures in a row it is not.
		 */
		if (d->parent < 0)
			rd->pending |= (udi_ubit32_t)1 << d->port;
		else
			rd->devs[d->parent].hub_pending |=
				(udi_ubit16_t)(1 << d->port);
		if (++d->hub_errs >= 3)
			udi_debug_printf("usbd: port %s: hub status-change "
					 "pipe failing (%d); hub not "
					 "watched\n", d->path,
					 (int)xc->result);
	}
	engine_kick(rd);
}

/* pick the next pending port (root first, then hubs), or go idle */
static void
engine_next(usbd_rdata_t *rd)
{
	int p, h;

	rd->e_bounces = 0;
	for (p = 1; p <= rd->n_ports; p++)
		if (rd->pending & ((udi_ubit32_t)1 << p)) {
			rd->pending &= ~((udi_ubit32_t)1 << p);
			rd->e_hub = -1;
			rd->e_port = p;
			udi_snprintf(rd->e_path, sizeof rd->e_path, "%d", p);
			rd->e_step = E_STATUS;
			e_port_status(rd);
			return;
		}
	for (h = 0; h < USBD_MAX_DEV; h++) {
		usbd_dev_t *d = &rd->devs[h];

		if (!d->in_use || d->dying || !d->is_hub || d->hub_eph == 0)
			continue;
		if (d->hub_pending & 1) {
			d->hub_pending &= (udi_ubit16_t)~1;
			rd->e_hub = h;
			rd->e_port = 0;
			udi_snprintf(rd->e_path, sizeof rd->e_path, "%s",
				     d->path);
			rd->e_step = E_HUB_STATUS;
			e_ctl_on(rd, d->ep0, 0xA0, UR_GET_STATUS, 0, 0, 4);
			return;
		}
		for (p = 1; p <= d->hub_nports; p++)
			if (d->hub_pending & (1 << p)) {
				d->hub_pending &= (udi_ubit16_t)~(1 << p);
				rd->e_hub = h;
				rd->e_port = p;
				udi_snprintf(rd->e_path, sizeof rd->e_path,
					     "%s.%d", d->path, p);
				rd->e_step = E_STATUS;
				e_port_status(rd);
				return;
			}
	}
	rd->e_step = E_IDLE;
	/* idle: let the hubs report changes again */
	for (h = 0; h < USBD_MAX_DEV; h++) {
		usbd_dev_t *d = &rd->devs[h];

		if (d->in_use && !d->dying && d->is_hub && d->hub_eph != 0 &&
		    d->hub_cb != NULL && !d->hub_armed && d->hub_errs < 3)
			hub_arm(rd, d);
	}
}

static void
engine_kick(usbd_rdata_t *rd)
{
	if (rd->e_step == E_IDLE && rd->e_xfer_cb != NULL &&
	    rd->unbind_mgmt == NULL)
		engine_next(rd);
}

/* ---- udi_usbhc client ops (parent channel) ------------------------------- */

static void usbd_hc_bind_ack(udi_usbhc_bind_cb_t *, udi_status_t);

/* allocate the tables one at a time, then bind to the HC */
static void
tables_alloc(udi_cb_t *gcb, void *mem)
{
	usbd_rdata_t *rd = gcb->context;
	udi_channel_event_cb_t *cb = UDI_MCB(gcb, udi_channel_event_cb_t);

	if (mem != NULL) {
		if (rd->e_buf == NULL)
			rd->e_buf = mem;
		else if (rd->devs == NULL)
			rd->devs = mem;
		else
			rd->kids = mem;
	}
	if (rd->e_buf == NULL)
		udi_mem_alloc(tables_alloc, gcb, USBD_MAX_CFG, 0);
	else if (rd->devs == NULL)
		udi_mem_alloc(tables_alloc, gcb,
			      USBD_MAX_DEV * sizeof (usbd_dev_t), 0);
	else if (rd->kids == NULL)
		udi_mem_alloc(tables_alloc, gcb,
			      USBD_MAX_KIDS * sizeof (usbd_kid_t), 0);
	else {
		udi_usbhc_bind_cb_t *bc = UDI_MCB(
			cb->params.parent_bound.bind_cb, udi_usbhc_bind_cb_t);

		bc->meta_version = UDI_USBHC_VERSION;
		udi_usbhc_bind_req(bc);
	}
}

static void
usbd_hc_channel_event_ind(udi_channel_event_cb_t *cb)
{
	usbd_rdata_t *rd = UDI_GCB(cb)->context;

	switch (cb->event) {
	case UDI_CHANNEL_BOUND:
		rd->bound_cb = UDI_GCB(cb);
		rd->hc_chan = UDI_GCB(cb)->channel;
		tables_alloc(UDI_GCB(cb), NULL);
		return;
	default:
		udi_channel_event_complete(cb, UDI_OK);
		return;
	}
}

static void bind_alloc_next(udi_cb_t *gcb, udi_cb_t *new_cb);
static void bind_path_got(udi_cb_t *gcb, udi_buf_path_t path);

/*
 * After the HC bind: allocate the engine cbs, the timer gcb and the
 * xfer pool, one udi_cb_alloc at a time (bind_alloc_next).
 */
static int
bind_alloc_step(usbd_rdata_t *rd, udi_cb_t *gcb)
{
	if (rd->e_port_cb == NULL)
		udi_cb_alloc(bind_alloc_next, gcb, USBD_CB_HC_PORT,
			     rd->hc_chan);
	else if (rd->e_ep_cb == NULL)
		udi_cb_alloc(bind_alloc_next, gcb, USBD_CB_HC_EP, rd->hc_chan);
	else if (rd->e_timer == NULL)
		udi_cb_alloc(bind_alloc_next, gcb, USBD_CB_GCB,
			     UDI_NULL_CHANNEL);
	else if (rd->n_pool < USBD_POOL)
		udi_cb_alloc(bind_alloc_next, gcb, USBD_CB_HC_XFER,
			     rd->hc_chan);
	else if (rd->e_xfer_cb == NULL)
		udi_cb_alloc(bind_alloc_next, gcb, USBD_CB_HC_XFER,
			     rd->hc_chan);
	else if (!rd->have_path)
		udi_buf_path_alloc(bind_path_got, gcb);
	else
		return 0;
	return 1;
}

static void
bind_alloc_next(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	usbd_rdata_t *rd = gcb->context;

	if (new_cb != NULL)
		new_cb->context = rd;
	if (rd->e_port_cb == NULL)
		rd->e_port_cb = UDI_MCB(new_cb, udi_usbhc_port_cb_t);
	else if (rd->e_ep_cb == NULL)
		rd->e_ep_cb = UDI_MCB(new_cb, udi_usbhc_ep_cb_t);
	else if (rd->e_timer == NULL)
		rd->e_timer = new_cb;
	else if (rd->n_pool < USBD_POOL) {
		rd->pool[rd->n_pool++] = UDI_MCB(new_cb, udi_usbhc_xfer_cb_t);
		UDI_MCB(new_cb, udi_usbhc_xfer_cb_t)->data_buf = NULL;
	} else if (rd->e_xfer_cb == NULL) {
		rd->e_xfer_cb = UDI_MCB(new_cb, udi_usbhc_xfer_cb_t);
		rd->e_xfer_cb->data_buf = NULL;
	}
	bind_path_got(gcb, UDI_NULL_BUF_PATH);
}

static void
bind_path_got(udi_cb_t *gcb, udi_buf_path_t path)
{
	usbd_rdata_t *rd = gcb->context;
	int p;

	if (path != UDI_NULL_BUF_PATH) {
		rd->buf_path = path;
		rd->have_path = TRUE;
	}
	if (bind_alloc_step(rd, gcb))
		return;
	/* all set: look at every port once */
	for (p = 1; p <= rd->n_ports; p++)
		rd->pending |= (udi_ubit32_t)1 << p;
	udi_channel_event_complete(UDI_MCB(rd->bound_cb,
				   udi_channel_event_cb_t), UDI_OK);
	rd->bound_cb = NULL;
	engine_kick(rd);
}

static void
usbd_hc_bind_ack(udi_usbhc_bind_cb_t *cb, udi_status_t st)
{
	usbd_rdata_t *rd = UDI_GCB(cb)->context;

	if (st != UDI_OK) {
		udi_debug_printf("usbd: HC bind failed (%d)\n", (int)st);
		udi_channel_event_complete(UDI_MCB(rd->bound_cb,
					   udi_channel_event_cb_t), st);
		rd->bound_cb = NULL;
		return;
	}
	rd->bind_cb = cb;
	rd->hc_type = cb->hc_type;
	rd->hc_flags = cb->hc_flags;
	rd->max_xfer = cb->max_xfer;
	rd->max_ctrl = cb->max_ctrl;
	rd->max_isoc_pkts = cb->max_isoc_pkts;
	rd->n_ports = cb->n_ports > USBD_MAX_PORTS ? USBD_MAX_PORTS :
		cb->n_ports;
	rd->speeds = cb->speeds;
	udi_debug_printf("usbd: bound to %s, %d ports\n",
			 rd->hc_type == UDI_USBHC_UHCI ? "UHCI" :
			 rd->hc_type == UDI_USBHC_EHCI ? "EHCI" :
			 rd->hc_type == UDI_USBHC_OHCI ? "OHCI" :
			 rd->hc_type == UDI_USBHC_XHCI ? "xHCI" :
			 rd->hc_type == UDI_USBHC_DWC2 ? "DWC2" : "HC",
			 (int)rd->n_ports);
	bind_alloc_step(rd, UDI_GCB(cb));
}

/*
 * UNBIND.  The class drivers are gone.  The engine ends with the request
 * it has out: every one of them is acked, the control transfers after
 * their timeout at the latest.  The HC's unbind then aborts the hubs'
 * status-change transfers and acks them before unbind_ack, and after that
 * nothing of ours is out.
 */
static int
engine_stopped(usbd_rdata_t *rd)
{
	udi_usbhc_event_cb_t *ev;
	int p;

	if (rd->unbind_mgmt == NULL)
		return 0;
	rd->e_step = E_IDLE;
	for (p = 0; p <= USBD_MAX_PORTS; p++)
		if ((ev = rd->ev_cb[p]) != NULL) {
			rd->ev_cb[p] = NULL;
			udi_usbhc_event_res(ev);
		}
	udi_usbhc_unbind_req(rd->bind_cb);
	return 1;
}

static void
xfer_cb_free(udi_usbhc_xfer_cb_t *xc)
{
	if (xc->data_buf != NULL)
		udi_buf_free(xc->data_buf);
	udi_cb_free(UDI_GCB(xc));
}

static void
usbd_hc_unbind_ack(udi_usbhc_bind_cb_t *cb)
{
	usbd_rdata_t *rd = UDI_GCB(cb)->context;
	udi_mgmt_cb_t *m = rd->unbind_mgmt;
	usbd_kid_t *k;
	usbd_dev_t *d;
	int i;

	udi_cb_free(UDI_GCB(cb));
	rd->bind_cb = NULL;
	for (i = 0; i < USBD_MAX_KIDS; i++) {
		k = &rd->kids[i];
		if (!k->in_use)
			continue;
		if (k->ep_cb != NULL)
			udi_cb_free(UDI_GCB(k->ep_cb));
		if (k->ctl_cb != NULL)
			xfer_cb_free(k->ctl_cb);
	}
	for (i = 0; i < USBD_MAX_DEV; i++) {
		d = &rd->devs[i];
		if (!d->in_use)
			continue;
		if (d->cfg != NULL)
			udi_mem_free(d->cfg);
		if (d->hub_cb != NULL)
			xfer_cb_free(d->hub_cb);
	}
	for (i = 0; i < rd->n_pool; i++)
		xfer_cb_free(rd->pool[i]);
	xfer_cb_free(rd->e_xfer_cb);
	udi_cb_free(UDI_GCB(rd->e_port_cb));
	udi_cb_free(UDI_GCB(rd->e_ep_cb));
	udi_cb_free(rd->e_timer);
	udi_buf_path_free(rd->buf_path);
	udi_mem_free(rd->e_buf);
	udi_mem_free(rd->devs);
	udi_mem_free(rd->kids);
	udi_devmgmt_ack(m, 0, UDI_OK);
}

static void
usbd_hc_port_ack(udi_usbhc_port_cb_t *cb, udi_status_t st)
{
	usbd_rdata_t *rd = UDI_GCB(cb)->context;

	DPRINTF(("usbd: port %d op %d -> st %d status 0x%x change 0x%x\n",
		 (int)cb->port, (int)cb->op, (int)st, (int)cb->status,
		 (int)cb->change));
	if (st != UDI_OK) {
		cb->status = 0;
		cb->change = 0;
	}
	engine(rd);
}

static void kid_ep_done(usbd_rdata_t *rd, usbd_kid_t *k);
static void kid_try_free(usbd_rdata_t *rd, usbd_kid_t *k);
static void pipe_step(usbd_rdata_t *rd, usbd_kid_t *k, udi_boolean_t done);
static usbd_kid_t *kid_of(usbd_rdata_t *rd, usbd_chan_t *ch);

static void
usbd_hc_ep_ack(udi_usbhc_ep_cb_t *cb, udi_status_t st)
{
	usbd_rdata_t *rd = UDI_GCB(cb)->context;
	int i;

	if (cb == rd->e_ep_cb) {
		rd->e_ep_st = st;
		engine(rd);
		kids_detach_check(rd);
		return;
	}
	for (i = 0; i < USBD_MAX_KIDS; i++)
		if (rd->kids[i].in_use && rd->kids[i].ep_cb == cb) {
			rd->kids[i].ep_st = st;
			kid_ep_done(rd, &rd->kids[i]);
			kid_try_free(rd, &rd->kids[i]);
			break;
		}
	kids_detach_check(rd);
}

static void
hc_xfer_done(udi_usbhc_xfer_cb_t *cb, udi_status_t st)
{
	usbd_rdata_t *rd = UDI_GCB(cb)->context;
	udi_usbdi_xfer_cb_t *xc;
	int i;

	if (cb == rd->e_xfer_cb) {
		engine(rd);
		return;
	}
	for (i = 0; i < USBD_MAX_DEV; i++)
		if (rd->devs[i].in_use && rd->devs[i].hub_cb == cb) {
			hub_xfer_done(rd, &rd->devs[i]);
			return;
		}
	for (i = 0; i < USBD_MAX_KIDS; i++)
		if (rd->kids[i].in_use && rd->kids[i].ctl_cb == cb) {
			if (cb->data_buf != NULL) {
				udi_buf_free(cb->data_buf);
				cb->data_buf = NULL;
			}
			if (rd->kids[i].pipe_cb != NULL)
				pipe_step(rd, &rd->kids[i], TRUE);
			else if (rd->kids[i].intfc_cb != NULL &&
				 rd->kids[i].ip_phase == IP_SETIF)
				kid_setif_done(rd, &rd->kids[i]);
			kid_try_free(rd, &rd->kids[i]);
			return;
		}
	for (i = 0; i < rd->n_pool; i++)
		if (rd->pool[i] == cb)
			break;
	if (i < rd->n_pool && rd->pool_orphan[i]) {
		/* its class driver is gone: nobody to give the data to */
		rd->pool_orphan[i] = FALSE;
		if (cb->data_buf != NULL) {
			udi_buf_free(cb->data_buf);
			cb->data_buf = NULL;
		}
		pool_kick(rd);
		return;
	}
	if (i == rd->n_pool || rd->pool_owner[i] == NULL)
		return;
	xc = rd->pool_owner[i];
	rd->pool_owner[i] = NULL;
	xc->result = cb->result;
	{
		usbd_kid_t *k = kid_of(rd, UDI_GCB(xc)->context);

		if (k == NULL || k->gone) {
			xc->result = UDI_USB_NO_DEVICE;
			st = UDI_STAT_NOT_RESPONDING;
		} else if (k->unbind_cb != NULL && st != UDI_OK)
			st = UDI_STAT_TERMINATED;	/* the unbind's close */
	}
	xc->actual = cb->actual;
	xc->data_buf = cb->data_buf;
	cb->data_buf = NULL;
	xc->pkt_buf = cb->pkt_buf;	/* isochronous records */
	cb->pkt_buf = NULL;
	xc->frame = cb->frame;
	udi_usbdi_xfer_ack(xc, st);	/* the HC's status, passed on */
	pool_kick(rd);
}

static void
usbd_hc_xfer_ack(udi_usbhc_xfer_cb_t *cb, udi_status_t st)
{
	usbd_rdata_t *rd = UDI_GCB(cb)->context;

	hc_xfer_done(cb, st);
	kids_detach_check(rd);
}

static void
usbd_hc_event_ind(udi_usbhc_event_cb_t *cb)
{
	usbd_rdata_t *rd = UDI_GCB(cb)->context;

	DPRINTF(("usbd: event %d port %d (engine step %d port %d)\n",
		 (int)cb->event, (int)cb->port, rd->e_step, rd->e_port));
	if (cb->event == UDI_USBHC_EV_PORT_CHANGE && cb->port >= 1 &&
	    cb->port <= rd->n_ports && rd->ev_cb[cb->port] == NULL) {
		rd->ev_cb[cb->port] = cb;
		rd->pending |= (udi_ubit32_t)1 << cb->port;
		engine_kick(rd);
		return;
	}
	if (cb->event == UDI_USBHC_EV_HC_ERROR)
		udi_debug_printf("usbd: host controller stopped\n");
	udi_usbhc_event_res(cb);
}

/*
 * A RELEASEd child's slot is freed only when nothing of it is in flight
 * at the HC: the acks of a pending interface or pipe request find the
 * slot by its cbs.
 */
/*
 * Child kid was released: its class driver is gone, and with it the cbs
 * of transfers it left here (a well-behaved one closes its interface
 * before it acks UNBIND; this is for one that did not).  They are never
 * acked: queued ones are dropped; one at the HC keeps its pool cb busy
 * until the HC acks it (pool_orphan), then its data is freed.  Only
 * indices are compared: the dead child's cbs are not touched.
 */
static void
kid_forget_xfers(usbd_rdata_t *rd, int kid)
{
	int i, n = rd->q_len, kept = 0, j, d;

	for (i = 0; i < rd->n_pool; i++)
		if (rd->pool_owner[i] != NULL && rd->pool_kid[i] == kid) {
			rd->pool_owner[i] = NULL;
			rd->pool_orphan[i] = TRUE;
		}
	for (i = 0; i < n; i++) {
		j = (rd->q_head + i) % USBD_QUEUE;
		if (rd->queue_kid[j] == kid)
			continue;
		d = (rd->q_head + kept++) % USBD_QUEUE;
		rd->queue[d] = rd->queue[j];
		rd->queue_kid[d] = rd->queue_kid[j];
	}
	rd->q_len = kept;
}

static void
kid_try_free(usbd_rdata_t *rd, usbd_kid_t *k)
{
	(void)rd;
	if (!k->in_use || !k->released || k->intfc_cb != NULL ||
	    k->pipe_cb != NULL || k->bind_cb != NULL || k->ub_closing)
		return;
	if (k->ep_cb != NULL)
		udi_cb_free(UDI_GCB(k->ep_cb));
	if (k->ctl_cb != NULL) {
		if (k->ctl_cb->data_buf != NULL)
			udi_buf_free(k->ctl_cb->data_buf);
		udi_cb_free(UDI_GCB(k->ctl_cb));
	}
	if (k->ev_cb != NULL)
		udi_cb_free(UDI_GCB(k->ev_cb));
	udi_memset(k, 0, sizeof *k);
}

/* ---- enumeration to the env (children) ----------------------------------- */

static void
attr32(udi_instance_attr_list_t *a, const char *name, udi_ubit32_t v)
{
	udi_strcpy(a->attr_name, name);
	UDI_ATTR32_SET(a->attr_value, v);
	a->attr_length = sizeof (udi_ubit32_t);
	a->attr_type = UDI_ATTR_UBIT32;
}

static void
attrstr(udi_instance_attr_list_t *a, const char *name, const char *v)
{
	udi_strcpy(a->attr_name, name);
	udi_strcpy((char *)a->attr_value, v);
	a->attr_length = udi_strlen(v) + 1;
	a->attr_type = UDI_ATTR_STRING;
}

static void
kid_attrs(usbd_rdata_t *rd, usbd_kid_t *k, udi_enumerate_cb_t *cb)
{
	usbd_dev_t *d = &rd->devs[k->dev];
	udi_instance_attr_list_t *a = cb->attr_list;
	char s[32];

	attr32(a++, "usb_vendor_id", le16(d->dd + 8));
	attr32(a++, "usb_product_id", le16(d->dd + 10));
	attr32(a++, "usb_release", le16(d->dd + 12));
	attr32(a++, "usb_dev_class", d->dd[4]);
	attr32(a++, "usb_dev_subclass", d->dd[5]);
	attr32(a++, "usb_dev_protocol", d->dd[6]);
	attr32(a++, "usb_intfc_class", k->cls);
	attr32(a++, "usb_intfc_subclass", k->sub);
	attr32(a++, "usb_intfc_protocol", k->proto);
	attr32(a++, "usb_intfc_number", k->intfc);
	attr32(a++, "usb_address", d->addr);
	attr32(a++, "usb_speed", d->speed);
	udi_snprintf(s, sizeof s, "%04x:%04x", (int)le16(d->dd + 8),
		     (int)le16(d->dd + 10));
	attrstr(a++, "identifier", s);
	udi_snprintf(s, sizeof s, "%s.%d", d->path, (int)k->intfc);
	attrstr(a++, "address_locator", s);
	cb->attr_valid_length = (udi_ubit8_t)(a - cb->attr_list);
	cb->child_ID = k->child_ID;
}

/* answer a parked UDI_ENUMERATE_NEW if there is news */
static void
enum_notify(usbd_rdata_t *rd)
{
	udi_enumerate_cb_t *cb = rd->enum_new;
	int i;

	if (cb == NULL)
		return;
	for (i = 0; i < USBD_MAX_KIDS; i++) {
		usbd_kid_t *k = &rd->kids[i];

		if (k->in_use && k->gone && k->reported && !k->removed &&
		    !k->detach_pend) {	/* REMOVED only after DETACHED */
			rd->enum_new = NULL;
			k->removed = TRUE;
			DPRINTF(("usbd: enumerate: child %d removed\n",
				 (int)k->child_ID));
			cb->child_ID = k->child_ID;
			cb->attr_valid_length = 0;
			udi_enumerate_ack(cb, UDI_ENUMERATE_REMOVED, 0);
			return;
		}
	}
	for (i = 0; i < USBD_MAX_KIDS; i++) {
		usbd_kid_t *k = &rd->kids[i];

		if (k->in_use && !k->gone && !k->reported) {
			rd->enum_new = NULL;
			k->reported = TRUE;
			DPRINTF(("usbd: enumerate: new child %d\n",
				 (int)k->child_ID));
			kid_attrs(rd, k, cb);
			udi_enumerate_ack(cb, UDI_ENUMERATE_OK,
					  USBD_OPS_CHILD);
			return;
		}
	}
}

static void
usbd_enumerate_req(udi_enumerate_cb_t *cb, udi_ubit8_t level)
{
	usbd_rdata_t *rd = UDI_GCB(cb)->context;
	int i;

	switch (level) {
	case UDI_ENUMERATE_START:
	case UDI_ENUMERATE_START_RESCAN:
		rd->enum_pos = 0;
		rd->enum_scan = TRUE;
		/* FALLTHROUGH */
	case UDI_ENUMERATE_NEXT:
		/*
		 * The env follows every OK (to NEW as well) with NEXT until
		 * DONE.  Within a START walk NEXT goes on with every child;
		 * after a NEW it reports only children not yet reported.
		 */
		for (i = rd->enum_scan ? rd->enum_pos : 0; i < USBD_MAX_KIDS;
		     i++) {
			usbd_kid_t *k = &rd->kids[i];

			if (k->in_use && !k->gone &&
			    (rd->enum_scan || !k->reported)) {
				rd->enum_pos = i + 1;
				k->reported = TRUE;
				DPRINTF(("usbd: enumerate: child %d (scan)\n",
					 (int)k->child_ID));
				kid_attrs(rd, k, cb);
				udi_enumerate_ack(cb, UDI_ENUMERATE_OK,
						  USBD_OPS_CHILD);
				return;
			}
		}
		rd->enum_scan = FALSE;
		udi_enumerate_ack(cb, UDI_ENUMERATE_DONE, 0);
		return;
	case UDI_ENUMERATE_NEW:
		if (rd->enum_new != NULL || rd->unbind_mgmt != NULL) {
			udi_enumerate_ack(cb, UDI_ENUMERATE_FAILED, 0);
			return;
		}
		rd->enum_new = cb;
		enum_notify(rd);
		return;
	case UDI_ENUMERATE_RELEASE:
		DPRINTF(("usbd: enumerate: release child %d\n",
			 (int)cb->child_ID));
		for (i = 0; i < USBD_MAX_KIDS; i++)
			if (rd->kids[i].in_use && !rd->kids[i].released &&
			    rd->kids[i].child_ID == cb->child_ID) {
				rd->kids[i].released = TRUE;
				/*
				 * A class driver still bound (its unbind
				 * may run after the RELEASE) waits for the
				 * transfers it has out: they complete to it
				 * as NO_DEVICE (kid_of no longer matches
				 * its channel once the slot is freed).
				 * Only an unbound kid's are orphaned.
				 */
				if (rd->kids[i].chan == NULL)
					kid_forget_xfers(rd, i);
				kid_try_free(rd, &rd->kids[i]);
			}
		udi_enumerate_ack(cb, UDI_ENUMERATE_RELEASED, 0);
		return;
	default:
		udi_enumerate_ack(cb, UDI_ENUMERATE_FAILED, 0);
		return;
	}
}

/* ---- udi_usbdi provider ops (child channels) ----------------------------- */

static usbd_kid_t *
kid_of(usbd_rdata_t *rd, usbd_chan_t *ch)
{
	if (ch->kid < 0 || ch->kid >= USBD_MAX_KIDS ||
	    !rd->kids[ch->kid].in_use || rd->kids[ch->kid].chan != ch)
		return NULL;
	return &rd->kids[ch->kid];
}

/*
 * The class driver is gone from kid k.  Its DETACHED event cb lives on
 * our end of that bind channel, which the env closes and frees with the
 * child's region: drop it now (a later bind allocates a new one on the
 * new channel).
 */
static void
kid_unbound(usbd_kid_t *k)
{
	k->chan = NULL;
	if (k->ev_cb != NULL) {
		udi_cb_free(UDI_GCB(k->ev_cb));
		k->ev_cb = NULL;
	}
}

static void
usbd_child_channel_event_ind(udi_channel_event_cb_t *cb)
{
	usbd_chan_t *ch = UDI_GCB(cb)->context;
	usbd_rdata_t *rd = ch->rd;
	usbd_kid_t *k;

	if (cb->event == UDI_CHANNEL_CLOSED && (k = kid_of(rd, ch)) != NULL) {
		k->unbind_cb = NULL;	/* its cb goes with the channel */
		claims_release(rd, k);
		kid_unbound(k);
		if (k->released) {
			kid_forget_xfers(rd, (int)(k - rd->kids));
			kid_try_free(rd, k);
		}
	}
	udi_channel_event_complete(cb, UDI_OK);
}

static void bind_ev_got(udi_cb_t *gcb, udi_cb_t *new_cb);
static void bind_desc_done(udi_cb_t *gcb, udi_buf_t *buf);
static void bind_ctl_got(udi_cb_t *gcb, udi_cb_t *new_cb);
static void bind_ep_got(udi_cb_t *gcb, udi_cb_t *new_cb);

static void
bind_dd_done(udi_cb_t *gcb, udi_buf_t *buf)
{
	usbd_chan_t *ch = gcb->context;
	usbd_rdata_t *rd = ch->rd;
	usbd_dev_t *d = &rd->devs[rd->kids[ch->kid].dev];

	udi_buf_write(bind_desc_done, gcb, d->cfg, d->cfg_len, buf, 18, 0,
		      UDI_NULL_BUF_PATH);
}

static void
bind_desc_done(udi_cb_t *gcb, udi_buf_t *buf)
{
	udi_usbdi_bind_cb_t *cb = UDI_MCB(gcb, udi_usbdi_bind_cb_t);
	usbd_chan_t *ch = gcb->context;
	usbd_rdata_t *rd = ch->rd;
	usbd_kid_t *k = &rd->kids[ch->kid];

	cb->desc_buf = buf;
	if (k->ev_cb == NULL) {
		udi_cb_alloc(bind_ev_got, gcb, USBD_CB_DI_EVENT, gcb->channel);
		return;
	}
	bind_ev_got(gcb, NULL);
}

static void
bind_ev_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	usbd_chan_t *ch = gcb->context;
	usbd_kid_t *k = &ch->rd->kids[ch->kid];

	if (new_cb != NULL)
		k->ev_cb = UDI_MCB(new_cb, udi_usbdi_event_cb_t);
	if (k->ep_cb == NULL) {
		udi_cb_alloc(bind_ep_got, gcb, USBD_CB_HC_EP, ch->rd->hc_chan);
		return;
	}
	bind_ep_got(gcb, NULL);
}

static void
bind_ep_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	usbd_chan_t *ch = gcb->context;
	usbd_rdata_t *rd = ch->rd;
	usbd_kid_t *k = &rd->kids[ch->kid];

	if (new_cb != NULL) {
		k->ep_cb = UDI_MCB(new_cb, udi_usbhc_ep_cb_t);
		/* this cb lives on the HC channel; route its acks back */
		new_cb->context = rd;
	}
	if (k->ctl_cb == NULL) {
		udi_cb_alloc(bind_ctl_got, gcb, USBD_CB_HC_XFER,
			     rd->hc_chan);
		return;
	}
	bind_ctl_got(gcb, NULL);
}

static void
bind_ctl_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	udi_usbdi_bind_cb_t *cb = UDI_MCB(gcb, udi_usbdi_bind_cb_t);
	usbd_chan_t *ch = gcb->context;
	usbd_rdata_t *rd = ch->rd;
	usbd_kid_t *k = &rd->kids[ch->kid];
	usbd_dev_t *d = &rd->devs[k->dev];

	if (new_cb != NULL) {
		k->ctl_cb = UDI_MCB(new_cb, udi_usbhc_xfer_cb_t);
		k->ctl_cb->data_buf = NULL;
		new_cb->context = rd;
	}
	cb->meta_version = UDI_USBDI_VERSION_CURRENT;
	cb->max_req = 0;	/* USBD_QUEUE + USBD_POOL, shared by all children */
	cb->n_ind = 1;
	cb->instance_flags = UDI_X_INST_REMOVABLE;
	cb->speed = d->speed;
	cb->intfc_num = k->intfc;
	cb->alt_setting = k->alt;
	cb->address = d->addr;
	cb->max_xfer = rd->max_xfer;
	cb->max_ctrl = rd->max_ctrl;
	cb->max_isoc_pkts = rd->max_isoc_pkts;
	cb->reserved = 0;
	k->bind_cb = NULL;
	udi_usbdi_bind_ack(cb, UDI_OK);
}

static void
usbd_di_bind_req(udi_usbdi_bind_cb_t *cb)
{
	usbd_chan_t *ch = UDI_GCB(cb)->context;
	usbd_rdata_t *rd = ch->rd;
	usbd_kid_t *k = NULL;
	usbd_dev_t *d;
	int i;

	for (i = 0; i < USBD_MAX_KIDS; i++)
		if (rd->kids[i].in_use && rd->kids[i].child_ID == ch->child_ID)
			k = &rd->kids[i];
	if (cb->meta_version != UDI_USBDI_VERSION_CURRENT) {
		udi_debug_printf("usbd: udi_usbdi 0x%x client refused (0x%x)\n",
				 (unsigned)cb->meta_version,
				 (unsigned)UDI_USBDI_VERSION_CURRENT);
		cb->meta_version = UDI_USBDI_VERSION_CURRENT;
		cb->desc_buf = NULL;
		udi_usbdi_bind_ack(cb, UDI_STAT_ATTR_MISMATCH);
		return;
	}
	if (k == NULL || k->gone || k->chan != NULL || k->claimed) {
		cb->desc_buf = NULL;
		udi_usbdi_bind_ack(cb, UDI_STAT_CANNOT_BIND);
		return;
	}
	ch->kid = (int)(k - rd->kids);
	k->chan = ch;
	k->bind_cb = cb;
	d = &rd->devs[k->dev];
	/* desc_buf: the device descriptor (18) then the configuration */
	udi_buf_write(bind_dd_done, UDI_GCB(cb), d->dd, 18, NULL, 0, 0,
		      rd->buf_path);
}

/*
 * The child's unbind_ack waits until nothing of it is outstanding
 * (META_CATALOGUE.md 1.5): no interface or pipe request running and no
 * transfer at the HC.  Its pipes are closed (one at a time on ep_cb),
 * which aborts what the HC still holds for them; a control transfer on
 * the default pipe ends by its timeout.  Called again from the HC acks
 * (kids_detach_check, kid_ep_done).
 */
static void
kid_unbind_check(usbd_rdata_t *rd, usbd_kid_t *k)
{
	udi_usbdi_bind_cb_t *cb = k->unbind_cb;
	usbd_chan_t *ch;
	int i, ki = (int)(k - rd->kids);

	if (!k->in_use || cb == NULL || k->intfc_cb != NULL ||
	    k->pipe_cb != NULL || k->ub_closing)
		return;
	for (i = 0; i < USBD_MAX_PIPES; i++)
		if (k->pipes[i].in_use) {
			/* not in use from now: detach_step skips it */
			k->pipes[i].in_use = FALSE;
			k->ub_closing = TRUE;
			k->ep_cb->op = UDI_USBHC_EP_CLOSE;
			k->ep_cb->ep_handle = k->pipes[i].handle;
			udi_usbhc_ep_req(k->ep_cb);
			return;
		}
	for (i = 0; i < rd->n_pool; i++)
		if (rd->pool_owner[i] != NULL && rd->pool_kid[i] == ki)
			return;		/* hc_xfer_done, then here again */
	k->unbind_cb = NULL;
	ch = UDI_GCB(cb)->context;
	claims_release(rd, k);
	kid_unbound(k);
	ch->kid = -1;
	udi_usbdi_unbind_ack(cb);
	kid_detach_check(rd, k);	/* a gone kid: now REMOVED */
	if (k->in_use && k->released) {	/* RELEASEd while bound */
		kid_forget_xfers(rd, ki);
		kid_try_free(rd, k);
	}
}

static void
usbd_di_unbind_req(udi_usbdi_bind_cb_t *cb)
{
	usbd_chan_t *ch = UDI_GCB(cb)->context;
	usbd_rdata_t *rd = ch->rd;
	usbd_kid_t *k = kid_of(rd, ch);

	if (k == NULL || k->unbind_cb != NULL) {
		ch->kid = -1;
		udi_usbdi_unbind_ack(cb);
		return;
	}
	k->unbind_cb = cb;
	/* no indication after unbind_req: a pending DETACHED is dropped */
	if (k->ev_cb != NULL) {
		udi_cb_free(UDI_GCB(k->ev_cb));
		k->ev_cb = NULL;
	}
	kid_fail_queued(rd, ch->kid, UDI_USB_ABORTED, UDI_STAT_TERMINATED);
	kid_unbind_check(rd, k);
}

/*
 * Interface requests (udi_usbdi_intfc_cb_t), one at a time per child, as
 * phases driven by the HC ep acks (and the SET_INTERFACE control ack):
 *   OPEN        IP_OPEN (the endpoints of the current alt)
 *   CLOSE       IP_CLOSE
 *   SET_ALT     IP_CLOSE, IP_OPEN (of ip_alt: the HC reserves the
 *   SELECT_ALT  bandwidth before the device is told), IP_SETIF
 * Any failure while pipes of the new set are open goes through IP_UNDO
 * (close them all) before the ack carries ip_res.
 */

/*
 * The SuperSpeed endpoint companion descriptor right after the endpoint
 * descriptor at cfg offset o (USB 3.2 9.6.7), into ec; zeros if none.
 */
static void
ss_companion(const usbd_dev_t *d, udi_ubit16_t o, udi_ubit16_t end,
	     udi_usbhc_ep_cb_t *ec)
{
	const udi_ubit8_t *c;

	ec->ss_max_burst = ec->ss_attr = 0;
	ec->ss_bpi = 0;
	if (d->speed < UDI_USB_SPEED_SUPER)
		return;
	o = (udi_ubit16_t)(o + d->cfg[o]);
	if (o + 6 > end || d->cfg[o] < 6 || d->cfg[o + 1] != UDESC_SS_EP_COMP)
		return;
	c = d->cfg + o;
	ec->ss_max_burst = c[2] > 15 ? 15 : c[2];
	ec->ss_attr = c[3];
	ec->ss_bpi = le16(c + 4);
}

/* isochronous payload of an endpoint descriptor: bytes per interval */
static udi_ubit32_t
ep_payload(const udi_ubit8_t *e)
{
	udi_ubit16_t mps = le16(e + 4);

	return (udi_ubit32_t)(mps & 0x7ff) * (1 + ((mps >> 11) & 3));
}

/*
 * SELECT_ALT: the alternate setting of k's interface whose isochronous
 * endpoint gives the smallest payload >= bw; -1 if there is none.
 * *payload is that payload.
 */
static int
alt_for_bandwidth(usbd_dev_t *d, usbd_kid_t *k, udi_ubit32_t bw,
		  udi_ubit32_t *payload)
{
	const udi_ubit8_t *c = d->cfg;
	udi_ubit16_t o = 0, len = d->cfg_len;
	int cur = -1, best = -1;
	udi_ubit32_t best_p = 0, p;

	*payload = 0;
	if (bw == 0)
		return 0;
	while (o + 2 <= len && c[o] >= 2 && o + c[o] <= len) {
		if (c[o + 1] == UDESC_INTERFACE && c[o] >= 9)
			cur = c[o + 2] == k->intfc ? c[o + 3] : -1;
		else if (c[o + 1] == UDESC_ENDPOINT && c[o] >= 7 &&
			 cur >= 0 && (c[o + 3] & 3) == UDI_USB_EP_ISOC) {
			p = ep_payload(c + o);
			if (p >= bw && (best < 0 || p < best_p)) {
				best = cur;
				best_p = p;
			}
		}
		o = (udi_ubit16_t)(o + c[o]);
	}
	*payload = best_p;
	return best;
}

static void
intfc_ack(usbd_rdata_t *rd, usbd_kid_t *k, udi_ubit8_t result)
{
	udi_usbdi_intfc_cb_t *ic = k->intfc_cb;

	k->intfc_cb = NULL;
	ic->result = result;
	if (ic->op == UDI_USBDI_INTFC_SET_ALT ||
	    ic->op == UDI_USBDI_INTFC_SELECT_ALT)
		ic->alt_setting = rd->kids[k->ip_t].alt;
	DI_INTFC_ACK(ic);
}

/* open/close the interface's endpoints one at a time */
static void
kid_intfc_step(usbd_rdata_t *rd, usbd_kid_t *k)
{
	udi_usbdi_intfc_cb_t *ic = k->intfc_cb;
	usbd_dev_t *d = &rd->devs[k->dev];
	usbd_kid_t *t = &rd->kids[k->ip_t];	/* the interface */
	udi_usbhc_ep_cb_t *ec = k->ep_cb;
	udi_usbhc_xfer_cb_t *xc = k->ctl_cb;

	if (k->ip_phase == IP_CLOSE || k->ip_phase == IP_UNDO) {
		while (k->pipe_i < USBD_MAX_PIPES &&
		       (!k->pipes[k->pipe_i].in_use ||
			k->pipes[k->pipe_i].intfc != t->intfc))
			k->pipe_i++;
		if (k->pipe_i < USBD_MAX_PIPES) {
			ec->op = UDI_USBHC_EP_CLOSE;
			ec->ep_handle = k->pipes[k->pipe_i].handle;
			udi_usbhc_ep_req(ec);
			return;
		}
		if (k->ip_phase == IP_UNDO) {
			intfc_ack(rd, k, k->ip_res);
			return;
		}
		if (ic->op == UDI_USBDI_INTFC_CLOSE) {
			intfc_ack(rd, k, UDI_USB_OK);
			return;
		}
		if (k->gone) {
			intfc_ack(rd, k, UDI_USB_NO_DEVICE);
			return;
		}
		k->ip_phase = IP_OPEN;
		k->pipe_i = 0;
	}
	if (k->ip_phase == IP_OPEN) {
		udi_ubit16_t end, o;
		const udi_ubit8_t *id;
		int n = 0;

		if (k->gone || d->cfg == NULL) {
			k->ip_res = UDI_USB_NO_DEVICE;
			k->ip_phase = IP_UNDO;
			k->pipe_i = 0;
			kid_intfc_step(rd, k);
			return;
		}
		id = cfg_find_intfc(d->cfg, d->cfg_len, t->intfc, k->ip_alt,
				    &end);
		if (id == NULL) {
			intfc_ack(rd, k, UDI_USB_ERROR);
			return;
		}
		o = (udi_ubit16_t)((id - d->cfg) + id[0]);
		while (o + 2 <= end && d->cfg[o] >= 2) {
			const udi_ubit8_t *e = d->cfg + o;

			if (e[1] == UDESC_ENDPOINT && e[0] >= 7) {
				if (n == k->pipe_i) {
					if (n >= USBD_MAX_PIPES)
						break;
					ec->op = UDI_USBHC_EP_OPEN;
					ec->dev_addr = d->addr;
					ec->ep_addr = e[2];
					ec->ep_type = (udi_ubit8_t)(e[3] & 3);
					ec->speed = d->speed;
					ec->interval = e[6];
					/* isoc: keep the extra transactions */
					ec->max_packet = (udi_ubit16_t)
						(le16(e + 4) &
						 (ec->ep_type == UDI_USB_EP_ISOC
						  ? 0x1fff : 0x7ff));
					(void)dev_tt(rd, d, ec);
					dev_route(rd, d, ec);
					ss_companion(d, o, end, ec);
					ec->ep_handle = new_eph(rd);
					udi_usbhc_ep_req(ec);
					return;
				}
				n++;
			}
			o = (udi_ubit16_t)(o + d->cfg[o]);
		}
		if (ic->op == UDI_USBDI_INTFC_OPEN) {
			intfc_ack(rd, k, UDI_USB_OK);
			return;
		}
		/* USB 2.0 9.4.10 SET_INTERFACE, on the default pipe */
		k->ip_phase = IP_SETIF;
		xc->ep_handle = d->ep0;
		xc->flags = UDI_USBHC_XFER_SETUP;
		xc->result = UDI_USB_OK;
		setup_pkt(xc->setup, 0x01, UR_SET_INTERFACE, k->ip_alt,
			  t->intfc, 0);
		xc->data_buf = NULL;
		xc->length = 0;
		xc->actual = 0;
		xc->timeout_ms = 1000;
		udi_usbhc_xfer_req(xc);
		return;
	}
}

/* the SET_INTERFACE of a SET_ALT / SELECT_ALT answered */
static void
kid_setif_done(usbd_rdata_t *rd, usbd_kid_t *k)
{
	udi_usbhc_xfer_cb_t *xc = k->ctl_cb;
	usbd_kid_t *t = &rd->kids[k->ip_t];

	if (xc->result == UDI_USB_OK && !k->gone) {
		DPRINTF(("usbd: device %d interface %d: alt %d\n", k->dev,
			 (int)t->intfc, (int)k->ip_alt));
		t->alt = k->ip_alt;
		intfc_ack(rd, k, UDI_USB_OK);
		return;
	}
	udi_debug_printf("usbd: device %d interface %d: SET_INTERFACE %d "
			 "failed (usb result %d)\n", k->dev, (int)t->intfc,
			 (int)k->ip_alt, (int)xc->result);
	k->ip_res = k->gone ? UDI_USB_NO_DEVICE : xc->result;
	k->ip_phase = IP_UNDO;
	k->pipe_i = 0;
	kid_intfc_step(rd, k);
}

static void
kid_ep_done(usbd_rdata_t *rd, usbd_kid_t *k)
{
	udi_usbhc_ep_cb_t *ec = k->ep_cb;

	if (k->ub_closing) {		/* an unbind's close: next one */
		k->ub_closing = FALSE;
		kid_unbind_check(rd, k);
		return;
	}
	if (k->pipe_cb != NULL) {
		pipe_step(rd, k, TRUE);
		return;
	}
	if (k->intfc_cb == NULL)
		return;
	if (k->ip_phase == IP_OPEN) {
		int s;

		for (s = 0; s < USBD_MAX_PIPES; s++)
			if (!k->pipes[s].in_use)
				break;
		if (k->ep_st == UDI_OK && s < USBD_MAX_PIPES) {
			k->pipes[s].in_use = TRUE;
			k->pipes[s].ep_addr = ec->ep_addr;
			k->pipes[s].type = ec->ep_type;
			k->pipes[s].intfc = rd->kids[k->ip_t].intfc;
			k->pipes[s].handle = ec->ep_handle;
		} else if (k->ep_st == UDI_OK) {
			/* no slot (claimed interfaces share the 8): close
			   it again and undo */
			udi_debug_printf("usbd: device %d: more than %d "
					 "pipes\n", k->dev, USBD_MAX_PIPES);
			k->ip_res = UDI_USB_NO_RESOURCES;
			k->ip_phase = IP_UNDO;
			k->pipe_i = 0;
			k->ip_stray = TRUE;
			ec->op = UDI_USBHC_EP_CLOSE;
			udi_usbhc_ep_req(ec);
			return;
		} else if (k->ep_st != UDI_OK) {
			udi_debug_printf("usbd: device %d: endpoint 0x%x "
					 "not opened (status %d)\n", k->dev,
					 (int)ec->ep_addr, (int)k->ep_st);
			k->ip_res = UDI_USB_NO_RESOURCES;
			k->ip_phase = IP_UNDO;
			k->pipe_i = 0;
			kid_intfc_step(rd, k);
			return;
		}
	} else if (k->ip_stray) {
		k->ip_stray = FALSE;	/* the slotless pipe is closed */
		kid_intfc_step(rd, k);
		return;
	} else
		k->pipes[k->pipe_i].in_use = FALSE;
	k->pipe_i++;
	kid_intfc_step(rd, k);
}

/*
 * The kid an interface request is for: k itself, or (F_OTHER) the
 * interface intfc_num of the same device that k claimed; NULL if none.
 */
static usbd_kid_t *
intfc_target(usbd_rdata_t *rd, usbd_kid_t *k, udi_usbdi_intfc_cb_t *cb)
{
	int i;

	if (!(cb->flags & UDI_USBDI_INTFC_F_OTHER))
		return k;
	for (i = 0; i < USBD_MAX_KIDS; i++)
		if (rd->kids[i].in_use && rd->kids[i].dev == k->dev &&
		    rd->kids[i].intfc == cb->intfc_num &&
		    rd->kids[i].claimed &&
		    rd->kids[i].claimer == (int)(k - rd->kids))
			return &rd->kids[i];
	return NULL;
}

/*
 * INTFC_CLAIM: another interface of the same
 * device, no driver bound to it and not claimed, becomes k's.
 */
static udi_ubit8_t
intfc_claim(usbd_rdata_t *rd, usbd_kid_t *k, udi_ubit8_t num)
{
	int i;

	for (i = 0; i < USBD_MAX_KIDS; i++) {
		usbd_kid_t *t = &rd->kids[i];

		if (!t->in_use || t->dev != k->dev || t->intfc != num ||
		    t->gone)
			continue;
		if (t == k || t->chan != NULL || t->bind_cb != NULL ||
		    (t->claimed && t->claimer != (int)(k - rd->kids))) {
			udi_debug_printf("usbd: device %d: interface %d "
					 "cannot be claimed (%s)\n", k->dev,
					 (int)num, t == k ? "own" :
					 t->claimed ? "claimed" : "bound");
			return UDI_USB_ERROR;
		}
		t->claimed = TRUE;
		t->claimer = (int)(k - rd->kids);
		DPRINTF(("usbd: device %d: interface %d claimed with %d\n",
			 k->dev, (int)num, (int)k->intfc));
		return UDI_USB_OK;
	}
	return UDI_USB_ERROR;
}

/* k's class driver is gone: the interfaces it claimed are free again */
static void
claims_release(usbd_rdata_t *rd, usbd_kid_t *k)
{
	int i;

	for (i = 0; i < USBD_MAX_KIDS; i++)
		if (rd->kids[i].in_use && rd->kids[i].claimed &&
		    rd->kids[i].claimer == (int)(k - rd->kids)) {
			rd->kids[i].claimed = FALSE;
			rd->kids[i].claimer = 0;
		}
}

static void
usbd_di_intfc_req(udi_usbdi_intfc_cb_t *cb)
{
	usbd_chan_t *ch = UDI_GCB(cb)->context;
	usbd_rdata_t *rd = ch->rd;
	usbd_kid_t *k = kid_of(rd, ch);
	usbd_kid_t *t;
	udi_ubit32_t payload = 0;
	int alt;

	if (k != NULL && k->unbind_cb != NULL) {	/* after unbind_req */
		cb->result = UDI_USB_ABORTED;
		udi_usbdi_intfc_ack(cb, UDI_STAT_TERMINATED);
		return;
	}
	if (k == NULL || (k->gone && cb->op != UDI_USBDI_INTFC_CLOSE)) {
		cb->result = UDI_USB_NO_DEVICE;
		DI_INTFC_ACK(cb);
		return;
	}
	if (cb->op > UDI_USBDI_INTFC_CLAIM ||
	    k->intfc_cb != NULL || k->pipe_cb != NULL) {
		cb->result = UDI_USB_ERROR;
		udi_usbdi_intfc_ack(cb, cb->op > UDI_USBDI_INTFC_CLAIM ?
				    UDI_STAT_NOT_SUPPORTED : UDI_STAT_BUSY);
		return;
	}
	if (cb->op == UDI_USBDI_INTFC_CLAIM) {
		cb->result = intfc_claim(rd, k, cb->intfc_num);
		DI_INTFC_ACK(cb);
		return;
	}
	if ((t = intfc_target(rd, k, cb)) == NULL) {
		cb->result = UDI_USB_ERROR;	/* not claimed by k */
		udi_usbdi_intfc_ack(cb, UDI_STAT_NOT_UNDERSTOOD);
		return;
	}
	k->ip_t = (int)(t - rd->kids);
	k->ip_alt = t->alt;
	k->ip_res = UDI_USB_OK;
	k->ip_stray = FALSE;
	switch (cb->op) {
	case UDI_USBDI_INTFC_OPEN: {
		int i;

		for (i = 0; i < USBD_MAX_PIPES; i++)
			if (k->pipes[i].in_use &&
			    k->pipes[i].intfc == t->intfc) {
				cb->result = UDI_USB_ERROR;	/* open twice */
				DI_INTFC_ACK(cb);
				return;
			}
		k->ip_phase = IP_OPEN;
		break;
	}
	case UDI_USBDI_INTFC_CLOSE:
		k->ip_phase = IP_CLOSE;
		break;
	case UDI_USBDI_INTFC_SELECT_ALT:
		alt = alt_for_bandwidth(&rd->devs[k->dev], t, cb->bandwidth,
					&payload);
		if (alt < 0) {
			cb->result = UDI_USB_NO_RESOURCES;
			cb->alt_setting = t->alt;
			cb->bandwidth = 0;
			DI_INTFC_ACK(cb);
			return;
		}
		cb->bandwidth = payload;
		k->ip_alt = (udi_ubit8_t)alt;
		k->ip_phase = IP_CLOSE;
		break;
	default:	/* SET_ALT */
		{
			udi_ubit16_t end;

			if (cfg_find_intfc(rd->devs[k->dev].cfg,
					   rd->devs[k->dev].cfg_len, t->intfc,
					   cb->alt_setting, &end) == NULL) {
				cb->result = UDI_USB_ERROR;	/* no such alt */
				udi_usbdi_intfc_ack(cb,
						    UDI_STAT_NOT_UNDERSTOOD);
				return;
			}
		}
		k->ip_alt = cb->alt_setting;
		k->ip_phase = IP_CLOSE;
		break;
	}
	k->intfc_cb = cb;
	k->pipe_i = 0;
	kid_intfc_step(rd, k);
}

/* queue a child transfer on a pool cb */
static udi_boolean_t
pool_start(usbd_rdata_t *rd, udi_usbdi_xfer_cb_t *xc)
{
	usbd_chan_t *ch = UDI_GCB(xc)->context;
	usbd_kid_t *k = kid_of(rd, ch);
	udi_usbhc_xfer_cb_t *hc;
	udi_ubit32_t handle = 0;
	int i;

	if (k != NULL && k->unbind_cb != NULL) {	/* after unbind_req */
		xc->result = UDI_USB_ABORTED;
		xc->actual = 0;
		udi_usbdi_xfer_ack(xc, UDI_STAT_TERMINATED);
		return TRUE;
	}
	if (k == NULL || k->gone) {
		xc->result = UDI_USB_NO_DEVICE;
		xc->actual = 0;
		DI_XFER_ACK(xc);
		return TRUE;
	}
	if (xc->ep_addr == 0)
		handle = rd->devs[k->dev].ep0;
	else
		for (i = 0; i < USBD_MAX_PIPES; i++)
			if (k->pipes[i].in_use &&
			    k->pipes[i].ep_addr == xc->ep_addr)
				handle = k->pipes[i].handle;
	if (handle == 0 || xc->length > (xc->ep_addr == 0 ? rd->max_ctrl :
					  rd->max_xfer) ||
	    xc->n_pkts > rd->max_isoc_pkts) {
		/* no such pipe, or above the bind ack's limits */
		xc->result = UDI_USB_ERROR;
		xc->actual = 0;
		udi_usbdi_xfer_ack(xc, UDI_STAT_NOT_UNDERSTOOD);
		return TRUE;
	}
	for (i = 0; i < rd->n_pool; i++)
		if (rd->pool_owner[i] == NULL && !rd->pool_orphan[i])
			break;
	if (i == rd->n_pool)
		return FALSE;
	hc = rd->pool[i];
	rd->pool_owner[i] = xc;
	rd->pool_kid[i] = (int)(k - rd->kids);
	hc->ep_handle = handle;
	hc->flags = 0;
	if ((xc->flags & UDI_USBDI_XFER_IN) ||
	    (xc->ep_addr != 0 && (xc->ep_addr & 0x80)))
		hc->flags |= UDI_USBHC_XFER_IN;	/* X2: says which way
						   data_buf travels */
	if (xc->flags & UDI_USBDI_XFER_SETUP)
		hc->flags |= UDI_USBHC_XFER_SETUP;
	if (xc->flags & UDI_USBDI_XFER_SHORT_OK)
		hc->flags |= UDI_USBHC_XFER_SHORT_OK;
	if (xc->flags & UDI_USBDI_XFER_ASAP)
		hc->flags |= UDI_USBHC_XFER_ASAP;
	hc->result = UDI_USB_OK;
	udi_memcpy(hc->setup, xc->setup, 8);
	hc->data_buf = xc->data_buf;
	xc->data_buf = NULL;
	hc->length = xc->length;
	hc->actual = 0;
	hc->timeout_ms = xc->timeout_ms;
	hc->pkt_buf = xc->pkt_buf;	/* isochronous only, else NULL */
	xc->pkt_buf = NULL;
	hc->frame = xc->frame;
	hc->n_pkts = xc->n_pkts;
	udi_usbhc_xfer_req(hc);
	return TRUE;
}

static void
pool_kick(usbd_rdata_t *rd)
{
	while (rd->q_len > 0) {
		if (!pool_start(rd, rd->queue[rd->q_head]))
			return;
		rd->q_head = (rd->q_head + 1) % USBD_QUEUE;
		rd->q_len--;
	}
}

static void
usbd_di_xfer_req(udi_usbdi_xfer_cb_t *cb)
{
	usbd_chan_t *ch = UDI_GCB(cb)->context;
	usbd_rdata_t *rd = ch->rd;

	if (rd->q_len == 0 && pool_start(rd, cb))
		return;
	if (rd->q_len == USBD_QUEUE) {
		cb->result = UDI_USB_NO_RESOURCES;
		cb->actual = 0;
		DI_XFER_ACK(cb);
		return;
	}
	{
		usbd_kid_t *k = kid_of(rd, ch);

		rd->queue_kid[(rd->q_head + rd->q_len) % USBD_QUEUE] =
			k != NULL ? (int)(k - rd->kids) : -1;
	}
	rd->queue[(rd->q_head + rd->q_len) % USBD_QUEUE] = cb;
	rd->q_len++;
}

/*
 * After an abort or a halt of a bulk or control pipe of a LS/FS device
 * behind a high-speed hub, the hub's TT may still hold the endpoint's
 * split transaction (USB 2.0 11.17.5): CLEAR_TT_BUFFER (11.24.2.3) on
 * the hub's default pipe drops it, so the next transfer does not get a
 * stale result.  Returns 1 if the request went out (on k->ctl_cb).
 */
static int
pipe_clear_tt(usbd_rdata_t *rd, usbd_kid_t *k, udi_ubit8_t ep_addr,
	      udi_ubit8_t type)
{
	usbd_dev_t *d = &rd->devs[k->dev];
	udi_usbhc_xfer_cb_t *xc = k->ctl_cb;
	udi_usbhc_ep_cb_t tt;
	int h;

	if (type != UDI_USB_EP_BULK && type != UDI_USB_EP_CONTROL)
		return 0;		/* periodic: nothing held over */
	h = dev_tt(rd, d, &tt);
	if (h < 0 || !rd->devs[h].in_use || rd->devs[h].dying ||
	    rd->devs[h].ep0 == 0)
		return 0;
	xc->ep_handle = rd->devs[h].ep0;
	xc->flags = UDI_USBHC_XFER_SETUP;
	xc->result = UDI_USB_OK;
	setup_pkt(xc->setup, 0x23, UR_CLEAR_TT_BUFFER,
		  (udi_ubit16_t)((ep_addr & 0x0F) | ((d->addr & 0x7F) << 4) |
				 ((udi_ubit16_t)type << 11) |
				 ((ep_addr & 0x80) ? 0x8000 : 0)),
		  (udi_ubit16_t)((tt.tt_flags & UDI_USBHC_TT_MULTI) ?
				 tt.tt_port : 1), 0);
	xc->data_buf = NULL;
	xc->length = 0;
	xc->actual = 0;
	xc->timeout_ms = 1000;
	udi_usbhc_xfer_req(xc);
	return 1;
}

/*
 * pipe_req: ABORT -> HC EP_ABORT.  CLEAR_HALT -> CLEAR_FEATURE(ENDPOINT_
 * HALT) to the device on its default pipe, then HC EP_RESET (USB
 * 2.0 9.4.5: a cleared endpoint restarts at DATA0).  Either one ends
 * with a CLEAR_TT_BUFFER to the hub for a bulk pipe behind a TT.
 * `done` is TRUE when called from an ack of the step in progress.
 */
static void
pipe_step(usbd_rdata_t *rd, usbd_kid_t *k, udi_boolean_t done)
{
	udi_usbdi_pipe_cb_t *pc = k->pipe_cb;
	udi_usbhc_ep_cb_t *ec = k->ep_cb;
	udi_usbhc_xfer_cb_t *xc = k->ctl_cb;
	udi_ubit32_t handle = 0;
	udi_ubit8_t type = UDI_USB_EP_CONTROL;
	int i;

	for (i = 0; i < USBD_MAX_PIPES; i++)
		if (k->pipes[i].in_use && k->pipes[i].ep_addr == pc->ep_addr) {
			handle = k->pipes[i].handle;
			type = k->pipes[i].type;
		}
#ifdef USBD_TRACE_PIPES	/* per request: floods a log ring on metal */
	DPRINTF(("usbd: pipe op %d ep 0x%x %s stage %d handle %x gone %d "
		 "xfer result %d\n", (int)pc->op, (int)pc->ep_addr,
		 done ? "done" : "start", k->pipe_stage, (unsigned)handle,
		 (int)k->gone, (int)xc->result));
#else
	if (done && k->pipe_stage == 2) {
		/* CLEAR_TT_BUFFER: logged, never fails the pipe request */
		if (xc->result != UDI_USB_OK)
			udi_debug_printf("usbd: device %d: CLEAR_TT_BUFFER for "
					 "ep 0x%x failed (usb result %d)\n",
					 (int)k->dev, (int)pc->ep_addr,
					 (int)xc->result);
		xc->result = UDI_USB_OK;
		k->pipe_cb = NULL;
		pc->result = k->pipe_res;
		DI_PIPE_ACK(pc);
		return;
	}
	if (done && xc->result != UDI_USB_OK && (k->n_pipe_fail < 4 ||
						  (k->n_pipe_fail & 63) == 0))
		udi_debug_printf("usbd: device %d: pipe op %d ep 0x%x failed "
				 "(usb result %d, #%u)\n", (int)k->dev,
				 (int)pc->op, (int)pc->ep_addr,
				 (int)xc->result, k->n_pipe_fail + 1);
	if (done && xc->result != UDI_USB_OK)
		k->n_pipe_fail++;
#endif
	if (!done) {
		if (handle == 0 || k->gone) {
			k->pipe_cb = NULL;
			pc->result = k->gone ? UDI_USB_NO_DEVICE :
				UDI_USB_ERROR;
			DI_PIPE_ACK(pc);
			return;
		}
		if (pc->op == UDI_USBDI_PIPE_CLEAR_HALT) {
			k->pipe_stage = 0;
			xc->ep_handle = rd->devs[k->dev].ep0;
			xc->flags = UDI_USBHC_XFER_SETUP;
			xc->result = UDI_USB_OK;
			setup_pkt(xc->setup, 0x02, UR_CLEAR_FEATURE,
				  UF_ENDPOINT_HALT, pc->ep_addr, 0);
			xc->data_buf = NULL;
			xc->length = 0;
			xc->actual = 0;
			xc->timeout_ms = 1000;
			udi_usbhc_xfer_req(xc);
			return;
		}
		k->pipe_stage = 1;
		ec->op = UDI_USBHC_EP_ABORT;
		ec->ep_handle = handle;
		udi_usbhc_ep_req(ec);
		return;
	}
	if (k->pipe_stage == 0) {
		if (xc->result != UDI_USB_OK) {
			k->pipe_cb = NULL;
			pc->result = xc->result;
			DI_PIPE_ACK(pc);
			return;
		}
		k->pipe_stage = 1;
		ec->op = UDI_USBHC_EP_RESET;
		ec->ep_handle = handle;
		udi_usbhc_ep_req(ec);
		return;
	}
	k->pipe_res = k->ep_st == UDI_OK ? UDI_USB_OK : UDI_USB_ERROR;
	if (!k->gone && pipe_clear_tt(rd, k, pc->ep_addr, type)) {
		k->pipe_stage = 2;
		return;
	}
	k->pipe_cb = NULL;
	pc->result = k->pipe_res;
	DI_PIPE_ACK(pc);
}

static void
usbd_di_pipe_req(udi_usbdi_pipe_cb_t *cb)
{
	usbd_chan_t *ch = UDI_GCB(cb)->context;
	usbd_rdata_t *rd = ch->rd;
	usbd_kid_t *k = kid_of(rd, ch);

	if (k != NULL && k->unbind_cb != NULL) {	/* after unbind_req */
		cb->result = UDI_USB_ABORTED;
		udi_usbdi_pipe_ack(cb, UDI_STAT_TERMINATED);
		return;
	}
	if (k == NULL || k->gone) {
		cb->result = UDI_USB_NO_DEVICE;
		DI_PIPE_ACK(cb);
		return;
	}
	if (cb->op != UDI_USBDI_PIPE_ABORT &&
	    cb->op != UDI_USBDI_PIPE_CLEAR_HALT) {
		/* RESET_DEVICE is not implemented yet; unknown ops */
		cb->result = UDI_USB_ERROR;
		udi_usbdi_pipe_ack(cb, UDI_STAT_NOT_SUPPORTED);
		return;
	}
	if (k->pipe_cb != NULL || k->intfc_cb != NULL) {
		cb->result = UDI_USB_ERROR;
		udi_usbdi_pipe_ack(cb, UDI_STAT_BUSY);
		return;
	}
	k->pipe_cb = cb;
	pipe_step(rd, k, FALSE);
}

static void
usbd_di_event_res(udi_usbdi_event_cb_t *cb)
{
	usbd_chan_t *ch = UDI_GCB(cb)->context;
	usbd_rdata_t *rd = ch->rd;
	int i;

	for (i = 0; i < USBD_MAX_KIDS; i++)
		if (rd->kids[i].in_use && rd->kids[i].chan == ch &&
		    rd->kids[i].ev_cb == NULL) {
			rd->kids[i].ev_cb = cb;
			return;
		}
	udi_cb_free(UDI_GCB(cb));
}

/* ---- management -------------------------------------------------------- */

static void
usbd_usage_ind(udi_usage_cb_t *cb, udi_ubit8_t level)
{
	(void)level;
	udi_usage_res(cb);
}

static void
usbd_devmgmt_req(udi_mgmt_cb_t *cb, udi_ubit8_t op, udi_ubit8_t parent_id)
{
	usbd_rdata_t *rd = UDI_GCB(cb)->context;

	(void)parent_id;
	if (op == UDI_DMGMT_PREPARE_TO_SUSPEND || op == UDI_DMGMT_SUSPEND) {
		/* udi_usbdi/udi_usbhc 0.91 "Power": no USB suspend yet */
		udi_devmgmt_ack(cb, 0, UDI_STAT_NOT_SUPPORTED);
		return;
	}
	if (op == UDI_DMGMT_UNBIND && rd->bind_cb != NULL &&
	    rd->unbind_mgmt == NULL) {
		rd->unbind_mgmt = cb;
		if (rd->enum_new != NULL) {
			udi_enumerate_cb_t *e = rd->enum_new;

			rd->enum_new = NULL;
			udi_enumerate_ack(e, UDI_ENUMERATE_FAILED, 0);
		}
		if (rd->e_step == E_IDLE)
			(void)engine_stopped(rd);
		return;			/* else the engine's next ack */
	}
	udi_devmgmt_ack(cb, 0, UDI_OK);
}

static void
usbd_final_cleanup_req(udi_mgmt_cb_t *cb)
{
	udi_final_cleanup_ack(cb);
}

static udi_mgmt_ops_t usbd_mgmt_ops = {
	usbd_usage_ind,
	usbd_enumerate_req,
	usbd_devmgmt_req,
	usbd_final_cleanup_req
};

static udi_usbhc_client_ops_t usbd_hc_ops = {
	usbd_hc_channel_event_ind,
	usbd_hc_bind_ack,
	usbd_hc_unbind_ack,
	usbd_hc_port_ack,
	usbd_hc_ep_ack,
	usbd_hc_xfer_ack,
	usbd_hc_event_ind
};

static udi_usbdi_provider_ops_t usbd_di_ops = {
	usbd_child_channel_event_ind,
	usbd_di_bind_req,
	usbd_di_unbind_req,
	usbd_di_intfc_req,
	usbd_di_xfer_req,
	usbd_di_pipe_req,
	usbd_di_event_res
};

static udi_ubit8_t usbd_flags_8[8] = { 0 };

static udi_primary_init_t usbd_primary_init = {
	&usbd_mgmt_ops,
	usbd_flags_8,
	0,			/* mgmt scratch */
	USBD_N_ATTR,		/* enumeration attr list length */
	sizeof (usbd_rdata_t),
	0,			/* child data */
	0			/* per-parent paths */
};

static udi_ops_init_t usbd_ops_init_list[] = {
	{ USBD_OPS_HC, USBD_META_HC, UDI_USBHC_CLIENT_OPS_NUM, 0,
	  (udi_ops_vector_t *)&usbd_hc_ops, usbd_flags_8 },
	{ USBD_OPS_CHILD, USBD_META_DI, UDI_USBDI_PROVIDER_OPS_NUM,
	  sizeof (usbd_chan_t),
	  (udi_ops_vector_t *)&usbd_di_ops, usbd_flags_8 },
	{ 0 }
};

static udi_cb_init_t usbd_cb_init_list[] = {
	{ USBD_CB_HC_BIND, USBD_META_HC, UDI_USBHC_BIND_CB_NUM, 0, 0, NULL },
	{ USBD_CB_HC_PORT, USBD_META_HC, UDI_USBHC_PORT_CB_NUM, 0, 0, NULL },
	{ USBD_CB_HC_EP, USBD_META_HC, UDI_USBHC_EP_CB_NUM, 0, 0, NULL },
	{ USBD_CB_HC_XFER, USBD_META_HC, UDI_USBHC_XFER_CB_NUM, 0, 0, NULL },
	{ USBD_CB_DI_EVENT, USBD_META_DI, UDI_USBDI_EVENT_CB_NUM, 0, 0,
	  NULL },
	{ 0 }
};

static udi_gcb_init_t usbd_gcb_init_list[] = {
	{ USBD_CB_GCB, 0 },
	{ 0 }
};

udi_init_t udi_init_info = {
	&usbd_primary_init,
	NULL,
	usbd_ops_init_list,
	usbd_cb_init_list,
	usbd_gcb_init_list,
	NULL
};
