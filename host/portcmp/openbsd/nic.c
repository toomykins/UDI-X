/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* The original as a network interface: what the script asks of it, and what it
 * tells its user. Here are also the parts of the kernel that only NICs use. */
#include <sys/param.h>
#include <net/if.h>
#include <dev/usb/usb.h>
#include <dev/usb/usbdi.h>
#include <dev/usb/usbdivar.h>
#include "usb.h"
#include "shim.h"

int atoi(const char *);
int snprintf(char *, size_t, const char *, ...);

/* ---- mbufs, queues ---------------------------------------------------------------- */

struct mbuf *m_devget(char *data, int n, int align)
{
	struct mbuf *m;

	if (n <= 0)			/* as m_devget(9) does it */
		return NULL;
	m = k_malloc(sizeof *m + (size_t)n);
	(void)align;
	m->m_data = (char *)(m + 1);
	memcpy(m->m_data, data, (size_t)n);
	m->m_len = m->m_pkthdr.len = n;
	return m;
}

void m_freem(struct mbuf *m) { k_free(m); }
void m_copydata(struct mbuf *m, int off, int n, void *to) { memcpy(to, m->m_data + off, (size_t)n); }

void ml_enqueue(struct mbuf_list *l, struct mbuf *m)
{
	m->m_nextpkt = NULL;
	if (l->tail)
		l->tail->m_nextpkt = m;
	else
		l->head = m;
	l->tail = m;
}

struct mbuf *ifq_deq_begin(struct ifqueue *q) { return q->list.head; }

void ifq_deq_commit(struct ifqueue *q, struct mbuf *m)
{
	q->list.head = m->m_nextpkt;
	if (!q->list.head)
		q->list.tail = NULL;
}

void ifq_restart(struct ifqueue *q)
{
	q->oactive = 0;
	q->ifp->if_start(q->ifp);
}

/* ---- the interface ------------------------------------------------------------------ */

void if_attach(struct ifnet *ifp) { ifp->if_snd.ifp = ifp; }
void ether_ifattach(struct ifnet *ifp) { ifp->if_mtu = ETHERMTU; }
void if_link_state_change(struct ifnet *ifp) { (void)ifp; }

void if_input(struct ifnet *ifp, struct mbuf_list *l)
{
	struct mbuf *m;
	char tag[16];

	while ((m = l->head)) {
		l->head = m->m_nextpkt;
		tag[0] = 0;
		if (m->m_flags & M_VLANTAG)
			snprintf(tag, sizeof tag, " vlan %04x", m->m_pkthdr.ether_vtag);
		pc_log_bytes("UP rx", (uint8_t *)m->m_data, (size_t)m->m_len, tag);
		ifp->if_ipackets++;
		m_freem(m);
	}
	l->tail = NULL;
}

char *ether_sprintf(u_char *a) { (void)a; return "-"; }

/* The CRC of IEEE 802.3, most significant bit first. */
uint32_t ether_crc32_be(const uint8_t *p, size_t n)
{
	uint32_t crc = 0xffffffff;
	int bit;

	for (; n--; p++)
		for (bit = 0; bit < 8; bit++)
			crc = crc << 1 ^ ((crc >> 31 ^ (uint32_t)(*p >> bit)) & 1 ? 0x04c11db7 : 0);
	return crc;
}

int ether_ioctl(struct ifnet *ifp, struct arpcom *ac, u_long command, caddr_t data)
{
	(void)ifp;
	(void)ac;
	(void)data;
	return command == SIOCADDMULTI ? ENETRESET : ENOTTY;
}

/* ---- the script's operations ----------------------------------------------------------- */

static struct device *nic;
static struct ifnet *ifp;

static void set_flags(int set, int clear)
{
	struct mbuf *m;

	ifp->if_flags = (ifp->if_flags | set) & ~clear;
	ifp->if_ioctl(ifp, SIOCSIFFLAGS, NULL);
	while (clear & IFF_UP && (m = ifq_deq_begin(&ifp->if_snd))) {	/* if_down() */
		ifq_deq_commit(&ifp->if_snd, m);
		m_freem(m);
	}
}

/* if_slowtimo(): the watchdog of an interface counts seconds. */
static struct timeout second;
static void every_second(void *unused)
{
	(void)unused;
	if (ifp && ifp->if_timer && !--ifp->if_timer)
		ifp->if_watchdog(ifp);
	timeout_add_sec(&second, 1);
}

static void attach(void)
{
	struct usb_attach_arg a = { 0 };

	shim_usb_start();
	a.device = &shim_device;
	a.iface = &shim_interface;
	a.configno = 1;
	a.vendor = pc_usb_device[8] | pc_usb_device[9] << 8;
	a.product = pc_usb_device[10] | pc_usb_device[11] << 8;
	if (!shim_driver.cf_attach->ca_match(NULL, NULL, &a)) {
		pc_log("UP no driver");
		return;
	}
	nic = k_malloc(shim_driver.cf_attach->ca_devsize);
	strlcpy(nic->dv_xname, shim_driver.cf_driver->cd_name, sizeof nic->dv_xname);
	nic->dv_cfdata = &shim_driver;
	nic->dv_flags = DVF_ACTIVE;
	shim_driver.cf_attach->ca_attach(NULL, nic, &a);
	ifp = shim_ifnet(nic);
	if (!ifp->if_mtu) {
		pc_log("UP attach failed");
		ifp = NULL;
		return;
	}
	set_flags(IFF_UP, 0);
	timeout_set(&second, every_second, NULL);
	timeout_add_sec(&second, 1);
}

static void detach(void)
{
	if (nic)
		config_detach(nic, 0);
	nic = NULL;
	ifp = NULL;
}

/* promisc 0|1, allmulti 0|1, multicast ADDRESS... */
static int filter(int n, char **word)
{
	struct arpcom *ac = (struct arpcom *)ifp;
	int i;

	if (!strcmp(word[0], "promisc")) {
		if (atoi(word[1]))
			set_flags(IFF_PROMISC, 0);
		else
			set_flags(0, IFF_PROMISC);
		return 1;
	}
	if (!strcmp(word[0], "allmulti")) {
		ac->ac_multirangecnt = atoi(word[1]);
	} else if (!strcmp(word[0], "multicast")) {
		ac->ac_multicnt = n - 1;
		for (i = 0; i < n - 1; i++)
			pc_hex(word[1 + i], ac->ac_multi[i].enm_addrlo, 6);
	} else {
		return 0;
	}
	ifp->if_ioctl(ifp, SIOCADDMULTI, NULL);
	return 1;
}

static int operation(int n, char **word)
{
	static uint8_t frame[65536];
	int i;

	if (!strcmp(word[0], "attach") && n == 1) {
		attach();
	} else if (!strcmp(word[0], "detach") && n == 1) {
		detach();
	} else if (!strcmp(word[0], "unplug") && n == 1) {
		pc_usb_gone = 1;
		shim_device.dying = 1;			/* the hub driver's doing */
		detach();
	} else if (!ifp) {
		pc_log("UP no interface");
	} else if (!strcmp(word[0], "up") && n == 1) {
		set_flags(IFF_UP, 0);
	} else if (!strcmp(word[0], "down") && n == 1) {
		set_flags(0, IFF_UP);
	} else if (!strcmp(word[0], "tx") && n >= 2) {
		for (i = 1; i < n; i++)
			ml_enqueue(&ifp->if_snd.list,
				   m_devget((char *)frame, (int)pc_hex(word[i], frame, sizeof frame), 0));
		if (!ifp->if_snd.oactive)
			ifp->if_start(ifp);
	} else {
		return filter(n, word);
	}
	return 1;
}

static void state(void)
{
	static int link = -1, known;
	static uint64_t errors[2];
	const uint8_t *mac;
	int now;

	if (!ifp)
		return;
	mac = ((struct arpcom *)ifp)->ac_enaddr;
	if (!known++) {
		pc_log("UP mac %02x%02x%02x%02x%02x%02x", mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
		/* What the stack may leave to the chip. The script's frames never ask for it. */
		if (ifp->if_capabilities & ~IFCAP_VLAN_MTU)
			pc_log("UP offloads %x", ifp->if_capabilities & ~IFCAP_VLAN_MTU);
	}
	now = ifp->if_link_state >= LINK_STATE_UP ? (int)(ifp->if_baudrate / 1000000) * 2 +
	      (ifp->if_link_state == LINK_STATE_FULL_DUPLEX) : 0;
	if (!(ifp->if_flags & IFF_UP))
		now = -1;		/* nobody asks */
	else if (now != link)
		pc_log("UP link %d %s", now / 2, !now ? "down" : now & 1 ? "full" : "half");
	link = now;
	if (ifp->if_ierrors != errors[0] || ifp->if_oerrors != errors[1])
		pc_log("UP errors %llu in %llu out", (unsigned long long)(ifp->if_ierrors - errors[0]),
		       (unsigned long long)(ifp->if_oerrors - errors[1]));
	errors[0] = ifp->if_ierrors;
	errors[1] = ifp->if_oerrors;
}

int main(int argc, char **argv)
{
	static const struct pc_side side = { operation, shim_run, state };

	if (argc != 3)
		pc_fatal("usage: %s SCRIPT LOG", argv[0]);
	pc_open(argv[1], argv[2]);
	pc_run(&side);
	return 0;
}
