/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * The original as a wireless station. net80211 is not here: the script gives the
 * states, keys and complete 802.11 frames that it would have made, so both drivers
 * get the same. wlan.py describes the operations.
 */
#include <sys/param.h>
#include <net/if.h>
#include <net/if_media.h>
#include <net80211/ieee80211_var.h>
#include <dev/usb/usb.h>
#include <dev/usb/usbdi.h>
#include <dev/usb/usbdivar.h>
#include "usb.h"
#include "shim.h"

int atoi(const char *);
int snprintf(char *, size_t, const char *, ...);

/* ---- what the driver calls in net80211 ------------------------------------------- */

const struct ieee80211_rateset ieee80211_std_rateset_11a = { 8, { 12, 18, 24, 36, 48, 72, 96, 108 } };
const struct ieee80211_rateset ieee80211_std_rateset_11b = { 4, { 2, 4, 11, 22 } };
const struct ieee80211_rateset ieee80211_std_rateset_11g = { 12, { 2, 4, 11, 22, 12, 18, 24, 36, 48, 72, 96, 108 } };

static int set_state(struct ieee80211com *ic, enum ieee80211_state state, int arg)
{
	(void)arg;
	ic->ic_state = state;
	return 0;
}

static int send_mgmt(struct ieee80211com *ic, struct ieee80211_node *ni, int type, int arg, int arg2)
{
	(void)ic, (void)ni, (void)arg, (void)arg2;
	pc_log("UP management frame %x", type);
	return 0;
}

void ieee80211_ifattach(struct ifnet *ifp)
{
	struct ieee80211com *ic = (void *)ifp;

	memcpy(ifp->if_sadl, ic->ic_myaddr, 6);
	ifp->if_mtu = ETHERMTU;
	ic->ic_newstate = set_state;
	ic->ic_send_mgmt = send_mgmt;
	ic->ic_curmode = IEEE80211_MODE_11G;
	ic->ic_fixed_rate = -1;
	ic->ic_ibss_chan = &ic->ic_channels[1];
}

void ieee80211_ifdetach(struct ifnet *ifp) { (void)ifp; }
void ieee80211_media_init(struct ifnet *ifp, ifm_change_cb_t change, ifm_stat_cb_t status)
{
	(void)ifp, (void)change, (void)status;
}
int ieee80211_media_change(struct ifnet *ifp) { (void)ifp; return 0; }
void ieee80211_media_status(struct ifnet *ifp, struct ifmediareq *r) { (void)ifp, (void)r; }
int ieee80211_ioctl(struct ifnet *ifp, u_long command, caddr_t data)
{
	(void)ifp, (void)command, (void)data;
	return ENOTTY;
}
void ieee80211_next_scan(struct ifnet *ifp) { (void)ifp; }	/* the script tunes */
void ieee80211_watchdog(struct ifnet *ifp) { (void)ifp; }
void ieee80211_michael_mic_failure(struct ieee80211com *ic, u_int64_t tsc) { (void)ic, (void)tsc; }
void ieee80211_set_link_state(struct ieee80211com *ic, int state)
{
	if (ic->ic_if.if_link_state != state)
		pc_log("UP keys are set");
	ic->ic_if.if_link_state = state;
}

u_int ieee80211_ieee2mhz(u_int chan, u_int flags)
{
	return flags & IEEE80211_CHAN_5GHZ ? 5000 + 5 * chan : chan == 14 ? 2484 : 2407 + 5 * chan;
}
u_int ieee80211_chan2ieee(struct ieee80211com *ic, const struct ieee80211_channel *c)
{
	return (u_int)(c - ic->ic_channels);
}
u_int ieee80211_get_hdrlen(const struct ieee80211_frame *wh)
{
	return sizeof *wh + (ieee80211_has_addr4(wh) ? 6 : 0) + (ieee80211_has_qos(wh) ? 2 : 0) +
	       (ieee80211_has_htc(wh) ? 4 : 0);
}
enum ieee80211_edca_ac ieee80211_up_to_ac(struct ieee80211com *ic, int up)
{
	static const uint8_t ac[8] = { EDCA_AC_BE, EDCA_AC_BK, EDCA_AC_BK, EDCA_AC_BE, EDCA_AC_VI, EDCA_AC_VI,
				       EDCA_AC_VO, EDCA_AC_VO };

	(void)ic;
	return up < 8 ? ac[up] : EDCA_AC_BE;
}

struct ieee80211_node *ieee80211_find_rxnode(struct ieee80211com *ic, const struct ieee80211_frame *wh)
{
	(void)wh;
	return ieee80211_ref_node(ic->ic_bss);
}
void ieee80211_release_node(struct ieee80211com *ic, struct ieee80211_node *ni)
{
	(void)ic;
	KASSERT(ni->ni_refcnt > 1);		/* the script's own reference stays */
	ieee80211_node_decref(ni);
}

/* The script's data frames are encapsulated already. */
struct mbuf *ieee80211_encap(struct ifnet *ifp, struct mbuf *m, struct ieee80211_node **ni)
{
	*ni = ieee80211_ref_node(((struct ieee80211com *)ifp)->ic_bss);
	return m;
}

void ieee80211_inputm(struct ifnet *ifp, struct mbuf *m, struct ieee80211_node *ni, struct ieee80211_rxinfo *rxi,
		      struct mbuf_list *ml)
{
	(void)ifp, (void)ni, (void)ml;
	pc_log_bytes("UP rx", (uint8_t *)m->m_data, (size_t)m->m_len,
		     rxi->rxi_flags & IEEE80211_RXI_HWDEC ? " decrypted" : "");
	m_freem(m);
}
void if_input(struct ifnet *ifp, struct mbuf_list *l) { (void)ifp; KASSERT(!l->head); }
void if_link_state_change(struct ifnet *ifp) { (void)ifp; }

/* ---- the script's operations ----------------------------------------------------- */

static struct device *radio;
static struct ieee80211com *ic;

static void set_up(int up)
{
	struct ifnet *ifp = &ic->ic_if;

	ifp->if_flags = up ? ifp->if_flags | IFF_UP : ifp->if_flags & ~IFF_UP;
	ifp->if_ioctl(ifp, SIOCSIFFLAGS, NULL);
	if (up && !(ifp->if_flags & IFF_RUNNING))
		pc_log("UP the request failed");
}

/* if_slowtimo(): the watchdog of an interface counts seconds. */
static struct timeout second;
static void every_second(void *unused)
{
	(void)unused;
	if (ic && ic->ic_if.if_timer && !--ic->ic_if.if_timer)
		ic->ic_if.if_watchdog(&ic->ic_if);
	timeout_add_sec(&second, 1);
}

static void attach(void)
{
	static const struct ieee80211_rateset rates = { 12, { 0x82, 0x84, 0x8b, 0x96, 12, 18, 24, 36, 48, 72, 96, 108 } };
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
	radio = k_malloc(shim_driver.cf_attach->ca_devsize);
	strlcpy(radio->dv_xname, shim_driver.cf_driver->cd_name, sizeof radio->dv_xname);
	radio->dv_cfdata = &shim_driver;
	radio->dv_flags = DVF_ACTIVE;
	shim_driver.cf_attach->ca_attach(NULL, radio, &a);
	ic = shim_wlan(radio);
	if (!ic->ic_if.if_mtu) {
		pc_log("UP attach failed");
		ic = NULL;
		return;
	}
	pc_log_bytes("UP mac", ic->ic_myaddr, 6, "");
	ic->ic_bss = ieee80211_ref_node(ic->ic_node_alloc(ic));
	ic->ic_bss->ni_chan = ic->ic_ibss_chan;
	ic->ic_bss->ni_rates = rates;
	timeout_set(&second, every_second, NULL);
	timeout_add_sec(&second, 1);
}

static void detach(void)
{
	struct ieee80211_node *bss = ic ? ic->ic_bss : NULL;

	if (ic && ic->ic_if.if_flags & IFF_RUNNING)
		set_up(0);			/* if_detach() */
	timeout_del(&second);
	if (radio)
		config_detach(radio, 0);
	if (bss)
		k_free(bss);
	radio = NULL;
	ic = NULL;
}

/* join BSSID AID INTERVAL SHORT-SLOT SHORT-PREAMBLE */
static void join(char **word)
{
	struct ieee80211_node *ni = ic->ic_bss;

	pc_hex(word[1], ni->ni_bssid, 6);
	memcpy(ni->ni_macaddr, ni->ni_bssid, 6);
	ni->ni_associd = (u_int16_t)(atoi(word[2]) | 0xc000);
	ni->ni_intval = (u_int16_t)atoi(word[3]);
	ic->ic_flags &= ~(IEEE80211_F_SHSLOT | IEEE80211_F_SHPREAMBLE);
	ic->ic_flags |= (atoi(word[4]) ? IEEE80211_F_SHSLOT : 0) | (atoi(word[5]) ? IEEE80211_F_SHPREAMBLE : 0);
	ieee80211_new_state(ic, IEEE80211_S_AUTH, -1);
	ieee80211_new_state(ic, IEEE80211_S_ASSOC, -1);
	ieee80211_new_state(ic, IEEE80211_S_RUN, -1);
}

/* key pair|group ID BYTES: CCMP */
static void set_key(char **word)
{
	struct ieee80211_key k = { 0 };

	k.k_cipher = IEEE80211_CIPHER_CCMP;
	k.k_flags = word[1][0] == 'g' ? IEEE80211_KEY_GROUP : IEEE80211_KEY_TX;
	k.k_id = (u_int8_t)atoi(word[2]);
	k.k_len = pc_hex(word[3], k.k_key, 16);
	ic->ic_set_key(ic, ic->ic_bss, &k);
}

/* tx RATE FRAME: data goes out at this rate, unless it is 0 */
static void transmit(int rate, const char *text)
{
	static uint8_t frame[4096];
	struct ieee80211_node *ni = ic->ic_bss;
	struct mbuf *m = m_devget((char *)frame, (int)pc_hex(text, frame, sizeof frame), 0);
	int i;

	for (i = 0; i < ni->ni_rates.rs_nrates && rate; i++)
		if ((ni->ni_rates.rs_rates[i] & IEEE80211_RATE_VAL) == rate)
			ni->ni_txrate = i;
	if ((frame[0] & IEEE80211_FC0_TYPE_MASK) == IEEE80211_FC0_TYPE_DATA) {
		ml_enqueue(&ic->ic_if.if_snd.list, m);
	} else {
		m->m_pkthdr.ph_cookie = ieee80211_ref_node(ni);
		mq_enqueue(&ic->ic_mgtq, m);
	}
	ic->ic_if.if_start(&ic->ic_if);
}

static int operation(int n, char **word)
{
	if (!strcmp(word[0], "firmware") && n == 2) {
		shim_firmware_size = pc_hex(word[1], shim_firmware, sizeof shim_firmware);
		if (shim_firmware_size > 4096)
			shim_firmware_size = 4096;	/* its file has the part for USB only */
	} else if (!strcmp(word[0], "attach") && n == 1) {
		attach();
	} else if (!strcmp(word[0], "detach") && n == 1) {
		detach();
	} else if (!strcmp(word[0], "unplug") && n == 1) {
		pc_usb_gone = 1;
		shim_device.dying = 1;
		detach();
	} else if (!ic) {
		pc_log("UP no interface");
	} else if (!strcmp(word[0], "up") && n == 1) {
		set_up(1);
	} else if (!strcmp(word[0], "down") && n == 1) {
		set_up(0);
	} else if (!strcmp(word[0], "channel") && n == 2) {
		ic->ic_bss->ni_chan = &ic->ic_channels[atoi(word[1])];
		ieee80211_new_state(ic, IEEE80211_S_SCAN, -1);
	} else if (!strcmp(word[0], "join") && n == 6) {
		join(word);
	} else if (!strcmp(word[0], "key") && n == 4) {
		set_key(word);
	} else if (!strcmp(word[0], "tx") && n == 3) {
		transmit(atoi(word[1]), word[2]);
	} else {
		return 0;
	}
	return 1;
}

static void state(void)
{
	static uint64_t errors[2];

	if (!ic)
		return;
	if (ic->ic_if.if_ierrors != errors[0] || ic->ic_if.if_oerrors != errors[1])
		pc_log("UP errors %llu in %llu out", (unsigned long long)(ic->ic_if.if_ierrors - errors[0]),
		       (unsigned long long)(ic->ic_if.if_oerrors - errors[1]));
	errors[0] = ic->ic_if.if_ierrors;
	errors[1] = ic->ic_if.if_oerrors;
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
