/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * The kernel that an unmodified OpenBSD USB network driver sees. Every header
 * that it includes and that is not one of the downloaded originals is this file.
 * There is one thread and no interrupt: a callback runs from the main loop in
 * kernel.c, so spl*, mutexes and rwlocks have nothing to do.
 */
#ifndef PC_KERNEL_H
#define PC_KERNEL_H
#include <stdarg.h>
#include <stddef.h>
#include <stdint.h>
#include <sys/queue.h>

typedef uint8_t u_int8_t, u_char;
typedef uint16_t u_int16_t, u_short;
typedef uint32_t u_int32_t, u_int;
typedef uint64_t u_int64_t;
typedef unsigned long u_long;
typedef long ssize_t;
typedef char *caddr_t;
/* These only fill structures that rtl81x9reg.h declares and nobody here uses. */
typedef void *bus_dma_tag_t, *bus_dmamap_t, *bus_space_tag_t;
typedef unsigned long bus_addr_t, bus_size_t, bus_space_handle_t;
typedef struct { bus_addr_t ds_addr; } bus_dma_segment_t;
struct if_rxring { int unused; };
struct task { int unused; };
#define __aligned(n)		__attribute__((aligned(n)))

#define __packed		__attribute__((packed))
#define __unused		__attribute__((unused))
#define nitems(a)		(sizeof(a) / sizeof((a)[0]))
#define roundup(x, y)		((((x) + ((y) - 1)) / (y)) * (y))
#define howmany(x, y)		(((x) + ((y) - 1)) / (y))
#define NBBY			8
#define MIN(a, b)		((a) < (b) ? (a) : (b))
#define __predict_false(x)	(x)
#define __predict_true(x)	(x)
#define KASSERT(x)		((x) ? (void)0 : panic("KASSERT %s", #x))
/* As in the GENERIC kernel, but bpf(4) only copies frames. */
#define NBPFILTER		0
#define NVLAN			1
#define _KERNEL			1

/* libkern, printf */
void *memmove(void *, const void *, size_t);
void *memcpy(void *, const void *, size_t);
void *memset(void *, int, size_t);
int memcmp(const void *, const void *, size_t);
int strcmp(const char *, const char *);
size_t k_strlcpy(char *, const char *, size_t);
#define strlcpy			k_strlcpy
#define bcopy(from, to, n)	memcpy((to), (from), (n))
#define bzero(p, n)		memset((p), 0, (n))
#define bcmp			memcmp
void k_printf(const char *, ...);
#define printf			k_printf
void panic(const char *, ...) __attribute__((noreturn));
#define EIO 5
#define ENXIO 6
#define ENOMEM 12
#define EBUSY 16
#define EINVAL 22
#define ENOTTY 25
#define EAGAIN 35
#define ENOBUFS 55
#define ETIMEDOUT 60
#define E2BIG 7
#define EJUSTRETURN -2

/* memory */
void *k_malloc(size_t);
void k_free(void *);
#define malloc(n, type, flags)	k_malloc(n)
#define mallocarray(n, s, type, flags)	k_malloc((n) * (s))
#define free(p, type, n)	k_free(p)
int k_copyout(const void *, void *, size_t);
#define copyout			k_copyout

/* byte order: x86-64 */
#define htole16(x)		((uint16_t)(x))
#define htole32(x)		((uint32_t)(x))
#define letoh16(x)		((uint16_t)(x))
#define letoh32(x)		((uint32_t)(x))
#define swap16(x)		((uint16_t)__builtin_bswap16(x))
#define swap32(x)		((uint32_t)__builtin_bswap32(x))

/* time */
typedef int64_t time_t;
struct timeval { long tv_sec, tv_usec; };
void k_delay(uint64_t us);
#define delay(us)		k_delay(us)
#define DELAY(us)		k_delay(us)
#define PZERO			22
#define MSEC_TO_NSEC(ms)	((uint64_t)(ms) * 1000000)
#define tsleep_nsec(c, p, w, ns) k_delay((ns) / 1000)
struct timeout {
	struct timeout *next;
	void (*fn)(void *);
	void *arg;
	uint64_t due;
	int pending, set;
};
void timeout_set(struct timeout *, void (*)(void *), void *);
void k_timeout_add(struct timeout *, uint64_t ms);
#define timeout_add_sec(t, s)	k_timeout_add((t), (uint64_t)(s) * 1000)
#define timeout_add_msec(t, ms)	k_timeout_add((t), (ms))
int timeout_del(struct timeout *);
#define timeout_initialized(t)	((t)->set)

/* locks */
#define splnet()		0
#define splraise(x)		0
#define splx(s)			((void)(s))
#define IPL_NET			0
struct mutex { int held; };
#define MUTEX_INITIALIZER(ipl)	{ 0 }
#define mtx_enter(m)		((m)->held++)
#define mtx_leave(m)		((m)->held--)
#define MUTEX_ASSERT_LOCKED(m)	KASSERT((m)->held)
struct rwlock { int held; };
#define rw_init(l, name)	((l)->held = 0)
#define rw_enter_write(l)	KASSERT(!(l)->held++)
#define rw_exit_write(l)	KASSERT(!--(l)->held)

/* autoconf(9) */
struct device;
struct cfdriver { void **cd_devs; char *cd_name; int cd_class; };
#define DV_DULL			0
#define DV_IFNET		3
struct cfattach {
	size_t ca_devsize;
	int (*ca_match)(struct device *, void *, void *);
	void (*ca_attach)(struct device *, struct device *, void *);
	int (*ca_detach)(struct device *, int);
};
struct cfdata { const struct cfattach *cf_attach; struct cfdriver *cf_driver; long *cf_loc; };
struct device {
	char dv_xname[16];
	struct device *dv_parent;
	struct cfdata *dv_cfdata;
	int dv_flags;
};
#define DVF_ACTIVE		1
#define DETACH_FORCE		1
#define UNCONF			1
typedef int (*cfprint_t)(void *, const char *);
typedef int (*cfmatch_t)(struct device *, void *, void *);
struct device *config_found_sm(struct device *, void *, cfprint_t, cfmatch_t);
int config_detach(struct device *, int);
int loadfirmware(const char *, u_char **, size_t *);

/* mbufs: one piece each */
struct mbuf {
	struct mbuf *m_nextpkt;
	char *m_data;
	int m_len, m_flags;
	struct { int len; int csum_flags; uint16_t ether_vtag; void *ph_cookie; } m_pkthdr;
};
#define M_EXT			0x0001
#define MCLBYTES		2048
#define MHLEN			200
#define mtod(m, type)		((type)(m)->m_data)
struct mbuf *k_mget(void);
#define MGETHDR(m, how, type)	((m) = k_mget())
#define MCLGET(m, how)		((void)((m)->m_flags |= M_EXT))
struct mbuf_list { struct mbuf *head, *tail; };
struct mbuf_queue { struct mbuf_list list; };
#define mq_enqueue(q, m)	ml_enqueue(&(q)->list, (m))
#define mq_dequeue(q)		ml_dequeue(&(q)->list)
#define MBUF_LIST_INITIALIZER()	{ NULL, NULL }
#define M_IPV4_CSUM_OUT		0x0001
#define M_TCP_CSUM_OUT		0x0002
#define M_UDP_CSUM_OUT		0x0004
#define M_IPV4_CSUM_IN_OK	0x0008
#define M_TCP_CSUM_IN_OK	0x0020
#define M_UDP_CSUM_IN_OK	0x0080
#define M_VLANTAG		0x0020
struct mbuf *m_devget(char *, int, int);
void m_freem(struct mbuf *);
void m_copydata(struct mbuf *, int, int, void *);
void ml_enqueue(struct mbuf_list *, struct mbuf *);
struct mbuf *ml_dequeue(struct mbuf_list *);

/* interfaces */
#define IFNAMSIZ		16
#define IFF_UP			0x1
#define IFF_BROADCAST		0x2
#define IFF_RUNNING		0x40
#define IFF_PROMISC		0x100
#define IFF_ALLMULTI		0x200
#define IFF_SIMPLEX		0x800
#define IFF_MULTICAST		0x8000
#define IFCAP_CSUM_IPv4		0x1
#define IFCAP_CSUM_TCPv4	0x2
#define IFCAP_CSUM_UDPv4	0x4
#define IFCAP_VLAN_MTU		0x10
#define IFCAP_VLAN_HWTAGGING	0x20
#define LINK_STATE_UNKNOWN	0
#define LINK_STATE_DOWN		2
#define LINK_STATE_UP		4
#define LINK_STATE_HALF_DUPLEX	5
#define LINK_STATE_FULL_DUPLEX	6
#define IF_Kbps(x)		((x) * 1000ULL)
#define IF_Mbps(x)		((x) * 1000000ULL)
#define IF_Gbps(x)		((x) * 1000000000ULL)
#define ENETRESET		52
#define SIOCSIFADDR		1
#define SIOCSIFFLAGS		2
#define SIOCADDMULTI		3
#define SIOCGIFMEDIA		4
#define SIOCSIFMEDIA		5
struct ifqueue { struct mbuf_list list; int oactive; struct ifnet *ifp; };
struct ifnet {
	void *if_softc;
	char if_xname[IFNAMSIZ];
	int if_flags, if_timer, if_link_state, if_capabilities;
	uint32_t if_mtu;
	uint64_t if_baudrate, if_ipackets, if_ierrors, if_oerrors;
	int (*if_ioctl)(struct ifnet *, u_long, caddr_t);
	void (*if_start)(struct ifnet *);
	void (*if_watchdog)(struct ifnet *);
	struct ifqueue if_snd;
	caddr_t if_bpf;
	uint8_t if_sadl[8];
};
struct rtentry;
struct sockaddr;
#define LLADDR(a)		((caddr_t)(a))
/* The numbers of requests only have to differ. */
#define _IOW(group, number, type)	((unsigned long)(group) << 8 | (number))
#define _IOR			_IOW
#define _IOWR			_IOW
struct ifreq { uint64_t ifr_media; };
struct ifmediareq { uint64_t ifm_current, ifm_mask, ifm_status, ifm_active, *ifm_ulist; int ifm_count; };
struct mbuf *ifq_deq_begin(struct ifqueue *);
void ifq_deq_commit(struct ifqueue *, struct mbuf *);
#define ifq_deq_rollback(q, m)	((void)(q), (void)(m))
#define ifq_dequeue(q)		ml_dequeue(&(q)->list)
#define ifq_is_oactive(q)	((q)->oactive)
#define ifq_set_oactive(q)	((void)((q)->oactive = 1))
#define ifq_clr_oactive(q)	((void)((q)->oactive = 0))
void ifq_restart(struct ifqueue *);
void if_attach(struct ifnet *);
#define if_detach(ifp)		((void)(ifp))
#define ether_ifdetach(ifp)	((void)(ifp))
void ether_ifattach(struct ifnet *);
void if_link_state_change(struct ifnet *);
void if_input(struct ifnet *, struct mbuf_list *);
/* The baud rate only feeds a number that nobody compares. */

/* Ethernet */
#define ETHER_ADDR_LEN		6
#define ETHER_CRC_LEN		4
#define ETHER_HDR_LEN		14
#define ETHER_MAX_LEN		1518
#define ETHER_VLAN_ENCAP_LEN	4
#define ETHER_ALIGN		2
#define ETHERMTU		1500
struct ether_multi { uint8_t enm_addrlo[ETHER_ADDR_LEN], enm_addrhi[ETHER_ADDR_LEN]; };
struct arpcom {
	struct ifnet ac_if;
	uint8_t ac_enaddr[ETHER_ADDR_LEN];
	struct ether_multi ac_multi[64];
	int ac_multicnt, ac_multirangecnt;
};
struct ether_multistep { struct arpcom *ac; int next; };
#define ETHER_NEXT_MULTI(step, enm) \
	((enm) = (step).next < (step).ac->ac_multicnt ? &(step).ac->ac_multi[(step).next++] : NULL)
#define ETHER_FIRST_MULTI(step, a, enm) \
	do { (step).ac = (a); (step).next = 0; ETHER_NEXT_MULTI((step), (enm)); } while (0)
char *ether_sprintf(u_char *);
uint32_t ether_crc32_be(const uint8_t *, size_t);
int ether_ioctl(struct ifnet *, struct arpcom *, u_long, caddr_t);

#endif
