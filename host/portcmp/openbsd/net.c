/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* The parts of the kernel that all network drivers use: mbufs and queues. */
#include <sys/param.h>
#include <net/if.h>
#include "device.h"
#include "shim.h"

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

/* MGETHDR and MCLGET: always with room for a cluster. */
struct mbuf *k_mget(void)
{
	struct mbuf *m = k_malloc(sizeof *m + MCLBYTES);

	m->m_data = (char *)(m + 1);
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

struct mbuf *ml_dequeue(struct mbuf_list *l)
{
	struct mbuf *m = l->head;

	if (m) {
		l->head = m->m_nextpkt;
		if (!l->head)
			l->tail = NULL;
		m->m_nextpkt = NULL;
	}
	return m;
}

struct mbuf *ifq_deq_begin(struct ifqueue *q) { return q->list.head; }
void ifq_deq_commit(struct ifqueue *q, struct mbuf *m) { (void)m; ml_dequeue(&q->list); }

void ifq_restart(struct ifqueue *q)
{
	q->oactive = 0;
	q->ifp->if_start(q->ifp);
}

void if_attach(struct ifnet *ifp) { ifp->if_snd.ifp = ifp; }
char *ether_sprintf(u_char *a) { (void)a; return "-"; }
