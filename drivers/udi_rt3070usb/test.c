/* SPDX-License-Identifier: BSD-3-Clause */
#include <assert.h>
#include <stdio.h>
#include <string.h>
#define udi_memset memset
#include "frames.h"
int main(void)
{
	unsigned n, i, r, len, rate, h, record;
	unsigned char p[USB_ROOM], frame[MAX_MPDU];
	for (i=0; i<sizeof frame; ++i) frame[i] = i;
	for (h=24; h<=26; h+=2) {
		frame[0] = h == 24 ? 8 : 136;
		frame[1] = 1;
		for (n=h; n<=MAX_MPDU; ++n) {
			r = n % 12;
			memcpy(p+20, frame, n);
			len = pack(p,n,legacy_rates[r],1);
			/* The final short USB packet is outside the descriptor. */
			record = ((n+h-24+3)&~3u)+24;
			assert(p[0] + 256u*p[1] == record - 8);
			assert(len == record + (record % 512 ? 0 : 4));
			assert(p[3] == 5 && p[9] == 255 && p[8] == 1);
			assert(!memcmp(frame,p+20,h));
			assert(!memcmp(frame+h,p+20+h+(h-24),n-h));
			for (i=20+n+h-24; i<len; ++i) assert(!p[i]);
			p[3] = 0;
			p[21] = 2;
			p[6] = p[10]; p[7] = p[11];
			p[10] = r < 4 ? r : r-4;
			p[11] = r < 4 ? 0 : 64;
			/* RX status follows the record even with extra USB padding. */
			p[record-3] = (h == 26 ? 64 : 0) | 1;
			assert(!unpack(p,len,&rate));
			p[record-3] &= ~1;
			assert(!unpack(p,record-1,&rate));
			assert(unpack(p,len,&rate) == n && rate == legacy_rates[r]);
			assert(!memcmp(p+22,frame+2,n-2));
		}
	}
	for (i=0; i<=65535; ++i) {
		p[0] = i & 255; p[1] = i >> 8;
		assert(unpack(p, i % (USB_ROOM+1), &rate) <= MAX_MPDU);
	}
	puts("PASS RT3070 legacy rates, MPDU lengths, alignment, RX faults");
	return 0;
}
