/* ***** BEGIN LICENSE BLOCK ***** 
 * Version: RCSL 1.0/RPSL 1.0 
 *  
 * Portions Copyright (c) 1995-2002 RealNetworks, Inc. All Rights Reserved. 
 *      
 * The contents of this file, and the files included with this file, are 
 * subject to the current version of the RealNetworks Public Source License 
 * Version 1.0 (the "RPSL") available at 
 * http://www.helixcommunity.org/content/rpsl unless you have licensed 
 * the file under the RealNetworks Community Source License Version 1.0 
 * (the "RCSL") available at http://www.helixcommunity.org/content/rcsl, 
 * in which case the RCSL will apply. You may also obtain the license terms 
 * directly from RealNetworks.  You may not use this file except in 
 * compliance with the RPSL or, if you have a valid RCSL with RealNetworks 
 * applicable to this file, the RCSL.  Please see the applicable RPSL or 
 * RCSL for the rights, obligations and limitations governing use of the 
 * contents of the file.  
 *  
 * This file is part of the Helix DNA Technology. RealNetworks is the 
 * developer of the Original Code and owns the copyrights in the portions 
 * it created. 
 *  
 * This file, and the files included with this file, is distributed and made 
 * available on an 'AS IS' basis, WITHOUT WARRANTY OF ANY KIND, EITHER 
 * EXPRESS OR IMPLIED, AND REALNETWORKS HEREBY DISCLAIMS ALL SUCH WARRANTIES, 
 * INCLUDING WITHOUT LIMITATION, ANY WARRANTIES OF MERCHANTABILITY, FITNESS 
 * FOR A PARTICULAR PURPOSE, QUIET ENJOYMENT OR NON-INFRINGEMENT. 
 * 
 * Technology Compatibility Kit Test Suite(s) Location: 
 *    http://www.helixcommunity.org/content/tck 
 * 
 * Contributor(s): 
 *  
 * ***** END LICENSE BLOCK ***** */ 

/**************************************************************************************
 * Fixed-point MP3 decoder
 * Jon Recker (jrecker@real.com), Ken Cooke (kenc@real.com)
 * June 2003
 *
 * polyphase.c - final stage of subband transform (polyphase synthesis filter)
 *
 * This is the C reference version using __int64
 * Look in the appropriate subdirectories for optimized asm implementations 
 *   (e.g. arm/asmpoly.s)
 **************************************************************************************/

#include "coder.h"
#include "assembly.h"

/* input to Polyphase = Q(DQ_FRACBITS_OUT-2), gain 2 bits in convolution
 *  we also have the implicit bias of 2^15 to add back, so net fraction bits = 
 *    DQ_FRACBITS_OUT - 2 - 2 - 15
 *  (see comment on Dequantize() for more info)
 */
#define DEF_NFRACBITS	(DQ_FRACBITS_OUT - 2 - 2 - 15)	
#define CSHIFT	12	/* coefficients have 12 leading sign bits for early-terminating mulitplies */

static __inline short ClipToShort(int x, int fracBits)
{
	int sign;
	
	/* assumes you've already rounded (x += (1 << (fracBits-1))) */
	x >>= fracBits;
	
	/* Ken's trick: clips to [-32768, 32767] */
	sign = x >> 31;
	if (sign != (x >> 15))
		x = sign ^ ((1 << 15) - 1);

	return (short)x;
}

#ifdef USE_CFU_MAC

/* Same filter on the neorv32 MAC CFU. Accumulators: 0 = sum1L, 1 = sum2L, 2 = sum1R, 3 = sum2R.
 * CFU_RD does the final shift, clip and reload of the rounding constant.
 */
#include "cfu_mac.h"

#if (DEF_NFRACBITS != 6) || (CSHIFT != 12)
#error "the CFU has the shift and the rounding constant built in"
#endif

#define RND_VAL	(1 << (DEF_NFRACBITS - 1 + (32 - CSHIFT)))

#define MC0M(x)	{ \
	c1 = *coef;		coef++;		c2 = *coef;		coef++; \
	vLo = *(vb1+(x));			vHi = *(vb1+(23-(x))); \
	CFU_MAC(0, vLo, c1);	CFU_MAC(4, vHi, c2); \
}

#define MC1M(x)	{ \
	c1 = *coef;		coef++; \
	vLo = *(vb1+(x)); \
	CFU_MAC(0, vLo, c1); \
}

#define MC2M(x)	{ \
	c1 = *coef;		coef++;		c2 = *coef;		coef++; \
	vLo = *(vb1+(x));	vHi = *(vb1+(23-(x))); \
	CFU_MAC(0, vLo, c1);	CFU_MAC(1, vLo, c2); \
	CFU_MAC(4, vHi, c2);	CFU_MAC(1, vHi, c1); \
}

void PolyphaseMono(short *pcm, int *vbuf, const int *coefBase)
{
	int i, rnd = RND_VAL;
	const int *coef;
	int *vb1;
	int vLo, vHi, c1, c2;

	CFU_SET(0, rnd);
	CFU_SET(1, rnd);

	/* special case, output sample 0 */
	coef = coefBase;
	vb1 = vbuf;

	MC0M(0) MC0M(1) MC0M(2) MC0M(3) MC0M(4) MC0M(5) MC0M(6) MC0M(7)

	*(pcm + 0) = (short)CFU_RD(0);

	/* special case, output sample 16 */
	coef = coefBase + 256;
	vb1 = vbuf + 64*16;

	MC1M(0) MC1M(1) MC1M(2) MC1M(3) MC1M(4) MC1M(5) MC1M(6) MC1M(7)

	*(pcm + 16) = (short)CFU_RD(0);

	/* main convolution loop: sum1L = samples 1, 2, 3, ... 15   sum2L = samples 31, 30, ... 17 */
	coef = coefBase + 16;
	vb1 = vbuf + 64;
	pcm++;

	for (i = 15; i > 0; i--) {
		MC2M(0) MC2M(1) MC2M(2) MC2M(3) MC2M(4) MC2M(5) MC2M(6) MC2M(7)

		vb1 += 64;
		*(pcm)       = (short)CFU_RD(0);
		*(pcm + 2*i) = (short)CFU_RD(1);
		pcm++;
	}
}

#define MC0S(x)	{ \
	c1 = *coef;		coef++;		c2 = *coef;		coef++; \
	vLo = *(vb1+(x));		vHi = *(vb1+(23-(x))); \
	CFU_MAC(0, vLo, c1);	CFU_MAC(4, vHi, c2); \
	vLo = *(vb1+32+(x));	vHi = *(vb1+32+(23-(x))); \
	CFU_MAC(2, vLo, c1);	CFU_MAC(6, vHi, c2); \
}

#define MC1S(x)	{ \
	c1 = *coef;		coef++; \
	vLo = *(vb1+(x)); \
	CFU_MAC(0, vLo, c1); \
	vLo = *(vb1+32+(x)); \
	CFU_MAC(2, vLo, c1); \
}

#define MC2S(x)	{ \
	c1 = *coef;		coef++;		c2 = *coef;		coef++; \
	vLo = *(vb1+(x));	vHi = *(vb1+(23-(x))); \
	CFU_MAC(0, vLo, c1);	CFU_MAC(1, vLo, c2); \
	CFU_MAC(4, vHi, c2);	CFU_MAC(1, vHi, c1); \
	vLo = *(vb1+32+(x));	vHi = *(vb1+32+(23-(x))); \
	CFU_MAC(2, vLo, c1);	CFU_MAC(3, vLo, c2); \
	CFU_MAC(6, vHi, c2);	CFU_MAC(3, vHi, c1); \
}

void PolyphaseStereo(short *pcm, int *vbuf, const int *coefBase)
{
	int i, rnd = RND_VAL;
	const int *coef;
	int *vb1;
	int vLo, vHi, c1, c2;

	CFU_SET(0, rnd);
	CFU_SET(1, rnd);
	CFU_SET(2, rnd);
	CFU_SET(3, rnd);

	/* special case, output sample 0 */
	coef = coefBase;
	vb1 = vbuf;

	MC0S(0) MC0S(1) MC0S(2) MC0S(3) MC0S(4) MC0S(5) MC0S(6) MC0S(7)

	*(pcm + 0) = (short)CFU_RD(0);
	*(pcm + 1) = (short)CFU_RD(2);

	/* special case, output sample 16 */
	coef = coefBase + 256;
	vb1 = vbuf + 64*16;

	MC1S(0) MC1S(1) MC1S(2) MC1S(3) MC1S(4) MC1S(5) MC1S(6) MC1S(7)

	*(pcm + 2*16 + 0) = (short)CFU_RD(0);
	*(pcm + 2*16 + 1) = (short)CFU_RD(2);

	/* main convolution loop: sum1L = samples 1, 2, 3, ... 15   sum2L = samples 31, 30, ... 17 */
	coef = coefBase + 16;
	vb1 = vbuf + 64;
	pcm += 2;

	for (i = 15; i > 0; i--) {
		MC2S(0) MC2S(1) MC2S(2) MC2S(3) MC2S(4) MC2S(5) MC2S(6) MC2S(7)

		vb1 += 64;
		*(pcm + 0)         = (short)CFU_RD(0);
		*(pcm + 1)         = (short)CFU_RD(2);
		*(pcm + 2*2*i + 0) = (short)CFU_RD(1);
		*(pcm + 2*2*i + 1) = (short)CFU_RD(3);
		pcm += 2;
	}
}

#else /* !USE_CFU_MAC */

/* Fast 32-bit RV32IM mulh polyphase synthesis filter:
 * Every polyCoef[] entry has >= 12 leading sign bits (max |c| = 300152, 300152<<12 < 2^31).
 * Therefore MULSHIFT32(v, c << 12) == (int64_t)(v * c) >> 20 in ONE mulh instruction,
 * cutting 64-bit MADD64 register pressure, eliminating stack spills onto write-through SRAM,
 * and shrinking code from ~6 KB to ~300 bytes to stay resident in the 16 KB I-cache!
 */
__attribute__((noinline))
void PolyphaseMono(short *pcm, int *vbuf, const int *coefBase)
{
	int i, k;
	const int *coef;
	int *vb1;
	int sum1L, sum2L;
	const int rndVal = (1 << (DEF_NFRACBITS - 1));

	/* special case, output sample 0 */
	coef = coefBase;
	vb1 = vbuf;
	sum1L = rndVal;
	for (k = 0; k < 8; k++) {
		int c1 = (*coef++) << CSHIFT;
		int c2 = (*coef++) << CSHIFT;
		sum1L += MULSHIFT32(vb1[k], c1) - MULSHIFT32(vb1[23 - k], c2);
	}
	pcm[0] = ClipToShort(sum1L, DEF_NFRACBITS);

	/* special case, output sample 16 */
	coef = coefBase + 256;
	vb1 = vbuf + 64 * 16;
	sum1L = rndVal;
	for (k = 0; k < 8; k++) {
		int c1 = (*coef++) << CSHIFT;
		sum1L += MULSHIFT32(vb1[k], c1);
	}
	pcm[16] = ClipToShort(sum1L, DEF_NFRACBITS);

	/* main convolution loop: sum1L = samples 1..15, sum2L = samples 31..17 */
	coef = coefBase + 16;
	vb1 = vbuf + 64;
	pcm++;
	for (i = 15; i > 0; i--) {
		sum1L = rndVal;
		sum2L = rndVal;
		for (k = 0; k < 8; k++) {
			int c1 = (*coef++) << CSHIFT;
			int c2 = (*coef++) << CSHIFT;
			int vLo = vb1[k];
			int vHi = vb1[23 - k];
			sum1L += MULSHIFT32(vLo, c1) - MULSHIFT32(vHi, c2);
			sum2L += MULSHIFT32(vLo, c2) + MULSHIFT32(vHi, c1);
		}
		vb1 += 64;
		pcm[0]     = ClipToShort(sum1L, DEF_NFRACBITS);
		pcm[2 * i] = ClipToShort(sum2L, DEF_NFRACBITS);
		pcm++;
	}
}

__attribute__((noinline))
void PolyphaseStereo(short *pcm, int *vbuf, const int *coefBase)
{
	int i, k;
	const int *coef;
	int *vb1;
	int sum1L, sum2L, sum1R, sum2R;
	const int rndVal = (1 << (DEF_NFRACBITS - 1));
	unsigned int *pcm32 = (unsigned int *)pcm;

	/* special case, output sample 0 */
	coef = coefBase;
	vb1 = vbuf;
	sum1L = rndVal;
	sum1R = rndVal;
	for (k = 0; k < 8; k++) {
		int c1 = (*coef++) << CSHIFT;
		int c2 = (*coef++) << CSHIFT;
		sum1L += MULSHIFT32(vb1[k],      c1) - MULSHIFT32(vb1[23 - k], c2);
		sum1R += MULSHIFT32(vb1[32 + k], c1) - MULSHIFT32(vb1[55 - k], c2);
	}
	pcm32[0] = (unsigned short)ClipToShort(sum1L, DEF_NFRACBITS) |
	           ((unsigned int)(unsigned short)ClipToShort(sum1R, DEF_NFRACBITS) << 16);

	/* special case, output sample 16 */
	coef = coefBase + 256;
	vb1 = vbuf + 64 * 16;
	sum1L = rndVal;
	sum1R = rndVal;
	for (k = 0; k < 8; k++) {
		int c1 = (*coef++) << CSHIFT;
		sum1L += MULSHIFT32(vb1[k],      c1);
		sum1R += MULSHIFT32(vb1[32 + k], c1);
	}
	pcm32[16] = (unsigned short)ClipToShort(sum1L, DEF_NFRACBITS) |
	            ((unsigned int)(unsigned short)ClipToShort(sum1R, DEF_NFRACBITS) << 16);

	/* main convolution loop: sum1 = samples 1..15, sum2 = samples 31..17 */
	coef = coefBase + 16;
	vb1 = vbuf + 64;
	pcm32++;
	for (i = 15; i > 0; i--) {
		sum1L = rndVal; sum2L = rndVal;
		sum1R = rndVal; sum2R = rndVal;
		for (k = 0; k < 8; k++) {
			int c1 = (*coef++) << CSHIFT;
			int c2 = (*coef++) << CSHIFT;
			int vLo = vb1[k];
			int vHi = vb1[23 - k];
			sum1L += MULSHIFT32(vLo, c1) - MULSHIFT32(vHi, c2);
			sum2L += MULSHIFT32(vLo, c2) + MULSHIFT32(vHi, c1);
			vLo = vb1[32 + k];
			vHi = vb1[55 - k];
			sum1R += MULSHIFT32(vLo, c1) - MULSHIFT32(vHi, c2);
			sum2R += MULSHIFT32(vLo, c2) + MULSHIFT32(vHi, c1);
		}
		vb1 += 64;
		pcm32[0]     = (unsigned short)ClipToShort(sum1L, DEF_NFRACBITS) |
		               ((unsigned int)(unsigned short)ClipToShort(sum1R, DEF_NFRACBITS) << 16);
		pcm32[2 * i] = (unsigned short)ClipToShort(sum2L, DEF_NFRACBITS) |
		               ((unsigned int)(unsigned short)ClipToShort(sum2R, DEF_NFRACBITS) << 16);
		pcm32++;
	}
}

#endif /* USE_CFU_MAC */
