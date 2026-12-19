// SPDX-License-Identifier: BSD-3-Clause
// Copyright holders: Joseph Zbiciak, Tim Lindner.
// SP0256 sequencer, data formats and LPC filter adapted from MAME sp0256.cpp.
// See LICENSE.SP0256 for the upstream license and source attribution.
#include "Sp0256.h"
#include <string.h>

#define HIGH_QUALITY
#define PER_PAUSE 64
#define PER_NOISE 64

namespace zx {
Sp0256 uspeech;

int16_t UspeechLpcState::limit(int16_t s)
{
#ifdef HIGH_QUALITY
	if (s >  8191) return  8191;
	if (s < -8192) return -8192;
#else
	if (s >  127) return  127;
	if (s < -128) return -128;
#endif
	return s;
}

// Advance the excitation and six second-order vocal-tract filter sections.
int UspeechLpcState::update(int num_samp, int16_t *out, uint32_t *optr)
{
	int i;
	int oidx = *optr;

	for (i = 0; i < num_samp; i++)
	{

		bool do_int = false;
		uint16_t samp = 0;
		if (per)
		{
			if (cnt <= 0)
			{
				cnt += per;
				samp = amp;
				rpt--;
				do_int = interp;

				for (int j = 0; j < 6; j++)
					z_data[j][1] = z_data[j][0] = 0;
			}
			else
			{
				samp = 0;
				cnt--;
			}
		}
		else
		{
			if (--cnt <= 0)
			{
				do_int = interp;
				cnt = PER_NOISE;
				rpt--;
				for (int j = 0; j < 6; j++)
					z_data[j][0] = z_data[j][1] = 0;
			}

			const bool bit(rng & 1);
			rng = (rng >> 1) ^ (bit ? 0x4001 : 0);

			samp = bit ? amp : -amp;
		}

		if (do_int)
		{
			r[0] += r[14];
			r[1] += r[15];

			amp   = (r[0] & 0x1F) << (((r[0] & 0xE0) >> 5) + 0);
			per   = r[1];
		}

		if (rpt <= 0)
			break;

		for (int j = 0; j < 6; j++)
		{
			samp += (int(b_coef[j]) * int(z_data[j][1])) >> 9;
			samp += (int(f_coef[j]) * int(z_data[j][0])) >> 8;

			z_data[j][1] = z_data[j][0];
			z_data[j][0] = samp;
		}

#ifdef HIGH_QUALITY
		out[oidx++] = limit(static_cast<int16_t>(samp)) * 4;
#else
		out[oidx++] = limit(samp >> 4) << 8;
#endif
	}

	*optr = oidx;

	return i;
}

// Expand the ROM's quantized amplitude, pitch and reflection coefficients.
void UspeechLpcState::regdec()
{

	amp = (r[0] & 0x1F) << (((r[0] & 0xE0) >> 5) + 0);
	cnt = 0;
	per = r[1];

	for (int i = 0; i < 6; i++)
	{

		static constexpr int16_t qtbl[128] =
		{
			0,      9,      17,     25,     33,     41,     49,     57,
			65,     73,     81,     89,     97,     105,    113,    121,
			129,    137,    145,    153,    161,    169,    177,    185,
			193,    201,    209,    217,    225,    233,    241,    249,
			257,    265,    273,    281,    289,    297,    301,    305,
			309,    313,    317,    321,    325,    329,    333,    337,
			341,    345,    349,    353,    357,    361,    365,    369,
			373,    377,    381,    385,    389,    393,    397,    401,
			405,    409,    413,    417,    421,    425,    427,    429,
			431,    433,    435,    437,    439,    441,    443,    445,
			447,    449,    451,    453,    455,    457,    459,    461,
			463,    465,    467,    469,    471,    473,    475,    477,
			479,    481,    482,    483,    484,    485,    486,    487,
			488,    489,    490,    491,    492,    493,    494,    495,
			496,    497,    498,    499,    500,    501,    502,    503,
			504,    505,    506,    507,    508,    509,    510,    511
		};

		static constexpr int stage_map[6] = { 0, 1, 2, 3, 4, 5 };

		auto IQ = [] (uint8_t x) { return (x & 0x80) ? qtbl[0x7F & -x] : -qtbl[x]; };

		b_coef[stage_map[i]] = IQ(r[2 + 2*i]);
		f_coef[stage_map[i]] = IQ(r[3 + 2*i]);
	}

	interp = r[14] || r[15];
}

#define CR(l,s,p,d,f,c5,ca)         \
		(                           \
			(((l)  & 15) <<  0) |   \
			(((s)  & 15) <<  4) |   \
			(((p)  & 15) <<  8) |   \
			(((d)  &  1) << 12) |   \
			(((f)  &  1) << 13) |   \
			(((c5) &  1) << 14) |   \
			(((ca) &  1) << 15)     \
		)

#define CR_DELTA  CR(0,0,0,1,0,0,0)
#define CR_FIELD  CR(0,0,0,0,1,0,0)
#define CR_CLR5   CR(0,0,0,0,0,1,0)
#define CR_CLRA   CR(0,0,0,0,0,0,1)
#define CR_LEN(x) ((x) & 15)
#define CR_SHF(x) (((x) >> 4) & 15)
#define CR_PRM(x) (((x) >> 8) & 15)

enum { AM = 0, PR, B0, F0, B1, F1, B2, F2, B3, F3, B4, F4, B5, F5, IA, IP };

// Control words describe each SP0256 opcode's fields in all four filter modes.
static const uint16_t sp0256_datafmt[] =
{

	  CR( 0,  0,  0,  0,  0,  0,  1),

	  CR( 8,  0,  AM, 0,  0,  0,  1),
	  CR( 8,  0,  PR, 0,  0,  0,  0),
	  CR( 8,  0,  B0, 0,  0,  0,  0),
	  CR( 8,  0,  F0, 0,  0,  0,  0),
	  CR( 8,  0,  B1, 0,  0,  0,  0),
	  CR( 8,  0,  F1, 0,  0,  0,  0),
	  CR( 8,  0,  B2, 0,  0,  0,  0),
	  CR( 8,  0,  F2, 0,  0,  0,  0),
	  CR( 8,  0,  B3, 0,  0,  0,  0),
	  CR( 8,  0,  F3, 0,  0,  0,  0),
	  CR( 8,  0,  B4, 0,  0,  0,  0),
	  CR( 8,  0,  F4, 0,  0,  0,  0),
	  CR( 8,  0,  B5, 0,  0,  0,  0),
	  CR( 8,  0,  F5, 0,  0,  0,  0),

	  CR( 8,  0,  IA, 0,  0,  0,  0),
	  CR( 8,  0,  IP, 0,  0,  0,  0),

	  CR( 6,  2,  AM, 0,  0,  0,  1),
	  CR( 8,  0,  PR, 0,  0,  0,  0),
	  CR( 4,  3,  B3, 0,  0,  0,  0),
	  CR( 6,  2,  F3, 0,  0,  0,  0),
	  CR( 7,  1,  B4, 0,  0,  0,  0),
	  CR( 6,  2,  F4, 0,  0,  0,  0),

	  CR( 8,  0,  B5, 0,  0,  0,  0),
	  CR( 8,  0,  F5, 0,  0,  0,  0),

	  CR( 6,  2,  AM, 0,  0,  0,  1),
	  CR( 8,  0,  PR, 0,  0,  0,  0),
	  CR( 6,  1,  B3, 0,  0,  0,  0),
	  CR( 7,  1,  F3, 0,  0,  0,  0),
	  CR( 8,  0,  B4, 0,  0,  0,  0),
	  CR( 8,  0,  F4, 0,  0,  0,  0),

	  CR( 8,  0,  B5, 0,  0,  0,  0),
	  CR( 8,  0,  F5, 0,  0,  0,  0),

	  CR( 0,  0,  0,  0,  0,  1,  0),

	  CR( 6,  2,  AM, 0,  0,  0,  0),
	  CR( 6,  2,  F3, 0,  1,  0,  0),
	  CR( 6,  2,  F4, 0,  1,  0,  0),

	  CR( 8,  0,  F5, 0,  1,  0,  0),

	  CR( 0,  0,  0,  0,  0,  1,  0),

	  CR( 6,  2,  AM, 0,  0,  0,  0),
	  CR( 7,  1,  F3, 0,  1,  0,  0),
	  CR( 8,  0,  F4, 0,  1,  0,  0),

	  CR( 8,  0,  F5, 0,  1,  0,  0),

	  0,
	  0,

	  CR( 4,  2,  AM, 1,  0,  0,  0),
	  CR( 5,  0,  PR, 1,  0,  0,  0),
	  CR( 3,  4,  B0, 1,  0,  0,  0),
	  CR( 3,  3,  F0, 1,  0,  0,  0),
	  CR( 3,  4,  B1, 1,  0,  0,  0),
	  CR( 3,  3,  F1, 1,  0,  0,  0),
	  CR( 3,  4,  B2, 1,  0,  0,  0),
	  CR( 3,  3,  F2, 1,  0,  0,  0),
	  CR( 3,  3,  B3, 1,  0,  0,  0),
	  CR( 4,  2,  F3, 1,  0,  0,  0),
	  CR( 4,  1,  B4, 1,  0,  0,  0),
	  CR( 4,  2,  F4, 1,  0,  0,  0),

	  CR( 5,  0,  B5, 1,  0,  0,  0),
	  CR( 5,  0,  F5, 1,  0,  0,  0),

	  CR( 4,  2,  AM, 1,  0,  0,  0),
	  CR( 5,  0,  PR, 1,  0,  0,  0),
	  CR( 4,  1,  B0, 1,  0,  0,  0),
	  CR( 4,  2,  F0, 1,  0,  0,  0),
	  CR( 4,  1,  B1, 1,  0,  0,  0),
	  CR( 4,  2,  F1, 1,  0,  0,  0),
	  CR( 4,  1,  B2, 1,  0,  0,  0),
	  CR( 4,  2,  F2, 1,  0,  0,  0),
	  CR( 4,  1,  B3, 1,  0,  0,  0),
	  CR( 5,  1,  F3, 1,  0,  0,  0),
	  CR( 5,  0,  B4, 1,  0,  0,  0),
	  CR( 5,  0,  F4, 1,  0,  0,  0),

	  CR( 5,  0,  B5, 1,  0,  0,  0),
	  CR( 5,  0,  F5, 1,  0,  0,  0),

	  CR( 0,  0,  0,  0,  0,  1,  0),

	  CR( 6,  2,  AM, 0,  0,  0,  0),
	  CR( 5,  3,  F0, 0,  1,  0,  0),
	  CR( 5,  3,  F1, 0,  1,  0,  0),
	  CR( 5,  3,  F2, 0,  1,  0,  0),

	  CR( 0,  0,  0,  0,  0,  1,  0),

	  CR( 6,  2,  AM, 0,  0,  0,  0),
	  CR( 6,  2,  F0, 0,  1,  0,  0),
	  CR( 6,  2,  F1, 0,  1,  0,  0),
	  CR( 6,  2,  F2, 0,  1,  0,  0),

	  CR( 6,  2,  AM, 0,  0,  0,  1),
	  CR( 8,  0,  PR, 0,  0,  0,  0),
	  CR( 3,  4,  B0, 0,  0,  0,  0),
	  CR( 5,  3,  F0, 0,  0,  0,  0),
	  CR( 3,  4,  B1, 0,  0,  0,  0),
	  CR( 5,  3,  F1, 0,  0,  0,  0),
	  CR( 3,  4,  B2, 0,  0,  0,  0),
	  CR( 5,  3,  F2, 0,  0,  0,  0),
	  CR( 4,  3,  B3, 0,  0,  0,  0),
	  CR( 6,  2,  F3, 0,  0,  0,  0),
	  CR( 7,  1,  B4, 0,  0,  0,  0),
	  CR( 6,  2,  F4, 0,  0,  0,  0),

	  CR( 5,  0,  IA, 0,  0,  0,  0),
	  CR( 5,  0,  IP, 0,  0,  0,  0),

	  CR( 6,  2,  AM, 0,  0,  0,  1),
	  CR( 8,  0,  PR, 0,  0,  0,  0),
	  CR( 6,  1,  B0, 0,  0,  0,  0),
	  CR( 6,  2,  F0, 0,  0,  0,  0),
	  CR( 6,  1,  B1, 0,  0,  0,  0),
	  CR( 6,  2,  F1, 0,  0,  0,  0),
	  CR( 6,  1,  B2, 0,  0,  0,  0),
	  CR( 6,  2,  F2, 0,  0,  0,  0),
	  CR( 6,  1,  B3, 0,  0,  0,  0),
	  CR( 7,  1,  F3, 0,  0,  0,  0),
	  CR( 8,  0,  B4, 0,  0,  0,  0),
	  CR( 8,  0,  F4, 0,  0,  0,  0),

	  CR( 5,  0,  IA, 0,  0,  0,  0),
	  CR( 5,  0,  IP, 0,  0,  0,  0),

	  CR( 4,  2,  AM, 1,  0,  0,  0),
	  CR( 5,  0,  PR, 1,  0,  0,  0),
	  CR( 3,  3,  B3, 1,  0,  0,  0),
	  CR( 4,  2,  F3, 1,  0,  0,  0),
	  CR( 4,  1,  B4, 1,  0,  0,  0),
	  CR( 4,  2,  F4, 1,  0,  0,  0),

	  CR( 5,  0,  B5, 1,  0,  0,  0),
	  CR( 5,  0,  F5, 1,  0,  0,  0),

	  CR( 4,  2,  AM, 1,  0,  0,  0),
	  CR( 5,  0,  PR, 1,  0,  0,  0),
	  CR( 4,  1,  B3, 1,  0,  0,  0),
	  CR( 5,  1,  F3, 1,  0,  0,  0),
	  CR( 5,  0,  B4, 1,  0,  0,  0),
	  CR( 5,  0,  F4, 1,  0,  0,  0),

	  CR( 5,  0,  B5, 1,  0,  0,  0),
	  CR( 5,  0,  F5, 1,  0,  0,  0),

	  CR( 6,  2,  AM, 0,  0,  0,  0),
	  CR( 8,  0,  PR, 0,  0,  0,  0),

	  CR( 6,  2,  AM, 0,  0,  0,  1),
	  CR( 8,  0,  PR, 0,  0,  0,  0),
	  CR( 3,  4,  B0, 0,  0,  0,  0),
	  CR( 5,  3,  F0, 0,  0,  0,  0),
	  CR( 3,  4,  B1, 0,  0,  0,  0),
	  CR( 5,  3,  F1, 0,  0,  0,  0),
	  CR( 3,  4,  B2, 0,  0,  0,  0),
	  CR( 5,  3,  F2, 0,  0,  0,  0),
	  CR( 4,  3,  B3, 0,  0,  0,  0),
	  CR( 6,  2,  F3, 0,  0,  0,  0),
	  CR( 7,  1,  B4, 0,  0,  0,  0),
	  CR( 6,  2,  F4, 0,  0,  0,  0),
	  CR( 8,  0,  B5, 0,  0,  0,  0),
	  CR( 8,  0,  F5, 0,  0,  0,  0),

	  CR( 5,  0,  IA, 0,  0,  0,  0),
	  CR( 5,  0,  IP, 0,  0,  0,  0),

	  CR( 6,  2,  AM, 0,  0,  0,  1),
	  CR( 8,  0,  PR, 0,  0,  0,  0),
	  CR( 6,  1,  B0, 0,  0,  0,  0),
	  CR( 6,  2,  F0, 0,  0,  0,  0),
	  CR( 6,  1,  B1, 0,  0,  0,  0),
	  CR( 6,  2,  F1, 0,  0,  0,  0),
	  CR( 6,  1,  B2, 0,  0,  0,  0),
	  CR( 6,  2,  F2, 0,  0,  0,  0),
	  CR( 6,  1,  B3, 0,  0,  0,  0),
	  CR( 7,  1,  F3, 0,  0,  0,  0),
	  CR( 8,  0,  B4, 0,  0,  0,  0),
	  CR( 8,  0,  F4, 0,  0,  0,  0),
	  CR( 8,  0,  B5, 0,  0,  0,  0),
	  CR( 8,  0,  F5, 0,  0,  0,  0),

	  CR( 5,  0,  IA, 0,  0,  0,  0),
	  CR( 5,  0,  IP, 0,  0,  0,  0),

	  CR( 0,  0,  0,  0,  0,  1,  0),

	  CR( 6,  2,  AM, 0,  0,  0,  0),
	  CR( 8,  0,  PR, 0,  0,  0,  0),
	  CR( 5,  3,  F0, 0,  1,  0,  0),
	  CR( 5,  3,  F1, 0,  1,  0,  0),
	  CR( 5,  3,  F2, 0,  1,  0,  0),

	  CR( 5,  0,  IA, 0,  0,  0,  0),
	  CR( 5,  0,  IP, 0,  0,  0,  0),

	  CR( 0,  0,  0,  0,  0,  1,  0),

	  CR( 6,  2,  AM, 0,  0,  0,  0),
	  CR( 8,  0,  PR, 0,  0,  0,  0),
	  CR( 6,  2,  F0, 0,  1,  0,  0),
	  CR( 6,  2,  F1, 0,  1,  0,  0),
	  CR( 6,  2,  F2, 0,  1,  0,  0),

	  CR( 5,  0,  IA, 0,  0,  0,  0),
	  CR( 5,  0,  IP, 0,  0,  0,  0),
};

// Each opcode/mode pair selects an inclusive range of field control words.
static const int16_t sp0256_df_idx[16 * 8] =
{
	      -1, -1,     -1, -1,     -1, -1,     -1, -1,
	      -1, -1,     -1, -1,     -1, -1,     -1, -1,
	      17, 22,     17, 24,     25, 30,     25, 32,
	      83, 94,     129,142,    97, 108,    145,158,
	      83, 96,     129,144,    97, 110,    145,160,
	      73, 77,     74, 77,     78, 82,     79, 82,
	      33, 36,     34, 37,     38, 41,     39, 42,
	      127,128,    127,128,    127,128,    127,128,
	      1,  14,     1,  16,     1,  14,     1,  16,
	      45, 56,     45, 58,     59, 70,     59, 72,
	      161,166,    162,166,    169,174,    170,174,
	      111,116,    111,118,    119,124,    119,126,
	      161,168,    162,168,    169,176,    170,176,
	      -1, -1,     -1, -1,     -1, -1,     -1, -1,
	      -1, -1,     -1, -1,     -1, -1,     -1, -1,
	      0,  0,      0,  0,      0,  0,      0,  0
};

static inline uint32_t bitrev32(uint32_t val)
{
	val = ((val & 0xFFFF0000) >> 16) | ((val & 0x0000FFFF) << 16);
	val = ((val & 0xFF00FF00) >>  8) | ((val & 0x00FF00FF) <<  8);
	val = ((val & 0xF0F0F0F0) >>  4) | ((val & 0x0F0F0F0F) <<  4);
	val = ((val & 0xCCCCCCCC) >>  2) | ((val & 0x33333333) <<  2);
	val = ((val & 0xAAAAAAAA) >>  1) | ((val & 0x55555555) <<  1);

	return val;
}

// Decode speech frames until the filter can run, or the address latch is idle.
// Bound control transfers so a damaged user ROM cannot monopolize core 0.
void Sp0256::micro()
{
	uint8_t immed4;
	uint8_t opcode;
	uint16_t cr;
	int ctrl_xfer;
	int repeat;
	int i, idx0, idx1;

	unsigned budget = 128;
	while (m_filt.rpt <= 0 && budget-- != 0)
	{

		if (m_halted && !m_lrq)
		{
			m_pc       = m_ald | (0x1000 << 3);

			m_halted   = 0;
			m_lrq      = 1;
			m_ald      = 0;
			for (i = 0; i < 16; i++)
				m_filt.r[i] = 0;

		}

		if (m_halted)
		{
			m_filt.rpt = 1;
			m_lrq      = 1;
			m_ald      = 0;
			for (i = 0; i < 16; i++)
				m_filt.r[i] = 0;

			return;
		}

		immed4 = getb(4);
		opcode = getb(4);
		repeat = 0;
		ctrl_xfer = 0;

		switch (opcode)
		{

			case 0x0:
			{

				if (immed4)
				{
					m_page = bitrev32(immed4) >> 13;
				}

				else
				{
					uint32_t btrg;

					btrg = m_stack;

					m_stack = 0;

					if (!btrg)
					{
						m_halted   = 1;
						m_pc       = 0;
						ctrl_xfer  = 1;
					}
					else
					{
						m_pc      = btrg;
						ctrl_xfer = 1;
					}
				}

				break;
			}

			case 0xE:
			case 0xD:
			{
				uint32_t btrg;

				btrg = m_page                     |
						(bitrev32(immed4)  >> 17) |
						(bitrev32(getb(8)) >> 21);
				ctrl_xfer = 1;

				if (opcode == 0xD)
					m_stack = (m_pc + 7) & ~7;

				m_pc = btrg;
				break;
			}

			case 0x1:
			{
				m_mode = ((immed4 & 8) >> 2) | (immed4 & 4) | ((immed4 & 3) << 4);
				break;
			}

			default:
			{
				repeat = immed4 | (m_mode & 0x30);
				break;
			}
		}
		if (opcode != 1) m_mode &= 0xF;

		if (ctrl_xfer)
		{

			continue;
		}

		if (!repeat) continue;

		m_filt.rpt = repeat + 1;

		i = (opcode << 3) | (m_mode & 6);
		idx0 = sp0256_df_idx[i++];
		idx1 = sp0256_df_idx[i  ];

		if (idx0 < 0 || idx1 < idx0) { m_halted = 1; break; }

		for (i = idx0; i <= idx1; i++)
		{
			int len, shf, delta, field, prm, clra, clr5;
			int8_t value;

			cr = sp0256_datafmt[i];

			len   = CR_LEN(cr);
			shf   = CR_SHF(cr);
			prm   = CR_PRM(cr);
			clra  = cr & CR_CLRA;
			clr5  = cr & CR_CLR5;
			delta = cr & CR_DELTA;
			field = cr & CR_FIELD;
			value = 0;

			if (clra)
			{
				for (int j = 0; j < 16; j++)
					m_filt.r[j] = 0;

				m_silent = 1;
			}

			if (clr5)
				m_filt.r[B5] = m_filt.r[F5] = 0;

			if (len)
			{
				value = getb(len);
			}
			else
			{

				continue;
			}

			if (delta)
			{
				if (value & (1 << (len - 1))) value |= -(1 << len);
			}

			if (shf)
				value = static_cast<uint8_t>(value) << shf;

			m_silent = 0;

			if (field)
			{

				m_filt.r[prm] &= ((1u << shf) - 1);
				m_filt.r[prm] |= value;

				continue;
			}

			if (delta)
			{

				m_filt.r[prm] += value;

				continue;
			}

			m_filt.r[prm] = value;

		}

		if (opcode == 0xF)
		{
			m_silent = 1;
			m_filt.r[1] = PER_PAUSE;
		}

		m_filt.regdec();

		break;
	}
}


void Sp0256::reset() {
  memset(static_cast<Sp0256State *>(this), 0, sizeof(Sp0256State));
  m_filt.rng = 1;
  m_filt.rpt = -1;
  m_lrq = 1;
  m_halted = 1;
  m_silent = 1;
  m_page = 0x1000 << 3;
  clock = 3050000;
  enabled_ = false;
  romCount_ = 0;
  queueRead_ = queueWrite_ = queueCount_ = 0;
}

uint8_t Sp0256::romByte(uint32_t address) const {
  return address >= 0x1000 && address < 0x1800 ? rom_[address - 0x1000] : 0;
}

uint32_t Sp0256::getb(int count) {
  const uint32_t address = static_cast<uint32_t>(m_pc) >> 3;
  const uint32_t data = romByte(address) | (uint32_t(romByte(address + 1)) << 8);
  const uint32_t result = (data >> (m_pc & 7)) & ((1u << count) - 1);
  m_pc = (m_pc + count) & 0x7ffff;
  return result;
}

bool Sp0256::command(uint16_t address, uint8_t data) {
  if (address >= kUspeechRomAddress && address < kUspeechRomAddress + kUspeechRomSize) {
    const uint16_t offset = address - kUspeechRomAddress;
    if (!enabled_ && offset == romCount_) rom_[romCount_++] = data;
  } else if (address == kUspeechAllophoneAddress) {
    if (enabled_ && queueCount_ < kQueueSize) {
      queue_[queueWrite_] = data & 63;
      queueWrite_ = (queueWrite_ + 1) & (kQueueSize - 1);
      ++queueCount_;
      loadNextAllophone();
    }
  } else if (address == kUspeechPitchAddress) {
    pitch = data & 1;
  } else if (address == kUspeechControlAddress) {
    switch (data) {
      case kUspeechDisable:
      case kUspeechBeginRom:
        reset();
        break;
      case kUspeechEnable:
        enabled_ = romCount_ == kUspeechRomSize;
        // The original al2.bin dump is MSB first; MAME's AL2 image has each
        // byte reversed. Normalize either published form to the sequencer.
        if (enabled_ && rom_[0] == 0x07 && rom_[1] == 0xde) {
          for (uint8_t &byte : rom_) {
            byte = ((byte & 0x55) << 1) | ((byte >> 1) & 0x55);
            byte = ((byte & 0x33) << 2) | ((byte >> 2) & 0x33);
            byte = (byte << 4) | (byte >> 4);
          }
        }
        break;
    }
  } else {
    return false;
  }
  return true;
}

void Sp0256::loadNextAllophone() {
  if (m_lrq && queueCount_ != 0) {
    m_lrq = 0;
    m_ald = queue_[queueRead_] << 4;
    queueRead_ = (queueRead_ + 1) & (kQueueSize - 1);
    --queueCount_;
  }
}

int16_t Sp0256::render() {
  int32_t output = 0;
  if (enabled_) {
    // Uspeech's switched oscillator changes both duration and pitch by ~7%.
    // Slew it over roughly 0.1 seconds, as on the analogue interface.
    const int32_t target = pitch ? 3263500 : 3050000;
    const int32_t difference = target - static_cast<int32_t>(clock);
    clock += difference / 4096 + (difference > 0 ? 1 : difference < 0 ? -1 : 0);
    phase += clock;
    if (phase >= 44100 * 312) {
      phase -= 44100 * 312;
      previous = sample;
      uint32_t position = 0;
      int16_t next = 0;
      // Frame boundaries may consume no sample. Bound damaged ROM execution.
      unsigned budget = 8;
      loadNextAllophone();
      // Keep the oscillator running between phrases without re-entering the
      // halted sequencer on every native sample.
      if (m_halted && m_lrq) {
        m_filt.rpt = 0;
      } else {
        while (position == 0 && budget-- != 0) {
          if (m_filt.rpt <= 0) micro();
          if (m_halted && m_lrq) {
            m_filt.rpt = 0;
            position = 1;
          } else {
            m_filt.update(1, &next, &position);
          }
        }
      }
      sample = next;
      loadNextAllophone();
    }
    // Interpolate native ~10 kHz samples and soften the PWM reconstruction.
    int32_t interpolated = 0;
    if (previous != 0 || sample != 0) {
      const int32_t fraction = phase / 312;
      interpolated = previous +
          static_cast<int64_t>(sample - previous) * fraction / 44100;
    }
    lowPass += (interpolated - lowPass) / 2;
    output = lowPass / 4;
  }
  return static_cast<int16_t>(output);
}

}  // namespace zx
