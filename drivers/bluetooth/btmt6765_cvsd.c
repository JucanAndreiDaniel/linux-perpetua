// SPDX-License-Identifier: GPL-2.0-only
/*
 * The CVSD voice codec of the Bluetooth Core specification, Vol 2, Part B, 9.2
 *
 * Every bit says whether the signal is above or below an estimate, which then
 * moves by a step. The step grows with runs of equal bits. There are 64000 bits
 * a second, 8 for each sample of the 8 kHz PCM signal.
 *
 * Based on the driver for the MT6785 in https://github.com/masterxq/linux.
 */

#include <linux/bits.h>
#include <linux/limits.h>
#include <linux/minmax.h>
#include <linux/string.h>
#include <linux/types.h>

#include "btmt6765.h"

/* The estimate and the step have 10 fraction bits. */
#define CVSD_FRAC	10
#define CVSD_STEP_MIN	(10 << CVSD_FRAC)
#define CVSD_STEP_MAX	(1280 << CVSD_FRAC)
#define CVSD_ACC_MIN	(S16_MIN * (1 << CVSD_FRAC))
#define CVSD_ACC_MAX	(S16_MAX << CVSD_FRAC)
#define CVSD_RUN	GENMASK(3, 0)

/*
 * A low pass at 3.7 kHz for 64 kHz, between the two sample rates. The sum of
 * each 8th tap is about 32768.
 */
static const s16 cvsd_filter[CVSD_TAPS] = {
	-7, -7, -5, 0, 10, 22, 37, 50,
	59, 59, 47, 22, -17, -66, -121, -171,
	-207, -218, -195, -133, -32, 101, 251, 397,
	514, 576, 561, 454, 253, -30, -366, -715,
	-1023, -1235, -1300, -1180, -859, -349, 307, 1036,
	1742, 2315, 2647, 2644, 2246, 1441, 273, -1156,
	-2689, -4123, -5233, -5794, -5607, -4528, -2485, 500,
	4308, 8729, 13475, 18204, 22554, 26177, 28777, 30134,
	30134, 28777, 26177, 22554, 18204, 13475, 8729, 4308,
	500, -2485, -4528, -5607, -5794, -5233, -4123, -2689,
	-1156, 273, 1441, 2246, 2644, 2647, 2315, 1742,
	1036, 307, -349, -859, -1180, -1300, -1235, -1023,
	-715, -366, -30, 253, 454, 561, 576, 514,
	397, 251, 101, -32, -133, -195, -218, -207,
	-171, -121, -66, -17, 22, 47, 59, 59,
	50, 37, 22, 10, 0, -5, -7, -7,
};

static void cvsd_state_init(struct cvsd_state *state)
{
	state->acc = 0;
	state->step = CVSD_STEP_MIN;
	state->run = 0;
}

static void cvsd_next_bit(struct cvsd_state *state, bool up)
{
	s32 acc;

	state->run = (state->run << 1 | up) & CVSD_RUN;
	if (!state->run || state->run == CVSD_RUN)
		state->step = min(state->step + CVSD_STEP_MIN, CVSD_STEP_MAX);
	else
		state->step = max(state->step - (state->step >> 10), CVSD_STEP_MIN);

	acc = up ? state->acc + state->step : state->acc - state->step;
	acc = clamp(acc, CVSD_ACC_MIN, CVSD_ACC_MAX);
	state->acc = acc - (acc >> 5);
}

void cvsd_encoder_init(struct cvsd_encoder *enc)
{
	memset(enc, 0, sizeof(*enc));
	cvsd_state_init(&enc->state);
}

void cvsd_decoder_init(struct cvsd_decoder *dec)
{
	memset(dec, 0, sizeof(*dec));
	cvsd_state_init(&dec->state);
}

/* Code @n samples to as many bytes, with the first bit in bit 0 */
void cvsd_encode(struct cvsd_encoder *enc, const s16 *in, unsigned int n, u8 *out)
{
	unsigned int i, bit, tap;
	bool up;
	s64 sum;

	for (i = 0; i < n; i++) {
		enc->in[enc->pos] = in[i];
		out[i] = 0;
		for (bit = 0; bit < CVSD_PHASES; bit++) {
			sum = 0;
			for (tap = 0; tap < ARRAY_SIZE(enc->in); tap++)
				sum += cvsd_filter[bit + tap * CVSD_PHASES] *
				       enc->in[(enc->pos - tap) % ARRAY_SIZE(enc->in)];

			up = (sum >> 15) * (1 << CVSD_FRAC) >= enc->state.acc;
			cvsd_next_bit(&enc->state, up);
			out[i] |= up << bit;
		}
		enc->pos = (enc->pos + 1) % ARRAY_SIZE(enc->in);
	}
}

/* Decode @n bytes to as many samples */
void cvsd_decode(struct cvsd_decoder *dec, const u8 *in, unsigned int n, s16 *out)
{
	unsigned int i, bit, tap;
	s64 sum;

	for (i = 0; i < n; i++) {
		for (bit = 0; bit < CVSD_PHASES; bit++) {
			cvsd_next_bit(&dec->state, in[i] & BIT(bit));
			dec->out[dec->pos] = dec->state.acc >> CVSD_FRAC;
			dec->pos = (dec->pos + 1) % CVSD_TAPS;
		}

		sum = 0;
		for (tap = 0; tap < CVSD_TAPS; tap++)
			sum += cvsd_filter[tap] *
			       dec->out[(dec->pos - 1 - tap) % CVSD_TAPS];
		out[i] = clamp(sum >> 18, S16_MIN, S16_MAX);
	}
}
