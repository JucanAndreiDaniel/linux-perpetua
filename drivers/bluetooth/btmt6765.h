/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _BTMT6765_H
#define _BTMT6765_H

#include <linux/types.h>

struct btmt6765_sco;
struct device;
struct hci_dev;
struct regmap;
struct sk_buff;

/* Voice packets, btmt6765_sco.c */
struct btmt6765_sco *btmt6765_sco_init(struct device *dev, struct hci_dev *hdev,
				       void __iomem *base,
				       struct regmap *infracfg);
void btmt6765_sco_event(struct btmt6765_sco *sco, const struct sk_buff *skb);
bool btmt6765_sco_send(struct btmt6765_sco *sco, struct sk_buff *skb);
void btmt6765_sco_stop(struct btmt6765_sco *sco);

/* The CVSD voice codec, btmt6765_cvsd.c */
#define CVSD_TAPS		128
#define CVSD_PHASES		8

struct cvsd_state {
	s32 acc;
	s32 step;
	u8 run;
};

struct cvsd_encoder {
	struct cvsd_state state;
	s16 in[CVSD_TAPS / CVSD_PHASES];
	unsigned int pos;
};

struct cvsd_decoder {
	struct cvsd_state state;
	s16 out[CVSD_TAPS];
	unsigned int pos;
};

void cvsd_encoder_init(struct cvsd_encoder *enc);
void cvsd_decoder_init(struct cvsd_decoder *dec);
void cvsd_encode(struct cvsd_encoder *enc, const s16 *in, unsigned int n, u8 *out);
void cvsd_decode(struct cvsd_decoder *dec, const u8 *in, unsigned int n, s16 *out);

#endif
