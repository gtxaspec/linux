// SPDX-License-Identifier: GPL-2.0-only
/*
 * Ingenic T10, T20, T21 and T30 internal audio codec
 *
 * One mono DAC to the headphone output, which the boards run into a speaker
 * amplifier, and one mono ADC fed by the analog microphone. The codec is the
 * I2S clock provider; the AIC gives it a 256 * rate master clock.
 *
 * The analog power-up sequences, their order and their delays are the ones
 * the codec has been brought up with so far, one set for each SoC; a bit
 * with no name is a step of such a sequence whose function is not
 * documented. The register map is the one of the T21 programming manual.
 */

#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>

#include <sound/pcm.h>
#include <sound/pcm_params.h>
#include <sound/soc.h>
#include <sound/soc-dapm.h>
#include <sound/tlv.h>

#define T20_CGR		0x000
#define T20_CACR	0x008
#define T20_CMCR	0x00c
#define T20_CDCR1	0x010
#define T20_CDCR2	0x014
#define T20_CGAINR	0x028
#define T20_CAACR	0x084
#define T20_CMICCR	0x088
#define T20_CACR2	0x08c
#define T20_CAMPCR	0x090
#define T20_CAR		0x094
#define T20_CHR		0x098
#define T20_CHCR	0x09c
#define T20_CCR		0x0a0
#define T20_CAGCCR	0x108
#define T20_CPGR	0x10c
#define T20_CSRR	0x110
#define T20_CAFG	0x124
#define T20_CCAGVR	0x130

#define T20_CACR_MONO		BIT(0)
#define T20_CACR_VALID_LEN	GENMASK(6, 5)
#define T20_CDCR1_VALID_LEN	GENMASK(6, 5)
#define T20_CGAINR_ALC		BIT(5)
#define T20_CMICCR_UNMUTE	BIT(4)
#define T20_CMICCR_BOOST	BIT(5)
#define T20_CMICCR_BOOST_GAIN	GENMASK(2, 1)
#define T20_CHR_UNMUTE		BIT(5)
#define T20_CHCR_GAIN		GENMASK(4, 0)
#define T20_CACR2_GAIN		GENMASK(4, 0)
#define T20_CAFG_ALC		BIT(6)
#define T20_CAFG_MAX_GAIN	GENMASK(5, 3)
#define T20_CSRR_RATE		GENMASK(2, 0)

/* The levels the codec has been run at so far: -3 dB out, ALC range 5 */
#define T20_HP_GAIN_DEFAULT	0x18
#define T20_ALC_MAX_DEFAULT	5

struct t20_step {
	u16 reg;
	u8 mask;
	u8 val;
	u8 delay_ms;
};

#define STEP(r, m, v, d)	{ .reg = (r), .mask = (m), .val = (v), .delay_ms = (d) }

/* The codec's I2S and DAC interface */
static const struct t20_step t20_init_head[] = {
	STEP(T20_CGR, 0x03, 0x00, 10),
	STEP(T20_CGR, 0x03, 0x03, 10),
	STEP(T20_CMCR, 0xff, 0x3e, 0),
	STEP(T20_CDCR1, 0xff, 0x10, 0),
	STEP(T20_CDCR2, 0xff, 0x0e, 0),
	STEP(T20_CHCR, GENMASK(7, 6), 1 << 6, 10),
};

/* The charge pump, one SoC at a time */

static const struct t20_step t20_init_seq[] = {
	STEP(T20_CCR, BIT(7), BIT(7), 10),
	STEP(T20_CCR, 0x7f, 0x00, 30),
	STEP(T20_CCR, 0x7f, 0x01, 30),
	STEP(T20_CCR, 0x7f, 0x03, 30),
	STEP(T20_CCR, 0x7f, 0x07, 30),
	STEP(T20_CCR, 0x7f, 0x0f, 30),
	STEP(T20_CCR, 0x7f, 0x1f, 30),
	STEP(T20_CCR, 0x7f, 0x3f, 20),
};

static const struct t20_step t10_init_seq[] = {
	STEP(T20_CCR, BIT(7), 0, 10),
	STEP(T20_CCR, 0x7f, 0x3f, 10),
	STEP(T20_CCR, 0x7f, 0x3f, 30),
	STEP(T20_CCR, 0x7f, 0x1f, 30),
	STEP(T20_CCR, 0x7f, 0x0f, 30),
	STEP(T20_CCR, 0x7f, 0x07, 30),
	STEP(T20_CCR, 0x7f, 0x03, 30),
	STEP(T20_CCR, 0x7f, 0x01, 30),
	STEP(T20_CCR, 0x7f, 0x00, 20),
};

static const struct t20_step t30_init_seq[] = {
	STEP(T20_CCR, 0x7f, 0x01, 10),
	STEP(T20_CCR, BIT(7), BIT(7), 10),
	STEP(T20_CCR, 0x7f, 0x01, 30),
	STEP(T20_CCR, 0x7f, 0x03, 30),
	STEP(T20_CCR, 0x7f, 0x07, 30),
	STEP(T20_CCR, 0x7f, 0x0f, 30),
	STEP(T20_CCR, 0x7f, 0x1f, 30),
	STEP(T20_CCR, 0x7f, 0x3f, 30),
	STEP(T20_CCR, 0x7f, 0x01, 20),
};

/*
 * The microphone path is brought up once, with the codec: its bias and
 * reference need time to settle, and whatever is sampled while they ramp has
 * a decaying offset. The same writes, without the delays, start a stream.
 */
static const struct t20_step t20_adc_seq[] = {
	STEP(T20_CACR, T20_CACR_VALID_LEN, 0, 10),
	STEP(T20_CACR, GENMASK(4, 3), 0x02 << 3, 10),
	STEP(T20_CACR, T20_CACR_MONO, T20_CACR_MONO, 10),
	STEP(T20_CMCR, 0xff, 0x3e, 10),
	STEP(T20_CACR2, T20_CACR2_GAIN, 0x0c, 10),
	STEP(T20_CACR2, BIT(5), BIT(5), 10),
	STEP(T20_CAACR, BIT(7), BIT(7), 10),
	STEP(T20_CAACR, BIT(6), BIT(6), 10),
	STEP(T20_CAACR, 0x07, 0x06, 10),
	STEP(T20_CAMPCR, BIT(7), BIT(7), 10),
	STEP(T20_CMICCR, BIT(6), BIT(6), 10),
	STEP(T20_CMICCR, BIT(0), BIT(0), 10),
	STEP(T20_CAMPCR, BIT(6), BIT(6), 10),
	STEP(T20_CAMPCR, BIT(5), BIT(5), 10),
	STEP(T20_CMICCR, BIT(1), BIT(1), 10),
	STEP(T20_CMICCR, T20_CMICCR_UNMUTE, T20_CMICCR_UNMUTE, 10),
	STEP(T20_CAACR, BIT(5), BIT(5), 10),
	STEP(T20_CACR2, T20_CACR2_GAIN, 0x13, 10),
	STEP(T20_CMICCR, T20_CMICCR_BOOST, T20_CMICCR_BOOST, 10),
};

static const struct t20_step t30_adc_seq[] = {
	STEP(T20_CACR, T20_CACR_VALID_LEN, 0, 10),
	STEP(T20_CACR, GENMASK(4, 3), 0x02 << 3, 10),
	STEP(T20_CACR, T20_CACR_MONO, T20_CACR_MONO, 10),
	STEP(T20_CACR, BIT(7), BIT(7), 10),
	STEP(T20_CMCR, 0xff, 0x3e, 10),
	STEP(T20_CAACR, BIT(7), BIT(7), 10),
	STEP(T20_CAACR, BIT(6), BIT(6), 10),
	STEP(T20_CAACR, 0x07, 0x07, 10),
	STEP(T20_CAMPCR, BIT(7), BIT(7), 10),
	STEP(T20_CAACR, BIT(4), BIT(4), 10),
	STEP(T20_CMICCR, BIT(0), BIT(0), 10),
	STEP(T20_CAMPCR, BIT(6), BIT(6), 10),
	STEP(T20_CAACR, BIT(3), BIT(3), 10),
	STEP(T20_CAMPCR, BIT(4), BIT(4), 10),
	STEP(T20_CMICCR, BIT(6), BIT(6), 10),
	STEP(T20_CACR2, BIT(5), BIT(5), 10),
	STEP(T20_CMICCR, BIT(3), BIT(3), 10),
	STEP(T20_CMICCR, T20_CMICCR_BOOST_GAIN, 1 << 1, 10),
	STEP(T20_CACR2, T20_CACR2_GAIN, 0x10, 10),
	STEP(T20_CAACR, BIT(5), BIT(5), 10),
	STEP(T20_CAGCCR, BIT(4), BIT(4), 10),
	STEP(T20_CMICCR, T20_CMICCR_UNMUTE, T20_CMICCR_UNMUTE, 10),
};

static const struct t20_step t20_dac_seq[] = {
	STEP(T20_CAACR, GENMASK(7, 6), 0x3 << 6, 10),
	STEP(T20_CAR, BIT(6), BIT(6), 10),
	STEP(T20_CAR, BIT(5), BIT(5), 10),
	/* Pop suppression */
	STEP(T20_CHCR, GENMASK(7, 6), 0x2 << 6, 10),
	STEP(T20_CAR, BIT(3), BIT(3), 10),
	STEP(T20_CAR, BIT(2), BIT(2), 10),
	STEP(T20_CAR, BIT(1), BIT(1), 10),
	STEP(T20_CAR, BIT(0), BIT(0), 10),
	STEP(T20_CHR, BIT(7), BIT(7), 10),
	STEP(T20_CHR, BIT(6), BIT(6), 10),
};

static const struct t20_step t30_dac_seq[] = {
	STEP(T20_CAACR, BIT(7), BIT(7), 10),
	STEP(T20_CAR, BIT(5), BIT(5), 10),
	STEP(T20_CAR, BIT(3), BIT(3), 10),
	STEP(T20_CAR, BIT(2), BIT(2), 10),
	STEP(T20_CAR, BIT(1), BIT(1), 10),
	STEP(T20_CAR, BIT(0), BIT(0), 10),
	/* Pop suppression */
	STEP(T20_CHCR, GENMASK(7, 6), 0x2 << 6, 10),
	STEP(T20_CHR, BIT(7), BIT(7), 10),
	STEP(T20_CHR, BIT(6), BIT(6), 10),
};

static const struct t20_step t20_dac_off_seq[] = {
	STEP(T20_CAR, GENMASK(3, 0), 0, 10),
};

/* The ADC gain scale: the T21 manual's CACR2.Alcgain and CMICCR.Micgain */
static DECLARE_TLV_DB_SCALE(t20_hp_tlv, -3900, 150, 0);
static DECLARE_TLV_DB_SCALE(t20_alc_tlv, -1800, 150, 0);
static DECLARE_TLV_DB_SCALE(t20_boost_tlv, 0, 2000, 0);
static DECLARE_TLV_DB_SCALE(t20_alc_max_tlv, -1350, 600, 0);
static DECLARE_TLV_DB_SCALE(t20_alc_min_tlv, -1800, 600, 0);

struct t20_info {
	const struct t20_step *init_seq;
	unsigned int n_init;
	const struct t20_step *adc_seq;
	unsigned int n_adc;
	/* The CAMPCR bits that power the ADC path for a stream */
	u8 adc_on;
	u8 adc_off;
	const struct t20_step *dac_seq;
	unsigned int n_dac;
	const struct t20_step *dac_off_seq;
	unsigned int n_dac_off;

	/* The microphone boost: one 20 dB step, or a 2-bit field of CMICCR */
	const struct snd_kcontrol_new *boost;
	/* The capture gain: the ALC gain field, and with it the PGA gain one */
	const struct snd_kcontrol_new *capture;
};

static const struct snd_kcontrol_new t20_capture =
	SOC_SINGLE_TLV("Capture Volume", T20_CACR2, 0, 0x1f, 0, t20_alc_tlv);

static const struct snd_kcontrol_new t21_capture;

static const struct snd_kcontrol_new t20_boost = SOC_SINGLE_TLV("Mic Boost Volume",
		T20_CMICCR, 5, 1, 0, t20_boost_tlv);
static const struct snd_kcontrol_new t30_boost = SOC_SINGLE("Mic Boost Volume",
		T20_CMICCR, 1, 3, 0);

#define T20_SEQ(n)	.n##_seq = t20_##n##_seq, .n_##n = ARRAY_SIZE(t20_##n##_seq)

static const struct t20_info t20_info = {
	T20_SEQ(init), T20_SEQ(adc), T20_SEQ(dac), T20_SEQ(dac_off),
	.adc_on = GENMASK(7, 5), .adc_off = GENMASK(7, 5),
	.boost = &t20_boost, .capture = &t20_capture,
};

static const struct t20_info t10_info = {
	.init_seq = t10_init_seq, .n_init = ARRAY_SIZE(t10_init_seq),
	.adc_seq = t20_adc_seq, .n_adc = ARRAY_SIZE(t20_adc_seq),
	.dac_seq = t20_dac_seq, .n_dac = ARRAY_SIZE(t20_dac_seq),
	.dac_off_seq = t20_dac_off_seq, .n_dac_off = ARRAY_SIZE(t20_dac_off_seq),
	.adc_on = GENMASK(7, 5), .adc_off = GENMASK(7, 5),
	.boost = &t20_boost, .capture = &t20_capture,
};

static const struct t20_info t21_info = {
	.init_seq = t30_init_seq, .n_init = ARRAY_SIZE(t30_init_seq),
	.adc_seq = t30_adc_seq, .n_adc = ARRAY_SIZE(t30_adc_seq),
	.dac_seq = t30_dac_seq, .n_dac = ARRAY_SIZE(t30_dac_seq),
	.dac_off_seq = t20_dac_off_seq, .n_dac_off = ARRAY_SIZE(t20_dac_off_seq),
	.adc_on = BIT(7) | BIT(6) | BIT(4), .adc_off = GENMASK(6, 5),
	.boost = &t30_boost, .capture = &t21_capture,
};

static const struct t20_info t30_info = {
	.init_seq = t30_init_seq, .n_init = ARRAY_SIZE(t30_init_seq),
	.adc_seq = t30_adc_seq, .n_adc = ARRAY_SIZE(t30_adc_seq),
	.dac_seq = t30_dac_seq, .n_dac = ARRAY_SIZE(t30_dac_seq),
	.dac_off_seq = t20_dac_off_seq, .n_dac_off = ARRAY_SIZE(t20_dac_off_seq),
	/* The ADC reference stays powered, so the next capture starts clean */
	.adc_on = BIT(7) | BIT(6) | BIT(4), .adc_off = GENMASK(6, 5),
	.boost = &t30_boost, .capture = &t20_capture,
};

/* The fields of the registers a user can set, kept across a suspend */
static const struct {
	u16 reg;
	u8 mask;
} t20_saved_fields[] = {
	{ T20_CHCR, T20_CHCR_GAIN },
	{ T20_CHR, T20_CHR_UNMUTE },
	{ T20_CACR2, T20_CACR2_GAIN },
	{ T20_CPGR, T20_CACR2_GAIN },
	{ T20_CMICCR, T20_CMICCR_UNMUTE | T20_CMICCR_BOOST | T20_CMICCR_BOOST_GAIN },
	{ T20_CGAINR, T20_CGAINR_ALC },
	{ T20_CAFG, T20_CAFG_ALC | T20_CAFG_MAX_GAIN | GENMASK(2, 0) },
};

struct t20_codec {
	struct regmap *regmap;
	struct clk *clk;
	struct gpio_desc *spk_en;
	const struct t20_info *info;
	struct mutex lock;	/* the one-time power-up */
	bool powered;
	bool restore;
	u8 saved[ARRAY_SIZE(t20_saved_fields)];
};

/*
 * On the T21 the CACR2 gain alone does not move the capture level; the
 * PGA gain register, with the same scale, is written along with it.
 */
static int t21_capture_get(struct snd_kcontrol *kcontrol,
			   struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component = snd_kcontrol_chip(kcontrol);
	struct t20_codec *t20 = snd_soc_component_get_drvdata(component);
	unsigned int val;

	regmap_read(t20->regmap, T20_CACR2, &val);
	ucontrol->value.integer.value[0] = val & T20_CACR2_GAIN;

	return 0;
}

static int t21_capture_put(struct snd_kcontrol *kcontrol,
			   struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component = snd_kcontrol_chip(kcontrol);
	struct t20_codec *t20 = snd_soc_component_get_drvdata(component);
	unsigned int val = ucontrol->value.integer.value[0] & T20_CACR2_GAIN;
	bool changed = false;
	int ret;

	ret = regmap_update_bits_check(t20->regmap, T20_CACR2, T20_CACR2_GAIN,
				       val, &changed);
	if (ret)
		return ret;

	regmap_update_bits(t20->regmap, T20_CPGR, T20_CACR2_GAIN, val);

	return changed;
}

static const struct snd_kcontrol_new t21_capture =
	SOC_SINGLE_EXT_TLV("Capture Volume", SND_SOC_NOPM, 0, 0x1f, 0,
			   t21_capture_get, t21_capture_put, t20_alc_tlv);

static void t20_run(struct t20_codec *t20, const struct t20_step *seq,
		    unsigned int n, bool delays)
{
	unsigned int i;

	for (i = 0; i < n; i++) {
		regmap_update_bits(t20->regmap, seq[i].reg, seq[i].mask,
				   seq[i].val);
		if (delays && seq[i].delay_ms)
			msleep(seq[i].delay_ms);
	}
}

/*
 * The ALC is on when the AGC function is selected and the PGA gain follows
 * it: two registers, one switch.
 */
static int t20_alc_get(struct snd_kcontrol *kcontrol,
		       struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component = snd_kcontrol_chip(kcontrol);
	struct t20_codec *t20 = snd_soc_component_get_drvdata(component);
	unsigned int val;

	regmap_read(t20->regmap, T20_CAFG, &val);
	ucontrol->value.integer.value[0] = !!(val & T20_CAFG_ALC);

	return 0;
}

static int t20_alc_put(struct snd_kcontrol *kcontrol,
		       struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component = snd_kcontrol_chip(kcontrol);
	struct t20_codec *t20 = snd_soc_component_get_drvdata(component);
	unsigned int on = !!ucontrol->value.integer.value[0];
	bool changed = false;
	int ret;

	ret = regmap_update_bits_check(t20->regmap, T20_CAFG, T20_CAFG_ALC,
				       on ? T20_CAFG_ALC : 0, &changed);
	if (ret)
		return ret;

	regmap_update_bits(t20->regmap, T20_CGAINR, T20_CGAINR_ALC,
			   on ? T20_CGAINR_ALC : 0);

	return changed;
}

static const struct snd_kcontrol_new t20_controls[] = {
	SOC_SINGLE_TLV("Playback Volume", T20_CHCR, 0, 0x1f, 0, t20_hp_tlv),
	SOC_SINGLE("Playback Switch", T20_CHR, 5, 1, 0),
	SOC_SINGLE("Capture Switch", T20_CMICCR, 4, 1, 0),
	SOC_SINGLE_EXT("ALC Switch", SND_SOC_NOPM, 0, 1, 0, t20_alc_get,
		       t20_alc_put),
	SOC_SINGLE_TLV("ALC Max Gain Volume", T20_CAFG, 3, 7, 0,
		       t20_alc_max_tlv),
	SOC_SINGLE_TLV("ALC Min Gain Volume", T20_CAFG, 0, 7, 0,
		       t20_alc_min_tlv),
};

static int t20_dac_event(struct snd_soc_dapm_widget *w,
			 struct snd_kcontrol *kcontrol, int event)
{
	struct snd_soc_component *component =
		snd_soc_dapm_to_component(w->dapm);
	struct t20_codec *t20 = snd_soc_component_get_drvdata(component);

	switch (event) {
	case SND_SOC_DAPM_PRE_PMU:
		t20_run(t20, t20->info->dac_seq, t20->info->n_dac, true);
		gpiod_set_value_cansleep(t20->spk_en, 1);
		break;
	case SND_SOC_DAPM_POST_PMD:
		gpiod_set_value_cansleep(t20->spk_en, 0);
		t20_run(t20, t20->info->dac_off_seq, t20->info->n_dac_off, true);
		break;
	}

	return 0;
}

static int t20_adc_event(struct snd_soc_dapm_widget *w,
			 struct snd_kcontrol *kcontrol, int event)
{
	struct snd_soc_component *component =
		snd_soc_dapm_to_component(w->dapm);
	struct t20_codec *t20 = snd_soc_component_get_drvdata(component);

	switch (event) {
	case SND_SOC_DAPM_PRE_PMU:
		/* The controls keep the gains: only the power is replayed */
		regmap_update_bits(t20->regmap, T20_CAMPCR, t20->info->adc_on,
				   t20->info->adc_on);
		break;
	case SND_SOC_DAPM_POST_PMD:
		regmap_update_bits(t20->regmap, T20_CAMPCR, t20->info->adc_off, 0);
		usleep_range(10000, 11000);
		break;
	}

	return 0;
}

static const struct snd_soc_dapm_widget t20_widgets[] = {
	SND_SOC_DAPM_DAC_E("DAC", "Playback", SND_SOC_NOPM, 0, 0,
			   t20_dac_event,
			   SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMD),
	SND_SOC_DAPM_OUTPUT("HPOUT"),
	SND_SOC_DAPM_ADC_E("ADC", "Capture", SND_SOC_NOPM, 0, 0,
			   t20_adc_event,
			   SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMD),
	SND_SOC_DAPM_INPUT("MIC"),
};

static const struct snd_soc_dapm_route t20_routes[] = {
	{ "HPOUT", NULL, "DAC" },
	{ "ADC", NULL, "MIC" },
};

/* The analog part needs the master clock the AIC supplies while a stream runs */
static void t20_power_up(struct t20_codec *t20)
{
	const struct t20_info *info = t20->info;

	t20_run(t20, t20_init_head, ARRAY_SIZE(t20_init_head), true);
	t20_run(t20, info->init_seq, info->n_init, true);
	t20_run(t20, info->adc_seq, info->n_adc, true);
	regmap_update_bits(t20->regmap, T20_CHR, T20_CHR_UNMUTE, T20_CHR_UNMUTE);
	regmap_update_bits(t20->regmap, T20_CHCR, T20_CHCR_GAIN,
			   T20_HP_GAIN_DEFAULT);
	regmap_update_bits(t20->regmap, T20_CMICCR, T20_CMICCR_UNMUTE,
			   T20_CMICCR_UNMUTE);
	regmap_update_bits(t20->regmap, T20_CAFG, T20_CAFG_MAX_GAIN,
			   T20_ALC_MAX_DEFAULT << 3);
}

static const unsigned int t20_rates[] = {
	8000, 12000, 16000, 24000, 32000, 44100, 48000, 96000,
};

/* CSRR codes, in the order of t20_rates */
static const u8 t20_rate_codes[] = { 7, 6, 5, 4, 3, 2, 1, 0 };

static const struct snd_pcm_hw_constraint_list t20_rate_constraint = {
	.count = ARRAY_SIZE(t20_rates),
	.list = t20_rates,
};

static int t20_startup(struct snd_pcm_substream *substream,
		       struct snd_soc_dai *dai)
{
	struct t20_codec *t20 = snd_soc_component_get_drvdata(dai->component);

	mutex_lock(&t20->lock);
	if (!t20->powered) {
		t20_power_up(t20);
		t20->powered = true;
	}
	mutex_unlock(&t20->lock);

	return snd_pcm_hw_constraint_list(substream->runtime, 0,
					  SNDRV_PCM_HW_PARAM_RATE,
					  &t20_rate_constraint);
}

static int t20_hw_params(struct snd_pcm_substream *substream,
			 struct snd_pcm_hw_params *params,
			 struct snd_soc_dai *dai)
{
	struct t20_codec *t20 = snd_soc_component_get_drvdata(dai->component);
	bool playback = substream->stream == SNDRV_PCM_STREAM_PLAYBACK;
	unsigned int len, i;

	switch (params_format(params)) {
	case SNDRV_PCM_FORMAT_S16_LE:
		len = 0;
		break;
	case SNDRV_PCM_FORMAT_S20_LE:
		len = 1;
		break;
	case SNDRV_PCM_FORMAT_S24_LE:
		len = 2;
		break;
	default:
		return -EINVAL;
	}

	if (playback)
		regmap_update_bits(t20->regmap, T20_CDCR1, T20_CDCR1_VALID_LEN,
				   FIELD_PREP(T20_CDCR1_VALID_LEN, len));
	else
		regmap_update_bits(t20->regmap, T20_CACR,
				   T20_CACR_VALID_LEN | T20_CACR_MONO,
				   FIELD_PREP(T20_CACR_VALID_LEN, len) |
				   T20_CACR_MONO);

	for (i = 0; i < ARRAY_SIZE(t20_rates); i++)
		if (t20_rates[i] == params_rate(params))
			break;
	if (i == ARRAY_SIZE(t20_rates))
		return -EINVAL;

	regmap_update_bits(t20->regmap, T20_CSRR, T20_CSRR_RATE,
			   t20_rate_codes[i]);

	return 0;
}

static int t20_set_fmt(struct snd_soc_dai *dai, unsigned int fmt)
{
	if ((fmt & SND_SOC_DAIFMT_CLOCK_PROVIDER_MASK) != SND_SOC_DAIFMT_CBP_CFP)
		return -EINVAL;
	if ((fmt & SND_SOC_DAIFMT_FORMAT_MASK) != SND_SOC_DAIFMT_I2S)
		return -EINVAL;
	if ((fmt & SND_SOC_DAIFMT_INV_MASK) != SND_SOC_DAIFMT_NB_NF)
		return -EINVAL;

	return 0;
}

static const struct snd_soc_dai_ops t20_dai_ops = {
	.startup = t20_startup,
	.hw_params = t20_hw_params,
	.set_fmt = t20_set_fmt,
};

#define T20_FORMATS (SNDRV_PCM_FMTBIT_S16_LE | SNDRV_PCM_FMTBIT_S20_LE | \
		     SNDRV_PCM_FMTBIT_S24_LE)

static struct snd_soc_dai_driver t20_dai = {
	.name = "t20-hifi",
	.playback = {
		.stream_name = "Playback",
		.channels_min = 1,
		.channels_max = 1,
		.rates = SNDRV_PCM_RATE_KNOT,
		.rate_min = 8000,
		.rate_max = 96000,
		.formats = T20_FORMATS,
	},
	.capture = {
		.stream_name = "Capture",
		.channels_min = 1,
		.channels_max = 1,
		.rates = SNDRV_PCM_RATE_KNOT,
		.rate_min = 8000,
		.rate_max = 96000,
		.formats = T20_FORMATS,
	},
	.ops = &t20_dai_ops,
	.symmetric_rate = 1,
};

static int t20_component_probe(struct snd_soc_component *component)
{
	struct t20_codec *t20 = snd_soc_component_get_drvdata(component);

	int ret;

	ret = snd_soc_add_component_controls(component, t20->info->boost, 1);
	if (ret)
		return ret;

	return snd_soc_add_component_controls(component, t20->info->capture, 1);
}

static void t20_component_remove(struct snd_soc_component *component)
{
	struct t20_codec *t20 = snd_soc_component_get_drvdata(component);

	gpiod_set_value_cansleep(t20->spk_en, 0);
}

/*
 * The amplifier goes off and the controls' fields are kept. The analog part
 * is brought up again, with its delays, when the next stream opens.
 */
static int t20_suspend(struct snd_soc_component *component)
{
	struct t20_codec *t20 = snd_soc_component_get_drvdata(component);
	unsigned int i, val;

	gpiod_set_value_cansleep(t20->spk_en, 0);

	mutex_lock(&t20->lock);
	if (t20->powered) {
		for (i = 0; i < ARRAY_SIZE(t20_saved_fields); i++) {
			regmap_read(t20->regmap, t20_saved_fields[i].reg, &val);
			t20->saved[i] = val & t20_saved_fields[i].mask;
		}
		t20->powered = false;
		t20->restore = true;
	}
	mutex_unlock(&t20->lock);

	clk_disable_unprepare(t20->clk);

	return 0;
}

static int t20_resume(struct snd_soc_component *component)
{
	struct t20_codec *t20 = snd_soc_component_get_drvdata(component);
	unsigned int i;
	int ret;

	ret = clk_prepare_enable(t20->clk);
	if (ret)
		return ret;

	mutex_lock(&t20->lock);
	if (t20->restore) {
		t20_power_up(t20);
		t20->powered = true;
		for (i = 0; i < ARRAY_SIZE(t20_saved_fields); i++)
			regmap_update_bits(t20->regmap, t20_saved_fields[i].reg,
					   t20_saved_fields[i].mask,
					   t20->saved[i]);
		t20->restore = false;
	}
	mutex_unlock(&t20->lock);

	return 0;
}

static const struct snd_soc_component_driver t20_component = {
	.probe			= t20_component_probe,
	.remove			= t20_component_remove,
	.suspend		= t20_suspend,
	.resume			= t20_resume,
	.controls		= t20_controls,
	.num_controls		= ARRAY_SIZE(t20_controls),
	.dapm_widgets		= t20_widgets,
	.num_dapm_widgets	= ARRAY_SIZE(t20_widgets),
	.dapm_routes		= t20_routes,
	.num_dapm_routes	= ARRAY_SIZE(t20_routes),
};

static const struct regmap_config t20_regmap_config = {
	.reg_bits = 32,
	.reg_stride = 4,
	.val_bits = 32,
	.max_register = T20_CCAGVR,
};

static int t20_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct t20_codec *t20;
	void __iomem *regs;
	int ret;

	t20 = devm_kzalloc(dev, sizeof(*t20), GFP_KERNEL);
	if (!t20)
		return -ENOMEM;

	t20->info = device_get_match_data(dev);
	mutex_init(&t20->lock);

	regs = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(regs))
		return PTR_ERR(regs);

	t20->regmap = devm_regmap_init_mmio(dev, regs, &t20_regmap_config);
	if (IS_ERR(t20->regmap))
		return PTR_ERR(t20->regmap);

	t20->spk_en = devm_gpiod_get_optional(dev, "spk", GPIOD_OUT_LOW);
	if (IS_ERR(t20->spk_en))
		return dev_err_probe(dev, PTR_ERR(t20->spk_en),
				     "speaker enable gpio\n");

	t20->clk = devm_clk_get_enabled(dev, "aic");
	if (IS_ERR(t20->clk))
		return dev_err_probe(dev, PTR_ERR(t20->clk), "aic clock\n");

	platform_set_drvdata(pdev, t20);

	ret = devm_snd_soc_register_component(dev, &t20_component, &t20_dai, 1);
	if (ret)
		return dev_err_probe(dev, ret, "registering the component\n");

	return 0;
}

static const struct of_device_id t20_of_match[] = {
	{ .compatible = "ingenic,t10-acodec", .data = &t10_info },
	{ .compatible = "ingenic,t20-acodec", .data = &t20_info },
	{ .compatible = "ingenic,t21-acodec", .data = &t21_info },
	{ .compatible = "ingenic,t30-acodec", .data = &t30_info },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, t20_of_match);

static struct platform_driver t20_driver = {
	.probe = t20_probe,
	.driver = {
		.name = "t20-codec",
		.of_match_table = t20_of_match,
	},
};
module_platform_driver(t20_driver);

MODULE_DESCRIPTION("Ingenic T10, T20, T21 and T30 internal audio codec driver");
MODULE_LICENSE("GPL");
