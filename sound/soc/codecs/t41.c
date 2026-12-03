// SPDX-License-Identifier: GPL-2.0-only
/*
 * Ingenic T41 internal audio codec
 *
 * One DAC to the headphone output, which the boards run into a speaker
 * amplifier, and one ADC fed by the left analog microphone. The codec is
 * the I2S clock provider; the AIC gives it a 256 * rate master clock.
 *
 * The register file is its own. The analog power-up sequences, their order
 * and their delays are the ones the codec has been brought up with so far; a
 * bit with no name is a step of such a sequence whose function is not
 * documented.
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

#define T41_CGR		0x000
#define T41_CACR	0x008
#define T41_CACR1	0x00c
#define T41_CDCR	0x010
#define T41_CDLCBMSR	0x01c
#define T41_CGAINR	0x028
#define T41_CDBCR	0x080
#define T41_CCR		0x084
#define T41_CAACR	0x088
#define T41_CMICCR	0x08c
#define T41_CMICGAINR	0x090
#define T41_CAEC	0x094
#define T41_CALCGR	0x098
#define T41_CANACR	0x0a0
#define T41_CANACR1	0x0a4
#define T41_CHR		0x0a8
#define T41_CHPOUTLGR	0x0ac
#define T41_CPGR	0x10c
#define T41_CSRR	0x110
#define T41_CAFG	0x124

#define T41_CACR_VALID_LEN	GENMASK(6, 5)
#define T41_CDCR_VALID_LEN	GENMASK(6, 5)
#define T41_CMICCR_UNMUTE	BIT(7)
#define T41_CMICGAINR_BOOST	GENMASK(7, 6)
#define T41_CALCGR_GAIN		GENMASK(4, 0)
#define T41_CHR_UNMUTE		BIT(6)
#define T41_CHPOUTLGR_GAIN	GENMASK(4, 0)
#define T41_CGAINR_ALC		BIT(4)
#define T41_CAFG_ALC		BIT(6)
#define T41_CSRR_RATE		GENMASK(2, 0)

/* The levels the codec has been run at so far */
#define T41_HP_GAIN_DEFAULT	0x18
#define T41_ALC_GAIN_DEFAULT	0x1f
#define T41_BOOST_DEFAULT	3

struct t41_step {
	u16 reg;
	u8 mask;
	u8 val;
	u8 delay_ms;
};

#define STEP(r, m, v, d)	{ .reg = (r), .mask = (m), .val = (v), .delay_ms = (d) }

static const struct t41_step t41_init_seq[] = {
	STEP(T41_CGR, 0x03, 0x00, 1),
	STEP(T41_CGR, 0x03, 0x03, 1),
	/* The DC voltage of the DAC output */
	STEP(T41_CANACR1, 0x30, 0x10, 1),
	STEP(T41_CCR, 0xff, 0x01, 1),
	STEP(T41_CDBCR, BIT(6), BIT(6), 1),
	/* The charge pump is brought up one step at a time */
	STEP(T41_CCR, 0xff, 0x01, 20),
	STEP(T41_CCR, 0xff, 0x03, 20),
	STEP(T41_CCR, 0xff, 0x07, 20),
	STEP(T41_CCR, 0xff, 0x0f, 20),
	STEP(T41_CCR, 0xff, 0x1f, 20),
	STEP(T41_CCR, 0xff, 0x3f, 20),
	STEP(T41_CCR, 0xff, 0x7f, 20),
	STEP(T41_CCR, 0xff, 0xff, 20),
	STEP(T41_CAACR, BIT(5), BIT(5), 10),
	STEP(T41_CCR, 0xff, 0x02, 20),
	{ /* sentinel */ }
};

/* The mute, gain and ALC fields a user can set are written with the codec */
static const struct t41_step t41_adc_seq[] = {
	STEP(T41_CACR, GENMASK(4, 3), 0x02 << 3, 0),
	STEP(T41_CACR, BIT(7), 0, 0),
	STEP(T41_CACR1, GENMASK(5, 0), 0x3e, 0),
	STEP(T41_CAACR, BIT(4), BIT(4), 0),
	STEP(T41_CAACR, BIT(3), BIT(3), 0),
	STEP(T41_CAACR, GENMASK(2, 0), 0x04, 0),
	STEP(T41_CMICCR, BIT(5), BIT(5), 0),
	STEP(T41_CAEC, BIT(4), BIT(4), 0),
	STEP(T41_CAEC, BIT(5), BIT(5), 0),
	STEP(T41_CANACR, BIT(6), BIT(6), 0),
	STEP(T41_CANACR, BIT(5), BIT(5), 10),
	STEP(T41_CANACR, BIT(4), BIT(4), 0),
	STEP(T41_CANACR, BIT(7), BIT(7), 0),
	STEP(T41_CMICCR, BIT(6), BIT(6), 0),
	STEP(T41_CMICCR, BIT(4), BIT(4), 0),
	STEP(T41_CPGR, GENMASK(5, 0), 0x3f, 0),
	STEP(T41_CMICGAINR, GENMASK(3, 0), 0x03, 0),
	STEP(T41_CGAINR, GENMASK(3, 2), 0x03 << 2, 1),
	{ /* sentinel */ }
};

static const struct t41_step t41_adc_off_seq[] = {
	STEP(T41_CMICCR, BIT(4), 0, 0),
	STEP(T41_CANACR, BIT(5), 0, 0),
	STEP(T41_CANACR, BIT(6), 0, 0),
	STEP(T41_CAEC, BIT(5), 0, 0),
	STEP(T41_CAEC, BIT(4), 0, 0),
	STEP(T41_CMICCR, BIT(5), 0, 0),
	STEP(T41_CAACR, BIT(4), 0, 0),
	STEP(T41_CANACR, BIT(4), 0, 0),
	STEP(T41_CANACR, BIT(7), 0, 0),
	STEP(T41_CMICCR, BIT(6), 0, 0),
	STEP(T41_CGAINR, GENMASK(3, 2), 0, 0),
	{ /* sentinel */ }
};

/* The headphone mute and gain belong to the controls */
static const struct t41_step t41_dac_seq[] = {
	STEP(T41_CDCR, GENMASK(4, 3), 0x02 << 3, 0),
	STEP(T41_CACR1, GENMASK(7, 6), 0x03 << 6, 0),
	STEP(T41_CANACR1, BIT(7), BIT(7), 0),
	STEP(T41_CANACR1, BIT(6), BIT(6), 0),
	/* Pop suppression */
	STEP(T41_CANACR1, GENMASK(5, 4), 0x02 << 4, 0),
	STEP(T41_CHR, BIT(4), BIT(4), 0),
	STEP(T41_CHR, BIT(5), BIT(5), 0),
	STEP(T41_CANACR1, BIT(3), BIT(3), 0),
	STEP(T41_CANACR1, BIT(2), BIT(2), 0),
	STEP(T41_CANACR1, BIT(1), BIT(1), 10),
	STEP(T41_CANACR1, BIT(0), BIT(0), 0),
	STEP(T41_CCR, 0xff, 0x01, 0),
	{ /* sentinel */ }
};

/* After the amplifier is on */
static const struct t41_step t41_dac_post_seq[] = {
	STEP(T41_CDLCBMSR, BIT(0), 0, 0),
	{ /* sentinel */ }
};

/* The gain goes to zero first, so that the driver is quiet while it goes off */
static const struct t41_step t41_dac_off_seq[] = {
	STEP(T41_CHPOUTLGR, T41_CHPOUTLGR_GAIN, 0, 0),
	STEP(T41_CHR, T41_CHR_UNMUTE, 0, 0),
	STEP(T41_CHR, BIT(5), 0, 0),
	STEP(T41_CHR, BIT(4), 0, 0),
	STEP(T41_CANACR1, BIT(1), 0, 0),
	STEP(T41_CANACR1, BIT(2), 0, 0),
	STEP(T41_CANACR1, BIT(3), 0, 0),
	STEP(T41_CANACR1, GENMASK(5, 4), 0x01 << 4, 0),
	STEP(T41_CANACR1, BIT(6), 0, 0),
	STEP(T41_CANACR1, BIT(7), 0, 0),
	STEP(T41_CANACR1, BIT(0), 0, 0),
	{ /* sentinel */ }
};

/* The fields of the registers a user can set, kept across a suspend */
static const struct {
	u16 reg;
	u8 mask;
} t41_saved_fields[] = {
	{ T41_CHPOUTLGR, T41_CHPOUTLGR_GAIN },
	{ T41_CALCGR, T41_CALCGR_GAIN },
	{ T41_CMICCR, T41_CMICCR_UNMUTE },
	{ T41_CMICGAINR, T41_CMICGAINR_BOOST },
	{ T41_CGAINR, T41_CGAINR_ALC },
	{ T41_CAFG, T41_CAFG_ALC },
};

struct t41_codec {
	struct regmap *regmap;
	struct clk *clk;
	struct gpio_desc *spk_en;
	struct mutex lock;	/* the one-time power-up, the headphone mute */
	bool powered;
	bool restore;
	bool dac_on;
	bool hp_muted;
	u8 saved[ARRAY_SIZE(t41_saved_fields)];
};

static void t41_run(struct t41_codec *t41, const struct t41_step *seq)
{
	for (; seq->mask; seq++) {
		regmap_update_bits(t41->regmap, seq->reg, seq->mask, seq->val);
		if (seq->delay_ms)
			msleep(seq->delay_ms);
	}
}

static DECLARE_TLV_DB_SCALE(t41_hp_tlv, -3900, 150, 0);
static DECLARE_TLV_DB_SCALE(t41_alc_tlv, -1800, 150, 0);

/* The power-up sequence sets the driver's mute, so the control's state is kept here */
static int t41_hp_switch_get(struct snd_kcontrol *kcontrol,
			     struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component = snd_kcontrol_chip(kcontrol);
	struct t41_codec *t41 = snd_soc_component_get_drvdata(component);

	ucontrol->value.integer.value[0] = !t41->hp_muted;

	return 0;
}

static int t41_hp_switch_put(struct snd_kcontrol *kcontrol,
			     struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component = snd_kcontrol_chip(kcontrol);
	struct t41_codec *t41 = snd_soc_component_get_drvdata(component);
	bool muted = !ucontrol->value.integer.value[0];
	bool changed;

	mutex_lock(&t41->lock);
	changed = muted != t41->hp_muted;
	t41->hp_muted = muted;
	if (changed && t41->dac_on)
		regmap_update_bits(t41->regmap, T41_CHR, T41_CHR_UNMUTE,
				   muted ? 0 : T41_CHR_UNMUTE);
	mutex_unlock(&t41->lock);

	return changed;
}

/*
 * The ALC is on when the AGC function is selected and the PGA gain follows
 * it: two registers, one switch.
 */
static int t41_alc_get(struct snd_kcontrol *kcontrol,
		       struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component = snd_kcontrol_chip(kcontrol);
	struct t41_codec *t41 = snd_soc_component_get_drvdata(component);
	unsigned int val;

	regmap_read(t41->regmap, T41_CAFG, &val);
	ucontrol->value.integer.value[0] = !!(val & T41_CAFG_ALC);

	return 0;
}

static int t41_alc_put(struct snd_kcontrol *kcontrol,
		       struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component = snd_kcontrol_chip(kcontrol);
	struct t41_codec *t41 = snd_soc_component_get_drvdata(component);
	unsigned int on = !!ucontrol->value.integer.value[0];
	bool changed = false;
	int ret;

	ret = regmap_update_bits_check(t41->regmap, T41_CAFG, T41_CAFG_ALC,
				       on ? T41_CAFG_ALC : 0, &changed);
	if (ret)
		return ret;

	regmap_update_bits(t41->regmap, T41_CGAINR, T41_CGAINR_ALC,
			   on ? T41_CGAINR_ALC : 0);

	return changed;
}

/*
 * The mic boost codes are the raw register values: the vendor driver gives
 * 0, 6, 20 and 30 dB on a sibling codec and the datasheet 0 to 20 dB. The
 * ALC gain limits are not here: the registers that hold them have not been
 * seen in use on this codec.
 */
static const struct snd_kcontrol_new t41_controls[] = {
	SOC_SINGLE_TLV("Playback Volume", T41_CHPOUTLGR, 0, 0x1f, 0,
		       t41_hp_tlv),
	SOC_SINGLE_EXT("Playback Switch", SND_SOC_NOPM, 0, 1, 0,
		       t41_hp_switch_get, t41_hp_switch_put),
	SOC_SINGLE_TLV("Capture Volume", T41_CALCGR, 0, 0x1f, 0, t41_alc_tlv),
	SOC_SINGLE("Capture Switch", T41_CMICCR, 7, 1, 0),
	SOC_SINGLE("Mic Boost Volume", T41_CMICGAINR, 6, 3, 0),
	SOC_SINGLE_EXT("ALC Switch", SND_SOC_NOPM, 0, 1, 0, t41_alc_get,
		       t41_alc_put),
};

static int t41_dac_event(struct snd_soc_dapm_widget *w,
			 struct snd_kcontrol *kcontrol, int event)
{
	struct snd_soc_component *component =
		snd_soc_dapm_to_component(w->dapm);
	struct t41_codec *t41 = snd_soc_component_get_drvdata(component);
	unsigned int gain;

	switch (event) {
	case SND_SOC_DAPM_PRE_PMU:
		t41_run(t41, t41_dac_seq);
		mutex_lock(&t41->lock);
		t41->dac_on = true;
		if (!t41->hp_muted)
			regmap_update_bits(t41->regmap, T41_CHR,
					   T41_CHR_UNMUTE, T41_CHR_UNMUTE);
		mutex_unlock(&t41->lock);
		gpiod_set_value_cansleep(t41->spk_en, 1);
		t41_run(t41, t41_dac_post_seq);
		break;
	case SND_SOC_DAPM_POST_PMD:
		gpiod_set_value_cansleep(t41->spk_en, 0);
		mutex_lock(&t41->lock);
		t41->dac_on = false;
		mutex_unlock(&t41->lock);
		regmap_read(t41->regmap, T41_CHPOUTLGR, &gain);
		t41_run(t41, t41_dac_off_seq);
		regmap_update_bits(t41->regmap, T41_CHPOUTLGR,
				   T41_CHPOUTLGR_GAIN, gain);
		break;
	}

	return 0;
}

static int t41_adc_event(struct snd_soc_dapm_widget *w,
			 struct snd_kcontrol *kcontrol, int event)
{
	struct snd_soc_component *component =
		snd_soc_dapm_to_component(w->dapm);
	struct t41_codec *t41 = snd_soc_component_get_drvdata(component);

	switch (event) {
	case SND_SOC_DAPM_PRE_PMU:
		t41_run(t41, t41_adc_seq);
		break;
	case SND_SOC_DAPM_POST_PMD:
		t41_run(t41, t41_adc_off_seq);
		break;
	}

	return 0;
}

static const struct snd_soc_dapm_widget t41_widgets[] = {
	SND_SOC_DAPM_DAC_E("DAC", "Playback", SND_SOC_NOPM, 0, 0,
			   t41_dac_event,
			   SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMD),
	SND_SOC_DAPM_OUTPUT("HPOUT"),
	SND_SOC_DAPM_ADC_E("ADC", "Capture", SND_SOC_NOPM, 0, 0,
			   t41_adc_event,
			   SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMD),
	SND_SOC_DAPM_INPUT("MIC"),
};

static const struct snd_soc_dapm_route t41_routes[] = {
	{ "HPOUT", NULL, "DAC" },
	{ "ADC", NULL, "MIC" },
};

/* The analog part needs the master clock the AIC supplies while a stream runs */
static int t41_power_up(struct t41_codec *t41)
{
	mutex_lock(&t41->lock);
	if (!t41->powered) {
		t41_run(t41, t41_init_seq);
		regmap_update_bits(t41->regmap, T41_CHPOUTLGR,
				   T41_CHPOUTLGR_GAIN, T41_HP_GAIN_DEFAULT);
		regmap_update_bits(t41->regmap, T41_CMICCR, T41_CMICCR_UNMUTE,
				   T41_CMICCR_UNMUTE);
		regmap_update_bits(t41->regmap, T41_CALCGR, T41_CALCGR_GAIN,
				   T41_ALC_GAIN_DEFAULT);
		regmap_update_bits(t41->regmap, T41_CMICGAINR,
				   T41_CMICGAINR_BOOST,
				   FIELD_PREP(T41_CMICGAINR_BOOST,
					      T41_BOOST_DEFAULT));
		t41->powered = true;
	}
	mutex_unlock(&t41->lock);

	return 0;
}

static const unsigned int t41_rates[] = {
	8000, 12000, 16000, 24000, 32000, 44100, 48000, 96000,
};

/* CSRR codes, in the order of t41_rates */
static const u8 t41_rate_codes[] = { 7, 6, 5, 4, 3, 2, 1, 0 };

static const struct snd_pcm_hw_constraint_list t41_rate_constraint = {
	.count = ARRAY_SIZE(t41_rates),
	.list = t41_rates,
};

static int t41_startup(struct snd_pcm_substream *substream,
		       struct snd_soc_dai *dai)
{
	struct t41_codec *t41 = snd_soc_component_get_drvdata(dai->component);
	int ret;

	ret = t41_power_up(t41);
	if (ret)
		return ret;

	return snd_pcm_hw_constraint_list(substream->runtime, 0,
					  SNDRV_PCM_HW_PARAM_RATE,
					  &t41_rate_constraint);
}

/*
 * The codec takes 32 bit words too, which the AIC does not sample. There is
 * no mono bit: the one ADC is the left one, and the AIC picks its slot.
 */
static int t41_hw_params(struct snd_pcm_substream *substream,
			 struct snd_pcm_hw_params *params,
			 struct snd_soc_dai *dai)
{
	struct t41_codec *t41 = snd_soc_component_get_drvdata(dai->component);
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

	for (i = 0; i < ARRAY_SIZE(t41_rates); i++)
		if (t41_rates[i] == params_rate(params))
			break;
	if (i == ARRAY_SIZE(t41_rates))
		return -EINVAL;

	if (playback)
		regmap_update_bits(t41->regmap, T41_CDCR, T41_CDCR_VALID_LEN,
				   FIELD_PREP(T41_CDCR_VALID_LEN, len));
	else
		regmap_update_bits(t41->regmap, T41_CACR, T41_CACR_VALID_LEN,
				   FIELD_PREP(T41_CACR_VALID_LEN, len));

	regmap_update_bits(t41->regmap, T41_CSRR, T41_CSRR_RATE,
			   t41_rate_codes[i]);
	usleep_range(1000, 2000);

	return 0;
}

static int t41_set_fmt(struct snd_soc_dai *dai, unsigned int fmt)
{
	if ((fmt & SND_SOC_DAIFMT_CLOCK_PROVIDER_MASK) != SND_SOC_DAIFMT_CBP_CFP)
		return -EINVAL;
	if ((fmt & SND_SOC_DAIFMT_FORMAT_MASK) != SND_SOC_DAIFMT_I2S)
		return -EINVAL;
	if ((fmt & SND_SOC_DAIFMT_INV_MASK) != SND_SOC_DAIFMT_NB_NF)
		return -EINVAL;

	return 0;
}

static const struct snd_soc_dai_ops t41_dai_ops = {
	.startup = t41_startup,
	.hw_params = t41_hw_params,
	.set_fmt = t41_set_fmt,
};

#define T41_FORMATS (SNDRV_PCM_FMTBIT_S16_LE | SNDRV_PCM_FMTBIT_S20_LE | \
		     SNDRV_PCM_FMTBIT_S24_LE)

static struct snd_soc_dai_driver t41_dai = {
	.name = "t41-hifi",
	.playback = {
		.stream_name = "Playback",
		.channels_min = 1,
		.channels_max = 1,
		.rates = SNDRV_PCM_RATE_KNOT,
		.rate_min = 8000,
		.rate_max = 96000,
		.formats = T41_FORMATS,
	},
	.capture = {
		.stream_name = "Capture",
		.channels_min = 1,
		.channels_max = 1,
		.rates = SNDRV_PCM_RATE_KNOT,
		.rate_min = 8000,
		.rate_max = 96000,
		.formats = T41_FORMATS,
	},
	.ops = &t41_dai_ops,
	.symmetric_rate = 1,
};

/*
 * The amplifier goes off and the controls' fields are kept. The analog part
 * is brought up again, with its delays, when the system resumes.
 */
static int t41_suspend(struct snd_soc_component *component)
{
	struct t41_codec *t41 = snd_soc_component_get_drvdata(component);
	unsigned int i, val;

	gpiod_set_value_cansleep(t41->spk_en, 0);

	mutex_lock(&t41->lock);
	if (t41->powered) {
		for (i = 0; i < ARRAY_SIZE(t41_saved_fields); i++) {
			regmap_read(t41->regmap, t41_saved_fields[i].reg, &val);
			t41->saved[i] = val & t41_saved_fields[i].mask;
		}
		t41->powered = false;
		t41->restore = true;
	}
	mutex_unlock(&t41->lock);

	clk_disable_unprepare(t41->clk);

	return 0;
}

static int t41_resume(struct snd_soc_component *component)
{
	struct t41_codec *t41 = snd_soc_component_get_drvdata(component);
	unsigned int i;
	int ret;

	ret = clk_prepare_enable(t41->clk);
	if (ret)
		return ret;

	if (t41->restore) {
		t41_power_up(t41);
		for (i = 0; i < ARRAY_SIZE(t41_saved_fields); i++)
			regmap_update_bits(t41->regmap, t41_saved_fields[i].reg,
					   t41_saved_fields[i].mask,
					   t41->saved[i]);
		t41->restore = false;
	}

	return 0;
}

static void t41_component_remove(struct snd_soc_component *component)
{
	struct t41_codec *t41 = snd_soc_component_get_drvdata(component);

	gpiod_set_value_cansleep(t41->spk_en, 0);
}

static const struct snd_soc_component_driver t41_component = {
	.remove			= t41_component_remove,
	.suspend		= t41_suspend,
	.resume			= t41_resume,
	.controls		= t41_controls,
	.num_controls		= ARRAY_SIZE(t41_controls),
	.dapm_widgets		= t41_widgets,
	.num_dapm_widgets	= ARRAY_SIZE(t41_widgets),
	.dapm_routes		= t41_routes,
	.num_dapm_routes	= ARRAY_SIZE(t41_routes),
};

static const struct regmap_config t41_regmap_config = {
	.reg_bits = 32,
	.reg_stride = 4,
	.val_bits = 32,
	.max_register = T41_CAFG,
};

static int t41_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct t41_codec *t41;
	void __iomem *regs;
	int ret;

	t41 = devm_kzalloc(dev, sizeof(*t41), GFP_KERNEL);
	if (!t41)
		return -ENOMEM;

	mutex_init(&t41->lock);

	regs = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(regs))
		return PTR_ERR(regs);

	t41->regmap = devm_regmap_init_mmio(dev, regs, &t41_regmap_config);
	if (IS_ERR(t41->regmap))
		return PTR_ERR(t41->regmap);

	t41->spk_en = devm_gpiod_get_optional(dev, "spk", GPIOD_OUT_LOW);
	if (IS_ERR(t41->spk_en))
		return dev_err_probe(dev, PTR_ERR(t41->spk_en),
				     "speaker enable gpio\n");

	t41->clk = devm_clk_get_enabled(dev, "aic");
	if (IS_ERR(t41->clk))
		return dev_err_probe(dev, PTR_ERR(t41->clk), "aic clock\n");

	platform_set_drvdata(pdev, t41);

	ret = devm_snd_soc_register_component(dev, &t41_component, &t41_dai, 1);
	if (ret)
		return dev_err_probe(dev, ret, "registering the component\n");

	return 0;
}

static const struct of_device_id t41_of_match[] = {
	{ .compatible = "ingenic,t41-acodec" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, t41_of_match);

static struct platform_driver t41_driver = {
	.probe = t41_probe,
	.driver = {
		.name = "t41-codec",
		.of_match_table = t41_of_match,
	},
};
module_platform_driver(t41_driver);

MODULE_DESCRIPTION("Ingenic T41 internal audio codec driver");
MODULE_LICENSE("GPL");
