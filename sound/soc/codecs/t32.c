// SPDX-License-Identifier: GPL-2.0-only
/*
 * Ingenic T32 and T33 internal audio codec
 *
 * One mono DAC to the headphone output, which the boards run into a speaker
 * amplifier, and one mono ADC fed by the analog microphone. The codec is the
 * I2S clock provider; the AIC gives it a 256 * rate master clock.
 *
 * The analog power-up sequences, their order and their delays are the ones
 * the codec has been brought up with so far; a bit with no name is a step of
 * such a sequence whose function is not documented.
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

#define T32_CDGR	0x000
#define T32_CDDACR1	0x004
#define T32_CDDACR2	0x008
#define T32_CDDACR3	0x00c
#define T32_CDDACR6	0x018
#define T32_CDADCR1	0x024
#define T32_CDADCR2	0x028
#define T32_CDADCR3	0x02c
#define T32_CDADCR5	0x034
#define T32_CAGR1	0x080
#define T32_CAGR2	0x084
#define T32_CAGR3	0x088
#define T32_CADACR1	0x0a0
#define T32_CADACR2	0x0a4
#define T32_CADACR4	0x0ac
#define T32_CAADCR1	0x0c0
#define T32_CAADCR2	0x0c4
#define T32_CAADCR3	0x0c8
#define T32_CAADCR4	0x0cc
#define T32_CAGCR4	0x10c
#define T32_CAGCR10	0x128

#define T32_CDDACR1_MODE	GENMASK(3, 2)
#define T32_CDDACR1_VALID_LEN	GENMASK(5, 4)
#define T32_CDADCR1_VALID_LEN	GENMASK(5, 4)
#define T32_CADACR2_UNMUTE	BIT(5)
#define T32_CAADCR2_UNMUTE	BIT(4)
#define T32_CAADCR3_GAIN	GENMASK(4, 0)
#define T32_CAADCR4_BOOST	GENMASK(1, 0)
#define T32_CAGCR10_RATE	GENMASK(2, 0)

/* Digital 0 dB out (the codec's reset value is not known), PGA +6 dB, boost 3 */
#define T32_DAC_VOL_DEFAULT	0xf1
#define T32_ADC_VOL_DEFAULT	0xc3
#define T32_ALC_GAIN_DEFAULT	0x10
#define T32_BOOST_DEFAULT	3

struct t32_step {
	u16 reg;
	u8 mask;
	u8 val;
	u8 delay_ms;
};

#define STEP(r, m, v, d)	{ .reg = (r), .mask = (m), .val = (v), .delay_ms = (d) }

static const struct t32_step t32_init_seq[] = {
	STEP(T32_CDGR, 0xff, 0xc0, 1),
	STEP(T32_CDGR, 0xff, 0xf1, 1),
	STEP(T32_CADACR1, GENMASK(6, 5), 0x1 << 5, 1),
	STEP(T32_CAGR2, 0xff, 0x01, 1),
	STEP(T32_CAGR1, BIT(0), BIT(0), 1),
	/* The charge current select is ramped up in steps */
	STEP(T32_CAGR2, 0xff, 0x01, 10),
	STEP(T32_CAGR2, 0xff, 0x03, 10),
	STEP(T32_CAGR2, 0xff, 0x07, 10),
	STEP(T32_CAGR2, 0xff, 0x0f, 10),
	STEP(T32_CAGR2, 0xff, 0x1f, 10),
	STEP(T32_CAGR2, 0xff, 0x3f, 10),
	STEP(T32_CAGR2, 0xff, 0x7f, 10),
	STEP(T32_CAGR2, 0xff, 0xff, 10),
	STEP(T32_CAGR2, 0xff, 0x02, 10),
	/* A bit with no name is an unnamed step of the sequence */
	STEP(T32_CAGR1, BIT(1), BIT(1), 0),
	STEP(T32_CADACR1, BIT(2), BIT(2), 0),
	STEP(T32_CADACR1, GENMASK(6, 5), 0x2 << 5, 0),
};

/*
 * The microphone is un-muted after this sequence, to the state the
 * "Capture Switch" has, and its gains are controls.
 */
static const struct t32_step t32_adc_seq[] = {
	STEP(T32_CDADCR1, GENMASK(3, 2), 0x2 << 2, 0),
	STEP(T32_CDADCR2, BIT(7), 0, 0),
	STEP(T32_CDADCR2, GENMASK(1, 0), 0x1, 0),
	STEP(T32_CDADCR2, GENMASK(5, 4), 0x3 << 4, 0),
	STEP(T32_CAGR1, BIT(2), BIT(2), 0),
	STEP(T32_CAGR1, BIT(3), BIT(3), 0),
	STEP(T32_CAGR1, GENMASK(7, 5), 0x7 << 5, 0),
	STEP(T32_CAADCR1, BIT(2), BIT(2), 0),
	STEP(T32_CAADCR2, BIT(1), BIT(1), 0),
	STEP(T32_CAADCR2, BIT(0), BIT(0), 10),
	STEP(T32_CAADCR1, BIT(1), BIT(1), 0),
	STEP(T32_CAADCR1, BIT(0), BIT(0), 1),
	STEP(T32_CAADCR1, BIT(4), BIT(4), 0),
	STEP(T32_CAADCR2, BIT(2), BIT(2), 0),
	STEP(T32_CAADCR2, BIT(3), BIT(3), 0),
	STEP(T32_CAGCR4, GENMASK(5, 0), 0x3f, 0),
	STEP(T32_CAGR3, GENMASK(7, 4), 0x3 << 4, 0),
	STEP(T32_CDADCR3, GENMASK(3, 2), 0x3 << 2, 1),
};

static const struct t32_step t32_adc_off_seq[] = {
	STEP(T32_CAADCR1, BIT(3), 0, 0),
	STEP(T32_CAADCR1, BIT(0), 0, 0),
	STEP(T32_CAADCR1, BIT(1), 0, 0),
	STEP(T32_CAADCR2, BIT(0), 0, 0),
	STEP(T32_CAADCR2, BIT(1), 0, 0),
	STEP(T32_CAADCR1, BIT(2), 0, 0),
	STEP(T32_CAGR1, BIT(2), 0, 0),
	STEP(T32_CAADCR1, BIT(4), 0, 0),
	STEP(T32_CAADCR2, BIT(2), 0, 0),
	STEP(T32_CAADCR2, BIT(3), 0, 0),
	STEP(T32_CDADCR3, GENMASK(3, 2), 0, 0),
};

/* The headphone driver is un-muted after this sequence, as the "Playback Switch" says */
static const struct t32_step t32_dac_seq[] = {
	STEP(T32_CDDACR1, GENMASK(3, 2), 0x2 << 2, 0),
	STEP(T32_CDDACR2, GENMASK(5, 4), 0x3 << 4, 0),
	STEP(T32_CDDACR3, BIT(2), 0, 0),
	STEP(T32_CADACR2, BIT(0), BIT(0), 0),
	STEP(T32_CADACR2, BIT(2), BIT(2), 0),
	STEP(T32_CADACR1, BIT(3), BIT(3), 0),
	STEP(T32_CADACR1, BIT(1), BIT(1), 0),
	STEP(T32_CADACR1, BIT(0), BIT(0), 1),
	STEP(T32_CADACR1, BIT(4), BIT(4), 0),
	STEP(T32_CADACR4, GENMASK(4, 0), 0x18, 0),
};

static const struct t32_step t32_dac_off_seq[] = {
	STEP(T32_CADACR4, GENMASK(4, 0), 0, 0),
	STEP(T32_CADACR2, BIT(5), 0, 0),
	STEP(T32_CADACR2, BIT(2), 0, 0),
	STEP(T32_CADACR2, BIT(0), 0, 0),
	STEP(T32_CADACR1, BIT(0), 0, 0),
	STEP(T32_CADACR1, BIT(1), 0, 0),
	STEP(T32_CADACR1, BIT(3), 0, 0),
	STEP(T32_CADACR1, BIT(4), 0, 0),
};

/* The fields of the registers a user can set, kept across a suspend */
static const struct {
	u16 reg;
	u8 mask;
} t32_saved_fields[] = {
	{ T32_CDDACR6, 0xff },
	{ T32_CDADCR5, 0xff },
	{ T32_CAADCR3, T32_CAADCR3_GAIN },
	{ T32_CAADCR4, T32_CAADCR4_BOOST },
};

struct t32_codec {
	struct regmap *regmap;
	struct clk *clk;
	struct gpio_desc *spk_en;
	struct mutex lock;	/* the one-time power-up and the mute state */
	bool powered;
	bool restore;
	bool dac_on;
	bool adc_on;
	bool hp_unmute;
	bool mic_unmute;
	u8 saved[ARRAY_SIZE(t32_saved_fields)];
};

static void t32_run(struct t32_codec *t32, const struct t32_step *seq,
		    unsigned int n)
{
	unsigned int i;

	for (i = 0; i < n; i++) {
		regmap_update_bits(t32->regmap, seq[i].reg, seq[i].mask,
				   seq[i].val);
		if (seq[i].delay_ms)
			fsleep(seq[i].delay_ms * 1000);
	}
}

/* 0 is mute, 1 is -120 dB and 0xf1 is 0 dB; the ADC's 1 is -97 dB, 0xc3 is 0 dB */
static DECLARE_TLV_DB_SCALE(t32_dac_tlv, -12050, 50, 1);
static DECLARE_TLV_DB_SCALE(t32_adc_tlv, -9750, 50, 1);
static DECLARE_TLV_DB_SCALE(t32_pga_tlv, -1800, 150, 0);

/*
 * The mutes are applied by the stream's power-up sequence, after the part is
 * running, so the switches keep their state here and write it while it runs.
 */
static int t32_mute_get(struct snd_kcontrol *kcontrol,
			struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component = snd_kcontrol_chip(kcontrol);
	struct t32_codec *t32 = snd_soc_component_get_drvdata(component);
	struct soc_mixer_control *mc = (void *)kcontrol->private_value;

	mutex_lock(&t32->lock);
	ucontrol->value.integer.value[0] =
		mc->reg == T32_CADACR2 ? t32->hp_unmute : t32->mic_unmute;
	mutex_unlock(&t32->lock);

	return 0;
}

static int t32_mute_put(struct snd_kcontrol *kcontrol,
			struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component = snd_kcontrol_chip(kcontrol);
	struct t32_codec *t32 = snd_soc_component_get_drvdata(component);
	struct soc_mixer_control *mc = (void *)kcontrol->private_value;
	bool on = !!ucontrol->value.integer.value[0];
	bool *state, running;
	unsigned int bit;
	int changed;

	mutex_lock(&t32->lock);
	if (mc->reg == T32_CADACR2) {
		state = &t32->hp_unmute;
		running = t32->dac_on;
		bit = T32_CADACR2_UNMUTE;
	} else {
		state = &t32->mic_unmute;
		running = t32->adc_on;
		bit = T32_CAADCR2_UNMUTE;
	}

	changed = *state != on;
	*state = on;
	if (running)
		regmap_update_bits(t32->regmap, mc->reg, bit, on ? bit : 0);
	mutex_unlock(&t32->lock);

	return changed;
}

static const struct snd_kcontrol_new t32_controls[] = {
	SOC_SINGLE_TLV("Playback Volume", T32_CDDACR6, 0, 0xff, 0, t32_dac_tlv),
	SOC_SINGLE_EXT("Playback Switch", T32_CADACR2, 5, 1, 0, t32_mute_get,
		       t32_mute_put),
	SOC_SINGLE_TLV("Capture Volume", T32_CAADCR3, 0, 0x1f, 0, t32_pga_tlv),
	SOC_SINGLE_TLV("Capture Digital Volume", T32_CDADCR5, 0, 0xff, 0,
		       t32_adc_tlv),
	SOC_SINGLE_EXT("Capture Switch", T32_CAADCR2, 4, 1, 0, t32_mute_get,
		       t32_mute_put),
	SOC_SINGLE("Mic Boost Volume", T32_CAADCR4, 0, 3, 0),
};

static void t32_unmute(struct t32_codec *t32, unsigned int reg,
		       unsigned int bit, bool on)
{
	regmap_update_bits(t32->regmap, reg, bit, on ? bit : 0);
}

static int t32_dac_event(struct snd_soc_dapm_widget *w,
			 struct snd_kcontrol *kcontrol, int event)
{
	struct snd_soc_component *component =
		snd_soc_dapm_to_component(w->dapm);
	struct t32_codec *t32 = snd_soc_component_get_drvdata(component);

	switch (event) {
	case SND_SOC_DAPM_PRE_PMU:
		t32_run(t32, t32_dac_seq, ARRAY_SIZE(t32_dac_seq));
		mutex_lock(&t32->lock);
		t32_unmute(t32, T32_CADACR2, T32_CADACR2_UNMUTE, t32->hp_unmute);
		t32->dac_on = true;
		mutex_unlock(&t32->lock);
		gpiod_set_value_cansleep(t32->spk_en, 1);
		break;
	case SND_SOC_DAPM_POST_PMD:
		gpiod_set_value_cansleep(t32->spk_en, 0);
		mutex_lock(&t32->lock);
		t32->dac_on = false;
		mutex_unlock(&t32->lock);
		t32_run(t32, t32_dac_off_seq, ARRAY_SIZE(t32_dac_off_seq));
		break;
	}

	return 0;
}

static int t32_adc_event(struct snd_soc_dapm_widget *w,
			 struct snd_kcontrol *kcontrol, int event)
{
	struct snd_soc_component *component =
		snd_soc_dapm_to_component(w->dapm);
	struct t32_codec *t32 = snd_soc_component_get_drvdata(component);

	switch (event) {
	case SND_SOC_DAPM_PRE_PMU:
		t32_run(t32, t32_adc_seq, ARRAY_SIZE(t32_adc_seq));
		mutex_lock(&t32->lock);
		t32_unmute(t32, T32_CAADCR2, T32_CAADCR2_UNMUTE, t32->mic_unmute);
		t32->adc_on = true;
		mutex_unlock(&t32->lock);
		break;
	case SND_SOC_DAPM_POST_PMD:
		mutex_lock(&t32->lock);
		t32->adc_on = false;
		mutex_unlock(&t32->lock);
		t32_run(t32, t32_adc_off_seq, ARRAY_SIZE(t32_adc_off_seq));
		break;
	}

	return 0;
}

static const struct snd_soc_dapm_widget t32_widgets[] = {
	SND_SOC_DAPM_DAC_E("DAC", "Playback", SND_SOC_NOPM, 0, 0,
			   t32_dac_event,
			   SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMD),
	SND_SOC_DAPM_OUTPUT("HPOUT"),
	SND_SOC_DAPM_ADC_E("ADC", "Capture", SND_SOC_NOPM, 0, 0,
			   t32_adc_event,
			   SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMD),
	SND_SOC_DAPM_INPUT("MIC"),
};

static const struct snd_soc_dapm_route t32_routes[] = {
	{ "HPOUT", NULL, "DAC" },
	{ "ADC", NULL, "MIC" },
};

/* The analog part needs the master clock the AIC supplies while a stream runs */
static int t32_power_up(struct t32_codec *t32)
{
	mutex_lock(&t32->lock);
	if (!t32->powered) {
		t32_run(t32, t32_init_seq, ARRAY_SIZE(t32_init_seq));
		regmap_write(t32->regmap, T32_CDDACR6, T32_DAC_VOL_DEFAULT);
		regmap_write(t32->regmap, T32_CDADCR5, T32_ADC_VOL_DEFAULT);
		regmap_update_bits(t32->regmap, T32_CAADCR3, T32_CAADCR3_GAIN,
				   T32_ALC_GAIN_DEFAULT);
		regmap_update_bits(t32->regmap, T32_CAADCR4, T32_CAADCR4_BOOST,
				   T32_BOOST_DEFAULT);
		t32->powered = true;
	}
	mutex_unlock(&t32->lock);

	return 0;
}

static const unsigned int t32_rates[] = {
	8000, 12000, 16000, 24000, 32000, 44100, 48000, 96000,
};

/* CAGCR10 codes, in the order of t32_rates */
static const u8 t32_rate_codes[] = { 7, 6, 5, 4, 3, 2, 1, 0 };

static const struct snd_pcm_hw_constraint_list t32_rate_constraint = {
	.count = ARRAY_SIZE(t32_rates),
	.list = t32_rates,
};

static int t32_startup(struct snd_pcm_substream *substream,
		       struct snd_soc_dai *dai)
{
	struct t32_codec *t32 = snd_soc_component_get_drvdata(dai->component);
	int ret;

	ret = t32_power_up(t32);
	if (ret)
		return ret;

	return snd_pcm_hw_constraint_list(substream->runtime, 0,
					  SNDRV_PCM_HW_PARAM_RATE,
					  &t32_rate_constraint);
}

static int t32_hw_params(struct snd_pcm_substream *substream,
			 struct snd_pcm_hw_params *params,
			 struct snd_soc_dai *dai)
{
	struct t32_codec *t32 = snd_soc_component_get_drvdata(dai->component);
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

	for (i = 0; i < ARRAY_SIZE(t32_rates); i++)
		if (t32_rates[i] == params_rate(params))
			break;
	if (i == ARRAY_SIZE(t32_rates))
		return -EINVAL;

	if (playback)
		regmap_update_bits(t32->regmap, T32_CDDACR1,
				   T32_CDDACR1_VALID_LEN,
				   FIELD_PREP(T32_CDDACR1_VALID_LEN, len));
	else
		regmap_update_bits(t32->regmap, T32_CDADCR1,
				   T32_CDADCR1_VALID_LEN,
				   FIELD_PREP(T32_CDADCR1_VALID_LEN, len));

	regmap_update_bits(t32->regmap, T32_CAGCR10, T32_CAGCR10_RATE,
			   t32_rate_codes[i]);
	fsleep(1000);

	return 0;
}

static int t32_set_fmt(struct snd_soc_dai *dai, unsigned int fmt)
{
	if ((fmt & SND_SOC_DAIFMT_CLOCK_PROVIDER_MASK) != SND_SOC_DAIFMT_CBP_CFP)
		return -EINVAL;
	if ((fmt & SND_SOC_DAIFMT_FORMAT_MASK) != SND_SOC_DAIFMT_I2S)
		return -EINVAL;
	if ((fmt & SND_SOC_DAIFMT_INV_MASK) != SND_SOC_DAIFMT_NB_NF)
		return -EINVAL;

	return 0;
}

static const struct snd_soc_dai_ops t32_dai_ops = {
	.startup = t32_startup,
	.hw_params = t32_hw_params,
	.set_fmt = t32_set_fmt,
};

#define T32_FORMATS (SNDRV_PCM_FMTBIT_S16_LE | SNDRV_PCM_FMTBIT_S20_LE | \
		     SNDRV_PCM_FMTBIT_S24_LE)

static struct snd_soc_dai_driver t32_dai = {
	.name = "t32-hifi",
	.playback = {
		.stream_name = "Playback",
		.channels_min = 1,
		.channels_max = 1,
		.rates = SNDRV_PCM_RATE_KNOT,
		.rate_min = 8000,
		.rate_max = 96000,
		.formats = T32_FORMATS,
	},
	.capture = {
		.stream_name = "Capture",
		.channels_min = 1,
		.channels_max = 1,
		.rates = SNDRV_PCM_RATE_KNOT,
		.rate_min = 8000,
		.rate_max = 96000,
		.formats = T32_FORMATS,
	},
	.ops = &t32_dai_ops,
	.symmetric_rate = 1,
};

/*
 * The amplifier goes off and the controls' fields are kept. The analog part
 * is brought up again, with its delays, when the system resumes.
 */
static int t32_suspend(struct snd_soc_component *component)
{
	struct t32_codec *t32 = snd_soc_component_get_drvdata(component);
	unsigned int i, val;

	gpiod_set_value_cansleep(t32->spk_en, 0);

	mutex_lock(&t32->lock);
	if (t32->powered) {
		for (i = 0; i < ARRAY_SIZE(t32_saved_fields); i++) {
			regmap_read(t32->regmap, t32_saved_fields[i].reg, &val);
			t32->saved[i] = val & t32_saved_fields[i].mask;
		}
		t32->powered = false;
		t32->restore = true;
	}
	mutex_unlock(&t32->lock);

	clk_disable_unprepare(t32->clk);

	return 0;
}

static int t32_resume(struct snd_soc_component *component)
{
	struct t32_codec *t32 = snd_soc_component_get_drvdata(component);
	unsigned int i;
	int ret;

	ret = clk_prepare_enable(t32->clk);
	if (ret)
		return ret;

	if (t32->restore) {
		t32_power_up(t32);
		for (i = 0; i < ARRAY_SIZE(t32_saved_fields); i++)
			regmap_update_bits(t32->regmap, t32_saved_fields[i].reg,
					   t32_saved_fields[i].mask,
					   t32->saved[i]);
		t32->restore = false;
	}

	return 0;
}

static void t32_component_remove(struct snd_soc_component *component)
{
	struct t32_codec *t32 = snd_soc_component_get_drvdata(component);

	gpiod_set_value_cansleep(t32->spk_en, 0);
}

static const struct snd_soc_component_driver t32_component = {
	.remove			= t32_component_remove,
	.suspend		= t32_suspend,
	.resume			= t32_resume,
	.controls		= t32_controls,
	.num_controls		= ARRAY_SIZE(t32_controls),
	.dapm_widgets		= t32_widgets,
	.num_dapm_widgets	= ARRAY_SIZE(t32_widgets),
	.dapm_routes		= t32_routes,
	.num_dapm_routes	= ARRAY_SIZE(t32_routes),
};

static const struct regmap_config t32_regmap_config = {
	.reg_bits = 32,
	.reg_stride = 4,
	.val_bits = 32,
	.max_register = T32_CAGCR10,
};

static int t32_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct t32_codec *t32;
	void __iomem *regs;
	int ret;

	t32 = devm_kzalloc(dev, sizeof(*t32), GFP_KERNEL);
	if (!t32)
		return -ENOMEM;

	mutex_init(&t32->lock);
	t32->hp_unmute = true;
	t32->mic_unmute = true;

	regs = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(regs))
		return PTR_ERR(regs);

	t32->regmap = devm_regmap_init_mmio(dev, regs, &t32_regmap_config);
	if (IS_ERR(t32->regmap))
		return PTR_ERR(t32->regmap);

	t32->spk_en = devm_gpiod_get_optional(dev, "spk", GPIOD_OUT_LOW);
	if (IS_ERR(t32->spk_en))
		return dev_err_probe(dev, PTR_ERR(t32->spk_en),
				     "speaker enable gpio\n");

	t32->clk = devm_clk_get_enabled(dev, "aic");
	if (IS_ERR(t32->clk))
		return dev_err_probe(dev, PTR_ERR(t32->clk), "aic clock\n");

	platform_set_drvdata(pdev, t32);

	ret = devm_snd_soc_register_component(dev, &t32_component, &t32_dai, 1);
	if (ret)
		return dev_err_probe(dev, ret, "registering the component\n");

	return 0;
}

static const struct of_device_id t32_of_match[] = {
	{ .compatible = "ingenic,t32-acodec" },
	{ .compatible = "ingenic,t33-acodec" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, t32_of_match);

static struct platform_driver t32_driver = {
	.probe = t32_probe,
	.driver = {
		.name = "t32-codec",
		.of_match_table = t32_of_match,
	},
};
module_platform_driver(t32_driver);

MODULE_DESCRIPTION("Ingenic T32 and T33 internal audio codec driver");
MODULE_LICENSE("GPL");
