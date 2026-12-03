// SPDX-License-Identifier: GPL-2.0-only
/*
 * Ingenic T31 internal audio codec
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

#define T31_CGR		0x000
#define T31_CACR	0x008
#define T31_CACR2	0x00c
#define T31_CDCR1	0x010
#define T31_CDCR2	0x014
#define T31_CGAINLR	0x024
#define T31_POWER	0x080
#define T31_CCR		0x084
#define T31_CAACR	0x088
#define T31_CMICCR	0x08c
#define T31_CMICGAINR	0x090
#define T31_CALCGR	0x094
#define T31_CANACR	0x098
#define T31_CANACR2	0x09c
#define T31_CHR		0x0a0
#define T31_CSRR	0x110
#define T31_CAFG	0x124
#define T31_CCAGVR	0x130

#define T31_CACR_MONO		BIT(0)
#define T31_CACR_VALID_LEN	GENMASK(6, 5)
#define T31_CDCR1_VALID_LEN	GENMASK(6, 5)
#define T31_CMICCR_ALC_UNMUTE	BIT(4)
#define T31_CHR_UNMUTE		BIT(5)
#define T31_CHR_GAIN		GENMASK(4, 0)
#define T31_CALCGR_GAIN		GENMASK(4, 0)
#define T31_CGAINLR_ALC		BIT(5)
#define T31_CMICGAINR_BOOST	GENMASK(7, 6)
#define T31_CAFG_ALC		BIT(6)
#define T31_CAFG_MAX_GAIN	GENMASK(5, 3)
#define T31_CSRR_RATE		GENMASK(2, 0)

/* The levels the codec has been run at so far: -3 dB out */
#define T31_HP_GAIN_DEFAULT	0x18


struct t31_step {
	u16 reg;
	u8 mask;
	u8 val;
	u8 delay_ms;
};

#define STEP(r, m, v, d)	{ .reg = (r), .mask = (m), .val = (v), .delay_ms = (d) }

static const struct t31_step t31_init_seq[] = {
	STEP(T31_CGR, 0x03, 0x00, 10),
	STEP(T31_CGR, 0x03, 0x03, 10),
	STEP(T31_CACR2, 0xff, 0x3e, 0),
	STEP(T31_CDCR1, 0xff, 0x10, 0),
	STEP(T31_CDCR2, 0xff, 0x3e, 0),
	STEP(T31_CANACR, 0x03, 0x01, 10),
	STEP(T31_CCR, 0x7f, 0x01, 10),
	STEP(T31_CAACR, BIT(5), BIT(5), 10),
	/* The charge pump is brought up one step at a time */
	STEP(T31_CCR, 0x7f, 0x01, 30),
	STEP(T31_CCR, 0x7f, 0x03, 30),
	STEP(T31_CCR, 0x7f, 0x07, 30),
	STEP(T31_CCR, 0x7f, 0x0f, 30),
	STEP(T31_CCR, 0x7f, 0x1f, 30),
	STEP(T31_CCR, 0x7f, 0x3f, 30),
	STEP(T31_CCR, 0x7f, 0x7f, 50),
	STEP(T31_CGR, BIT(1), 0, 0),
	STEP(T31_CGR, BIT(1), BIT(1), 0),
};

/*
 * The microphone path is warmed up once, with the codec: its bias and
 * reference need time to settle, so a stream then starts in a few
 * milliseconds. The same writes, without the delays, start a stream.
 */
static const struct t31_step t31_adc_seq[] = {
	STEP(T31_POWER, 0x07, 0x07, 10),
	STEP(T31_CMICCR, 0x0f, 0x0f, 10),
	STEP(T31_CANACR, BIT(2), BIT(2), 10),
	STEP(T31_CANACR, 0x03, 0x02, 10),
	STEP(T31_CGAINLR, 0x1f, 0x08, 10),
	STEP(T31_CACR, GENMASK(4, 3), 0x02 << 3, 10),
	STEP(T31_CACR, BIT(7), BIT(7), 10),
	STEP(T31_CACR2, 0xff, 0x3e, 10),
	STEP(T31_CMICCR, BIT(7), BIT(7), 10),
	STEP(T31_CAACR, BIT(4), BIT(4), 10),
	STEP(T31_CAACR, BIT(3), BIT(3), 10),
	STEP(T31_CAACR, 0x07, 0x07, 10),
	STEP(T31_CMICCR, BIT(5), BIT(5), 10),
	STEP(T31_CMICGAINR, BIT(4), BIT(4), 10),
	STEP(T31_CMICGAINR, BIT(5), BIT(5), 10),
	STEP(T31_CANACR, BIT(6), BIT(6), 10),
	STEP(T31_CANACR, BIT(5), BIT(5), 10),
	STEP(T31_CANACR, BIT(4), BIT(4), 10),
	STEP(T31_CANACR, BIT(7), BIT(7), 10),
	STEP(T31_CMICCR, BIT(6), BIT(6), 10),
	STEP(T31_CCR, 0x7f, 0x01, 11),
};

static const struct t31_step t31_adc_off_seq[] = {
	STEP(T31_CANACR, BIT(5), 0, 10),
	STEP(T31_CANACR, BIT(6), 0, 10),
	STEP(T31_CMICGAINR, BIT(5), 0, 10),
	STEP(T31_CMICGAINR, BIT(4), 0, 10),
	STEP(T31_CMICCR, BIT(5), 0, 10),
	STEP(T31_CAACR, BIT(4), 0, 10),
	STEP(T31_CANACR, BIT(4), 0, 10),
	STEP(T31_CANACR, BIT(7), 0, 10),
	STEP(T31_CMICCR, BIT(6), 0, 10),
};

static const struct t31_step t31_dac_seq[] = {
	STEP(T31_POWER, 0x07, 0x07, 0),
	STEP(T31_CMICCR, 0x0f, 0x0f, 0),
	STEP(T31_CANACR, BIT(3), BIT(3), 10),
	STEP(T31_CANACR, BIT(2), BIT(2), 10),
	/* Pop suppression */
	STEP(T31_CANACR, 0x03, 0x02, 10),
	STEP(T31_CHR, BIT(6), BIT(6), 10),
	STEP(T31_CANACR2, BIT(7), BIT(7), 10),
	STEP(T31_CANACR2, BIT(6), BIT(6), 10),
	STEP(T31_CANACR2, BIT(5), BIT(5), 10),
	STEP(T31_CANACR2, BIT(4), BIT(4), 10),
	STEP(T31_CHR, BIT(7), BIT(7), 10),
	STEP(T31_CCR, 0x7f, 0x01, 10),
};

static const struct t31_step t31_dac_off_seq[] = {
	STEP(T31_CHR, BIT(7), 0, 10),
	STEP(T31_CHR, BIT(6), 0, 10),
	STEP(T31_CANACR2, BIT(5), 0, 10),
	STEP(T31_CANACR2, BIT(6), 0, 10),
	STEP(T31_CANACR2, BIT(7), 0, 10),
	STEP(T31_CANACR, BIT(3), 0, 10),
	STEP(T31_CANACR2, BIT(4), 0, 10),
};

/* The fields of the registers a user can set, kept across a suspend */
static const struct {
	u16 reg;
	u8 mask;
} t31_saved_fields[] = {
	{ T31_CHR, T31_CHR_UNMUTE | T31_CHR_GAIN },
	{ T31_CALCGR, T31_CALCGR_GAIN },
	{ T31_CMICCR, T31_CMICCR_ALC_UNMUTE },
	{ T31_CMICGAINR, T31_CMICGAINR_BOOST },
	{ T31_CGAINLR, T31_CGAINLR_ALC },
	{ T31_CAFG, T31_CAFG_ALC | T31_CAFG_MAX_GAIN | GENMASK(2, 0) },
};

/* What differs between the SoCs that have this codec: its default gains */
struct t31_info {
	u8 boost;
	u8 alc_gain;
};

static const struct t31_info t31_info = {
	.boost = 2,
	.alc_gain = 0x19,
};

static const struct t31_info t23_info = {
	.boost = 0,
	.alc_gain = 0x10,
};

struct t31_codec {
	const struct t31_info *info;
	struct regmap *regmap;
	struct clk *clk;
	struct gpio_desc *spk_en;
	struct mutex lock;	/* the one-time power-up */
	bool powered;
	bool restore;
	u8 saved[ARRAY_SIZE(t31_saved_fields)];
};

static void t31_run(struct t31_codec *t31, const struct t31_step *seq,
		    unsigned int n, bool delays)
{
	unsigned int i;

	for (i = 0; i < n; i++) {
		regmap_update_bits(t31->regmap, seq[i].reg, seq[i].mask,
				   seq[i].val);
		if (delays && seq[i].delay_ms)
			msleep(seq[i].delay_ms);
	}
}

#define T31_RUN(t31, seq, delays)	t31_run(t31, seq, ARRAY_SIZE(seq), delays)

static DECLARE_TLV_DB_SCALE(t31_hp_tlv, -3900, 150, 0);
static DECLARE_TLV_DB_SCALE(t31_alc_tlv, -1800, 150, 0);
static DECLARE_TLV_DB_SCALE(t31_alc_max_tlv, -1350, 600, 0);
static DECLARE_TLV_DB_SCALE(t31_alc_min_tlv, -1800, 600, 0);

/*
 * The ALC is on when the AGC function is selected and the PGA gain follows
 * it: two registers, one switch.
 */
static int t31_alc_get(struct snd_kcontrol *kcontrol,
		       struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component = snd_kcontrol_chip(kcontrol);
	struct t31_codec *t31 = snd_soc_component_get_drvdata(component);
	unsigned int val;

	regmap_read(t31->regmap, T31_CAFG, &val);
	ucontrol->value.integer.value[0] = !!(val & T31_CAFG_ALC);

	return 0;
}

static int t31_alc_put(struct snd_kcontrol *kcontrol,
		       struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component = snd_kcontrol_chip(kcontrol);
	struct t31_codec *t31 = snd_soc_component_get_drvdata(component);
	unsigned int on = !!ucontrol->value.integer.value[0];
	bool changed = false;
	int ret;

	ret = regmap_update_bits_check(t31->regmap, T31_CAFG, T31_CAFG_ALC,
				       on ? T31_CAFG_ALC : 0, &changed);
	if (ret)
		return ret;

	regmap_update_bits(t31->regmap, T31_CGAINLR, T31_CGAINLR_ALC,
			   on ? T31_CGAINLR_ALC : 0);

	return changed;
}

static const struct snd_kcontrol_new t31_controls[] = {
	SOC_SINGLE_TLV("Playback Volume", T31_CHR, 0, 0x1f, 0, t31_hp_tlv),
	SOC_SINGLE("Playback Switch", T31_CHR, 5, 1, 0),
	SOC_SINGLE_TLV("Capture Volume", T31_CALCGR, 0, 0x1f, 0, t31_alc_tlv),
	SOC_SINGLE("Capture Switch", T31_CMICCR, 4, 1, 0),
	SOC_SINGLE("Mic Boost Volume", T31_CMICGAINR, 6, 3, 0),
	SOC_SINGLE_EXT("ALC Switch", SND_SOC_NOPM, 0, 1, 0, t31_alc_get,
		       t31_alc_put),
	SOC_SINGLE_TLV("ALC Max Gain Volume", T31_CAFG, 3, 7, 0,
		       t31_alc_max_tlv),
	SOC_SINGLE_TLV("ALC Min Gain Volume", T31_CAFG, 0, 7, 0,
		       t31_alc_min_tlv),
	{
		.iface = SNDRV_CTL_ELEM_IFACE_MIXER,
		.name = "ALC Gain",
		.access = SNDRV_CTL_ELEM_ACCESS_READ |
			  SNDRV_CTL_ELEM_ACCESS_VOLATILE,
		.info = snd_soc_info_volsw,
		.get = snd_soc_get_volsw,
		.private_value = SOC_SINGLE_VALUE(T31_CCAGVR, 0, 0, 0x1f, 0, 0),
	},
};

static int t31_dac_event(struct snd_soc_dapm_widget *w,
			 struct snd_kcontrol *kcontrol, int event)
{
	struct snd_soc_component *component =
		snd_soc_dapm_to_component(w->dapm);
	struct t31_codec *t31 = snd_soc_component_get_drvdata(component);

	switch (event) {
	case SND_SOC_DAPM_PRE_PMU:
		T31_RUN(t31, t31_dac_seq, true);
		gpiod_set_value_cansleep(t31->spk_en, 1);
		break;
	case SND_SOC_DAPM_POST_PMD:
		gpiod_set_value_cansleep(t31->spk_en, 0);
		T31_RUN(t31, t31_dac_off_seq, true);
		break;
	}

	return 0;
}

static int t31_adc_event(struct snd_soc_dapm_widget *w,
			 struct snd_kcontrol *kcontrol, int event)
{
	struct snd_soc_component *component =
		snd_soc_dapm_to_component(w->dapm);
	struct t31_codec *t31 = snd_soc_component_get_drvdata(component);

	switch (event) {
	case SND_SOC_DAPM_PRE_PMU:
		T31_RUN(t31, t31_adc_seq, false);
		break;
	case SND_SOC_DAPM_POST_PMD:
		T31_RUN(t31, t31_adc_off_seq, true);
		break;
	}

	return 0;
}

static const struct snd_soc_dapm_widget t31_widgets[] = {
	SND_SOC_DAPM_DAC_E("DAC", "Playback", SND_SOC_NOPM, 0, 0,
			   t31_dac_event,
			   SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMD),
	SND_SOC_DAPM_OUTPUT("HPOUT"),
	SND_SOC_DAPM_ADC_E("ADC", "Capture", SND_SOC_NOPM, 0, 0,
			   t31_adc_event,
			   SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMD),
	SND_SOC_DAPM_INPUT("MIC"),
};

static const struct snd_soc_dapm_route t31_routes[] = {
	{ "HPOUT", NULL, "DAC" },
	{ "ADC", NULL, "MIC" },
};

/* The analog part needs the master clock the AIC supplies while a stream runs */
static int t31_power_up(struct t31_codec *t31)
{
	mutex_lock(&t31->lock);
	if (!t31->powered) {
		T31_RUN(t31, t31_init_seq, true);
		T31_RUN(t31, t31_adc_seq, true);
		regmap_update_bits(t31->regmap, T31_CHR,
				   T31_CHR_UNMUTE | T31_CHR_GAIN,
				   T31_CHR_UNMUTE | T31_HP_GAIN_DEFAULT);
		regmap_update_bits(t31->regmap, T31_CMICCR,
				   T31_CMICCR_ALC_UNMUTE, T31_CMICCR_ALC_UNMUTE);
		regmap_update_bits(t31->regmap, T31_CALCGR, T31_CALCGR_GAIN,
				   t31->info->alc_gain);
		regmap_update_bits(t31->regmap, T31_CMICGAINR,
				   T31_CMICGAINR_BOOST,
				   FIELD_PREP(T31_CMICGAINR_BOOST,
					      t31->info->boost));
		t31->powered = true;
	}
	mutex_unlock(&t31->lock);

	return 0;
}

static const unsigned int t31_rates[] = {
	8000, 12000, 16000, 24000, 32000, 44100, 48000, 96000,
};

/* CSRR codes, in the order of t31_rates */
static const u8 t31_rate_codes[] = { 7, 6, 5, 4, 3, 2, 1, 0 };

static const struct snd_pcm_hw_constraint_list t31_rate_constraint = {
	.count = ARRAY_SIZE(t31_rates),
	.list = t31_rates,
};

static int t31_startup(struct snd_pcm_substream *substream,
		       struct snd_soc_dai *dai)
{
	struct t31_codec *t31 = snd_soc_component_get_drvdata(dai->component);
	int ret;

	ret = t31_power_up(t31);
	if (ret)
		return ret;

	return snd_pcm_hw_constraint_list(substream->runtime, 0,
					  SNDRV_PCM_HW_PARAM_RATE,
					  &t31_rate_constraint);
}

static int t31_hw_params(struct snd_pcm_substream *substream,
			 struct snd_pcm_hw_params *params,
			 struct snd_soc_dai *dai)
{
	struct t31_codec *t31 = snd_soc_component_get_drvdata(dai->component);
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
		regmap_update_bits(t31->regmap, T31_CDCR1, T31_CDCR1_VALID_LEN,
				   FIELD_PREP(T31_CDCR1_VALID_LEN, len));
	else
		regmap_update_bits(t31->regmap, T31_CACR,
				   T31_CACR_VALID_LEN | T31_CACR_MONO,
				   FIELD_PREP(T31_CACR_VALID_LEN, len) |
				   T31_CACR_MONO);

	for (i = 0; i < ARRAY_SIZE(t31_rates); i++)
		if (t31_rates[i] == params_rate(params))
			break;
	if (i == ARRAY_SIZE(t31_rates))
		return -EINVAL;

	regmap_update_bits(t31->regmap, T31_CSRR, T31_CSRR_RATE,
			   t31_rate_codes[i]);

	return 0;
}

static int t31_set_fmt(struct snd_soc_dai *dai, unsigned int fmt)
{
	if ((fmt & SND_SOC_DAIFMT_CLOCK_PROVIDER_MASK) != SND_SOC_DAIFMT_CBP_CFP)
		return -EINVAL;
	if ((fmt & SND_SOC_DAIFMT_FORMAT_MASK) != SND_SOC_DAIFMT_I2S)
		return -EINVAL;
	if ((fmt & SND_SOC_DAIFMT_INV_MASK) != SND_SOC_DAIFMT_NB_NF)
		return -EINVAL;

	return 0;
}

static const struct snd_soc_dai_ops t31_dai_ops = {
	.startup = t31_startup,
	.hw_params = t31_hw_params,
	.set_fmt = t31_set_fmt,
};

#define T31_FORMATS (SNDRV_PCM_FMTBIT_S16_LE | SNDRV_PCM_FMTBIT_S20_LE | \
		     SNDRV_PCM_FMTBIT_S24_LE)

static struct snd_soc_dai_driver t31_dai = {
	.name = "t31-hifi",
	.playback = {
		.stream_name = "Playback",
		.channels_min = 1,
		.channels_max = 1,
		.rates = SNDRV_PCM_RATE_KNOT,
		.rate_min = 8000,
		.rate_max = 96000,
		.formats = T31_FORMATS,
	},
	.capture = {
		.stream_name = "Capture",
		.channels_min = 1,
		.channels_max = 1,
		.rates = SNDRV_PCM_RATE_KNOT,
		.rate_min = 8000,
		.rate_max = 96000,
		.formats = T31_FORMATS,
	},
	.ops = &t31_dai_ops,
	.symmetric_rate = 1,
};

/*
 * The amplifier goes off and the controls' fields are kept. The analog part
 * is brought up again, with its delays, when the system resumes.
 */
static int t31_suspend(struct snd_soc_component *component)
{
	struct t31_codec *t31 = snd_soc_component_get_drvdata(component);
	unsigned int i, val;

	gpiod_set_value_cansleep(t31->spk_en, 0);

	mutex_lock(&t31->lock);
	if (t31->powered) {
		for (i = 0; i < ARRAY_SIZE(t31_saved_fields); i++) {
			regmap_read(t31->regmap, t31_saved_fields[i].reg, &val);
			t31->saved[i] = val & t31_saved_fields[i].mask;
		}
		t31->powered = false;
		t31->restore = true;
	}
	mutex_unlock(&t31->lock);

	clk_disable_unprepare(t31->clk);

	return 0;
}

static int t31_resume(struct snd_soc_component *component)
{
	struct t31_codec *t31 = snd_soc_component_get_drvdata(component);
	unsigned int i;
	int ret;

	ret = clk_prepare_enable(t31->clk);
	if (ret)
		return ret;

	if (t31->restore) {
		t31_power_up(t31);
		for (i = 0; i < ARRAY_SIZE(t31_saved_fields); i++)
			regmap_update_bits(t31->regmap, t31_saved_fields[i].reg,
					   t31_saved_fields[i].mask,
					   t31->saved[i]);
		t31->restore = false;
	}

	return 0;
}

static void t31_component_remove(struct snd_soc_component *component)
{
	struct t31_codec *t31 = snd_soc_component_get_drvdata(component);

	gpiod_set_value_cansleep(t31->spk_en, 0);
}

static const struct snd_soc_component_driver t31_component = {
	.remove			= t31_component_remove,
	.suspend		= t31_suspend,
	.resume			= t31_resume,
	.controls		= t31_controls,
	.num_controls		= ARRAY_SIZE(t31_controls),
	.dapm_widgets		= t31_widgets,
	.num_dapm_widgets	= ARRAY_SIZE(t31_widgets),
	.dapm_routes		= t31_routes,
	.num_dapm_routes	= ARRAY_SIZE(t31_routes),
};

static const struct regmap_config t31_regmap_config = {
	.reg_bits = 32,
	.reg_stride = 4,
	.val_bits = 32,
	.max_register = T31_CCAGVR,
};

static int t31_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct t31_codec *t31;
	void __iomem *regs;
	int ret;

	t31 = devm_kzalloc(dev, sizeof(*t31), GFP_KERNEL);
	if (!t31)
		return -ENOMEM;

	t31->info = device_get_match_data(dev);
	mutex_init(&t31->lock);

	regs = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(regs))
		return PTR_ERR(regs);

	t31->regmap = devm_regmap_init_mmio(dev, regs, &t31_regmap_config);
	if (IS_ERR(t31->regmap))
		return PTR_ERR(t31->regmap);

	t31->spk_en = devm_gpiod_get_optional(dev, "spk", GPIOD_OUT_LOW);
	if (IS_ERR(t31->spk_en))
		return dev_err_probe(dev, PTR_ERR(t31->spk_en),
				     "speaker enable gpio\n");

	t31->clk = devm_clk_get_enabled(dev, "aic");
	if (IS_ERR(t31->clk))
		return dev_err_probe(dev, PTR_ERR(t31->clk), "aic clock\n");

	platform_set_drvdata(pdev, t31);

	ret = devm_snd_soc_register_component(dev, &t31_component, &t31_dai, 1);
	if (ret)
		return dev_err_probe(dev, ret, "registering the component\n");

	return 0;
}

static const struct of_device_id t31_of_match[] = {
	{ .compatible = "ingenic,t23-acodec", .data = &t23_info },
	{ .compatible = "ingenic,t31-acodec", .data = &t31_info },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, t31_of_match);

static struct platform_driver t31_driver = {
	.probe = t31_probe,
	.driver = {
		.name = "t31-codec",
		.of_match_table = t31_of_match,
	},
};
module_platform_driver(t31_driver);

MODULE_DESCRIPTION("Ingenic T31 internal audio codec driver");
MODULE_LICENSE("GPL");
