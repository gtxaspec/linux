// SPDX-License-Identifier: GPL-2.0-only
/*
 * Ingenic A1 internal audio codec
 *
 * A stereo DAC with two headphone drivers, which the boards run into one or
 * two speaker amplifiers, and one mono ADC (left) fed by the analog
 * microphone. The codec is the I2S clock provider; the AIC gives it a
 * 256 * rate master clock. The registers are numbered (n << 2).
 *
 * The analog power-up sequences, their order and their delays are the ones
 * the codec has been brought up with so far; the delays include the
 * millisecond that the writes of the vendor access routine wait for. A bit
 * with no name is a step of such a sequence whose function is not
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

#define A1_GLB			0x000
#define A1_ADC_CTL		0x008
#define A1_MODE_CTL		0x00c
#define A1_DAC_CTL1		0x010
#define A1_DAC_CTL2		0x014
#define A1_DAC_VOL		0x018
#define A1_ADC_VOL		0x020
#define A1_GAIN			0x028
#define A1_DAC_POWER		0x080
#define A1_PRECHARGE		0x084
#define A1_ADC_ANL		0x088
#define A1_MIC_CTL		0x08c
#define A1_ALC_CTL1		0x090
#define A1_ALC_CTL2		0x094
#define A1_ADC_SIGNAL		0x098
#define A1_AUDIO		0x0a0
/*
 * The analog playback banks. The vendor register names do not match their
 * roles, these do: a DAC power bank and a headphone driver per channel.
 */
#define A1_DAC_L		0x0a4
#define A1_HP_L_CTL		0x0a8
#define A1_HP_L_GAIN		0x0ac
#define A1_HP_R_CTL		0x0b0
#define A1_HP_R_GAIN		0x0b4
#define A1_DAC_R		0x0b8
#define A1_SAMPLE_RATE		0x110
#define A1_AGC_FUNC		0x124
#define A1_GAIN_VALUE_4A	0x128
#define A1_PGA_GAIN		0x10c
#define A1_MAX_REGISTER		0x130

#define A1_ADC_CTL_MONO	BIT(0)
#define A1_ADC_CTL_LEN		GENMASK(6, 5)
#define A1_DAC_CTL1_LEN	GENMASK(6, 5)
#define A1_HP_UNMUTE		BIT(6)
#define A1_HP_GAIN		GENMASK(4, 0)
#define A1_ALC_CTL1_BOOST	GENMASK(7, 6)
#define A1_ADC_SIGNAL_GAIN	GENMASK(4, 0)
#define A1_GAIN_ALC		BIT(5)
#define A1_AGC_ALC		BIT(6)
#define A1_PGA_GAIN_ALC	BIT(5)
#define A1_RATE			GENMASK(2, 0)

/* The codes the codec has been run at so far */
#define A1_HP_GAIN_DEFAULT	0x18
#define A1_ALC_GAIN_DEFAULT	0x10
#define A1_BOOST_DEFAULT	2
/* The 0 dB codes of the digital gains */
#define A1_DAC_VOL_0DB		0xf1
#define A1_ADC_VOL_0DB		0xc3

struct a1_step {
	u16 reg;
	u8 mask;
	u8 val;
	u8 delay_ms;
};

#define STEP(r, m, v, d)	{ .reg = (r), .mask = (m), .val = (v), .delay_ms = (d) }

static const struct a1_step a1_init_seq[] = {
	STEP(A1_GLB, 0x03, 0x00, 2),
	STEP(A1_GLB, 0x03, 0x03, 1),
	STEP(A1_DAC_L, 0x30, 0x10, 1),
	STEP(A1_DAC_R, 0x30, 0x10, 20),
	STEP(A1_PRECHARGE, 0xff, 0x01, 1),
	STEP(A1_ADC_ANL, 0x20, 0x20, 20),
	/* The charge pump is brought up one step at a time */
	STEP(A1_PRECHARGE, 0xff, 0x01, 20),
	STEP(A1_PRECHARGE, 0xff, 0x03, 20),
	STEP(A1_PRECHARGE, 0xff, 0x07, 20),
	STEP(A1_PRECHARGE, 0xff, 0x0f, 20),
	STEP(A1_PRECHARGE, 0xff, 0x1f, 20),
	STEP(A1_PRECHARGE, 0xff, 0x3f, 20),
	STEP(A1_PRECHARGE, 0xff, 0x7f, 20),
	STEP(A1_PRECHARGE, 0xff, 0xff, 40),
	STEP(A1_PRECHARGE, 0xff, 0x02, 0),
};

/*
 * The microphone path is warmed up once, with the codec, so a stream then
 * starts in a few milliseconds. The same writes, without the delays, start
 * a stream. The gains are not part of it: the controls own them.
 */
static const struct a1_step a1_adc_seq[] = {
	STEP(A1_ADC_CTL, 0x01, 0x01, 1),
	STEP(A1_ADC_CTL, 0x18, 0x10, 1),
	STEP(A1_MODE_CTL, 0x3f, 0x3e, 1),
	STEP(A1_ALC_CTL1, 0x0f, 0x07, 11),
	STEP(A1_MIC_CTL, 0x80, 0x80, 1),
	STEP(A1_ADC_ANL, 0x10, 0x10, 1),
	STEP(A1_ADC_ANL, 0x08, 0x08, 1),
	STEP(A1_ADC_ANL, 0x07, 0x07, 1),
	STEP(A1_MIC_CTL, 0x20, 0x20, 1),
	STEP(A1_ALC_CTL2, 0x04, 0x04, 1),
	STEP(A1_ALC_CTL2, 0x08, 0x08, 1),
	STEP(A1_AUDIO, 0x40, 0x40, 1),
	STEP(A1_AUDIO, 0x20, 0x20, 1),
	STEP(A1_AUDIO, 0x10, 0x10, 1),
	STEP(A1_AUDIO, 0x80, 0x80, 1),
	STEP(A1_MIC_CTL, 0x40, 0x40, 1),
	/* Zero-crossing detection off: on, it makes a small noise at the start */
	STEP(A1_MIC_CTL, 0x10, 0x00, 1),
	STEP(A1_GAIN_VALUE_4A, 0xff, 0x0f, 1),
	/* High-pass filter on */
	STEP(A1_GAIN, 0x04, 0x00, 20),
};

static const struct a1_step a1_adc_off_seq[] = {
	STEP(A1_MIC_CTL, 0x10, 0x00, 1),
	STEP(A1_AUDIO, 0x20, 0x00, 1),
	STEP(A1_AUDIO, 0x40, 0x00, 1),
	STEP(A1_ALC_CTL2, 0x08, 0x00, 1),
	STEP(A1_ALC_CTL2, 0x04, 0x00, 1),
	STEP(A1_MIC_CTL, 0x20, 0x00, 1),
	STEP(A1_ADC_ANL, 0x10, 0x00, 1),
	STEP(A1_AUDIO, 0x10, 0x00, 1),
	STEP(A1_AUDIO, 0x80, 0x00, 1),
	STEP(A1_MIC_CTL, 0x40, 0x00, 0),
};

/*
 * Both DAC banks come up for every playback stream; a mono stream is sent
 * to both channels by the AIC. The headphone unmute and gain steps are
 * left out: a1_hp_apply() does them at the end.
 */
static const struct a1_step a1_dac_seq[] = {
	STEP(A1_MODE_CTL, 0xc0, 0xc0, 1),
	STEP(A1_DAC_CTL1, 0x18, 0x10, 1),
	STEP(A1_DAC_CTL1, 0x07, 0x00, 1),
	STEP(A1_DAC_CTL1, 0x80, 0x00, 1),
	STEP(A1_DAC_CTL2, 0xff, 0x0e, 1),
	STEP(A1_DAC_POWER, 0x0f, 0x05, 11),
	STEP(A1_DAC_L, 0x80, 0x80, 1),
	STEP(A1_DAC_L, 0x40, 0x40, 1),
	STEP(A1_DAC_R, 0x40, 0x40, 1),
	STEP(A1_DAC_L, 0x30, 0x20, 1),
	STEP(A1_DAC_R, 0x30, 0x20, 1),
	STEP(A1_HP_L_CTL, 0x10, 0x10, 1),
	STEP(A1_HP_R_CTL, 0x10, 0x10, 1),
	STEP(A1_HP_L_CTL, 0x20, 0x20, 1),
	STEP(A1_HP_R_CTL, 0x20, 0x20, 1),
	STEP(A1_DAC_L, 0x08, 0x08, 1),
	STEP(A1_DAC_R, 0x08, 0x08, 1),
	STEP(A1_DAC_L, 0x04, 0x04, 1),
	STEP(A1_DAC_R, 0x04, 0x04, 1),
	STEP(A1_DAC_L, 0x02, 0x02, 1),
	STEP(A1_DAC_R, 0x02, 0x02, 1),
	STEP(A1_DAC_L, 0x01, 0x01, 1),
	STEP(A1_DAC_R, 0x01, 0x01, 1),
};

static const struct a1_step a1_dac_off_seq[] = {
	STEP(A1_HP_L_CTL, 0x20, 0x00, 1),
	STEP(A1_HP_R_CTL, 0x20, 0x00, 1),
	STEP(A1_HP_L_CTL, 0x10, 0x00, 1),
	STEP(A1_HP_R_CTL, 0x10, 0x00, 1),
	STEP(A1_DAC_L, 0x02, 0x00, 1),
	STEP(A1_DAC_R, 0x02, 0x00, 1),
	STEP(A1_DAC_L, 0x04, 0x00, 1),
	STEP(A1_DAC_R, 0x04, 0x00, 1),
	STEP(A1_DAC_L, 0x08, 0x00, 1),
	STEP(A1_DAC_R, 0x08, 0x00, 1),
	STEP(A1_DAC_L, 0x30, 0x10, 1),
	STEP(A1_DAC_R, 0x30, 0x10, 1),
	STEP(A1_DAC_L, 0x40, 0x00, 1),
	STEP(A1_DAC_R, 0x40, 0x00, 1),
	STEP(A1_DAC_L, 0x80, 0x00, 1),
	STEP(A1_DAC_L, 0x01, 0x00, 1),
	STEP(A1_DAC_R, 0x01, 0x00, 10),
};

/* The fields of the registers a user can set, kept across a suspend */
static const struct {
	u16 reg;
	u8 mask;
} a1_saved_fields[] = {
	{ A1_HP_L_GAIN, A1_HP_GAIN },
	{ A1_HP_R_GAIN, A1_HP_GAIN },
	{ A1_HP_L_CTL, A1_HP_UNMUTE },
	{ A1_HP_R_CTL, A1_HP_UNMUTE },
	{ A1_ADC_SIGNAL, A1_ADC_SIGNAL_GAIN },
	{ A1_ALC_CTL1, A1_ALC_CTL1_BOOST },
	{ A1_ADC_VOL, 0xff },
	{ A1_AGC_FUNC, A1_AGC_ALC },
	{ A1_GAIN, A1_GAIN_ALC },
};

struct a1_codec {
	struct regmap *regmap;
	struct clk *clk;
	struct gpio_desc *spk_en;
	struct gpio_desc *spk_right_en;
	struct mutex lock;	/* the one-time power-up */
	bool powered;
	bool restore;
	u8 saved[ARRAY_SIZE(a1_saved_fields)];
};

static void a1_run(struct a1_codec *a1, const struct a1_step *seq,
		   unsigned int n, bool delays)
{
	unsigned int i;

	for (i = 0; i < n; i++) {
		regmap_update_bits(a1->regmap, seq[i].reg, seq[i].mask,
				   seq[i].val);
		if (delays && seq[i].delay_ms)
			msleep(seq[i].delay_ms);
	}
}

/*
 * The headphone drivers are muted with their gain at zero while they are
 * switched on or off, and the gain and the unmute bit the controls hold
 * are applied after. The controls keep writing the registers meanwhile.
 */
struct a1_hp {
	unsigned int gain[2];
	unsigned int unmute[2];
};

static void a1_hp_save(struct a1_codec *a1, struct a1_hp *hp)
{
	static const u16 gain[2] = { A1_HP_L_GAIN, A1_HP_R_GAIN };
	static const u16 ctl[2] = { A1_HP_L_CTL, A1_HP_R_CTL };
	unsigned int i;

	for (i = 0; i < 2; i++) {
		regmap_read(a1->regmap, gain[i], &hp->gain[i]);
		regmap_read(a1->regmap, ctl[i], &hp->unmute[i]);
		hp->gain[i] &= A1_HP_GAIN;
		hp->unmute[i] &= A1_HP_UNMUTE;
	}
}

static void a1_hp_mute(struct a1_codec *a1)
{
	regmap_update_bits(a1->regmap, A1_HP_L_GAIN, A1_HP_GAIN, 0);
	usleep_range(1000, 2000);
	regmap_update_bits(a1->regmap, A1_HP_R_GAIN, A1_HP_GAIN, 0);
	usleep_range(1000, 2000);
	regmap_update_bits(a1->regmap, A1_HP_L_CTL, A1_HP_UNMUTE, 0);
	usleep_range(1000, 2000);
	regmap_update_bits(a1->regmap, A1_HP_R_CTL, A1_HP_UNMUTE, 0);
	usleep_range(1000, 2000);
}

static void a1_hp_apply(struct a1_codec *a1, const struct a1_hp *hp)
{
	regmap_update_bits(a1->regmap, A1_HP_L_CTL, A1_HP_UNMUTE, hp->unmute[0]);
	usleep_range(1000, 2000);
	regmap_update_bits(a1->regmap, A1_HP_R_CTL, A1_HP_UNMUTE, hp->unmute[1]);
	usleep_range(1000, 2000);
	regmap_update_bits(a1->regmap, A1_HP_L_GAIN, A1_HP_GAIN, hp->gain[0]);
	usleep_range(1000, 2000);
	regmap_update_bits(a1->regmap, A1_HP_R_GAIN, A1_HP_GAIN, hp->gain[1]);
	msleep(20);
}

/* The scale of the capture gain is the vendor's; the others are raw codes */
static DECLARE_TLV_DB_SCALE(a1_alc_tlv, -1800, 150, 0);

/*
 * The ALC is on when the AGC function is selected and the PGA gain follows
 * it: two registers, one switch. Off also releases the PGA gain bit.
 */
static int a1_alc_get(struct snd_kcontrol *kcontrol,
		      struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component = snd_kcontrol_chip(kcontrol);
	struct a1_codec *a1 = snd_soc_component_get_drvdata(component);
	unsigned int val;

	regmap_read(a1->regmap, A1_AGC_FUNC, &val);
	ucontrol->value.integer.value[0] = !!(val & A1_AGC_ALC);

	return 0;
}

static int a1_alc_put(struct snd_kcontrol *kcontrol,
		      struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component = snd_kcontrol_chip(kcontrol);
	struct a1_codec *a1 = snd_soc_component_get_drvdata(component);
	unsigned int on = !!ucontrol->value.integer.value[0];
	bool changed = false;
	int ret;

	ret = regmap_update_bits_check(a1->regmap, A1_AGC_FUNC, A1_AGC_ALC,
				       on ? A1_AGC_ALC : 0, &changed);
	if (ret)
		return ret;

	regmap_update_bits(a1->regmap, A1_GAIN, A1_GAIN_ALC,
			   on ? A1_GAIN_ALC : 0);
	if (!on)
		regmap_update_bits(a1->regmap, A1_PGA_GAIN, A1_PGA_GAIN_ALC, 0);

	return changed;
}

/* The capture switch mutes the digital ADC gain: 0 is mute, the rest a gain */
static int a1_capture_sw_get(struct snd_kcontrol *kcontrol,
			     struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component = snd_kcontrol_chip(kcontrol);
	struct a1_codec *a1 = snd_soc_component_get_drvdata(component);
	unsigned int val;

	regmap_read(a1->regmap, A1_ADC_VOL, &val);
	ucontrol->value.integer.value[0] = !!(val & 0xff);

	return 0;
}

static int a1_capture_sw_put(struct snd_kcontrol *kcontrol,
			     struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component = snd_kcontrol_chip(kcontrol);
	struct a1_codec *a1 = snd_soc_component_get_drvdata(component);
	unsigned int on = !!ucontrol->value.integer.value[0];
	unsigned int val;

	regmap_read(a1->regmap, A1_ADC_VOL, &val);
	if (on == !!(val & 0xff))
		return 0;

	regmap_write(a1->regmap, A1_ADC_VOL, on ? A1_ADC_VOL_0DB : 0);

	return 1;
}

/*
 * The scale of the playback and boost codes is not known, they are raw.
 * The ALC gain readout and the ALC range are left out: the registers are
 * not sure enough.
 */
static const struct snd_kcontrol_new a1_controls[] = {
	SOC_DOUBLE_R("Playback Volume", A1_HP_L_GAIN, A1_HP_R_GAIN, 0, 0x1f, 0),
	SOC_DOUBLE_R("Playback Switch", A1_HP_L_CTL, A1_HP_R_CTL, 6, 1, 0),
	SOC_SINGLE_TLV("Capture Volume", A1_ADC_SIGNAL, 0, 0x1f, 0,
		       a1_alc_tlv),
	SOC_SINGLE_EXT("Capture Switch", SND_SOC_NOPM, 0, 1, 0,
		       a1_capture_sw_get, a1_capture_sw_put),
	SOC_SINGLE("Mic Boost Volume", A1_ALC_CTL1, 6, 3, 0),
	SOC_SINGLE_EXT("ALC Switch", SND_SOC_NOPM, 0, 1, 0, a1_alc_get,
		       a1_alc_put),
};

static int a1_dac_event(struct snd_soc_dapm_widget *w,
			struct snd_kcontrol *kcontrol, int event)
{
	struct snd_soc_component *component =
		snd_soc_dapm_to_component(w->dapm);
	struct a1_codec *a1 = snd_soc_component_get_drvdata(component);
	struct a1_hp hp;

	switch (event) {
	case SND_SOC_DAPM_PRE_PMU:
		a1_hp_save(a1, &hp);
		a1_hp_mute(a1);
		a1_run(a1, a1_dac_seq, ARRAY_SIZE(a1_dac_seq), true);
		a1_hp_apply(a1, &hp);
		gpiod_set_value_cansleep(a1->spk_en, 1);
		gpiod_set_value_cansleep(a1->spk_right_en, 1);
		break;
	case SND_SOC_DAPM_POST_PMD:
		gpiod_set_value_cansleep(a1->spk_en, 0);
		gpiod_set_value_cansleep(a1->spk_right_en, 0);
		a1_hp_save(a1, &hp);
		a1_hp_mute(a1);
		a1_run(a1, a1_dac_off_seq, ARRAY_SIZE(a1_dac_off_seq), true);
		a1_hp_apply(a1, &hp);
		break;
	}

	return 0;
}

static int a1_adc_event(struct snd_soc_dapm_widget *w,
			struct snd_kcontrol *kcontrol, int event)
{
	struct snd_soc_component *component =
		snd_soc_dapm_to_component(w->dapm);
	struct a1_codec *a1 = snd_soc_component_get_drvdata(component);

	switch (event) {
	case SND_SOC_DAPM_PRE_PMU:
		a1_run(a1, a1_adc_seq, ARRAY_SIZE(a1_adc_seq), false);
		break;
	case SND_SOC_DAPM_POST_PMD:
		a1_run(a1, a1_adc_off_seq, ARRAY_SIZE(a1_adc_off_seq), true);
		break;
	}

	return 0;
}

static const struct snd_soc_dapm_widget a1_widgets[] = {
	SND_SOC_DAPM_DAC_E("DAC", "Playback", SND_SOC_NOPM, 0, 0,
			   a1_dac_event,
			   SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMD),
	SND_SOC_DAPM_OUTPUT("HPOUTL"),
	SND_SOC_DAPM_OUTPUT("HPOUTR"),
	SND_SOC_DAPM_ADC_E("ADC", "Capture", SND_SOC_NOPM, 0, 0,
			   a1_adc_event,
			   SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMD),
	SND_SOC_DAPM_INPUT("MIC"),
};

static const struct snd_soc_dapm_route a1_routes[] = {
	{ "HPOUTL", NULL, "DAC" },
	{ "HPOUTR", NULL, "DAC" },
	{ "ADC", NULL, "MIC" },
};

/* The analog part needs the master clock the AIC supplies while a stream runs */
static int a1_power_up(struct a1_codec *a1)
{
	mutex_lock(&a1->lock);
	if (!a1->powered) {
		a1_run(a1, a1_init_seq, ARRAY_SIZE(a1_init_seq), true);
		a1_run(a1, a1_adc_seq, ARRAY_SIZE(a1_adc_seq), true);
		regmap_update_bits(a1->regmap, A1_HP_L_GAIN, A1_HP_GAIN,
				   A1_HP_GAIN_DEFAULT);
		regmap_update_bits(a1->regmap, A1_HP_R_GAIN, A1_HP_GAIN,
				   A1_HP_GAIN_DEFAULT);
		regmap_update_bits(a1->regmap, A1_HP_L_CTL, A1_HP_UNMUTE,
				   A1_HP_UNMUTE);
		regmap_update_bits(a1->regmap, A1_HP_R_CTL, A1_HP_UNMUTE,
				   A1_HP_UNMUTE);
		regmap_update_bits(a1->regmap, A1_ADC_SIGNAL,
				   A1_ADC_SIGNAL_GAIN, A1_ALC_GAIN_DEFAULT);
		regmap_update_bits(a1->regmap, A1_ALC_CTL1, A1_ALC_CTL1_BOOST,
				   FIELD_PREP(A1_ALC_CTL1_BOOST,
					      A1_BOOST_DEFAULT));
		regmap_write(a1->regmap, A1_DAC_VOL, A1_DAC_VOL_0DB);
		regmap_write(a1->regmap, A1_ADC_VOL, A1_ADC_VOL_0DB);
		a1->powered = true;
	}
	mutex_unlock(&a1->lock);

	return 0;
}

static const unsigned int a1_rates[] = {
	8000, 12000, 16000, 24000, 32000, 44100, 48000, 96000,
};

/* The rate codes, in the order of a1_rates */
static const u8 a1_rate_codes[] = { 7, 6, 5, 4, 3, 2, 1, 0 };

static const struct snd_pcm_hw_constraint_list a1_rate_constraint = {
	.count = ARRAY_SIZE(a1_rates),
	.list = a1_rates,
};

static int a1_startup(struct snd_pcm_substream *substream,
		      struct snd_soc_dai *dai)
{
	struct a1_codec *a1 = snd_soc_component_get_drvdata(dai->component);
	int ret;

	ret = a1_power_up(a1);
	if (ret)
		return ret;

	return snd_pcm_hw_constraint_list(substream->runtime, 0,
					  SNDRV_PCM_HW_PARAM_RATE,
					  &a1_rate_constraint);
}

static int a1_hw_params(struct snd_pcm_substream *substream,
			struct snd_pcm_hw_params *params,
			struct snd_soc_dai *dai)
{
	struct a1_codec *a1 = snd_soc_component_get_drvdata(dai->component);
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
		regmap_update_bits(a1->regmap, A1_DAC_CTL1, A1_DAC_CTL1_LEN,
				   FIELD_PREP(A1_DAC_CTL1_LEN, len));
	else
		regmap_update_bits(a1->regmap, A1_ADC_CTL,
				   A1_ADC_CTL_LEN | A1_ADC_CTL_MONO,
				   FIELD_PREP(A1_ADC_CTL_LEN, len) |
				   A1_ADC_CTL_MONO);

	for (i = 0; i < ARRAY_SIZE(a1_rates); i++)
		if (a1_rates[i] == params_rate(params))
			break;
	if (i == ARRAY_SIZE(a1_rates))
		return -EINVAL;

	/* The vendor sets the rate for capture only; both directions share it */
	regmap_update_bits(a1->regmap, A1_SAMPLE_RATE, A1_RATE,
			   a1_rate_codes[i]);

	return 0;
}

static int a1_set_fmt(struct snd_soc_dai *dai, unsigned int fmt)
{
	if ((fmt & SND_SOC_DAIFMT_CLOCK_PROVIDER_MASK) != SND_SOC_DAIFMT_CBP_CFP)
		return -EINVAL;
	if ((fmt & SND_SOC_DAIFMT_FORMAT_MASK) != SND_SOC_DAIFMT_I2S)
		return -EINVAL;
	if ((fmt & SND_SOC_DAIFMT_INV_MASK) != SND_SOC_DAIFMT_NB_NF)
		return -EINVAL;

	return 0;
}

static const struct snd_soc_dai_ops a1_dai_ops = {
	.startup = a1_startup,
	.hw_params = a1_hw_params,
	.set_fmt = a1_set_fmt,
};

#define A1_FORMATS (SNDRV_PCM_FMTBIT_S16_LE | SNDRV_PCM_FMTBIT_S20_LE | \
		    SNDRV_PCM_FMTBIT_S24_LE)

static struct snd_soc_dai_driver a1_dai = {
	.name = "a1-hifi",
	.playback = {
		.stream_name = "Playback",
		.channels_min = 1,
		.channels_max = 2,
		.rates = SNDRV_PCM_RATE_KNOT,
		.rate_min = 8000,
		.rate_max = 96000,
		.formats = A1_FORMATS,
	},
	.capture = {
		.stream_name = "Capture",
		.channels_min = 1,
		.channels_max = 1,
		.rates = SNDRV_PCM_RATE_KNOT,
		.rate_min = 8000,
		.rate_max = 96000,
		.formats = A1_FORMATS,
	},
	.ops = &a1_dai_ops,
	.symmetric_rate = 1,
};

/*
 * The amplifiers go off and the controls' fields are kept. The analog part
 * is brought up again, with its delays, when the system resumes.
 */
static int a1_suspend(struct snd_soc_component *component)
{
	struct a1_codec *a1 = snd_soc_component_get_drvdata(component);
	unsigned int i, val;

	gpiod_set_value_cansleep(a1->spk_en, 0);
	gpiod_set_value_cansleep(a1->spk_right_en, 0);

	mutex_lock(&a1->lock);
	if (a1->powered) {
		for (i = 0; i < ARRAY_SIZE(a1_saved_fields); i++) {
			regmap_read(a1->regmap, a1_saved_fields[i].reg, &val);
			a1->saved[i] = val & a1_saved_fields[i].mask;
		}
		a1->powered = false;
		a1->restore = true;
	}
	mutex_unlock(&a1->lock);

	clk_disable_unprepare(a1->clk);

	return 0;
}

static int a1_resume(struct snd_soc_component *component)
{
	struct a1_codec *a1 = snd_soc_component_get_drvdata(component);
	unsigned int i;
	int ret;

	ret = clk_prepare_enable(a1->clk);
	if (ret)
		return ret;

	if (a1->restore) {
		a1_power_up(a1);
		for (i = 0; i < ARRAY_SIZE(a1_saved_fields); i++)
			regmap_update_bits(a1->regmap, a1_saved_fields[i].reg,
					   a1_saved_fields[i].mask,
					   a1->saved[i]);
		a1->restore = false;
	}

	return 0;
}

static void a1_component_remove(struct snd_soc_component *component)
{
	struct a1_codec *a1 = snd_soc_component_get_drvdata(component);

	gpiod_set_value_cansleep(a1->spk_en, 0);
	gpiod_set_value_cansleep(a1->spk_right_en, 0);
}

static const struct snd_soc_component_driver a1_component = {
	.remove			= a1_component_remove,
	.suspend		= a1_suspend,
	.resume			= a1_resume,
	.controls		= a1_controls,
	.num_controls		= ARRAY_SIZE(a1_controls),
	.dapm_widgets		= a1_widgets,
	.num_dapm_widgets	= ARRAY_SIZE(a1_widgets),
	.dapm_routes		= a1_routes,
	.num_dapm_routes	= ARRAY_SIZE(a1_routes),
};

static const struct regmap_config a1_regmap_config = {
	.reg_bits = 32,
	.reg_stride = 4,
	.val_bits = 32,
	.max_register = A1_MAX_REGISTER,
};

static int a1_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct a1_codec *a1;
	void __iomem *regs;
	int ret;

	a1 = devm_kzalloc(dev, sizeof(*a1), GFP_KERNEL);
	if (!a1)
		return -ENOMEM;

	mutex_init(&a1->lock);

	regs = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(regs))
		return PTR_ERR(regs);

	a1->regmap = devm_regmap_init_mmio(dev, regs, &a1_regmap_config);
	if (IS_ERR(a1->regmap))
		return PTR_ERR(a1->regmap);

	a1->spk_en = devm_gpiod_get_optional(dev, "spk", GPIOD_OUT_LOW);
	if (IS_ERR(a1->spk_en))
		return dev_err_probe(dev, PTR_ERR(a1->spk_en),
				     "speaker enable gpio\n");

	a1->spk_right_en = devm_gpiod_get_optional(dev, "spk-right",
						   GPIOD_OUT_LOW);
	if (IS_ERR(a1->spk_right_en))
		return dev_err_probe(dev, PTR_ERR(a1->spk_right_en),
				     "right speaker enable gpio\n");

	a1->clk = devm_clk_get_enabled(dev, "aic");
	if (IS_ERR(a1->clk))
		return dev_err_probe(dev, PTR_ERR(a1->clk), "aic clock\n");

	platform_set_drvdata(pdev, a1);

	ret = devm_snd_soc_register_component(dev, &a1_component, &a1_dai, 1);
	if (ret)
		return dev_err_probe(dev, ret, "registering the component\n");

	return 0;
}

static const struct of_device_id a1_of_match[] = {
	{ .compatible = "ingenic,a1-acodec" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, a1_of_match);

static struct platform_driver a1_driver = {
	.probe = a1_probe,
	.driver = {
		.name = "a1-codec",
		.of_match_table = a1_of_match,
	},
};
module_platform_driver(a1_driver);

MODULE_DESCRIPTION("Ingenic A1 internal audio codec driver");
MODULE_LICENSE("GPL");
