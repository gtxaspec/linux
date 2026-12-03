// SPDX-License-Identifier: GPL-2.0-only
/*
 * Ingenic T40 internal audio codec
 *
 * One DAC to the headphone output, which the boards run into a speaker
 * amplifier, and a stereo ADC pair fed by the analog microphones. The codec
 * is the I2S clock provider; the AIC gives it a 256 * rate master clock.
 * Capture is mono from the right ADC, with the codec left in stereo mode and
 * the AIC picking the right slot, as the boards have been run so far.
 *
 * The register file has the T31 layout with its analog part laid out again
 * for two channels. The power-up sequences, their order and their delays are
 * the ones the codec has been brought up with so far, and every write is
 * followed by 1 ms at least; a bit with no name is a step of such a sequence
 * whose function is not documented.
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

#define T40_CGR		0x000
#define T40_CACR	0x008
#define T40_CACR2	0x00c
#define T40_CDCR1	0x010
#define T40_CDCR2	0x014
#define T40_CGAINLR	0x028
#define T40_POWER	0x080
#define T40_CCR		0x084
#define T40_CAACR	0x088
#define T40_CMICCR	0x08c
#define T40_CMICGAINR	0x090
#define T40_CALCGR	0x094
#define T40_CANACR	0x098
#define T40_CANACR2	0x09c
#define T40_ADCPWR	0x0a0
#define T40_DACPWR	0x0a4
#define T40_HPDRV	0x0a8
#define T40_HPGAIN	0x0ac
#define T40_CSRR	0x110
#define T40_CSRR2	0x150
#define T40_CAFG_L	0x124
#define T40_CAFG_R	0x164

#define T40_CACR_VALID_LEN	GENMASK(6, 5)
#define T40_CDCR1_VALID_LEN	GENMASK(6, 5)
#define T40_CMICCR_UNMUTE_R	BIT(3)
#define T40_CMICGAINR_BOOST_R	GENMASK(5, 4)
#define T40_CANACR2_GAIN	GENMASK(4, 0)
#define T40_HPDRV_UNMUTE	BIT(6)
#define T40_HPGAIN_GAIN		GENMASK(4, 0)
#define T40_CGAINLR_ALC_R	BIT(4)
#define T40_CGAINLR_ALC_L	BIT(5)
#define T40_CMICCR_UNMUTE_L	BIT(7)
#define T40_CMICGAINR_BOOST_L	GENMASK(7, 6)
#define T40_CAFG_ALC		BIT(6)
#define T40_CSRR_RATE		GENMASK(2, 0)

/* The levels the codec has been run at so far */
#define T40_HP_GAIN_DEFAULT	0x18
#define T40_ALC_GAIN_DEFAULT	0x10
#define T40_BOOST_DEFAULT	3

struct t40_step {
	u16 reg;
	u8 mask;
	u8 val;
	u8 delay_ms;
};

#define STEP(r, m, v, d)	{ .reg = (r), .mask = (m), .val = (v), .delay_ms = (d) }

static const struct t40_step t40_init_seq[] = {
	STEP(T40_CGR, 0x03, 0x00, 2),
	STEP(T40_CGR, 0x03, 0x03, 1),
	/* The DC voltage of the DAC output */
	STEP(T40_HPDRV, 0x03, 0x01, 1),
	STEP(T40_HPDRV, 0x30, 0x10, 1),
	STEP(T40_CCR, 0xff, 0x01, 1),
	STEP(T40_CAACR, BIT(5), BIT(5), 1),
	/* The charge pump is brought up one step at a time */
	STEP(T40_CCR, 0xff, 0x01, 21),
	STEP(T40_CCR, 0xff, 0x03, 21),
	STEP(T40_CCR, 0xff, 0x07, 21),
	STEP(T40_CCR, 0xff, 0x0f, 21),
	STEP(T40_CCR, 0xff, 0x1f, 21),
	STEP(T40_CCR, 0xff, 0x3f, 21),
	STEP(T40_CCR, 0xff, 0x7f, 21),
	STEP(T40_CCR, 0xff, 0xff, 41),
	STEP(T40_CCR, 0xff, 0x02, 1),
	{ /* sentinel */ }
};

/*
 * Both ADC channels are brought up, the left one is switched off again by
 * the last rows. The mute, gain and ALC fields a user can set are written
 * once, with the codec, not here.
 */
static const struct t40_step t40_adc_seq[] = {
	STEP(T40_CACR, BIT(0), 0, 1),
	STEP(T40_CACR, GENMASK(4, 3), 0x02 << 3, 1),
	STEP(T40_CACR2, GENMASK(5, 0), 0x3e, 1),
	STEP(T40_CAACR, BIT(4), BIT(4), 1),
	STEP(T40_CMICGAINR, GENMASK(3, 0), 0x07, 1),
	STEP(T40_CAACR, BIT(3), BIT(3), 1),
	STEP(T40_CAACR, GENMASK(2, 0), 0x00, 1),
	STEP(T40_CMICCR, BIT(5), BIT(5), 1),
	STEP(T40_CMICCR, BIT(1), BIT(1), 1),
	STEP(T40_CALCGR, BIT(0), BIT(0), 1),
	STEP(T40_CALCGR, BIT(2), BIT(2), 1),
	STEP(T40_CALCGR, BIT(1), BIT(1), 1),
	STEP(T40_CALCGR, BIT(3), BIT(3), 1),
	STEP(T40_ADCPWR, BIT(2), BIT(2), 1),
	STEP(T40_ADCPWR, BIT(6), BIT(6), 1),
	STEP(T40_ADCPWR, BIT(1), BIT(1), 1),
	STEP(T40_ADCPWR, BIT(5), BIT(5), 1),
	STEP(T40_ADCPWR, BIT(0), BIT(0), 1),
	STEP(T40_ADCPWR, BIT(4), BIT(4), 1),
	STEP(T40_ADCPWR, BIT(3), BIT(3), 1),
	STEP(T40_ADCPWR, BIT(7), BIT(7), 1),
	STEP(T40_CMICCR, BIT(2), BIT(2), 1),
	STEP(T40_CMICCR, BIT(6), BIT(6), 1),
	STEP(T40_CMICCR, BIT(0), 0, 1),
	/* The left channel off, the right one on */
	STEP(T40_CMICCR, 0xf7, 0x06, 1),
	STEP(T40_CALCGR, 0xff, 0x03, 1),
	STEP(T40_ADCPWR, 0xff, 0x0f, 21),
	STEP(T40_CMICGAINR, GENMASK(3, 0), 0x03, 11),
	{ /* sentinel */ }
};

/*
 * The left microphone alone, as the vendor driver brings it up when it is
 * asked for the left channel; the mute and gain fields are the controls'.
 */
static const struct t40_step t40_adc_left_seq[] = {
	STEP(T40_CACR, BIT(0), BIT(0), 1),
	STEP(T40_CACR, GENMASK(4, 3), 0x02 << 3, 1),
	STEP(T40_CACR2, GENMASK(5, 0), 0x3e, 1),
	STEP(T40_CAACR, BIT(4), BIT(4), 1),
	STEP(T40_CMICGAINR, GENMASK(3, 0), 0x07, 1),
	STEP(T40_CAACR, BIT(3), BIT(3), 1),
	STEP(T40_CAACR, GENMASK(2, 0), 0x00, 1),
	STEP(T40_CMICCR, BIT(5), BIT(5), 1),
	STEP(T40_CALCGR, BIT(2), BIT(2), 1),
	STEP(T40_CALCGR, BIT(3), BIT(3), 1),
	STEP(T40_ADCPWR, BIT(6), BIT(6), 1),
	STEP(T40_ADCPWR, BIT(5), BIT(5), 1),
	STEP(T40_ADCPWR, BIT(4), BIT(4), 1),
	STEP(T40_ADCPWR, BIT(7), BIT(7), 1),
	STEP(T40_CMICCR, BIT(6), BIT(6), 1),
	STEP(T40_CMICCR, BIT(4), 0, 21),
	STEP(T40_CMICGAINR, GENMASK(3, 0), 0x03, 11),
	{ /* sentinel */ }
};

static const struct t40_step t40_adc_left_off_seq[] = {
	STEP(T40_CMICCR, BIT(4), 0, 1),
	STEP(T40_ADCPWR, BIT(5), 0, 1),
	STEP(T40_ADCPWR, BIT(6), 0, 1),
	STEP(T40_CALCGR, BIT(5), 0, 1),
	STEP(T40_CALCGR, BIT(4), 0, 1),
	STEP(T40_CMICCR, BIT(5), 0, 1),
	STEP(T40_CAACR, BIT(4), 0, 1),
	STEP(T40_ADCPWR, BIT(4), 0, 1),
	STEP(T40_ADCPWR, BIT(7), 0, 1),
	STEP(T40_CMICCR, BIT(6), 0, 21),
	{ /* sentinel */ }
};

/* Both channels, whichever was on */
static const struct t40_step t40_adc_off_seq[] = {
	STEP(T40_CMICCR, BIT(0), 0, 1),
	STEP(T40_CMICCR, BIT(4), 0, 1),
	STEP(T40_ADCPWR, BIT(1), 0, 1),
	STEP(T40_ADCPWR, BIT(5), 0, 1),
	STEP(T40_ADCPWR, BIT(2), 0, 1),
	STEP(T40_ADCPWR, BIT(6), 0, 1),
	STEP(T40_CALCGR, BIT(1), 0, 1),
	STEP(T40_CALCGR, BIT(5), 0, 1),
	STEP(T40_CALCGR, BIT(0), 0, 1),
	STEP(T40_CALCGR, BIT(4), 0, 1),
	STEP(T40_CMICCR, BIT(1), 0, 1),
	STEP(T40_CMICCR, BIT(5), 0, 1),
	STEP(T40_CAACR, BIT(4), 0, 1),
	STEP(T40_ADCPWR, BIT(0), 0, 1),
	STEP(T40_ADCPWR, BIT(4), 0, 1),
	STEP(T40_ADCPWR, BIT(3), 0, 1),
	STEP(T40_ADCPWR, BIT(7), 0, 1),
	STEP(T40_CMICCR, BIT(2), 0, 1),
	STEP(T40_CMICCR, BIT(6), 0, 21),
	{ /* sentinel */ }
};

/*
 * hw_params has set the DAC valid length by now, so its field is left alone.
 * The headphone mute and gain belong to the controls.
 */
static const struct t40_step t40_dac_seq[] = {
	STEP(T40_CACR2, GENMASK(7, 6), 0x03 << 6, 1),
	STEP(T40_CDCR1, 0x9f, 0x10, 1),
	STEP(T40_CDCR2, 0xff, 0x0e, 1),
	STEP(T40_DACPWR, BIT(7), BIT(7), 1),
	STEP(T40_POWER, GENMASK(3, 0), 0x07, 1),
	STEP(T40_DACPWR, BIT(6), BIT(6), 1),
	/* Pop suppression */
	STEP(T40_DACPWR, GENMASK(5, 4), 0x02 << 4, 1),
	STEP(T40_HPDRV, BIT(4), BIT(4), 1),
	STEP(T40_HPDRV, BIT(5), BIT(5), 1),
	STEP(T40_DACPWR, BIT(3), BIT(3), 1),
	STEP(T40_DACPWR, BIT(2), BIT(2), 1),
	STEP(T40_DACPWR, BIT(1), BIT(1), 1),
	STEP(T40_DACPWR, BIT(0), BIT(0), 1),
	{ /* sentinel */ }
};

/* The gain goes to zero first, so that the driver is quiet while it goes off */
static const struct t40_step t40_dac_off_seq[] = {
	STEP(T40_HPGAIN, T40_HPGAIN_GAIN, 0, 1),
	STEP(T40_HPDRV, T40_HPDRV_UNMUTE, 0, 1),
	STEP(T40_HPDRV, BIT(5), 0, 1),
	STEP(T40_HPDRV, BIT(4), 0, 1),
	STEP(T40_DACPWR, BIT(1), 0, 1),
	STEP(T40_DACPWR, BIT(2), 0, 1),
	STEP(T40_DACPWR, BIT(3), 0, 1),
	STEP(T40_DACPWR, GENMASK(5, 4), 0x01 << 4, 1),
	STEP(T40_DACPWR, BIT(6), 0, 1),
	STEP(T40_DACPWR, BIT(7), 0, 1),
	STEP(T40_DACPWR, BIT(0), 0, 21),
	{ /* sentinel */ }
};

/* The fields of the registers a user can set, kept across a suspend */
static const struct {
	u16 reg;
	u8 mask;
} t40_saved_fields[] = {
	{ T40_HPGAIN, T40_HPGAIN_GAIN },
	{ T40_CANACR2, T40_CANACR2_GAIN },
	{ T40_CMICCR, T40_CMICCR_UNMUTE_R },
	{ T40_CMICGAINR, T40_CMICGAINR_BOOST_R },
	{ T40_CGAINLR, T40_CGAINLR_ALC_R },
	{ T40_CAFG_R, 0x7f },
	{ T40_CANACR, T40_CANACR2_GAIN },
	{ T40_CMICCR, T40_CMICCR_UNMUTE_L },
	{ T40_CMICGAINR, T40_CMICGAINR_BOOST_L },
	{ T40_CGAINLR, T40_CGAINLR_ALC_L },
	{ T40_CAFG_L, 0x7f },
};

struct t40_codec {
	struct regmap *regmap;
	struct clk *clk;
	struct gpio_desc *spk_en;
	struct mutex lock;	/* the one-time power-up, the headphone mute */
	bool powered;
	bool restore;
	bool dac_on;
	bool left;
	bool hp_muted;
	u8 saved[ARRAY_SIZE(t40_saved_fields)];
};

static void t40_run(struct t40_codec *t40, const struct t40_step *seq)
{
	for (; seq->mask; seq++) {
		regmap_update_bits(t40->regmap, seq->reg, seq->mask, seq->val);
		if (seq->delay_ms)
			msleep(seq->delay_ms);
	}
}

static DECLARE_TLV_DB_SCALE(t40_hp_tlv, -3900, 150, 0);
static DECLARE_TLV_DB_SCALE(t40_alc_tlv, -1800, 150, 0);

/* The power-up sequence sets the driver's mute, so the control's state is kept here */
static int t40_hp_switch_get(struct snd_kcontrol *kcontrol,
			     struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component = snd_kcontrol_chip(kcontrol);
	struct t40_codec *t40 = snd_soc_component_get_drvdata(component);

	ucontrol->value.integer.value[0] = !t40->hp_muted;

	return 0;
}

static int t40_hp_switch_put(struct snd_kcontrol *kcontrol,
			     struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component = snd_kcontrol_chip(kcontrol);
	struct t40_codec *t40 = snd_soc_component_get_drvdata(component);
	bool muted = !ucontrol->value.integer.value[0];
	bool changed;

	mutex_lock(&t40->lock);
	changed = muted != t40->hp_muted;
	t40->hp_muted = muted;
	if (changed && t40->dac_on)
		regmap_update_bits(t40->regmap, T40_HPDRV, T40_HPDRV_UNMUTE,
				   muted ? 0 : T40_HPDRV_UNMUTE);
	mutex_unlock(&t40->lock);

	return changed;
}

static int t40_alc_get_reg(struct snd_kcontrol *kcontrol,
			   struct snd_ctl_elem_value *ucontrol, unsigned int reg)
{
	struct snd_soc_component *component = snd_kcontrol_chip(kcontrol);
	struct t40_codec *t40 = snd_soc_component_get_drvdata(component);
	unsigned int val;

	regmap_read(t40->regmap, reg, &val);
	ucontrol->value.integer.value[0] = !!(val & T40_CAFG_ALC);

	return 0;
}

static int t40_alc_put_reg(struct snd_kcontrol *kcontrol,
			   struct snd_ctl_elem_value *ucontrol,
			   unsigned int reg, unsigned int gainen)
{
	struct snd_soc_component *component = snd_kcontrol_chip(kcontrol);
	struct t40_codec *t40 = snd_soc_component_get_drvdata(component);
	unsigned int on = !!ucontrol->value.integer.value[0];
	bool changed = false;
	int ret;

	ret = regmap_update_bits_check(t40->regmap, reg, T40_CAFG_ALC,
				       on ? T40_CAFG_ALC : 0, &changed);
	if (ret)
		return ret;

	regmap_update_bits(t40->regmap, T40_CGAINLR, gainen, on ? gainen : 0);

	return changed;
}

static int t40_alc_left_get(struct snd_kcontrol *kcontrol,
			    struct snd_ctl_elem_value *ucontrol)
{
	return t40_alc_get_reg(kcontrol, ucontrol, T40_CAFG_L);
}

static int t40_alc_left_put(struct snd_kcontrol *kcontrol,
			    struct snd_ctl_elem_value *ucontrol)
{
	return t40_alc_put_reg(kcontrol, ucontrol, T40_CAFG_L,
			       T40_CGAINLR_ALC_L);
}

/*
 * The ALC is on when the AGC function is selected and the PGA gain follows
 * it: two registers, one switch.
 */
static int t40_alc_get(struct snd_kcontrol *kcontrol,
		       struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component = snd_kcontrol_chip(kcontrol);
	struct t40_codec *t40 = snd_soc_component_get_drvdata(component);
	unsigned int val;

	regmap_read(t40->regmap, T40_CAFG_R, &val);
	ucontrol->value.integer.value[0] = !!(val & T40_CAFG_ALC);

	return 0;
}

static int t40_alc_put(struct snd_kcontrol *kcontrol,
		       struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component = snd_kcontrol_chip(kcontrol);
	struct t40_codec *t40 = snd_soc_component_get_drvdata(component);
	unsigned int on = !!ucontrol->value.integer.value[0];
	bool changed = false;
	int ret;

	ret = regmap_update_bits_check(t40->regmap, T40_CAFG_R, T40_CAFG_ALC,
				       on ? T40_CAFG_ALC : 0, &changed);
	if (ret)
		return ret;

	regmap_update_bits(t40->regmap, T40_CGAINLR, T40_CGAINLR_ALC_R,
			   on ? T40_CGAINLR_ALC_R : 0);

	return changed;
}

/*
 * The mic boost codes and the ALC gain limits are the raw register values:
 * the vendor driver's 0, 6, 20 and 30 dB for the boost disagrees with the
 * datasheet, and the dB of a limit is not documented for this codec.
 */
static const struct snd_kcontrol_new t40_controls[] = {
	SOC_SINGLE_TLV("Playback Volume", T40_HPGAIN, 0, 0x1f, 0, t40_hp_tlv),
	SOC_SINGLE_EXT("Playback Switch", SND_SOC_NOPM, 0, 1, 0,
		       t40_hp_switch_get, t40_hp_switch_put),
};

/* The right microphone, which the boards have been run on so far */
static const struct snd_kcontrol_new t40_right_controls[] = {
	SOC_SINGLE_TLV("Capture Volume", T40_CANACR2, 0, 0x1f, 0, t40_alc_tlv),
	SOC_SINGLE("Capture Switch", T40_CMICCR, 3, 1, 0),
	SOC_SINGLE("Mic Boost Volume", T40_CMICGAINR, 4, 3, 0),
	SOC_SINGLE_EXT("ALC Switch", SND_SOC_NOPM, 0, 1, 0, t40_alc_get,
		       t40_alc_put),
	SOC_SINGLE("ALC Max Gain Volume", T40_CAFG_R, 3, 7, 0),
	SOC_SINGLE("ALC Min Gain Volume", T40_CAFG_R, 0, 7, 0),
};

static const struct snd_kcontrol_new t40_left_controls[] = {
	SOC_SINGLE_TLV("Capture Volume", T40_CANACR, 0, 0x1f, 0, t40_alc_tlv),
	SOC_SINGLE("Capture Switch", T40_CMICCR, 7, 1, 0),
	SOC_SINGLE("Mic Boost Volume", T40_CMICGAINR, 6, 3, 0),
	SOC_SINGLE_EXT("ALC Switch", SND_SOC_NOPM, 0, 1, 0, t40_alc_left_get,
		       t40_alc_left_put),
	SOC_SINGLE("ALC Max Gain Volume", T40_CAFG_L, 3, 7, 0),
	SOC_SINGLE("ALC Min Gain Volume", T40_CAFG_L, 0, 7, 0),
};

static int t40_dac_event(struct snd_soc_dapm_widget *w,
			 struct snd_kcontrol *kcontrol, int event)
{
	struct snd_soc_component *component =
		snd_soc_dapm_to_component(w->dapm);
	struct t40_codec *t40 = snd_soc_component_get_drvdata(component);
	unsigned int gain;

	switch (event) {
	case SND_SOC_DAPM_PRE_PMU:
		t40_run(t40, t40_dac_seq);
		mutex_lock(&t40->lock);
		t40->dac_on = true;
		if (!t40->hp_muted)
			regmap_update_bits(t40->regmap, T40_HPDRV,
					   T40_HPDRV_UNMUTE, T40_HPDRV_UNMUTE);
		mutex_unlock(&t40->lock);
		gpiod_set_value_cansleep(t40->spk_en, 1);
		break;
	case SND_SOC_DAPM_POST_PMD:
		gpiod_set_value_cansleep(t40->spk_en, 0);
		mutex_lock(&t40->lock);
		t40->dac_on = false;
		mutex_unlock(&t40->lock);
		regmap_read(t40->regmap, T40_HPGAIN, &gain);
		t40_run(t40, t40_dac_off_seq);
		regmap_update_bits(t40->regmap, T40_HPGAIN, T40_HPGAIN_GAIN,
				   gain);
		break;
	}

	return 0;
}

static int t40_adc_event(struct snd_soc_dapm_widget *w,
			 struct snd_kcontrol *kcontrol, int event)
{
	struct snd_soc_component *component =
		snd_soc_dapm_to_component(w->dapm);
	struct t40_codec *t40 = snd_soc_component_get_drvdata(component);

	switch (event) {
	case SND_SOC_DAPM_PRE_PMU:
		t40_run(t40, t40->left ? t40_adc_left_seq : t40_adc_seq);
		break;
	case SND_SOC_DAPM_POST_PMD:
		t40_run(t40, t40->left ? t40_adc_left_off_seq :
			t40_adc_off_seq);
		break;
	}

	return 0;
}

static const struct snd_soc_dapm_widget t40_widgets[] = {
	SND_SOC_DAPM_DAC_E("DAC", "Playback", SND_SOC_NOPM, 0, 0,
			   t40_dac_event,
			   SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMD),
	SND_SOC_DAPM_OUTPUT("HPOUT"),
	SND_SOC_DAPM_ADC_E("ADC", "Capture", SND_SOC_NOPM, 0, 0,
			   t40_adc_event,
			   SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMD),
	SND_SOC_DAPM_INPUT("MIC"),
};

static const struct snd_soc_dapm_route t40_routes[] = {
	{ "HPOUT", NULL, "DAC" },
	{ "ADC", NULL, "MIC" },
};

/* The analog part needs the master clock the AIC supplies while a stream runs */
static int t40_power_up(struct t40_codec *t40)
{
	mutex_lock(&t40->lock);
	if (!t40->powered) {
		t40_run(t40, t40_init_seq);
		regmap_update_bits(t40->regmap, T40_HPGAIN, T40_HPGAIN_GAIN,
				   T40_HP_GAIN_DEFAULT);
		if (t40->left) {
			regmap_update_bits(t40->regmap, T40_CMICCR,
					   T40_CMICCR_UNMUTE_L, T40_CMICCR_UNMUTE_L);
			regmap_update_bits(t40->regmap, T40_CANACR,
					   T40_CANACR2_GAIN, T40_ALC_GAIN_DEFAULT);
			regmap_update_bits(t40->regmap, T40_CMICGAINR,
					   T40_CMICGAINR_BOOST_L,
					   FIELD_PREP(T40_CMICGAINR_BOOST_L,
						      T40_BOOST_DEFAULT));
		} else {
			regmap_update_bits(t40->regmap, T40_CMICCR,
					   T40_CMICCR_UNMUTE_R, T40_CMICCR_UNMUTE_R);
			regmap_update_bits(t40->regmap, T40_CANACR2,
					   T40_CANACR2_GAIN, T40_ALC_GAIN_DEFAULT);
			regmap_update_bits(t40->regmap, T40_CMICGAINR,
					   T40_CMICGAINR_BOOST_R,
					   FIELD_PREP(T40_CMICGAINR_BOOST_R,
						      T40_BOOST_DEFAULT));
		}
		t40->powered = true;
	}
	mutex_unlock(&t40->lock);

	return 0;
}

static const unsigned int t40_rates[] = {
	8000, 12000, 16000, 24000, 32000, 44100, 48000, 96000,
};

/* CSRR codes, in the order of t40_rates */
static const u8 t40_rate_codes[] = { 7, 6, 5, 4, 3, 2, 1, 0 };

static const struct snd_pcm_hw_constraint_list t40_rate_constraint = {
	.count = ARRAY_SIZE(t40_rates),
	.list = t40_rates,
};

static int t40_startup(struct snd_pcm_substream *substream,
		       struct snd_soc_dai *dai)
{
	struct t40_codec *t40 = snd_soc_component_get_drvdata(dai->component);
	int ret;

	ret = t40_power_up(t40);
	if (ret)
		return ret;

	return snd_pcm_hw_constraint_list(substream->runtime, 0,
					  SNDRV_PCM_HW_PARAM_RATE,
					  &t40_rate_constraint);
}

static int t40_hw_params(struct snd_pcm_substream *substream,
			 struct snd_pcm_hw_params *params,
			 struct snd_soc_dai *dai)
{
	struct t40_codec *t40 = snd_soc_component_get_drvdata(dai->component);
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

	for (i = 0; i < ARRAY_SIZE(t40_rates); i++)
		if (t40_rates[i] == params_rate(params))
			break;
	if (i == ARRAY_SIZE(t40_rates))
		return -EINVAL;

	if (playback)
		regmap_update_bits(t40->regmap, T40_CDCR1, T40_CDCR1_VALID_LEN,
				   FIELD_PREP(T40_CDCR1_VALID_LEN, len));
	else
		regmap_update_bits(t40->regmap, T40_CACR, T40_CACR_VALID_LEN,
				   FIELD_PREP(T40_CACR_VALID_LEN, len));

	/* One rate code for each channel's bank */
	regmap_update_bits(t40->regmap, T40_CSRR, T40_CSRR_RATE,
			   t40_rate_codes[i]);
	regmap_update_bits(t40->regmap, T40_CSRR2, T40_CSRR_RATE,
			   t40_rate_codes[i]);

	return 0;
}

static int t40_set_fmt(struct snd_soc_dai *dai, unsigned int fmt)
{
	if ((fmt & SND_SOC_DAIFMT_CLOCK_PROVIDER_MASK) != SND_SOC_DAIFMT_CBP_CFP)
		return -EINVAL;
	if ((fmt & SND_SOC_DAIFMT_FORMAT_MASK) != SND_SOC_DAIFMT_I2S)
		return -EINVAL;
	if ((fmt & SND_SOC_DAIFMT_INV_MASK) != SND_SOC_DAIFMT_NB_NF)
		return -EINVAL;

	return 0;
}

static const struct snd_soc_dai_ops t40_dai_ops = {
	.startup = t40_startup,
	.hw_params = t40_hw_params,
	.set_fmt = t40_set_fmt,
};

#define T40_FORMATS (SNDRV_PCM_FMTBIT_S16_LE | SNDRV_PCM_FMTBIT_S20_LE | \
		     SNDRV_PCM_FMTBIT_S24_LE)

static struct snd_soc_dai_driver t40_dai = {
	.name = "t40-hifi",
	.playback = {
		.stream_name = "Playback",
		.channels_min = 1,
		.channels_max = 1,
		.rates = SNDRV_PCM_RATE_KNOT,
		.rate_min = 8000,
		.rate_max = 96000,
		.formats = T40_FORMATS,
	},
	.capture = {
		.stream_name = "Capture",
		.channels_min = 1,
		.channels_max = 1,
		.rates = SNDRV_PCM_RATE_KNOT,
		.rate_min = 8000,
		.rate_max = 96000,
		.formats = T40_FORMATS,
	},
	.ops = &t40_dai_ops,
	.symmetric_rate = 1,
};

/*
 * The amplifier goes off and the controls' fields are kept. The analog part
 * is brought up again, with its delays, when the system resumes.
 */
static int t40_suspend(struct snd_soc_component *component)
{
	struct t40_codec *t40 = snd_soc_component_get_drvdata(component);
	unsigned int i, val;

	gpiod_set_value_cansleep(t40->spk_en, 0);

	mutex_lock(&t40->lock);
	if (t40->powered) {
		for (i = 0; i < ARRAY_SIZE(t40_saved_fields); i++) {
			regmap_read(t40->regmap, t40_saved_fields[i].reg, &val);
			t40->saved[i] = val & t40_saved_fields[i].mask;
		}
		t40->powered = false;
		t40->restore = true;
	}
	mutex_unlock(&t40->lock);

	clk_disable_unprepare(t40->clk);

	return 0;
}

static int t40_resume(struct snd_soc_component *component)
{
	struct t40_codec *t40 = snd_soc_component_get_drvdata(component);
	unsigned int i;
	int ret;

	ret = clk_prepare_enable(t40->clk);
	if (ret)
		return ret;

	if (t40->restore) {
		t40_power_up(t40);
		for (i = 0; i < ARRAY_SIZE(t40_saved_fields); i++)
			regmap_update_bits(t40->regmap, t40_saved_fields[i].reg,
					   t40_saved_fields[i].mask,
					   t40->saved[i]);
		t40->restore = false;
	}

	return 0;
}

static void t40_component_remove(struct snd_soc_component *component)
{
	struct t40_codec *t40 = snd_soc_component_get_drvdata(component);

	gpiod_set_value_cansleep(t40->spk_en, 0);
}

static int t40_component_probe(struct snd_soc_component *component)
{
	struct t40_codec *t40 = snd_soc_component_get_drvdata(component);

	if (t40->left)
		return snd_soc_add_component_controls(component, t40_left_controls,
						      ARRAY_SIZE(t40_left_controls));

	return snd_soc_add_component_controls(component, t40_right_controls,
					      ARRAY_SIZE(t40_right_controls));
}

static const struct snd_soc_component_driver t40_component = {
	.probe			= t40_component_probe,
	.remove			= t40_component_remove,
	.suspend		= t40_suspend,
	.resume			= t40_resume,
	.controls		= t40_controls,
	.num_controls		= ARRAY_SIZE(t40_controls),
	.dapm_widgets		= t40_widgets,
	.num_dapm_widgets	= ARRAY_SIZE(t40_widgets),
	.dapm_routes		= t40_routes,
	.num_dapm_routes	= ARRAY_SIZE(t40_routes),
};

static const struct regmap_config t40_regmap_config = {
	.reg_bits = 32,
	.reg_stride = 4,
	.val_bits = 32,
	.max_register = T40_CAFG_R,
};

static int t40_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct t40_codec *t40;
	void __iomem *regs;
	int ret;

	t40 = devm_kzalloc(dev, sizeof(*t40), GFP_KERNEL);
	if (!t40)
		return -ENOMEM;

	mutex_init(&t40->lock);

	regs = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(regs))
		return PTR_ERR(regs);

	t40->regmap = devm_regmap_init_mmio(dev, regs, &t40_regmap_config);
	if (IS_ERR(t40->regmap))
		return PTR_ERR(t40->regmap);

	t40->left = of_property_read_bool(dev->of_node, "ingenic,left-mic");

	t40->spk_en = devm_gpiod_get_optional(dev, "spk", GPIOD_OUT_LOW);
	if (IS_ERR(t40->spk_en))
		return dev_err_probe(dev, PTR_ERR(t40->spk_en),
				     "speaker enable gpio\n");

	t40->clk = devm_clk_get_enabled(dev, "aic");
	if (IS_ERR(t40->clk))
		return dev_err_probe(dev, PTR_ERR(t40->clk), "aic clock\n");

	platform_set_drvdata(pdev, t40);

	ret = devm_snd_soc_register_component(dev, &t40_component, &t40_dai, 1);
	if (ret)
		return dev_err_probe(dev, ret, "registering the component\n");

	return 0;
}

static const struct of_device_id t40_of_match[] = {
	{ .compatible = "ingenic,t40-acodec" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, t40_of_match);

static struct platform_driver t40_driver = {
	.probe = t40_probe,
	.driver = {
		.name = "t40-codec",
		.of_match_table = t40_of_match,
	},
};
module_platform_driver(t40_driver);

MODULE_DESCRIPTION("Ingenic T40 internal audio codec driver");
MODULE_LICENSE("GPL");
