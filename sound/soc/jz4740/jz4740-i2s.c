// SPDX-License-Identifier: GPL-2.0-or-later
/*
 *  Copyright (C) 2010, Lars-Peter Clausen <lars@metafoo.de>
 */

#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/init.h>
#include <linux/io.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/slab.h>

#include <sound/core.h>
#include <sound/pcm.h>
#include <sound/pcm_params.h>
#include <sound/soc.h>
#include <sound/initval.h>
#include <sound/dmaengine_pcm.h>

#define JZ_REG_AIC_CONF		0x00
#define JZ_REG_AIC_CTRL		0x04
#define JZ_REG_AIC_I2S_FMT	0x10
#define JZ_REG_AIC_FIFO_STATUS	0x14
#define JZ_REG_AIC_I2S_STATUS	0x1c
#define JZ_REG_AIC_CLK_DIV	0x30
#define JZ_REG_AIC_FIFO		0x34

#define JZ_AIC_CONF_INTERNAL_CODEC_SEL	BIT(7)
#define JZ_AIC_CONF_OVERFLOW_PLAY_LAST	BIT(6)
#define JZ_AIC_CONF_INTERNAL_CODEC	BIT(5)
#define JZ_AIC_CONF_I2S			BIT(4)
#define JZ_AIC_CONF_RESET		BIT(3)
#define JZ_AIC_CONF_BIT_CLK_MASTER	BIT(2)
#define JZ_AIC_CONF_SYNC_CLK_MASTER	BIT(1)
#define JZ_AIC_CONF_ENABLE		BIT(0)

#define JZ_AIC_CTRL_OUTPUT_CHANNELS	GENMASK(26, 24)
#define JZ_AIC_CTRL_OUTPUT_SAMPLE_SIZE	GENMASK(21, 19)
#define JZ_AIC_CTRL_INPUT_SAMPLE_SIZE	GENMASK(18, 16)
#define JZ_AIC_CTRL_ENABLE_RX_DMA	BIT(15)
#define JZ_AIC_CTRL_ENABLE_TX_DMA	BIT(14)
#define JZ_AIC_CTRL_MONO_CAPTURE_SLOT	GENMASK(13, 12)
#define JZ_AIC_CTRL_MONO_TO_STEREO	BIT(11)
#define JZ_AIC_CTRL_SWITCH_ENDIANNESS	BIT(10)
#define JZ_AIC_CTRL_SIGNED_TO_UNSIGNED	BIT(9)
#define JZ_AIC_CTRL_TFLUSH		BIT(8)
#define JZ_AIC_CTRL_RFLUSH		BIT(7)
#define JZ_AIC_CTRL_ENABLE_ROR_INT	BIT(6)
#define JZ_AIC_CTRL_ENABLE_TUR_INT	BIT(5)
#define JZ_AIC_CTRL_ENABLE_RFS_INT	BIT(4)
#define JZ_AIC_CTRL_ENABLE_TFS_INT	BIT(3)
#define JZ_AIC_CTRL_ENABLE_LOOPBACK	BIT(2)
#define JZ_AIC_CTRL_ENABLE_PLAYBACK	BIT(1)
#define JZ_AIC_CTRL_ENABLE_CAPTURE	BIT(0)

#define JZ_AIC_I2S_FMT_RIGHT_FIRST	BIT(17)
#define JZ_AIC_I2S_FMT_DISABLE_BIT_CLK	BIT(12)
#define JZ_AIC_I2S_FMT_DISABLE_BIT_ICLK	BIT(13)
#define JZ_AIC_I2S_FMT_ENABLE_SYS_CLK	BIT(4)
#define JZ_AIC_I2S_FMT_MSB		BIT(0)

#define JZ_AIC_I2S_STATUS_BUSY		BIT(2)

/* The master clock the CPM dividers are parked at until a stream sets one */
#define JZ_AIC_CPM_IDLE_MCLK		(256 * 8000)

struct i2s_soc_info {
	struct snd_soc_dai_driver *dai;

	struct reg_field field_rx_fifo_thresh;
	struct reg_field field_tx_fifo_thresh;
	struct reg_field field_i2sdiv_capture;
	struct reg_field field_i2sdiv_playback;

	bool shared_fifo_flush;

	/*
	 * The I2S clocks are CPM dividers with their own gates, one for each
	 * direction, and the DAI is a clock consumer of the internal codec,
	 * which gets its MCLK from the AIC.
	 */
	bool cpm_i2s_clocks;

	const char * const *cpm_clk_names;
	unsigned int num_cpm_clks;
	/* The rate is set on the dividers, which are the last of the clocks */
	unsigned int num_cpm_dividers;

	/*
	 * The AIC provides the clocks of a codec outside: MCLK / bit clock, as
	 * the I2SDIV field takes it. The others use the internal codec.
	 */
	unsigned int bclk_div;

	/* The channel count is an AICCR field and mono capture picks a slot */
	bool channel_fields;
	unsigned int mono_capture_slot;

	unsigned int conf_extra;
	unsigned int rx_fifo_thresh;
	unsigned int fmt_extra;
	unsigned int tx_fifo_thresh;
	unsigned int tx_maxburst;
};

struct jz4740_i2s {
	struct regmap *regmap;

	struct regmap_field *field_rx_fifo_thresh;
	struct regmap_field *field_tx_fifo_thresh;
	struct regmap_field *field_i2sdiv_capture;
	struct regmap_field *field_i2sdiv_playback;

	struct clk *clk_aic;
	unsigned int mono_capture_slot;
	struct clk_bulk_data i2s_clks[4];
	int num_i2s_clks;

	struct snd_dmaengine_dai_dma_data playback_dma_data;
	struct snd_dmaengine_dai_dma_data capture_dma_data;

	const struct i2s_soc_info *soc_info;
};

static int jz4740_i2s_startup(struct snd_pcm_substream *substream,
	struct snd_soc_dai *dai)
{
	struct jz4740_i2s *i2s = snd_soc_dai_get_drvdata(dai);
	int ret;

	/*
	 * When we can flush FIFOs independently, only flush the FIFO
	 * that is starting up. We can do this when the DAI is active
	 * because it does not disturb other active substreams.
	 */
	if (!i2s->soc_info->shared_fifo_flush) {
		if (substream->stream == SNDRV_PCM_STREAM_PLAYBACK)
			regmap_set_bits(i2s->regmap, JZ_REG_AIC_CTRL, JZ_AIC_CTRL_TFLUSH);
		else
			regmap_set_bits(i2s->regmap, JZ_REG_AIC_CTRL, JZ_AIC_CTRL_RFLUSH);
	}

	if (snd_soc_dai_active(dai))
		return 0;

	/*
	 * When there is a shared flush bit for both FIFOs, the TFLUSH
	 * bit flushes both FIFOs. Flushing while the DAI is active would
	 * cause FIFO underruns in other active substreams so we have to
	 * guard this behind the snd_soc_dai_active() check.
	 */
	if (i2s->soc_info->shared_fifo_flush)
		regmap_set_bits(i2s->regmap, JZ_REG_AIC_CTRL, JZ_AIC_CTRL_TFLUSH);

	ret = clk_bulk_prepare_enable(i2s->num_i2s_clks, i2s->i2s_clks);
	if (ret)
		return ret;

	regmap_set_bits(i2s->regmap, JZ_REG_AIC_CONF, JZ_AIC_CONF_ENABLE);
	return 0;
}

static void jz4740_i2s_shutdown(struct snd_pcm_substream *substream,
	struct snd_soc_dai *dai)
{
	struct jz4740_i2s *i2s = snd_soc_dai_get_drvdata(dai);

	if (snd_soc_dai_active(dai))
		return;

	regmap_clear_bits(i2s->regmap, JZ_REG_AIC_CONF, JZ_AIC_CONF_ENABLE);

	clk_bulk_disable_unprepare(i2s->num_i2s_clks, i2s->i2s_clks);
}

static int jz4740_i2s_trigger(struct snd_pcm_substream *substream, int cmd,
	struct snd_soc_dai *dai)
{
	struct jz4740_i2s *i2s = snd_soc_dai_get_drvdata(dai);
	uint32_t mask;

	if (substream->stream == SNDRV_PCM_STREAM_PLAYBACK)
		mask = JZ_AIC_CTRL_ENABLE_PLAYBACK | JZ_AIC_CTRL_ENABLE_TX_DMA;
	else
		mask = JZ_AIC_CTRL_ENABLE_CAPTURE | JZ_AIC_CTRL_ENABLE_RX_DMA;

	switch (cmd) {
	case SNDRV_PCM_TRIGGER_START:
	case SNDRV_PCM_TRIGGER_RESUME:
	case SNDRV_PCM_TRIGGER_PAUSE_RELEASE:
		/*
		 * The flush at startup is not enough: without another one here
		 * playback can start in the wrong half of a frame, with the
		 * channels swapped.
		 */
		if (substream->stream == SNDRV_PCM_STREAM_PLAYBACK &&
		    !i2s->soc_info->shared_fifo_flush)
			regmap_set_bits(i2s->regmap, JZ_REG_AIC_CTRL,
					JZ_AIC_CTRL_TFLUSH);

		regmap_set_bits(i2s->regmap, JZ_REG_AIC_CTRL, mask);
		break;
	case SNDRV_PCM_TRIGGER_STOP:
	case SNDRV_PCM_TRIGGER_SUSPEND:
	case SNDRV_PCM_TRIGGER_PAUSE_PUSH:
		regmap_clear_bits(i2s->regmap, JZ_REG_AIC_CTRL, mask);
		break;
	default:
		return -EINVAL;
	}

	return 0;
}

static int jz4740_i2s_set_fmt(struct snd_soc_dai *dai, unsigned int fmt)
{
	struct jz4740_i2s *i2s = snd_soc_dai_get_drvdata(dai);
	const unsigned int conf_mask = JZ_AIC_CONF_BIT_CLK_MASTER |
				       JZ_AIC_CONF_SYNC_CLK_MASTER;
	unsigned int conf = 0, format = 0;

	switch (fmt & SND_SOC_DAIFMT_CLOCK_PROVIDER_MASK) {
	case SND_SOC_DAIFMT_BP_FP:
		conf |= JZ_AIC_CONF_BIT_CLK_MASTER | JZ_AIC_CONF_SYNC_CLK_MASTER;
		format |= JZ_AIC_I2S_FMT_ENABLE_SYS_CLK;
		break;
	case SND_SOC_DAIFMT_BC_FP:
		conf |= JZ_AIC_CONF_SYNC_CLK_MASTER;
		break;
	case SND_SOC_DAIFMT_BP_FC:
		conf |= JZ_AIC_CONF_BIT_CLK_MASTER;
		break;
	case SND_SOC_DAIFMT_BC_FC:
		break;
	default:
		return -EINVAL;
	}

	switch (fmt & SND_SOC_DAIFMT_FORMAT_MASK) {
	case SND_SOC_DAIFMT_MSB:
		format |= JZ_AIC_I2S_FMT_MSB;
		break;
	case SND_SOC_DAIFMT_I2S:
		break;
	default:
		return -EINVAL;
	}

	switch (fmt & SND_SOC_DAIFMT_INV_MASK) {
	case SND_SOC_DAIFMT_NB_NF:
		break;
	default:
		return -EINVAL;
	}

	format |= i2s->soc_info->fmt_extra;

	regmap_update_bits(i2s->regmap, JZ_REG_AIC_CONF, conf_mask, conf);
	regmap_write(i2s->regmap, JZ_REG_AIC_I2S_FMT, format);

	return 0;
}

static int jz4740_i2s_get_i2sdiv(unsigned long mclk, unsigned long rate,
				 unsigned long i2sdiv_max)
{
	unsigned long div, rate1, rate2, err1, err2;

	div = mclk / (64 * rate);
	if (div == 0)
		div = 1;

	rate1 = mclk / (64 * div);
	rate2 = mclk / (64 * (div + 1));

	err1 = abs(rate1 - rate);
	err2 = abs(rate2 - rate);

	/*
	 * Choose the divider that produces the smallest error in the
	 * output rate and reject dividers with a 5% or higher error.
	 * In the event that both dividers are outside the acceptable
	 * error margin, reject the rate to prevent distorted audio.
	 * (The number 5% is arbitrary.)
	 */
	if (div <= i2sdiv_max && err1 <= err2 && err1 < rate/20)
		return div;
	if (div < i2sdiv_max && err2 < rate/20)
		return div + 1;

	return -EINVAL;
}

static int jz4740_i2s_hw_params(struct snd_pcm_substream *substream,
	struct snd_pcm_hw_params *params, struct snd_soc_dai *dai)
{
	struct jz4740_i2s *i2s = snd_soc_dai_get_drvdata(dai);
	struct regmap_field *div_field;
	unsigned long i2sdiv_max;
	unsigned int sample_size;
	uint32_t ctrl, conf;
	int div = 1;

	regmap_read(i2s->regmap, JZ_REG_AIC_CTRL, &ctrl);
	regmap_read(i2s->regmap, JZ_REG_AIC_CONF, &conf);

	switch (params_format(params)) {
	case SNDRV_PCM_FORMAT_S8:
		sample_size = 0;
		break;
	case SNDRV_PCM_FORMAT_S16_LE:
		sample_size = 1;
		break;
	case SNDRV_PCM_FORMAT_S20_LE:
		sample_size = 3;
		break;
	case SNDRV_PCM_FORMAT_S24_LE:
		sample_size = 4;
		break;
	default:
		return -EINVAL;
	}

	if (substream->stream == SNDRV_PCM_STREAM_PLAYBACK) {
		ctrl &= ~JZ_AIC_CTRL_OUTPUT_SAMPLE_SIZE;
		ctrl |= FIELD_PREP(JZ_AIC_CTRL_OUTPUT_SAMPLE_SIZE, sample_size);

		if (params_channels(params) == 1)
			ctrl |= JZ_AIC_CTRL_MONO_TO_STEREO;
		else
			ctrl &= ~JZ_AIC_CTRL_MONO_TO_STEREO;

		if (i2s->soc_info->channel_fields) {
			ctrl &= ~JZ_AIC_CTRL_OUTPUT_CHANNELS;
			ctrl |= FIELD_PREP(JZ_AIC_CTRL_OUTPUT_CHANNELS,
					   params_channels(params) - 1);
		}

		div_field = i2s->field_i2sdiv_playback;
		i2sdiv_max = GENMASK(i2s->soc_info->field_i2sdiv_playback.msb,
				     i2s->soc_info->field_i2sdiv_playback.lsb);
	} else {
		ctrl &= ~JZ_AIC_CTRL_INPUT_SAMPLE_SIZE;
		ctrl |= FIELD_PREP(JZ_AIC_CTRL_INPUT_SAMPLE_SIZE, sample_size);

		if (i2s->soc_info->channel_fields) {
			ctrl &= ~JZ_AIC_CTRL_MONO_CAPTURE_SLOT;
			/* The slot the codec's ADC sends its channel in */
			if (params_channels(params) == 1)
				ctrl |= FIELD_PREP(JZ_AIC_CTRL_MONO_CAPTURE_SLOT,
						   i2s->mono_capture_slot);
		}

		div_field = i2s->field_i2sdiv_capture;
		i2sdiv_max = GENMASK(i2s->soc_info->field_i2sdiv_capture.msb,
				     i2s->soc_info->field_i2sdiv_capture.lsb);
	}

	/*
	 * Only calculate I2SDIV if we're supplying the bit or frame clock.
	 * If the codec is supplying both clocks then the divider output is
	 * unused, and we don't want it to limit the allowed sample rates.
	 */
	if (i2s->soc_info->cpm_i2s_clocks) {
		unsigned int i;
		int ret;

		/* All dividers, so the codec has one MCLK for either stream */
		for (i = 0; i < i2s->soc_info->num_cpm_dividers; i++) {
			ret = clk_set_rate(i2s->i2s_clks[i2s->num_i2s_clks - 1 - i].clk,
					   params_rate(params) * 256);
			if (ret)
				return ret;
		}
	} else if (conf & (JZ_AIC_CONF_BIT_CLK_MASTER | JZ_AIC_CONF_SYNC_CLK_MASTER)) {
		div = jz4740_i2s_get_i2sdiv(clk_get_rate(i2s->i2s_clks[0].clk),
					    params_rate(params), i2sdiv_max);
		if (div < 0)
			return div;
	}

	regmap_write(i2s->regmap, JZ_REG_AIC_CTRL, ctrl);
	regmap_field_write(div_field, i2s->soc_info->bclk_div ?: div - 1);

	return 0;
}

static int jz4740_i2s_dai_probe(struct snd_soc_dai *dai)
{
	struct jz4740_i2s *i2s = snd_soc_dai_get_drvdata(dai);

	snd_soc_dai_init_dma_data(dai, &i2s->playback_dma_data,
		&i2s->capture_dma_data);

	return 0;
}

static const u64 jz4740_i2s_selectable_formats =
	SND_SOC_POSSIBLE_DAIFMT_I2S	|
	SND_SOC_POSSIBLE_DAIFMT_LEFT_J	|
	SND_SOC_POSSIBLE_DAIFMT_NB_NF;

static const struct snd_soc_dai_ops jz4740_i2s_dai_ops = {
	.probe = jz4740_i2s_dai_probe,
	.startup = jz4740_i2s_startup,
	.shutdown = jz4740_i2s_shutdown,
	.trigger = jz4740_i2s_trigger,
	.hw_params = jz4740_i2s_hw_params,
	.set_fmt = jz4740_i2s_set_fmt,
	.auto_selectable_formats = &jz4740_i2s_selectable_formats,
	.num_auto_selectable_formats = 1,
};

#define JZ4740_I2S_FMTS (SNDRV_PCM_FMTBIT_S8 | \
			 SNDRV_PCM_FMTBIT_S16_LE | \
			 SNDRV_PCM_FMTBIT_S20_LE | \
			 SNDRV_PCM_FMTBIT_S24_LE)

static struct snd_soc_dai_driver jz4740_i2s_dai = {
	.playback = {
		.channels_min = 1,
		.channels_max = 2,
		.rates = SNDRV_PCM_RATE_CONTINUOUS,
		.formats = JZ4740_I2S_FMTS,
	},
	.capture = {
		.channels_min = 2,
		.channels_max = 2,
		.rates = SNDRV_PCM_RATE_CONTINUOUS,
		.formats = JZ4740_I2S_FMTS,
	},
	.symmetric_rate = 1,
	.ops = &jz4740_i2s_dai_ops,
};

static const struct i2s_soc_info jz4740_i2s_soc_info = {
	.dai			= &jz4740_i2s_dai,
	.field_rx_fifo_thresh	= REG_FIELD(JZ_REG_AIC_CONF, 12, 15),
	.field_tx_fifo_thresh	= REG_FIELD(JZ_REG_AIC_CONF, 8, 11),
	.field_i2sdiv_capture	= REG_FIELD(JZ_REG_AIC_CLK_DIV, 0, 3),
	.field_i2sdiv_playback	= REG_FIELD(JZ_REG_AIC_CLK_DIV, 0, 3),
	.shared_fifo_flush	= true,
};

static const struct i2s_soc_info jz4760_i2s_soc_info = {
	.dai			= &jz4740_i2s_dai,
	.field_rx_fifo_thresh	= REG_FIELD(JZ_REG_AIC_CONF, 24, 27),
	.field_tx_fifo_thresh	= REG_FIELD(JZ_REG_AIC_CONF, 16, 20),
	.field_i2sdiv_capture	= REG_FIELD(JZ_REG_AIC_CLK_DIV, 0, 3),
	.field_i2sdiv_playback	= REG_FIELD(JZ_REG_AIC_CLK_DIV, 0, 3),
};

static const struct i2s_soc_info x1000_i2s_soc_info = {
	.dai = &jz4740_i2s_dai,
	.field_rx_fifo_thresh	= REG_FIELD(JZ_REG_AIC_CONF, 24, 27),
	.field_tx_fifo_thresh	= REG_FIELD(JZ_REG_AIC_CONF, 16, 20),
	.field_i2sdiv_capture	= REG_FIELD(JZ_REG_AIC_CLK_DIV, 0, 8),
	.field_i2sdiv_playback	= REG_FIELD(JZ_REG_AIC_CLK_DIV, 0, 8),
};

static struct snd_soc_dai_driver jz4770_i2s_dai = {
	.playback = {
		.channels_min = 1,
		.channels_max = 2,
		.rates = SNDRV_PCM_RATE_CONTINUOUS,
		.formats = JZ4740_I2S_FMTS,
	},
	.capture = {
		.channels_min = 2,
		.channels_max = 2,
		.rates = SNDRV_PCM_RATE_CONTINUOUS,
		.formats = JZ4740_I2S_FMTS,
	},
	.ops = &jz4740_i2s_dai_ops,
};

static const struct i2s_soc_info jz4770_i2s_soc_info = {
	.dai			= &jz4770_i2s_dai,
	.field_rx_fifo_thresh	= REG_FIELD(JZ_REG_AIC_CONF, 24, 27),
	.field_tx_fifo_thresh	= REG_FIELD(JZ_REG_AIC_CONF, 16, 20),
	.field_i2sdiv_capture	= REG_FIELD(JZ_REG_AIC_CLK_DIV, 8, 11),
	.field_i2sdiv_playback	= REG_FIELD(JZ_REG_AIC_CLK_DIV, 0, 3),
};

static const struct i2s_soc_info jz4780_i2s_soc_info = {
	.dai			= &jz4770_i2s_dai,
	.field_rx_fifo_thresh	= REG_FIELD(JZ_REG_AIC_CONF, 24, 27),
	.field_tx_fifo_thresh	= REG_FIELD(JZ_REG_AIC_CONF, 16, 20),
	.field_i2sdiv_capture	= REG_FIELD(JZ_REG_AIC_CLK_DIV, 8, 11),
	.field_i2sdiv_playback	= REG_FIELD(JZ_REG_AIC_CLK_DIV, 0, 3),
};

static struct snd_soc_dai_driver cpm_i2s_dai = {
	.playback = {
		.channels_min = 1,
		.channels_max = 2,
		.rates = SNDRV_PCM_RATE_CONTINUOUS,
		.formats = JZ4740_I2S_FMTS,
	},
	.capture = {
		.channels_min = 1,
		.channels_max = 2,
		.rates = SNDRV_PCM_RATE_CONTINUOUS,
		.formats = JZ4740_I2S_FMTS,
	},
	.symmetric_rate = 1,
	.ops = &jz4740_i2s_dai_ops,
};

static const char * const t31_cpm_clk_names[] = {
	"ce_i2st", "ce_i2sr", "div_i2st", "div_i2sr",
};

static const struct i2s_soc_info t31_i2s_soc_info = {
	.dai			= &cpm_i2s_dai,
	.field_rx_fifo_thresh	= REG_FIELD(JZ_REG_AIC_CONF, 24, 27),
	.field_tx_fifo_thresh	= REG_FIELD(JZ_REG_AIC_CONF, 16, 20),
	.field_i2sdiv_capture	= REG_FIELD(JZ_REG_AIC_CLK_DIV, 8, 11),
	.field_i2sdiv_playback	= REG_FIELD(JZ_REG_AIC_CLK_DIV, 0, 3),
	.cpm_i2s_clocks		= true,
	.cpm_clk_names		= t31_cpm_clk_names,
	.num_cpm_clks		= ARRAY_SIZE(t31_cpm_clk_names),
	.num_cpm_dividers	= 2,
	.channel_fields		= true,
	.mono_capture_slot	= 1,
	.conf_extra		= JZ_AIC_CONF_INTERNAL_CODEC_SEL,
	.fmt_extra		= JZ_AIC_I2S_FMT_ENABLE_SYS_CLK |
				  JZ_AIC_I2S_FMT_RIGHT_FIRST,
	.tx_fifo_thresh		= 16,
	.tx_maxburst		= 32,
};

/*
 * The T23: the T31's AIC, but the vendor drivers neither select the codec nor
 * enable the system clock output
 */
static const struct i2s_soc_info t23_i2s_soc_info = {
	.dai			= &cpm_i2s_dai,
	.field_rx_fifo_thresh	= REG_FIELD(JZ_REG_AIC_CONF, 24, 27),
	.field_tx_fifo_thresh	= REG_FIELD(JZ_REG_AIC_CONF, 16, 20),
	.field_i2sdiv_capture	= REG_FIELD(JZ_REG_AIC_CLK_DIV, 8, 11),
	.field_i2sdiv_playback	= REG_FIELD(JZ_REG_AIC_CLK_DIV, 0, 3),
	.cpm_i2s_clocks		= true,
	.cpm_clk_names		= t31_cpm_clk_names,
	.num_cpm_clks		= ARRAY_SIZE(t31_cpm_clk_names),
	.num_cpm_dividers	= 2,
	.channel_fields		= true,
	.mono_capture_slot	= 1,
	.fmt_extra		= JZ_AIC_I2S_FMT_RIGHT_FIRST,
	.tx_fifo_thresh		= 16,
	.tx_maxburst		= 32,
};

/*
 * No ESCLK, the left channel first and the left slot for a mono capture.
 * The T32 has no bit 7 in its configuration register, which the T33 has as
 * the transmit side's internal codec select.
 */
static const struct i2s_soc_info t32_i2s_soc_info = {
	.dai			= &cpm_i2s_dai,
	.field_rx_fifo_thresh	= REG_FIELD(JZ_REG_AIC_CONF, 24, 27),
	.field_tx_fifo_thresh	= REG_FIELD(JZ_REG_AIC_CONF, 16, 20),
	.field_i2sdiv_capture	= REG_FIELD(JZ_REG_AIC_CLK_DIV, 8, 11),
	.field_i2sdiv_playback	= REG_FIELD(JZ_REG_AIC_CLK_DIV, 0, 3),
	.cpm_i2s_clocks		= true,
	.cpm_clk_names		= t31_cpm_clk_names,
	.num_cpm_clks		= ARRAY_SIZE(t31_cpm_clk_names),
	.num_cpm_dividers	= 2,
	.channel_fields		= true,
	.mono_capture_slot	= 2,
	.rx_fifo_thresh		= 8,
	.tx_fifo_thresh		= 16,
	.tx_maxburst		= 32,
};

static const struct i2s_soc_info t33_i2s_soc_info = {
	.dai			= &cpm_i2s_dai,
	.field_rx_fifo_thresh	= REG_FIELD(JZ_REG_AIC_CONF, 24, 27),
	.field_tx_fifo_thresh	= REG_FIELD(JZ_REG_AIC_CONF, 16, 20),
	.field_i2sdiv_capture	= REG_FIELD(JZ_REG_AIC_CLK_DIV, 8, 11),
	.field_i2sdiv_playback	= REG_FIELD(JZ_REG_AIC_CLK_DIV, 0, 3),
	.cpm_i2s_clocks		= true,
	.cpm_clk_names		= t31_cpm_clk_names,
	.num_cpm_clks		= ARRAY_SIZE(t31_cpm_clk_names),
	.num_cpm_dividers	= 2,
	.channel_fields		= true,
	.mono_capture_slot	= 2,
	.conf_extra		= JZ_AIC_CONF_INTERNAL_CODEC_SEL,
	.rx_fifo_thresh		= 8,
	.tx_fifo_thresh		= 16,
	.tx_maxburst		= 32,
};

/*
 * Nothing selects the internal codec (no ICS) or enables the system clock
 * (no ESCLK), the first slot is the right one, a mono capture is the left
 * slot and the receive FIFO threshold is 8.
 */
static const struct i2s_soc_info t41_i2s_soc_info = {
	.dai			= &cpm_i2s_dai,
	.field_rx_fifo_thresh	= REG_FIELD(JZ_REG_AIC_CONF, 24, 27),
	.field_tx_fifo_thresh	= REG_FIELD(JZ_REG_AIC_CONF, 16, 20),
	.field_i2sdiv_capture	= REG_FIELD(JZ_REG_AIC_CLK_DIV, 8, 11),
	.field_i2sdiv_playback	= REG_FIELD(JZ_REG_AIC_CLK_DIV, 0, 3),
	.cpm_i2s_clocks		= true,
	.cpm_clk_names		= t31_cpm_clk_names,
	.num_cpm_clks		= ARRAY_SIZE(t31_cpm_clk_names),
	.num_cpm_dividers	= 2,
	.channel_fields		= true,
	.mono_capture_slot	= 2,
	.fmt_extra		= JZ_AIC_I2S_FMT_RIGHT_FIRST,
	.rx_fifo_thresh		= 8,
	.tx_fifo_thresh		= 16,
	.tx_maxburst		= 32,
};

static const char * const t20_cpm_clk_names[] = {
	"ce_i2s", "div_i2s",
};

/*
 * The T10, T20, T21 and T30: one CPM divider feeds both directions, the rest
 * is the T31. The mono microphone is in the left slot on the first two and
 * in the right one on the others.
 */
static const struct i2s_soc_info t20_i2s_soc_info = {
	.dai			= &cpm_i2s_dai,
	.field_rx_fifo_thresh	= REG_FIELD(JZ_REG_AIC_CONF, 24, 27),
	.field_tx_fifo_thresh	= REG_FIELD(JZ_REG_AIC_CONF, 16, 20),
	.field_i2sdiv_capture	= REG_FIELD(JZ_REG_AIC_CLK_DIV, 8, 11),
	.field_i2sdiv_playback	= REG_FIELD(JZ_REG_AIC_CLK_DIV, 0, 3),
	.cpm_i2s_clocks		= true,
	.cpm_clk_names		= t20_cpm_clk_names,
	.num_cpm_clks		= ARRAY_SIZE(t20_cpm_clk_names),
	.num_cpm_dividers	= 1,
	.channel_fields		= true,
	.mono_capture_slot	= 2,
	.conf_extra		= JZ_AIC_CONF_INTERNAL_CODEC_SEL,
	.fmt_extra		= JZ_AIC_I2S_FMT_ENABLE_SYS_CLK |
				  JZ_AIC_I2S_FMT_RIGHT_FIRST,
	.tx_fifo_thresh		= 16,
	.tx_maxburst		= 32,
};

static const struct i2s_soc_info t21_i2s_soc_info = {
	.dai			= &cpm_i2s_dai,
	.field_rx_fifo_thresh	= REG_FIELD(JZ_REG_AIC_CONF, 24, 27),
	.field_tx_fifo_thresh	= REG_FIELD(JZ_REG_AIC_CONF, 16, 20),
	.field_i2sdiv_capture	= REG_FIELD(JZ_REG_AIC_CLK_DIV, 8, 11),
	.field_i2sdiv_playback	= REG_FIELD(JZ_REG_AIC_CLK_DIV, 0, 3),
	.cpm_i2s_clocks		= true,
	.cpm_clk_names		= t20_cpm_clk_names,
	.num_cpm_clks		= ARRAY_SIZE(t20_cpm_clk_names),
	.num_cpm_dividers	= 1,
	.channel_fields		= true,
	.mono_capture_slot	= 1,
	.conf_extra		= JZ_AIC_CONF_INTERNAL_CODEC_SEL,
	.fmt_extra		= JZ_AIC_I2S_FMT_ENABLE_SYS_CLK |
				  JZ_AIC_I2S_FMT_RIGHT_FIRST,
	.tx_fifo_thresh		= 16,
	.tx_maxburst		= 32,
};

/*
 * The A1: the T31 clocks, but no ICS and ESCLK bits, the left slot first
 * and the mono microphone in the left slot.
 */
static const struct i2s_soc_info a1_i2s_soc_info = {
	.dai			= &cpm_i2s_dai,
	.field_rx_fifo_thresh	= REG_FIELD(JZ_REG_AIC_CONF, 24, 27),
	.field_tx_fifo_thresh	= REG_FIELD(JZ_REG_AIC_CONF, 16, 20),
	.field_i2sdiv_capture	= REG_FIELD(JZ_REG_AIC_CLK_DIV, 8, 11),
	.field_i2sdiv_playback	= REG_FIELD(JZ_REG_AIC_CLK_DIV, 0, 3),
	.cpm_i2s_clocks		= true,
	.cpm_clk_names		= t31_cpm_clk_names,
	.num_cpm_clks		= ARRAY_SIZE(t31_cpm_clk_names),
	.num_cpm_dividers	= 2,
	.channel_fields		= true,
	.mono_capture_slot	= 2,
	.tx_fifo_thresh		= 16,
	.tx_maxburst		= 32,
};

static struct snd_soc_dai_driver a1_hdmi_i2s_dai = {
	.playback = {
		.channels_min = 2,
		.channels_max = 2,
		.rates = SNDRV_PCM_RATE_CONTINUOUS,
		.formats = SNDRV_PCM_FMTBIT_S16_LE | SNDRV_PCM_FMTBIT_S24_LE,
	},
	.ops = &jz4740_i2s_dai_ops,
};

static const char * const a1_hdmi_cpm_clk_names[] = {
	"ce_i2st", "div_i2st",
};

/* The A1's second AIC: transmit only, its output goes to the HDMI transmitter */
static const struct i2s_soc_info a1_hdmi_i2s_soc_info = {
	.dai			= &a1_hdmi_i2s_dai,
	.field_rx_fifo_thresh	= REG_FIELD(JZ_REG_AIC_CONF, 24, 27),
	.field_tx_fifo_thresh	= REG_FIELD(JZ_REG_AIC_CONF, 16, 20),
	.field_i2sdiv_capture	= REG_FIELD(JZ_REG_AIC_CLK_DIV, 8, 11),
	.field_i2sdiv_playback	= REG_FIELD(JZ_REG_AIC_CLK_DIV, 0, 3),
	.cpm_i2s_clocks		= true,
	.cpm_clk_names		= a1_hdmi_cpm_clk_names,
	.num_cpm_clks		= ARRAY_SIZE(a1_hdmi_cpm_clk_names),
	.num_cpm_dividers	= 1,
	.bclk_div		= 4,
	.channel_fields		= true,
	.tx_fifo_thresh		= 16,
	.tx_maxburst		= 32,
};

static int jz4740_i2s_suspend(struct snd_soc_component *component)
{
	struct jz4740_i2s *i2s = snd_soc_component_get_drvdata(component);

	if (snd_soc_component_active(component)) {
		regmap_clear_bits(i2s->regmap, JZ_REG_AIC_CONF, JZ_AIC_CONF_ENABLE);
		clk_bulk_disable_unprepare(i2s->num_i2s_clks, i2s->i2s_clks);
	}

	clk_disable_unprepare(i2s->clk_aic);

	return 0;
}

static int jz4740_i2s_resume(struct snd_soc_component *component)
{
	struct jz4740_i2s *i2s = snd_soc_component_get_drvdata(component);
	int ret;

	ret = clk_prepare_enable(i2s->clk_aic);
	if (ret)
		return ret;

	if (snd_soc_component_active(component)) {
		ret = clk_bulk_prepare_enable(i2s->num_i2s_clks, i2s->i2s_clks);
		if (ret) {
			clk_disable_unprepare(i2s->clk_aic);
			return ret;
		}

		regmap_set_bits(i2s->regmap, JZ_REG_AIC_CONF, JZ_AIC_CONF_ENABLE);
	}

	return 0;
}

static int jz4740_i2s_probe(struct snd_soc_component *component)
{
	struct jz4740_i2s *i2s = snd_soc_component_get_drvdata(component);
	unsigned int conf = JZ_AIC_CONF_OVERFLOW_PLAY_LAST | JZ_AIC_CONF_I2S |
			    i2s->soc_info->conf_extra;
	int ret;

	if (!i2s->soc_info->bclk_div)
		conf |= JZ_AIC_CONF_INTERNAL_CODEC;

	ret = clk_prepare_enable(i2s->clk_aic);
	if (ret)
		return ret;

	regmap_write(i2s->regmap, JZ_REG_AIC_CONF, JZ_AIC_CONF_RESET);

	regmap_write(i2s->regmap, JZ_REG_AIC_CONF, conf);

	regmap_field_write(i2s->field_rx_fifo_thresh,
			   i2s->soc_info->rx_fifo_thresh ?: 7);
	regmap_field_write(i2s->field_tx_fifo_thresh,
			   i2s->soc_info->tx_fifo_thresh ?: 8);

	return 0;
}

static void jz4740_i2s_remove(struct snd_soc_component *component)
{
	struct jz4740_i2s *i2s = snd_soc_component_get_drvdata(component);

	clk_disable_unprepare(i2s->clk_aic);
}

static const struct snd_soc_component_driver jz4740_i2s_component = {
	.name			= "jz4740-i2s",
	.probe			= jz4740_i2s_probe,
	.remove			= jz4740_i2s_remove,
	.suspend		= jz4740_i2s_suspend,
	.resume			= jz4740_i2s_resume,
	.legacy_dai_naming	= 1,
};

static const struct of_device_id jz4740_of_matches[] = {
	{ .compatible = "ingenic,a1-hdmi-i2s", .data = &a1_hdmi_i2s_soc_info },
	{ .compatible = "ingenic,a1-i2s", .data = &a1_i2s_soc_info },
	{ .compatible = "ingenic,jz4740-i2s", .data = &jz4740_i2s_soc_info },
	{ .compatible = "ingenic,jz4760-i2s", .data = &jz4760_i2s_soc_info },
	{ .compatible = "ingenic,jz4770-i2s", .data = &jz4770_i2s_soc_info },
	{ .compatible = "ingenic,jz4780-i2s", .data = &jz4780_i2s_soc_info },
	{ .compatible = "ingenic,x1000-i2s", .data = &x1000_i2s_soc_info },
	{ .compatible = "ingenic,t10-i2s", .data = &t20_i2s_soc_info },
	{ .compatible = "ingenic,t20-i2s", .data = &t20_i2s_soc_info },
	{ .compatible = "ingenic,t21-i2s", .data = &t21_i2s_soc_info },
	{ .compatible = "ingenic,t30-i2s", .data = &t21_i2s_soc_info },
	{ .compatible = "ingenic,t23-i2s", .data = &t23_i2s_soc_info },
	{ .compatible = "ingenic,t31-i2s", .data = &t31_i2s_soc_info },
	{ .compatible = "ingenic,t32-i2s", .data = &t32_i2s_soc_info },
	{ .compatible = "ingenic,t33-i2s", .data = &t33_i2s_soc_info },
	{ .compatible = "ingenic,t40-i2s", .data = &t31_i2s_soc_info },
	{ .compatible = "ingenic,t41-i2s", .data = &t41_i2s_soc_info },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, jz4740_of_matches);

static int jz4740_i2s_init_regmap_fields(struct device *dev,
					 struct jz4740_i2s *i2s)
{
	i2s->field_rx_fifo_thresh =
		devm_regmap_field_alloc(dev, i2s->regmap,
					i2s->soc_info->field_rx_fifo_thresh);
	if (IS_ERR(i2s->field_rx_fifo_thresh))
		return PTR_ERR(i2s->field_rx_fifo_thresh);

	i2s->field_tx_fifo_thresh =
		devm_regmap_field_alloc(dev, i2s->regmap,
					i2s->soc_info->field_tx_fifo_thresh);
	if (IS_ERR(i2s->field_tx_fifo_thresh))
		return PTR_ERR(i2s->field_tx_fifo_thresh);

	i2s->field_i2sdiv_capture =
		devm_regmap_field_alloc(dev, i2s->regmap,
					i2s->soc_info->field_i2sdiv_capture);
	if (IS_ERR(i2s->field_i2sdiv_capture))
		return PTR_ERR(i2s->field_i2sdiv_capture);

	i2s->field_i2sdiv_playback =
		devm_regmap_field_alloc(dev, i2s->regmap,
					i2s->soc_info->field_i2sdiv_playback);
	if (IS_ERR(i2s->field_i2sdiv_playback))
		return PTR_ERR(i2s->field_i2sdiv_playback);

	return 0;
}

static bool jz4740_i2s_readable_reg(struct device *dev, unsigned int reg)
{
	switch (reg) {
	case JZ_REG_AIC_CONF:
	case JZ_REG_AIC_CTRL:
	case JZ_REG_AIC_I2S_FMT:
	case JZ_REG_AIC_FIFO_STATUS:
	case JZ_REG_AIC_I2S_STATUS:
	case JZ_REG_AIC_CLK_DIV:
	case JZ_REG_AIC_FIFO:
		return true;
	default:
		return false;
	}
}

static bool jz4740_i2s_precious_reg(struct device *dev, unsigned int reg)
{
	return reg == JZ_REG_AIC_FIFO;
}

static const struct regmap_config jz4740_i2s_regmap_config = {
	.reg_bits	= 32,
	.reg_stride	= 4,
	.val_bits	= 32,
	.max_register	= JZ_REG_AIC_FIFO,
	.readable_reg	= jz4740_i2s_readable_reg,
	.precious_reg	= jz4740_i2s_precious_reg,
};

static int jz4740_i2s_dev_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct jz4740_i2s *i2s;
	struct resource *mem;
	void __iomem *regs;
	int i, ret;

	i2s = devm_kzalloc_obj(dev, *i2s);
	if (!i2s)
		return -ENOMEM;

	i2s->soc_info = device_get_match_data(dev);
	i2s->mono_capture_slot = i2s->soc_info->mono_capture_slot;
	device_property_read_u32(dev, "ingenic,mono-capture-slot",
				 &i2s->mono_capture_slot);

	regs = devm_platform_get_and_ioremap_resource(pdev, 0, &mem);
	if (IS_ERR(regs))
		return PTR_ERR(regs);

	i2s->playback_dma_data.maxburst = i2s->soc_info->tx_maxburst ?: 16;
	i2s->playback_dma_data.addr = mem->start + JZ_REG_AIC_FIFO;

	i2s->capture_dma_data.maxburst = 16;
	i2s->capture_dma_data.addr = mem->start + JZ_REG_AIC_FIFO;

	i2s->clk_aic = devm_clk_get(dev, i2s->soc_info->cpm_i2s_clocks ?
				    "gate_aic" : "aic");
	if (IS_ERR(i2s->clk_aic))
		return PTR_ERR(i2s->clk_aic);

	if (i2s->soc_info->cpm_i2s_clocks) {
		for (i = 0; i < i2s->soc_info->num_cpm_clks; i++)
			i2s->i2s_clks[i].id = i2s->soc_info->cpm_clk_names[i];
		i2s->num_i2s_clks = i2s->soc_info->num_cpm_clks;
	} else {
		i2s->i2s_clks[0].id = "i2s";
		i2s->num_i2s_clks = 1;
	}

	ret = devm_clk_bulk_get(dev, i2s->num_i2s_clks, i2s->i2s_clks);
	if (ret)
		return ret;

	/*
	 * Until it is set, a CPM divider sits at M/N = 1/2, half the PLL
	 * rate, and startup() opens its gate before hw_params() has set a
	 * rate. One burst of that clock upsets the internal codec until its
	 * next reset, so no divider is left as found.
	 */
	for (i = 0; i < i2s->soc_info->num_cpm_dividers; i++) {
		ret = clk_set_rate(i2s->i2s_clks[i2s->num_i2s_clks - 1 - i].clk,
				   JZ_AIC_CPM_IDLE_MCLK);
		if (ret)
			return dev_err_probe(dev, ret, "parking the I2S divider\n");
	}

	i2s->regmap = devm_regmap_init_mmio(&pdev->dev, regs,
					    &jz4740_i2s_regmap_config);
	if (IS_ERR(i2s->regmap))
		return PTR_ERR(i2s->regmap);

	ret = jz4740_i2s_init_regmap_fields(dev, i2s);
	if (ret)
		return ret;

	platform_set_drvdata(pdev, i2s);

	ret = devm_snd_soc_register_component(dev, &jz4740_i2s_component,
					      i2s->soc_info->dai, 1);
	if (ret)
		return ret;

	return devm_snd_dmaengine_pcm_register(dev, NULL,
		SND_DMAENGINE_PCM_FLAG_COMPAT);
}

static struct platform_driver jz4740_i2s_driver = {
	.probe = jz4740_i2s_dev_probe,
	.driver = {
		.name = "jz4740-i2s",
		.of_match_table = jz4740_of_matches,
	},
};

module_platform_driver(jz4740_i2s_driver);

MODULE_AUTHOR("Lars-Peter Clausen, <lars@metafoo.de>");
MODULE_DESCRIPTION("Ingenic JZ4740 SoC I2S driver");
MODULE_LICENSE("GPL");
MODULE_ALIAS("platform:jz4740-i2s");
