// SPDX-License-Identifier: GPL-2.0
/*
 * Ingenic A1 display controller (the "VDE" of the datasheet)
 *
 * One CRTC and one primary plane, the graphics layer of the video display
 * engine, which scans the frame buffer out through the output timing
 * generator to the HDMI transmitter. The video layers, the scaler and the
 * colour tuning stages of the engine are not used.
 *
 * Memory bandwidth: the layer is read from DRAM with no compression. A
 * 3840x2160 at 30 Hz XRGB8888 layer needs about 1 GB/s; with a heavy writer
 * (two saturating CPU loops) the output underflows on every frame and about
 * half of the commits miss their latch, whatever the work and bus clocks, the
 * DDR port priorities (see ingenic,a1-ddrc) or the mixer settings tried. The
 * 16 bit formats at that size, and any format at 1920x1080 at 60 Hz, hold up
 * under the same load once the display's DDR port has the higher priority.
 *
 * Copyright (C) 2026 Alfonso Gamboa <gtxent@gmail.com>
 */

#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_graph.h>
#include <linux/platform_device.h>
#include <linux/pm.h>

#include <drm/clients/drm_client_setup.h>
#include <drm/drm_atomic.h>
#include <drm/drm_atomic_helper.h>
#include <drm/drm_blend.h>
#include <drm/drm_bridge.h>
#include <drm/drm_bridge_connector.h>
#include <drm/drm_connector.h>
#include <drm/drm_crtc.h>
#include <drm/drm_drv.h>
#include <drm/drm_dumb_buffers.h>
#include <drm/drm_encoder.h>
#include <drm/drm_fb_dma_helper.h>
#include <drm/drm_fbdev_dma.h>
#include <drm/drm_fourcc.h>
#include <drm/drm_framebuffer.h>
#include <drm/drm_gem_atomic_helper.h>
#include <drm/drm_gem_dma_helper.h>
#include <drm/drm_gem_framebuffer_helper.h>
#include <drm/drm_managed.h>
#include <drm/drm_modeset_helper.h>
#include <drm/drm_panel.h>
#include <drm/drm_plane.h>
#include <drm/drm_print.h>
#include <drm/drm_probe_helper.h>
#include <drm/drm_vblank.h>

/* TOP block */
#define A1_VDE_TOP_VERSION		0x0000
#define A1_VDE_TOP_SHADOW_SET0		0x0010
#define A1_VDE_TOP_SHADOW_APPLY		BIT(0)
#define A1_VDE_TOP_MODULE_EN		0x0040
#define A1_VDE_TOP_LAYER_EN		0x0044
#define A1_VDE_TOP_LAYER_G		BIT(8)
#define A1_VDE_LAYER_DISPLAY_SIZE(n)	(0x0050 + (n) * 4)
#define A1_VDE_LAYERS			4	/* V0, V1, G, M */
#define A1_VDE_TOP_G_FMT		0x0624
#define A1_VDE_TOP_G_ADDR		0x063c
#define A1_VDE_TOP_G_STRIDE		0x0640
#define A1_VDE_TOP_WRITE_SEL0		0x07d0
#define A1_VDE_TOP_WRITE_SEL1		0x07d4
#define A1_VDE_TOP_READ_SEL0		0x07e0
#define A1_VDE_TOP_READ_SEL1		0x07e4

/* DMA block */
#define A1_VDE_DMA_STOP_ON		0x10000
#define A1_VDE_DMA_STOP_MODE		0x10004
#define A1_VDE_DMA_STOP_MODE_RESET	2
#define A1_VDE_DMA_STOP_STATE		0x1000c

/* MIXER block: graphics layer alpha and colour key */
#define A1_VDE_G_PARA0			0x202c0
#define A1_VDE_G_PARA1			0x202c4
#define A1_VDE_G_PARA2			0x202d0
#define A1_VDE_G_PARA3			0x202d4
#define A1_VDE_G_PARA4			0x202d8
#define A1_VDE_G_ALPHA_MODE		GENMASK(17, 16)
#define A1_VDE_G_ALPHA_GLOBAL		0
#define A1_VDE_G_ALPHA_PIXEL		1

/* DSC block: output timing */
#define A1_VDE_DSC_ENABLE		0x30000
#define A1_VDE_DSC_HDMI			BIT(4)
#define A1_VDE_DSC_SIZE			0x30010
#define A1_VDE_DSC_TOTAL		0x30020
#define A1_VDE_DSC_HSYNC_HDMI		0x30024
#define A1_VDE_DSC_VSYNC_HDMI		0x30028
#define A1_VDE_DSC_HSYNC_VGA		0x3002c
#define A1_VDE_DSC_VSYNC_VGA		0x30030
#define A1_VDE_DSC_HDE			0x30034
#define A1_VDE_DSC_VDE			0x30038
#define A1_VDE_DSC_POLARITY		0x3003c
#define A1_VDE_DSC_HSYNC_LOW_HDMI	BIT(16)
#define A1_VDE_DSC_VSYNC_LOW_HDMI	BIT(20)

/* INTP block: interrupts, five groups of enable, clear and status words */
#define A1_VDE_INTP_EN(n)		(0x60020 + (n) * 0x10)
#define A1_VDE_INTP_CLR(n)		(0x60024 + (n) * 0x10)
#define A1_VDE_INTP_INFO(n)		(0x60028 + (n) * 0x10)
#define A1_VDE_INTP_GROUPS		5
/*
 * The end of a frame in the output timing generator. The mixer's own frame end
 * (bit 0) comes 147 us before it (measured); bit 0 stops coming when the
 * output underflows, which wedges the commits, while this one keeps on.
 */
#define A1_VDE_INTP0_VBLANK		BIT(1)
/* the output ran dry */
#define A1_VDE_INTP1_UNDERFLOW		BIT(0)

/* intervals to wait for the latch before the event goes out anyway */
#define A1_VDE_LATCH_WAIT		2

#define A1_VDE_PITCH_ALIGN		8
#define A1_VDE_MAX_CLOCK		297000

/* the graphics layer's format numbers */
#define A1_VDE_FMT_ARGB8888		0
#define A1_VDE_FMT_ARGB1555		12

/* G_PARA's reset state is an opaque layer; the boot loader sets the same */
#define A1_VDE_G_PARA2_DEFAULT		0x00ff00ff
#define A1_VDE_G_PARA3_DEFAULT		0x000000ff
#define A1_VDE_G_PARA4_DEFAULT		0x100000ff

struct a1_display {
	struct drm_device drm;
	void __iomem *base;
	struct clk *gate;
	struct clk *work;
	struct clk *pixel;
	struct drm_plane plane;
	struct drm_crtc crtc;
	struct drm_encoder encoder;
	unsigned int underflows;
	/* the flip event waits for the latch of the registers, under the event lock */
	struct drm_pending_vblank_event *event;
	unsigned int event_wait;
};

#define to_a1_display(d) container_of(d, struct a1_display, drm)

static void a1_display_write(struct a1_display *a1, u32 reg, u32 val)
{
	writel(val, a1->base + reg);
}

static u32 a1_display_read(struct a1_display *a1, u32 reg)
{
	return readl(a1->base + reg);
}

static void a1_display_set_bits(struct a1_display *a1, u32 reg, u32 bits)
{
	a1_display_write(a1, reg, a1_display_read(a1, reg) | bits);
}

static void a1_display_clear_bits(struct a1_display *a1, u32 reg, u32 bits)
{
	a1_display_write(a1, reg, a1_display_read(a1, reg) & ~bits);
}

/* The registers of the layers apply at the end of the frame after this */
static void a1_display_apply(struct a1_display *a1)
{
	a1_display_set_bits(a1, A1_VDE_TOP_SHADOW_SET0, A1_VDE_TOP_SHADOW_APPLY);
}

static int a1_display_format(u32 format)
{
	switch (format) {
	case DRM_FORMAT_XRGB8888:
	case DRM_FORMAT_ARGB8888:
		return A1_VDE_FMT_ARGB8888;
	case DRM_FORMAT_XRGB1555:
	case DRM_FORMAT_ARGB1555:
		return A1_VDE_FMT_ARGB1555;
	default:
		return -EINVAL;
	}
}

static const u32 a1_display_formats[] = {
	DRM_FORMAT_XRGB8888,
	DRM_FORMAT_ARGB8888,
	DRM_FORMAT_XRGB1555,
	DRM_FORMAT_ARGB1555,
};

static int a1_display_plane_atomic_check(struct drm_plane *plane,
					 struct drm_atomic_commit *state)
{
	struct drm_plane_state *new_state = drm_atomic_get_new_plane_state(state, plane);
	struct drm_framebuffer *fb = new_state->fb;
	struct drm_crtc_state *crtc_state;
	unsigned long addr;
	int ret;

	if (!new_state->crtc)
		return 0;

	crtc_state = drm_atomic_get_new_crtc_state(state, new_state->crtc);
	if (WARN_ON(!crtc_state))
		return -EINVAL;

	/* the layer has no position and no scaler: it is the whole screen */
	ret = drm_atomic_helper_check_plane_state(new_state, crtc_state,
						  DRM_PLANE_NO_SCALING,
						  DRM_PLANE_NO_SCALING,
						  false, true);
	if (ret || !new_state->visible)
		return ret;

	/* the stride has 16 bits and a multiple of 8, the address, too */
	addr = fb->offsets[0] + (new_state->src.x1 >> 16) * fb->format->cpp[0] +
	       (new_state->src.y1 >> 16) * fb->pitches[0];
	if (fb->pitches[0] > U16_MAX || fb->pitches[0] % A1_VDE_PITCH_ALIGN ||
	    addr % A1_VDE_PITCH_ALIGN)
		return -EINVAL;

	return 0;
}

static void a1_display_plane_atomic_update(struct drm_plane *plane,
					   struct drm_atomic_commit *state)
{
	struct a1_display *a1 = to_a1_display(plane->dev);
	struct drm_plane_state *new_state = drm_atomic_get_new_plane_state(state, plane);
	struct drm_framebuffer *fb = new_state->fb;

	if (!fb)
		return;

	a1_display_write(a1, A1_VDE_TOP_G_FMT, a1_display_format(fb->format->format));
	a1_display_write(a1, A1_VDE_G_PARA3,
			 (A1_VDE_G_PARA3_DEFAULT & ~A1_VDE_G_ALPHA_MODE) |
			 FIELD_PREP(A1_VDE_G_ALPHA_MODE,
				    fb->format->has_alpha ? A1_VDE_G_ALPHA_PIXEL :
							    A1_VDE_G_ALPHA_GLOBAL));
	a1_display_write(a1, A1_VDE_TOP_G_ADDR, drm_fb_dma_get_gem_addr(fb, new_state, 0));
	a1_display_write(a1, A1_VDE_TOP_G_STRIDE, fb->pitches[0]);
	a1_display_set_bits(a1, A1_VDE_TOP_LAYER_EN, A1_VDE_TOP_LAYER_G);
	a1_display_apply(a1);
}

static void a1_display_plane_atomic_disable(struct drm_plane *plane,
					    struct drm_atomic_commit *state)
{
	struct a1_display *a1 = to_a1_display(plane->dev);

	a1_display_clear_bits(a1, A1_VDE_TOP_LAYER_EN, A1_VDE_TOP_LAYER_G);
	a1_display_apply(a1);
}

static const struct drm_plane_helper_funcs a1_display_plane_helper_funcs = {
	.atomic_check	= a1_display_plane_atomic_check,
	.atomic_update	= a1_display_plane_atomic_update,
	.atomic_disable	= a1_display_plane_atomic_disable,
};

static const struct drm_plane_funcs a1_display_plane_funcs = {
	.update_plane		= drm_atomic_helper_update_plane,
	.disable_plane		= drm_atomic_helper_disable_plane,
	.destroy		= drm_plane_cleanup,
	.atomic_create_state	= drm_atomic_helper_plane_create_state,
	.atomic_duplicate_state	= drm_atomic_helper_plane_duplicate_state,
	.atomic_destroy_state	= drm_atomic_helper_plane_destroy_state,
};

/* The output timing: every value is a pair of 16 bit numbers */
static void a1_display_set_timing(struct a1_display *a1,
				  const struct drm_display_mode *mode)
{
	u32 hsync = mode->hsync_end - mode->hsync_start;
	u32 hback = mode->htotal - mode->hsync_end;
	u32 vsync = mode->vsync_end - mode->vsync_start;
	u32 vback = mode->vtotal - mode->vsync_end;
	u32 hde = hsync + hback + 1;
	u32 vde = vsync + vback + 1;
	u32 polarity = 0;

	a1_display_write(a1, A1_VDE_DSC_SIZE, mode->vdisplay << 16 | mode->hdisplay);
	a1_display_write(a1, A1_VDE_DSC_TOTAL, mode->vtotal << 16 | mode->htotal);
	a1_display_write(a1, A1_VDE_DSC_HDE, (hde + mode->hdisplay) << 16 | hde);
	a1_display_write(a1, A1_VDE_DSC_VDE, (vde + mode->vdisplay) << 16 | vde);

	a1_display_write(a1, A1_VDE_DSC_HSYNC_HDMI, (hsync + 1) << 16 | 1);
	a1_display_write(a1, A1_VDE_DSC_HSYNC_VGA, (hsync + 1) << 16 | 1);
	a1_display_write(a1, A1_VDE_DSC_VSYNC_HDMI, (vsync + 1) << 16 | 1);
	a1_display_write(a1, A1_VDE_DSC_VSYNC_VGA, (vsync + 1) << 16 | 1);

	/* a set bit makes the sync active low */
	if (mode->flags & DRM_MODE_FLAG_NHSYNC)
		polarity |= A1_VDE_DSC_HSYNC_LOW_HDMI;
	if (mode->flags & DRM_MODE_FLAG_NVSYNC)
		polarity |= A1_VDE_DSC_VSYNC_LOW_HDMI;
	a1_display_write(a1, A1_VDE_DSC_POLARITY, polarity);
}

/*
 * The mixer works well above the pixel rate: 276, 368 and 552 MHz are the
 * rates the vendor's firmware runs it at in these ranges of pixel rates; no
 * other rates were tried.
 */
static int a1_display_work_rate(struct a1_display *a1, unsigned long rate,
				unsigned long *work)
{
	unsigned long want;
	long ret;

	if (rate > 200000000)
		want = 552000000;
	else if (rate >= 50000000)
		want = 368000000;
	else
		want = 276000000;

	ret = clk_round_rate(a1->work, want);
	if (ret < 0)
		return ret;

	*work = ret;

	return *work < rate ? -EINVAL : 0;
}

static int a1_display_set_clocks(struct a1_display *a1,
				 const struct drm_display_mode *mode)
{
	unsigned long rate = mode->clock * 1000UL;
	unsigned long work;
	int ret;

	ret = a1_display_work_rate(a1, rate, &work);
	if (ret)
		return ret;

	ret = clk_set_rate(a1->work, work);
	if (ret)
		return ret;

	return clk_set_rate(a1->pixel, rate);
}

static enum drm_mode_status
a1_display_crtc_mode_valid(struct drm_crtc *crtc,
			   const struct drm_display_mode *mode)
{
	if (mode->flags & DRM_MODE_FLAG_INTERLACE)
		return MODE_NO_INTERLACE;

	if (mode->flags & (DRM_MODE_FLAG_DBLSCAN | DRM_MODE_FLAG_DBLCLK))
		return MODE_NO_DBLESCAN;

	if (mode->clock > A1_VDE_MAX_CLOCK)
		return MODE_CLOCK_HIGH;

	return MODE_OK;
}

static int a1_display_crtc_atomic_check(struct drm_crtc *crtc,
					struct drm_atomic_commit *state)
{
	struct a1_display *a1 = to_a1_display(crtc->dev);
	struct drm_crtc_state *crtc_state = drm_atomic_get_new_crtc_state(state, crtc);
	unsigned long work;

	if (!crtc_state->enable)
		return 0;

	return a1_display_work_rate(a1, crtc_state->adjusted_mode.clock * 1000UL,
				    &work);
}

static void a1_display_crtc_atomic_enable(struct drm_crtc *crtc,
					  struct drm_atomic_commit *state)
{
	struct a1_display *a1 = to_a1_display(crtc->dev);
	struct drm_crtc_state *crtc_state = drm_atomic_get_new_crtc_state(state, crtc);
	const struct drm_display_mode *mode = &crtc_state->adjusted_mode;
	unsigned int i;
	int ret;

	ret = a1_display_set_clocks(a1, mode);
	if (ret)
		drm_err(crtc->dev, "Cannot set the clocks: %d\n", ret);

	a1_display_set_timing(a1, mode);

	for (i = 0; i < A1_VDE_LAYERS; i++)
		a1_display_write(a1, A1_VDE_LAYER_DISPLAY_SIZE(i),
				 mode->vdisplay << 16 | mode->hdisplay);

	a1_display_write(a1, A1_VDE_G_PARA0, 0);
	a1_display_write(a1, A1_VDE_G_PARA1, 0);
	a1_display_write(a1, A1_VDE_G_PARA2, A1_VDE_G_PARA2_DEFAULT);
	a1_display_write(a1, A1_VDE_G_PARA4, A1_VDE_G_PARA4_DEFAULT);

	/* a stop of the DMA, from a CRTC disable, ends here */
	a1_display_write(a1, A1_VDE_DMA_STOP_ON, 0);
	a1_display_write(a1, A1_VDE_DMA_STOP_MODE, A1_VDE_DMA_STOP_MODE_RESET);

	a1_display_write(a1, A1_VDE_TOP_WRITE_SEL0, 0xffffffff);
	a1_display_write(a1, A1_VDE_TOP_WRITE_SEL1, 0xffffffff);
	a1_display_write(a1, A1_VDE_TOP_READ_SEL0, 0xffffffff);
	a1_display_write(a1, A1_VDE_TOP_READ_SEL1, 0xffffffff);

	a1_display_set_bits(a1, A1_VDE_TOP_MODULE_EN, BIT(0));
	a1_display_set_bits(a1, A1_VDE_DSC_ENABLE, A1_VDE_DSC_HDMI);
	a1_display_apply(a1);

	drm_crtc_vblank_on(crtc);
}

static void a1_display_crtc_atomic_disable(struct drm_crtc *crtc,
					   struct drm_atomic_commit *state)
{
	struct a1_display *a1 = to_a1_display(crtc->dev);
	u32 val;

	/* an event that still waits for the latch goes out now */
	spin_lock_irq(&crtc->dev->event_lock);
	if (a1->event) {
		drm_crtc_send_vblank_event(crtc, a1->event);
		a1->event = NULL;
		drm_crtc_vblank_put(crtc);
	}
	spin_unlock_irq(&crtc->dev->event_lock);

	drm_crtc_vblank_off(crtc);

	if (a1->underflows)
		drm_dbg_kms(crtc->dev, "%u underflows\n", a1->underflows);
	a1->underflows = 0;

	/* the layer is off while the engine still takes the write: a re-enable starts clean */
	a1_display_clear_bits(a1, A1_VDE_TOP_LAYER_EN, A1_VDE_TOP_LAYER_G);
	a1_display_apply(a1);
	a1_display_clear_bits(a1, A1_VDE_DSC_ENABLE, A1_VDE_DSC_HDMI);
	a1_display_clear_bits(a1, A1_VDE_TOP_MODULE_EN, BIT(0));
	a1_display_apply(a1);

	/*
	 * Let the DMA come to a stop. A reset of the engine would reset the HDMI
	 * transmitter behind it as well, and its PHY.
	 */
	a1_display_write(a1, A1_VDE_DMA_STOP_MODE, 1);
	a1_display_write(a1, A1_VDE_DMA_STOP_ON, 1);
	if (readl_poll_timeout(a1->base + A1_VDE_DMA_STOP_STATE, val, val == 1,
			       1000, 100000))
		drm_warn(crtc->dev, "The DMA does not stop\n");

	/* a mode change keeps the CRTC active: its event goes at the flush */
	spin_lock_irq(&crtc->dev->event_lock);
	if (!crtc->state->active && crtc->state->event) {
		drm_crtc_send_vblank_event(crtc, crtc->state->event);
		crtc->state->event = NULL;
	}
	spin_unlock_irq(&crtc->dev->event_lock);
}

static void a1_display_crtc_atomic_flush(struct drm_crtc *crtc,
					 struct drm_atomic_commit *state)
{
	struct a1_display *a1 = to_a1_display(crtc->dev);
	struct drm_crtc_state *crtc_state = drm_atomic_get_new_crtc_state(state, crtc);

	if (!crtc_state->event)
		return;

	spin_lock_irq(&crtc->dev->event_lock);
	if (crtc_state->active && drm_crtc_vblank_get(crtc) == 0) {
		WARN_ON(a1->event);
		a1->event = crtc_state->event;
		a1->event_wait = 0;
	} else {
		drm_crtc_send_vblank_event(crtc, crtc_state->event);
	}
	crtc_state->event = NULL;
	spin_unlock_irq(&crtc->dev->event_lock);
}

static int a1_display_enable_vblank(struct drm_crtc *crtc)
{
	struct a1_display *a1 = to_a1_display(crtc->dev);

	a1_display_set_bits(a1, A1_VDE_INTP_EN(0), A1_VDE_INTP0_VBLANK);
	a1_display_set_bits(a1, A1_VDE_INTP_EN(1), A1_VDE_INTP1_UNDERFLOW);

	return 0;
}

static void a1_display_disable_vblank(struct drm_crtc *crtc)
{
	struct a1_display *a1 = to_a1_display(crtc->dev);

	a1_display_clear_bits(a1, A1_VDE_INTP_EN(0), A1_VDE_INTP0_VBLANK);
	a1_display_clear_bits(a1, A1_VDE_INTP_EN(1), A1_VDE_INTP1_UNDERFLOW);
}

static const struct drm_crtc_helper_funcs a1_display_crtc_helper_funcs = {
	.mode_valid	= a1_display_crtc_mode_valid,
	.atomic_check	= a1_display_crtc_atomic_check,
	.atomic_enable	= a1_display_crtc_atomic_enable,
	.atomic_disable	= a1_display_crtc_atomic_disable,
	.atomic_flush	= a1_display_crtc_atomic_flush,
};

static const struct drm_crtc_funcs a1_display_crtc_funcs = {
	.set_config		= drm_atomic_helper_set_config,
	.page_flip		= drm_atomic_helper_page_flip,
	.destroy		= drm_crtc_cleanup,
	.atomic_create_state	= drm_atomic_helper_crtc_create_state,
	.atomic_duplicate_state	= drm_atomic_helper_crtc_duplicate_state,
	.atomic_destroy_state	= drm_atomic_helper_crtc_destroy_state,
	.enable_vblank		= a1_display_enable_vblank,
	.disable_vblank		= a1_display_disable_vblank,
};

static const struct drm_encoder_funcs a1_display_encoder_funcs = {
	.destroy = drm_encoder_cleanup,
};

/*
 * The registers of a commit latch shortly before this interrupt (a commit
 * written about 50 us before it, measured, still misses the latch): one
 * written later waits for the next frame, and its event with it, as the old
 * buffer is on the screen until then.
 */
static void a1_display_vblank(struct a1_display *a1)
{
	struct drm_crtc *crtc = &a1->crtc;

	drm_crtc_handle_vblank(crtc);

	spin_lock(&a1->drm.event_lock);
	if (a1->event &&
	    (!(a1_display_read(a1, A1_VDE_TOP_SHADOW_SET0) & A1_VDE_TOP_SHADOW_APPLY) ||
	     ++a1->event_wait >= A1_VDE_LATCH_WAIT)) {
		drm_crtc_send_vblank_event(crtc, a1->event);
		a1->event = NULL;
		drm_crtc_vblank_put(crtc);
	}
	spin_unlock(&a1->drm.event_lock);
}

static irqreturn_t a1_display_irq(int irq, void *data)
{
	struct a1_display *a1 = data;
	u32 status;
	unsigned int i;
	irqreturn_t ret = IRQ_NONE;

	for (i = 0; i < A1_VDE_INTP_GROUPS; i++) {
		status = a1_display_read(a1, A1_VDE_INTP_INFO(i));
		if (!status)
			continue;

		a1_display_write(a1, A1_VDE_INTP_CLR(i), status);
		ret = IRQ_HANDLED;

		if (i == 0 && (status & A1_VDE_INTP0_VBLANK))
			a1_display_vblank(a1);
		if (i == 1 && (status & A1_VDE_INTP1_UNDERFLOW))
			a1->underflows++;
	}

	return ret;
}

DEFINE_DRM_GEM_DMA_FOPS(a1_display_fops);

static int a1_display_dumb_create(struct drm_file *file, struct drm_device *drm,
				  struct drm_mode_create_dumb *args)
{
	int ret;

	ret = drm_mode_size_dumb(drm, args, A1_VDE_PITCH_ALIGN, 0);
	if (ret)
		return ret;

	return drm_gem_dma_dumb_create_internal(file, drm, args);
}

static const struct drm_driver a1_display_driver = {
	.driver_features	= DRIVER_MODESET | DRIVER_GEM | DRIVER_ATOMIC,
	.name			= "ingenic-a1-display",
	.desc			= "DRM driver for the Ingenic A1 display controller",
	.major			= 1,
	.minor			= 0,
	.fops			= &a1_display_fops,
	DRM_GEM_DMA_DRIVER_OPS_WITH_DUMB_CREATE(a1_display_dumb_create),
	DRM_FBDEV_DMA_DRIVER_OPS,
};

static const struct drm_mode_config_funcs a1_display_mode_config_funcs = {
	.fb_create	= drm_gem_fb_create,
	.atomic_check	= drm_atomic_helper_check,
	.atomic_commit	= drm_atomic_helper_commit,
};

/*
 * The layers are written after the CRTC is enabled: the engine keeps nothing
 * before. The old buffers stay until the events, which come with the latch.
 */
static void a1_display_commit_tail(struct drm_atomic_commit *state)
{
	struct drm_device *dev = state->dev;

	drm_atomic_helper_commit_modeset_disables(dev, state);
	drm_atomic_helper_commit_modeset_enables(dev, state);
	drm_atomic_helper_commit_planes(dev, state, DRM_PLANE_COMMIT_ACTIVE_ONLY);
	drm_atomic_helper_fake_vblank(state);
	drm_atomic_helper_commit_hw_done(state);
	drm_atomic_helper_wait_for_flip_done(dev, state);
	drm_atomic_helper_cleanup_planes(dev, state);
}

static const struct drm_mode_config_helper_funcs a1_display_mode_config_helpers = {
	.atomic_commit_tail = a1_display_commit_tail,
};

static int a1_display_clocks_get(struct a1_display *a1, struct device *dev)
{
	a1->gate = devm_clk_get_enabled(dev, "gate");
	if (IS_ERR(a1->gate))
		return dev_err_probe(dev, PTR_ERR(a1->gate), "no gate clock\n");

	a1->work = devm_clk_get_enabled(dev, "work");
	if (IS_ERR(a1->work))
		return dev_err_probe(dev, PTR_ERR(a1->work), "no work clock\n");

	a1->pixel = devm_clk_get_enabled(dev, "pixel");
	if (IS_ERR(a1->pixel))
		return dev_err_probe(dev, PTR_ERR(a1->pixel), "no pixel clock\n");

	return 0;
}

static int a1_display_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct drm_bridge *bridge;
	struct drm_connector *connector;
	struct a1_display *a1;
	struct drm_device *drm;
	int irq, ret, i;

	bridge = devm_drm_of_get_bridge(dev, dev->of_node, 0, 0);
	if (IS_ERR(bridge))
		return dev_err_probe(dev, PTR_ERR(bridge), "no HDMI bridge\n");

	a1 = devm_drm_dev_alloc(dev, &a1_display_driver, struct a1_display, drm);
	if (IS_ERR(a1))
		return PTR_ERR(a1);

	drm = &a1->drm;
	platform_set_drvdata(pdev, a1);

	ret = drmm_mode_config_init(drm);
	if (ret)
		return ret;

	drm->mode_config.min_width = 32;
	drm->mode_config.min_height = 32;
	drm->mode_config.max_width = 3840;
	drm->mode_config.max_height = 2160;
	drm->mode_config.funcs = &a1_display_mode_config_funcs;
	drm->mode_config.helper_private = &a1_display_mode_config_helpers;

	a1->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(a1->base))
		return PTR_ERR(a1->base);

	irq = platform_get_irq(pdev, 0);
	if (irq < 0)
		return irq;

	ret = a1_display_clocks_get(a1, dev);
	if (ret)
		return ret;

	dev_info(dev, "VDE version %08x\n", a1_display_read(a1, A1_VDE_TOP_VERSION));

	/* Nothing is shown until the CRTC is enabled; no stale interrupts */
	for (i = 0; i < A1_VDE_INTP_GROUPS; i++) {
		a1_display_write(a1, A1_VDE_INTP_EN(i), 0);
		a1_display_write(a1, A1_VDE_INTP_CLR(i), 0xffffffff);
	}

	drm_plane_helper_add(&a1->plane, &a1_display_plane_helper_funcs);
	ret = drm_universal_plane_init(drm, &a1->plane, 1, &a1_display_plane_funcs,
				       a1_display_formats,
				       ARRAY_SIZE(a1_display_formats), NULL,
				       DRM_PLANE_TYPE_PRIMARY, NULL);
	if (ret)
		return ret;

	ret = drm_plane_create_blend_mode_property(&a1->plane,
						   BIT(DRM_MODE_BLEND_PREMULTI));
	if (ret)
		return ret;

	drm_crtc_helper_add(&a1->crtc, &a1_display_crtc_helper_funcs);
	ret = drm_crtc_init_with_planes(drm, &a1->crtc, &a1->plane, NULL,
					&a1_display_crtc_funcs, NULL);
	if (ret)
		return ret;

	a1->encoder.possible_crtcs = drm_crtc_mask(&a1->crtc);
	ret = drm_encoder_init(drm, &a1->encoder, &a1_display_encoder_funcs,
			       DRM_MODE_ENCODER_TMDS, NULL);
	if (ret)
		return ret;

	ret = drm_bridge_attach(&a1->encoder, bridge, NULL,
				DRM_BRIDGE_ATTACH_NO_CONNECTOR);
	if (ret)
		return ret;

	connector = drm_bridge_connector_init(drm, &a1->encoder);
	if (IS_ERR(connector))
		return PTR_ERR(connector);

	ret = drm_connector_attach_encoder(connector, &a1->encoder);
	if (ret)
		return ret;

	ret = drm_vblank_init(drm, 1);
	if (ret)
		return ret;

	drm_mode_config_reset(drm);
	drmm_kms_helper_poll_init(drm);

	ret = devm_request_irq(dev, irq, a1_display_irq, 0, dev_name(dev), a1);
	if (ret)
		return ret;

	ret = drm_dev_register(drm, 0);
	if (ret)
		return ret;

	drm_client_setup(drm, NULL);

	return 0;
}

static void a1_display_remove(struct platform_device *pdev)
{
	struct a1_display *a1 = platform_get_drvdata(pdev);

	drm_dev_unregister(&a1->drm);
	drm_atomic_helper_shutdown(&a1->drm);
}

static void a1_display_shutdown(struct platform_device *pdev)
{
	drm_atomic_helper_shutdown(platform_get_drvdata(pdev));
}

static int a1_display_suspend(struct device *dev)
{
	struct a1_display *a1 = dev_get_drvdata(dev);

	return drm_mode_config_helper_suspend(&a1->drm);
}

static int a1_display_resume(struct device *dev)
{
	struct a1_display *a1 = dev_get_drvdata(dev);

	return drm_mode_config_helper_resume(&a1->drm);
}

static DEFINE_SIMPLE_DEV_PM_OPS(a1_display_pm_ops, a1_display_suspend,
				a1_display_resume);

static const struct of_device_id a1_display_of_match[] = {
	{ .compatible = "ingenic,a1-display" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, a1_display_of_match);

static struct platform_driver a1_display_platform_driver = {
	.probe		= a1_display_probe,
	.remove		= a1_display_remove,
	.shutdown	= a1_display_shutdown,
	.driver		= {
		.name		= "ingenic-a1-display",
		.of_match_table	= a1_display_of_match,
		.pm		= pm_sleep_ptr(&a1_display_pm_ops),
	},
};
module_platform_driver(a1_display_platform_driver);

MODULE_DESCRIPTION("Ingenic A1 display controller DRM driver");
MODULE_LICENSE("GPL");
