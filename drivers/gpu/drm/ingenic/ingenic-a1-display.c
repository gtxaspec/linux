// SPDX-License-Identifier: GPL-2.0
/*
 * Ingenic A1 display controller (the "VDE" of the datasheet)
 *
 * One CRTC, a primary plane, the graphics layer of the video display engine,
 * which scans the frame buffer out through the output timing generator to the
 * HDMI transmitter, a cursor plane, its mouse layer, and an overlay plane, the
 * first window of its video layer V0. The video layer lies below the graphics
 * layer, so it shows where the primary plane is transparent (ARGB1555, or no
 * primary plane at all) and is not scaled. The second video layer and the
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

#include <linux/bits.h>
#include <linux/clk.h>
#include <linux/dma-buf.h>
#include <linux/dma-mapping.h>
#include <linux/math64.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/kref.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_graph.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/slab.h>

#include <drm/clients/drm_client_setup.h>
#include <drm/drm_atomic.h>
#include <drm/drm_atomic_helper.h>
#include <drm/drm_atomic_state_helper.h>
#include <drm/drm_blend.h>
#include <drm/drm_color_mgmt.h>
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
#include <drm/drm_rect.h>
#include <drm/drm_probe_helper.h>
#include <drm/drm_vblank.h>

/* TOP block */
#define A1_VDE_TOP_VERSION		0x0000
#define A1_VDE_TOP_SHADOW_SET0		0x0010
#define A1_VDE_TOP_SHADOW_APPLY		BIT(0)
/* the first window of V0 */
#define A1_VDE_TOP_SHADOW_V0_WIN	BIT(16)
/* the mouse layer's registers have a latch of their own */
#define A1_VDE_TOP_SHADOW_CURSOR	BIT(4)
#define A1_VDE_TOP_MODULE_EN		0x0040
#define A1_VDE_TOP_LAYER_EN		0x0044
#define A1_VDE_TOP_LAYER_V0		BIT(0)
#define A1_VDE_TOP_LAYER_G		BIT(8)
#define A1_VDE_TOP_LAYER_M		BIT(12)
#define A1_VDE_LAYER_DISPLAY_SIZE(n)	(0x0050 + (n) * 4)
#define A1_VDE_LAYERS			4	/* V0, V1, G, M */
#define A1_VDE_TOP_V0_FMT		0x0080
#define A1_VDE_TOP_V0_AREA_X		0x0084
#define A1_VDE_TOP_V0_AREA_Y		0x0088
#define A1_VDE_TOP_V0_WIN_START		0x00f0
#define A1_VDE_TOP_V0_WIN_SIZE		0x00f4
#define A1_VDE_TOP_V0_WIN_Y_ADDR	0x00f8
#define A1_VDE_TOP_V0_WIN_Y_STRIDE	0x00fc
#define A1_VDE_TOP_V0_WIN_UV_ADDR	0x0100
#define A1_VDE_TOP_V0_WIN_UV_STRIDE	0x0104
#define A1_VDE_TOP_G_FMT		0x0624
#define A1_VDE_TOP_G_ADDR		0x063c
#define A1_VDE_TOP_G_STRIDE		0x0640
#define A1_VDE_TOP_M_FMT		0x05e0
#define A1_VDE_TOP_M_ADDR		0x05e4
#define A1_VDE_TOP_M_STRIDE		0x05e8
#define A1_VDE_TOP_M_POS		0x05ec
#define A1_VDE_TOP_M_SIZE		0x05f0
#define A1_VDE_TOP_WRITE_SEL0		0x07d0
#define A1_VDE_TOP_WRITE_SEL1		0x07d4
#define A1_VDE_TOP_READ_SEL0		0x07e0
#define A1_VDE_TOP_READ_SEL1		0x07e4

/* DMA block */
#define A1_VDE_DMA_STOP_ON		0x10000
#define A1_VDE_DMA_STOP_MODE		0x10004
#define A1_VDE_DMA_STOP_MODE_RESET	2
#define A1_VDE_DMA_STOP_STATE		0x1000c

/* MIXER block */
#define A1_VDE_MIXER_ENABLE		0x20004
/* the video layer's path, set while it shows */
#define A1_VDE_MIXER_V0			(BIT(0) | BIT(10))
#define A1_VDE_CROP_SIZE		0x2000c
#define A1_VDE_CROP_START		0x20010
#define A1_VDE_ZOOM_SIZE		0x20014
#define A1_VDE_ZOOM_RATIO		0x20018
#define A1_VDE_ZOOM_FLAGS		0x2001c
/* 1.0 in both directions, 2.14 fixed point */
#define A1_VDE_ZOOM_RATIO_NONE		0x40004000
/* YUV to RGB: 7 words, the matrix, the offset and the clip */
#define A1_VDE_CSC			0x202a0
#define A1_VDE_ALPHA_VALUE		0x202bc
/* the value of the alpha bit of the 16 bit formats: 1 is opaque */
#define A1_VDE_ALPHA_VALUE_BIT		0x00ff00ff

/* graphics layer alpha and colour key */
#define A1_VDE_G_PARA0			0x202c0
#define A1_VDE_G_PARA1			0x202c4
#define A1_VDE_G_PARA2			0x202d0
#define A1_VDE_G_PARA3			0x202d4
#define A1_VDE_G_PARA4			0x202d8

/* the mouse layer's words, the same as the graphics layer's */
#define A1_VDE_M_PARA0			0x202c8
#define A1_VDE_M_PARA1			0x202cc
#define A1_VDE_M_PARA2			0x202dc
#define A1_VDE_M_PARA3			0x202e0
#define A1_VDE_M_PARA4			0x202e4
#define A1_VDE_PARA3_PIXEL_ALPHA	BIT(16)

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

/*
 * Intervals to wait for the latch before the event goes out anyway: the old
 * buffers are freed then, on the screen or not, so this is for an engine that
 * has stalled, not for one that misses a few latches under memory load.
 */
#define A1_VDE_LATCH_WAIT		60

#define A1_VDE_PITCH_ALIGN		8
#define A1_VDE_MAX_CLOCK		297000

/* the graphics layer's format numbers */
#define A1_VDE_FMT_ARGB8888		0
#define A1_VDE_FMT_ARGB1555		12

/* the video layer's: the low bits are the chroma order, bit 5 is set by the boot loader */
#define A1_VDE_V0_FMT_NV12		0x20
#define A1_VDE_V0_FMT_NV21		0x24
#define A1_VDE_V0_FMT_QUEUE		(64 << 16)
/* the video layer's windows start at multiples of 8 bytes, and are 16 lines high */
#define A1_VDE_V0_ALIGN			8
#define A1_VDE_V0_LINES			16

/* the planes from the bottom to the top, as the mixer stacks them */
enum a1_display_zpos {
	A1_ZPOS_VIDEO,
	A1_ZPOS_PRIMARY,
	A1_ZPOS_CURSOR,
};

/*
 * G_PARA0..4 hold the colour key comparator, the global alpha (PARA0 bits
 * 15:8) and the alpha mode (PARA3 bits 17:16). The key is off when every key
 * value is 255 and every mask is 0; masks of 0 with keys of 0, as the boot
 * loader leaves them, key out every black pixel with a zero X byte. 16 bit
 * formats set bit 28 of PARA4.
 */
#define A1_VDE_G_PARA0_KEY_OFF		0xffff0000
#define A1_VDE_G_PARA1_KEY_OFF		0xffffffff
#define A1_VDE_G_PARA2_KEY_OFF		0x00000000
#define A1_VDE_G_PARA3_KEY_OFF		0x00000000
#define A1_VDE_G_PARA4_KEY_OFF		0x00ffff00
#define A1_VDE_G_PARA4_16BPP		BIT(28)

/*
 * The mouse layer takes the alpha byte inverted (0 is opaque) and no premultiplied
 * colours, and its address needs 8 bytes of alignment, which clipping at the
 * left edge breaks for an odd number of pixels. The image is converted once
 * for each framebuffer into two copies: the second is shifted left by one
 * pixel, for the odd clips. Clipping at the other edges needs nothing.
 */
#define A1_VDE_CURSOR_MAX		256
/*
 * The size that is advertised, which is what the desktops size their cursors
 * by: the image is read from uncached memory, 31 ms for 256x256 against 1.7 ms
 * for 64x64, and an atomic commit converts it again.
 */
#define A1_VDE_CURSOR_ADVERTISED	64
#define A1_VDE_CURSOR_ALIGN		8

struct a1_cursor_image {
	struct kref kref;
	struct device *dev;
	void *vaddr;
	dma_addr_t paddr;
	size_t size;
	unsigned int stride;
	unsigned int shifted;	/* offset of the second copy */
	bool filled;
};

struct a1_cursor_state {
	struct drm_plane_state base;
	/* the converted fb: shared by the states that keep the same picture */
	struct a1_cursor_image *image;
	/* the fb for the CPU, from begin_fb_access to end_fb_access */
	struct iosys_map map;
};

#define to_a1_cursor_state(s) container_of(s, struct a1_cursor_state, base)

struct a1_display {
	struct drm_device drm;
	void __iomem *base;
	struct clk *gate;
	struct clk *work;
	struct clk *pixel;
	struct drm_plane plane;
	struct drm_plane video;
	struct drm_plane cursor;
	struct drm_crtc crtc;
	struct drm_encoder encoder;
	unsigned int underflows;
	/* the flip event waits for the latch of the registers, under the event lock */
	struct drm_pending_vblank_event *event;
	unsigned int event_wait;
	/* the planes change TOP_LAYER_EN and the latch word from commits that overlap */
	spinlock_t lock;
	/* what the planes of the commit in progress changed: latched as one by the flush */
	u32 latch;
	/* the two words the planes share, as written: they read back the latched value */
	u32 layer_en;
	u32 mixer_en;
	/* the image on the screen or waiting for the latch, and the one before */
	struct mutex cursor_lock;
	struct a1_cursor_image *cursor_image;
	struct a1_cursor_image *cursor_old;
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
	unsigned long flags;

	spin_lock_irqsave(&a1->lock, flags);
	a1_display_write(a1, reg, a1_display_read(a1, reg) | bits);
	spin_unlock_irqrestore(&a1->lock, flags);
}

static void a1_display_clear_bits(struct a1_display *a1, u32 reg, u32 bits)
{
	unsigned long flags;

	spin_lock_irqsave(&a1->lock, flags);
	a1_display_write(a1, reg, a1_display_read(a1, reg) & ~bits);
	spin_unlock_irqrestore(&a1->lock, flags);
}

/*
 * TOP_LAYER_EN reads back what the engine uses, which is not what the last
 * write was until the latch: the planes change bits of it from a copy.
 */
static void a1_display_layers(struct a1_display *a1, u32 mask, u32 val)
{
	unsigned long flags;

	spin_lock_irqsave(&a1->lock, flags);
	a1->layer_en = (a1->layer_en & ~mask) | val;
	a1_display_write(a1, A1_VDE_TOP_LAYER_EN, a1->layer_en);
	spin_unlock_irqrestore(&a1->lock, flags);
}

/* MIXER_ENABLE is latched the same way */
static void a1_display_mixer(struct a1_display *a1, u32 mask, u32 val)
{
	unsigned long flags;

	spin_lock_irqsave(&a1->lock, flags);
	a1->mixer_en = (a1->mixer_en & ~mask) | val;
	a1_display_write(a1, A1_VDE_MIXER_ENABLE, a1->mixer_en);
	spin_unlock_irqrestore(&a1->lock, flags);
}

/*
 * The registers of the layers apply at the end of the frame after this. A
 * written 0 leaves a bit of the word alone, so no bit that the hardware
 * clears in between is asked for again.
 */
static void a1_display_apply(struct a1_display *a1, u32 latch)
{
	a1_display_write(a1, A1_VDE_TOP_SHADOW_SET0, latch);
}

static int a1_display_format(u32 format)
{
	switch (format) {
	case DRM_FORMAT_XRGB8888:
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
	a1_display_write(a1, A1_VDE_G_PARA4, A1_VDE_G_PARA4_KEY_OFF |
			 (fb->format->cpp[0] == 2 ? A1_VDE_G_PARA4_16BPP : 0));
	a1_display_write(a1, A1_VDE_G_PARA3, fb->format->has_alpha &&
			 new_state->pixel_blend_mode != DRM_MODE_BLEND_PIXEL_NONE ?
			 A1_VDE_PARA3_PIXEL_ALPHA : A1_VDE_G_PARA3_KEY_OFF);
	a1_display_write(a1, A1_VDE_TOP_G_ADDR, drm_fb_dma_get_gem_addr(fb, new_state, 0));
	a1_display_write(a1, A1_VDE_TOP_G_STRIDE, fb->pitches[0]);
	a1_display_layers(a1, A1_VDE_TOP_LAYER_G, A1_VDE_TOP_LAYER_G);
	a1->latch |= A1_VDE_TOP_SHADOW_APPLY;
}

static void a1_display_plane_atomic_disable(struct drm_plane *plane,
					    struct drm_atomic_commit *state)
{
	struct a1_display *a1 = to_a1_display(plane->dev);

	a1_display_layers(a1, A1_VDE_TOP_LAYER_G, 0);
	a1->latch |= A1_VDE_TOP_SHADOW_APPLY;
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

/*
 * The matrix of the video layer, from the luma weights of the standard, in
 * 1/10000: the weights of red and blue; green is what is left. The words are
 * the gain of the luma and of the red-V, green-U, green-V and blue-U terms in
 * 1/1024, as 14 bit two's complement numbers; limited range scales them
 * from 219 and 224 steps to 255, and sets bit 4 of the offset word, the
 * luma offset of 16. The results were checked on the board.
 */
static const struct {
	u32 kr, kb;
} a1_video_weights[] = {
	[DRM_COLOR_YCBCR_BT601] = { 2990, 1140 },
	[DRM_COLOR_YCBCR_BT709] = { 2126, 722 },
	[DRM_COLOR_YCBCR_BT2020] = { 2627, 593 },
};

/* num / den in 1/1024, rounded to the nearest; den is positive */
static u32 a1_video_coef(s64 num, s64 den)
{
	num *= 1024;

	return div64_s64(2 * num + (num < 0 ? -den : den), 2 * den) & GENMASK(13, 0);
}

static void a1_video_set_csc(struct a1_display *a1, const struct drm_plane_state *state)
{
	s64 kr = a1_video_weights[state->color_encoding].kr;
	s64 kb = a1_video_weights[state->color_encoding].kb;
	s64 kg = 10000 - kr - kb;
	bool limited = state->color_range == DRM_COLOR_YCBCR_LIMITED_RANGE;
	s64 yn = limited ? 255 : 1, yd = limited ? 219 : 1;
	s64 cn = limited ? 255 : 1, cd = limited ? 224 : 1;
	u32 y = a1_video_coef(yn, yd);
	u32 vr = a1_video_coef(2 * (10000 - kr) * cn, 10000 * cd);
	u32 ub = a1_video_coef(2 * (10000 - kb) * cn, 10000 * cd);
	u32 ug = a1_video_coef(-2 * kb * (10000 - kb) * cn, kg * 10000 * cd);
	u32 vg = a1_video_coef(-2 * kr * (10000 - kr) * cn, kg * 10000 * cd);

	a1_display_write(a1, A1_VDE_CSC, y);
	a1_display_write(a1, A1_VDE_CSC + 4, y << 16 | vr);
	a1_display_write(a1, A1_VDE_CSC + 8, vg << 16 | ug);
	a1_display_write(a1, A1_VDE_CSC + 12, ub << 16 | y);
	a1_display_write(a1, A1_VDE_CSC + 16, 0);
	a1_display_write(a1, A1_VDE_CSC + 20, 0x8000 | (limited ? 0x10 : 0));
	a1_display_write(a1, A1_VDE_CSC + 24, 0xff00ff00);
}

static const u32 a1_video_formats[] = {
	DRM_FORMAT_NV12,
	DRM_FORMAT_NV21,
};

static int a1_video_atomic_check(struct drm_plane *plane,
				 struct drm_atomic_commit *state)
{
	struct drm_plane_state *new_state = drm_atomic_get_new_plane_state(state, plane);
	struct drm_framebuffer *fb = new_state->fb;
	struct drm_crtc_state *crtc_state;
	int ret;

	if (!new_state->crtc)
		return 0;

	crtc_state = drm_atomic_get_new_crtc_state(state, new_state->crtc);
	if (WARN_ON(!crtc_state))
		return -EINVAL;

	/* no scaler is used; the part of the window off the screen is clipped */
	ret = drm_atomic_helper_check_plane_state(new_state, crtc_state,
						  DRM_PLANE_NO_SCALING,
						  DRM_PLANE_NO_SCALING,
						  true, true);
	if (ret || !new_state->visible)
		return ret;

	/*
	 * The layer starts a window at the position of the buffer it is given,
	 * which has to be 8 byte aligned, and the lines of both planes are
	 * stepped by the pitch: a clip at the left or top edge or a crop moves
	 * the start of the buffer.
	 */
	if ((new_state->src.x1 | new_state->src.y1 | new_state->src.x2 |
	     new_state->src.y2) & 0xffff)
		return -EINVAL;

	if ((new_state->src.x1 >> 16) % A1_VDE_V0_ALIGN ||
	    (new_state->src.y1 >> 16) % 2 ||
	    drm_rect_width(&new_state->dst) % 2 ||
	    fb->pitches[0] % A1_VDE_V0_ALIGN || fb->pitches[1] % A1_VDE_V0_ALIGN ||
	    fb->pitches[0] > U16_MAX || fb->pitches[1] > U16_MAX ||
	    fb->offsets[0] % A1_VDE_V0_ALIGN || fb->offsets[1] % A1_VDE_V0_ALIGN)
		return -EINVAL;

	return 0;
}

/* drm_fb_dma_get_gem_addr() starts at src_x and src_y, not at the clipped source */
static dma_addr_t a1_display_addr(struct drm_framebuffer *fb,
				  const struct drm_plane_state *state, unsigned int plane)
{
	unsigned int x = state->src.x1 >> 16, y = state->src.y1 >> 16;

	if (plane) {
		x /= fb->format->hsub;
		y /= fb->format->vsub;
	}

	return drm_fb_dma_get_gem_obj(fb, plane)->dma_addr + fb->offsets[plane] +
	       y * fb->pitches[plane] + x * fb->format->cpp[plane];
}

static void a1_video_hide(struct a1_display *a1)
{
	a1_display_layers(a1, A1_VDE_TOP_LAYER_V0, 0);
	a1_display_mixer(a1, A1_VDE_MIXER_V0, 0);
	a1->latch |= A1_VDE_TOP_SHADOW_APPLY | A1_VDE_TOP_SHADOW_V0_WIN;
}

static void a1_video_atomic_update(struct drm_plane *plane,
				   struct drm_atomic_commit *state)
{
	struct a1_display *a1 = to_a1_display(plane->dev);
	struct drm_plane_state *new_state = drm_atomic_get_new_plane_state(state, plane);
	struct drm_framebuffer *fb = new_state->fb;
	const struct drm_rect *dst = &new_state->dst;
	u32 format = fb->format->format == DRM_FORMAT_NV21 ?
		     A1_VDE_V0_FMT_NV21 : A1_VDE_V0_FMT_NV12;

	if (!new_state->visible) {
		a1_video_hide(a1);
		return;
	}

	a1_video_set_csc(a1, new_state);

	a1_display_write(a1, A1_VDE_TOP_V0_FMT, A1_VDE_V0_FMT_QUEUE | format);
	a1_display_write(a1, A1_VDE_TOP_V0_WIN_Y_ADDR,
			 a1_display_addr(fb, new_state, 0));
	a1_display_write(a1, A1_VDE_TOP_V0_WIN_Y_STRIDE, fb->pitches[0]);
	a1_display_write(a1, A1_VDE_TOP_V0_WIN_UV_ADDR,
			 a1_display_addr(fb, new_state, 1));
	a1_display_write(a1, A1_VDE_TOP_V0_WIN_UV_STRIDE, fb->pitches[1]);
	a1_display_write(a1, A1_VDE_TOP_V0_WIN_START, dst->y1 << 16 | dst->x1);
	/* the area ends are what shows: the window may be higher than the plane */
	a1_display_write(a1, A1_VDE_TOP_V0_WIN_SIZE,
			 ALIGN(drm_rect_height(dst), A1_VDE_V0_LINES) << 16 |
			 drm_rect_width(dst));
	a1_display_write(a1, A1_VDE_TOP_V0_AREA_X, dst->x2 << 16);
	a1_display_write(a1, A1_VDE_TOP_V0_AREA_Y, dst->y2 << 16);

	a1_display_mixer(a1, A1_VDE_MIXER_V0, A1_VDE_MIXER_V0);
	a1_display_layers(a1, A1_VDE_TOP_LAYER_V0, A1_VDE_TOP_LAYER_V0);
	a1->latch |= A1_VDE_TOP_SHADOW_APPLY | A1_VDE_TOP_SHADOW_V0_WIN;
}

static void a1_video_atomic_disable(struct drm_plane *plane,
				    struct drm_atomic_commit *state)
{
	a1_video_hide(to_a1_display(plane->dev));
}

static const struct drm_plane_helper_funcs a1_video_helper_funcs = {
	.atomic_check	= a1_video_atomic_check,
	.atomic_update	= a1_video_atomic_update,
	.atomic_disable	= a1_video_atomic_disable,
};

static const struct drm_plane_funcs a1_video_funcs = {
	.update_plane		= drm_atomic_helper_update_plane,
	.disable_plane		= drm_atomic_helper_disable_plane,
	.destroy		= drm_plane_cleanup,
	.atomic_create_state	= drm_atomic_helper_plane_create_state,
	.atomic_duplicate_state	= drm_atomic_helper_plane_duplicate_state,
	.atomic_destroy_state	= drm_atomic_helper_plane_destroy_state,
};

static void a1_cursor_image_release(struct kref *kref)
{
	struct a1_cursor_image *image = container_of(kref, struct a1_cursor_image, kref);

	dma_free_wc(image->dev, image->size, image->vaddr, image->paddr);
	kfree(image);
}

static struct a1_cursor_image *a1_cursor_image_get(struct a1_cursor_image *image)
{
	if (image)
		kref_get(&image->kref);

	return image;
}

static void a1_cursor_image_put(struct a1_cursor_image *image)
{
	if (image)
		kref_put(&image->kref, a1_cursor_image_release);
}

/* An image that was on the screen is free once the latch of its successor has gone by */
static void a1_cursor_wait_latch(struct a1_display *a1)
{
	u32 val;

	if (readx_poll_timeout(readl, a1->base + A1_VDE_TOP_SHADOW_SET0, val,
			       !(val & A1_VDE_TOP_SHADOW_CURSOR), 100, 100000))
		drm_warn(&a1->drm, "The cursor registers do not latch\n");
}

static void a1_cursor_retire(struct a1_display *a1)
{
	if (a1->cursor_old) {
		a1_cursor_wait_latch(a1);
		a1_cursor_image_put(a1->cursor_old);
	}
	a1->cursor_old = a1->cursor_image;
	a1->cursor_image = NULL;
}

/* The layer's alpha byte is inverted, and it takes no premultiplied colours */
static u32 a1_cursor_pixel(u32 argb, bool premultiplied)
{
	u32 a = argb >> 24;
	u32 r = (argb >> 16) & 0xff;
	u32 g = (argb >> 8) & 0xff;
	u32 b = argb & 0xff;

	if (!a)
		return 0xff000000;

	if (premultiplied && a != 255) {
		r = min(255U, (r * 255 + a / 2) / a);
		g = min(255U, (g * 255 + a / 2) / a);
		b = min(255U, (b * 255 + a / 2) / a);
	}

	return (255 - a) << 24 | r << 16 | g << 8 | b;
}

/*
 * The DMA helpers map no imported buffer unless every import is mapped, which
 * an exporter of video buffers may not support: map the cursor's alone.
 */
static int a1_cursor_vmap(struct drm_gem_object *obj, struct iosys_map *map)
{
	if (drm_gem_is_imported(obj))
		return dma_buf_vmap_unlocked(obj->dma_buf, map);

	return drm_gem_vmap(obj, map);
}

static void a1_cursor_vunmap(struct drm_gem_object *obj, struct iosys_map *map)
{
	if (drm_gem_is_imported(obj))
		dma_buf_vunmap_unlocked(obj->dma_buf, map);
	else
		drm_gem_vunmap(obj, map);
}

static struct a1_cursor_image *
a1_cursor_image_create(struct a1_display *a1, const struct drm_plane_state *state)
{
	unsigned int w = state->src_w >> 16, h = state->src_h >> 16;
	struct a1_cursor_image *image;

	image = kzalloc_obj(*image);
	if (!image)
		return ERR_PTR(-ENOMEM);

	kref_init(&image->kref);
	image->dev = a1->drm.dev;
	image->stride = ALIGN(w * 4, A1_VDE_CURSOR_ALIGN);
	image->shifted = image->stride * h;
	image->size = image->shifted * 2;
	image->vaddr = dma_alloc_wc(a1->drm.dev, image->size, &image->paddr, GFP_KERNEL);
	if (!image->vaddr) {
		kfree(image);
		return ERR_PTR(-ENOMEM);
	}

	return image;
}

/* Runs in the commit, after the fences of the framebuffer have signalled */
static int a1_cursor_image_fill(struct a1_cursor_image *image,
				const struct drm_plane_state *state,
				const struct iosys_map *map)
{
	struct drm_framebuffer *fb = state->fb;
	bool premultiplied = state->pixel_blend_mode == DRM_MODE_BLEND_PREMULTI;
	unsigned int w = state->src_w >> 16, h = state->src_h >> 16;
	unsigned int sx = state->src_x >> 16, sy = state->src_y >> 16;
	unsigned int x, y;
	int ret;

	ret = drm_gem_fb_begin_cpu_access(fb, DMA_FROM_DEVICE);
	if (ret)
		return ret;

	for (y = 0; y < h; y++) {
		const u32 *src = map->vaddr + fb->offsets[0] +
				 (sy + y) * fb->pitches[0] + sx * 4;
		u32 *dst = image->vaddr + y * image->stride;
		u32 *shifted = (void *)dst + image->shifted;

		for (x = 0; x < w; x++) {
			u32 pixel = a1_cursor_pixel(src[x], premultiplied);

			dst[x] = pixel;
			if (x)
				shifted[x - 1] = pixel;
		}
		shifted[w - 1] = a1_cursor_pixel(0, false);
	}

	drm_gem_fb_end_cpu_access(fb, DMA_FROM_DEVICE);
	image->filled = true;

	return 0;
}

static struct drm_plane_state *a1_cursor_create_state(struct drm_plane *plane)
{
	struct a1_cursor_state *state = kzalloc_obj(*state);

	if (!state)
		return ERR_PTR(-ENOMEM);

	__drm_atomic_helper_plane_state_init(&state->base, plane);

	return &state->base;
}

static struct drm_plane_state *a1_cursor_duplicate_state(struct drm_plane *plane)
{
	struct a1_cursor_state *state;

	state = kzalloc_obj(*state);
	if (!state)
		return NULL;

	__drm_atomic_helper_plane_duplicate_state(plane, &state->base);
	state->image = a1_cursor_image_get(to_a1_cursor_state(plane->state)->image);

	return &state->base;
}

static void a1_cursor_destroy_state(struct drm_plane *plane,
				    struct drm_plane_state *state)
{
	struct a1_cursor_state *cursor_state = to_a1_cursor_state(state);

	a1_cursor_image_put(cursor_state->image);
	__drm_atomic_helper_plane_destroy_state(state);
	kfree(cursor_state);
}

/*
 * The memory of the image and the mapping of the framebuffer are made before
 * the commit, where a failure can still be reported. The copy is made in the
 * commit, after it has waited for the fences: a wait here would block a
 * non-blocking commit, with the locks held. Only a move by the legacy ioctl keeps the image of
 * the state before it, as that ioctl makes a new framebuffer for every image:
 * an atomic commit without damage clips is a full update of the plane, and a
 * client may have drawn into the same framebuffer.
 */
static int a1_cursor_prepare_fb(struct drm_plane *plane,
				struct drm_plane_state *new_state)
{
	struct a1_display *a1 = to_a1_display(plane->dev);
	struct a1_cursor_state *cursor_state = to_a1_cursor_state(new_state);
	struct a1_cursor_image *image;
	int ret;

	if (!new_state->fb)
		return 0;

	ret = drm_gem_plane_helper_prepare_fb(plane, new_state);
	if (ret)
		return ret;

	if (cursor_state->image && new_state->state->legacy_cursor_update &&
	    plane->state->fb == new_state->fb &&
	    plane->state->pixel_blend_mode == new_state->pixel_blend_mode &&
	    plane->state->src_x == new_state->src_x &&
	    plane->state->src_y == new_state->src_y &&
	    plane->state->src_w == new_state->src_w &&
	    plane->state->src_h == new_state->src_h)
		return 0;

	image = a1_cursor_image_create(a1, new_state);
	if (IS_ERR(image))
		return PTR_ERR(image);

	a1_cursor_image_put(cursor_state->image);
	cursor_state->image = image;

	return 0;
}

static int a1_cursor_begin_fb_access(struct drm_plane *plane,
				     struct drm_plane_state *new_state)
{
	struct a1_cursor_state *cursor_state = to_a1_cursor_state(new_state);
	struct drm_gem_object *obj;
	int ret;

	if (!new_state->fb || !cursor_state->image || cursor_state->image->filled)
		return 0;

	obj = drm_gem_fb_get_obj(new_state->fb, 0);
	ret = a1_cursor_vmap(obj, &cursor_state->map);
	if (ret)
		return ret;

	if (cursor_state->map.is_iomem) {
		a1_cursor_vunmap(obj, &cursor_state->map);
		iosys_map_clear(&cursor_state->map);
		return -EINVAL;
	}

	return 0;
}

static void a1_cursor_end_fb_access(struct drm_plane *plane,
				    struct drm_plane_state *new_state)
{
	struct a1_cursor_state *cursor_state = to_a1_cursor_state(new_state);

	if (iosys_map_is_null(&cursor_state->map))
		return;

	a1_cursor_vunmap(drm_gem_fb_get_obj(new_state->fb, 0), &cursor_state->map);
	iosys_map_clear(&cursor_state->map);
}

static int a1_cursor_atomic_check(struct drm_plane *plane,
				  struct drm_atomic_commit *state)
{
	struct drm_plane_state *new_state = drm_atomic_get_new_plane_state(state, plane);
	struct drm_crtc_state *crtc_state;
	int ret;

	if (!new_state->crtc)
		return 0;

	crtc_state = drm_atomic_get_new_crtc_state(state, new_state->crtc);
	if (WARN_ON(!crtc_state))
		return -EINVAL;

	/* a position that is partly or wholly off the screen is fine: it is clipped */
	ret = drm_atomic_helper_check_plane_state(new_state, crtc_state,
						  DRM_PLANE_NO_SCALING,
						  DRM_PLANE_NO_SCALING,
						  true, true);
	if (ret || !new_state->fb)
		return ret;

	if ((new_state->src_x | new_state->src_y | new_state->src_w |
	     new_state->src_h) & 0xffff)
		return -EINVAL;

	if (new_state->crtc_w > A1_VDE_CURSOR_MAX ||
	    new_state->crtc_h > A1_VDE_CURSOR_MAX)
		return -EINVAL;

	return 0;
}

static void a1_cursor_hide(struct a1_display *a1)
{
	a1_display_layers(a1, A1_VDE_TOP_LAYER_M, 0);
	a1->latch |= A1_VDE_TOP_SHADOW_APPLY | A1_VDE_TOP_SHADOW_CURSOR;
}

static void a1_cursor_atomic_update(struct drm_plane *plane,
				    struct drm_atomic_commit *state)
{
	struct a1_display *a1 = to_a1_display(plane->dev);
	struct drm_plane_state *new_state = drm_atomic_get_new_plane_state(state, plane);
	struct a1_cursor_state *cursor_state = to_a1_cursor_state(new_state);
	struct a1_cursor_image *image;
	unsigned int cx, cy, shifted = 0;

	mutex_lock(&a1->cursor_lock);

	if (cursor_state->image != a1->cursor_image) {
		a1_cursor_retire(a1);
		a1->cursor_image = a1_cursor_image_get(cursor_state->image);
	}

	image = a1->cursor_image;
	if (!new_state->fb || !new_state->visible || WARN_ON_ONCE(!image)) {
		a1_cursor_hide(a1);
		goto out;
	}

	if (!image->filled &&
	    (WARN_ON_ONCE(iosys_map_is_null(&cursor_state->map)) ||
	     a1_cursor_image_fill(image, new_state, &cursor_state->map))) {
		a1_cursor_hide(a1);
		goto out;
	}

	/* the part left of the screen or above it is skipped by the address */
	cx = (new_state->src.x1 >> 16) - (new_state->src_x >> 16);
	cy = (new_state->src.y1 >> 16) - (new_state->src_y >> 16);
	if (cx & 1)
		shifted = image->shifted;

	a1_display_write(a1, A1_VDE_TOP_M_FMT, A1_VDE_FMT_ARGB8888);
	a1_display_write(a1, A1_VDE_TOP_M_ADDR, image->paddr + shifted +
			 cy * image->stride + (cx & ~1U) * 4);
	a1_display_write(a1, A1_VDE_TOP_M_STRIDE, image->stride);
	a1_display_write(a1, A1_VDE_TOP_M_POS,
			 new_state->dst.y1 << 16 | new_state->dst.x1);
	a1_display_write(a1, A1_VDE_TOP_M_SIZE,
			 drm_rect_height(&new_state->dst) << 16 |
			 drm_rect_width(&new_state->dst));

	if (!(a1->layer_en & A1_VDE_TOP_LAYER_M)) {
		a1_display_layers(a1, A1_VDE_TOP_LAYER_M, A1_VDE_TOP_LAYER_M);
		a1->latch |= A1_VDE_TOP_SHADOW_APPLY;
	}
	a1->latch |= A1_VDE_TOP_SHADOW_CURSOR;

out:
	mutex_unlock(&a1->cursor_lock);
}

static void a1_cursor_atomic_disable(struct drm_plane *plane,
				     struct drm_atomic_commit *state)
{
	struct a1_display *a1 = to_a1_display(plane->dev);

	mutex_lock(&a1->cursor_lock);
	a1_cursor_hide(a1);
	mutex_unlock(&a1->cursor_lock);
}

static const struct drm_plane_helper_funcs a1_cursor_helper_funcs = {
	.prepare_fb	= a1_cursor_prepare_fb,
	.begin_fb_access = a1_cursor_begin_fb_access,
	.end_fb_access	= a1_cursor_end_fb_access,
	.atomic_check	= a1_cursor_atomic_check,
	.atomic_update	= a1_cursor_atomic_update,
	.atomic_disable	= a1_cursor_atomic_disable,
};

static const struct drm_plane_funcs a1_cursor_funcs = {
	.update_plane		= drm_atomic_helper_update_plane,
	.disable_plane		= drm_atomic_helper_disable_plane,
	.destroy		= drm_plane_cleanup,
	.atomic_create_state	= a1_cursor_create_state,
	.atomic_duplicate_state	= a1_cursor_duplicate_state,
	.atomic_destroy_state	= a1_cursor_destroy_state,
};

static const u32 a1_cursor_formats[] = {
	DRM_FORMAT_ARGB8888,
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
 * rates used in these ranges of pixel rates; no other rates were tried.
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

	a1->layer_en = a1_display_read(a1, A1_VDE_TOP_LAYER_EN);
	a1->mixer_en = a1_display_read(a1, A1_VDE_MIXER_ENABLE);

	a1_display_set_timing(a1, mode);

	for (i = 0; i < A1_VDE_LAYERS; i++)
		a1_display_write(a1, A1_VDE_LAYER_DISPLAY_SIZE(i),
				 mode->vdisplay << 16 | mode->hdisplay);

	a1_display_write(a1, A1_VDE_G_PARA0, A1_VDE_G_PARA0_KEY_OFF);
	a1_display_write(a1, A1_VDE_G_PARA1, A1_VDE_G_PARA1_KEY_OFF);
	a1_display_write(a1, A1_VDE_G_PARA2, A1_VDE_G_PARA2_KEY_OFF);
	a1_display_write(a1, A1_VDE_G_PARA3, A1_VDE_G_PARA3_KEY_OFF);

	a1_display_write(a1, A1_VDE_ALPHA_VALUE, A1_VDE_ALPHA_VALUE_BIT);

	/* the video layer is shown unscaled and uncropped: its crop and zoom are the screen */
	a1_display_write(a1, A1_VDE_CROP_SIZE, mode->vdisplay << 16 | mode->hdisplay);
	a1_display_write(a1, A1_VDE_CROP_START, 0);
	a1_display_write(a1, A1_VDE_ZOOM_SIZE, mode->vdisplay << 16 | mode->hdisplay);
	a1_display_write(a1, A1_VDE_ZOOM_RATIO, A1_VDE_ZOOM_RATIO_NONE);
	a1_display_write(a1, A1_VDE_ZOOM_FLAGS, 0);

	a1_display_write(a1, A1_VDE_M_PARA0, A1_VDE_G_PARA0_KEY_OFF);
	a1_display_write(a1, A1_VDE_M_PARA1, A1_VDE_G_PARA1_KEY_OFF);
	a1_display_write(a1, A1_VDE_M_PARA2, A1_VDE_G_PARA2_KEY_OFF);
	a1_display_write(a1, A1_VDE_M_PARA3, A1_VDE_PARA3_PIXEL_ALPHA);
	a1_display_write(a1, A1_VDE_M_PARA4, A1_VDE_G_PARA4_KEY_OFF);

	/* a stop of the DMA, from a CRTC disable, ends here */
	a1_display_write(a1, A1_VDE_DMA_STOP_ON, 0);
	a1_display_write(a1, A1_VDE_DMA_STOP_MODE, A1_VDE_DMA_STOP_MODE_RESET);

	a1_display_write(a1, A1_VDE_TOP_WRITE_SEL0, 0xffffffff);
	a1_display_write(a1, A1_VDE_TOP_WRITE_SEL1, 0xffffffff);
	a1_display_write(a1, A1_VDE_TOP_READ_SEL0, 0xffffffff);
	a1_display_write(a1, A1_VDE_TOP_READ_SEL1, 0xffffffff);

	a1_display_set_bits(a1, A1_VDE_TOP_MODULE_EN, BIT(0));
	a1_display_set_bits(a1, A1_VDE_DSC_ENABLE, A1_VDE_DSC_HDMI);
	/* latched with the planes, by the flush of this commit */
	a1->latch |= A1_VDE_TOP_SHADOW_APPLY;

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
	a1_display_layers(a1, A1_VDE_TOP_LAYER_V0 | A1_VDE_TOP_LAYER_G | A1_VDE_TOP_LAYER_M, 0);
	a1_display_mixer(a1, A1_VDE_MIXER_V0, 0);
	a1_display_apply(a1, A1_VDE_TOP_SHADOW_APPLY);
	a1_display_clear_bits(a1, A1_VDE_DSC_ENABLE, A1_VDE_DSC_HDMI);
	a1_display_clear_bits(a1, A1_VDE_TOP_MODULE_EN, BIT(0));
	a1_display_apply(a1, A1_VDE_TOP_SHADOW_APPLY);

	/*
	 * Let the DMA come to a stop. A reset of the engine would reset the HDMI
	 * transmitter behind it as well, and its PHY.
	 */
	a1_display_write(a1, A1_VDE_DMA_STOP_MODE, 1);
	a1_display_write(a1, A1_VDE_DMA_STOP_ON, 1);
	if (readl_poll_timeout(a1->base + A1_VDE_DMA_STOP_STATE, val, val == 1,
			       1000, 100000))
		drm_warn(crtc->dev, "The DMA does not stop\n");

	mutex_lock(&a1->cursor_lock);
	a1_cursor_image_put(a1->cursor_image);
	a1_cursor_image_put(a1->cursor_old);
	a1->cursor_image = NULL;
	a1->cursor_old = NULL;
	mutex_unlock(&a1->cursor_lock);

	/* a mode change keeps the CRTC active: its event goes at the flush */
	spin_lock_irq(&crtc->dev->event_lock);
	if (!crtc->state->active && crtc->state->event) {
		drm_crtc_send_vblank_event(crtc, crtc->state->event);
		crtc->state->event = NULL;
	}
	spin_unlock_irq(&crtc->dev->event_lock);
}

/*
 * The registers must not change under a latch that is still asked for: half of
 * a plane's words would apply, a zoom that does not fit its canvas among them.
 */
static void a1_display_crtc_atomic_begin(struct drm_crtc *crtc,
					 struct drm_atomic_commit *state)
{
	struct a1_display *a1 = to_a1_display(crtc->dev);
	u32 val;

	if (readl_poll_timeout(a1->base + A1_VDE_TOP_SHADOW_SET0, val,
			       !(val & A1_VDE_TOP_SHADOW_APPLY), 100, 500000))
		drm_warn(crtc->dev, "The registers do not latch\n");
}

static void a1_display_crtc_atomic_flush(struct drm_crtc *crtc,
					 struct drm_atomic_commit *state)
{
	struct a1_display *a1 = to_a1_display(crtc->dev);
	struct drm_crtc_state *crtc_state = drm_atomic_get_new_crtc_state(state, crtc);

	if (a1->latch)
		a1_display_apply(a1, a1->latch);
	a1->latch = 0;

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
	.atomic_begin	= a1_display_crtc_atomic_begin,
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

	spin_lock_init(&a1->lock);
	ret = drmm_mutex_init(drm, &a1->cursor_lock);
	if (ret)
		return ret;

	ret = drmm_mode_config_init(drm);
	if (ret)
		return ret;

	drm->mode_config.min_width = 1;
	drm->mode_config.min_height = 1;
	drm->mode_config.cursor_width = A1_VDE_CURSOR_ADVERTISED;
	drm->mode_config.cursor_height = A1_VDE_CURSOR_ADVERTISED;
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

	/* one alpha bit: the two modes are the same for a transparent pixel of colour 0 */
	ret = drm_plane_create_blend_mode_property(&a1->plane,
						   BIT(DRM_MODE_BLEND_PREMULTI) |
						   BIT(DRM_MODE_BLEND_COVERAGE) |
						   BIT(DRM_MODE_BLEND_PIXEL_NONE));
	if (ret)
		return ret;

	drm_plane_helper_add(&a1->video, &a1_video_helper_funcs);
	ret = drm_universal_plane_init(drm, &a1->video, 1, &a1_video_funcs,
				       a1_video_formats,
				       ARRAY_SIZE(a1_video_formats), NULL,
				       DRM_PLANE_TYPE_OVERLAY, NULL);
	if (ret)
		return ret;

	ret = drm_plane_create_color_properties(&a1->video,
						BIT(DRM_COLOR_YCBCR_BT601) |
						BIT(DRM_COLOR_YCBCR_BT709) |
						BIT(DRM_COLOR_YCBCR_BT2020),
						BIT(DRM_COLOR_YCBCR_LIMITED_RANGE) |
						BIT(DRM_COLOR_YCBCR_FULL_RANGE),
						DRM_COLOR_YCBCR_BT709,
						DRM_COLOR_YCBCR_LIMITED_RANGE);
	if (ret)
		return ret;

	ret = drm_plane_create_zpos_immutable_property(&a1->video, A1_ZPOS_VIDEO);
	if (ret)
		return ret;

	ret = drm_plane_create_zpos_immutable_property(&a1->plane, A1_ZPOS_PRIMARY);
	if (ret)
		return ret;

	drm_plane_helper_add(&a1->cursor, &a1_cursor_helper_funcs);
	ret = drm_universal_plane_init(drm, &a1->cursor, 1, &a1_cursor_funcs,
				       a1_cursor_formats,
				       ARRAY_SIZE(a1_cursor_formats), NULL,
				       DRM_PLANE_TYPE_CURSOR, NULL);
	if (ret)
		return ret;

	ret = drm_plane_create_blend_mode_property(&a1->cursor,
						   BIT(DRM_MODE_BLEND_PREMULTI) |
						   BIT(DRM_MODE_BLEND_COVERAGE));
	if (ret)
		return ret;

	ret = drm_plane_create_zpos_immutable_property(&a1->cursor, A1_ZPOS_CURSOR);
	if (ret)
		return ret;

	drm_plane_enable_fb_damage_clips(&a1->cursor);

	drm_crtc_helper_add(&a1->crtc, &a1_display_crtc_helper_funcs);
	ret = drm_crtc_init_with_planes(drm, &a1->crtc, &a1->plane, &a1->cursor,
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
MODULE_IMPORT_NS("DMA_BUF");
