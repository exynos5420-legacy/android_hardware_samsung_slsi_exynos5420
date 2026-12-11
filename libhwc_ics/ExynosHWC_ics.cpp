/*
 * Copyright (C) 2012 The Android Open Source Project
 * Copyright (C) 2026 ICS downport for chagalllte (Exynos 5420)
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *      http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

/*
 * HWC 0.x (ICS, HWC_API_VERSION 1) port of the exynos5-insignal HWC 1.1
 * FIMD path.
 *
 * Differences from the HWC 1.1 original:
 *  - one display, no HWC_FRAMEBUFFER_TARGET layer: the GLES-composed
 *    framebuffer arrives through gralloc's fb_post(), which hands the
 *    buffer to us through the private_module_t callback queue while
 *    set() is inside eglSwapBuffers();
 *  - no acquire/release fences in the layer list: input buffers are passed
 *    with fence_fd = -1. S3CFB_WIN_CONFIG returns a retire fence that
 *    signals when that frame is replaced by the next one, so set() waits
 *    on the previous frame's retire fence: it signals once this frame is
 *    latched, so every buffer of the previous frame is free when set()
 *    returns (required by the 0.x contract) and flips are vsync paced;
 *  - set(NULL, NULL, NULL) blanks the panel, the next frame unblanks it;
 *  - layers that need the gscaler (YUV, scaling, rotation) fall back to
 *    GLES until libexynosgscaler is ported.
 */

#include <errno.h>
#include <fcntl.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <sys/ioctl.h>
#include <sys/mman.h>

#include <linux/fb.h>
#include <linux/types.h>

#include <EGL/egl.h>

#include <cutils/compiler.h>
#include <cutils/log.h>
#include <cutils/properties.h>
#include <hardware/gralloc.h>
#include <hardware/hardware.h>
#include <hardware/hwcomposer.h>
#include <utils/String8.h>
#include <utils/Vector.h>

#include "gralloc_priv.h"
#include "exynos_format.h"
#include "s3c-fb.h"

#ifdef HWC_ICS_GSCALER
#include <math.h>
#include "exynos_gscaler.h"
#endif

/* linux/sync.h is not in ICS bionic; the 3.4 kernel ABI */
#ifndef SYNC_IOC_WAIT
#define SYNC_IOC_WAIT _IOW('>', 0, __s32)
#endif

const size_t NUM_HW_WINDOWS = 5;
const size_t NO_FB_NEEDED = NUM_HW_WINDOWS + 1;
const size_t FIMD_BURSTLEN = 16;
const size_t FIMD_WORD_SIZE_BYTES = 8;
const size_t BURSTLEN_BYTES = FIMD_BURSTLEN * FIMD_WORD_SIZE_BYTES;

/* FIMD DMA channel per window and its limits (from the 5420 HWC) */
const size_t MAX_NUM_FIMD_DMA_CH = 2;
const int FIMD_DMA_CH_IDX[NUM_HW_WINDOWS] = {0, 1, 1, 1, 0};

#ifdef HWC_ICS_GSCALER
/* gscaler limits, from exynos5-insignal ExynosHWC.h / exynos5420 HWC module */
const size_t GSC_W_ALIGNMENT = 16;
const size_t GSC_H_ALIGNMENT = 16;
const size_t GSC_DST_W_ALIGNMENT_RGB888 = 16;
const size_t GSC_DST_H_ALIGNMENT_RGB888 = 1;
const size_t GSC_DST_CROP_W_ALIGNMENT_RGB888 = 1;
const size_t NUM_GSC_DST_BUFS = 3;
/* M2M gscaler unit used for the LCD (FIMD_GSC_IDX in the HWC 1.1 code) */
const int FIMD_GSC_UNIT = 0;

#ifndef ALIGN
#define ALIGN(x, a) (((x) + (a) - 1) & ~((a) - 1))
#endif
#endif

#define WIDTH(rect)  ((rect).right - (rect).left)
#define HEIGHT(rect) ((rect).bottom - (rect).top)

template<typename T> inline T max(T a, T b) { return (a > b) ? a : b; }
template<typename T> inline T min(T a, T b) { return (a < b) ? a : b; }

/* Must match the entry type gralloc's framebuffer.cpp pops in fb_post() */
struct hwc_callback_entry {
    void (*callback)(void *, private_handle_t *);
    void *data;
};
typedef android::Vector<struct hwc_callback_entry> hwc_callback_queue_t;

struct exynos5_hwc_post_data_t {
    int     overlay_map[NUM_HW_WINDOWS];
    bool    gsc_map[NUM_HW_WINDOWS];    /* window fed through the gscaler */
    size_t  fb_window;
};

#ifdef HWC_ICS_GSCALER
struct exynos5_gsc_data_t {
    void            *gsc;
    exynos_gsc_img  src_cfg;
    exynos_gsc_img  dst_cfg;
    buffer_handle_t dst_buf[NUM_GSC_DST_BUFS];
    size_t          current_buf;
};
#endif

struct exynos5_hwc_composer_device_t {
    hwc_composer_device_t   base;

    int                     fd;
    exynos5_hwc_post_data_t bufs;

    private_module_t        *gralloc_module;
    alloc_device_t          *alloc_device;
    hwc_procs_t const       *procs;

#ifdef HWC_ICS_GSCALER
    exynos5_gsc_data_t      gsc;
    bool                    gsc_used;
#endif

    int32_t                 xres;
    int32_t                 yres;

    bool                    force_gpu;
    bool                    blanked;

    /* framebuffer handle delivered by gralloc's fb_post() */
    private_handle_t        *fb_handle;

    int                     fimd_dma_chan_max_bw[MAX_NUM_FIMD_DMA_CH];
    int                     fimd_dma_chan_max_overlap_cnt[MAX_NUM_FIMD_DMA_CH];

    struct s3c_fb_win_config last_config[NUM_HW_WINDOWS];
    size_t                  last_fb_window;

    /* retire fence of the frame on screen: signals when the next is latched */
    int                     retire_fence;
};

/*****************************************************************************/

static void dump_handle(private_handle_t *h)
{
    ALOGV("\t\tformat = %d, width = %u, height = %u, stride = %u, vstride = %u",
            h->format, h->width, h->height, h->stride, h->vstride);
}

static void dump_layer(hwc_layer_t const *l)
{
    ALOGV("\ttype=%d, flags=%08x, handle=%p, tr=%02x, blend=%04x, "
            "{%d,%d,%d,%d}, {%d,%d,%d,%d}",
            l->compositionType, l->flags, l->handle, l->transform,
            l->blending,
            l->sourceCrop.left, l->sourceCrop.top,
            l->sourceCrop.right, l->sourceCrop.bottom,
            l->displayFrame.left, l->displayFrame.top,
            l->displayFrame.right, l->displayFrame.bottom);

    if (l->handle && !(l->flags & HWC_SKIP_LAYER))
        dump_handle(private_handle_t::dynamicCast(l->handle));
}

static void dump_config(s3c_fb_win_config &c)
{
    ALOGV("\tstate = %u", c.state);
    if (c.state == c.S3C_FB_WIN_STATE_BUFFER) {
        ALOGV("\t\tfd = %d, offset = %u, stride = %u, x = %d, y = %d, "
                "w = %u, h = %u, format = %u, blending = %u",
                c.fd, c.offset, c.stride, c.x, c.y, c.w, c.h,
                c.format, c.blending);
    } else if (c.state == c.S3C_FB_WIN_STATE_COLOR) {
        ALOGV("\t\tcolor = %u", c.color);
    }
}

static bool is_transformed(const hwc_layer_t &layer)
{
    return layer.transform != 0;
}

static bool is_scaled(const hwc_layer_t &layer)
{
    return WIDTH(layer.displayFrame) != WIDTH(layer.sourceCrop) ||
            HEIGHT(layer.displayFrame) != HEIGHT(layer.sourceCrop);
}

static bool is_rotated(const hwc_layer_t &layer)
{
    return (layer.transform & HAL_TRANSFORM_ROT_90) ||
            (layer.transform & HAL_TRANSFORM_ROT_180);
}

static bool exynos5_format_is_rgb(int format)
{
    switch (format) {
    case HAL_PIXEL_FORMAT_RGBA_8888:
    case HAL_PIXEL_FORMAT_RGBX_8888:
    case HAL_PIXEL_FORMAT_RGB_888:
    case HAL_PIXEL_FORMAT_RGB_565:
    case HAL_PIXEL_FORMAT_BGRA_8888:
        return true;
    default:
        return false;
    }
}

static bool exynos5_format_is_supported_by_gscaler(int format)
{
    switch (format) {
    case HAL_PIXEL_FORMAT_RGBX_8888:
    case HAL_PIXEL_FORMAT_RGB_565:
    case HAL_PIXEL_FORMAT_EXYNOS_YV12:
    case HAL_PIXEL_FORMAT_YV12:
    case HAL_PIXEL_FORMAT_EXYNOS_YCrCb_420_SP:
    case HAL_PIXEL_FORMAT_EXYNOS_YCrCb_420_SP_FULL:
    case HAL_PIXEL_FORMAT_YCrCb_420_SP:
    case HAL_PIXEL_FORMAT_YCbCr_420_SP:
    case HAL_PIXEL_FORMAT_YCbCr_420_SP_TILED:
        return true;
    default:
        return false;
    }
}

static bool exynos5_format_requires_gscaler(int format)
{
    return exynos5_format_is_supported_by_gscaler(format) &&
            format != HAL_PIXEL_FORMAT_RGBX_8888 &&
            format != HAL_PIXEL_FORMAT_RGB_565;
}

static enum s3c_fb_pixel_format exynos5_format_to_s3c_format(int format)
{
    switch (format) {
    case HAL_PIXEL_FORMAT_RGBA_8888:
        return S3C_FB_PIXEL_FORMAT_RGBA_8888;
    case HAL_PIXEL_FORMAT_RGBX_8888:
        return S3C_FB_PIXEL_FORMAT_RGBX_8888;
    case HAL_PIXEL_FORMAT_RGBA_5551:
        return S3C_FB_PIXEL_FORMAT_RGBA_5551;
    case HAL_PIXEL_FORMAT_RGB_565:
        return S3C_FB_PIXEL_FORMAT_RGB_565;
    case HAL_PIXEL_FORMAT_BGRA_8888:
        return S3C_FB_PIXEL_FORMAT_BGRA_8888;
    default:
        return S3C_FB_PIXEL_FORMAT_MAX;
    }
}

static bool exynos5_format_is_supported(int format)
{
    return exynos5_format_to_s3c_format(format) < S3C_FB_PIXEL_FORMAT_MAX;
}

static uint8_t exynos5_format_to_bpp(int format)
{
    switch (format) {
    case HAL_PIXEL_FORMAT_RGBA_8888:
    case HAL_PIXEL_FORMAT_RGBX_8888:
    case HAL_PIXEL_FORMAT_BGRA_8888:
        return 32;
    case HAL_PIXEL_FORMAT_RGBA_5551:
    case HAL_PIXEL_FORMAT_RGBA_4444:
    case HAL_PIXEL_FORMAT_RGB_565:
        return 16;
    default:
        ALOGW("unrecognized pixel format %u", format);
        return 0;
    }
}

/* FIMD needs window edges on a 32-bit boundary */
static bool is_x_aligned(const hwc_layer_t &layer, int format)
{
    if (!exynos5_format_is_supported(format))
        return true;

    uint8_t bpp = exynos5_format_to_bpp(format);
    if (!bpp)
        return false;

    uint8_t pixel_alignment = 32 / bpp;

    return (layer.displayFrame.left % pixel_alignment) == 0 &&
            (layer.displayFrame.right % pixel_alignment) == 0;
}

static bool exynos5_requires_gscaler(hwc_layer_t &layer, int format)
{
    return exynos5_format_requires_gscaler(format) || is_scaled(layer) ||
            is_transformed(layer) || !is_x_aligned(layer, format);
}

static enum s3c_fb_blending exynos5_blending_to_s3c_blending(int32_t blending)
{
    switch (blending) {
    case HWC_BLENDING_NONE:
        return S3C_FB_BLENDING_NONE;
    case HWC_BLENDING_PREMULT:
        return S3C_FB_BLENDING_PREMULT;
    case HWC_BLENDING_COVERAGE:
        return S3C_FB_BLENDING_COVERAGE;
    default:
        return S3C_FB_BLENDING_MAX;
    }
}

static bool exynos5_blending_is_supported(int32_t blending)
{
    return exynos5_blending_to_s3c_blending(blending) < S3C_FB_BLENDING_MAX;
}

static bool exynos5_is_offscreen(hwc_layer_t &layer,
        exynos5_hwc_composer_device_t *pdev)
{
    return layer.sourceCrop.left > pdev->xres ||
            layer.sourceCrop.right < 0 ||
            layer.sourceCrop.top > pdev->yres ||
            layer.sourceCrop.bottom < 0;
}

static size_t exynos5_visible_width(hwc_layer_t &layer, int format,
        exynos5_hwc_composer_device_t *pdev)
{
    int bpp = exynos5_requires_gscaler(layer, format) ? 32 :
            exynos5_format_to_bpp(format);
    int left = max(layer.displayFrame.left, 0);
    int right = min(layer.displayFrame.right, pdev->xres);

    return (right - left) * bpp / 8;
}

#ifdef HWC_ICS_GSCALER
static bool exynos5_supports_gscaler(exynos5_hwc_composer_device_t *pdev,
        hwc_layer_t &layer, int format)
{
    private_handle_t *handle = private_handle_t::dynamicCast(layer.handle);

    /* no secure path on ICS: protected buffers stay with GLES (black) */
    if (handle->flags & GRALLOC_USAGE_PROTECTED)
        return false;

    int max_w = is_rotated(layer) ? 2048 : 4800;
    int max_h = is_rotated(layer) ? 2048 : 3344;
    int min_w = is_rotated(layer) ? 32 : 64;
    int min_h = is_rotated(layer) ? 64 : 32;

    bool rot90or270 = !!(layer.transform & HAL_TRANSFORM_ROT_90);
    // n.b.: HAL_TRANSFORM_ROT_270 = HAL_TRANSFORM_ROT_90 |
    //                               HAL_TRANSFORM_ROT_180

    int src_w = WIDTH(layer.sourceCrop), src_h = HEIGHT(layer.sourceCrop);
    int dest_w, dest_h;
    if (rot90or270) {
        dest_w = HEIGHT(layer.displayFrame);
        dest_h = WIDTH(layer.displayFrame);
    } else {
        dest_w = WIDTH(layer.displayFrame);
        dest_h = HEIGHT(layer.displayFrame);
    }

    const int max_downscale = 16;
    const int max_upscale = 8;

    if (format == HAL_PIXEL_FORMAT_YV12 && (handle->stride % 32))
        return false;

    return exynos5_format_is_supported_by_gscaler(format) &&
            src_w >= min_w &&
            src_h >= min_h &&
            (dest_w % GSC_DST_CROP_W_ALIGNMENT_RGB888) == 0 &&
            handle->stride <= max_w &&
            handle->stride % GSC_W_ALIGNMENT == 0 &&
            src_w < dest_w * max_downscale &&
            dest_w <= src_w * max_upscale &&
            handle->vstride <= max_h &&
            handle->vstride % GSC_H_ALIGNMENT == 0 &&
            src_h < dest_h * max_downscale &&
            dest_h <= src_h * max_upscale &&
            // per 46.2
            (!rot90or270 || layer.sourceCrop.top % 2 == 0) &&
            (!rot90or270 || layer.sourceCrop.left % 2 == 0);
            // per 46.3.1.6
}
#endif

/*
 * A layer can go onto a FIMD window when FIMD can scan it out directly
 * (supported RGB format, aligned, unscaled) or, with HWC_ICS_GSCALER, when
 * the M2M gscaler can convert it first; it must also use a supported
 * blending mode and be wide enough for one DMA burst.
 */
static bool exynos5_supports_overlay(hwc_layer_t &layer, size_t i,
        exynos5_hwc_composer_device_t *pdev)
{
    if (layer.flags & HWC_SKIP_LAYER) {
        ALOGV("\tlayer %u: skipping", i);
        return false;
    }

    private_handle_t *handle = private_handle_t::dynamicCast(layer.handle);
    if (!handle) {
        ALOGV("\tlayer %u: handle is NULL", i);
        return false;
    }
    if (exynos5_requires_gscaler(layer, handle->format)) {
#ifdef HWC_ICS_GSCALER
        if (!exynos5_supports_gscaler(pdev, layer, handle->format)) {
            ALOGV("\tlayer %u: gscaler required but not supported", i);
            return false;
        }
#else
        ALOGV("\tlayer %u: needs the gscaler (not built)", i);
        return false;
#endif
    } else if (!exynos5_format_is_supported(handle->format)) {
        ALOGV("\tlayer %u: pixel format %u not supported", i, handle->format);
        return false;
    }
    if (exynos5_visible_width(layer, handle->format, pdev) <= BURSTLEN_BYTES) {
        ALOGV("\tlayer %u: visible area is too narrow", i);
        return false;
    }
    if (!exynos5_blending_is_supported(layer.blending)) {
        ALOGV("\tlayer %u: blending %d not supported", i, layer.blending);
        return false;
    }
    if (CC_UNLIKELY(exynos5_is_offscreen(layer, pdev))) {
        ALOGW("\tlayer %u: off-screen", i);
        return false;
    }

    return true;
}

static inline bool intersect(const hwc_rect &r1, const hwc_rect &r2)
{
    return !(r1.left > r2.right ||
        r1.right < r2.left ||
        r1.top > r2.bottom ||
        r1.bottom < r2.top);
}

static inline hwc_rect intersection(const hwc_rect &r1, const hwc_rect &r2)
{
    hwc_rect i;
    i.top = max(r1.top, r2.top);
    i.bottom = min(r1.bottom, r2.bottom);
    i.left = max(r1.left, r2.left);
    i.right = min(r1.right, r2.right);
    return i;
}

static size_t get_pixels_required(exynos5_hwc_composer_device_t *pdev,
        hwc_layer_t &layer)
{
    uint32_t w = WIDTH(layer.displayFrame);
    uint32_t h = HEIGHT(layer.displayFrame);

    if (layer.displayFrame.left < 0)
        w -= (-layer.displayFrame.left);
    if (layer.displayFrame.right > pdev->xres)
        w -= layer.displayFrame.right - pdev->xres;
    if (layer.displayFrame.top < 0)
        h -= (-layer.displayFrame.top);
    if (layer.displayFrame.bottom > pdev->yres)
        h -= layer.displayFrame.bottom - pdev->yres;

    return w * h;
}

/*****************************************************************************/

static int exynos5_prepare(hwc_composer_device_t *dev, hwc_layer_list_t *list)
{
    exynos5_hwc_composer_device_t *pdev =
            (exynos5_hwc_composer_device_t *)dev;

    for (size_t i = 0; i < NUM_HW_WINDOWS; i++) {
        pdev->bufs.overlay_map[i] = -1;
        pdev->bufs.gsc_map[i] = false;
    }

    /* NULL/empty list: SurfaceFlinger composes everything with GLES */
    if (!list || !list->numHwLayers) {
        pdev->bufs.fb_window = 0;
        return 0;
    }

    ALOGV("preparing %u layers", list->numHwLayers);

    char value[PROPERTY_VALUE_MAX];
    property_get("debug.hwc.force_gpu", value, "0");
    bool force_fb = pdev->force_gpu || atoi(value);

    bool fb_needed = false;
    size_t first_fb = 0, last_fb = 0;

    // find unsupported overlays
    for (size_t i = 0; i < list->numHwLayers; i++) {
        hwc_layer_t &layer = list->hwLayers[i];

        if (!force_fb && exynos5_supports_overlay(layer, i, pdev)) {
            ALOGV("\tlayer %u: overlay supported", i);
            layer.compositionType = HWC_OVERLAY;
            dump_layer(&layer);
            continue;
        }

        if (!fb_needed) {
            first_fb = i;
            fb_needed = true;
        }
        last_fb = i;
        layer.compositionType = HWC_FRAMEBUFFER;
        dump_layer(&layer);
    }

    /*
     * ICS SurfaceFlinger only clears the framebuffer above an overlay when
     * we set HWC_HINT_CLEAR_FB and the layer is opaque (HWC 1.1 got this
     * for free with the framebuffer target). Overlays below the
     * framebuffer window must therefore be opaque; move the framebuffer
     * down to the first translucent one.
     */
    if (fb_needed) {
        for (size_t i = 0; i < first_fb; i++) {
            if (list->hwLayers[i].blending != HWC_BLENDING_NONE) {
                first_fb = i;
                break;
            }
        }
    }

    first_fb = min(first_fb, (size_t)NUM_HW_WINDOWS - 1);
    // can't composite overlays sandwiched between framebuffers
    if (fb_needed)
        for (size_t i = first_fb; i < last_fb; i++)
            list->hwLayers[i].compositionType = HWC_FRAMEBUFFER;

    // Incrementally try to add our supported layers to hardware windows.
    // If adding a layer would violate a hardware constraint, force it
    // into the framebuffer and try again.  (Revisiting the entire list is
    // necessary because adding a layer to the framebuffer can cause other
    // windows to retroactively violate constraints.)
    bool changed;
    bool gsc_used;
    uint32_t pixel_used[MAX_NUM_FIMD_DMA_CH];
    do {
        android::Vector<hwc_rect> rects[MAX_NUM_FIMD_DMA_CH];
        android::Vector<hwc_rect> overlaps[MAX_NUM_FIMD_DMA_CH];
        size_t dma_ch_idx;
        size_t win_idx = 0;
        size_t windows_left;
        memset(pixel_used, 0, sizeof(pixel_used));
        gsc_used = false;

        if (fb_needed) {
            hwc_rect_t fb_rect;
            fb_rect.top = fb_rect.left = 0;
            fb_rect.right = pdev->xres - 1;
            fb_rect.bottom = pdev->yres - 1;
            dma_ch_idx = FIMD_DMA_CH_IDX[first_fb];
            pixel_used[dma_ch_idx] = pdev->xres * pdev->yres;
            win_idx = (win_idx == first_fb) ? (win_idx + 1) : win_idx;
            windows_left = NUM_HW_WINDOWS - 1;
            rects[dma_ch_idx].push_back(fb_rect);
        } else {
            windows_left = NUM_HW_WINDOWS;
        }

        changed = false;

        for (size_t i = 0; i < list->numHwLayers; i++) {
            hwc_layer_t &layer = list->hwLayers[i];
            if ((layer.flags & HWC_SKIP_LAYER) ||
                    layer.compositionType == HWC_FRAMEBUFFER)
                continue;

            dma_ch_idx = FIMD_DMA_CH_IDX[win_idx];
            size_t pixels_needed = get_pixels_required(pdev, layer);
            bool can_compose = windows_left && (win_idx < NUM_HW_WINDOWS) &&
                    ((pixel_used[dma_ch_idx] + pixels_needed) <=
                     (size_t)pdev->fimd_dma_chan_max_bw[dma_ch_idx]);

            // hwc_rect_t right and bottom values are normally exclusive;
            // the intersection logic is simpler if we make them inclusive
            private_handle_t *handle =
                    private_handle_t::dynamicCast(layer.handle);
            bool gsc_required = exynos5_requires_gscaler(layer, handle->format);
            // a single M2M gscaler is used for the LCD
            if (gsc_required)
                can_compose = can_compose && !gsc_used;

            hwc_rect_t visible_rect = layer.displayFrame;
            visible_rect.right--; visible_rect.bottom--;

            if (can_compose) {
                switch (pdev->fimd_dma_chan_max_overlap_cnt[dma_ch_idx]) {
                case 1: // no layer overlap is allowed
                    for (size_t j = 0; j < rects[dma_ch_idx].size(); j++)
                        if (intersect(visible_rect, rects[dma_ch_idx].itemAt(j)))
                            can_compose = false;
                    break;
                case 2: // up to 2 layers may overlap
                    for (size_t j = 0; j < overlaps[dma_ch_idx].size(); j++)
                        if (intersect(visible_rect, overlaps[dma_ch_idx].itemAt(j)))
                            can_compose = false;
                    break;
                default:
                    break;
                }
            }

            if (!can_compose) {
                layer.compositionType = HWC_FRAMEBUFFER;
                if (!fb_needed) {
                    first_fb = last_fb = i;
                    fb_needed = true;
                } else {
                    first_fb = min(i, first_fb);
                    last_fb = max(i, last_fb);
                }
                changed = true;
                first_fb = min(first_fb, (size_t)NUM_HW_WINDOWS - 1);
                break;
            }

            for (size_t j = 0; j < rects[dma_ch_idx].size(); j++) {
                const hwc_rect_t &other_rect = rects[dma_ch_idx].itemAt(j);
                if (intersect(visible_rect, other_rect))
                    overlaps[dma_ch_idx].push_back(
                            intersection(visible_rect, other_rect));
            }

            rects[dma_ch_idx].push_back(visible_rect);
            pixel_used[dma_ch_idx] += pixels_needed;
            win_idx++;
            win_idx = (win_idx == first_fb) ? (win_idx + 1) : win_idx;
            win_idx = min(win_idx, NUM_HW_WINDOWS - 1);
            windows_left--;
            if (gsc_required)
                gsc_used = true;
        }

        if (changed)
            for (size_t i = first_fb; i < last_fb; i++)
                list->hwLayers[i].compositionType = HWC_FRAMEBUFFER;
    } while (changed);

    unsigned int nextWindow = 0;
    for (size_t i = 0; i < list->numHwLayers; i++) {
        hwc_layer_t &layer = list->hwLayers[i];

        if (fb_needed && i == first_fb) {
            ALOGV("assigning framebuffer to window %u", nextWindow);
            pdev->bufs.fb_window = nextWindow;
            nextWindow++;
            continue;
        }

        layer.hints &= ~HWC_HINT_CLEAR_FB;
        if (layer.compositionType != HWC_FRAMEBUFFER &&
                !(layer.flags & HWC_SKIP_LAYER)) {
            ALOGV("assigning layer %u to window %u", i, nextWindow);
            pdev->bufs.overlay_map[nextWindow] = i;
            private_handle_t *handle =
                    private_handle_t::dynamicCast(layer.handle);
            if (exynos5_requires_gscaler(layer, handle->format)) {
                ALOGV("\tusing gscaler %d", FIMD_GSC_UNIT);
                pdev->bufs.gsc_map[nextWindow] = true;
            }
            nextWindow++;
            /* opaque overlay under the framebuffer window: punch a hole */
            if (fb_needed && i < first_fb)
                layer.hints |= HWC_HINT_CLEAR_FB;
        }
    }

    if (!fb_needed)
        pdev->bufs.fb_window = NO_FB_NEEDED;

#ifdef HWC_ICS_GSCALER
    pdev->gsc_used = gsc_used;
#endif

    return 0;
}

/*****************************************************************************/

static void exynos5_config_handle(private_handle_t *handle,
        hwc_rect_t &sourceCrop, hwc_rect_t &displayFrame,
        int32_t blending, s3c_fb_win_config &cfg,
        exynos5_hwc_composer_device_t *pdev)
{
    uint32_t x, y;
    uint32_t w = WIDTH(displayFrame);
    uint32_t h = HEIGHT(displayFrame);
    uint8_t bpp = exynos5_format_to_bpp(handle->format);
    uint32_t offset = (sourceCrop.top * handle->stride + sourceCrop.left) * bpp / 8;

    if (displayFrame.left < 0) {
        unsigned int crop = -displayFrame.left;
        ALOGV("layer off left side of screen; cropping %u pixels from left edge",
                crop);
        x = 0;
        w -= crop;
        offset += crop * bpp / 8;
    } else {
        x = displayFrame.left;
    }

    if (displayFrame.right > pdev->xres) {
        unsigned int crop = displayFrame.right - pdev->xres;
        ALOGV("layer off right side of screen; cropping %u pixels from right edge",
                crop);
        w -= crop;
    }

    if (displayFrame.top < 0) {
        unsigned int crop = -displayFrame.top;
        ALOGV("layer off top side of screen; cropping %u pixels from top edge",
                crop);
        y = 0;
        h -= crop;
        offset += handle->stride * crop * bpp / 8;
    } else {
        y = displayFrame.top;
    }

    if (displayFrame.bottom > pdev->yres) {
        int crop = displayFrame.bottom - pdev->yres;
        ALOGV("layer off bottom side of screen; cropping %u pixels from bottom edge",
                crop);
        h -= crop;
    }

    cfg.state = cfg.S3C_FB_WIN_STATE_BUFFER;
    cfg.fd = handle->fd;
    cfg.x = x;
    cfg.y = y;
    cfg.w = w;
    cfg.h = h;
    cfg.format = exynos5_format_to_s3c_format(handle->format);
    cfg.offset = offset;
    cfg.stride = handle->stride * bpp / 8;
    cfg.blending = exynos5_blending_to_s3c_blending(blending);
    cfg.fence_fd = -1;
    cfg.plane_alpha = 0xff;
}

/* the GLES-composed framebuffer covers the whole screen */
static void exynos5_config_fb(private_handle_t *handle, s3c_fb_win_config &cfg,
        exynos5_hwc_composer_device_t *pdev, bool bottom)
{
    hwc_rect_t full = { 0, 0, pdev->xres, pdev->yres };
    exynos5_config_handle(handle, full, full,
            bottom ? HWC_BLENDING_NONE : HWC_BLENDING_PREMULT, cfg, pdev);
}

static int exynos5_wait_fence(int fence)
{
    if (fence < 0)
        return 0;
    __s32 timeout = 1000;
    int err = ioctl(fence, SYNC_IOC_WAIT, &timeout);
    if (err < 0)
        ALOGW("waiting for display fence failed: %s", strerror(errno));
    close(fence);
    return err;
}

#ifdef HWC_ICS_GSCALER
static bool exynos5_format_is_ycrcb(int format)
{
    return format == HAL_PIXEL_FORMAT_EXYNOS_YV12;
}

static inline bool gsc_dst_cfg_changed(exynos_gsc_img &c1, exynos_gsc_img &c2)
{
    return c1.x != c2.x ||
            c1.y != c2.y ||
            c1.w != c2.w ||
            c1.h != c2.h ||
            c1.format != c2.format ||
            c1.rot != c2.rot ||
            c1.cacheable != c2.cacheable ||
            c1.drmMode != c2.drmMode ||
            c1.narrowRgb != c2.narrowRgb;
}

static inline bool gsc_src_cfg_changed(exynos_gsc_img &c1, exynos_gsc_img &c2)
{
    return gsc_dst_cfg_changed(c1, c2) ||
            c1.fw != c2.fw ||
            c1.fh != c2.fh;
}

static void exynos5_free_gsc_bufs(exynos5_hwc_composer_device_t *pdev)
{
    exynos5_gsc_data_t &gsc_data = pdev->gsc;
    for (size_t i = 0; i < NUM_GSC_DST_BUFS; i++) {
        if (gsc_data.dst_buf[i]) {
            pdev->alloc_device->free(pdev->alloc_device, gsc_data.dst_buf[i]);
            gsc_data.dst_buf[i] = NULL;
        }
    }
}

static void exynos5_cleanup_gsc_m2m(exynos5_hwc_composer_device_t *pdev)
{
    exynos5_gsc_data_t &gsc_data = pdev->gsc;
    if (!gsc_data.gsc)
        return;

    ALOGV("closing gscaler %d", FIMD_GSC_UNIT);

    exynos_gsc_stop_exclusive(gsc_data.gsc);
    exynos_gsc_destroy(gsc_data.gsc);
    exynos5_free_gsc_bufs(pdev);
    memset(&gsc_data, 0, sizeof(gsc_data));
}

/*
 * Convert one layer into an RGBX buffer the size of its displayFrame.
 * On success *out_fence is the gscaler's destination release fence (to be
 * handed to FIMD as the window's acquire fence). The source buffer is free
 * again when this returns, as the 0.x set() contract requires.
 */
static int exynos5_config_gsc_m2m(hwc_layer_t &layer,
        exynos5_hwc_composer_device_t *pdev, int dst_format,
        hwc_rect_t *sourceCrop, int *out_fence)
{
    exynos5_gsc_data_t *gsc_data = &pdev->gsc;
    alloc_device_t *alloc_device = pdev->alloc_device;
    private_handle_t *src_handle = private_handle_t::dynamicCast(layer.handle);
    buffer_handle_t dst_buf;
    private_handle_t *dst_handle;
    int ret = 0;

    *out_fence = -1;

    exynos_gsc_img src_cfg, dst_cfg;
    memset(&src_cfg, 0, sizeof(src_cfg));
    memset(&dst_cfg, 0, sizeof(dst_cfg));

    src_cfg.x = layer.sourceCrop.left;
    src_cfg.y = layer.sourceCrop.top;
    src_cfg.w = WIDTH(layer.sourceCrop);
    src_cfg.fw = src_handle->stride;
    src_cfg.h = HEIGHT(layer.sourceCrop);
    src_cfg.fh = src_handle->vstride;
    src_cfg.yaddr = src_handle->fd;
    if (exynos5_format_is_ycrcb(src_handle->format)) {
        src_cfg.uaddr = src_handle->fd2;
        src_cfg.vaddr = src_handle->fd1;
    } else {
        src_cfg.uaddr = src_handle->fd1;
        src_cfg.vaddr = src_handle->fd2;
    }
    if (src_handle->format != HAL_PIXEL_FORMAT_EXYNOS_YCrCb_420_SP_FULL)
        src_cfg.format = src_handle->format;
    else
        src_cfg.format = HAL_PIXEL_FORMAT_EXYNOS_YCrCb_420_SP;
    src_cfg.drmMode = 0;
    /* ICS producers finish before queueing: no acquire fences */
    src_cfg.acquireFenceFd = -1;
    src_cfg.releaseFenceFd = -1;
    src_cfg.mem_type = GSC_MEM_DMABUF;

    dst_cfg.x = 0;
    dst_cfg.y = 0;
    dst_cfg.w = WIDTH(layer.displayFrame);
    dst_cfg.h = HEIGHT(layer.displayFrame);
    dst_cfg.rot = layer.transform;
    dst_cfg.drmMode = 0;
    dst_cfg.format = dst_format;
    dst_cfg.mem_type = GSC_MEM_DMABUF;
    if (src_handle->format == HAL_PIXEL_FORMAT_EXYNOS_YCrCb_420_SP_FULL)
        dst_cfg.narrowRgb = 0;
    else
        dst_cfg.narrowRgb = !exynos5_format_is_rgb(src_handle->format);

    ALOGV("source configuration:");
    ALOGV("\tx = %u, y = %u, w = %u, h = %u, fw = %u, fh = %u, format = %u",
            src_cfg.x, src_cfg.y, src_cfg.w, src_cfg.h, src_cfg.fw,
            src_cfg.fh, src_cfg.format);

    bool reconfigure = gsc_src_cfg_changed(src_cfg, gsc_data->src_cfg) ||
            gsc_dst_cfg_changed(dst_cfg, gsc_data->dst_cfg);

    if (reconfigure) {
        int dst_stride;
        int usage = GRALLOC_USAGE_SW_READ_NEVER |
                GRALLOC_USAGE_SW_WRITE_NEVER |
                GRALLOC_USAGE_HW_COMPOSER;

        int w = ALIGN(dst_cfg.w, GSC_DST_W_ALIGNMENT_RGB888);
        int h = ALIGN(dst_cfg.h, GSC_DST_H_ALIGNMENT_RGB888);

        exynos5_free_gsc_bufs(pdev);
        for (size_t i = 0; i < NUM_GSC_DST_BUFS; i++) {
            ret = alloc_device->alloc(alloc_device, w, h,
                    HAL_PIXEL_FORMAT_RGBX_8888, usage, &gsc_data->dst_buf[i],
                    &dst_stride);
            if (ret < 0) {
                ALOGE("failed to allocate destination buffer: %s",
                        strerror(-ret));
                goto err_alloc;
            }
        }

        gsc_data->current_buf = 0;
    }

    dst_buf = gsc_data->dst_buf[gsc_data->current_buf];
    dst_handle = private_handle_t::dynamicCast(dst_buf);

    dst_cfg.fw = dst_handle->stride;
    dst_cfg.fh = dst_handle->vstride;
    dst_cfg.yaddr = dst_handle->fd;
    /* the previous use of this buffer was retired before the last set() returned */
    dst_cfg.acquireFenceFd = -1;
    dst_cfg.releaseFenceFd = -1;

    ALOGV("destination configuration:");
    ALOGV("\tx = %u, y = %u, w = %u, h = %u, fw = %u, fh = %u, format = %u",
            dst_cfg.x, dst_cfg.y, dst_cfg.w, dst_cfg.h, dst_cfg.fw,
            dst_cfg.fh, dst_cfg.format);

    if ((int)dst_cfg.w != WIDTH(layer.displayFrame))
        ALOGV("padding %u x %u output to %u x %u and cropping to {%u,%u,%u,%u}",
                WIDTH(layer.displayFrame), HEIGHT(layer.displayFrame),
                dst_cfg.w, dst_cfg.h, sourceCrop->left, sourceCrop->top,
                sourceCrop->right, sourceCrop->bottom);

    if (gsc_data->gsc) {
        ALOGV("reusing open gscaler %d", FIMD_GSC_UNIT);
    } else {
        ALOGV("opening gscaler %d", FIMD_GSC_UNIT);
        gsc_data->gsc = exynos_gsc_create_exclusive(FIMD_GSC_UNIT,
                GSC_M2M_MODE, GSC_DUMMY, true);
        if (!gsc_data->gsc) {
            ALOGE("failed to create gscaler handle");
            ret = -1;
            goto err_alloc;
        }
    }

    if (reconfigure) {
        ret = exynos_gsc_stop_exclusive(gsc_data->gsc);
        if (ret < 0) {
            ALOGE("failed to stop gscaler %d", FIMD_GSC_UNIT);
            goto err_gsc_config;
        }

        ret = exynos_gsc_config_exclusive(gsc_data->gsc, &src_cfg, &dst_cfg);
        if (ret < 0) {
            ALOGE("failed to configure gscaler %d", FIMD_GSC_UNIT);
            goto err_gsc_config;
        }
    }

    ret = exynos_gsc_run_exclusive(gsc_data->gsc, &src_cfg, &dst_cfg);
    if (ret < 0) {
        ALOGE("failed to run gscaler %d", FIMD_GSC_UNIT);
        goto err_gsc_config;
    }

    gsc_data->src_cfg = src_cfg;
    gsc_data->dst_cfg = dst_cfg;

    /* the source must be free when set() returns */
    exynos5_wait_fence(src_cfg.releaseFenceFd);
    gsc_data->src_cfg.releaseFenceFd = -1;

    *out_fence = dst_cfg.releaseFenceFd;
    gsc_data->dst_cfg.releaseFenceFd = -1;
    return 0;

err_gsc_config:
    exynos_gsc_destroy(gsc_data->gsc);
    gsc_data->gsc = NULL;
err_alloc:
    exynos5_free_gsc_bufs(pdev);
    memset(&gsc_data->src_cfg, 0, sizeof(gsc_data->src_cfg));
    memset(&gsc_data->dst_cfg, 0, sizeof(gsc_data->dst_cfg));
    return ret;
}
#endif

static int exynos5_post_fimd(exynos5_hwc_composer_device_t *pdev,
        hwc_layer_list_t *list)
{
    exynos5_hwc_post_data_t *pdata = &pdev->bufs;
    struct s3c_fb_win_config_data win_data;
    struct s3c_fb_win_config *config = win_data.config;

    memset(&win_data, 0, sizeof(win_data));
    for (size_t i = 0; i < NUM_HW_WINDOWS; i++)
        config[i].fence_fd = -1;

    for (size_t i = 0; i < NUM_HW_WINDOWS; i++) {
        if (i == pdata->fb_window) {
            if (pdev->fb_handle)
                exynos5_config_fb(pdev->fb_handle, config[i], pdev, i == 0);
            else
                ALOGW("framebuffer window %u has no buffer", i);
        } else {
            int layer_idx = pdata->overlay_map[i];
            if (layer_idx != -1 && list) {
                hwc_layer_t &layer = list->hwLayers[layer_idx];
                private_handle_t *handle =
                        private_handle_t::dynamicCast(layer.handle);
#ifdef HWC_ICS_GSCALER
                if (pdata->gsc_map[i]) {
                    hwc_rect_t sourceCrop = { 0, 0,
                            WIDTH(layer.displayFrame), HEIGHT(layer.displayFrame) };
                    int fence;
                    int err = exynos5_config_gsc_m2m(layer, pdev,
                            HAL_PIXEL_FORMAT_RGBX_8888, &sourceCrop, &fence);
                    if (err < 0) {
                        ALOGE("failed to configure gscaler for layer %d",
                                layer_idx);
                        pdata->gsc_map[i] = false;
                        continue;
                    }

                    exynos5_gsc_data_t &gsc = pdev->gsc;
                    private_handle_t *dst_handle = private_handle_t::dynamicCast(
                            gsc.dst_buf[gsc.current_buf]);
                    exynos5_config_handle(dst_handle, sourceCrop,
                            layer.displayFrame, layer.blending, config[i], pdev);
                    config[i].fence_fd = fence;
                    gsc.current_buf = (gsc.current_buf + 1) % NUM_GSC_DST_BUFS;
                } else
#endif
                exynos5_config_handle(handle, layer.sourceCrop,
                        layer.displayFrame, layer.blending, config[i], pdev);
            }
        }

        // the bottom window is blended against the black background
        if (i == 0 && config[i].blending != S3C_FB_BLENDING_NONE)
            config[i].blending = S3C_FB_BLENDING_NONE;

        dump_config(config[i]);
    }

    win_data.fence = -1;
    int ret = ioctl(pdev->fd, S3CFB_WIN_CONFIG, &win_data);
    for (size_t i = 0; i < NUM_HW_WINDOWS; i++)
        if (config[i].fence_fd != -1)
            close(config[i].fence_fd);
    if (ret < 0) {
        ALOGE("ioctl S3CFB_WIN_CONFIG failed: %s", strerror(errno));
        return ret;
    }

    memcpy(pdev->last_config, win_data.config, sizeof(win_data.config));
    pdev->last_fb_window = pdata->fb_window;

#ifdef HWC_ICS_GSCALER
    if (!pdev->gsc_used)
        exynos5_cleanup_gsc_m2m(pdev);
#endif

    /*
     * win_data.fence retires this frame (signals once the next one is
     * latched); the previous frame's fence signals now that this one is,
     * i.e. once the previous frame's buffers are no longer scanned out.
     */
    int prev = pdev->retire_fence;
    pdev->retire_fence = win_data.fence;
    return exynos5_wait_fence(prev);
}

/* called from gralloc's fb_post() while we are inside eglSwapBuffers() */
static void exynos5_fb_posted(void *data, private_handle_t *hnd)
{
    exynos5_hwc_composer_device_t *pdev =
            (exynos5_hwc_composer_device_t *)data;
    pdev->fb_handle = hnd;
}

static void exynos5_queue_fb_callback(exynos5_hwc_composer_device_t *pdev)
{
    private_module_t *m = pdev->gralloc_module;
    if (!m->queue)
        return;

    hwc_callback_queue_t *queue =
            reinterpret_cast<hwc_callback_queue_t *>(m->queue);
    struct hwc_callback_entry entry;
    entry.callback = exynos5_fb_posted;
    entry.data = pdev;

    pthread_mutex_lock(&m->queue_lock);
    queue->push(entry);
    pthread_mutex_unlock(&m->queue_lock);
}

static int exynos5_blank(exynos5_hwc_composer_device_t *pdev, bool blank)
{
    if (pdev->blanked == blank)
        return 0;

    if (blank && pdev->retire_fence >= 0) {
        /* nothing replaces the frame on screen until we unblank */
        close(pdev->retire_fence);
        pdev->retire_fence = -1;
    }

    int err = ioctl(pdev->fd, FBIOBLANK,
            blank ? FB_BLANK_POWERDOWN : FB_BLANK_UNBLANK);
    if (err < 0) {
        if (errno == EBUSY) {
            /* the panel is already in the requested state */
            ALOGI("display already %sblanked", blank ? "" : "un");
        } else {
            ALOGE("%sblank ioctl failed: %s", blank ? "" : "un",
                    strerror(errno));
            return -errno;
        }
    }

    pdev->blanked = blank;
    return 0;
}

static int exynos5_set(hwc_composer_device_t *dev, hwc_display_t dpy,
        hwc_surface_t sur, hwc_layer_list_t *list)
{
    exynos5_hwc_composer_device_t *pdev =
            (exynos5_hwc_composer_device_t *)dev;

    /* dpy, sur and list all NULL: the screen is turning off */
    if (!dpy && !sur && !list) {
#ifdef HWC_ICS_GSCALER
        exynos5_cleanup_gsc_m2m(pdev);
#endif
        return exynos5_blank(pdev, true);
    }

    if (pdev->blanked)
        exynos5_blank(pdev, false);

    if (!list || !list->numHwLayers) {
        /* everything composed by GLES into the framebuffer */
        pdev->bufs.fb_window = 0;
        for (size_t i = 0; i < NUM_HW_WINDOWS; i++) {
            pdev->bufs.overlay_map[i] = -1;
            pdev->bufs.gsc_map[i] = false;
        }
#ifdef HWC_ICS_GSCALER
        pdev->gsc_used = false;
#endif
    }

    /* gralloc's fb_post() hands us the framebuffer during the swap */
    pdev->fb_handle = NULL;
    exynos5_queue_fb_callback(pdev);

    EGLBoolean sucess = eglSwapBuffers((EGLDisplay)dpy, (EGLSurface)sur);
    if (!sucess)
        return HWC_EGL_ERROR;

    if (pdev->bufs.fb_window != NO_FB_NEEDED && !pdev->fb_handle) {
        ALOGE("framebuffer was not posted through gralloc");
        return -EINVAL;
    }

    return exynos5_post_fimd(pdev, list) < 0 ? -EINVAL : 0;
}

static void exynos5_registerProcs(hwc_composer_device_t *dev,
        hwc_procs_t const *procs)
{
    exynos5_hwc_composer_device_t *pdev =
            (exynos5_hwc_composer_device_t *)dev;
    pdev->procs = procs;
}

static void exynos5_dump(hwc_composer_device_t *dev, char *buff, int buff_len)
{
    if (buff_len <= 0)
        return;

    exynos5_hwc_composer_device_t *pdev =
            (exynos5_hwc_composer_device_t *)dev;
    android::String8 result;

    result.appendFormat("  ICS HWC 0.x (exynos5420), blanked=%d\n", pdev->blanked);
    result.appendFormat("  type   |  handle  |  color   | blend | format |   position    |     size\n");
    result.appendFormat("----------+----------|----------+-------+--------+---------------+---------------------\n");

    for (size_t i = 0; i < NUM_HW_WINDOWS; i++) {
        struct s3c_fb_win_config &config = pdev->last_config[i];
        if (config.state == config.S3C_FB_WIN_STATE_DISABLED) {
            result.appendFormat(" %8s | %8s | %8s | %5s | %6s | %13s | %13s",
                    "DISABLED", "-", "-", "-", "-", "-", "-");
        } else {
            if (config.state == config.S3C_FB_WIN_STATE_COLOR)
                result.appendFormat(" %8s | %8s | %8x | %5s | %6s", "COLOR",
                        "-", config.color, "-", "-");
            else
                result.appendFormat(" %8s | %8d | %8s | %5x | %6x",
                        pdev->last_fb_window == i ? "FB" : "OVERLAY",
                        config.fd, "-", config.blending, config.format);

            result.appendFormat(" | [%5d,%5d] | [%5u,%5u]", config.x, config.y,
                    config.w, config.h);
        }
        result.append("\n");
    }

    strlcpy(buff, result.string(), buff_len);
}

/*****************************************************************************/

static int exynos5_close(hw_device_t *device)
{
    exynos5_hwc_composer_device_t *dev =
            (exynos5_hwc_composer_device_t *)device;
#ifdef HWC_ICS_GSCALER
    exynos5_cleanup_gsc_m2m(dev);
#endif
    gralloc_close(dev->alloc_device);
    if (dev->retire_fence >= 0)
        close(dev->retire_fence);
    close(dev->fd);
    free(dev);
    return 0;
}

static int exynos5_open(const struct hw_module_t *module, const char *name,
        struct hw_device_t **device)
{
    int ret;
    struct fb_var_screeninfo info;
    const hw_module_t *gralloc;

    if (strcmp(name, HWC_HARDWARE_COMPOSER))
        return -EINVAL;

    exynos5_hwc_composer_device_t *dev = (exynos5_hwc_composer_device_t *)
            calloc(1, sizeof(exynos5_hwc_composer_device_t));
    if (!dev) {
        ALOGE("failed to allocate hwcomposer device state");
        return -ENOMEM;
    }
    dev->retire_fence = -1;
    /* the panel state is unknown (a previous SurfaceFlinger may have left
     * it powered down): unblank with the first frame */
    dev->blanked = true;

    ret = hw_get_module(GRALLOC_HARDWARE_MODULE_ID, &gralloc);
    if (ret) {
        ALOGE("failed to get gralloc hw module");
        ret = -EINVAL;
        goto err_get_module;
    }
    dev->gralloc_module = (private_module_t *)gralloc;

    ret = gralloc_open(gralloc, &dev->alloc_device);
    if (ret) {
        ALOGE("failed to open gralloc alloc device");
        goto err_get_module;
    }

    dev->fd = open("/dev/graphics/fb0", O_RDWR);
    if (dev->fd < 0) {
        ALOGE("failed to open framebuffer");
        ret = dev->fd;
        goto err_open_fb;
    }

    if (ioctl(dev->fd, FBIOGET_VSCREENINFO, &info) == -1) {
        ALOGE("FBIOGET_VSCREENINFO ioctl failed: %s", strerror(errno));
        ret = -errno;
        goto err_ioctl;
    }

    dev->xres = info.xres;
    dev->yres = info.yres;

    for (size_t i = 0; i < MAX_NUM_FIMD_DMA_CH; i++) {
        dev->fimd_dma_chan_max_bw[i] = 2560 * 1600;
        dev->fimd_dma_chan_max_overlap_cnt[i] = 1;
    }

    dev->base.common.tag = HARDWARE_DEVICE_TAG;
    dev->base.common.version = 0;
    dev->base.common.module = const_cast<hw_module_t *>(module);
    dev->base.common.close = exynos5_close;

    dev->base.prepare = exynos5_prepare;
    dev->base.set = exynos5_set;
    dev->base.registerProcs = exynos5_registerProcs;
    dev->base.dump = exynos5_dump;

    *device = &dev->base.common;

    ALOGI("ICS hwcomposer for exynos5420 opened, %dx%d", dev->xres, dev->yres);
    return 0;

err_ioctl:
    close(dev->fd);
err_open_fb:
    gralloc_close(dev->alloc_device);
err_get_module:
    free(dev);
    return ret;
}

static struct hw_module_methods_t exynos5_hwc_module_methods = {
    open: exynos5_open,
};

hwc_module_t HAL_MODULE_INFO_SYM = {
    common: {
        tag: HARDWARE_MODULE_TAG,
        version_major: 1,
        version_minor: 0,
        id: HWC_HARDWARE_MODULE_ID,
        name: "Samsung exynos5420 ICS hwcomposer module",
        author: "Google / ICS downport",
        methods: &exynos5_hwc_module_methods,
    }
};
