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
 *    with fence_fd = -1 and set() waits on the S3CFB_WIN_CONFIG retire
 *    fence, so every buffer of the previous frame is free when set()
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
    size_t  fb_window;
};

struct exynos5_hwc_composer_device_t {
    hwc_composer_device_t   base;

    int                     fd;
    exynos5_hwc_post_data_t bufs;

    private_module_t        *gralloc_module;
    hwc_procs_t const       *procs;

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
    int bpp = exynos5_format_to_bpp(format);
    int left = max(layer.displayFrame.left, 0);
    int right = min(layer.displayFrame.right, pdev->xres);

    return (right - left) * bpp / 8;
}

/*
 * A layer can go straight onto a FIMD window when FIMD can scan it out
 * unmodified: supported RGB format, no scaling or rotation (those need the
 * gscaler), supported blending and wide enough for one DMA burst.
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
    if (!exynos5_format_is_supported(handle->format)) {
        ALOGV("\tlayer %u: pixel format %u not supported", i, handle->format);
        return false;
    }
    if (is_scaled(layer) || is_transformed(layer)) {
        ALOGV("\tlayer %u: needs the gscaler (not available yet)", i);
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

    for (size_t i = 0; i < NUM_HW_WINDOWS; i++)
        pdev->bufs.overlay_map[i] = -1;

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
    uint32_t pixel_used[MAX_NUM_FIMD_DMA_CH];
    do {
        android::Vector<hwc_rect> rects[MAX_NUM_FIMD_DMA_CH];
        android::Vector<hwc_rect> overlaps[MAX_NUM_FIMD_DMA_CH];
        size_t dma_ch_idx;
        size_t win_idx = 0;
        size_t windows_left;
        memset(pixel_used, 0, sizeof(pixel_used));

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
            nextWindow++;
            /* opaque overlay under the framebuffer window: punch a hole */
            if (fb_needed && i < first_fb)
                layer.hints |= HWC_HINT_CLEAR_FB;
        }
    }

    if (!fb_needed)
        pdev->bufs.fb_window = NO_FB_NEEDED;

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
    if (ret < 0) {
        ALOGE("ioctl S3CFB_WIN_CONFIG failed: %s", strerror(errno));
        return ret;
    }

    memcpy(pdev->last_config, win_data.config, sizeof(win_data.config));
    pdev->last_fb_window = pdata->fb_window;

    /*
     * The retire fence signals once this configuration is latched, i.e.
     * the previous frame's buffers are no longer scanned out.
     */
    return exynos5_wait_fence(win_data.fence);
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

    int err = ioctl(pdev->fd, FBIOBLANK,
            blank ? FB_BLANK_POWERDOWN : FB_BLANK_UNBLANK);
    if (err < 0) {
        if (errno == EBUSY)
            ALOGI("%sblank ioctl failed (display already %sblanked)",
                    blank ? "" : "un", blank ? "" : "un");
        else
            ALOGE("%sblank ioctl failed: %s", blank ? "" : "un",
                    strerror(errno));
        return -errno;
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
    if (!dpy && !sur && !list)
        return exynos5_blank(pdev, true);

    if (pdev->blanked)
        exynos5_blank(pdev, false);

    if (!list || !list->numHwLayers) {
        /* everything composed by GLES into the framebuffer */
        pdev->bufs.fb_window = 0;
        for (size_t i = 0; i < NUM_HW_WINDOWS; i++)
            pdev->bufs.overlay_map[i] = -1;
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

    ret = hw_get_module(GRALLOC_HARDWARE_MODULE_ID, &gralloc);
    if (ret) {
        ALOGE("failed to get gralloc hw module");
        ret = -EINVAL;
        goto err_get_module;
    }
    dev->gralloc_module = (private_module_t *)gralloc;

    dev->fd = open("/dev/graphics/fb0", O_RDWR);
    if (dev->fd < 0) {
        ALOGE("failed to open framebuffer");
        ret = dev->fd;
        goto err_get_module;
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
