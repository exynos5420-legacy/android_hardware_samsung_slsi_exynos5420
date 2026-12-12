/*
 * Copyright (C) 2013 The Android Open Source Project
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

#include <sys/mman.h>

#include <dlfcn.h>

#include <cutils/ashmem.h>
#include <cutils/log.h>

#include <hardware/hardware.h>
#include <hardware/gralloc.h>

#include <fcntl.h>
#include <errno.h>
#include <sys/ioctl.h>
#include <string.h>
#include <stdlib.h>

#include <utils/Vector.h>

#include <cutils/log.h>
#include <cutils/atomic.h>

#if HAVE_ANDROID_OS
#include <linux/fb.h>
#endif

#include "gralloc_priv.h"
#include "gr.h"

/*****************************************************************************/

// numbers of buffers for page flipping
#define NUM_BUFFERS 2

#include "s3c-fb.h"

#ifndef SYNC_IOC_WAIT
#include <linux/types.h>
#define SYNC_IOC_WAIT _IOW('>', 0, __s32)
#endif

/*
 * GB has no hwcomposer: post the GLES-composed buffer to the DECON
 * ourselves, as the only (bottom, opaque) window. S3CFB_WIN_CONFIG takes the
 * buffer's ION fd and returns a retire fence for that frame, which signals
 * once the next frame is latched; waiting for the previous frame's fence
 * after posting means its buffer is off screen (and paces us to vsync).
 */
struct fb_context_t {
    framebuffer_device_t  device;
    int                   retire_fence;
};

static int fb_setSwapInterval(struct framebuffer_device_t* dev,
                              int interval)
{
    if (interval < dev->minSwapInterval || interval > dev->maxSwapInterval)
        return -EINVAL;
    return 0;
}

static int s3c_format(int format)
{
    switch (format) {
    case HAL_PIXEL_FORMAT_RGBA_8888: return S3C_FB_PIXEL_FORMAT_RGBA_8888;
    case HAL_PIXEL_FORMAT_RGBX_8888: return S3C_FB_PIXEL_FORMAT_RGBX_8888;
    case HAL_PIXEL_FORMAT_RGB_565:   return S3C_FB_PIXEL_FORMAT_RGB_565;
    case HAL_PIXEL_FORMAT_BGRA_8888: return S3C_FB_PIXEL_FORMAT_BGRA_8888;
    default:                         return -1;
    }
}

static int s3c_bpp(int format)
{
    return format == HAL_PIXEL_FORMAT_RGB_565 ? 2 : 4;
}

static void wait_fence(int fence)
{
    if (fence < 0)
        return;
    __s32 timeout = 1000;
    if (ioctl(fence, SYNC_IOC_WAIT, &timeout) < 0)
        ALOGW("waiting for the display retire fence failed: %s", strerror(errno));
    close(fence);
}

static int fb_post(struct framebuffer_device_t* dev, buffer_handle_t buffer)
{
    if (private_handle_t::validate(buffer) < 0)
        return -EINVAL;

    fb_context_t* ctx = (fb_context_t*)dev;
    private_handle_t const* hnd = reinterpret_cast<private_handle_t const*>(buffer);
    private_module_t* m = reinterpret_cast<private_module_t*>(dev->common.module);

    int fmt = s3c_format(hnd->format);
    if (fmt < 0) {
        ALOGE("fb_post: unsupported buffer format %d", hnd->format);
        return -EINVAL;
    }

    struct s3c_fb_win_config_data win_data;
    memset(&win_data, 0, sizeof(win_data));
    for (int i = 0; i < S3C_FB_MAX_WIN; i++)
        win_data.config[i].fence_fd = -1;

    struct s3c_fb_win_config &cfg = win_data.config[0];
    cfg.state = cfg.S3C_FB_WIN_STATE_BUFFER;
    cfg.fd = hnd->fd;
    cfg.x = 0;
    cfg.y = 0;
    cfg.w = m->xres;
    cfg.h = m->yres;
    cfg.format = (enum s3c_fb_pixel_format)fmt;
    cfg.offset = 0;
    cfg.stride = hnd->stride * s3c_bpp(hnd->format);
    cfg.blending = S3C_FB_BLENDING_NONE;
    cfg.fence_fd = -1;
    cfg.plane_alpha = 0xff;
    win_data.fence = -1;

    if (ioctl(m->framebuffer->fd, S3CFB_WIN_CONFIG, &win_data) < 0) {
        ALOGE("S3CFB_WIN_CONFIG failed: %s", strerror(errno));
        return -errno;
    }

    int prev = ctx->retire_fence;
    ctx->retire_fence = win_data.fence;
    wait_fence(prev);
    return 0;
}

static int fb_close(struct hw_device_t *dev)
{
    fb_context_t* ctx = (fb_context_t*)dev;
    if (ctx) {
        if (ctx->retire_fence >= 0)
            close(ctx->retire_fence);
        free(ctx);
    }
    return 0;
}

int init_fb(struct private_module_t* module)
{
    char const * const device_template[] = {
        "/dev/graphics/fb%u",
        "/dev/fb%u",
        NULL
    };

    int fd = -1;
    int i = 0;
    char name[64];

    fd = open("/dev/graphics/fb0", O_RDWR);
    if (fd < 0) {
        ALOGE("/dev/graphics/fb0 Open fail");
        return -errno;
    }

    struct fb_fix_screeninfo finfo;
    if (ioctl(fd, FBIOGET_FSCREENINFO, &finfo) == -1) {
        ALOGE("Fail to get FB Screen Info");
        return -errno;
    }

    struct fb_var_screeninfo info;
    if (ioctl(fd, FBIOGET_VSCREENINFO, &info) == -1) {
        ALOGE("First, Fail to get FB VScreen Info");
        return -errno;
    }

    int refreshRate = 1000000000000000LLU /
        (
         uint64_t( info.upper_margin + info.lower_margin + info.yres )
         * ( info.left_margin  + info.right_margin + info.xres )
         * info.pixclock
        );

    if (refreshRate == 0)
        refreshRate = 60*1000;  /* 60 Hz */

    float xdpi = (info.xres * 25.4f) / info.width;
    float ydpi = (info.yres * 25.4f) / info.height;
    float fps  = refreshRate / 1000.0f;

    ALOGI("using (id=%s)\n"
          "xres         = %d px\n"
          "yres         = %d px\n"
          "width        = %d mm (%f dpi)\n"
          "height       = %d mm (%f dpi)\n"
          "refresh rate = %.2f Hz\n",
          finfo.id, info.xres, info.yres, info.width,  xdpi, info.height, ydpi,
          fps);

    module->xres = info.xres;
    module->yres = info.yres;
    module->line_length = info.xres;
    module->xdpi = xdpi;
    module->ydpi = ydpi;
    module->fps = fps;
    module->info = info;
    module->finfo = finfo;

    size_t fbSize = roundUpToPageSize(finfo.line_length * info.yres_virtual);
    module->framebuffer = new private_handle_t(dup(fd), fbSize, 0);

    void* vaddr = mmap(0, fbSize, PROT_READ|PROT_WRITE, MAP_SHARED, fd, 0);
    if (vaddr == MAP_FAILED) {
        ALOGE("Error mapping the framebuffer (%s)", strerror(errno));
        return -errno;
    }
    module->framebuffer->base = vaddr;
    memset(vaddr, 0, fbSize);

    return 0;
}

int fb_device_open(hw_module_t const* module, const char* name,
                   hw_device_t** device)
{
    int status = -EINVAL;
#ifdef GRALLOC_16_BITS
    int bits_per_pixel = 16;
    int format = HAL_PIXEL_FORMAT_RGB_565;
#else
    int bits_per_pixel = 32;
    int format = HAL_PIXEL_FORMAT_RGBA_8888;
#endif

    alloc_device_t* gralloc_device;
    status = gralloc_open(module, &gralloc_device);
    if (status < 0) {
        ALOGE("Fail to Open gralloc device");
        return status;
    }

    fb_context_t *ctx = (fb_context_t *)malloc(sizeof(fb_context_t));
    framebuffer_device_t *dev = &ctx->device;
    if (ctx == NULL) {
        ALOGE("Failed to allocate memory for dev");
        gralloc_close(gralloc_device);
        return status;
    }

    private_module_t* m = (private_module_t*)module;
    status = init_fb(m);
    if (status < 0) {
        ALOGE("Fail to init framebuffer");
        free(ctx);
        gralloc_close(gralloc_device);
        return status;
    }

    /* initialize our state here */
    memset(ctx, 0, sizeof(*ctx));
    ctx->retire_fence = -1;

    /* initialize the procs */
    dev->common.tag = HARDWARE_DEVICE_TAG;
    dev->common.version = 0;
    dev->common.module = const_cast<hw_module_t*>(module);
    dev->common.close = fb_close;
    dev->setSwapInterval = fb_setSwapInterval;
    dev->post = fb_post;
    dev->setUpdateRect = 0;
    dev->compositionComplete = 0;

    int stride = m->line_length / (bits_per_pixel >> 3);
    const_cast<uint32_t&>(dev->flags) = 0;
    const_cast<uint32_t&>(dev->width) = m->xres;
    const_cast<uint32_t&>(dev->height) = m->yres;
    const_cast<int&>(dev->stride) = stride;
    const_cast<int&>(dev->format) = format;
    const_cast<float&>(dev->xdpi) = m->xdpi;
    const_cast<float&>(dev->ydpi) = m->ydpi;
    const_cast<float&>(dev->fps) = m->fps;
    const_cast<int&>(dev->minSwapInterval) = 1;
    const_cast<int&>(dev->maxSwapInterval) = 1;
    *device = &dev->common;
    status = 0;

    return status;
}
