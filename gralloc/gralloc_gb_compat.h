/*
 * Gingerbread compat for the Exynos5420 gralloc (chagalllte GB port): usage
 * bits newer than GB's <hardware/gralloc.h> (KitKat values).
 */
#ifndef GRALLOC_GB_COMPAT_H
#define GRALLOC_GB_COMPAT_H

#define GRALLOC_USAGE_HW_COMPOSER           0x00000800
#define GRALLOC_USAGE_PROTECTED             0x00004000
#define GRALLOC_USAGE_HW_VIDEO_ENCODER      0x00010000
#define GRALLOC_USAGE_HW_CAMERA_WRITE       0x00020000
#define GRALLOC_USAGE_HW_CAMERA_READ        0x00040000
#define GRALLOC_USAGE_HW_CAMERA_ZSL         0x00060000
#define GRALLOC_USAGE_PRIVATE_NONSECURE     0x02000000

/* pixel formats newer than GB's <hardware/hardware.h> */
#define HAL_PIXEL_FORMAT_RAW_SENSOR             0x20
#define HAL_PIXEL_FORMAT_BLOB                   0x21
#define HAL_PIXEL_FORMAT_IMPLEMENTATION_DEFINED 0x22

#endif
