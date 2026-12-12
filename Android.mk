# chagalllte GB port. The GB build stops at the first Android.mk of a
# directory, so this one picks the modules to build (as with the CM9 port).
ifeq ($(TARGET_DEVICE),chagalllte)
EXYNOS5420_PATH := $(call my-dir)
include $(EXYNOS5420_PATH)/libhwjpeg/Android.mk
# KitKat libion (GB has none) and a shared libpower for the KitKat blobs
include $(EXYNOS5420_PATH)/libion/Android.mk
include $(EXYNOS5420_PATH)/libpower/Android.mk
# gralloc + KitKat Mali GLES (GPU)
include $(EXYNOS5420_PATH)/gralloc/Android.mk
# MobiCore t-base daemon + client (fingerprint trustlets)
include $(EXYNOS5420_PATH)/mobicore/Android.mk
endif
