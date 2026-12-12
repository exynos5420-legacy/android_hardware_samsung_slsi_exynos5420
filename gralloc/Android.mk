# Exynos5420 gralloc (ION; the buffer layout the KitKat Mali blob expects),
# ported to GB: fb_post posts straight to the DECON (S3CFB_WIN_CONFIG), as GB
# has no hwcomposer.
LOCAL_PATH := $(call my-dir)

include $(CLEAR_VARS)

LOCAL_MODULE_PATH := $(TARGET_OUT_SHARED_LIBRARIES)/hw
LOCAL_SHARED_LIBRARIES := liblog libcutils libion libutils

LOCAL_C_INCLUDES := \
	$(LOCAL_PATH)/../include \
	hardware/samsung_slsi/exynos5420/libion/include \
	hardware/samsung_slsi/exynos/include \
	hardware/samsung_slsi/exynos5-insignal/include \
	$(TARGET_OUT_INTERMEDIATES)/KERNEL_OBJ/usr/include
LOCAL_ADDITIONAL_DEPENDENCIES := $(TARGET_OUT_INTERMEDIATES)/KERNEL_OBJ/usr

LOCAL_SRC_FILES := 	\
	gralloc.cpp 	\
	framebuffer.cpp \
	mapper.cpp

LOCAL_MODULE := gralloc.exynos5
LOCAL_CFLAGS := -DLOG_TAG=\"gralloc\"
LOCAL_CFLAGS += -include $(LOCAL_PATH)/gralloc_gb_compat.h
LOCAL_CFLAGS += -include device/samsung/chagalllte/include/ril_log_compat.h
LOCAL_MODULE_TAGS := optional
LOCAL_PRELINK_MODULE := false

include $(BUILD_SHARED_LIBRARY)
