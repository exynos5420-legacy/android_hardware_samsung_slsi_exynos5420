# shared libpower (GB only builds the static one); KitKat libexynoscamera
LOCAL_PATH := hardware/libhardware_legacy
include $(CLEAR_VARS)
LOCAL_MODULE := libpower
LOCAL_MODULE_TAGS := optional
LOCAL_SRC_FILES := power/power.c ../../hardware/samsung_slsi/exynos5420/libpower/dvfs.c
LOCAL_SHARED_LIBRARIES := libcutils
LOCAL_PRELINK_MODULE := false
# chagalllte GB compat: ALOG/RLOG names, no prelink map entries
LOCAL_CFLAGS += -include device/samsung/chagalllte/include/ril_log_compat.h
LOCAL_PRELINK_MODULE := false
include $(BUILD_SHARED_LIBRARY)
