# =============================================================================
#
# MobiCore (Trustonic t-base-200) userspace for the chagalllte GB and ICS ports:
# daemon, client library and registry only. The provisioning agent (rootpa)
# needs curl and a newer framework and is left out.
#
# =============================================================================
MOBICORE_PROJECT_PATH := $(call my-dir)

LOG_WRAPPER := $(MOBICORE_PROJECT_PATH)/common/LogWrapper
COMP_PATH_MobiCore := $(MOBICORE_PROJECT_PATH)/common/MobiCore
COMP_PATH_MobiCoreDriverMod := $(MOBICORE_PROJECT_PATH)/include

GLOBAL_INCLUDES := bionic \
	external/stlport/stlport \
	$(COMP_PATH_MobiCore)/inc \
	$(COMP_PATH_MobiCoreDriverMod)/Public \
	$(COMP_PATH_MobiCore)/inc/TlCm

GLOBAL_LIBRARIES := libstlport

include $(MOBICORE_PROJECT_PATH)/daemon/Android.mk
