#
# Copyright (c) 2012 Samsung Electronics Co., Ltd.
#		http://www.samsung.com
#
# Licensed under GPLv2
#

scaler-objs := scaler-core.o scaler-regs.o scaler-debug.o
ifneq ($(CONFIG_MEDIA_M2M1SHOT),y)
scaler-objs += ../../../m2m1shot.o ../../../m2m1shot-helper.o
endif
obj-$(CONFIG_VIDEO_EXYNOS_SCALER)	+= scaler.o
