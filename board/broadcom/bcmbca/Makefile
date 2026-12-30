# SPDX-License-Identifier: GPL-2.0+
#
# (C) Copyright 2022 Broadcom Ltd

obj-y	+= board.o

ifdef CONFIG_BCM6856
obj-y			+= lowlevel_init.o
obj-y			+= bcm685xx_boot.o
obj-$(CONFIG_CMD_HTTPD)	+= bcm685xx_httpd.o
endif
