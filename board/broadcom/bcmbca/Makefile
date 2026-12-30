# SPDX-License-Identifier: GPL-2.0+
#
# (C) Copyright 2022 Broadcom Ltd

obj-y	+= board.o

ifdef CONFIG_BCM685XX_BOARD_BCM6856_FLD
obj-y			+= lowlevel_init.o
obj-y			+= bcm685xx_boot.o
obj-$(CONFIG_CMD_HTTPD)	+= bcm685xx_httpd.o bcm685xx_stock_restore.o
endif

ifdef CONFIG_BCM685XX_BOARD_SONY_G3000T
obj-y			+= lowlevel_init.o
obj-y			+= sony_g3000t_boot.o
obj-$(CONFIG_CMD_HTTPD)	+= sony_g3000t_httpd.o bcm685xx_stock_restore.o
endif
