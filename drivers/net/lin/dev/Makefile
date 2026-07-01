# SPDX-License-Identifier: GPL-2.0

obj-$(CONFIG_LIN_DEV)		+= lin-dev.o

lin-dev-y			:= skb.o dev.o netlink.o resp.o sched.o
lin-dev-$(CONFIG_LIN_UART)	+= uart.o kthread.o
