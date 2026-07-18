/* SPDX-License-Identifier: ((GPL-2.0-only WITH Linux-syscall-note) OR BSD-3-Clause) */
/*
 * linux/lin/netlink.h
 *
 * Definitions for the LIN netlink interface
 *
 * Author: Kyle Bader <kyle.bader94@gmail.com>
 * Copyright (c) 2026 Kyle Bader
 * 
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the version 2 of the GNU General Public License
 * as published by the Free Software Foundation
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
 * GNU General Public License for more details.
 */

#ifndef _UAPI_LIN_NETLINK_H
#define _UAPI_LIN_NETLINK_H

#include <linux/types.h>

#define LIN_CAP_WAKEUP		0x01	/* bus wakeup and sleep capability */
#define LIN_CAP_PUB_SLAVE	0x02	/* slave is capable of responding */

/*
 * Per-LIN-link attributes carried inside IFLA_INFO_DATA on RTM_*LINK.
 */
enum {
	IFLA_LIN_UNSPEC,
	IFLA_LIN_CAPS,		/* __u32 */
	IFLA_LIN_BITRATE,	/* __u32 */
	IFLA_LIN_FORCE_PUB_SLAVE, /* __u8 (boolean) */
	__IFLA_LIN_MAX,
};

#define IFLA_LIN_MAX (__IFLA_LIN_MAX - 1)

#endif /* !_UAPI_LIN_NETLINK_H */
