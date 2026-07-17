/* SPDX-License-Identifier: (GPL-2.0 OR BSD-3-Clause) */
/*
 * linux/lin/bus.h
 *
 * LIN core bus state API (net/lin/bus.c):
 * master-role claim, the frame publisher registry,
 * schedule management, frame description management, bus operations
 * (one-shot header emission and wakeup).
 * Consumed by LIN protocols (i.e. LIN_RAW protocol) via setsockopt.
 * Forwards valid ops to the driver via struct lin_dev_ops.
 *
 * Kernel-doc for every function lives at its definition in net/lin/bus.c.
 *
 * Author: Kyle Bader <kyle.bader94@gmail.com>
 * Copyright (c) 2026 Kyle Bader
 */

#ifndef _LIN_BUS_H
#define _LIN_BUS_H

#include <linux/types.h>
#include <uapi/linux/lin/bus.h>

struct net_device;
struct sock;
struct lin_frame_desc;

/* Master role (exclusive per interface). */
int  lin_master_claim(struct net_device *dev, struct sock *sk);
int  lin_master_release(struct net_device *dev, struct sock *sk);

/* Slave role */
void lin_slave_release(struct net_device *dev, struct sock *sk);

/* Publisher registry (exclusive per frame ID). */
int  lin_publisher_set(struct net_device *dev, struct sock *sk,
		       u8 lin_id, const u8 *data, u8 len, bool enh);
int  lin_publisher_clear(struct net_device *dev, struct sock *sk,
			 u8 lin_id);

/* Schedule management */
int  lin_schedule_load(struct net_device *dev, struct sock *sk,
		       const struct lin_schedule *schedule, size_t buf_size);
int  lin_schedule_delete(struct net_device *dev, struct sock *sk,
			 u8 sched_id);
int  lin_schedule_activate(struct net_device *dev, struct sock *sk,
			   u8 sched_id);
int  lin_schedule_stop(struct net_device *dev, struct sock *sk);

/* Bus emissions */
int  lin_header_send(struct net_device *dev, struct sock *sk,
		     u8 lin_id, const u8 *data, u8 len, bool enh);
int  lin_wakeup_send(struct net_device *dev);

/* Lock-free frame description reads for the driver RX path. */
bool lin_desc_get(struct net_device *dev, u8 id,
		  struct lin_frame_desc *out);
unsigned int lin_desc_associated_frames(struct net_device *dev, u8 trigger,
					u8 *ids, unsigned int max);

#endif /* !_LIN_BUS_H */
