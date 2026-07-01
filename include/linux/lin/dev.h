/* SPDX-License-Identifier: (GPL-2.0 OR BSD-3-Clause) */
/*
 * linux/lin/dev.h
 *
 * Definitions for LIN network device registration and driver interface.
 *
 * Author: Kyle Bader <kyle.bader94@gmail.com>
 * Copyright (c) 2026 Kyle Bader
 */

#ifndef _LIN_DEV_H
#define _LIN_DEV_H

#include <linux/bitmap.h>
#include <linux/lin.h>
#include <linux/lin/skb.h>
#include <linux/list.h>
#include <linux/mutex.h>
#include <linux/netdevice.h>
#include <linux/types.h>
#include <net/netlink.h>
#include <uapi/linux/lin/netlink.h>

#define LIN_PRIV_OFFSET(sizeof_priv)	ALIGN(sizeof_priv, NETDEV_ALIGN)
#define LIN_PRIV_SIZE(sizeof_priv)	(LIN_PRIV_OFFSET(sizeof_priv) + \
					 sizeof(struct lin_dev))

/* 4s bus inactivity sleep transition */
#define LIN_BUS_IDLE_SLEEP_MS	4000

/* Wakeup sequence shape per LIN 2.1: a cluster of up to three pulses
 * with a 150 to 250 ms gap, then a 1.5 s pause before the next
 * cluster. Engine agnostic spec numbers, shared by the UART engine
 * and mcppks.
 */
/* LIN 2.x frame time budget, T_Frame_Maximum = 1.4 times the nominal
 * LIN_FRAME_BITS() wire time, in millisecond and microsecond forms.
 * Ceil rounded so a budget is never understated, and u32 safe, the
 * largest frame is 124 bits and 124 * 1400000 fits comfortably.
 */
#define LIN_FRAME_TMAX_MS(dlc, bitrate) \
	DIV_ROUND_UP(LIN_FRAME_BITS(dlc) * 1400U, (bitrate))
#define LIN_FRAME_TMAX_US(dlc, bitrate) \
	DIV_ROUND_UP(LIN_FRAME_BITS(dlc) * 1400000U, (bitrate))

#define LIN_WAKE_PULSES_PER_CLUSTER	3
#define LIN_WAKE_INTRA_GAP_NS	(200ULL * NSEC_PER_MSEC) /* within cluster */
#define LIN_WAKE_INTER_GAP_NS	(1500ULL * NSEC_PER_MSEC) /* between clusters */

struct lin_dev;
struct lin_frame;
struct lin_schedule;
struct sk_buff;
struct sock;

enum lin_sleep_state {
	LIN_BUS_AWAKE = 0,
	LIN_BUS_SLEEP,
};

/* returns the classic checksum (LIN 1.x) for the data bytes */
static inline u8 lin_classic_checksum(const u8 *data, u8 len)
{
	unsigned int sum = 0;
	u8 i;

	for (i = 0; i < len; i++) {
		sum += data[i];
		if (sum > 0xff)
			sum -= 0xff;
	}
	return (u8)~sum;
}

/* returns the enhanced checksum (LIN 2.x) for the data bytes and pid*/
static inline u8 lin_enhanced_checksum(u8 pid, const u8 *data, u8 len)
{
	unsigned int sum = pid;
	u8 i;

	for (i = 0; i < len; i++) {
		sum += data[i];
		if (sum > 0xff)
			sum -= 0xff;
	}
	return (u8)~sum;
}

/* returns a valid pid from a 6 bit frame ID */
static inline u8 lin_pid(u8 id)
{
	id &= LIN_ID_MASK;
	return id |
	       (((id ^ (id >> 1) ^ (id >> 2) ^ (id >> 4)) & 1) << 6) |
	       ((~((id >> 1) ^ (id >> 3) ^ (id >> 4) ^ (id >> 5)) & 1) << 7);
}

enum lin_frame_type {
	LIN_FRAME_TYPE_NONE = 0,	/* no description entry for this ID */
	LIN_FRAME_TYPE_UNCOND,		/* unconditional frame */
	LIN_FRAME_TYPE_SPORADIC,	/* sporadic slot member */
	LIN_FRAME_TYPE_EVENT_HEADER,	/* event triggered poll header */
};

enum lin_owner_flags {
	LIN_OWNER_MASTER		= BIT(0),
	LIN_OWNER_PUBLISHER		= BIT(1),
};

/**
 * struct lin_dev_ops - LIN driver interface
 * @master_start:   enter master mode. Runs before the core publishes
 *                  the claim, so arm anything the role needs here.
 * @master_stop:    leave master mode. Terminate any pending master
 *                  activity. Called once on master release.
 * @set_response:   upsert the response bytes for @lin_id.
 *                  also marks a response dirty. On return the
 *                  driver's own table holds the new bytes, hardware
 *                  that caches responses may still be installing
 *                  them, so a header arriving in that instant is
 *                  answered from the previous response.
 * @clear_response: remove the response entry for @lin_id. The entry
 *                  must be gone from the driver's own table on
 *                  return, hardware that caches responses may still
 *                  be reconciling.
 * @schedule_load:  install or replace schedule @schedule->sched_id in the
 *                  driver's table. The core has already validated
 *                  structure and slot timing, a driver never sees a
 *                  slot shorter than its frame's LIN time budget.
 * @schedule_delete:   remove schedule @sched_id from the driver.
 * @schedule_activate: begin executing schedule @sched_id. BLOCK until the
 *                     next slot boundary, when the schedule becomes
 *                     active. Bounded wait, -ETIMEDOUT on expiry.
 * @schedule_stop:  end active schedule execution. An already started slot may
 *                  continue to completion.
 * @header_send:    transmit a single header and payload.
 *                  BLOCK until the full frame slot has completed.
 *                  Bounded wait, -ETIMEDOUT on expiry.
 * @wakeup_send:    queue a bus wakeup pulse cluster and return.
 * @set_bitrate:    program the bus bit rate in bits per second
 *                  return -EINVAL for rates the hardware cannot program
 *                  and NULL when the rate is fixed.
 *
 * All ops run under the interface's policy_lock and may sleep, but
 * must bound every wait themselves. The master/slave release paths
 * invoke ops with rtnl_lock held (socket close, bind, and netdev
 * teardown), so an unbounded op stalls rtnl_lock globally.
 */
struct lin_dev_ops {
	int (*master_start)(struct lin_dev *ld);
	int (*master_stop)(struct lin_dev *ld);

	int (*set_response)(struct lin_dev *ld, u8 lin_id,
			    const u8 *data, u8 len, bool enhanced_checksum);
	int (*clear_response)(struct lin_dev *ld, u8 lin_id);

	int (*schedule_load)(struct lin_dev *ld,
			     const struct lin_schedule *schedule);
	int (*schedule_delete)(struct lin_dev *ld, u8 sched_id);
	int (*schedule_activate)(struct lin_dev *ld, u8 sched_id);
	int (*schedule_stop)(struct lin_dev *ld);

	int (*header_send)(struct lin_dev *ld, u8 lin_id,
			   const u8 *data, u8 len, bool enhanced_checksum);

	int (*wakeup_send)(struct lin_dev *ld);

	int (*set_bitrate)(struct lin_dev *ld, u32 bitrate);
};

/**
 * struct lin_dev_rcv_lists - per-interface rx subscriber lists
 * @by_id:     single-ID subscribers (id_mask == LIN_ID_MASK), indexed by ID.
 * @match_all: unfiltered subscribers, delivered every non-error frame.
 * @filter:    masked, non-inverted subscribers, tested per non-error frame.
 * @inv:       inverted match subscribers (LIN_FILT_INV set).
 * @err:       error frame subscribers (LIN_RAW_ERR_FILTER), matched on err_mask.
 * @wakeup:    wakeup subscribers (LIN_RAW_WAKEUP_FILTER).
 * @sleep:     sleep subscribers (LIN_RAW_SLEEP_FILTER).
 * @entries:   total subscribers across all lists, for the no listener rx exit.
 *
 * One instance per LIN netdev (in struct lin_dev) and one per network
 * namespace (the ifindex-0 "any" subscribers). Read under
 * rcu_read_lock(), write under the net-ns-wide rcvlists_lock.
 */
struct lin_dev_rcv_lists {
	struct hlist_head	by_id[LIN_ID_MASK + 1];
	struct hlist_head	match_all;
	struct hlist_head	filter;
	struct hlist_head	inv;
	struct hlist_head	err;
	struct hlist_head	wakeup;
	struct hlist_head	sleep;
	int			entries;
};

/**
 * struct lin_frame_desc - per-ID frame description derived from schedules
 * @pub_sk:     socket with exclusive publisher claim, or NULL if unclaimed.
 * @refcount:   loaded schedules (any socket) defining this ID. Clears at 0.
 * @dlc:        declared response length, 1..LIN_MAX_DLEN
 * @flags:      LIN_F_CHK_ENH for the enhanced checksum, else classic.
 * @type:       enum lin_frame_type for this ID.
 * @cr_sched_id:  for TYPE_EVENT_HEADER, the collision resolving schedule
 *                whose unconditional frames are the trigger's associated
 *                frames. 0 for every other type.
 *
 * Frame descriptions are unowned refcounted shared facts which
 * describe the frame shape (dlc, frame type, checksum type).
 * The RX path reads the description lock free.
 * @pub_sk is RCU managed and released separately.
 * See: the DOC block in net/lin/bus.c
 */
struct lin_frame_desc {
	struct sock __rcu *pub_sk;
	u8		refcount;
	u8		dlc;
	u8		flags;
	u8		type;
	u8		cr_sched_id;
};

/**
 * struct lin_sched_entry - lin schedule entry
 * @owner:       socket that loaded this schedule.
 * @frame_ids:   frame IDs this schedule adds to the description.
 *               Read only under policy_lock.
 * @associated_frame_ids: an event trigger's associated unconditional frames
 *               when this schedule is its collision resolving table (not
 *               including F_CR_EXTRA slots).
 *               Read lock free by the RX event path.
 * @cr_refs:     sched_ids this schedule names as TYPE_EVENT collision resolving
 *               schedules.
 * @driver_loaded: schedule was forwarded to the driver. Schedules must
 *                  be loaded to the driver before they can be activated.
 * @uncond_only: schedule contains only TYPE_UNCOND slots (eligible to be
 *               referenced as a collision resolving table).
 *
 * The core retains a partial copy of each schedule loaded from userspace.
 * Later loads and deletes are validated against these entries.
 * @frame_ids are required for schedule deletion, reload and sock teardown.
 * @associated_frame_ids is used to determine which frame answers event
 * triggered frame headers.
 * Written under policy_lock at schedule load, delete and socket release.
 */
struct lin_sched_entry {
	struct sock	*owner;
	unsigned long	 frame_ids;
	unsigned long	 associated_frame_ids;
	unsigned long	 cr_refs;
	bool		 driver_loaded;
	bool		 uncond_only;
};

/**
 * struct lin_dev - device LIN state owned by the core
 * @dev:         pointer to the owning net_device
 * @ops:         driver provided LIN ops.
 * @caps:        LIN_CAP_* feature flags.
 * @bitrate:     configured bus bit rate (bits per second), 0 if
 *               unknown. Drivers may set it before registration.
 *               The core writes it from the IFLA_LIN_BITRATE
 *               path on successful @lin_dev_ops.set_bitrate.
 * @rcv_lists:   rx subscriber lists
 * @policy_lock: serialises all cross socket policy mutation on this
 *               interface (master claim, publishers, schedules,
 *               descriptions) and is held across driver op calls.
 *               Ordering: rtnl_lock (if held) -> sock_lock(sk) ->
 *               policy_lock.
 * @master_sk:   holder of the LIN_RAW_MASTER claim, or NULL. Written
 *               under @policy_lock. rx readers use rcu_dereference and
 *               gate sock use on refcount_inc_not_zero().
 * @desc:        describes the shape of each frame ID (dlc, frame type,
 *               checksum class, etc).
 * @schedules:   cross socket schedule registry (0..LIN_SCHEDULES_MAX-1).
 *               The core holds partial copies of schedules for
 *               validation.
 * @active_schedule: sched_id of the currently-running schedule, or -1.
 * @going_down:  flag set on NETDEV_GOING_DOWN, cleared on NETDEV_UP.
 *               sockopt paths consult it under @policy_lock
 *               and bail with -ENETDOWN before touching driver ops.
 * @force_pub_slave: operator override of the LIN_CAP_PUB_SLAVE gate,
 *               set via IFLA_LIN_FORCE_PUB_SLAVE under rtnl_lock.
 *               User policy (drivers must not touch it).
 *
 * Installed on net_device.ml_priv with type tag ML_PRIV_LIN by
 * alloc_lindev().
 */
struct lin_dev {
	struct net_device		*dev;
	const struct lin_dev_ops	*ops;
	u32				 caps;
	u32				 bitrate;
	struct lin_dev_rcv_lists	 rcv_lists;
	struct mutex			 policy_lock;	/* desc/schedule/master policy */
	struct sock __rcu		*master_sk;
	struct lin_frame_desc		 desc[LIN_ID_MASK + 1];
	struct lin_sched_entry		 schedules[LIN_SCHEDULES_MAX];
	int				 active_schedule;
	bool				 going_down;
	bool				 force_pub_slave;
};

static inline struct lin_dev *lin_get_ml_priv(struct net_device *dev)
{
	return netdev_get_ml_priv(dev, ML_PRIV_LIN);
}

static inline void lin_set_ml_priv(struct net_device *dev, struct lin_dev *ld)
{
	netdev_set_ml_priv(dev, ld, ML_PRIV_LIN);
}

void lin_setup(struct net_device *dev);
void lin_dev_init(struct net_device *dev, const struct lin_dev_ops *ops,
		  int sizeof_priv);
struct net_device *alloc_lindev(int sizeof_priv,
				const struct lin_dev_ops *ops);
void free_lindev(struct net_device *dev);
int  lin_register_netdev(struct net_device *dev);
void lin_unregister_netdev(struct net_device *dev);

size_t lin_link_get_size(const struct net_device *dev);
int    lin_link_fill_info(struct sk_buff *skb, const struct net_device *dev);
extern const struct nla_policy lin_link_policy[];
int lin_link_changelink(struct net_device *dev, struct nlattr *tb[],
			struct nlattr *data[],
			struct netlink_ext_ack *extack);
extern struct rtnl_link_ops lin_link_ops;

#endif /* _LIN_DEV_H */
