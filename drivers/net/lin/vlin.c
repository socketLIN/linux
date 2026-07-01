// SPDX-License-Identifier: (GPL-2.0 OR BSD-3-Clause)
/*
 * vlin.c - Virtual LIN interface
 *
 * Author: Kyle Bader <kyle.bader94@gmail.com>
 * Copyright (c) 2026 Kyle Bader
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in the
 *    documentation and/or other materials provided with the distribution.
 * 3. Neither the name of Volkswagen nor the names of its contributors
 *    may be used to endorse or promote products derived from this software
 *    without specific prior written permission.
 *
 * Alternatively, provided that this notice is retained in full, this
 * software may be distributed under the terms of the GNU General
 * Public License ("GPL") version 2, in which case the provisions of the
 * GPL apply INSTEAD OF those given above.
 *
 * The provided data structures and external interfaces from this code
 * are not restricted to be used by modules with a GPL compatible license.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR
 * A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT
 * OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL,
 * SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT
 * LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE,
 * DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY
 * THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
 * (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 * OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH
 * DAMAGE.
 */

#define pr_fmt(fmt) KBUILD_MODNAME ": " fmt

#include <linux/completion.h>
#include <linux/if_arp.h>
#include <linux/init.h>
#include <linux/module.h>
#include <linux/netdevice.h>
#include <linux/overflow.h>
#include <linux/skbuff.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/workqueue.h>
#include <linux/lin.h>
#include <linux/lin/bus.h>
#include <linux/lin/dev.h>
#include <linux/lin/error.h>
#include <linux/lin/resp.h>
#include <linux/lin/sched.h>
#include <net/rtnetlink.h>

#define DRV_NAME "vlin"

MODULE_DESCRIPTION("Virtual LIN interface");
MODULE_LICENSE("Dual BSD/GPL");
MODULE_AUTHOR("Kyle Bader <kyle.bader94@gmail.com>");
MODULE_ALIAS_RTNL_LINK(DRV_NAME);

/**
 * struct vlin_priv - virtual LIN bus state.
 * @dev:            the LIN netdev this bus serves.
 * @lock:           guards @resp, @scheduler and the engine run state
 * @resp:           publisher responses.
 * @scheduler:      the shared master schedule engine state (dev/sched.c),
 *                  driven here by @engine on a delayed work cadence. The
 *                  library's @next_slot ktime gate is for deadline driven
 *                  engines (the UART kthread), this engine's boundary IS
 *                  the work firing.
 * @engine:         the schedule engine, one delayed work per slot.
 * @sleep_state:    bus sleep state. LIN_RAW_WAKEUP wakes at once, a
 *                  sleep command or @sleep_work sleeps it.
 * @sleep_work:      LIN_BUS_IDLE_SLEEP_MS inactivity auto-sleep.
 */
struct vlin_priv {
	struct net_device	*dev;
	spinlock_t		lock;	/* @resp, @scheduler, engine run state */
	struct lin_resp_table	resp;
	struct lin_scheduler	scheduler;

	struct delayed_work	engine;

	enum lin_sleep_state	sleep_state;
	struct delayed_work	sleep_work;
};

static void vlin_emit_sleep_event(struct net_device *dev, u32 flags);
static void vlin_mark_bus_activity(struct vlin_priv *vp);

static void vlin_count_frame(struct net_device *dev, u8 len)
{
	struct net_device_stats *stats = &dev->stats;
	struct vlin_priv *vp = netdev_priv(dev);

	lockdep_assert_held(&vp->lock);

	stats->tx_packets++;
	stats->tx_bytes += len;
	stats->rx_packets++;
	stats->rx_bytes += len;

	/* Any frame is bus activity: wake a sleeping bus and push back
	 * the inactivity auto sleep.
	 */
	if (vp->sleep_state == LIN_BUS_SLEEP) {
		vp->sleep_state = LIN_BUS_AWAKE;
		vlin_emit_sleep_event(dev, LIN_F_WAKEUP);
	}
	vlin_mark_bus_activity(vp);
}

static void vlin_emit_no_response(struct net_device *dev, u8 lin_id)
{
	struct lin_frame f = {
		.lin_id   = lin_id,
		.flags    = LIN_F_ERR,
		.len      = 0,
		.err_mask = LIN_ERR_NO_RESPONSE,
	};
	vlin_count_frame(dev, 0);
	lin_rx_frame(dev, &f);
}

static void vlin_emit_response(struct net_device *dev, u8 header_id, u8 resp_id,
			       const struct lin_resp_entry *r)
{
	struct lin_frame f = {
		.lin_id = header_id,
		.flags  = r->is_cs_enhanced ? LIN_F_CHK_ENH : 0,
		.len    = r->len,
	};

	memcpy(f.data, r->data, r->len);
	vlin_count_frame(dev, r->len);
	lin_loopback_rx(dev, &f, LIN_OWNER_MASTER | LIN_OWNER_PUBLISHER, resp_id);
}

static void vlin_emit_collision(struct net_device *dev, u8 trigger)
{
	struct lin_frame f = {
		.lin_id = trigger,
		.flags  = LIN_F_EVENT_COLLISION,
		.len    = 0,
	};
	vlin_count_frame(dev, 0);
	lin_rx_frame(dev, &f);
}

static void vlin_emit_sleep_event(struct net_device *dev, u32 flags)
{
	struct lin_frame f = {
		.lin_id = LIN_ID_NONE,
		.flags  = flags,
		.len    = 0,
	};
	lin_rx_frame(dev, &f);
}

/* reset the inactivity auto-sleep timeout delayed work */
static void vlin_mark_bus_activity(struct vlin_priv *vp)
{
	mod_delayed_work(system_wq, &vp->sleep_work,
			 msecs_to_jiffies(LIN_BUS_IDLE_SLEEP_MS));
}

static void vlin_go_sleep(struct vlin_priv *vp, u32 flags)
{
	bool changed = false;

	spin_lock(&vp->lock);
	/* guard against concurrent sleep timeout and remote sleep command */
	if (vp->sleep_state == LIN_BUS_AWAKE) {
		vp->sleep_state = LIN_BUS_SLEEP;
		cancel_delayed_work(&vp->sleep_work);
		changed = true;
	}
	spin_unlock(&vp->lock);

	if (changed)
		vlin_emit_sleep_event(vp->dev, flags);
}

static void vlin_go_wake(struct vlin_priv *vp)
{
	spin_lock(&vp->lock);
	vp->sleep_state = LIN_BUS_AWAKE;
	spin_unlock(&vp->lock);

	vlin_emit_sleep_event(vp->dev, LIN_F_WAKEUP);
	vlin_mark_bus_activity(vp);
}

static void vlin_sleep_work(struct work_struct *w)
{
	struct vlin_priv *vp = container_of(to_delayed_work(w),
					    struct vlin_priv, sleep_work);

	vlin_go_sleep(vp, LIN_F_SLEEP_TIMEOUT);
}

static unsigned long vlin_slot_delay(const struct lin_schedule *s,
				     const struct lin_schedule_slot *slot)
{
	return usecs_to_jiffies(ktime_to_us(lin_schedule_slot_duration(s, slot)));
}

static void vlin_run_uncond(struct vlin_priv *vp,
			    const struct lin_schedule_slot *slot)
{
	u8 id = slot->frames[0].id & LIN_ID_MASK;
	struct lin_resp_entry resp;

	lockdep_assert_held(&vp->lock);

	if (lin_resp_consume(&vp->resp, id, &resp))
		vlin_emit_response(vp->dev, id, id, &resp);
	else
		vlin_emit_no_response(vp->dev, id);
}

static void vlin_run_sporadic(struct vlin_priv *vp,
			      const struct lin_schedule_slot *slot)
{
	u8 ids[LIN_SLOT_MAX_FRAMES];
	struct lin_resp_entry resp;
	unsigned int i;
	u8 id;

	lockdep_assert_held(&vp->lock);

	for (i = 0; i < slot->frame_count; i++)
		ids[i] = slot->frames[i].id;
	id = lin_resp_pick_dirty(&vp->resp, ids, slot->frame_count, &resp);
	if (id == LIN_ID_NONE)
		return;
	vlin_emit_response(vp->dev, id, id, &resp);
}

/* return true on event collision (collision resolution diversion required) */
static bool vlin_run_event(struct vlin_priv *vp,
			   const struct lin_schedule_slot *slot)
{
	u8 trigger = slot->frames[0].id & LIN_ID_MASK;
	u8 asc_ids[LIN_ID_MASK + 1];
	unsigned int i, n, dirty = 0;
	u8 first = 0;

	lockdep_assert_held(&vp->lock);

	n = lin_desc_associated_frames(vp->dev, trigger, asc_ids, ARRAY_SIZE(asc_ids));
	for (i = 0; i < n; i++) {
		u8 id = asc_ids[i];

		if (vp->resp.entries[id].present && vp->resp.entries[id].dirty) {
			if (!dirty)
				first = id;
			dirty++;
		}
	}

	if (dirty == 0)
		return false;

	if (dirty == 1) {
		vp->resp.entries[first].dirty = false;
		vlin_emit_response(vp->dev, trigger, first,
				   &vp->resp.entries[first]);
		return false;
	}

	/* More than one associated frame dirty is a collision */
	vlin_emit_collision(vp->dev, trigger);
	return true;
}

static void vlin_engine_work(struct work_struct *w)
{
	struct vlin_priv *vp = container_of(to_delayed_work(w),
					    struct vlin_priv, engine);
	struct lin_scheduler *sched = &vp->scheduler;
	const struct lin_schedule *s;
	const struct lin_schedule_slot *slot;
	unsigned long delay;
	bool begin_cr = false;

	spin_lock(&vp->lock);

	/* we only switch schedules at slot boundaries */
	lin_scheduler_switch_active(sched);

	if (!test_bit(LIN_SCHED_F_RUNNING, &sched->flags) ||
	    sched->active < 0 || !sched->schedules[sched->active]) {
		spin_unlock(&vp->lock);
		return; /* nothing to do */
	}

	s = sched->schedules[sched->active];
	if (sched->slot >= s->slot_count)
		sched->slot = 0;
	slot = &s->slots[sched->slot];

	switch (slot->type) {
	case LIN_SCHED_TYPE_UNCOND:
	case LIN_SCHED_TYPE_DIAG:
		vlin_run_uncond(vp, slot);
		break;
	case LIN_SCHED_TYPE_SPORADIC:
		vlin_run_sporadic(vp, slot);
		break;
	case LIN_SCHED_TYPE_EVENT:
		begin_cr = vlin_run_event(vp, slot);
		break;
	default:
		break;
	}

	delay = vlin_slot_delay(s, slot);

	if (begin_cr) {
		/* Divert to the collision resolution schedule. The
		 * scheduler struct is caller locked, so the entry writes
		 * its divert fields directly, the same way the UART
		 * kthread's divert does. Resume at the slot after the
		 * event slot, this collision was detected in slot, not a
		 * cycle later off a wire readback.
		 */
		sched->saved_sched_id = sched->active;
		sched->saved_slot = sched->slot + 1;
		if (sched->saved_slot >= s->slot_count)
			sched->saved_slot = 0;
		sched->active = slot->cr_sched_id;
		sched->slot = 0;
		sched->diverted = true;
	} else {
		/* The library wraps the pass and resumes a completed CR
		 * divert. It also arms @next_slot, which deadline driven
		 * engines consume, this engine's cadence is @delay.
		 */
		lin_scheduler_advance(sched);
	}

	if (test_bit(LIN_SCHED_F_RUNNING, &sched->flags))
		schedule_delayed_work(&vp->engine, delay);

	spin_unlock(&vp->lock);
}

static void vlin_engine_halt(struct vlin_priv *vp)
{
	spin_lock(&vp->lock);
	lin_scheduler_stop(&vp->scheduler);
	spin_unlock(&vp->lock);

	cancel_delayed_work_sync(&vp->engine);
}

static int vlin_master_start(struct lin_dev *ld)
{
	return 0;
}

static int vlin_master_stop(struct lin_dev *ld)
{
	vlin_engine_halt(netdev_priv(ld->dev));
	return 0;
}

static int vlin_set_response(struct lin_dev *ld, u8 lin_id,
			     const u8 *data, u8 len, bool enhanced_checksum)
{
	struct vlin_priv *vp = netdev_priv(ld->dev);

	spin_lock(&vp->lock);
	lin_resp_set(&vp->resp, lin_id, data, len, enhanced_checksum);
	spin_unlock(&vp->lock);
	return 0;
}

static int vlin_clear_response(struct lin_dev *ld, u8 lin_id)
{
	struct vlin_priv *vp = netdev_priv(ld->dev);

	spin_lock(&vp->lock);
	lin_resp_clear(&vp->resp, lin_id);
	spin_unlock(&vp->lock);
	return 0;
}

static int vlin_schedule_load(struct lin_dev *ld,
			      const struct lin_schedule *schedule)
{
	struct vlin_priv *vp = netdev_priv(ld->dev);
	struct lin_schedule *copy, *old;

	copy = kmemdup(schedule, struct_size(schedule, slots, schedule->slot_count),
		       GFP_KERNEL);
	if (!copy)
		return -ENOMEM;

	spin_lock(&vp->lock);
	old = lin_scheduler_load(&vp->scheduler, copy);
	spin_unlock(&vp->lock);

	kfree(old);
	return 0;
}

static int vlin_schedule_delete(struct lin_dev *ld, u8 sched_id)
{
	struct vlin_priv *vp = netdev_priv(ld->dev);
	struct lin_schedule *old;

	spin_lock(&vp->lock);
	old = lin_scheduler_remove(&vp->scheduler, sched_id);
	spin_unlock(&vp->lock);

	kfree(old);
	return 0;
}

static int vlin_schedule_activate(struct lin_dev *ld, u8 sched_id)
{
	struct vlin_priv *vp = netdev_priv(ld->dev);
	unsigned long timeout;

	spin_lock(&vp->lock);

	if (!test_bit(LIN_SCHED_F_RUNNING, &vp->scheduler.flags)) {
		vp->scheduler.active = sched_id;
		vp->scheduler.slot = 0;
		set_bit(LIN_SCHED_F_RUNNING, &vp->scheduler.flags);
		schedule_delayed_work(&vp->engine, 0);
		spin_unlock(&vp->lock);
		return 0;
	}

	/* schedule switch can only occur at slot boundaries */
	reinit_completion(&vp->scheduler.switch_done);
	vp->scheduler.switch_to = sched_id;
	vp->scheduler.switch_req = true;
	timeout = usecs_to_jiffies(LIN_SCHEDULE_SLOT_MAX_US) +
		  msecs_to_jiffies(100);
	spin_unlock(&vp->lock);

	if (!wait_for_completion_timeout(&vp->scheduler.switch_done, timeout)) {
		int ret = -ETIMEDOUT;

		/* a completion / timeout race could leave the core reporting
		 * an incorrect active_schedule, so check the switch outcome.
		 */
		spin_lock(&vp->lock);
		if (!vp->scheduler.switch_req && vp->scheduler.active == sched_id)
			ret = 0;
		else
			/* switch request definitely timed out, abandon it */
			vp->scheduler.switch_req = false;
		spin_unlock(&vp->lock);
		return ret;
	}
	return 0;
}

static int vlin_schedule_stop(struct lin_dev *ld)
{
	vlin_engine_halt(netdev_priv(ld->dev));
	return 0;
}

static int vlin_header_send(struct lin_dev *ld, u8 lin_id,
			    const u8 *data, u8 len, bool enhanced_checksum)
{
	struct vlin_priv *vp = netdev_priv(ld->dev);
	u8 id = lin_id & LIN_ID_MASK;
	struct lin_frame f = {
		.lin_id = lin_id,
		.flags  = enhanced_checksum ? LIN_F_CHK_ENH : 0,
		.len    = len,
	};

	memcpy(f.data, data, len);
	spin_lock(&vp->lock);
	vlin_count_frame(vp->dev, len);
	/* Header and payload are both this op's, so the frame carries
	 * both roles. The core guarantees no publisher is registered on
	 * the ID, so the publisher tag resolves to no socket and the
	 * master socket alone owns the frame for RECV_OWN_MSGS.
	 */
	lin_loopback_rx(vp->dev, &f,
			LIN_OWNER_MASTER | LIN_OWNER_PUBLISHER, lin_id);
	spin_unlock(&vp->lock);

	/* check for sleep command */
	if (id == LIN_ID_DIAG_MASTER_REQ && data[0] == 0x00)
		vlin_go_sleep(vp, LIN_F_SLEEP);
	return 0;
}

static int vlin_wakeup_send(struct lin_dev *ld)
{
	vlin_go_wake(netdev_priv(ld->dev));
	return 0;
}

/* The virtual bus has no wire, so any spec legal rate is achievable
 * and accepting is the whole job. The core stores the rate and uses
 * it to validate schedule slot timing against the LIN frame time
 * budget, which is what makes the rate meaningful on this driver.
 *
 * Context: process context, netlink path under policy_lock.
 * Return: 0.
 */
static int vlin_set_bitrate(struct lin_dev *ld, u32 bitrate)
{
	return 0;
}

static const struct lin_dev_ops vlin_lin_ops = {
	.master_start		= vlin_master_start,
	.master_stop		= vlin_master_stop,
	.set_bitrate		= vlin_set_bitrate,
	.set_response		= vlin_set_response,
	.clear_response		= vlin_clear_response,
	.schedule_load		= vlin_schedule_load,
	.schedule_delete	= vlin_schedule_delete,
	.schedule_activate	= vlin_schedule_activate,
	.schedule_stop		= vlin_schedule_stop,
	.header_send		= vlin_header_send,
	.wakeup_send		= vlin_wakeup_send,
};

static int vlin_open(struct net_device *dev)
{
	struct vlin_priv *vp = netdev_priv(dev);

	netif_carrier_on(dev);
	vp->sleep_state = LIN_BUS_AWAKE;
	vlin_mark_bus_activity(vp);
	return 0;
}

static int vlin_stop(struct net_device *dev)
{
	struct vlin_priv *vp = netdev_priv(dev);

	netif_carrier_off(dev);
	cancel_delayed_work_sync(&vp->sleep_work);
	return 0;
}

static netdev_tx_t vlin_xmit(struct sk_buff *skb, struct net_device *dev)
{
	/* LIN transmissions are exclusively handled by the driver's scheduler
	 * and publisher responses. Attempts to use dev_queue_xmit are dropped.
	 */
	kfree_skb(skb);
	dev->stats.tx_dropped++;
	return NETDEV_TX_OK;
}

static const struct net_device_ops vlin_netdev_ops = {
	.ndo_open	= vlin_open,
	.ndo_stop	= vlin_stop,
	.ndo_start_xmit	= vlin_xmit,
};

static void vlin_setup(struct net_device *dev)
{
	struct vlin_priv *vp;
	struct lin_dev *ld;

	lin_setup(dev);
	dev->netdev_ops = &vlin_netdev_ops;
	dev->needs_free_netdev = true;

	lin_dev_init(dev, &vlin_lin_ops, sizeof(struct vlin_priv));
	ld = lin_get_ml_priv(dev);
	ld->caps = LIN_CAP_WAKEUP | LIN_CAP_PUB_SLAVE;

	vp = netdev_priv(dev);
	vp->dev = dev;
	spin_lock_init(&vp->lock);
	lin_resp_table_init(&vp->resp);
	lin_scheduler_init(&vp->scheduler);
	INIT_DELAYED_WORK(&vp->engine, vlin_engine_work);
	INIT_DELAYED_WORK(&vp->sleep_work, vlin_sleep_work);
}

static struct rtnl_link_ops vlin_link_ops __read_mostly = {
	.kind		= DRV_NAME,
	.priv_size	= LIN_PRIV_SIZE(sizeof(struct vlin_priv)),
	.setup		= vlin_setup,
	.maxtype	= IFLA_LIN_MAX,
	.policy		= lin_link_policy,
	.get_size	= lin_link_get_size,
	.fill_info	= lin_link_fill_info,
	.changelink	= lin_link_changelink,
};

static __init int vlin_init(void)
{
	pr_info("Virtual LIN interface driver\n");
	return rtnl_link_register(&vlin_link_ops);
}

static __exit void vlin_exit(void)
{
	rtnl_link_unregister(&vlin_link_ops);
}

module_init(vlin_init);
module_exit(vlin_exit);
