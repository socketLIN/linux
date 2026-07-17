// SPDX-License-Identifier: (GPL-2.0 OR BSD-3-Clause)
/*
 * bus.c - LIN bus state machinery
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
 *
 */

#include <linux/export.h>
#include <linux/mutex.h>
#include <linux/netdevice.h>
#include <linux/rcupdate.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/lin.h>
#include <linux/lin/bus.h>
#include <linux/lin/core.h>
#include <linux/lin/dev.h>

#include <net/sock.h>

/**
 * DOC: LIN bus state
 *
 * LIN is a single master multi-node bus. The core enforces the bus
 * integrity rules per interface: one master, one publisher per frame ID,
 * and cross-socket agreement on every frame's shape. The core validates
 * schedules and publishes against the LIN specification, and forwards the
 * resulting bus operations to the bound driver. This file tracks that policy
 * and rejects operations that would violate it.
 *
 * The master claim is exclusive. One socket per interface holds the role,
 * a competing claim is rejected -EBUSY. The master claim is held until
 * it is explicitly released, the socket is closed, or the interface goes down.
 * A socket that has not claimed the master role is a slave by default.
 *
 * Schedules are owned by the socket that loaded them. For sockets with
 * a master claim, the schedule is validated and sent to the driver to
 * execute when it is activated.
 * Sockets without a master claim (slaves) load a schedule to describe frames
 * they may respond to. The core uses the frame descriptions derived from the
 * schedule load to validate published responses.
 *
 * Frame descriptions keep sockets agreeing on each frame's shape (DLC,
 * checksum class, frame type), typically mirroring an LDF or other known bus
 * contract. They are unowned, refcounted shared facts. Any socket may
 * add a reference by loading an agreeing definition, an inconsistent
 * redefinition is -EINVAL, and a description with multiple references
 * cannot be changed. The per-ID publisher claim is exclusive and taken
 * at publish time. A publish requires a loaded description first, only
 * attaches response data, and is validated against the described shape.
 * A live publisher pins its description until the claim is released.
 *
 * A passive observer (sniffer) needs no description at all. For an
 * uncovered ID the RX engine falls back to timeout-based framing and
 * permissive checksum auto-detection. Descriptions are required only to
 * *speak* (publish, master a schedule) or to upgrade observation to
 * exact sizing and strict class validation.
 *
 * Locking: ld->policy_lock serialises every mutation here. The driver
 * RX path reads descriptions lock free, ->type is written with release
 * and read with acquire semantics, and RX readers of the socket
 * pointers use RCU gated on refcount_inc_not_zero() (see the master
 * helpers below).
 */

static void lin_desc_retract(struct lin_dev *ld, u8 sched_id,
			     unsigned long keep_ids);

/**
 * lin_master_claim - claim the exclusive master role for a socket
 * @dev: the bound LIN interface
 * @sk:  socket requesting the master role
 *
 * Starts the driver header engine (ops->master_start) and publishes @sk as
 * the interface's sole master. master_start is invoked *before* the pointer
 * is published, so a claim is never observable before the hardware has
 * acknowledged it. A reference on @sk is held for the lifetime of the role.
 *
 * Context: process context, ld->policy_lock held; may sleep.
 * Return:
 *  * %0           - @sk is now master (or already was)
 *  * %-EOPNOTSUPP - slave-only hardware (no master ops)
 *  * %-EBUSY      - another socket already holds the role
 *  * other < 0    - error from ops->master_start
 */
int lin_master_claim(struct net_device *dev, struct sock *sk)
{
	struct lin_dev *ld = lin_get_ml_priv(dev);
	struct sock *current_master;
	int err;

	might_sleep();

	lockdep_assert_held(&ld->policy_lock);

	if (!ld->ops->master_start)
		return -EOPNOTSUPP;

	current_master = rcu_dereference_protected(ld->master_sk,
						   lockdep_is_held(&ld->policy_lock));
	if (current_master == sk)
		return 0;
	if (current_master)
		return -EBUSY;

	err = ld->ops->master_start(ld);
	if (err)
		return err;

	sock_hold(sk);
	rcu_assign_pointer(ld->master_sk, sk);
	return 0;
}
EXPORT_SYMBOL(lin_master_claim);

/**
 * lin_master_release - release the master claim and associated resources
 * @dev: the bound LIN interface
 * @sk:  socket that currently holds the master role
 *
 * Stops the active schedule and terminates driver's header emission at the
 * next frame slot boundary. Deletes every driver loaded schedule and retracts
 * their frame descriptions. Takes the driver out of master mode, and
 * drops the master claim on the socket.
 *
 * Context: process context, ld->policy_lock held; may sleep.
 * Return: %0
 */
int lin_master_release(struct net_device *dev, struct sock *sk)
{
	struct lin_dev *ld = lin_get_ml_priv(dev);
	struct sock *current_master;
	unsigned int sched_id;
	int err;

	might_sleep();

	lockdep_assert_held(&ld->policy_lock);

	current_master = rcu_dereference_protected(ld->master_sk,
						   lockdep_is_held(&ld->policy_lock));
	if (current_master != sk)
		return 0;

	/* stop the active schedule */
	if (ld->active_schedule >= 0) {
		err = ld->ops->schedule_stop(ld);
		if (err)
			netdev_err(dev, "LIN schedule_stop op returned %d on forced release; driver may still be running schedule\n",
				   err);
		ld->active_schedule = -1;
	}

	/* delete this master's driver loaded schedules */
	for (sched_id = 0; sched_id < LIN_SCHEDULES_MAX; sched_id++) {
		if (!ld->schedules[sched_id].driver_loaded)
			continue;
		err = ld->ops->schedule_delete(ld, sched_id);
		if (err)
			netdev_err(dev, "LIN schedule_delete op for sched_id %u returned %d on forced release; driver may still hold schedule\n",
				   sched_id, err);
		lin_desc_retract(ld, sched_id, 0);
		ld->schedules[sched_id].uncond_only = false;
		ld->schedules[sched_id].cr_refs = 0;
		ld->schedules[sched_id].driver_loaded = false;
	}

	rcu_assign_pointer(ld->master_sk, NULL);

	err = ld->ops->master_stop(ld);
	if (err)
		netdev_err(dev, "LIN master_stop returned %d on release; driver may be in an inconsistent state\n",
			   err);

	sock_put(current_master);
	return 0;
}
EXPORT_SYMBOL(lin_master_release);

/**
 * lin_slave_release - release a socket's slave resources
 * @dev: the bound LIN interface
 * @sk:  socket whose resources are released
 *
 * Slave side teardown path. Removes all @sk's published responses from the
 * driver, then removes all of @sk's schedules and frame descriptions.
 *
 * Context: process context, ld->policy_lock held; may sleep (publisher
 * clearing and eviction call the driver).
 */
void lin_slave_release(struct net_device *dev, struct sock *sk)
{
	struct lin_dev *ld = lin_get_ml_priv(dev);
	unsigned int id, sched_id;

	might_sleep();
	lockdep_assert_held(&ld->policy_lock);

	/* Remove published responses from the driver. Not covered by the
	 * retract below. @sk's publishes may ride other sockets' agreeing
	 * descriptions and would survive it.
	 */
	for (id = 0; id <= LIN_ID_MASK; id++) {
		if (rcu_dereference_protected(ld->desc[id].pub_sk,
					      lockdep_is_held(&ld->policy_lock)) == sk)
			lin_publisher_clear(dev, sk, id);
	}

	/* remove frame descriptions and clear schedule entries */
	for (sched_id = 0; sched_id < LIN_SCHEDULES_MAX; sched_id++) {
		if (ld->schedules[sched_id].owner != sk)
			continue;
		lin_desc_retract(ld, sched_id, 0);
		ld->schedules[sched_id].cr_refs = 0;
		ld->schedules[sched_id].uncond_only = false;
		ld->schedules[sched_id].driver_loaded = false;
	}
}
EXPORT_SYMBOL(lin_slave_release);

/* true if @id is an associated frame of some loaded event-triggered frame */
static bool lin_id_is_associated_frame(const struct lin_dev *ld, u8 id)
{
	unsigned int t;

	for (t = 0; t <= LIN_ID_MASK; t++) {
		const struct lin_frame_desc *c = &ld->desc[t];

		if (c->type == LIN_FRAME_TYPE_EVENT_HEADER &&
		    test_bit(id, &ld->schedules[c->cr_sched_id].associated_frame_ids))
			return true;
	}
	return false;
}

/**
 * lin_publisher_set - install or update a socket's published response for an ID
 * @dev:    the bound LIN interface
 * @sk:     socket publishing the response
 * @lin_id: frame ID to publish (0..LIN_ID_MASK, reserved IDs excluded)
 * @data:   response payload
 * @len:    payload length (1..LIN_MAX_DLEN)
 * @enh:    use the enhanced checksum (else classic)
 *
 * Installs @data as the sticky response the driver transmits whenever it
 * sees a header for @lin_id.
 * Each ID has one exclusive publisher: @sk may update its own
 * response in place, but a second socket publishing the same ID gets -EBUSY.
 * The exclusive publisher claim is made here, on first publish. A loaded
 * frame description derived from a schedule must exist prior to publishing
 * data for the frame.
 *
 * Validated against the ID range, the driver's advertised capabilities
 * and the loaded frame description for @lin_id (frame type, pinned length,
 * checksum class, associated-frame PID-in-data[0]).
 *
 * Context: process context, ld->policy_lock held; may sleep.
 * Return:
 *  * %0           - response installed or updated
 *  * %-ENOENT     - no loaded description covers @lin_id (load a schedule
 *                   describing it first; a passive one-slot load suffices)
 *  * %-EINVAL     - bad ID/length, or a description / associated-frame violation
 *  * %-EOPNOTSUPP - driver lacks set_response or a required capability
 *  * %-EBUSY      - another socket already owns @lin_id
 *  * other < 0    - error from ops->set_response
 */
int lin_publisher_set(struct net_device *dev, struct sock *sk,
		      u8 lin_id, const u8 *data, u8 len, bool enh)
{
	struct lin_dev *ld = lin_get_ml_priv(dev);
	const struct lin_frame_desc *c;
	struct sock *current_owner;
	bool adding;
	int err;

	might_sleep();

	lockdep_assert_held(&ld->policy_lock);

	if (lin_id > LIN_ID_MASK)
		return -EINVAL;
	if (lin_id >= LIN_ID_RESERVED_FIRST)
		return -EINVAL;
	if (!len || len > LIN_MAX_DLEN)
		return -EINVAL;
	if (!ld->ops->set_response)
		return -EOPNOTSUPP;

	/* Diagnostic IDs (0x3C / 0x3D) use classic checksum per LIN spec */
	if ((lin_id == LIN_ID_DIAG_MASTER_REQ ||
	     lin_id == LIN_ID_DIAG_SLAVE_RESP) && enh)
		return -EINVAL;

	/* Some drivers may not meet slave response timing requirements.
	 * See Documentation/networking/lin-uart.rst
	 */
	if (rcu_dereference_protected(ld->master_sk,
				      lockdep_is_held(&ld->policy_lock)) != sk &&
	    !(ld->caps & LIN_CAP_PUB_SLAVE) &&
	    !ld->force_pub_slave)
		return -EOPNOTSUPP;

	c = &ld->desc[lin_id];
	if (!c->refcount)
		return -ENOENT;
	/* event responses must be published to their associated frames */
	if (c->type == LIN_FRAME_TYPE_EVENT_HEADER)
		return -EINVAL;
	if (len != c->dlc)
		return -EINVAL;
	if ((enh ? LIN_F_CHK_ENH : 0) != c->flags)
		return -EINVAL;

	/* An associated frame of an event-triggered slot must carry its own
	 * protected ID in the first data byte.
	 */
	if (lin_id_is_associated_frame(ld, lin_id) && data[0] != lin_pid(lin_id))
		return -EINVAL;

	current_owner = rcu_dereference_protected(ld->desc[lin_id].pub_sk,
						  lockdep_is_held(&ld->policy_lock));
	if (current_owner && current_owner != sk)
		return -EBUSY;

	adding = !current_owner;

	err = ld->ops->set_response(ld, lin_id, data, len, enh);
	if (err)
		return err;

	if (adding) {
		sock_hold(sk);
		rcu_assign_pointer(ld->desc[lin_id].pub_sk, sk);
	}
	return 0;
}
EXPORT_SYMBOL(lin_publisher_set);

/**
 * lin_publisher_clear - release a publisher registration
 * @dev:    the bound LIN interface
 * @sk:     socket whose registration is being released
 * @lin_id: 6-bit frame ID
 *
 * Reverses lin_publisher_set(): removes the socket's exclusive publisher
 * claim, tells the driver to drop its response (ops->clear_response), and
 * puts the socket reference taken at registration. This releases the
 * publisher's pin on @lin_id's description. Schedule deletes or reloads
 * are subsequently admitted again.
 *
 * Context: process context, ld->policy_lock held; may sleep.
 * Return:
 *  * %0       - released
 *  * %-EINVAL - @lin_id out of range
 *  * %-ENOENT - @sk does not own @lin_id (nothing was released)
 */
int lin_publisher_clear(struct net_device *dev, struct sock *sk,
			u8 lin_id)
{
	struct lin_dev *ld = lin_get_ml_priv(dev);
	struct sock *current_owner;
	int err;

	might_sleep();

	lockdep_assert_held(&ld->policy_lock);

	if (lin_id > LIN_ID_MASK)
		return -EINVAL;

	current_owner = rcu_dereference_protected(ld->desc[lin_id].pub_sk,
						  lockdep_is_held(&ld->policy_lock));
	if (current_owner != sk)
		return -ENOENT;

	rcu_assign_pointer(ld->desc[lin_id].pub_sk, NULL);

	/* driver errors are logged via netdev_err rather than propagated */
	err = ld->ops->clear_response(ld, lin_id);
	if (err)
		netdev_err(dev, "LIN clear_response for ID 0x%02x returned %d on release; driver may still hold stale response\n",
			   lin_id, err);

	sock_put(current_owner);
	return 0;
}
EXPORT_SYMBOL(lin_publisher_clear);

/* Every slot of @schedule must span its frame's LIN 2.1
 * T_Frame_Maximum budget at @bitrate. For sporadic slots the longest
 * candidate frame governs, whichever one fires must fit. Checking at
 * load alone is complete: the bit rate can only change while the
 * interface is down, going down forces a master release which deletes
 * every driver loaded schedule, and activation requires a driver
 * loaded schedule, so the rate at activation is always the rate the
 * schedule was last loaded under. Callers skip the check when no rate
 * is configured, there is no wire to be infeasible against.
 *
 * Context: any, pure computation on a validated @schedule.
 * Return: true when every slot spans its frame's budget at @bitrate.
 */
static bool lin_schedule_timing_ok(const struct lin_schedule *schedule,
				   u32 bitrate)
{
	unsigned int i, j;

	for (i = 0; i < schedule->slot_count; i++) {
		const struct lin_schedule_slot *slot = &schedule->slots[i];
		u32 slot_us = slot->slot_us ? slot->slot_us :
					      schedule->default_slot_us;
		u8 dlc = 0;

		for (j = 0; j < slot->frame_count; j++)
			dlc = max(dlc, slot->frames[j].dlc);
		if (LIN_FRAME_TMAX_US(dlc, bitrate) > slot_us)
			return false;
	}
	return true;
}

static int lin_schedule_validate_slot(const struct lin_schedule_slot *slot)
{
	bool diag_slot = slot->type == LIN_SCHED_TYPE_DIAG;
	unsigned int i;
	bool has_diag_frame;

	/* LIN_SCHED_SLOT_F_CR_EXTRA is the only defined slot flag */
	if (slot->flags & ~LIN_SCHED_SLOT_F_CR_EXTRA)
		return -EINVAL;
	/* LIN_SCHED_SLOT_F_CR_EXTRA is only valid for TYPE_UNCOND slots */
	if ((slot->flags & LIN_SCHED_SLOT_F_CR_EXTRA) &&
	    slot->type != LIN_SCHED_TYPE_UNCOND)
		return -EINVAL;
	/* @cr_sched_id is only valid for TYPE_EVENT slots */
	if (slot->type != LIN_SCHED_TYPE_EVENT && slot->cr_sched_id)
		return -EINVAL;
	if (slot->frame_count < 1 || slot->frame_count > LIN_SLOT_MAX_FRAMES)
		return -EINVAL;

	/* Disallow non-null trailing frames */
	for (i = slot->frame_count; i < LIN_SLOT_MAX_FRAMES; i++) {
		const struct lin_slot_frame *f = &slot->frames[i];

		if (f->id || f->dlc || f->flags ||
		    memchr_inv(f->__res, 0, sizeof(f->__res)))
			return -EINVAL;
	}

	/* validate slot frames (ID, DLC, flags) */
	has_diag_frame = false;
	for (i = 0; i < slot->frame_count; i++) {
		const struct lin_slot_frame *f = &slot->frames[i];
		u8 id = f->id;

		if (id & ~LIN_ID_MASK)
			return -EINVAL;
		if (id == LIN_ID_DIAG_MASTER_REQ ||
		    id == LIN_ID_DIAG_SLAVE_RESP)
			has_diag_frame = true;
		else if (id >= LIN_ID_RESERVED_FIRST)
			return -EINVAL;
		if (!f->dlc || f->dlc > LIN_MAX_DLEN)
			return -EINVAL;
		if (f->flags & ~LIN_F_CHK_ENH)
			return -EINVAL;
		if (memchr_inv(f->__res, 0, sizeof(f->__res)))
			return -EINVAL;
	}

	if (slot->type > LIN_SCHED_TYPE_DIAG)
		return -EINVAL;
	if (has_diag_frame != diag_slot)
		return -EINVAL;
	/* Sporadic frame slots are the only slot with frame_count > 1 */
	if (slot->type != LIN_SCHED_TYPE_SPORADIC && slot->frame_count != 1)
		return -EINVAL;
	if (slot->type == LIN_SCHED_TYPE_EVENT &&
	    slot->cr_sched_id >= LIN_SCHEDULES_MAX)
		return -EINVAL;

	return 0;
}

static int lin_schedule_validate(const struct lin_dev *ld, struct sock *sk,
				 bool sk_is_master, const struct lin_schedule *schedule,
				 size_t buf_size)
{
	unsigned long table_ids, cr_associated_ids;
	size_t req_buf_size;
	unsigned int i;
	int err;

	if (!schedule)
		return -EINVAL;
	if (schedule->flags)
		return -EINVAL;
	if (memchr_inv(schedule->__res, 0, sizeof(schedule->__res)))
		return -EINVAL;
	if (schedule->sched_id >= LIN_SCHEDULES_MAX)
		return -EINVAL;
	if (schedule->slot_count < 1 ||
	    schedule->slot_count > LIN_SCHEDULE_SLOTS_MAX)
		return -EINVAL;
	if (schedule->default_slot_us > LIN_SCHEDULE_SLOT_MAX_US)
		return -EINVAL;

	req_buf_size = sizeof(*schedule) +
	       (size_t)schedule->slot_count *
	       sizeof(struct lin_schedule_slot);
	if (buf_size != req_buf_size)
		return -EINVAL;

	for (i = 0; i < schedule->slot_count; i++) {
		const struct lin_schedule_slot *slot = &schedule->slots[i];
		u32 effective_slot_us;

		err = lin_schedule_validate_slot(slot);
		if (err)
			return err;

		if (slot->slot_us > LIN_SCHEDULE_SLOT_MAX_US)
			return -EINVAL;
		effective_slot_us = slot->slot_us ? slot->slot_us :
						    schedule->default_slot_us;
		if (!effective_slot_us)
			return -EINVAL;
	}

	/* Validate TYPE_EVENT slots */
	table_ids = 0;
	cr_associated_ids = 0;
	for (i = 0; i < schedule->slot_count; i++) {
		const struct lin_schedule_slot *slot = &schedule->slots[i];
		unsigned int j, cid;

		for (j = 0; j < slot->frame_count; j++)
			__set_bit(slot->frames[j].id & LIN_ID_MASK, &table_ids);

		if (slot->type != LIN_SCHED_TYPE_EVENT)
			continue;
		if (slot->cr_sched_id == schedule->sched_id)
			return -EINVAL;
		if (ld->schedules[slot->cr_sched_id].owner != sk)
			return -EINVAL;
		/* verify the driver holds the referenced schedule */
		if (sk_is_master && !ld->schedules[slot->cr_sched_id].driver_loaded)
			return -EINVAL;
		/* verify the ref schedule contains only unconditional frames */
		if (!ld->schedules[slot->cr_sched_id].uncond_only)
			return -EINVAL;
		/* collect the triggers associated frames */
		cr_associated_ids |= ld->schedules[slot->cr_sched_id].associated_frame_ids;

		/* ensure associated frame shapes are consistent */
		for_each_set_bit(cid, &ld->schedules[slot->cr_sched_id].associated_frame_ids,
				 LIN_ID_MASK + 1) {
			const struct lin_frame_desc *m = &ld->desc[cid];

			if (m->dlc != slot->frames[0].dlc)
				return -EINVAL;
			if (m->flags != (slot->frames[0].flags & LIN_F_CHK_ENH))
				return -EINVAL;
		}
	}

	/* Reject associated frames present in the main schedule
	 * per LIN 2.1 - 2.3.3
	 */
	if (table_ids & cr_associated_ids)
		return -EINVAL;

	return 0;
}

/* True if any loaded schedule names @sched_id as its TYPE_EVENT
 * collision-resolving table.
 */
static bool lin_sched_is_cr_referenced(const struct lin_dev *ld, u8 sched_id)
{
	unsigned int i;

	for (i = 0; i < LIN_SCHEDULES_MAX; i++)
		if (ld->schedules[i].owner &&
		    (ld->schedules[i].cr_refs & BIT(sched_id)))
			return true;
	return false;
}

/* Convert the schedule into a lin_frame_desc table. */
static int lin_desc_extract(const struct lin_schedule *schedule,
			    struct lin_frame_desc *tmp)
{
	unsigned int i, j;

	for (i = 0; i < schedule->slot_count; i++) {
		const struct lin_schedule_slot *slot = &schedule->slots[i];
		unsigned int n = slot->frame_count;
		u8 type;

		switch (slot->type) {
		case LIN_SCHED_TYPE_SPORADIC:
			type = LIN_FRAME_TYPE_SPORADIC;
			break;
		case LIN_SCHED_TYPE_EVENT: /* the trigger header only */
			type = LIN_FRAME_TYPE_EVENT_HEADER;
			n = 1; /* event responses are associated frames of the CR schedule */
			break;
		default: /* UNCOND, DIAG */
			type = LIN_FRAME_TYPE_UNCOND;
			break;
		}

		for (j = 0; j < n; j++) {
			const struct lin_slot_frame *f = &slot->frames[j];
			u8 id = f->id & LIN_ID_MASK;
			struct lin_frame_desc e = {
				.type	= type,
				.dlc	= f->dlc,
				.flags	= f->flags & LIN_F_CHK_ENH,
			};

			if (type == LIN_FRAME_TYPE_EVENT_HEADER)
				e.cr_sched_id = slot->cr_sched_id;

			/* reject inconsistent definitions within the schedule */
			if (tmp[id].type != LIN_FRAME_TYPE_NONE) {
				if (tmp[id].type != e.type ||
				    tmp[id].dlc != e.dlc ||
				    tmp[id].flags != e.flags ||
				    tmp[id].cr_sched_id != e.cr_sched_id)
					return -EINVAL;
			} else {
				tmp[id] = e;
			}
		}
	}
	return 0;
}

/* Reject frame description changes to existing frames with publishers
 * or multiple schedule references, ensuring shape consistency across
 * all loaded schedules.
 */
static int lin_desc_validate_change(const struct lin_dev *ld, u8 sched_id,
				    const struct lin_frame_desc *tmp)
{
	unsigned int id;

	for (id = 0; id <= LIN_ID_MASK; id++) {
		const struct lin_frame_desc *c = &ld->desc[id];

		if (tmp[id].type == LIN_FRAME_TYPE_NONE || !c->refcount)
			continue;
		if (c->type == tmp[id].type && c->dlc == tmp[id].dlc &&
		    c->flags == tmp[id].flags &&
		    c->cr_sched_id == tmp[id].cr_sched_id)
			continue;	/* frame is consistent */
		/* Shape change: only this sched_id's sole-reference can change */
		if (!test_bit(id, &ld->schedules[sched_id].frame_ids) ||
		    c->refcount != 1)
			return -EINVAL;
		/* ...and only while nobody publishes the ID */
		if (rcu_dereference_protected(c->pub_sk,
					      lockdep_is_held(&ld->policy_lock)))
			return -EBUSY;
	}
	return 0;
}

/* True if retracting @sched_id would leave a published ID undescribed.
 * @tmp: the replacing load's new contributions (re-described frames are
 * kept), or NULL for a plain delete.
 * Caller holds policy_lock.
 */
static bool lin_sched_drops_published(const struct lin_dev *ld, u8 sched_id,
				      const struct lin_frame_desc *tmp)
{
	unsigned int id;

	for_each_set_bit(id, &ld->schedules[sched_id].frame_ids, LIN_ID_MASK + 1) {
		if (ld->desc[id].refcount != 1)
			continue;
		if (tmp && tmp[id].type != LIN_FRAME_TYPE_NONE)
			continue;
		if (rcu_dereference_protected(ld->desc[id].pub_sk,
					      lockdep_is_held(&ld->policy_lock)))
			return true;
	}
	return false;
}

/* Would loading @tmp over @sched_id (or deleting it, @tmp is NULL) add,
 * change, or drop an event relationship while one of its associated
 * frames is published? Event relationships are part of the pinned
 * contract: a firmware-table driver materialises them into hardware
 * state when the member publishes, and the associated-frame payload rule
 * in lin_publisher_set runs only against the relationships loaded at
 * that moment, so neither may change under a live member publisher. An
 * identical reload pins nothing.
 *
 * Context: process context, caller holds ld->policy_lock.
 * Return: %true when a changed relationship has a published member.
 */
static bool lin_sched_assoc_pinned(const struct lin_dev *ld, u8 sched_id,
				   const struct lin_frame_desc *tmp)
{
	unsigned int id, m;

	for (id = 0; id <= LIN_ID_MASK; id++) {
		const struct lin_frame_desc *c = &ld->desc[id];
		unsigned long members = 0;

		/* a relationship this schedule solely establishes, dropped
		 * or redirected by @tmp (shared references survive the
		 * retract and shared shape changes are rejected earlier)
		 */
		if (test_bit(id, &ld->schedules[sched_id].frame_ids) &&
		    c->refcount == 1 &&
		    c->type == LIN_FRAME_TYPE_EVENT_HEADER &&
		    !(tmp && tmp[id].type == LIN_FRAME_TYPE_EVENT_HEADER &&
		      tmp[id].cr_sched_id == c->cr_sched_id))
			members |= ld->schedules[c->cr_sched_id].associated_frame_ids;

		/* a relationship @tmp introduces or redirects */
		if (tmp && tmp[id].type == LIN_FRAME_TYPE_EVENT_HEADER &&
		    !(c->refcount &&
		      c->type == LIN_FRAME_TYPE_EVENT_HEADER &&
		      c->cr_sched_id == tmp[id].cr_sched_id))
			members |= ld->schedules[tmp[id].cr_sched_id].associated_frame_ids;

		for_each_set_bit(m, &members, LIN_ID_MASK + 1)
			if (rcu_dereference_protected(ld->desc[m].pub_sk,
						      lockdep_is_held(&ld->policy_lock)))
				return true;
	}
	return false;
}

/* Drop @sched_id's references to the frame description, removing entries
 * and clearing driver responses when references reach zero unless they are in
 * @keep_ids
 * Caller holds policy_lock. May sleep
 */
static void lin_desc_retract(struct lin_dev *ld, u8 sched_id,
			     unsigned long keep_ids)
{
	unsigned int id;

	for_each_set_bit(id, &ld->schedules[sched_id].frame_ids, LIN_ID_MASK + 1) {
		struct lin_frame_desc *c = &ld->desc[id];

		if (!c->refcount || --c->refcount)
			continue;

		if (!test_bit(id, &keep_ids)) {
			struct sock *pub_sk;
			int err;

			pub_sk = rcu_dereference_protected(ld->desc[id].pub_sk,
							   lockdep_is_held(&ld->policy_lock));
			if (pub_sk) {
				rcu_assign_pointer(ld->desc[id].pub_sk, NULL);
				err = ld->ops->clear_response(ld, id);
				if (err)
					netdev_err(ld->dev, "LIN clear_response for ID 0x%02x returned %d on forced description release; driver may still hold stale response\n",
						   id, err);
				sock_put(pub_sk);
			}
		}

		/* @type only: readers gate on it, and zeroing the shape here
		 * would race them (release orders prior writes, not later).
		 */
		smp_store_release(&c->type, LIN_FRAME_TYPE_NONE);
	}
	ld->schedules[sched_id].frame_ids = 0;
	ld->schedules[sched_id].associated_frame_ids = 0;
	ld->schedules[sched_id].owner = NULL;
}

/* Commit @tmp as @sched_id's contributions: one reference per ID, with the
 * shape installed on the first reference.
 * Caller holds policy_lock.
 */
static void lin_desc_commit(struct lin_dev *ld, struct sock *sk,
			    u8 sched_id, const struct lin_frame_desc *tmp)
{
	unsigned long ids = 0;
	unsigned int id;

	for (id = 0; id <= LIN_ID_MASK; id++) {
		struct lin_frame_desc *c = &ld->desc[id];

		if (tmp[id].type == LIN_FRAME_TYPE_NONE)
			continue;
		if (!c->refcount) {
			/* shape before @type, lin_desc_get gates on @type */
			c->dlc = tmp[id].dlc;
			c->flags = tmp[id].flags;
			c->cr_sched_id = tmp[id].cr_sched_id;
			/* publish the shape, pairs with the RX acquire */
			smp_store_release(&c->type, tmp[id].type);
		}
		c->refcount++;
		__set_bit(id, &ids);
	}
	ld->schedules[sched_id].frame_ids = ids;
	ld->schedules[sched_id].owner = sk;
}

/**
 * lin_desc_get - read a frame ID's description (driver RX path)
 * @dev: the bound LIN interface
 * @id:  6-bit frame ID
 * @out: filled with the frame ID's description
 *
 * Lock-free frame_desc read for the driver RX path. Gated on
 * the description's type via smp_load_acquire(), paired with the release
 * store on commit/retract.
 *
 * Context: any context, takes no locks.
 * Return: %true and @out filled when @id is described, %false otherwise.
 */
bool lin_desc_get(struct net_device *dev, u8 id,
		  struct lin_frame_desc *out)
{
	struct lin_dev *ld = lin_get_ml_priv(dev);
	const struct lin_frame_desc *c = &ld->desc[id & LIN_ID_MASK];
	/* pairs with the release store on commit/retract */
	u8 type = smp_load_acquire(&c->type);

	if (type == LIN_FRAME_TYPE_NONE)
		return false;
	out->type	= type;
	out->dlc	= c->dlc;
	out->flags	= c->flags;
	out->cr_sched_id	= c->cr_sched_id;
	/* driver doesn't need refcount or pub_sk*/
	RCU_INIT_POINTER(out->pub_sk, NULL);
	out->refcount	= 0;
	return true;
}
EXPORT_SYMBOL_GPL(lin_desc_get);

/**
 * lin_desc_associated_frames - list an event trigger's associated frame IDs
 * @dev:     the bound LIN interface
 * @trigger: 6-bit frame ID to test
 * @ids:     output array for the associated frame IDs
 * @max:     capacity of @ids
 *
 * Fills @ids with @trigger event's associated unconditional frame IDs
 * of its collision-resolving schedule (excluding F_CR_EXTRA extras).
 *
 * Lock free, like lin_desc_get(): the type is read with
 * smp_load_acquire(), and a live trigger keeps its CR schedule pinned
 * against delete/reload.
 *
 * Context: any context.
 * Return: the number of associated frame IDs written to @ids, or 0 when @trigger
 *         is not a live event trigger
 */
unsigned int lin_desc_associated_frames(struct net_device *dev, u8 trigger,
					u8 *ids, unsigned int max)
{
	struct lin_dev *ld = lin_get_ml_priv(dev);
	const struct lin_frame_desc *c = &ld->desc[trigger & LIN_ID_MASK];
	unsigned int n = 0, id;
	unsigned long assoc_ids;

	/* pairs with the release store on commit/retract */
	if (smp_load_acquire(&c->type) != LIN_FRAME_TYPE_EVENT_HEADER)
		return 0;
	assoc_ids = READ_ONCE(ld->schedules[c->cr_sched_id].associated_frame_ids);
	for_each_set_bit(id, &assoc_ids, LIN_ID_MASK + 1) {
		if (n >= max)
			break;
		ids[n++] = id;
	}
	return n;
}
EXPORT_SYMBOL_GPL(lin_desc_associated_frames);

/**
 * lin_schedule_load - install a master schedule and frame descriptions
 * @dev:      the bound LIN interface
 * @sk:       loading socket
 * @schedule:    schedule struct from userspace (sched_id, slots, timings)
 * @buf_size: byte length of the @schedule buffer as passed from userspace,
 *            bounding slot-count validation
 *
 * Single entry point for both master and slave. Holding a master claim installs
 * the schedule to the driver. Slaves load parts of the same struct so the core
 * can validate frame description consistency across sockets and schedules.
 * The slave's description is never submitted to the driver.
 * Both master and slave store frame descriptions in ld->desc[]
 *
 * Validation is fail fast and the whole load is all or nothing
 * the frame description is staged, checked (structure, per-type
 * slot rules, collision-resolving references, cross-socket consistency,
 * publisher pinning), and submitted to drivers on master nodes.
 *
 * A schedule can be reloaded by the owner ONLY if it is not active (stop first),
 * not CR-referenced (drop the referrer first), and does not change a frame
 * which is currently being published (unpublish first).
 *
 * Context: process context, ld->policy_lock held, may sleep.
 * Return:
 *  * %0           - loaded (and in master mode, driver-installed)
 *  * %-EOPNOTSUPP - the driver lacks schedule ops
 *  * %-EINVAL     - validation failure, an inconsistent frame
 *                   definition, or slot timing infeasible at the
 *                   configured bit rate (LIN T_Frame_Maximum)
 *  * %-EBUSY      - sched_id is owned by another socket, active, CR-referred,
 *                   or the reload would change a published frame's
 *                   description
 *  * %-ENOMEM     - staging allocation failed
 *  * other < 0    - error from ops->schedule_load
 */
int lin_schedule_load(struct net_device *dev, struct sock *sk,
		      const struct lin_schedule *schedule, size_t buf_size)
{
	struct lin_dev *ld = lin_get_ml_priv(dev);
	struct lin_frame_desc *tmp;
	struct sock *current_master;
	unsigned long cr_refs = 0;
	unsigned long associated_frame_ids = 0;
	unsigned long keep_ids;
	bool uncond_only = true;
	bool sk_is_master;
	unsigned int i;
	int err;

	BUILD_BUG_ON(LIN_SCHEDULES_MAX > BITS_PER_LONG);

	might_sleep();

	lockdep_assert_held(&ld->policy_lock);

	current_master = rcu_dereference_protected(ld->master_sk,
						   lockdep_is_held(&ld->policy_lock));
	sk_is_master = (current_master == sk);

	if (sk_is_master && !ld->ops->schedule_load)
		return -EOPNOTSUPP;

	err = lin_schedule_validate(ld, sk, sk_is_master, schedule, buf_size);
	if (err)
		return err;

	/* Slot timing feasibility at the configured bit rate, complete
	 * at load alone, see lin_schedule_timing_ok().
	 */
	if (ld->bitrate && !lin_schedule_timing_ok(schedule, ld->bitrate))
		return -EINVAL;

	/* reject changes from non-owner sockets */
	if (ld->schedules[schedule->sched_id].owner &&
	    ld->schedules[schedule->sched_id].owner != sk)
		return -EBUSY;

	/* refuse changing the active schedule */
	if (ld->active_schedule >= 0 &&
	    schedule->sched_id == (u8)ld->active_schedule)
		return -EBUSY;

	/* The referring schedule must be dropped prior to dropping the
	 * referenced collision resolution schedule.
	 */
	if (lin_sched_is_cr_referenced(ld, schedule->sched_id))
		return -EBUSY;

	tmp = kcalloc(LIN_ID_MASK + 1, sizeof(*tmp), GFP_KERNEL);
	if (!tmp)
		return -ENOMEM;
	err = lin_desc_extract(schedule, tmp);

	/* reject changing a currently published frame */
	if (!err)
		err = lin_desc_validate_change(ld, schedule->sched_id, tmp);

	/* reject dropping a schedule with a currently published frame */
	if (!err && lin_sched_drops_published(ld, schedule->sched_id, tmp))
		err = -EBUSY;

	/* reject changing an event relationship under a live member
	 * publisher, the entire contract loads before publishing
	 */
	if (!err && lin_sched_assoc_pinned(ld, schedule->sched_id, tmp))
		err = -EBUSY;
	if (err) {
		kfree(tmp);
		return err;
	}

	/* only the master forwards the schedule to the driver */
	if (sk_is_master) {
		err = ld->ops->schedule_load(ld, schedule);
		if (err) {
			kfree(tmp);
			return err;
		}
		ld->schedules[schedule->sched_id].driver_loaded = true;
	}

	/* reload frame descriptions, keeping unchanged frames */
	keep_ids = 0;
	for (i = 0; i <= LIN_ID_MASK; i++) {
		if (tmp[i].type != LIN_FRAME_TYPE_NONE)
			__set_bit(i, &keep_ids);
	}
	lin_desc_retract(ld, schedule->sched_id, keep_ids);
	lin_desc_commit(ld, sk, schedule->sched_id, tmp);
	kfree(tmp);

	/* Record which collision-resolving schedules this one references */
	for (i = 0; i < schedule->slot_count; i++) {
		const struct lin_schedule_slot *slot = &schedule->slots[i];
		unsigned int j, n;

		if (slot->type == LIN_SCHED_TYPE_EVENT)
			cr_refs |= BIT(slot->cr_sched_id);
		if (slot->type != LIN_SCHED_TYPE_UNCOND)
			uncond_only = false;

		/* frames with F_CR_EXTRA aren't associated frames */
		if (slot->flags & LIN_SCHED_SLOT_F_CR_EXTRA)
			continue;
		n = slot->type == LIN_SCHED_TYPE_EVENT ? 1 : slot->frame_count;
		for (j = 0; j < n; j++)
			__set_bit(slot->frames[j].id & LIN_ID_MASK, &associated_frame_ids);
	}
	ld->schedules[schedule->sched_id].cr_refs = cr_refs;
	ld->schedules[schedule->sched_id].associated_frame_ids = associated_frame_ids;

	if (uncond_only)
		ld->schedules[schedule->sched_id].uncond_only = true;
	else
		ld->schedules[schedule->sched_id].uncond_only = false;

	return 0;
}
EXPORT_SYMBOL(lin_schedule_load);

/**
 * lin_schedule_delete - remove a loaded schedule and frame descriptions refs
 * @dev:    the bound LIN interface
 * @sk:     socket that loaded @sched_id
 * @sched_id: sched_id of the schedule to delete
 *
 * Only the loading socket may remove its schedule. Removing a schedule drops
 * references to its frame descriptions and removes it from the driver (if
 * loaded). A schedule cannot be removed while it is active (stop first),
 * while another loaded schedule references it as a CR schedule
 * (drop the reference first), or while it describes a frame, or
 * establishes an event relationship over a frame, that is currently
 * published by any socket (unpublish first).
 *
 * Context: process context, ld->policy_lock held; may sleep.
 * Return:
 *  * %0           - deleted
 *  * %-EINVAL     - @sched_id out of range
 *  * %-ENOENT     - @sched_id is not loaded
 *  * %-EPERM      - @sk did not load @sched_id
 *  * %-EBUSY      - activated, CR-referenced, or publisher-pinned
 *  * %-EOPNOTSUPP - driver-forwarded sched_id but driver lacks the op
 *  * other < 0    - error from ops->schedule_delete
 */
int lin_schedule_delete(struct net_device *dev, struct sock *sk,
			u8 sched_id)
{
	struct lin_dev *ld = lin_get_ml_priv(dev);
	int err;

	might_sleep();

	lockdep_assert_held(&ld->policy_lock);

	if (sched_id >= LIN_SCHEDULES_MAX)
		return -EINVAL;
	if (!ld->schedules[sched_id].owner)
		return -ENOENT;

	/* only the owner may delete it's schedule */
	if (ld->schedules[sched_id].owner != sk)
		return -EPERM;
	/* cannot delete an active schedule */
	if (ld->active_schedule == sched_id)
		return -EBUSY;

	/* cannot delete a schedule that is referenced by another schedule */
	if (lin_sched_is_cr_referenced(ld, sched_id))
		return -EBUSY;

	/* cannot delete a schedule that has published frames */
	if (lin_sched_drops_published(ld, sched_id, NULL))
		return -EBUSY;

	/* nor one whose event relationships have published members */
	if (lin_sched_assoc_pinned(ld, sched_id, NULL))
		return -EBUSY;

	if (ld->schedules[sched_id].driver_loaded) {
		if (!ld->ops->schedule_delete)
			return -EOPNOTSUPP;
		err = ld->ops->schedule_delete(ld, sched_id);
		if (err)
			return err;
	}

	lin_desc_retract(ld, sched_id, 0);
	ld->schedules[sched_id].cr_refs = 0;
	ld->schedules[sched_id].uncond_only = false;
	ld->schedules[sched_id].driver_loaded = false;
	return 0;
}
EXPORT_SYMBOL(lin_schedule_delete);

/**
 * lin_schedule_activate - begin running a loaded schedule
 * @dev:    the bound LIN interface
 * @sk:     socket holding the master role
 * @sched_id: sched_id of the driver-loaded schedule to run
 *
 * Synchronously dispatches the swap via the driver's schedule_activate
 * op, which blocks until the previously-running schedule (if any) has
 * completed its in-flight slot and the new one is running.
 * Bounded by one slot duration (typically 10-50 ms).
 * Re-activating the currently active schedule has no effect.
 *
 * Context: process context, ld->policy_lock held; may sleep.
 * Return:
 *  * %0           - @sched_id is running (or already was)
 *  * %-EOPNOTSUPP - driver lacks the schedule_activate op
 *  * %-EPERM      - @sk does not hold the master role
 *  * %-EINVAL     - @sched_id out of range
 *  * %-ENOENT     - @sched_id is not a driver-loaded sched_id
 *  * other < 0    - error from ops->schedule_activate
 */
int lin_schedule_activate(struct net_device *dev, struct sock *sk,
			  u8 sched_id)
{
	struct lin_dev *ld = lin_get_ml_priv(dev);
	int err;

	might_sleep();

	lockdep_assert_held(&ld->policy_lock);

	if (!ld->ops->schedule_activate)
		return -EOPNOTSUPP;
	if (rcu_dereference_protected(ld->master_sk,
				      lockdep_is_held(&ld->policy_lock)) != sk)
		return -EPERM;
	if (sched_id >= LIN_SCHEDULES_MAX)
		return -EINVAL;
	if (!ld->schedules[sched_id].driver_loaded)
		return -ENOENT;

	/* reactivating the currently active schedule is a no-op */
	if (ld->active_schedule >= 0 &&
	    sched_id == (u8)ld->active_schedule)
		return 0;

	err = ld->ops->schedule_activate(ld, sched_id);
	if (err)
		return err;

	ld->active_schedule = sched_id;
	return 0;
}
EXPORT_SYMBOL(lin_schedule_activate);

/**
 * lin_schedule_stop - stop the currently-active schedule
 * @dev: the bound LIN interface
 * @sk:  socket holding the master role
 *
 * Synchronously stops schedule execution via the driver's schedule_stop
 * op and clears the active sched_id. The schedule stays loaded, it may be
 * re-activated, reloaded, or deleted afterwards. Idempotent: returns 0
 * when no schedule is active.
 *
 * Context: process context, ld->policy_lock held; may sleep.
 * Return:
 *  * %0           - stopped
 *  * %-EOPNOTSUPP - driver lacks the schedule_stop op
 *  * %-EPERM      - @sk does not hold the master role
 *  * other < 0    - error from ops->schedule_stop
 */
int lin_schedule_stop(struct net_device *dev, struct sock *sk)
{
	struct lin_dev *ld = lin_get_ml_priv(dev);
	int err;

	might_sleep();

	lockdep_assert_held(&ld->policy_lock);

	if (!ld->ops->schedule_stop)
		return -EOPNOTSUPP;
	/* only the master can stop the active schedule */
	if (rcu_dereference_protected(ld->master_sk,
				      lockdep_is_held(&ld->policy_lock)) != sk)
		return -EPERM;

	/* no active schedule */
	if (ld->active_schedule < 0)
		return 0;

	err = ld->ops->schedule_stop(ld);
	if (err)
		return err;

	ld->active_schedule = -1;
	return 0;
}
EXPORT_SYMBOL(lin_schedule_stop);

/**
 * lin_header_send - fire a single LIN header outside any schedule
 * @dev:    the bound LIN interface
 * @sk:     socket holding the master role
 * @lin_id: 6-bit frame ID
 * @data:   response payload bytes
 * @len:    payload length, 1..LIN_MAX_DLEN
 * @enh:    true for enhanced checksum, else classic checksum
 *
 * Emits a single header and its data payload to the bus. Read
 * transactions (a bare header answered by a publisher) land with the
 * LIN-TP layer.
 * Refused while a schedule is active (stop first) or if a publisher is
 * registered to the same ID (unpublish first). @sk must hold the master claim.
 *
 * Synchronous - blocks until the full frame slot completes on the wire, or
 * the driver returns an error (e.g. %-ETIMEDOUT).
 * On successful return the bus is idle.
 *
 * Context: process context, ld->policy_lock held; may sleep.
 * Return:
 *  * %0           - slot completed
 *  * %-EOPNOTSUPP - driver lacks the header_send op
 *  * %-EPERM      - @sk does not hold the master role
 *  * %-EINVAL     - out-of-range/reserved @lin_id, @len of 0 or
 *                   > LIN_MAX_DLEN, or @enh on a diagnostic ID
 *  * %-EBUSY      - a schedule is active, or @lin_id has a publisher
 *                   attached
 *  * other < 0    - error from ops->header_send (e.g. %-ETIMEDOUT)
 */
int lin_header_send(struct net_device *dev, struct sock *sk,
		    u8 lin_id, const u8 *data, u8 len, bool enh)
{
	struct lin_dev *ld = lin_get_ml_priv(dev);

	might_sleep();

	lockdep_assert_held(&ld->policy_lock);

	if (!ld->ops->header_send)
		return -EOPNOTSUPP;
	if (rcu_dereference_protected(ld->master_sk, lockdep_is_held(&ld->policy_lock)) != sk)
		return -EPERM;
	if (lin_id & ~LIN_ID_MASK)
		return -EINVAL;
	/* the payload is mandatory, header only read transactions land
	 * with the LIN-TP layer
	 */
	if (!len || len > LIN_MAX_DLEN)
		return -EINVAL;

	/* Diagnostic IDs require classic checksum, reserved IDs are rejected */
	if (lin_id == LIN_ID_DIAG_MASTER_REQ ||
	    lin_id == LIN_ID_DIAG_SLAVE_RESP) {
		if (enh)
			return -EINVAL;
	} else if (lin_id >= LIN_ID_RESERVED_FIRST) {
		return -EINVAL;
	}

	/* Reject if a schedule is active */
	if (ld->active_schedule >= 0)
		return -EBUSY;

	/* Reject if a publisher is registered to the same ID, published
	 * IDs are served by schedules
	 */
	if (rcu_dereference_protected(ld->desc[lin_id].pub_sk,
				      lockdep_is_held(&ld->policy_lock)))
		return -EBUSY;

	return ld->ops->header_send(ld, lin_id, data, len, enh);
}
EXPORT_SYMBOL(lin_header_send);

/**
 * lin_wakeup_send - request a bus wakeup on a LIN interface
 * @dev: the bound LIN interface
 *
 * Requests a wakeup pulse on the bus to wake sleeping nodes on drivers
 * that support it. The driver must advertise LIN_CAP_WAKEUP when it
 * implements the wakeup_send op. The LIN spec calls for a dominant
 * pulse which may repeat. Actual wakeup pulse shape is implementation
 * specific.
 *
 * Any node is allowed to wake the bus, no master claim is required.
 * The bus must be idle (typically asleep) to issue a wakeup pulse.
 * Refused while a schedule is active.
 *
 * Asynchronous: returns once the driver has accepted the request. The
 * driver retries the pulse in the background per spec, aborting the
 * moment the bus answers; the outcome reaches subscribers via the RX
 * path as LIN_F_WAKEUP (bus awake) or LIN_F_WAKEUP_FAILED (retries
 * exhausted unanswered).
 *
 * Context: process context, ld->policy_lock held; may sleep.
 * Return:
 *  * %0           - wakeup sequence requested
 *  * %-EOPNOTSUPP - driver does not advertise LIN_CAP_WAKEUP
 *  * %-EBUSY      - a schedule is currently active
 *  * other < 0    - error from ops->wakeup_send
 */
int lin_wakeup_send(struct net_device *dev)
{
	struct lin_dev *ld = lin_get_ml_priv(dev);

	might_sleep();

	lockdep_assert_held(&ld->policy_lock);

	if (!(ld->caps & LIN_CAP_WAKEUP) || !ld->ops->wakeup_send)
		return -EOPNOTSUPP;

	/* reject if a schedule is active */
	if (ld->active_schedule >= 0)
		return -EBUSY;

	return ld->ops->wakeup_send(ld);
}
EXPORT_SYMBOL(lin_wakeup_send);
