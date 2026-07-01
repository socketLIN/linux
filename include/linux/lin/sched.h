/* SPDX-License-Identifier: GPL-2.0 */
/*
 * linux/lin/sched.h - master schedule engine state (lin-dev).
 *
 * Author: Kyle Bader <kyle.bader94@gmail.com>
 * Copyright (c) 2026 Kyle Bader
 */

#ifndef _LIN_SCHED_H
#define _LIN_SCHED_H

#include <linux/completion.h>
#include <linux/ktime.h>
#include <linux/types.h>
#include <linux/lin.h>
#include <uapi/linux/lin/bus.h>

#define LIN_SCHED_F_MASTER_RUNNING	0 /* master role is claimes */
#define LIN_SCHED_F_RUNNING		1 /* a schedule is active */
#define LIN_SCHED_F_HDR_REQ		2 /* header_send() requested */
#define LIN_SCHED_F_HDR_DONE		3 /* header_send() complete */

/**
 * struct lin_scheduler - master schedule engine state.
 * @schedules: loaded schedules indexed by sched_id.
 * @active: sched_id of the currently-cycling schedule (-1 when none).
 * @slot: index of the next slot to evaluate in @schedules[@active].
 * @next_slot: slot deadline.
 * @switch_req: a deferred activate request is pending and will be applied
 *                at the next slot boundary.
 * @switch_to: sched_id to switch to when @switch_req fires.
 * @switch_done: completion signalled after applying a deferred activate.
 * @diverted: the active schedule is currently diverted to a collision
 *            resolution schedule. The active schedule will continue after
 *            the CR schedule completes.
 * @saved_sched_id: sched_id to resume when the CR schedule completes.
 * @saved_slot: slot to resume at when the CR schedule completes.
 * @hdr_id: header_send() target ID.
 * @hdr_data: header_send() payload.
 * @hdr_len: header_send() payload length (0 = caller supplied no data).
 * @hdr_enhanced: checksum class for the header_send() frame.
 * @hdr_status: -EINPROGRESS while parked, -ECANCELED if master
 *              released, 0 on success, -errno otherwise.
 * @flags: LIN_SCHED_F_* atomic bits.
 */
struct lin_scheduler {
	struct lin_schedule	*schedules[LIN_SCHEDULES_MAX];
	int			active;
	unsigned int		slot;
	ktime_t			next_slot;

	bool			switch_req;
	u8			switch_to;
	struct completion	switch_done;

	bool			diverted;
	int			saved_sched_id;
	unsigned int		saved_slot;

	u8			hdr_id;
	u8			hdr_data[LIN_MAX_DLEN];
	u8			hdr_len;
	bool			hdr_enhanced;
	int			hdr_status;

	unsigned long		flags;
};

void lin_scheduler_init(struct lin_scheduler *scheduler);

void lin_scheduler_destroy(struct lin_scheduler *scheduler);

void lin_scheduler_stop(struct lin_scheduler *scheduler);

void lin_scheduler_switch_active(struct lin_scheduler *scheduler);

struct lin_schedule *
lin_scheduler_load(struct lin_scheduler *scheduler, struct lin_schedule *copy);

struct lin_schedule *
lin_scheduler_remove(struct lin_scheduler *scheduler, u8 sched_id);

const struct lin_schedule_slot *
lin_scheduler_due_slot(struct lin_scheduler *scheduler);

void lin_scheduler_advance(struct lin_scheduler *scheduler);

ktime_t lin_schedule_slot_duration(const struct lin_schedule *schedule,
				   const struct lin_schedule_slot *slot);

#endif /* _LIN_SCHED_H */
