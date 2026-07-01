// SPDX-License-Identifier: GPL-2.0
/*
 * drivers/net/lin/dev/sched.c - LIN master schedule engine state.
 *
 * Author: Kyle Bader <kyle.bader94@gmail.com>
 * Copyright (c) 2026 Kyle Bader
 */

#include <linux/export.h>
#include <linux/ktime.h>
#include <linux/slab.h>

#include <linux/lin/sched.h>

/**
 * lin_scheduler_init - initialise per interface scheduler.
 * @scheduler: scheduler to initialise. Caller must zero the struct before
 *             invocation.
 *
 * Sets @active and @saved_sched_id to -1, initialises @switch_done.
 * No schedules are loaded, @schedules[] is all NULL.
 *
 * Context: Process context (at setup, before the schedulers kthread runs).
 *          Does not sleep.
 */
void lin_scheduler_init(struct lin_scheduler *scheduler)
{
	scheduler->active = -1;
	scheduler->saved_sched_id = -1;
	init_completion(&scheduler->switch_done);
}
EXPORT_SYMBOL_GPL(lin_scheduler_init);

/**
 * lin_scheduler_destroy - free all loaded schedules.
 * @scheduler: scheduler to free schedules from.
 *
 * Frees every non-NULL @schedules[sched_id] and sets them all to NULL. Called
 * at link teardown.
 *
 * Context: Process context (at teardown, with the scheduler stopped).
 *          Does not sleep.
 */
void lin_scheduler_destroy(struct lin_scheduler *scheduler)
{
	unsigned int i;

	for (i = 0; i < LIN_SCHEDULES_MAX; i++) {
		kfree(scheduler->schedules[i]);
		scheduler->schedules[i] = NULL;
	}
}
EXPORT_SYMBOL_GPL(lin_scheduler_destroy);

/**
 * lin_scheduler_load - install or replace a schedule to a scheduler.
 * @scheduler: scheduler which contains the schedule.
 * @copy: deep copy of the schedule, allocated by the caller.
 *        @copy->sched_id picks the slot. On success, @scheduler takes ownership,
 *        the replaced schedule (if any) is returned to the
 *        caller for kfree outside the lock.
 *
 * The caller is responsible for kfreeing the returned schedule pointer outside
 * the lock.
 *
 * Context: Caller holds the driver's spinlock.
 * Return: the replaced schedule's pointer, or NULL when the schedule identifier
 *         was previously empty.
 */
struct lin_schedule *
lin_scheduler_load(struct lin_scheduler *scheduler, struct lin_schedule *copy)
{
	struct lin_schedule *old = scheduler->schedules[copy->sched_id];

	scheduler->schedules[copy->sched_id] = copy;
	return old;
}
EXPORT_SYMBOL_GPL(lin_scheduler_load);

/**
 * lin_scheduler_remove - remove a loaded schedule from a scheduler.
 * @scheduler: scheduler which contains the schedule.
 * @sched_id: schedule identifier (0..LIN_SCHEDULES_MAX-1).
 *
 * Used by lin_dev_ops.schedule_delete and at teardown. The caller
 * kfrees the returned schedule pointer outside the lock.
 *
 * Context: Caller holds the driver's spinlock.
 * Return: the removed schedule's pointer, or NULL when the slot was empty.
 */
struct lin_schedule *
lin_scheduler_remove(struct lin_scheduler *scheduler, u8 sched_id)
{
	struct lin_schedule *old = scheduler->schedules[sched_id];

	scheduler->schedules[sched_id] = NULL;
	return old;
}
EXPORT_SYMBOL_GPL(lin_scheduler_remove);

/**
 * lin_scheduler_stop - stop the scheduler and clear state.
 * @scheduler: scheduler to stop
 *
 * Clears LIN_SCHED_F_RUNNING, sets @active to -1, drops any pending
 * deferred activate request and event divert state. Used by
 * lin_dev_ops.schedule_stop and on master release.
 *
 * Context: Caller holds the driver's spinlock.
 */
void lin_scheduler_stop(struct lin_scheduler *scheduler)
{
	clear_bit(LIN_SCHED_F_RUNNING, &scheduler->flags);
	scheduler->active = -1;
	scheduler->switch_req = false;
	scheduler->diverted = false;
}
EXPORT_SYMBOL_GPL(lin_scheduler_stop);

/**
 * lin_scheduler_switch_active - apply a deferred schedule switch request.
 * @scheduler: state.
 *
 * If @switch_req is set, switches @active to @switch_to, resets
 * @slot to 0, clears event divert state, and signals @switch_done.
 * No-op when @switch_req is clear. Called from the kthread at the
 * top of an idle slot evaluation.
 *
 * Context: Process context (kthread), caller holds the driver's spinlock.
 */
void lin_scheduler_switch_active(struct lin_scheduler *scheduler)
{
	if (!scheduler->switch_req)
		return;
	scheduler->active = scheduler->switch_to;
	scheduler->slot = 0;
	scheduler->switch_req = false;
	scheduler->diverted = false;
	complete(&scheduler->switch_done);
}
EXPORT_SYMBOL_GPL(lin_scheduler_switch_active);

/**
 * lin_scheduler_due_slot - the active schedule's slot to fire now.
 * @scheduler: state.
 *
 * Returns the active schedule's current slot once the @next_slot boundary
 * has elapsed.
 *
 * Context: Process context (kthread), caller holds the driver's spinlock.
 * Return: the slot to fire, or NULL if no slot is due.
 */
const struct lin_schedule_slot *
lin_scheduler_due_slot(struct lin_scheduler *scheduler)
{
	const struct lin_schedule *active;

	if (!test_bit(LIN_SCHED_F_RUNNING, &scheduler->flags) ||
	    scheduler->active < 0)
		return NULL;

	active = scheduler->schedules[scheduler->active];
	if (!active)
		return NULL;

	if (ktime_after(scheduler->next_slot, ktime_get()))
		return NULL;

	return &active->slots[scheduler->slot];
}
EXPORT_SYMBOL_GPL(lin_scheduler_due_slot);

/* Resume the previous active schedule after a collision resolution schedule
 * has completed.
 */
static void lin_scheduler_resume_diverted(struct lin_scheduler *scheduler)
{
	scheduler->active = scheduler->saved_sched_id;
	scheduler->slot = scheduler->saved_slot;
	scheduler->diverted = false;
}

/**
 * lin_scheduler_advance - move the active schedule to the next slot.
 * @scheduler: state.
 *
 * Called after the current slots frame was sent. Arms @next_slot one slot
 * duration out, then advances the schedule to the next slot. At the end of
 * the schedule it wraps to the beginning, and after a collision resolution
 * schedule diversion it restores the previous active schedule.
 *
 * Context: Process context (kthread), caller holds the driver's spinlock.
 */
void lin_scheduler_advance(struct lin_scheduler *scheduler)
{
	const struct lin_schedule *active = scheduler->schedules[scheduler->active];
	const struct lin_schedule_slot *slot = &active->slots[scheduler->slot];
	ktime_t dur = lin_schedule_slot_duration(active, slot);

	scheduler->next_slot = ktime_add(ktime_get(), dur);

	if (++scheduler->slot < active->slot_count)
		return;

	if (scheduler->diverted)
		lin_scheduler_resume_diverted(scheduler);
	else
		scheduler->slot = 0;
}
EXPORT_SYMBOL_GPL(lin_scheduler_advance);

/**
 * lin_schedule_slot_duration - slot duration
 * @schedule: schedule being walked.
 * @slot: slot being fired.
 *
 * Falls back to 5 ms when both @slot_us and @default_slot_us are zero
 * (defensive, the LIN core's schedule validator rejects this case at
 * load).
 *
 * Context: Any context. Does not sleep.
 * Return: the slot duration.
 */
ktime_t lin_schedule_slot_duration(const struct lin_schedule *schedule,
				   const struct lin_schedule_slot *slot)
{
	u32 us = slot->slot_us ? slot->slot_us : schedule->default_slot_us;

	/* defensive fallback, core rejects 0 slot durations */
	if (WARN_ON_ONCE(!us))
		us = 5000;

	return us_to_ktime(us);
}
EXPORT_SYMBOL_GPL(lin_schedule_slot_duration);
