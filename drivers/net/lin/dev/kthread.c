// SPDX-License-Identifier: GPL-2.0
/*
 * drivers/net/lin/dev/kthread.c - LIN schedule kthread driver.
 *
 * Author: Kyle Bader <kyle.bader94@gmail.com>
 * Copyright (c) 2026 Kyle Bader
 */

#include <linux/delay.h>
#include <linux/errno.h>
#include <linux/export.h>
#include <linux/hrtimer.h>
#include <linux/kthread.h>
#include <linux/ktime.h>
#include <linux/netdevice.h>
#include <linux/sched.h>
#include <linux/sched/types.h>
#include <linux/spinlock.h>
#include <linux/string.h>
#include <linux/wait.h>

#include <linux/lin.h>
#include <linux/lin/bus.h>
#include <linux/lin/resp.h>
#include <linux/lin/sched.h>
#include <linux/lin/uart.h>

#include <uapi/linux/lin/error.h>


/**
 * stage_frame_tx - stage a header (and optional publisher response) for tx.
 * @u:          uart state.
 * @id:         6-bit frame ID driven in the header.
 * @data:       the response this socket publishes for @id, or NULL
 *              when this master only sends a header (a slave responds).
 * @len:        the length of @data, 1..LIN_MAX_DLEN, or 0
 *              when this master only sends a header (a slave responds).
 * @resp_len:   for the slave response case, the response length the
 *              master expects back (1..LIN_MAX_DLEN). 0 = unknown, fall
 *              back to permissive collection. Ignored when we publish
 *              the response.
 * @is_cs_enhanced: checksum model for the frame. The model we emit when
 *              we publish, or the model we validate the slave's response
 *              against when we receive a response.
 * @is_response_local: the response is a local publisher's emission
 *              (tagged LIN_OWNER_PUBLISHER at delivery).
 *
 * Stages the frame into @u->frame, the next kthread tick drives the
 * wire.
 *
 * Context: Caller holds @u->lock.
 * Return: 0, or -EINVAL when @id or @len is out of range.
 */
static int stage_frame_tx(struct lin_uart *u, u8 id,
			  const u8 *data, u8 len, u8 resp_len,
			  bool is_cs_enhanced, bool is_response_local)
{
	lin_uart_reset_frame(u);

	if (lin_uart_setup_frame(u, is_cs_enhanced, id, data, len) < 0)
		return -EINVAL;

	u->frame.id_to_send = true;
	u->frame.data_to_send = !!data;
	u->frame.id = id;
	u->frame.is_header_local = true;
	u->frame.is_response_local = is_response_local;
	u->frame.is_cs_enhanced = is_cs_enhanced;

	if (data) {
		/* we publish the response */
		u->frame.rx_len_known = (len > 0);
	} else {
		/* we receive the response. Use strict size when known,
		 * otherwise fallback to permissive length.
		 */
		u->frame.rx_len_known = (resp_len > 0);
		if (resp_len > 0)
			u->frame.rx_lim = LIN_UART_BUFF_DATA + resp_len + 1;
	}

	u->dev->stats.tx_packets++;
	u->dev->stats.tx_bytes += len;
	return 0;
}

/**
 * stage_slot - stage the due slot's frame.
 * @u:    uart state.
 * @slot: the due schedule slot.
 *
 * stage either:
 *  - the slot's frame for UNCOND/DIAG
 *  - the first dirty publisher for SPORADIC
 *  - or the trigger poll for EVENT.
 *
 * Context: Caller holds @u->lock
 * Return:  true when a frame was staged, false when the slot stays silent.
 */
static bool stage_slot(struct lin_uart *u, const struct lin_schedule_slot *slot)
{
	struct lin_resp_entry resp;
	u8 id;

	switch (slot->type) {
	case LIN_SCHED_TYPE_UNCOND:
	case LIN_SCHED_TYPE_DIAG: {
		const struct lin_slot_frame *f = &slot->frames[0];

		/* Diagnostic frames always use the classic checksum */
		bool is_cs_enh = slot->type != LIN_SCHED_TYPE_DIAG &&
				(f->flags & LIN_F_CHK_ENH);

		id = f->id & LIN_ID_MASK;

		/* publish the response ourself if it is registered */
		if (lin_resp_consume(u->resp, id, &resp)) {
			return stage_frame_tx(u, id, resp.data, resp.len,
					      0, resp.is_cs_enhanced,
					      true) == 0;
		}
		/* no local publisher, tx header and let the slave respond */
		return stage_frame_tx(u, id, NULL, 0, f->dlc, is_cs_enh,
				      false) == 0;
	}

	case LIN_SCHED_TYPE_SPORADIC: {
		u8 ids[LIN_SLOT_MAX_FRAMES];
		unsigned int i;

		/* publish first dirty sporadic frame */
		for (i = 0; i < slot->frame_count; i++)
			ids[i] = slot->frames[i].id;
		id = lin_resp_pick_dirty(u->resp, ids,
					 slot->frame_count, &resp);
		if (id == LIN_ID_NONE)
			return false;
		return stage_frame_tx(u, id, resp.data, resp.len,
				      0, resp.is_cs_enhanced, true) == 0;
	}

	case LIN_SCHED_TYPE_EVENT: {
		const struct lin_slot_frame *f = &slot->frames[0];
		u8 trigger = f->id & LIN_ID_MASK;

		/* event triggered frames are always remote responses*/
		return stage_frame_tx(u, trigger, NULL, 0, f->dlc,
				      f->flags & LIN_F_CHK_ENH,
				      false) == 0;
	}

	default:
		return false;
	}
}

/* Sleep until the nearest pending deadline, a wakeable bit asserts,
 * or kthread_stop.
 */
static void kthread_wait(struct lin_uart *u)
{
	ktime_t now = ktime_get();
	ktime_t deadline = ktime_add_ms(now, 1000);	/* max sleep 1s */
	ktime_t rem;

	/* sleep until next slot */
	if (test_bit(LIN_SCHED_F_RUNNING, &u->scheduler->flags) &&
	    ktime_before(u->scheduler->next_slot, deadline))
		deadline = u->scheduler->next_slot;
	/* sleep until next wake pulse */
	if (u->wake_pending && ktime_before(u->wake_next, deadline))
		deadline = u->wake_next;
	/* sleep until deadline for bus activity (auto sleep transition)*/
	if (u->sleep_state == LIN_BUS_AWAKE &&
	    ktime_before(u->sleep_deadline, deadline))
		deadline = u->sleep_deadline;

	if (!ktime_after(deadline, now))
		return;	/* a deadline is already due */

	rem = ktime_sub(deadline, now);

	wait_event_hrtimeout(*u->wq,
		kthread_should_stop() ||
		test_bit(LIN_UART_F_RXEVENT, &u->flags) ||
		test_bit(LIN_UART_F_TXEVENT, &u->flags) ||
		test_bit(LIN_UART_F_TMOUTEVENT, &u->flags) ||
		test_bit(LIN_UART_F_ERROR, &u->flags) ||
		test_bit(LIN_UART_F_WAKE_RQ, &u->flags) ||
		test_bit(LIN_UART_F_WAKE_SEEN, &u->flags) ||
		test_bit(LIN_UART_F_SLEEP_RQ, &u->flags) ||
		test_bit(LIN_SCHED_F_HDR_REQ, &u->scheduler->flags) ||
		/* a slot that came due while parked must fire now */
		(test_bit(LIN_SCHED_F_RUNNING, &u->scheduler->flags) &&
		 !ktime_after(u->scheduler->next_slot, ktime_get())) ||
		u->state == LIN_UART_ID_RECEIVED,
		rem);
}

/* Complete a header_send() request and wake the wq.
 * no-op if no header_send() is pending.
 *
 * Context: Caller holds @u->lock.
 */
static void kthread_hdr_req_complete(struct lin_uart *u, int status)
{
	if (!test_and_clear_bit(LIN_SCHED_F_HDR_REQ, &u->scheduler->flags) &&
	    u->scheduler->hdr_status != -EINPROGRESS)
		return;
	u->scheduler->hdr_status = status;
	set_bit(LIN_SCHED_F_HDR_DONE, &u->scheduler->flags);
	wake_up(u->wq);
}

/* surface the underlying UARTs break_ctl failure */
static void kthread_break_failed(struct lin_uart *u)
{
	unsigned long flags;

	u->dev->stats.tx_errors++;
	lin_uart_deliver_event(u, u->frame.id, LIN_F_ERR, LIN_ERR_SYNC);
	lin_uart_reset_frame(u);
	u->state = LIN_UART_IDLE;

	spin_lock_irqsave(u->lock, flags);
	kthread_hdr_req_complete(u, -EIO);
	spin_unlock_irqrestore(u->lock, flags);
}

/* stage the next frame and send break */
static void kthread_step_master(struct lin_uart *u)
{
	struct lin_scheduler *sch = u->scheduler;
	bool hdr_staged = false;
	unsigned long flags;

	spin_lock_irqsave(u->lock, flags);

	if (!test_bit(LIN_SCHED_F_MASTER_RUNNING, &sch->flags))
		goto out_unlock;

	lin_scheduler_switch_active(sch);

	if (test_bit(LIN_SCHED_F_HDR_REQ, &sch->flags)) {
		clear_bit(LIN_SCHED_F_HDR_REQ, &sch->flags);
		/* header_send always carries its payload (the core
		 * rejects len 0), so the response bytes are locally
		 * sourced and the delivery tags the frame MASTER and
		 * PUBLISHER like any published answer.
		 */
		if (stage_frame_tx(u, sch->hdr_id, sch->hdr_data,
				   sch->hdr_len, 0, sch->hdr_enhanced,
				   true) < 0) {
			kthread_hdr_req_complete(u, -EINVAL);
			spin_unlock_irqrestore(u->lock, flags);
			return;
		}
		hdr_staged = true;
	} else {
		const struct lin_schedule_slot *slot;
		bool staged;

		slot = lin_scheduler_due_slot(sch);
		if (!slot)
			goto out_unlock;

		staged = stage_slot(u, slot);
		lin_scheduler_advance(sch);
		if (!staged)
			goto out_unlock;
	}
	spin_unlock_irqrestore(u->lock, flags);

	if ((test_bit(LIN_SCHED_F_RUNNING, &sch->flags) || hdr_staged) &&
	    u->frame.id_to_send) {
		if (lin_uart_send_break(u) < 0)
			kthread_break_failed(u);
	}
	return;

out_unlock:
	spin_unlock_irqrestore(u->lock, flags);
}

/* True when the master frame currently in flight is an event trigger header */
static bool kthread_cur_is_event(struct lin_uart *u,
				 struct lin_frame_desc *con)
{
	return u->frame.is_header_local &&
	       lin_desc_get(u->dev, u->frame.id, con) &&
	       con->type == LIN_FRAME_TYPE_EVENT_HEADER;
}

/* Divert the scheduler to handle an event collision */
static void kthread_event_divert(struct lin_uart *u, u8 trigger, u8 cr_sched_id)
{
	lin_uart_deliver_event(u, trigger, LIN_F_EVENT_COLLISION, 0);
	if (!test_bit(LIN_SCHED_F_RUNNING, &u->scheduler->flags))
		return;
	if (u->scheduler->diverted)
		return;
	u->scheduler->saved_sched_id = u->scheduler->active;
	u->scheduler->saved_slot = u->scheduler->slot;
	u->scheduler->active = cr_sched_id;
	u->scheduler->slot = 0;
	u->scheduler->diverted = true;
}

/* Handle LIN_UART_F_ERROR and event frame collision resolution diversion */
static void kthread_handle_error(struct lin_uart *u)
{
	struct lin_frame_desc desc;
	unsigned long flags, us;
	bool is_event = false;
	u8 ev_trigger = 0, ev_cr = 0;

	hrtimer_cancel(&u->rx_timer);
	if (u->state != LIN_UART_IDLE) {
		u32 err = READ_ONCE(u->rx_err);

		if (kthread_cur_is_event(u, &desc)) {
			is_event = true;
			ev_trigger = u->frame.id;
			ev_cr = desc.cr_sched_id;
		} else {
			if (err == LIN_ERR_DEV)
				u->dev->stats.rx_over_errors++;
			else
				u->dev->stats.rx_frame_errors++;
			u->dev->stats.rx_errors++;
			lin_uart_deliver_event(u, u->frame.id, LIN_F_ERR,
					       err ? err : LIN_ERR_BUS);
		}
	}

	/* wait for frame to finish so the error isn't recounted */
	us = (1000000UL * 10 * 10) / u->baud;
	usleep_range(us, us + 50);
	lin_uart_reset_frame(u);
	u->state = LIN_UART_IDLE;

	spin_lock_irqsave(u->lock, flags);
	if (is_event)
		kthread_event_divert(u, ev_trigger, ev_cr);
	kthread_hdr_req_complete(u, -EIO);
	spin_unlock_irqrestore(u->lock, flags);
}

/* rx_timer timeout fired
 * - master in flight = slave silent, report NO_RESPONSE.
 * - slave observe = unknown length frame ended, deliver it.
 */
static void kthread_handle_timeout(struct lin_uart *u)
{
	u8 *resp = u->frame.rx_buff + LIN_UART_BUFF_DATA;
	struct lin_frame_desc con;
	unsigned long flags;
	int resp_len;

	hrtimer_cancel(&u->rx_timer);

	spin_lock_irqsave(u->lock, flags);
	resp_len = u->frame.rx_cnt - LIN_UART_BUFF_DATA;

	if (u->frame.is_header_local) {
		/* silence after an event header is the normal "no event"
		 * outcome, every other frame type owes a response
		 */
		if (!kthread_cur_is_event(u, &con)) {
			u->dev->stats.rx_errors++;
			if (u->frame.rx_len_known && resp_len > 0)
				lin_uart_deliver_event_data(u, u->frame.id,
							    LIN_F_ERR,
							    LIN_ERR_DLC,
							    resp, resp_len);
			else
				lin_uart_deliver_event(u, u->frame.id,
						       LIN_F_ERR,
						       LIN_ERR_NO_RESPONSE);
		}
		lin_uart_reset_frame(u);
		u->state = LIN_UART_IDLE;
	} else if (!u->frame.rx_len_known && resp_len > 0) {
		lin_uart_slave_finish_rx(u);	/* observed frame ended */
	} else if (u->frame.header_received && resp_len > 0) {
		/* short response to a remote header */
		u->dev->stats.rx_errors++;
		lin_uart_deliver_event_data(u, u->frame.id, LIN_F_ERR,
					    LIN_ERR_DLC, resp, resp_len);
		lin_uart_reset_frame(u);
	}

	kthread_hdr_req_complete(u, 0);
	spin_unlock_irqrestore(u->lock, flags);
}

/* reset current frame and divert to CR resolution if needed */
static void kthread_master_frame_done(struct lin_uart *u, bool divert,
				      u8 trigger, u8 cr)
{
	unsigned long flags;

	spin_lock_irqsave(u->lock, flags);
	if (divert)
		kthread_event_divert(u, trigger, cr);
	lin_uart_reset_frame(u);
	u->frame.rx_expect = LIN_UART_BUFF_ID + 1;
	u->state = LIN_UART_IDLE;
	kthread_hdr_req_complete(u, 0);
	spin_unlock_irqrestore(u->lock, flags);
}

/* Drive the frame state machine forward by one tick */
static void kthread_step_state(struct lin_uart *u)
{
	switch (u->state) {
	case LIN_UART_IDLE:
		break;

	case LIN_UART_BREAK_SENT:
		u->state = LIN_UART_ID_SENT;
		lin_uart_send_tx_buff(u);
		break;

	case LIN_UART_ID_SENT:
		hrtimer_cancel(&u->rx_timer);
		u->frame.id_to_send = false;
		if (u->frame.data_to_send) {
			lin_uart_send_tx_buff(u);
			u->frame.rx_expect = u->frame.tx_lim;
			u->state = LIN_UART_RESPONSE_SENT;
		} else {
			if (u->frame.rx_len_known)
				u->frame.rx_expect = u->frame.rx_lim;
			else
				u->frame.rx_expect = LIN_UART_BUFF_DATA + 2;
			u->state = LIN_UART_RESPONSE_WAIT;
		}
		hrtimer_start(&u->rx_timer,
			      ktime_add(ktime_get(), u->rx_timer_timeout),
			      HRTIMER_MODE_ABS);
		break;

	case LIN_UART_RESPONSE_WAIT: {
		struct lin_frame_desc desc = {};
		u8 *resp = u->frame.rx_buff + LIN_UART_BUFF_DATA;
		u8 id = u->frame.id;
		bool is_event, valid;
		int surplus = 0;
		int len;

		if (u->frame.rx_cnt < u->frame.rx_expect)
			return;
		hrtimer_cancel(&u->rx_timer);

		/* surplus bytes are a dlc violation or an event frame collision */
		if (u->frame.rx_len_known && u->frame.rx_cnt > u->frame.rx_expect) {
			surplus = u->frame.rx_cnt - u->frame.rx_expect;
			u->frame.rx_cnt = u->frame.rx_expect;
		}

		is_event = kthread_cur_is_event(u, &desc);
		valid = lin_uart_rx_validate(u, true) == 0;
		len = u->frame.rx_cnt - LIN_UART_BUFF_DATA - 1;

		if (valid && !surplus) {
			lin_uart_deliver_rx(u);
		} else if (!is_event) {
			/* overlength is a DLC violation, deliver error */
			u32 err = 0;

			if (surplus)
				err |= LIN_ERR_DLC;
			if (!valid) {
				err |= LIN_ERR_CHECKSUM;
				u->dev->stats.rx_crc_errors++;
			}
			u->dev->stats.rx_errors++;
			lin_uart_deliver_event_data(u, id, LIN_F_ERR, err,
						    resp, len);
		}
		bool should_divert = is_event && (!valid || surplus);

		kthread_master_frame_done(u, should_divert, id, desc.cr_sched_id);
		break;
	}

	case LIN_UART_ID_RECEIVED: {
		u8 id = u->frame.rx_buff[LIN_UART_BUFF_ID] & LIN_ID_MASK;
		u8 asc_ids[LIN_ID_MASK + 1];
		unsigned int asc_count;
		struct lin_resp_entry resp;
		bool publish = false;
		u8 resp_id = LIN_ID_NONE;
		unsigned long flags;

		asc_count = lin_desc_associated_frames(u->dev, id, asc_ids,
						       ARRAY_SIZE(asc_ids));

		spin_lock_irqsave(u->lock, flags);
		if (asc_count) {
			/* event triggered frame - get response */
			resp_id = lin_resp_pick_dirty(u->resp, asc_ids,
						      asc_count, &resp);
		} else if (lin_resp_consume(u->resp, id, &resp)) {
			/* unconditional frame */
			resp_id = id;
		}

		if (resp_id != LIN_ID_NONE && resp.len) {
			u->frame.id = resp_id;
			u->frame.is_response_local = true;
			u->frame.is_header_local = false;
			u->frame.is_cs_enhanced = resp.is_cs_enhanced;
			if (lin_uart_setup_frame(u, resp.is_cs_enhanced, id,
						 resp.data, resp.len) == 0) {
				u->frame.rx_expect = u->frame.tx_lim;
				u->frame.data_to_send = true;
				u->frame.rx_len_known = true;
				u->frame.tx_cnt = LIN_UART_BUFF_DATA;
				u->dev->stats.tx_packets++;
				u->dev->stats.tx_bytes += resp.len;
				publish = true;
			}
		}
		spin_unlock_irqrestore(u->lock, flags);

		if (publish) {
			lin_uart_send_tx_buff(u);
			hrtimer_start(&u->rx_timer,
				      ktime_add(ktime_get(),
						u->rx_timer_timeout),
				      HRTIMER_MODE_ABS);
		}
		u->state = LIN_UART_IDLE;
		break;
	}

	case LIN_UART_RESPONSE_SENT: {
		struct lin_frame_desc con;
		unsigned long flags;
		bool corrupted;

		if (u->frame.rx_cnt < u->frame.tx_lim)
			return;
		hrtimer_cancel(&u->rx_timer);

		/* read back tx bytes for validation */
		corrupted = memcmp(u->frame.tx_buff + LIN_UART_BUFF_DATA,
				   u->frame.rx_buff + LIN_UART_BUFF_DATA,
				   u->frame.tx_lim - LIN_UART_BUFF_DATA) != 0;
		if (corrupted) {
			u->dev->stats.tx_errors++;
			if (u->frame.is_response_local && u->frame.id != LIN_ID_NONE) {
				spin_lock_irqsave(u->lock, flags);
				/* corrupted event frames get marked dirty */
				lin_resp_mark_dirty(u->resp, u->frame.id);
				spin_unlock_irqrestore(u->lock, flags);

				if (!kthread_cur_is_event(u, &con)) {
					const u8 *resp = u->frame.rx_buff +
							 LIN_UART_BUFF_DATA;
					int rlen = u->frame.rx_cnt -
						   LIN_UART_BUFF_DATA - 1;

					lin_uart_deliver_event_data(u, u->frame.id,
								    LIN_F_ERR,
								    LIN_ERR_TX_READBACK,
								    resp, rlen);
				}
			}
		} else {
			lin_uart_deliver_rx(u);
		}
		kthread_master_frame_done(u, false, 0, 0);
		break;
	}
	}
}

/* bus awake. mark awake and restart the inactivity clock. */
static void bus_awake(struct lin_uart *u, ktime_t now)
{
	WRITE_ONCE(u->sleep_state, LIN_BUS_AWAKE);
	u->sleep_deadline = ktime_add_ns(now, LIN_BUS_IDLE_SLEEP_NS);
}

/* step the sleep state logic */
static void kthread_step_sleep_state(struct lin_uart *u, bool rx_activity)
{
	ktime_t now = ktime_get();
	bool bus_active = rx_activity || u->state != LIN_UART_IDLE;

	/* abort when the master role is released or the link goes down */
	if (test_and_clear_bit(LIN_UART_F_WAKE_ABORT, &u->flags)) {
		clear_bit(LIN_UART_F_WAKE_RQ, &u->flags);
		if (u->wake_pending) {
			WRITE_ONCE(u->wake_pending, false);
			WRITE_ONCE(u->sleep_state, LIN_BUS_SLEEP);
		}
	}

	/* wake on bus traffic */
	if (test_and_clear_bit(LIN_UART_F_WAKE_SEEN, &u->flags) &&
	    u->sleep_state == LIN_BUS_SLEEP && !u->wake_pending) {
		bus_awake(u, now);
		lin_uart_deliver_event(u, LIN_ID_NONE, LIN_F_WAKEUP, 0);
	}

	/* sleep on command */
	if (test_and_clear_bit(LIN_UART_F_SLEEP_RQ, &u->flags) &&
	    u->sleep_state == LIN_BUS_AWAKE) {
		WRITE_ONCE(u->sleep_state, LIN_BUS_SLEEP);
		lin_uart_deliver_event(u, LIN_ID_NONE, LIN_F_SLEEP, 0);
	}

	/* begin a new wakeup sequence */
	if (test_and_clear_bit(LIN_UART_F_WAKE_RQ, &u->flags) &&
	    !u->wake_pending) {
		WRITE_ONCE(u->wake_pending, true);
		bus_awake(u, now);
		u->wake_pulses = 0;
		u->wake_next = now;	/* first signal is due immediately */
		lin_uart_deliver_event(u, LIN_ID_NONE, LIN_F_WAKEUP, 0);
	}

	/* drive a wakeup sequence */
	if (u->wake_pending) {
		bool pulse_due = !ktime_before(now, u->wake_next);

		if (bus_active) {
			WRITE_ONCE(u->wake_pending, false);
			bus_awake(u, now);
		} else if (pulse_due &&
			   u->wake_pulses >= LIN_WAKE_PULSES_PER_CLUSTER) {
			WRITE_ONCE(u->wake_pending, false);
			WRITE_ONCE(u->sleep_state, LIN_BUS_SLEEP);
			lin_uart_deliver_event(u, LIN_ID_NONE,
					       LIN_F_WAKEUP_FAILED, 0);
		} else if (pulse_due) {
			lin_uart_wake_pulse(u);
			u->wake_pulses++;
			u->wake_next = ktime_add_ns(now,
						    LIN_WAKE_INTRA_GAP_NS);
		}
	}

	/* auto-sleep on bus inactivity */
	if (bus_active && u->sleep_state == LIN_BUS_AWAKE)
		u->sleep_deadline = ktime_add_ns(now, LIN_BUS_IDLE_SLEEP_NS);

	if (u->sleep_state == LIN_BUS_AWAKE && !u->wake_pending &&
	    !ktime_before(now, u->sleep_deadline)) {
		WRITE_ONCE(u->sleep_state, LIN_BUS_SLEEP);
		lin_uart_deliver_event(u, LIN_ID_NONE, LIN_F_SLEEP_TIMEOUT, 0);
	}
}

/**
 * lin_sched_kthread_fn - the main LIN kthread loop function.
 * @data: the driver's struct lin_uart *.
 *
 * Continuously drives the LIN bus state machine, advancing the schedule in
 * master mode, processing incoming and outgoing frames, handling errors,
 * and managing sleep/wake transitions.
 *
 * Context: Process context (kthread entry point, pass to kthread_run()).
 * Return: 0 on clean shutdown.
 */
int lin_sched_kthread_fn(void *data)
{
	struct lin_uart *u = data;

	sched_set_fifo(current);

	u->scheduler->next_slot = ktime_get();
	u->sleep_deadline = ktime_add_ns(ktime_get(), LIN_BUS_IDLE_SLEEP_NS);

	while (!kthread_should_stop()) {
		bool rx_activity;

		if (u->state == LIN_UART_IDLE)
			kthread_step_master(u);

		kthread_wait(u);

		if (test_and_clear_bit(LIN_UART_F_ERROR, &u->flags))
			kthread_handle_error(u);
		if (test_and_clear_bit(LIN_UART_F_TMOUTEVENT, &u->flags))
			kthread_handle_timeout(u);
		rx_activity = test_and_clear_bit(LIN_UART_F_RXEVENT, &u->flags);
		/* transport freed tx room */
		if (test_and_clear_bit(LIN_UART_F_TXEVENT, &u->flags) &&
		    u->frame.tx_cnt < u->frame.tx_lim)
			lin_uart_send_tx_buff(u);

		kthread_step_sleep_state(u, rx_activity);
		kthread_step_state(u);
	}

	hrtimer_cancel(&u->rx_timer);
	return 0;
}
EXPORT_SYMBOL_GPL(lin_sched_kthread_fn);
