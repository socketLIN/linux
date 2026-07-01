// SPDX-License-Identifier: GPL-2.0
/*
 * uart.c - LIN over UART helpers.
 *
 * Author: Kyle Bader <kyle.bader94@gmail.com>
 * Copyright (c) 2026 Kyle Bader
 */

#include <linux/delay.h>
#include <linux/errno.h>
#include <linux/export.h>
#include <linux/hrtimer.h>
#include <linux/netdevice.h>
#include <linux/skbuff.h>
#include <linux/spinlock.h>
#include <linux/string.h>
#include <linux/tty_buffer.h>	/* TTY_OVERRUN / TTY_FRAME flags */

#include <linux/lin.h>
#include <linux/lin/bus.h>
#include <linux/lin/dev.h>
#include <linux/lin/resp.h>
#include <linux/lin/sched.h>
#include <linux/lin/uart.h>

#include <uapi/linux/lin/error.h>

#define LIN_UART_SAMPLES_PER_CHAR		10	/* 8N1 */
#define LIN_UART_BREAK_BITS			15	/* 15 Tbits */
#define LIN_UART_BREAK_DELIMITER_BITS_X10	20	/* 2 Tbits */
#define LIN_UART_CHARS_TO_TIMEOUT	24		/* 2x 8 byte frames */

static u8 lin_uart_frame_csum(const u8 *buf, int end, bool is_cs_enhanced)
{
	u8 len = end - LIN_UART_BUFF_DATA;

	return is_cs_enhanced
		? lin_enhanced_checksum(buf[LIN_UART_BUFF_ID],
					buf + LIN_UART_BUFF_DATA, len)
		: lin_classic_checksum(buf + LIN_UART_BUFF_DATA, len);
}

static enum hrtimer_restart lin_uart_rx_timeout_handler(struct hrtimer *t);

static ktime_t lin_uart_rx_timeout_for_baud(u32 baud)
{
	return ns_to_ktime((NSEC_PER_SEC / baud) *
			   LIN_UART_SAMPLES_PER_CHAR *
			   LIN_UART_CHARS_TO_TIMEOUT);
}

/**
 * lin_uart_init - initialise a per-interface UART state machine.
 * @u: state to initialise. must be zeroed by the caller.
 * @dev: the LIN netdev this state serves.
 * @resp: driver's response cache.
 * @scheduler: driver's schedule engine state, already initialized.
 * @lock: driver's spinlock.
 * @wq: driver's waitqueue for the kthread.
 * @io: transport vtable.
 * @io_priv: driver's transport.
 * @baud: initial bus bit rate.
 *
 * Does not touch the transport. Program the UART to @baud separately, so
 * this can run before the netdev is registered.
 *
 * Context: Process context, before the kthread is started.
 */
void lin_uart_init(struct lin_uart *u, struct net_device *dev,
		   struct lin_resp_table *resp, struct lin_scheduler *scheduler,
		   spinlock_t *lock, wait_queue_head_t *wq,
		   const struct lin_uart_io_ops *io, void *io_priv,
		   u32 baud)
{
	u->dev = dev;
	u->resp = resp;
	u->scheduler = scheduler;
	u->lock = lock;
	u->wq = wq;
	u->io = io;
	u->io_priv = io_priv;
	u->baud = baud;
	u->state = LIN_UART_IDLE;
	lin_uart_reset_frame(u);
	u->rx_timer_timeout = lin_uart_rx_timeout_for_baud(baud);
	hrtimer_setup(&u->rx_timer, lin_uart_rx_timeout_handler,
		      CLOCK_MONOTONIC, HRTIMER_MODE_REL);
}
EXPORT_SYMBOL_GPL(lin_uart_init);

/**
 * lin_uart_set_baud - reprogram the bus bit rate.
 * @u: state.
 * @baud: new bit rate, bits per second.
 *
 * Publishes @baud and the derived RX timeout under @lock so the kthread
 * sees both advance together, then calls @io->set_baud outside the lock.
 * A NULL @io->set_baud (fixed rate transport) is fine.
 *
 * Context: Process context. Takes and releases @lock, may sleep.
 * Return: 0, -EINVAL on @baud == 0, or the errno from @io->set_baud.
 */
int lin_uart_set_baud(struct lin_uart *u, u32 baud)
{
	unsigned long flags;

	if (!baud)
		return -EINVAL;

	spin_lock_irqsave(u->lock, flags);
	u->baud = baud;
	u->rx_timer_timeout = lin_uart_rx_timeout_for_baud(baud);
	spin_unlock_irqrestore(u->lock, flags);

	if (u->io->set_baud)
		return u->io->set_baud(u, baud);
	return 0;
}
EXPORT_SYMBOL_GPL(lin_uart_set_baud);

/**
 * lin_uart_reset_frame - reset @frame as one unit.
 * @u: state.
 *
 * Abandons the in flight frame. Leaves @state, @baud and @rx_timer
 * untouched.
 *
 * Context: Process context.
 */
void lin_uart_reset_frame(struct lin_uart *u)
{
	u->frame = (struct lin_uart_frame){
		.id	= LIN_ID_NONE,
		.rx_lim	= LIN_UART_BUFF_LEN,
	};
}
EXPORT_SYMBOL_GPL(lin_uart_reset_frame);

/**
 * lin_uart_setup_frame - assemble @frame.tx_buff for a frame.
 * @u: state.
 * @is_cs_enhanced: checksum type.
 * @id: 6-bit frame ID (when answering a received header, the header's ID).
 * @data: response payload, NULL when no local response.
 * @len: payload length, 0 when @data is NULL.
 *
 * Assembles the complete frame (break, sync, PID, response, checksum).
 *
 * Context: Caller must hold @lock.
 * Return: 0, or -EINVAL when @id or @len is out of range.
 */
int lin_uart_setup_frame(struct lin_uart *u, bool is_cs_enhanced, u8 id,
			 const u8 *data, u8 len)
{
	if (id > LIN_ID_MASK || len > LIN_MAX_DLEN)
		return -EINVAL;

	u->frame.tx_buff[LIN_UART_BUFF_BREAK] = 0;
	u->frame.tx_buff[LIN_UART_BUFF_SYNC]  = 0x55;
	u->frame.tx_buff[LIN_UART_BUFF_ID]    = lin_pid(id);
	u->frame.tx_lim = LIN_UART_BUFF_DATA;

	if (data && len) {
		u->frame.tx_lim += len;
		memcpy(u->frame.tx_buff + LIN_UART_BUFF_DATA, data, len);
		u->frame.tx_buff[u->frame.tx_lim] =
				 lin_uart_frame_csum(u->frame.tx_buff,
						     u->frame.tx_lim, is_cs_enhanced);
		u->frame.tx_lim++;
	}
	if (len)
		u->frame.rx_lim = LIN_UART_BUFF_DATA + len + 1;

	u->frame.is_cs_enhanced = is_cs_enhanced;
	return 0;
}
EXPORT_SYMBOL_GPL(lin_uart_setup_frame);

/**
 * lin_uart_rx_validate - validate the assembled @frame.rx_buff's checksum.
 * @u: state.
 * @cs_strict: enforce the @frame.is_cs_enhanced class exactly.
 *
 * If cs_strict is true, we enforce the checksum type, otherwise we check
 * if either classic or enhanced matches.
 *
 * Context: Process context (kthread), or any context with @lock held.
 * Return: 0, or -EBADMSG on mismatch.
 */
int lin_uart_rx_validate(struct lin_uart *u, bool cs_strict)
{
	u8 wire_cs = u->frame.rx_buff[u->frame.rx_cnt - 1];
	u8 calc_cs;

	calc_cs = lin_uart_frame_csum(u->frame.rx_buff, u->frame.rx_cnt - 1,
				      u->frame.is_cs_enhanced);
	if (calc_cs == wire_cs)
		return 0;

	/* if the driver knows the cs type, reject incorrect cs type */
	if (cs_strict)
		return -EBADMSG;

	/* if cs type is unknown, accept either cs type */
	calc_cs = lin_uart_frame_csum(u->frame.rx_buff, u->frame.rx_cnt - 1,
				      !u->frame.is_cs_enhanced);
	if (calc_cs == wire_cs) {
		u->frame.is_cs_enhanced = !u->frame.is_cs_enhanced;
		return 0;
	}
	return -EBADMSG;
}
EXPORT_SYMBOL_GPL(lin_uart_rx_validate);

/**
 * lin_uart_deliver_event_data - emit an ownerless event frame with data.
 * @u: state.
 * @lin_id: ID the event pertains to, or LIN_ID_NONE for bus-wide events.
 * @flags: LIN_F_* (LIN_F_ERR, LIN_F_WAKEUP, LIN_F_EVENT_COLLISION, ...).
 * @err_mask: LIN_ERR_* classes when @flags includes LIN_F_ERR, else 0.
 * @data: received bytes to attach as context, NULL for none.
 * @len: number of context bytes (0..LIN_MAX_DLEN)
 *
 * The frame carries no owner tags, so it reads as bus observed. Only the
 * error classes where the payload exists attach data:
 * LIN_ERR_CHECKSUM, LIN_ERR_TX_READBACK and LIN_ERR_DLC.
 *
 * Context: Any context. Does not sleep.
 */
void lin_uart_deliver_event_data(struct lin_uart *u, u8 lin_id, u32 flags,
				 u32 err_mask, const u8 *data, int len)
{
	struct lin_frame frame = {
		.lin_id   = lin_id,
		.flags    = flags,
		.err_mask = err_mask,
	};

	if (len < 0)
		len = 0;
	if (len > LIN_MAX_DLEN)
		len = LIN_MAX_DLEN;
	frame.len = len;
	if (len)
		memcpy(frame.data, data, len);

	lin_rx_frame(u->dev, &frame);
}
EXPORT_SYMBOL_GPL(lin_uart_deliver_event_data);

/**
 * lin_uart_deliver_rx - deliver the assembled @frame.rx_buff as a LIN frame.
 * @u: state.
 *
 * Delivers via lin_loopback_rx() when the frame was sourced locally, so
 * RECV_OWN_MSGS gating works, and via netif_rx() when frame was observed
 * on the wire.
 *
 * Context: Process context (kthread), or any context with @lock held. Does not sleep.
 */
void lin_uart_deliver_rx(struct lin_uart *u)
{
	unsigned int owner = 0;
	struct lin_frame frame;
	int len = u->frame.rx_cnt - LIN_UART_BUFF_DATA - 1;

	memset(&frame, 0, sizeof(frame));
	frame.lin_id = u->frame.rx_buff[LIN_UART_BUFF_ID] & LIN_ID_MASK;
	frame.len    = len;
	if (u->frame.is_cs_enhanced)
		frame.flags |= LIN_F_CHK_ENH;
	memcpy(frame.data, u->frame.rx_buff + LIN_UART_BUFF_DATA, len);

	if (u->frame.is_response_local) {
		owner |= LIN_OWNER_PUBLISHER;
		if (u->frame.is_header_local)
			owner |= LIN_OWNER_MASTER;
	}

	u->dev->stats.rx_packets++;
	u->dev->stats.rx_bytes += frame.len;

	/* A locally sourced frame goes via loopback so other sockets can rx */
	if (owner)
		lin_loopback_rx(u->dev, &frame, owner, u->frame.id);
	else
		lin_rx_frame(u->dev, &frame);

	/* Sleep command received. Flag it for the kthread */
	if (frame.lin_id == LIN_ID_DIAG_MASTER_REQ && frame.len >= 1 &&
	    frame.data[0] == 0x00) {
		set_bit(LIN_UART_F_SLEEP_RQ, &u->flags);
		wake_up(u->wq);
	}
}
EXPORT_SYMBOL_GPL(lin_uart_deliver_rx);

/**
 * lin_uart_send_tx_buff - push @frame.tx_buff[tx_cnt..tx_lim] to the bus.
 * @u: state.
 *
 * One write attempt per call. After a short write the transport's
 * wakeup raises LIN_UART_F_TXEVENT and the kthread calls again to push
 * the remaining bytes (see @write's contract in lin_uart_io_ops).
 *
 * Context: Process context. Only the LIN engine's kthread calls this.
 *          May sleep (@io->write). @lock is not held.
 * Return: 0 (pushed, or short - the transport's wakeup continues it),
 *         or -EIO if @io->write failed.
 */
int lin_uart_send_tx_buff(struct lin_uart *u)
{
	int remains = u->frame.tx_lim - u->frame.tx_cnt;
	int write_cnt;

	if (remains <= 0)
		return 0;

	write_cnt = u->io->write(u, u->frame.tx_buff + u->frame.tx_cnt, remains);
	if (write_cnt < 0)
		return -EIO;
	u->frame.tx_cnt += write_cnt;

	return 0;
}
EXPORT_SYMBOL_GPL(lin_uart_send_tx_buff);

/**
 * lin_uart_send_break - drive the LIN break.
 * @u: state.
 *
 * Asserts break for >= 13 bit times, releases it, waits the delimiter gap,
 * then seeds @frame.tx_cnt so the next push starts at the sync byte.
 *
 * Context: Process context. Only the LIN engine's kthread calls this.
 *          Sleeps for break and delimiter duration.
 * Return: 0 or the errno from @io->break_ctl.
 */
int lin_uart_send_break(struct lin_uart *u)
{
	unsigned long min_us, max_us;
	int ret;

	u->frame.rx_cnt = LIN_UART_BUFF_BREAK;
	u->frame.rx_expect = LIN_UART_BUFF_BREAK + 1;
	u->state = LIN_UART_BREAK_SENT;

	/* break */
	ret = u->io->break_ctl(u, -1);
	if (ret) {
		netdev_warn(u->dev,
			    "break_ctl assert failed (%d); LIN header not driven\n",
			    ret);
		return ret;
	}
	min_us = (1000000UL * LIN_UART_BREAK_BITS) / u->baud;
	max_us = min_us + 50;
	usleep_range(min_us, max_us);

	/* break delimiter */
	ret = u->io->break_ctl(u, 0);
	if (ret) {
		netdev_warn(u->dev,
			    "break_ctl release failed (%d); bus may be wedged low\n",
			    ret);
		return ret;
	}
	min_us = (1000000UL * LIN_UART_BREAK_DELIMITER_BITS_X10) / (u->baud * 10);
	max_us = min_us + 30;
	usleep_range(min_us, max_us);

	if (u->io->flush_buffer)
		u->io->flush_buffer(u);

	u->frame.tx_cnt = LIN_UART_BUFF_SYNC;

	set_bit(LIN_UART_F_RXEVENT, &u->flags);
	wake_up(u->wq);
	return 0;
}
EXPORT_SYMBOL_GPL(lin_uart_send_break);

/**
 * lin_uart_wakeup_request - ask the kthread to drive a wakeup cluster.
 * @u: state.
 *
 * Queues one cluster of LIN_WAKE_PULSES_PER_CLUSTER wake pulses
 * and returns immediately. The kthread drives pulses and emits
 * LIN_F_WAKEUP or LIN_F_WAKEUP_FAILED. Caller must wait LIN_WAKE_INTER_GAP_NS
 * between successive calls.
 *
 * Context: Process context, under the core's policy_lock.
 *          Does not sleep.
 * Return: 0, or -EAGAIN when a cluster is still running or
 *         LIN_WAKE_INTER_GAP_NS has not elapsed since the last one
 *         finished.
 */
int lin_uart_wakeup_request(struct lin_uart *u)
{
	u64 cluster_ns = LIN_WAKE_PULSES_PER_CLUSTER * LIN_WAKE_INTRA_GAP_NS;
	ktime_t now = ktime_get();

	/* reject consecutive requests before LIN_WAKE_INTER_GAP_NS elapsed */
	if (ktime_before(now, u->wake_earliest))
		return -EAGAIN;
	u->wake_earliest = ktime_add_ns(now, cluster_ns + LIN_WAKE_INTER_GAP_NS);

	set_bit(LIN_UART_F_WAKE_RQ, &u->flags);
	wake_up(u->wq);
	return 0;
}
EXPORT_SYMBOL_GPL(lin_uart_wakeup_request);

/**
 * lin_uart_wakeup_abort - cancel any in-flight wakeup cluster.
 * @u: state.
 *
 * Called when the master role is released or the link goes down, leaving
 * no owner to drive the wake.
 *
 * Context: Any context. Does not sleep.
 */
void lin_uart_wakeup_abort(struct lin_uart *u)
{
	set_bit(LIN_UART_F_WAKE_ABORT, &u->flags);
	wake_up(u->wq);
}
EXPORT_SYMBOL_GPL(lin_uart_wakeup_abort);

/**
 * lin_uart_wake_pulse - drive a single wakeup pulse on the bus.
 * @u: state.
 *
 * The kthread calls this once per signal of a cluster.
 *
 * Context: Process context. Only the LIN engine's kthread calls this.
 *          Sleeps (pulse-width wait).
 */
void lin_uart_wake_pulse(struct lin_uart *u)
{
	int ret;

	/* drive dominant */
	ret = u->io->break_ctl(u, -1);
	if (ret) {
		netdev_warn(u->dev, "wakeup break_ctl assert failed: %d\n", ret);
		return;
	}
	usleep_range(2000, 5000);

	/* release to recessive */
	ret = u->io->break_ctl(u, 0);
	if (ret)
		netdev_warn(u->dev,
			    "wakeup break_ctl release failed (%d); bus may be wedged low\n",
			    ret);
}

/**
 * lin_uart_write_wakeup - signal the kthread to write remaining data
 * @u: state.
 *
 * Signal only. Raises LIN_UART_F_TXEVENT. The kthread subsequently pushes any
 * stalled tail from its own context.
 *
 * Context: Any context. Does not sleep.
 */
void lin_uart_write_wakeup(struct lin_uart *u)
{
	set_bit(LIN_UART_F_TXEVENT, &u->flags);
	wake_up(u->wq);
}
EXPORT_SYMBOL_GPL(lin_uart_write_wakeup);

/**
 * lin_uart_slave_finish_rx - validate and deliver the in flight slave frame.
 * @u: state.
 *
 * Idempotent via the @frame.header_received gate. Three call sites race
 * to finish the same frame (the parser's break-cancel and frame-complete
 * branches, and the rx-timer handler), and the gate is what guarantees a
 * single delivery.
 *
 * Context: Any context. Caller must hold @lock.
 */
void lin_uart_slave_finish_rx(struct lin_uart *u)
{
	if (!u->frame.header_received)
		return;

	/* validate checksum and report errors */
	if (lin_uart_rx_validate(u, u->frame.checksum_strict) < 0) {
		u8 id = u->frame.rx_buff[LIN_UART_BUFF_ID] & LIN_ID_MASK;

		u->dev->stats.rx_crc_errors++;
		u->dev->stats.rx_errors++;
		lin_uart_deliver_event_data(u, id, LIN_F_ERR,
					    LIN_ERR_CHECKSUM,
					    u->frame.rx_buff + LIN_UART_BUFF_DATA,
					    u->frame.rx_cnt - LIN_UART_BUFF_DATA - 1);
	} else {
		lin_uart_deliver_rx(u);
	}

	u->frame.rx_cnt = 0;
	u->frame.rx_expect = LIN_UART_BUFF_ID + 1;
	u->frame.rx_len_known = false;
	u->frame.header_received = false;
}
EXPORT_SYMBOL_GPL(lin_uart_slave_finish_rx);

static bool lin_uart_sync_seen(struct lin_uart *u)
{
	return u->frame.rx_cnt != LIN_UART_BUFF_BREAK;
}

static void lin_uart_seek_sync(struct lin_uart *u, u8 c)
{
	if (c != 0x55)
		return;	/* drop non-sync char */
	u->frame.rx_buff[LIN_UART_BUFF_BREAK] = 0x00;
	u->frame.rx_buff[LIN_UART_BUFF_SYNC]  = 0x55;
	u->frame.rx_cnt = LIN_UART_BUFF_ID;
}

/* Master rx parser. Parse the header and response */
static void lin_uart_master_receive_buf(struct lin_uart *u, const u8 *cp,
					const u8 *fp, size_t count)
{
	while (count--) {
		u8 c = *cp++;
		u8 flag = fp ? *fp++ : 0;

		/* discard leading non-sync chars */
		if (!lin_uart_sync_seen(u)) {
			lin_uart_seek_sync(u, c);
			continue;
		}

		/* promote tty errors to LIN errors */
		if (flag) {
			/* overrun is a dev error, all others are bus errors */
			WRITE_ONCE(u->rx_err, flag == TTY_OVERRUN ?
					      LIN_ERR_DEV : LIN_ERR_BUS);
			set_bit(LIN_UART_F_ERROR, &u->flags);
			wake_up(u->wq);
			return;
		}

		if (u->frame.rx_cnt < LIN_UART_BUFF_LEN)
			u->frame.rx_buff[u->frame.rx_cnt++] = c;
	}

	if (u->frame.rx_cnt >= u->frame.rx_expect) {
		set_bit(LIN_UART_F_RXEVENT, &u->flags);
		wake_up(u->wq);
	}
}

 /* Slave rx parser. Receives and validates the header, publishes registered
  * responses, and validates rx frame shape against known frame descriptions.
  */
static void lin_uart_slave_receive_buf(struct lin_uart *u, const u8 *cp,
				       const u8 *fp, size_t count)
{
	struct lin_frame_desc desc;
	struct lin_resp_entry resp;
	u8 lin_id;

	while (count--) {
		u8 c = *cp++;
		u8 flag = fp ? *fp++ : 0;

		bool is_break = flag == TTY_BREAK ||
				(flag == TTY_FRAME && c == 0x00);
		bool is_error = flag && !is_break;
		bool frame_deliverable = is_break && !u->frame.rx_len_known &&
					 u->frame.rx_cnt > LIN_UART_BUFF_DATA;

		if (is_error) {
			u32 err = flag == TTY_OVERRUN ? LIN_ERR_DEV : LIN_ERR_BUS;
			u8 err_id = u->frame.header_received ?
				    u->frame.id : LIN_ID_NONE;

			if (err == LIN_ERR_DEV)
				u->dev->stats.rx_over_errors++;
			else
				u->dev->stats.rx_frame_errors++;
			u->dev->stats.rx_errors++;
			lin_uart_deliver_event(u, err_id, LIN_F_ERR, err);

			u->frame.rx_cnt = 0;
			u->frame.rx_expect = LIN_UART_BUFF_ID + 1;
			u->frame.rx_len_known = false;
			u->frame.header_received = false;
			continue;
		}

		if (frame_deliverable) {
			unsigned long flags;

			hrtimer_cancel(&u->rx_timer);
			spin_lock_irqsave(u->lock, flags);
			lin_uart_slave_finish_rx(u);
			spin_unlock_irqrestore(u->lock, flags);
			set_bit(LIN_UART_F_RXEVENT, &u->flags);
			wake_up(u->wq);
		}

		if (is_break) {
			u->frame.rx_cnt = 0;
			u->frame.rx_expect = LIN_UART_BUFF_ID + 1;
			u->frame.rx_len_known = false;
			u->frame.header_received = false;
			continue;
		}

		/* discard leading chars until sync is found */
		if (!lin_uart_sync_seen(u)) {
			lin_uart_seek_sync(u, c);
			continue;
		}

		if (u->frame.rx_cnt < LIN_UART_BUFF_LEN)
			u->frame.rx_buff[u->frame.rx_cnt++] = c;

		/* process header */
		if (!u->frame.header_received && u->frame.rx_cnt >= LIN_UART_BUFF_ID + 1) {
			unsigned long flags;
			u8 pid = u->frame.rx_buff[LIN_UART_BUFF_ID];

			/* validte PID */
			if (lin_pid(pid & LIN_ID_MASK) != pid) {
				u->dev->stats.rx_errors++;
				lin_uart_deliver_event(u, LIN_ID_NONE,
						       LIN_F_ERR,
						       LIN_ERR_PID_PARITY);
				u->frame.rx_cnt = 0;
				u->frame.rx_expect = LIN_UART_BUFF_ID + 1;
				u->frame.rx_len_known = false;
				continue;
			}

			lin_id = pid & LIN_ID_MASK;
			spin_lock_irqsave(u->lock, flags);
			u->state = LIN_UART_ID_RECEIVED;

			if (lin_resp_get(u->resp, lin_id, &resp)) {
				/* publish response */
				u->frame.rx_expect += resp.len + 1;
				u->frame.rx_len_known = true;
				u->frame.id = lin_id;
				u->frame.is_response_local = true;
				u->frame.is_header_local = false;
				u->frame.is_cs_enhanced = resp.is_cs_enhanced;
				u->frame.checksum_strict = false;
				wake_up(u->wq);
			} else if (lin_desc_get(u->dev, lin_id, &desc)) {
				/* frame description known. validate strictly */
				u->frame.rx_expect += desc.dlc + 1;
				u->frame.rx_len_known = true;
				u->frame.id = lin_id;
				u->frame.is_response_local = false;
				u->frame.is_header_local = false;
				u->frame.is_cs_enhanced = !!(desc.flags & LIN_F_CHK_ENH);
				u->frame.checksum_strict = true;

				/* wq responds to event headers */
				if (desc.type == LIN_FRAME_TYPE_EVENT_HEADER)
					wake_up(u->wq);
			} else {
				/* frame shape unknown. validate loosely */
				u->frame.rx_expect += LIN_MAX_DLEN + 1;
				u->frame.rx_len_known = false;
				u->frame.id = lin_id;
				u->frame.is_response_local = false;
				u->frame.is_header_local = false;
				u->frame.is_cs_enhanced = false;
				u->frame.checksum_strict = false;
			}
			spin_unlock_irqrestore(u->lock, flags);

			u->frame.header_received = true;
			hrtimer_start(&u->rx_timer,
				      ktime_add(ktime_get(),
						u->rx_timer_timeout),
				      HRTIMER_MODE_ABS);
			continue;
		}

		/* deliver completed frame */
		if (u->frame.header_received && u->frame.rx_cnt >= u->frame.rx_expect) {
			unsigned long flags;

			hrtimer_cancel(&u->rx_timer);
			spin_lock_irqsave(u->lock, flags);
			lin_uart_slave_finish_rx(u);
			spin_unlock_irqrestore(u->lock, flags);
			set_bit(LIN_UART_F_RXEVENT, &u->flags);
			wake_up(u->wq);
		}
	}
}

/**
 * lin_uart_receive_buf - driver's receive_buf -> uart helper.
 * @u: state.
 * @cp: byte stream from the transport.
 * @fp: parallel flag stream, NULL when the transport has no per-byte
 *      error markers.
 * @count: number of bytes in @cp.
 *
 * Drives the byte state machine, dispatching to the master side parser
 * when @frame.is_header_local is set (we drove the header and expect the echo)
 * and the slave side parser otherwise, then sets the matching @flags bit
 * and wakes @wq.
 *
 * Context: Process context. Takes and releases @lock - the caller
 *          must not hold it. Does not sleep.
 */
void lin_uart_receive_buf(struct lin_uart *u, const u8 *cp, const u8 *fp,
			  size_t count)
{
	/* wake from sleep on any bus traffic */
	if (count && READ_ONCE(u->sleep_state) == LIN_BUS_SLEEP &&
	    !READ_ONCE(u->wake_pending)) {
		set_bit(LIN_UART_F_WAKE_SEEN, &u->flags);
		wake_up(u->wq);
	}

	/* parse the byte stream */
	if (u->frame.is_header_local)
		lin_uart_master_receive_buf(u, cp, fp, count);
	else
		lin_uart_slave_receive_buf(u, cp, fp, count);
}
EXPORT_SYMBOL_GPL(lin_uart_receive_buf);

/* rx timeout - wake the wq with timeout event */
static enum hrtimer_restart lin_uart_rx_timeout_handler(struct hrtimer *t)
{
	struct lin_uart *u = container_of(t, struct lin_uart, rx_timer);

	set_bit(LIN_UART_F_TMOUTEVENT, &u->flags);
	wake_up(u->wq);
	return HRTIMER_NORESTART;
}
