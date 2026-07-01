/* SPDX-License-Identifier: GPL-2.0 */
/*
 * linux/lin/uart.h - LIN over UART helpers.
 *
 * Author: Kyle Bader <kyle.bader94@gmail.com>
 * Copyright (c) 2026 Kyle Bader
 */

#ifndef _LIN_UART_H
#define _LIN_UART_H

#include <linux/hrtimer.h>
#include <linux/spinlock_types.h>
#include <linux/types.h>
#include <linux/wait.h>
#include <linux/lin.h>
#include <linux/lin/dev.h>

#define LIN_UART_BUFF_BREAK	0
#define LIN_UART_BUFF_SYNC	1
#define LIN_UART_BUFF_ID	2
#define LIN_UART_BUFF_DATA	3
#define LIN_UART_BUFF_LEN	(4 + LIN_MAX_DLEN) /* header + dlc + checksum */

enum lin_uart_state {
	LIN_UART_IDLE = 0,
	LIN_UART_BREAK_SENT,
	LIN_UART_ID_SENT,
	LIN_UART_RESPONSE_WAIT,		/* master waits for slave bytes  */
	LIN_UART_ID_RECEIVED,		/* slave saw a header, may answer*/
	LIN_UART_RESPONSE_SENT,		/* response bytes pushed         */
};

#define LIN_BUS_IDLE_SLEEP_NS	\
	((u64)LIN_BUS_IDLE_SLEEP_MS * NSEC_PER_MSEC) /* 4s idle go-to sleep */


/* UART state machine flags */
#define LIN_UART_F_RXEVENT	0
#define LIN_UART_F_TXEVENT	1 /* transport freed TX room, push may resume */
#define LIN_UART_F_TMOUTEVENT	2 /* timeout event */
#define LIN_UART_F_ERROR	3 /* bus or device error */
#define LIN_UART_F_WAKE_RQ	4 /* LIN_RAW_WAKEUP requested  */
#define LIN_UART_F_WAKE_SEEN	5 /* RX saw bus activity while asleep     */
#define LIN_UART_F_SLEEP_RQ	6 /* RX/TX saw a sleep command      */
#define LIN_UART_F_WAKE_ABORT	7 /* cancel any in-flight wakeup sequence */

struct lin_uart;
struct lin_resp_table;
struct lin_scheduler;
struct net_device;

/**
 * struct lin_uart_io_ops - transport vtable
 * @write: push @len bytes from @buf. Returns bytes written or -errno. A
 *         transport that can accept fewer than @len bytes must guarantee
 *         lin_uart_write_wakeup() eventually fires after a short write:
 *         - sllin arms TTY_DO_WRITE_WAKEUP at attach
 *         - sdlin's serdev write does it per write.
 * @break_ctl: drive the break low (state -1) or release it (0). Required.
 * @set_baud: reprogram the bus bit rate.
 * @flush_buffer: optional - flush the transport's TX buffer.
 *
 * All callbacks may sleep. The state machine runs in kthread context.
 */
struct lin_uart_io_ops {
	int  (*write)(struct lin_uart *u, const u8 *buf, int len);
	int  (*break_ctl)(struct lin_uart *u, int state);
	int  (*set_baud)(struct lin_uart *u, u32 baud);
	void (*flush_buffer)(struct lin_uart *u);
};

/**
 * struct lin_uart_frame - in-flight frame state.
 * @rx_buff: receive assembly buffer for one frame.
 * @tx_buff: transmit assembly buffer for one frame.
 * @rx_cnt: bytes accumulated so far.
 * @rx_expect: bytes expected before the frame is complete.
 * @rx_lim: upper bound of accepted data bytes.
 * @tx_cnt: byte offset already pushed.
 * @tx_lim: index just past the last byte to push (checksum included).
 * @id_to_send: the PID byte is still owed.
 * @data_to_send: a local response payload is queued.
 * @rx_len_known: the response length is pre-known (declared, cached, or
 *                our own publish), the parser completes on @rx_expect
 *                (else on silence or the next break).
 * @header_received: a header was decoded and a response is owed.
 * @id: frame being assembled, LIN_ID_NONE when idle.
 * @is_response_local: response is locally published.
 * @is_header_local: header was fired locally.
 * @is_cs_enhanced: checksum class for this frame.
 * @checksum_strict: @is_cs_enhanced is authoritative (the frame ID has a
 *                   description), so a mismatch is a real error rather
 *                   than sniffer ambiguity - no opposite-class retry.
 *
 * Everything representing the current in-flight frame,
 * lin_uart_reset_frame() resets it as one unit.
 */
struct lin_uart_frame {
	u8				rx_buff[LIN_UART_BUFF_LEN];
	u8				tx_buff[LIN_UART_BUFF_LEN];
	int				rx_cnt;
	int				rx_expect;
	int				rx_lim;
	int				tx_cnt;
	int				tx_lim;
	bool				id_to_send;
	bool				data_to_send;
	bool				rx_len_known;
	bool				header_received;
	u8				id;
	bool				is_response_local;
	bool				is_header_local;
	bool				is_cs_enhanced;
	bool				checksum_strict;
};

/**
 * struct lin_uart - per interface UART state machine.
 * @dev: the LIN netdev this state serves.
 * @resp: driver owned publisher response cache.
 * @scheduler: driver owned schedule state.
 * @io: transport vtable, immutable after lin_uart_init().
 * @io_priv: the driver's transport.
 * @lock: driver owned lock serialising wire state.
 * @wq: driver owned waitqueue. helpers wake it after setting @flags.
 * @state: wire state.
 * @baud: bus bit rate, bits per second.
 * @flags: LIN_UART_F_* atomic bits. use {set,clear,test}_bit(), no lock.
 * @rx_timer: per-frame RX timeout. Driver initialises it, helpers arm
 *            and cancel it.
 * @rx_timer_timeout: rx_timer timeout. 24 character times at @baud.
 * @rx_err: LIN_ERR_* recorded by the RX path for an in-flight
 *          LIN_UART_F_ERROR.
 * @frame: in flight frame state, parser filled and kthread consumed.
 *         Reset as one unit by lin_uart_reset_frame().
 * @sleep_state: LIN bus power state. Read lock free by the RX parsers.
 * @sleep_deadline: deadline when an AWAKE bus auto-sleeps.
 * @wake_next: when the next wakeup signal is due.
 * @wake_earliest: when the next wakeup cluster may start. Unlike the other
 *                 wake_* fields this is owned by lin_uart_wakeup_request(),
 *                 not the kthread.
 * @wake_pulses: pulses driven so far, 0..LIN_WAKE_PULSES_PER_CLUSTER.
 * @wake_pending: a cluster is in flight.
 *
 * Every field is kthread-owned unless documented otherwise.
 */
struct lin_uart {
	struct net_device		*dev;
	struct lin_resp_table		*resp;
	struct lin_scheduler		*scheduler;
	const struct lin_uart_io_ops	*io;
	void				*io_priv;
	spinlock_t			*lock;	/* driver owned; wire state */
	wait_queue_head_t		*wq;

	enum lin_uart_state		state;
	u32				baud;
	unsigned long			flags;

	struct hrtimer			rx_timer;
	ktime_t				rx_timer_timeout;
	u32				rx_err;

	struct lin_uart_frame		frame;

	enum lin_sleep_state		sleep_state;
	ktime_t				sleep_deadline;
	ktime_t				wake_next;
	ktime_t				wake_earliest;
	u8				wake_pulses;
	bool				wake_pending;
};

void lin_uart_init(struct lin_uart *u, struct net_device *dev,
		   struct lin_resp_table *resp, struct lin_scheduler *scheduler,
		   spinlock_t *lock, wait_queue_head_t *wq,
		   const struct lin_uart_io_ops *io, void *io_priv,
		   u32 baud);
int lin_uart_set_baud(struct lin_uart *u, u32 baud);
void lin_uart_reset_frame(struct lin_uart *u);
int lin_uart_setup_frame(struct lin_uart *u, bool is_cs_enhanced, u8 id,
			 const u8 *data, u8 len);
int lin_uart_rx_validate(struct lin_uart *u, bool cs_strict);
void lin_uart_deliver_event_data(struct lin_uart *u, u8 lin_id, u32 flags,
				 u32 err_mask, const u8 *data, int len);

/**
 * lin_uart_deliver_event - emit an ownerless event frame.
 * @u: state.
 * @lin_id: ID the event pertains to, or LIN_ID_NONE for bus-wide events.
 * @flags: LIN_F_* (LIN_F_ERR, LIN_F_WAKEUP, LIN_F_EVENT_COLLISION, ...).
 * @err_mask: LIN_ERR_* mask when @flags includes LIN_F_ERR, else 0.
 *
 * lin_uart_deliver_event_data() without attached data.
 *
 * Context: Any context. Does not sleep.
 */
static inline void lin_uart_deliver_event(struct lin_uart *u, u8 lin_id,
					  u32 flags, u32 err_mask)
{
	lin_uart_deliver_event_data(u, lin_id, flags, err_mask, NULL, 0);
}

void lin_uart_deliver_rx(struct lin_uart *u);
int lin_uart_send_tx_buff(struct lin_uart *u);
int lin_uart_send_break(struct lin_uart *u);
int lin_uart_wakeup_request(struct lin_uart *u);
void lin_uart_wakeup_abort(struct lin_uart *u);
void lin_uart_wake_pulse(struct lin_uart *u);
void lin_uart_write_wakeup(struct lin_uart *u);
void lin_uart_slave_finish_rx(struct lin_uart *u);
void lin_uart_receive_buf(struct lin_uart *u, const u8 *cp, const u8 *fp,
			  size_t count);
int lin_sched_kthread_fn(void *data);

#endif /* _LIN_UART_H */
