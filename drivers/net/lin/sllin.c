// SPDX-License-Identifier: GPL-2.0-only
/*
 * sllin.c - serial line LIN interface driver (using tty line discipline)
 *
 * This file is derived from linux/drivers/net/can/slcan/slcan-core.c and
 * inspired by Pavel Pisa's original out of tree sllin implementation at
 * https://github.com/lin-bus/linux-lin
 *
 * slcan.c Author  : Oliver Hartkopp <socketcan@hartkopp.net>
 * linux-lin/sllin Authors : Pavel Pisa <pisa@cmp.felk.cvut.cz>
 *                           Rostislav Lisovy <lisovy@kormus.cz>
 *                           Michal Sojka <sojkam1@fel.cvut.cz>
 *
 * sllin.c Author : Kyle Bader <kyle.bader94@gmail.com>
 * Copyright (c) 2026 Kyle Bader
 */

#define pr_fmt(fmt) KBUILD_MODNAME ": " fmt

#include <linux/bitops.h>
#include <linux/delay.h>
#include <linux/errno.h>
#include <linux/hrtimer.h>
#include <linux/if_arp.h>
#include <linux/init.h>
#include <linux/kthread.h>
#include <linux/module.h>
#include <linux/netdevice.h>
#include <linux/sched.h>
#include <linux/sched/types.h>
#include <linux/serial_core.h>
#include <linux/skbuff.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/string.h>
#include <linux/tty.h>
#include <linux/tty_driver.h>
#include <linux/tty_ldisc.h>
#include <linux/uaccess.h>
#include <linux/wait.h>
#include <asm/termbits.h>

#include <linux/lin.h>
#include <linux/lin/dev.h>
#include <linux/lin/resp.h>
#include <linux/lin/sched.h>
#include <linux/lin/uart.h>
#include <net/rtnetlink.h>

#include <uapi/linux/lin/error.h>
#include <uapi/linux/lin/bus.h>
#include <uapi/linux/tty.h>

MODULE_ALIAS_LDISC(N_LIN);
MODULE_DESCRIPTION("Local Interconnect Network (LIN) line discipline");
MODULE_LICENSE("GPL");
MODULE_AUTHOR("Kyle Bader <kyle.bader94@gmail.com>");

struct sllin {
	struct tty_struct	*tty;
	struct net_device	*dev;
	spinlock_t		lock;

	struct lin_uart		uart;
	struct lin_scheduler	scheduler;
	struct lin_resp_table	resp;

	struct task_struct	*kwthread;
	wait_queue_head_t	kwt_wq;
};

static const struct lin_dev_ops sllin_lin_ops;
static const struct net_device_ops sllin_netdev_ops;
static struct tty_ldisc_ops sllin_ldisc;
static const struct lin_uart_io_ops sllin_io_ops;

static int sltty_change_speed(struct tty_struct *tty, unsigned int speed)
{
	struct ktermios old_termios, termios;

	down_write(&tty->termios_rwsem);

	old_termios = termios = tty->termios;

	termios.c_cflag = CS8 | CREAD | CLOCAL | HUPCL;
	termios.c_cflag &= ~(CBAUD | CIBAUD);
	termios.c_cflag |= BOTHER;
	termios.c_oflag = 0;
	termios.c_lflag = 0;
	termios.c_iflag = BRKINT | INPCK;

	tty->termios = termios;

	tty_encode_baud_rate(tty, speed, speed);

	if (tty->ops->set_termios)
		tty->ops->set_termios(tty, &old_termios);

	up_write(&tty->termios_rwsem);

	return 0;
}

 /* Many LIN devices require low latency slave responses so responses land
  * within their allocated slot. We attempt to reduce rx irq trigger
  * levels to reduce latency. If this is not possible, the slave publish
  * role is disabled (interface can still be used as a master or observer).
  */
static bool sllin_setup_fifo(struct sllin *sl)
{
	struct tty_struct *tty = sl->tty;
	struct uart_port *port;
	struct uart_fifo_control ctl;

	port = uart_port_from_tty(tty);
	if (!port) {
		netdev_warn(sl->dev,
			    "TTY is not backed by a serial-core UART. Slave publish role disabled. This is expected on USB serial bridges\n");
		return false;
	}

	if (uart_get_fifo_control(port, &ctl)) {
		netdev_warn(sl->dev,
			    "UART driver has no programmable FIFO trigger levels. Slave publish role disabled. This is expected on serial-core drivers not yet ported to the FIFO control framework\n");
		return false;
	}

	/* try to set rx trigger to 1 byte */
	ctl.flags |= UART_FIFO_CTRL_FLAG_ENABLE_FIFO;
	ctl.rx_trigger_bytes = 1;
	if (!uart_set_fifo_control(port, &ctl, UART_FIFO_ROUND_EXACT))
		return true;

	/* disabling the FIFO gives 1 byte rx trigger */
	ctl.flags &= ~UART_FIFO_CTRL_FLAG_ENABLE_FIFO;
	ctl.rx_trigger_bytes = 0;
	ctl.tx_trigger_bytes = 0;
	if (!uart_set_fifo_control(port, &ctl, UART_FIFO_ROUND_EXACT))
		return true;

	netdev_warn(sl->dev,
		    "could not program the FIFO. Slave publish role disabled\n");
	return false;
}

static int sllin_io_write(struct lin_uart *u, const u8 *buf, int len)
{
	struct tty_struct *tty = u->io_priv;

	return tty->ops->write(tty, buf, len);
}

static int sllin_io_break_ctl(struct lin_uart *u, int state)
{
	struct tty_struct *tty = u->io_priv;

	return tty->ops->break_ctl(tty, state);
}

static int sllin_io_set_baud(struct lin_uart *u, u32 baud)
{
	struct tty_struct *tty = u->io_priv;

	return sltty_change_speed(tty, baud);
}

static void sllin_io_flush_buffer(struct lin_uart *u)
{
	struct tty_struct *tty = u->io_priv;

	if (tty->ops->flush_buffer)
		tty->ops->flush_buffer(tty);
}

static const struct lin_uart_io_ops sllin_io_ops = {
	.write		= sllin_io_write,
	.break_ctl	= sllin_io_break_ctl,
	.set_baud	= sllin_io_set_baud,
	.flush_buffer	= sllin_io_flush_buffer,
};

static void sllin_write_wakeup(struct tty_struct *tty)
{
	struct sllin *sl = tty->disc_data;

	if (!netif_running(sl->dev))
		return;
	lin_uart_write_wakeup(&sl->uart);
}

static void sllin_receive_buf(struct tty_struct *tty,
			      const u8 *cp, const u8 *fp, size_t count)
{
	struct sllin *sl = tty->disc_data;

	if (!netif_running(sl->dev))
		return;
	lin_uart_receive_buf(&sl->uart, cp, fp, count);
}

static int sllin_op_master_start(struct lin_dev *ld)
{
	struct sllin *sl = netdev_priv(ld->dev);

	set_bit(LIN_SCHED_F_MASTER_RUNNING, &sl->scheduler.flags);
	return 0;
}

static int sllin_op_master_stop(struct lin_dev *ld)
{
	struct sllin *sl = netdev_priv(ld->dev);
	unsigned long flags;

	spin_lock_irqsave(&sl->lock, flags);
	clear_bit(LIN_SCHED_F_MASTER_RUNNING, &sl->scheduler.flags);
	lin_scheduler_stop(&sl->scheduler);

	if (test_and_clear_bit(LIN_SCHED_F_HDR_REQ, &sl->scheduler.flags) ||
	    sl->scheduler.hdr_status == -EINPROGRESS) {
		sl->scheduler.hdr_status = -ECANCELED;
		set_bit(LIN_SCHED_F_HDR_DONE, &sl->scheduler.flags);
	}
	spin_unlock_irqrestore(&sl->lock, flags);

	wake_up(&sl->kwt_wq);
	return 0;
}

static int sllin_op_set_response(struct lin_dev *ld, u8 lin_id,
				 const u8 *data, u8 len, bool is_cs_enhanced)
{
	struct sllin *sl = netdev_priv(ld->dev);
	unsigned long flags;

	spin_lock_irqsave(&sl->lock, flags);
	lin_resp_set(&sl->resp, lin_id, data, len, is_cs_enhanced);
	spin_unlock_irqrestore(&sl->lock, flags);
	return 0;
}

static int sllin_op_clear_response(struct lin_dev *ld, u8 lin_id)
{
	struct sllin *sl = netdev_priv(ld->dev);
	unsigned long flags;

	spin_lock_irqsave(&sl->lock, flags);
	lin_resp_clear(&sl->resp, lin_id);
	spin_unlock_irqrestore(&sl->lock, flags);
	return 0;
}

static int sllin_op_schedule_load(struct lin_dev *ld,
				  const struct lin_schedule *schedule)
{
	struct sllin *sl = netdev_priv(ld->dev);
	struct lin_schedule *copy, *old;
	unsigned long flags;

	copy = kmemdup(schedule, struct_size(schedule, slots, schedule->slot_count),
		       GFP_KERNEL);
	if (!copy)
		return -ENOMEM;

	spin_lock_irqsave(&sl->lock, flags);
	old = lin_scheduler_load(&sl->scheduler, copy);
	spin_unlock_irqrestore(&sl->lock, flags);

	kfree(old);
	return 0;
}

static int sllin_op_schedule_delete(struct lin_dev *ld, u8 sched_id)
{
	struct sllin *sl = netdev_priv(ld->dev);
	struct lin_schedule *old;
	unsigned long flags;

	spin_lock_irqsave(&sl->lock, flags);
	old = lin_scheduler_remove(&sl->scheduler, sched_id);
	spin_unlock_irqrestore(&sl->lock, flags);

	kfree(old);
	return 0;
}

static int sllin_op_schedule_activate(struct lin_dev *ld, u8 sched_id)
{
	struct sllin *sl = netdev_priv(ld->dev);
	unsigned long flags;
	unsigned long timeout_j;

	spin_lock_irqsave(&sl->lock, flags);
	if (!test_bit(LIN_SCHED_F_RUNNING, &sl->scheduler.flags)) {
		sl->scheduler.active = sched_id;
		sl->scheduler.slot = 0;
		sl->scheduler.next_slot = ktime_get();
		set_bit(LIN_SCHED_F_RUNNING, &sl->scheduler.flags);
		spin_unlock_irqrestore(&sl->lock, flags);
		wake_up(&sl->kwt_wq);
		return 0;
	}

	/* a schedule is currently active, switch at next slot boundary  */
	reinit_completion(&sl->scheduler.switch_done);
	sl->scheduler.switch_to = sched_id;
	sl->scheduler.switch_req = true;
	timeout_j = usecs_to_jiffies(LIN_SCHEDULE_SLOT_MAX_US) +
		    msecs_to_jiffies(100);
	spin_unlock_irqrestore(&sl->lock, flags);

	wake_up(&sl->kwt_wq);

	if (!wait_for_completion_timeout(&sl->scheduler.switch_done, timeout_j)) {
		int ret = -ETIMEDOUT;

		spin_lock_irqsave(&sl->lock, flags);
		/* a completion & timeout race could leave the core
		 * recording an incorrect active_schedule, so check the
		 * outcome.
		 */
		if (!sl->scheduler.switch_req && sl->scheduler.active == sched_id)
			ret = 0;
		else
			sl->scheduler.switch_req = false;
		spin_unlock_irqrestore(&sl->lock, flags);
		return ret;
	}
	return 0;
}

static int sllin_op_schedule_stop(struct lin_dev *ld)
{
	struct sllin *sl = netdev_priv(ld->dev);
	unsigned long flags;

	spin_lock_irqsave(&sl->lock, flags);
	lin_scheduler_stop(&sl->scheduler);
	spin_unlock_irqrestore(&sl->lock, flags);

	wake_up(&sl->kwt_wq);
	return 0;
}

static int sllin_op_header_send(struct lin_dev *ld, u8 lin_id,
				const u8 *data, u8 len, bool is_cs_enhanced)
{
	struct sllin *sl = netdev_priv(ld->dev);
	unsigned long flags;
	unsigned long timeout;
	int ret;

	spin_lock_irqsave(&sl->lock, flags);
	if (sl->scheduler.hdr_status == -EINPROGRESS) {
		spin_unlock_irqrestore(&sl->lock, flags);
		return -EBUSY; /* reject if another header is already pending */
	}

	sl->scheduler.hdr_id = lin_id & LIN_ID_MASK;
	memcpy(sl->scheduler.hdr_data, data, len);
	sl->scheduler.hdr_len = len;
	sl->scheduler.hdr_enhanced = is_cs_enhanced;
	sl->scheduler.hdr_status = -EINPROGRESS;
	clear_bit(LIN_SCHED_F_HDR_DONE, &sl->scheduler.flags);
	set_bit(LIN_SCHED_F_HDR_REQ, &sl->scheduler.flags);
	spin_unlock_irqrestore(&sl->lock, flags);

	wake_up(&sl->kwt_wq);

	timeout = usecs_to_jiffies(LIN_SCHEDULE_SLOT_MAX_US) +
		    msecs_to_jiffies(100);
	if (!wait_event_timeout(sl->kwt_wq,
				test_bit(LIN_SCHED_F_HDR_DONE, &sl->scheduler.flags),
				timeout)) {
		spin_lock_irqsave(&sl->lock, flags);
		sl->scheduler.hdr_status = -ETIMEDOUT;
		spin_unlock_irqrestore(&sl->lock, flags);
	}

	spin_lock_irqsave(&sl->lock, flags);
	ret = sl->scheduler.hdr_status;
	sl->scheduler.hdr_status = 0;
	clear_bit(LIN_SCHED_F_HDR_DONE, &sl->scheduler.flags);
	spin_unlock_irqrestore(&sl->lock, flags);
	return ret;
}

static int sllin_op_wakeup_send(struct lin_dev *ld)
{
	struct sllin *sl = netdev_priv(ld->dev);

	return lin_uart_wakeup_request(&sl->uart);
}

static int sllin_op_set_bitrate(struct lin_dev *ld, u32 bitrate)
{
	struct sllin *sl = netdev_priv(ld->dev);

	return lin_uart_set_baud(&sl->uart, bitrate);
}

static const struct lin_dev_ops sllin_lin_ops = {
	.master_start		= sllin_op_master_start,
	.master_stop		= sllin_op_master_stop,
	.set_response		= sllin_op_set_response,
	.clear_response		= sllin_op_clear_response,
	.schedule_load		= sllin_op_schedule_load,
	.schedule_delete	= sllin_op_schedule_delete,
	.schedule_activate	= sllin_op_schedule_activate,
	.schedule_stop		= sllin_op_schedule_stop,
	.header_send		= sllin_op_header_send,
	.wakeup_send		= sllin_op_wakeup_send,
	.set_bitrate		= sllin_op_set_bitrate,
};

static int sllin_netdev_open(struct net_device *dev)
{
	netif_carrier_on(dev);
	netif_start_queue(dev);
	return 0;
}

static int sllin_netdev_stop(struct net_device *dev)
{
	struct sllin *sl = netdev_priv(dev);

	netif_stop_queue(dev);
	netif_carrier_off(dev);
	lin_uart_wakeup_abort(&sl->uart);
	return 0;
}

static netdev_tx_t sllin_netdev_xmit(struct sk_buff *skb,
				     struct net_device *dev)
{
	/* LIN transmissions are exclusively handled by the driver's scheduler
	 * and publisher responses. Attempts to use dev_queue_xmit are dropped.
	 */
	kfree_skb(skb);
	dev->stats.tx_dropped++;
	return NETDEV_TX_OK;
}

static const struct net_device_ops sllin_netdev_ops = {
	.ndo_open	= sllin_netdev_open,
	.ndo_stop	= sllin_netdev_stop,
	.ndo_start_xmit	= sllin_netdev_xmit,
};

/* use preconfigure baud if it's within spec */
static u32 sllin_tty_baud(struct tty_struct *tty)
{
	speed_t baud;

	down_read(&tty->termios_rwsem);
	baud = tty_termios_baud_rate(&tty->termios);
	up_read(&tty->termios_rwsem);

	if (baud < LIN_BITRATE_MIN || baud > LIN_BITRATE_MAX)
		return LIN_BITRATE_DEFAULT;
	return baud;
}

static int sllin_ldisc_open(struct tty_struct *tty)
{
	struct net_device *dev;
	struct lin_dev *ld;
	struct sllin *sl;
	int err;

	if (!capable(CAP_NET_ADMIN))
		return -EPERM;

	if (!tty->ops->write)
		return -EOPNOTSUPP;

	if (!tty->ops->break_ctl)
		return -EOPNOTSUPP;

	dev = alloc_lindev(sizeof(struct sllin), &sllin_lin_ops);
	if (!dev)
		return -ENOMEM;

	sl = netdev_priv(dev);

	/* Configure TTY interface & LIN state */
	tty->receive_room = LIN_UART_BUFF_LEN * 40; /* We don't flow control */
	spin_lock_init(&sl->lock);
	lin_resp_table_init(&sl->resp);
	init_waitqueue_head(&sl->kwt_wq);
	lin_scheduler_init(&sl->scheduler);

	/* Configure LIN metadata */
	ld = lin_get_ml_priv(dev);
	/* use preconfigured baud rate if within spec */
	ld->bitrate = sllin_tty_baud(tty);
	sltty_change_speed(tty, ld->bitrate);
	lin_uart_init(&sl->uart, dev, &sl->resp, &sl->scheduler, &sl->lock,
		      &sl->kwt_wq, &sllin_io_ops, tty, ld->bitrate);

	/* Configure netdev interface */
	sl->dev = dev;
	dev->netdev_ops = &sllin_netdev_ops;

	/* Mark ldisc channel as alive */
	sl->tty = tty;
	tty->disc_data = sl;

	ld->caps = LIN_CAP_WAKEUP;
	/* slave publishing is only supported if we can set the FIFO trigger */
	if (sllin_setup_fifo(sl))
		ld->caps |= LIN_CAP_PUB_SLAVE;

	err = lin_register_netdev(dev);
	if (err)
		goto err_free;

	sl->kwthread = kthread_run(lin_sched_kthread_fn, &sl->uart, "sllin/%s",
				   dev->name);
	if (IS_ERR(sl->kwthread)) {
		err = PTR_ERR(sl->kwthread);
		sl->kwthread = NULL;
		lin_unregister_netdev(dev);
		goto err_free;
	}

	/* permanently armed write wakeup */
	set_bit(TTY_DO_WRITE_WAKEUP, &tty->flags);

	return 0;

err_free:
	tty->disc_data = NULL;
	free_lindev(dev);
	return err;
}

static void sllin_ldisc_close(struct tty_struct *tty)
{
	struct sllin *sl = tty->disc_data;

	clear_bit(TTY_DO_WRITE_WAKEUP, &tty->flags);

	/* Fires NETDEV_GOING_DOWN so the core won't allow any subsequent
	 * driver ops.
	 */
	lin_unregister_netdev(sl->dev);

	/* Teardown the scheduler */
	kthread_stop(sl->kwthread);
	lin_scheduler_destroy(&sl->scheduler);

	/* Mark channel as dead */
	tty->disc_data = NULL;
	sl->tty = NULL;

	netdev_info(sl->dev, "sllin off %s.\n", tty->name);
	free_lindev(sl->dev);
}

static int sllin_ldisc_ioctl(struct tty_struct *tty, unsigned int cmd,
			     unsigned long arg)
{
	struct sllin *sl = tty->disc_data;
	unsigned int n;

	switch (cmd) {
	case SIOCGIFNAME:
		n = strlen(sl->dev->name) + 1;
		if (copy_to_user((void __user *)arg, sl->dev->name, n))
			return -EFAULT;
		return 0;
	default:
		return tty_mode_ioctl(tty, cmd, arg);
	}
}

static struct tty_ldisc_ops sllin_ldisc = {
	.owner		= THIS_MODULE,
	.num		= N_LIN,
	.name		= "sllin",
	.open		= sllin_ldisc_open,
	.close		= sllin_ldisc_close,
	.ioctl		= sllin_ldisc_ioctl,
	.receive_buf	= sllin_receive_buf,
	.write_wakeup	= sllin_write_wakeup,
};

static int __init sllin_init(void)
{
	int status;

	pr_info("serial line LIN interface driver\n");

	status = tty_register_ldisc(&sllin_ldisc);
	if (status)
		pr_err("can't register line discipline (err %d)\n", status);
	return status;
}

static void __exit sllin_exit(void)
{
	tty_unregister_ldisc(&sllin_ldisc);
}

module_init(sllin_init);
module_exit(sllin_exit);
