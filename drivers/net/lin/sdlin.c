// SPDX-License-Identifier: GPL-2.0
/*
 * sdlin.c - LIN bus over a UART, attached via serdev.
 *
 * Author: Kyle Bader <kyle.bader94@gmail.com>
 * Copyright (c) 2026 Kyle Bader
 */

#define pr_fmt(fmt) KBUILD_MODNAME ": " fmt

#include <linux/bitops.h>
#include <linux/delay.h>
#include <linux/errno.h>
#include <linux/init.h>
#include <linux/kthread.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/netdevice.h>
#include <linux/of.h>
#include <linux/property.h>
#include <linux/serdev.h>
#include <linux/skbuff.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/string.h>
#include <linux/wait.h>

#include <linux/lin.h>
#include <linux/lin/dev.h>
#include <linux/lin/resp.h>
#include <linux/lin/sched.h>
#include <linux/lin/uart.h>
#include <net/rtnetlink.h>

#include <uapi/linux/lin/error.h>
#include <uapi/linux/lin/bus.h>

#define DRV_NAME		"sdlin"

MODULE_DESCRIPTION("Local Interconnect Network (LIN) interface over serdev");
MODULE_LICENSE("GPL");
MODULE_AUTHOR("Kyle Bader <kyle.bader94@gmail.com>");

struct sdlin {
	struct serdev_device	*serdev;
	struct net_device	*dev;
	spinlock_t		lock;

	struct lin_uart		u;
	struct lin_scheduler	s;
	struct lin_resp_table	resp;

	struct task_struct	*kwthread;
	wait_queue_head_t	kwt_wq;
};

static const struct lin_dev_ops sdlin_lin_ops;
static const struct net_device_ops sdlin_netdev_ops;
static const struct lin_uart_io_ops sdlin_io_ops;
static const struct serdev_device_ops sdlin_serdev_ops;

/* Many LIN devices require low latency slave responses so responses land
 * within their allocated slot. We attempt to reduce rx irq trigger
 * levels to reduce latency. If this is not possible, the slave publish
 * role is disabled (interface can still be used as a master or observer).
 */
static bool sdlin_setup_fifo(struct sdlin *sd)
{
	struct uart_fifo_control ctl;

	if (serdev_device_get_fifo_control(sd->serdev, &ctl)) {
		netdev_warn(sd->dev,
			    "UART driver has no programmable FIFO trigger levels. Slave publish role disabled. This is expected on UART drivers not yet ported to the FIFO control framework\n");
		return false;
	}

	/* try to set rx trigger to 1 byte */
	ctl.flags |= UART_FIFO_CTRL_FLAG_ENABLE_FIFO;
	ctl.rx_trigger_bytes = 1;
	if (!serdev_device_set_fifo_control(sd->serdev, &ctl,
					    UART_FIFO_ROUND_EXACT))
		return true;

	/* disabling the FIFO gives 1 byte rx trigger */
	ctl.flags &= ~UART_FIFO_CTRL_FLAG_ENABLE_FIFO;
	ctl.rx_trigger_bytes = 0;
	ctl.tx_trigger_bytes = 0;
	if (!serdev_device_set_fifo_control(sd->serdev, &ctl,
					    UART_FIFO_ROUND_EXACT))
		return true;

	netdev_warn(sd->dev,
		    "could not program the FIFO. Slave publish role disabled\n");
	return false;
}

static int sdlin_io_write(struct lin_uart *u, const u8 *buf, int len)
{
	struct serdev_device *serdev = u->io_priv;

	return serdev_device_write_buf(serdev, buf, len);
}

static int sdlin_io_break_ctl(struct lin_uart *u, int state)
{
	struct serdev_device *serdev = u->io_priv;

	return serdev_device_break_ctl(serdev, state);
}

static int sdlin_io_set_baud(struct lin_uart *u, u32 baud)
{
	struct serdev_device *serdev = u->io_priv;
	unsigned int actual;

	actual = serdev_device_set_baudrate(serdev, baud);
	if (!actual)
		return -EIO;
	return 0;
}

static void sdlin_io_flush_buffer(struct lin_uart *u)
{
	struct serdev_device *serdev = u->io_priv;

	serdev_device_write_flush(serdev);
}

static const struct lin_uart_io_ops sdlin_io_ops = {
	.write		= sdlin_io_write,
	.break_ctl	= sdlin_io_break_ctl,
	.set_baud	= sdlin_io_set_baud,
	.flush_buffer	= sdlin_io_flush_buffer,
};

static size_t sdlin_receive_buf(struct serdev_device *serdev,
				const u8 *cp, size_t count)
{
	struct sdlin *sd = serdev_device_get_drvdata(serdev);

	if (!netif_running(sd->dev))
		return count;	/* consume to keep the buffer draining */

	/* serdev does not pass flags (e.g. TTY_BREAK). The parser
	 * will still work, but only on rx timeout path.
	 * fixme: add a serdev API to pass flags, and use it here.
	 */
	lin_uart_receive_buf(&sd->u, cp, NULL, count);
	return count;
}

static void sdlin_write_wakeup(struct serdev_device *serdev)
{
	struct sdlin *sd = serdev_device_get_drvdata(serdev);

	if (!netif_running(sd->dev))
		return;
	lin_uart_write_wakeup(&sd->u);
}

static const struct serdev_device_ops sdlin_serdev_ops = {
	.receive_buf	= sdlin_receive_buf,
	.write_wakeup	= sdlin_write_wakeup,
};

static int sdlin_op_master_start(struct lin_dev *ld)
{
	struct sdlin *sd = netdev_priv(ld->dev);

	set_bit(LIN_SCHED_F_MASTER_RUNNING, &sd->s.flags);
	return 0;
}

static int sdlin_op_master_stop(struct lin_dev *ld)
{
	struct sdlin *sd = netdev_priv(ld->dev);
	unsigned long flags;

	spin_lock_irqsave(&sd->lock, flags);
	clear_bit(LIN_SCHED_F_MASTER_RUNNING, &sd->s.flags);
	lin_scheduler_stop(&sd->s);

	if (test_and_clear_bit(LIN_SCHED_F_HDR_REQ, &sd->s.flags) ||
	    sd->s.hdr_status == -EINPROGRESS) {
		sd->s.hdr_status = -ECANCELED;
		set_bit(LIN_SCHED_F_HDR_DONE, &sd->s.flags);
	}
	spin_unlock_irqrestore(&sd->lock, flags);

	wake_up(&sd->kwt_wq);
	return 0;
}

static int sdlin_op_set_response(struct lin_dev *ld, u8 lin_id,
				 const u8 *data, u8 len, bool is_cs_enhanced)
{
	struct sdlin *sd = netdev_priv(ld->dev);
	unsigned long flags;

	spin_lock_irqsave(&sd->lock, flags);
	lin_resp_set(&sd->resp, lin_id, data, len, is_cs_enhanced);
	spin_unlock_irqrestore(&sd->lock, flags);
	return 0;
}

static int sdlin_op_clear_response(struct lin_dev *ld, u8 lin_id)
{
	struct sdlin *sd = netdev_priv(ld->dev);
	unsigned long flags;

	spin_lock_irqsave(&sd->lock, flags);
	lin_resp_clear(&sd->resp, lin_id);
	spin_unlock_irqrestore(&sd->lock, flags);
	return 0;
}

static int sdlin_op_schedule_load(struct lin_dev *ld,
				  const struct lin_schedule *schedule)
{
	struct sdlin *sd = netdev_priv(ld->dev);
	struct lin_schedule *copy, *old;
	unsigned long flags;

	copy = kmemdup(schedule, struct_size(schedule, slots, schedule->slot_count),
		       GFP_KERNEL);
	if (!copy)
		return -ENOMEM;

	spin_lock_irqsave(&sd->lock, flags);
	old = lin_scheduler_load(&sd->s, copy);
	spin_unlock_irqrestore(&sd->lock, flags);

	kfree(old);
	return 0;
}

static int sdlin_op_schedule_delete(struct lin_dev *ld, u8 sched_id)
{
	struct sdlin *sd = netdev_priv(ld->dev);
	struct lin_schedule *old;
	unsigned long flags;

	spin_lock_irqsave(&sd->lock, flags);
	old = lin_scheduler_remove(&sd->s, sched_id);
	spin_unlock_irqrestore(&sd->lock, flags);

	kfree(old);
	return 0;
}

static int sdlin_op_schedule_activate(struct lin_dev *ld, u8 sched_id)
{
	struct sdlin *sd = netdev_priv(ld->dev);
	unsigned long flags;
	unsigned long timeout_j;

	spin_lock_irqsave(&sd->lock, flags);
	if (!test_bit(LIN_SCHED_F_RUNNING, &sd->s.flags)) {
		sd->s.active = sched_id;
		sd->s.slot = 0;
		sd->s.next_slot = ktime_get();
		set_bit(LIN_SCHED_F_RUNNING, &sd->s.flags);
		spin_unlock_irqrestore(&sd->lock, flags);
		wake_up(&sd->kwt_wq);
		return 0;
	}

	/* a schedule is currently active, switch at next slot boundary */
	reinit_completion(&sd->s.switch_done);
	sd->s.switch_to = sched_id;
	sd->s.switch_req = true;
	timeout_j = usecs_to_jiffies(LIN_SCHEDULE_SLOT_MAX_US) +
		    msecs_to_jiffies(100);
	spin_unlock_irqrestore(&sd->lock, flags);

	wake_up(&sd->kwt_wq);

	if (!wait_for_completion_timeout(&sd->s.switch_done, timeout_j)) {
		int ret = -ETIMEDOUT;

		spin_lock_irqsave(&sd->lock, flags);
		/* a completion & timeout race could leave the core
		 * recording an incorrect active_schedule, so check the
		 * outcome.
		 */
		if (!sd->s.switch_req && sd->s.active == sched_id)
			ret = 0;
		else
			sd->s.switch_req = false;
		spin_unlock_irqrestore(&sd->lock, flags);
		return ret;
	}
	return 0;
}

static int sdlin_op_schedule_stop(struct lin_dev *ld)
{
	struct sdlin *sd = netdev_priv(ld->dev);
	unsigned long flags;

	spin_lock_irqsave(&sd->lock, flags);
	lin_scheduler_stop(&sd->s);
	spin_unlock_irqrestore(&sd->lock, flags);

	wake_up(&sd->kwt_wq);
	return 0;
}

static int sdlin_op_header_send(struct lin_dev *ld, u8 lin_id,
				const u8 *data, u8 len, bool is_cs_enhanced)
{
	struct sdlin *sd = netdev_priv(ld->dev);
	unsigned long flags;
	unsigned long timeout_j;
	int ret;

	spin_lock_irqsave(&sd->lock, flags);
	if (sd->s.hdr_status == -EINPROGRESS) {
		spin_unlock_irqrestore(&sd->lock, flags);
		return -EBUSY; /* reject if another header is already pending */
	}
	sd->s.hdr_id = lin_id & LIN_ID_MASK;
	memcpy(sd->s.hdr_data, data, len);
	sd->s.hdr_len = len;
	sd->s.hdr_enhanced = is_cs_enhanced;
	sd->s.hdr_status = -EINPROGRESS;
	clear_bit(LIN_SCHED_F_HDR_DONE, &sd->s.flags);
	set_bit(LIN_SCHED_F_HDR_REQ, &sd->s.flags);
	spin_unlock_irqrestore(&sd->lock, flags);

	wake_up(&sd->kwt_wq);

	timeout_j = usecs_to_jiffies(LIN_SCHEDULE_SLOT_MAX_US) +
		    msecs_to_jiffies(100);
	if (!wait_event_timeout(sd->kwt_wq,
				test_bit(LIN_SCHED_F_HDR_DONE, &sd->s.flags),
				timeout_j)) {
		spin_lock_irqsave(&sd->lock, flags);
		sd->s.hdr_status = -ETIMEDOUT;
		spin_unlock_irqrestore(&sd->lock, flags);
	}

	spin_lock_irqsave(&sd->lock, flags);
	ret = sd->s.hdr_status;
	sd->s.hdr_status = 0;
	clear_bit(LIN_SCHED_F_HDR_DONE, &sd->s.flags);
	spin_unlock_irqrestore(&sd->lock, flags);
	return ret;
}

static int sdlin_op_wakeup_send(struct lin_dev *ld)
{
	struct sdlin *sd = netdev_priv(ld->dev);

	return lin_uart_wakeup_request(&sd->u);
}

static int sdlin_op_set_bitrate(struct lin_dev *ld, u32 bitrate)
{
	struct sdlin *sd = netdev_priv(ld->dev);

	return lin_uart_set_baud(&sd->u, bitrate);
}

static const struct lin_dev_ops sdlin_lin_ops = {
	.master_start		= sdlin_op_master_start,
	.master_stop		= sdlin_op_master_stop,
	.set_response		= sdlin_op_set_response,
	.clear_response		= sdlin_op_clear_response,
	.schedule_load		= sdlin_op_schedule_load,
	.schedule_delete	= sdlin_op_schedule_delete,
	.schedule_activate	= sdlin_op_schedule_activate,
	.schedule_stop		= sdlin_op_schedule_stop,
	.header_send		= sdlin_op_header_send,
	.wakeup_send		= sdlin_op_wakeup_send,
	.set_bitrate		= sdlin_op_set_bitrate,
};

static int sdlin_netdev_open(struct net_device *dev)
{
	netif_carrier_on(dev);
	netif_start_queue(dev);
	return 0;
}

static int sdlin_netdev_stop(struct net_device *dev)
{
	struct sdlin *sd = netdev_priv(dev);

	netif_stop_queue(dev);
	netif_carrier_off(dev);
	lin_uart_wakeup_abort(&sd->u);
	return 0;
}

static netdev_tx_t sdlin_netdev_xmit(struct sk_buff *skb,
				     struct net_device *dev)
{
	/* LIN transmissions are exclusively handled by the driver's scheduler
	 * and publisher responses. Attempts to use dev_queue_xmit are dropped.
	 */
	kfree_skb(skb);
	dev->stats.tx_dropped++;
	return NETDEV_TX_OK;
}

static const struct net_device_ops sdlin_netdev_ops = {
	.ndo_open	= sdlin_netdev_open,
	.ndo_stop	= sdlin_netdev_stop,
	.ndo_start_xmit	= sdlin_netdev_xmit,
};

 /* Use either the transceiver's current-speed, or the UART's current-speed */
static int sdlin_resolve_bitrate(struct serdev_device *serdev, u32 *out)
{
	struct device *parent = serdev->dev.parent;
	u32 bitrate;

	if (device_property_read_u32(&serdev->dev, "current-speed",
				     &bitrate) == 0)
		goto check;

	if (parent &&
	    device_property_read_u32(parent, "current-speed", &bitrate) == 0)
		goto check;

	bitrate = LIN_BITRATE_DEFAULT;

check:
	if (bitrate < LIN_BITRATE_MIN || bitrate > LIN_BITRATE_MAX) {
		dev_err(&serdev->dev,
			"bitrate %u out of range [%u, %u]\n", bitrate,
			LIN_BITRATE_MIN, LIN_BITRATE_MAX);
		return -EINVAL;
	}
	*out = bitrate;
	return 0;
}

static int sdlin_probe(struct serdev_device *serdev)
{
	struct net_device *dev;
	struct lin_dev *ld;
	struct sdlin *sd;
	unsigned int actual;
	u32 bitrate;
	int err;

	err = sdlin_resolve_bitrate(serdev, &bitrate);
	if (err)
		return err;

	dev = alloc_lindev(sizeof(struct sdlin), &sdlin_lin_ops);
	if (!dev)
		return -ENOMEM;

	sd = netdev_priv(dev);

	/* Configure LIN state */
	spin_lock_init(&sd->lock);
	lin_resp_table_init(&sd->resp);
	init_waitqueue_head(&sd->kwt_wq);
	lin_scheduler_init(&sd->s);

	/* Configure LIN metadata */
	ld = lin_get_ml_priv(dev);
	lin_uart_init(&sd->u, dev, &sd->resp, &sd->s, &sd->lock, &sd->kwt_wq,
		      &sdlin_io_ops, serdev, bitrate);

	/* Configure netdev interface */
	sd->dev = dev;
	dev->netdev_ops = &sdlin_netdev_ops;
	SET_NETDEV_DEV(dev, &serdev->dev);

	/* configure serdev */
	sd->serdev = serdev;
	serdev_device_set_drvdata(serdev, sd);
	serdev_device_set_client_ops(serdev, &sdlin_serdev_ops);
	err = serdev_device_open(serdev);
	if (err) {
		dev_err(&serdev->dev, "serdev_device_open failed: %d\n", err);
		goto err_free;
	}
	actual = serdev_device_set_baudrate(serdev, bitrate);
	if (!actual) {
		dev_err(&serdev->dev, "serdev_device_set_baudrate(%u) failed\n",
			bitrate);
		err = -EIO;
		goto err_close;
	}
	sd->u.baud = actual;
	ld->bitrate = actual;
	serdev_device_set_flow_control(serdev, false);

	ld->caps = LIN_CAP_WAKEUP;
	/* slave publishing is only supported if we can set the FIFO trigger */
	if (sdlin_setup_fifo(sd))
		ld->caps |= LIN_CAP_PUB_SLAVE;

	err = lin_register_netdev(dev);
	if (err) {
		dev_err(&serdev->dev, "lin_register_netdev failed: %d\n", err);
		goto err_close;
	}

	sd->kwthread = kthread_run(lin_sched_kthread_fn, &sd->u,
				   "sdlin/%s", dev->name);
	if (IS_ERR(sd->kwthread)) {
		err = PTR_ERR(sd->kwthread);
		sd->kwthread = NULL;
		lin_unregister_netdev(dev);
		goto err_close;
	}

	netdev_info(dev, "sdlin attached at %u bps\n", actual);
	return 0;

err_close:
	serdev_device_close(serdev);
err_free:
	free_lindev(dev);
	return err;
}

static void sdlin_remove(struct serdev_device *serdev)
{
	struct sdlin *sd = serdev_device_get_drvdata(serdev);

	/* Fires NETDEV_GOING_DOWN so the core won't allow any subsequent
	 * driver ops.
	 */
	lin_unregister_netdev(sd->dev);

	kthread_stop(sd->kwthread);

	serdev_device_close(serdev);
	lin_scheduler_destroy(&sd->s);
	free_lindev(sd->dev);
}

static const struct of_device_id sdlin_of_match[] = {
	{ .compatible = "lin-transceiver" },
	{}
};
MODULE_DEVICE_TABLE(of, sdlin_of_match);

static struct serdev_device_driver sdlin_driver = {
	.probe		= sdlin_probe,
	.remove		= sdlin_remove,
	.driver = {
		.name		= DRV_NAME,
		.of_match_table	= sdlin_of_match,
	},
};
module_serdev_device_driver(sdlin_driver);
