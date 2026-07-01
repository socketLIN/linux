// SPDX-License-Identifier: (GPL-2.0 OR BSD-3-Clause)
/*
 * dev.c - LIN network device registration helpers
 *
 * Author: Kyle Bader <kyle.bader94@gmail.com>
 * Copyright (c) 2026 Kyle Bader
 */

#include <linux/export.h>
#include <linux/if_arp.h>
#include <linux/mutex.h>
#include <linux/netdevice.h>
#include <linux/rcupdate.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/lin.h>
#include <linux/lin/bus.h>
#include <linux/lin/core.h>
#include <linux/lin/dev.h>

#include <net/rtnetlink.h>
#include <net/sock.h>

/**
 * lin_setup - configure net_device fields for a LIN interface
 * @dev: the netdev being prepared
 *
 * Used as the setup callback to alloc_netdev(). alloc_lindev() passes
 * this automatically. Drivers that allocate via alloc_netdev_mq()
 * directly should invoke it from their own setup function.
 */
void lin_setup(struct net_device *dev)
{
	dev->type		= ARPHRD_LIN;
	dev->mtu		= LIN_MTU;
	dev->min_mtu		= LIN_MTU;
	dev->max_mtu		= LIN_MTU;
	dev->hard_header_len	= 0;
	dev->addr_len		= 0;
	dev->tx_queue_len	= 0;
	dev->flags		= IFF_NOARP;
	dev->priv_flags		|= IFF_NO_QUEUE;
}
EXPORT_SYMBOL(lin_setup);

/**
 * lin_dev_init - initialise the LIN core's struct lin_dev
 * @dev:         a net_device whose private area was sized to hold the
 *               driver private region followed by struct lin_dev
 * @ops:         driver provided LIN ops vtable, stored on the lin_dev
 * @sizeof_priv: size of the driver private region preceding the lin_dev,
 *               in bytes (the same value passed to alloc_lindev())
 *
 * Locates the embedded struct lin_dev within netdev_priv(), initialises
 * the core owned state, and tags dev->ml_priv with ML_PRIV_LIN. Factored
 * out of alloc_lindev() so drivers that allocate their netdev through
 * rtnl_link_ops (and therefore cannot call alloc_lindev()) can run the
 * same initialisation from their setup callback.
 */
void lin_dev_init(struct net_device *dev, const struct lin_dev_ops *ops,
		  int sizeof_priv)
{
	struct lin_dev *ld = (struct lin_dev *)((char *)netdev_priv(dev) +
						LIN_PRIV_OFFSET(sizeof_priv));

	ld->dev = dev;
	ld->ops = ops;
	mutex_init(&ld->policy_lock);
	RCU_INIT_POINTER(ld->master_sk, NULL);
	memset(ld->schedules, 0, sizeof(ld->schedules));
	ld->active_schedule = -1;
	ld->going_down = false;

	lin_set_ml_priv(dev, ld);
}
EXPORT_SYMBOL(lin_dev_init);

/**
 * alloc_lindev - allocate a LIN network device
 * @sizeof_priv: size of the driver's private data area, in bytes
 * @ops:         driver-provided LIN ops vtable. Stored on the new
 *               lin_dev and immutable for the lifetime of the
 *               netdev. Must be non-NULL.
 *
 * Allocates a net_device with enough room for the driver's private
 * area and the LIN core's struct lin_dev. The driver's private area
 * is reachable via netdev_priv(). The core's lin_dev is reachable
 * via lin_get_ml_priv(). On success, the returned netdev has
 * dev->type == ARPHRD_LIN and dev->ml_priv tagged ML_PRIV_LIN.
 *
 * The driver must populate any LIN_CAP_* feature flags it supports
 * in lin_get_ml_priv(dev)->caps after this returns and before calling
 * lin_register_netdev().
 *
 * Return: the new net_device on success, NULL on allocation failure
 * or when @ops is NULL.
 */
struct net_device *alloc_lindev(int sizeof_priv,
				const struct lin_dev_ops *ops)
{
	struct net_device *dev;
	int size;

	if (!ops)
		return NULL;

	/* Memory layout within netdev_priv():
	 *
	 *   +-----------------------------+
	 *   | driver's private data       |  <- netdev_priv(dev)
	 *   +-----------------------------+
	 *   | struct lin_dev              |  <- lin_get_ml_priv(dev)
	 *   +-----------------------------+
	 */
	size = LIN_PRIV_SIZE(sizeof_priv);

	dev = alloc_netdev(size, "lin%d", NET_NAME_UNKNOWN, lin_setup);
	if (!dev)
		return NULL;

	dev->rtnl_link_ops = &lin_link_ops;

	lin_dev_init(dev, ops, sizeof_priv);

	return dev;
}
EXPORT_SYMBOL(alloc_lindev);

/**
 * free_lindev - release a LIN network device allocated with alloc_lindev()
 * @dev: the netdev to free
 *
 * Call after lin_unregister_netdev(), or directly if driver setup fails before
 * registration. Wraps free_netdev().
 */
void free_lindev(struct net_device *dev)
{
	free_netdev(dev);
}
EXPORT_SYMBOL(free_lindev);

/**
 * lin_register_netdev - register a LIN network device with the network stack
 * @dev: the netdev to register
 *
 * Wraps register_netdev() and performs LIN-specific sanity checks.
 * Leaves the interface in the carrier off state.
 *
 * Return: 0 on success, a negative errno on failure.
 */
int lin_register_netdev(struct net_device *dev)
{
	struct lin_dev *ld = lin_get_ml_priv(dev);

	if (dev->type != ARPHRD_LIN || !ld)
		return -EINVAL;

	/* Require all coreops */
	if (!ld->ops->master_start || !ld->ops->master_stop ||
	    !ld->ops->schedule_load || !ld->ops->schedule_delete ||
	    !ld->ops->schedule_activate || !ld->ops->schedule_stop ||
	    !ld->ops->header_send ||
	    !ld->ops->set_response || !ld->ops->clear_response)
		return -EINVAL;

	/* @wakeup_send is optional */
	if (!!(ld->caps & LIN_CAP_WAKEUP) != !!ld->ops->wakeup_send)
		return -EINVAL;

	/* Mark the interface as carrier off. The driver marks carrier on when
	 * the controller is ready to exchange frames.
	 */
	netif_carrier_off(dev);

	return register_netdev(dev);
}
EXPORT_SYMBOL(lin_register_netdev);

/**
 * lin_unregister_netdev - unregister a LIN network device
 * @dev: the netdev to unregister
 *
 * Wraps unregister_netdev(). After this returns the interface is no
 * longer visible to the network stack, but the net_device remains
 * allocated *call free_lindev() to release it).
 */
void lin_unregister_netdev(struct net_device *dev)
{
	unregister_netdev(dev);
}
EXPORT_SYMBOL(lin_unregister_netdev);
