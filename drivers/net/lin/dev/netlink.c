// SPDX-License-Identifier: GPL-2.0
/*
 * drivers/net/lin/dev/netlink.c
 *
 * Author: Kyle Bader <kyle.bader94@gmail.com>
 * Copyright (c) 2026 Kyle Bader
 */

#include <linux/lin/bus.h>
#include <linux/lin/core.h>
#include <linux/lin/dev.h>
#include <linux/module.h>
#include <linux/netdevice.h>
#include <linux/skbuff.h>
#include <net/netlink.h>
#include <net/rtnetlink.h>

#include <uapi/linux/lin/netlink.h>

/**
 * lin_link_get_size - rtnl_link_ops .get_size for LIN devices
 * @dev: the LIN netdev
 *
 * Sizes the LIN specific attribute block carried inside IFLA_INFO_DATA
 * on RTM_*LINK messages.
 *
 * Context: rtnl_lock held.
 * Return: byte size of the LIN attribute block.
 */
size_t lin_link_get_size(const struct net_device *dev)
{
	return nla_total_size(sizeof(u32)) +	/* IFLA_LIN_CAPS             */
	       nla_total_size(sizeof(u32)) +	/* IFLA_LIN_BITRATE          */
	       nla_total_size(sizeof(u8));	/* IFLA_LIN_FORCE_PUB_SLAVE  */
}
EXPORT_SYMBOL(lin_link_get_size);

/**
 * lin_link_fill_info - rtnl_link_ops .fill_info for LIN devices
 * @skb: netlink skb being built
 * @dev: the LIN netdev
 *
 * Writes the LIN specific attribute block into @skb.
 *
 * Context: rtnl_lock held.
 * Return: 0 on success, -EINVAL when @dev is not a LIN netdev,
 *         -EMSGSIZE when @skb runs out of room.
 */
int lin_link_fill_info(struct sk_buff *skb, const struct net_device *dev)
{
	struct lin_dev *ld = lin_get_ml_priv((struct net_device *)dev);

	if (!ld)
		return -EINVAL;
	if (nla_put_u32(skb, IFLA_LIN_CAPS, ld->caps))
		return -EMSGSIZE;
	if (nla_put_u32(skb, IFLA_LIN_BITRATE, ld->bitrate))
		return -EMSGSIZE;
	if (nla_put_u8(skb, IFLA_LIN_FORCE_PUB_SLAVE,
		       ld->force_pub_slave ? 1 : 0))
		return -EMSGSIZE;
	return 0;
}
EXPORT_SYMBOL(lin_link_fill_info);

/*
 * IFLA_LIN_* policy. Only writable attributes are listed. IFLA_LIN_CAPS
 * is driver immutable, so it is intentionally omitted.
 */
const struct nla_policy lin_link_policy[IFLA_LIN_MAX + 1] = {
	[IFLA_LIN_BITRATE]		= { .type = NLA_U32 },
	[IFLA_LIN_FORCE_PUB_SLAVE]	= { .type = NLA_U8 },
};
EXPORT_SYMBOL(lin_link_policy);

/**
 * lin_link_changelink - rtnl_link_ops .changelink for LIN devices
 * @dev:    the LIN netdev being modified
 * @tb:     parsed IFLA_* link level attributes
 * @data:   parsed IFLA_LIN_* attribute block from IFLA_INFO_DATA
 * @extack: netlink ack/error context
 *
 * Applies LIN specific link level mutations carried in IFLA_INFO_DATA.
 * Two writable attributes today:
 *   - IFLA_LIN_BITRATE calls the driver's @set_bitrate op and updates
 *     the cached @lin_dev.bitrate on success. Rejected with -EBUSY
 *     while the interface is up, the cluster bitrate is configuration
 *     time state (see the comment at the check).
 *   - IFLA_LIN_FORCE_PUB_SLAVE is an operator override of the slave
 *     publisher cap gate. Toggles @lin_dev.force_pub_slave.
 *
 * Drivers point their rtnl_link_ops .changelink at this helper directly.
 *
 * Context: rtnl_lock held. Takes @lin_dev.policy_lock across the
 * set_bitrate op.
 *
 * Return: 0 on success, -EBUSY for a bitrate change on a running
 * interface, -EOPNOTSUPP if a driver does not implement the
 * corresponding operation, -EINVAL for a bitrate outside the LIN spec
 * range, or another -errno propagated from the driver.
 */
int lin_link_changelink(struct net_device *dev, struct nlattr *tb[],
			struct nlattr *data[], struct netlink_ext_ack *extack)
{
	struct lin_dev *ld = lin_get_ml_priv(dev);
	int ret;

	if (!ld)
		return -ENODEV;
	if (!data)
		return 0;

	if (data[IFLA_LIN_BITRATE]) {
		u32 bitrate = nla_get_u32(data[IFLA_LIN_BITRATE]);

		/* Do not allow changing the bitrate while running.
		 *
		 * A LIN cluster's bitrate is a fixed property of its
		 * description: peers are configured independently and the
		 * protocol has no way to tell them the rate moved, so a
		 * reprogram on a live bus does not corrupt one frame, it
		 * corrupts every frame until the whole cluster is
		 * reconfigured. Deferring the write to a slot boundary
		 * would only make that tidy, so refuse instead, matching
		 * can_changelink. Checked before the capability gate for
		 * the same reason CAN checks it first: it is about the
		 * request being valid now, not about the driver.
		 *
		 * Race free by construction: we hold rtnl and so do
		 * ndo_open/ndo_stop, so the interface cannot come up
		 * underneath this check.
		 */
		if (dev->flags & IFF_UP) {
			NL_SET_ERR_MSG_ATTR(extack, data[IFLA_LIN_BITRATE],
					    "interface is up, bring it down to change the bitrate");
			return -EBUSY;
		}

		if (!ld->ops->set_bitrate) {
			NL_SET_ERR_MSG_ATTR(extack, data[IFLA_LIN_BITRATE],
					    "driver does not support runtime bitrate changes");
			return -EOPNOTSUPP;
		}

		if (bitrate < LIN_BITRATE_MIN || bitrate > LIN_BITRATE_MAX) {
			NL_SET_ERR_MSG_ATTR(extack, data[IFLA_LIN_BITRATE],
					    "bitrate outside the LIN spec range [1000, 20000]");
			return -EINVAL;
		}
		/* The interface is down, so no schedule is running and no
		 * slot can be in flight. @policy_lock still orders us
		 * against the sockopt driven policy ops, which do not
		 * require the interface to be up: a publish on a down
		 * interface can have a driver resync in flight, and a baud
		 * reprogram must not land in the middle of one.
		 */
		mutex_lock(&ld->policy_lock);
		ret = ld->ops->set_bitrate(ld, bitrate);
		if (!ret)
			ld->bitrate = bitrate;
		mutex_unlock(&ld->policy_lock);
		if (ret) {
			NL_SET_ERR_MSG_ATTR(extack, data[IFLA_LIN_BITRATE],
					    "driver rejected bitrate");
			return ret;
		}
	}

	if (data[IFLA_LIN_FORCE_PUB_SLAVE]) {
		bool force = !!nla_get_u8(data[IFLA_LIN_FORCE_PUB_SLAVE]);

		if (force != ld->force_pub_slave) {
			ld->force_pub_slave = force;
			if (force)
				netdev_info(dev,
					    "LIN_CAP_PUB_SLAVE cap-gate overridden by operator; slave-publisher timing is not enforced\n");
			else
				netdev_info(dev,
					    "LIN_CAP_PUB_SLAVE override cleared\n");
		}
	}

	return 0;
}
EXPORT_SYMBOL(lin_link_changelink);

struct rtnl_link_ops lin_link_ops __read_mostly = {
	.kind		= "lin",
	.maxtype	= IFLA_LIN_MAX,
	.policy		= lin_link_policy,
	.get_size	= lin_link_get_size,
	.fill_info	= lin_link_fill_info,
	.changelink	= lin_link_changelink,
};
EXPORT_SYMBOL(lin_link_ops);

static int __init lin_link_ops_register(void)
{
	return rtnl_link_register(&lin_link_ops);
}

static void __exit lin_link_ops_unregister(void)
{
	rtnl_link_unregister(&lin_link_ops);
}

module_init(lin_link_ops_register);
module_exit(lin_link_ops_unregister);
