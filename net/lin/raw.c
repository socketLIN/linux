// SPDX-License-Identifier: (GPL-2.0 OR BSD-3-Clause)
/*
 * raw.c - Raw sockets for protocol family LIN
 *
 * Author: Kyle Bader <kyle.bader94@gmail.com>
 * Copyright (c) 2026 Kyle Bader
 * All rights reserved.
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
 */

#include <linux/if_arp.h>
#include <linux/init.h>
#include <linux/list.h>
#include <linux/module.h>
#include <linux/net.h>
#include <linux/netdevice.h>
#include <linux/rtnetlink.h>
#include <linux/slab.h>
#include <linux/socket.h>
#include <linux/spinlock.h>
#include <linux/string.h>
#include <linux/uaccess.h>
#include <linux/lin.h>
#include <linux/lin/bus.h>
#include <linux/lin/core.h>
#include <linux/lin/dev.h>
#include <linux/lin/error.h>
#include <linux/lin/raw.h>
#include <linux/lin/skb.h>
#include <net/sock.h>
#include <net/net_namespace.h>

MODULE_DESCRIPTION("PF_LIN raw protocol");
MODULE_LICENSE("Dual BSD/GPL");
MODULE_AUTHOR("Kyle Bader <kyle.bader94@gmail.com>");
MODULE_ALIAS("lin-proto-1");

#define LIN_RAW_MIN_NAMELEN \
	(offsetof(struct sockaddr_lin, lin_ifindex) + sizeof(int))

/* A raw socket has a list of lin_filters attached to it, each receiving
 * the LIN frames matching that filter.  If the filter list is empty,
 * no LIN frames will be received by the socket.  The default after
 * opening the socket, is to have one filter which receives all frames.
 * The filter list is allocated dynamically with the exception of the
 * list containing only one item.  This common case is optimized by
 * storing the single filter in dfilter, to avoid using dynamic memory.
 */
struct lin_uniqframe {
	const struct sk_buff	*skb;
	int			skbcnt;
	unsigned int		join_rx_count;
};

struct lin_raw_sock {
	struct lin_sock		lin;	/* must be first; embeds struct sock and
					 * the common loopback / recv_own_msgs
					 * flags - see <linux/lin/core.h>
					 */
	struct net_device	*dev;
	netdevice_tracker	dev_tracker;
	struct list_head	notifier;
	int			ifindex;
	unsigned int		bound:1;
	unsigned int		is_master:1;	/* LIN_RAW_MASTER held */
	unsigned int		join_filters:1;
	unsigned int		wakeup_filter:1; /* LIN_RAW_WAKEUP_FILTER on */
	unsigned int		sleep_filter:1;	 /* LIN_RAW_SLEEP_FILTER on  */
	__u32			err_mask;
	int			count;
	struct lin_uniqframe __percpu	*uniq;
	struct lin_filter	dfilter;	/* default single filter */
	struct lin_filter	*filter;	/* pointer to filter(s) */
};

static LIST_HEAD(lin_raw_notifier_list);
static DEFINE_SPINLOCK(lin_raw_notifier_lock);
static struct lin_raw_sock *lin_raw_busy_notifier;

static inline struct lin_raw_sock *lin_raw_sk(const struct sock *sk)
{
	return (struct lin_raw_sock *)sk;
}

static void lin_raw_rcv(struct sk_buff *oskb, void *data)
{
	struct sock *sk = (struct sock *)data;
	struct lin_raw_sock *ro = lin_raw_sk(sk);
	enum skb_drop_reason reason;
	struct sk_buff *skb;
	struct sockaddr_lin *addr;

	/* check if sk contributed to the frame */
	if (!ro->lin.recv_own_msgs) {
		const struct lin_frame *lf =
			(const struct lin_frame *)oskb->data;

		if (!(lf->flags & LIN_F_ERR)) {
			struct lin_skb_priv *prv = lin_skb_prv(oskb);

			if (prv->master_owner == sk ||
			    prv->publisher_owner == sk)
				return;
		}
	}

	/* eliminate multiple filter matches for the same skb */
	if (!(((const struct lin_frame *)oskb->data)->flags &
	      (LIN_F_ERR | LIN_F_WAKEUP))) {
		if (this_cpu_ptr(ro->uniq)->skb == oskb &&
		    this_cpu_ptr(ro->uniq)->skbcnt == lin_skb_prv(oskb)->skbcnt) {
			if (!ro->join_filters)
				return;

			this_cpu_inc(ro->uniq->join_rx_count);
			if (this_cpu_ptr(ro->uniq)->join_rx_count < ro->count)
				return;
		} else {
			this_cpu_ptr(ro->uniq)->skb = oskb;
			this_cpu_ptr(ro->uniq)->skbcnt = lin_skb_prv(oskb)->skbcnt;
			this_cpu_ptr(ro->uniq)->join_rx_count = 1;
			/* With AND-semantics, the first match is not enough. */
			if (ro->join_filters && ro->count > 1)
				return;
		}
	}

	/* clone the given skb to be able to enqueue it into the rcv queue */
	skb = skb_clone(oskb, GFP_ATOMIC);
	if (!skb)
		return;

	/* Put the datagram to the queue so that raw_recvmsg() can get
	 * it from there. We need to pass the interface index to
	 * raw_recvmsg(). We pass a whole struct sockaddr_lin in
	 * skb->cb containing the interface index.
	 */
	sock_skb_cb_check_size(sizeof(struct sockaddr_lin));
	addr = (struct sockaddr_lin *)skb->cb;
	memset(addr, 0, sizeof(*addr));
	addr->lin_family = AF_LIN;
	addr->lin_ifindex = skb->dev->ifindex;

	if (sock_queue_rcv_skb_reason(sk, skb, &reason) < 0)
		sk_skb_reason_drop(sk, skb, reason);
}

/* filter enable / disable helpers */

static int lin_raw_enable_filters(struct net *net, struct net_device *dev,
				  struct sock *sk,
				  const struct lin_filter *filter, int count)
{
	int err = 0;
	int i;

	for (i = 0; i < count; i++) {
		err = lin_rx_register(net, dev,
				      filter[i].lin_id, filter[i].id_mask,
				      filter[i].flags, filter[i].flags_mask,
				      0,
				      lin_raw_rcv, sk, "raw", sk);
		if (err) {
			/* clean up successfully registered filters */
			while (--i >= 0)
				lin_rx_unregister(net, dev,
						  filter[i].lin_id,
						  filter[i].id_mask,
						  filter[i].flags,
						  filter[i].flags_mask,
						  0, lin_raw_rcv, sk);
			break;
		}
	}

	return err;
}

static int lin_raw_enable_errfilter(struct net *net, struct net_device *dev,
				    struct sock *sk, __u32 err_mask)
{
	int err = 0;

	if (err_mask)
		err = lin_rx_register(net, dev, 0, 0, 0, 0, err_mask,
				      lin_raw_rcv, sk, "raw", sk);

	return err;
}

static void lin_raw_disable_filters(struct net *net, struct net_device *dev,
				    struct sock *sk,
				    const struct lin_filter *filter, int count)
{
	int i;

	for (i = 0; i < count; i++)
		lin_rx_unregister(net, dev,
				  filter[i].lin_id, filter[i].id_mask,
				  filter[i].flags, filter[i].flags_mask,
				  0, lin_raw_rcv, sk);
}

static void lin_raw_disable_errfilter(struct net *net, struct net_device *dev,
				      struct sock *sk, __u32 err_mask)
{
	if (err_mask)
		lin_rx_unregister(net, dev, 0, 0, 0, 0, err_mask,
				  lin_raw_rcv, sk);
}

static int lin_raw_enable_wakeupfilter(struct net *net, struct net_device *dev,
				       struct sock *sk, bool on)
{
	if (!on)
		return 0;

	return lin_rx_register_wakeup(net, dev, lin_raw_rcv, sk, "raw", sk);
}

static void lin_raw_disable_wakeupfilter(struct net *net,
					 struct net_device *dev,
					 struct sock *sk, bool on)
{
	if (on)
		lin_rx_unregister_wakeup(net, dev, lin_raw_rcv, sk);
}

static int lin_raw_enable_sleepfilter(struct net *net, struct net_device *dev,
				      struct sock *sk, bool on)
{
	if (!on)
		return 0;

	return lin_rx_register_sleep(net, dev, lin_raw_rcv, sk, "raw", sk);
}

static void lin_raw_disable_sleepfilter(struct net *net,
					struct net_device *dev,
					struct sock *sk, bool on)
{
	if (on)
		lin_rx_unregister_sleep(net, dev, lin_raw_rcv, sk);
}

static int lin_raw_enable_allfilters(struct net *net, struct net_device *dev,
				     struct sock *sk)
{
	struct lin_raw_sock *ro = lin_raw_sk(sk);
	int err;

	err = lin_raw_enable_filters(net, dev, sk, ro->filter, ro->count);
	if (err)
		return err;

	err = lin_raw_enable_errfilter(net, dev, sk, ro->err_mask);
	if (err) {
		lin_raw_disable_filters(net, dev, sk, ro->filter, ro->count);
		return err;
	}

	err = lin_raw_enable_wakeupfilter(net, dev, sk, ro->wakeup_filter);
	if (err) {
		lin_raw_disable_errfilter(net, dev, sk, ro->err_mask);
		lin_raw_disable_filters(net, dev, sk, ro->filter, ro->count);
		return err;
	}

	err = lin_raw_enable_sleepfilter(net, dev, sk, ro->sleep_filter);
	if (err) {
		lin_raw_disable_wakeupfilter(net, dev, sk, ro->wakeup_filter);
		lin_raw_disable_errfilter(net, dev, sk, ro->err_mask);
		lin_raw_disable_filters(net, dev, sk, ro->filter, ro->count);
	}

	return err;
}

static void lin_raw_disable_allfilters(struct net *net,
				       struct net_device *dev,
				       struct sock *sk)
{
	struct lin_raw_sock *ro = lin_raw_sk(sk);

	lin_raw_disable_filters(net, dev, sk, ro->filter, ro->count);
	lin_raw_disable_errfilter(net, dev, sk, ro->err_mask);
	lin_raw_disable_wakeupfilter(net, dev, sk, ro->wakeup_filter);
	lin_raw_disable_sleepfilter(net, dev, sk, ro->sleep_filter);
}

/* Release this socket's master and publisher claims on @dev
 *
 * Caller must hold rtnl_lock so these driver ops cannot race the netdev
 * close path (ndo_stop). The policy_lock taken here guards against
 * other policy operations on the interface.
 */
static void lin_raw_drop_claims(struct lin_raw_sock *ro,
				    struct net_device *dev)
{
	struct lin_dev *ld = lin_get_ml_priv(dev);
	struct sock *sk = &ro->lin.sk;

	ASSERT_RTNL();

	if (!ld)
		return;

	mutex_lock(&ld->policy_lock);
	if (ro->is_master) {
		lin_master_release(dev, sk);
		ro->is_master = 0;
	}
	lin_slave_release(dev, sk);
	mutex_unlock(&ld->policy_lock);
}

static void lin_raw_notify(struct lin_raw_sock *ro, unsigned long msg,
			   struct net_device *dev)
{
	struct sock *sk = &ro->lin.sk;

	if (!net_eq(dev_net(dev), sock_net(sk)))
		return;
	if (ro->dev != dev)
		return;

	switch (msg) {
	case NETDEV_UNREGISTER:
		lock_sock(sk);
		/* remove current filters & claims, then unregister */
		if (ro->bound) {
			lin_raw_drop_claims(ro, dev);
			lin_raw_disable_allfilters(dev_net(dev), dev, sk);
			netdev_put(ro->dev, &ro->dev_tracker);
		}

		if (ro->count > 1)
			kfree(ro->filter);

		ro->ifindex = 0;
		ro->bound = 0;
		ro->dev = NULL;
		ro->count = 0;
		release_sock(sk);

		sk->sk_err = ENODEV;
		if (!sock_flag(sk, SOCK_DEAD))
			sk_error_report(sk);
		break;

	case NETDEV_GOING_DOWN:
		/* The core's netdev notifier has already
		 * set ld->going_down under policy_lock, so any sockopt
		 * blocked on the lock will see -ENETDOWN on wakeup before
		 * touching the driver.
		 */
		lock_sock(sk);
		if (ro->bound)
			lin_raw_drop_claims(ro, dev);
		release_sock(sk);
		break;

	case NETDEV_DOWN:
		sk->sk_err = ENETDOWN;
		if (!sock_flag(sk, SOCK_DEAD))
			sk_error_report(sk);
		break;
	}
}

static int lin_raw_notifier(struct notifier_block *nb, unsigned long msg,
			    void *ptr)
{
	struct net_device *dev = netdev_notifier_info_to_dev(ptr);

	if (dev->type != ARPHRD_LIN)
		return NOTIFY_DONE;
	if (msg != NETDEV_UNREGISTER && msg != NETDEV_DOWN &&
	    msg != NETDEV_GOING_DOWN)
		return NOTIFY_DONE;
	if (unlikely(lin_raw_busy_notifier)) /* Check for reentrant bug. */
		return NOTIFY_DONE;

	spin_lock(&lin_raw_notifier_lock);
	list_for_each_entry(lin_raw_busy_notifier, &lin_raw_notifier_list,
			    notifier) {
		spin_unlock(&lin_raw_notifier_lock);
		lin_raw_notify(lin_raw_busy_notifier, msg, dev);
		spin_lock(&lin_raw_notifier_lock);
	}
	lin_raw_busy_notifier = NULL;
	spin_unlock(&lin_raw_notifier_lock);

	return NOTIFY_DONE;
}

static int lin_raw_init(struct sock *sk)
{
	struct lin_raw_sock *ro = lin_raw_sk(sk);

	ro->bound		= 0;
	ro->is_master		= 0;
	ro->ifindex		= 0;
	ro->dev			= NULL;

	/* set default filter to single entry dfilter */
	ro->dfilter.lin_id	= 0;
	ro->dfilter.id_mask	= 0;
	ro->dfilter.flags	= 0;
	ro->dfilter.flags_mask	= 0;
	ro->filter		= &ro->dfilter;
	ro->count		= 1;

	/* set default loopback behaviour */
	ro->lin.loopback	= 1;
	ro->lin.recv_own_msgs	= 0;
	ro->join_filters	= 0;
	ro->wakeup_filter	= 0;
	ro->sleep_filter	= 0;
	ro->err_mask		= 0;

	/* alloc_percpu provides zero'ed memory */
	ro->uniq = alloc_percpu(struct lin_uniqframe);
	if (unlikely(!ro->uniq))
		return -ENOMEM;

	/* set notifier */
	spin_lock(&lin_raw_notifier_lock);
	list_add_tail(&ro->notifier, &lin_raw_notifier_list);
	spin_unlock(&lin_raw_notifier_lock);

	return 0;
}

static int lin_raw_release(struct socket *sock)
{
	struct sock *sk = sock->sk;
	struct lin_raw_sock *ro;
	struct net *net;

	if (!sk)
		return 0;

	ro = lin_raw_sk(sk);
	net = sock_net(sk);

	/* rtnl first. Teardown calls driver ops, so it must fully serialise
	 * with the notifiers and unregister/ndo_stop().
	 */
	rtnl_lock();

	spin_lock(&lin_raw_notifier_lock);
	while (lin_raw_busy_notifier == ro) {
		spin_unlock(&lin_raw_notifier_lock);
		schedule_timeout_uninterruptible(1);
		spin_lock(&lin_raw_notifier_lock);
	}
	list_del(&ro->notifier);
	spin_unlock(&lin_raw_notifier_lock);

	lock_sock(sk);

	/* remove current filters & unregister */
	if (ro->bound) {
		if (ro->dev) {
			lin_raw_drop_claims(ro, ro->dev);
			lin_raw_disable_allfilters(dev_net(ro->dev),
						   ro->dev, sk);
			netdev_put(ro->dev, &ro->dev_tracker);
		} else {
			lin_raw_disable_allfilters(net, NULL, sk);
		}
	}

	/* drop rtnl before synchronize_rcu below */
	rtnl_unlock();

	if (ro->count > 1)
		kfree(ro->filter);

	ro->ifindex	= 0;
	ro->bound	= 0;
	ro->dev		= NULL;
	ro->count	= 0;

	/* The rx softirq (lin_rcv_filter()'s RCU list walk) may have fetched
	 * a receiver before its hlist_del_rcu() and still be inside
	 * lin_raw_rcv() touching ro->uniq even if the notifier already
	 * unbound us. Wait for those readers before free_percpu().
	 */
	synchronize_rcu();
	free_percpu(ro->uniq);

	sock_orphan(sk);
	sock->sk = NULL;

	release_sock(sk);

	sock_prot_inuse_add(net, sk->sk_prot, -1);
	sock_put(sk);

	return 0;
}

static int lin_raw_bind(struct socket *sock, struct sockaddr_unsized *uaddr,
			int len)
{
	struct sockaddr_lin *addr = (struct sockaddr_lin *)uaddr;
	struct sock *sk = sock->sk;
	struct lin_raw_sock *ro = lin_raw_sk(sk);
	struct net_device *dev = NULL;
	int ifindex;
	int err = 0;
	int notify_enetdown = 0;

	if (len < LIN_RAW_MIN_NAMELEN)
		return -EINVAL;
	if (addr->lin_family != AF_LIN)
		return -EINVAL;

	rtnl_lock();
	lock_sock(sk);

	if (ro->bound && addr->lin_ifindex == ro->ifindex)
		goto out;

	if (addr->lin_ifindex) {
		dev = dev_get_by_index(sock_net(sk), addr->lin_ifindex);
		if (!dev) {
			err = -ENODEV;
			goto out;
		}
		if (dev->type != ARPHRD_LIN) {
			err = -ENODEV;
			goto out_put_dev;
		}
		if (!(dev->flags & IFF_UP))
			notify_enetdown = 1;

		ifindex = dev->ifindex;

		err = lin_raw_enable_allfilters(sock_net(sk), dev, sk);
		if (err)
			goto out_put_dev;

	} else {
		ifindex = 0;

		err = lin_raw_enable_allfilters(sock_net(sk), NULL, sk);
	}

	if (!err) {
		if (ro->bound) {
			/* drop old filters and claims */
			if (ro->dev) {
				lin_raw_drop_claims(ro, ro->dev);
				lin_raw_disable_allfilters(dev_net(ro->dev),
							   ro->dev, sk);
				netdev_put(ro->dev, &ro->dev_tracker);
			} else {
				lin_raw_disable_allfilters(sock_net(sk),
							   NULL, sk);
			}
		}
		ro->ifindex = ifindex;
		ro->bound = 1;
		ro->dev = dev;
		if (ro->dev)
			netdev_hold(ro->dev, &ro->dev_tracker, GFP_KERNEL);
	}

out_put_dev:
	/* remove potential reference from dev_get_by_index() */
	dev_put(dev);
out:
	release_sock(sk);
	rtnl_unlock();

	if (notify_enetdown) {
		sk->sk_err = ENETDOWN;
		if (!sock_flag(sk, SOCK_DEAD))
			sk_error_report(sk);
	}

	return err;
}

static int lin_raw_getname(struct socket *sock, struct sockaddr *uaddr,
			   int peer)
{
	struct sockaddr_lin *addr = (struct sockaddr_lin *)uaddr;
	struct sock *sk = sock->sk;
	struct lin_raw_sock *ro = lin_raw_sk(sk);

	if (peer)
		return -EOPNOTSUPP;

	memset(addr, 0, LIN_RAW_MIN_NAMELEN);
	addr->lin_family = AF_LIN;
	addr->lin_ifindex = ro->ifindex;

	return LIN_RAW_MIN_NAMELEN;
}

static int lin_raw_set_filter(struct sock *sk, sockptr_t optval,
			      unsigned int optlen)
{
	struct lin_raw_sock *ro = lin_raw_sk(sk);
	struct lin_filter *filter = NULL;	/* dyn. alloc'ed filters */
	struct lin_filter sfilter;		/* single filter */
	struct net_device *dev = NULL;
	const struct lin_filter *f;
	int count = 0;
	int err = 0;

	if (optlen % sizeof(struct lin_filter) != 0)
		return -EINVAL;

	if (optlen > LIN_RAW_FILTER_MAX * sizeof(struct lin_filter))
		return -EINVAL;

	count = optlen / sizeof(struct lin_filter);

	if (count > 1) {
		/* filter does not fit into dfilter => alloc space */
		filter = memdup_sockptr(optval, optlen);
		if (IS_ERR(filter))
			return PTR_ERR(filter);
	} else if (count == 1) {
		if (copy_from_sockptr(&sfilter, optval, sizeof(sfilter)))
			return -EFAULT;
	}

	/* validate filters */
	f = (count > 1) ? filter : &sfilter;

	for (int i = 0; i < count; i++) {
		if ((f[i].lin_id | f[i].id_mask) & ~LIN_ID_MASK) {
			if (count > 1)
				kfree(filter);
			return -EINVAL;
		}
		if (f[i].flags & ~(LIN_F_CHK_ENH | LIN_FILT_INV)) {
			if (count > 1)
				kfree(filter);
			return -EINVAL;
		}
		if (f[i].flags_mask & ~LIN_F_CHK_ENH) {
			if (count > 1)
				kfree(filter);
			return -EINVAL;
		}
		if (memchr_inv(f[i].__res, 0, sizeof(f[i].__res))) {
			if (count > 1)
				kfree(filter);
			return -EINVAL;
		}

		/* reject zeroed inverted filter */
		if ((f[i].flags & LIN_FILT_INV) &&
		    f[i].id_mask == 0 && f[i].flags_mask == 0) {
			if (count > 1)
				kfree(filter);
			return -EINVAL;
		}
	}

	lock_sock(sk);

	dev = ro->dev;
	if (ro->bound && dev) {
		if (dev->reg_state != NETREG_REGISTERED) {
			if (count > 1)
				kfree(filter);
			err = -ENODEV;
			goto out_unlock;
		}
	}

	if (ro->bound) {
		/* (try to) register the new filters */
		if (count > 1)
			err = lin_raw_enable_filters(sock_net(sk), dev, sk,
						     filter, count);
		else if (count == 1)
			err = lin_raw_enable_filters(sock_net(sk), dev, sk,
						     &sfilter, 1);

		if (err) {
			if (count > 1)
				kfree(filter);
			goto out_unlock;
		}

		/* remove old filter registrations */
		lin_raw_disable_filters(sock_net(sk), dev, sk,
					ro->filter, ro->count);
	}

	/* remove old filter space */
	if (ro->count > 1)
		kfree(ro->filter);

	/* link new filters to the socket */
	if (count == 1) {
		/* copy filter data for single filter */
		ro->dfilter = sfilter;
		filter = &ro->dfilter;
	}
	ro->filter = filter;
	ro->count = count;

out_unlock:
	release_sock(sk);
	return err;
}

static int lin_raw_set_err_filter(struct sock *sk, sockptr_t optval,
				  unsigned int optlen)
{
	struct lin_raw_sock *ro = lin_raw_sk(sk);
	__u32 err_mask;
	struct net_device *dev;
	int err = 0;

	if (optlen != sizeof(err_mask))
		return -EINVAL;
	if (copy_from_sockptr(&err_mask, optval, sizeof(err_mask)))
		return -EFAULT;

	lock_sock(sk);

	dev = ro->dev;
	if (ro->bound && dev) {
		if (dev->reg_state != NETREG_REGISTERED) {
			err = -ENODEV;
			goto out;
		}
	}

	/* remove current error mask */
	if (ro->bound) {
		/* (try to) register the new err_mask */
		err = lin_raw_enable_errfilter(sock_net(sk), dev, sk, err_mask);

		if (err)
			goto out;

		/* remove old err_mask registration */
		lin_raw_disable_errfilter(sock_net(sk), dev, sk, ro->err_mask);
	}

	/* link new err_mask to the socket */
	ro->err_mask = err_mask;

out:
	release_sock(sk);
	return err;
}

static int lin_raw_set_flag(struct sock *sk, int optname, sockptr_t optval,
			    unsigned int optlen)
{
	struct lin_raw_sock *ro = lin_raw_sk(sk);
	int flag;

	if (optlen != sizeof(flag))
		return -EINVAL;
	if (copy_from_sockptr(&flag, optval, sizeof(flag)))
		return -EFAULT;

	lock_sock(sk);

	switch (optname) {
	case LIN_RAW_LOOPBACK:
		ro->lin.loopback = !!flag;
		break;
	case LIN_RAW_RECV_OWN_MSGS:
		ro->lin.recv_own_msgs = !!flag;
		break;
	case LIN_RAW_JOIN_FILTERS:
		ro->join_filters = !!flag;
		break;
	default:
		break;
	}

	release_sock(sk);
	return 0;
}

/* LIN_RAW_MASTER: claim or release master role on the bound interface. */
static int lin_raw_set_master(struct sock *sk, sockptr_t optval,
			      unsigned int optlen)
{
	struct lin_raw_sock *ro = lin_raw_sk(sk);
	struct lin_dev *ld;
	int flag, err = 0;

	if (optlen != sizeof(flag))
		return -EINVAL;
	if (copy_from_sockptr(&flag, optval, sizeof(flag)))
		return -EFAULT;

	lock_sock(sk);

	if (!ro->bound || !ro->dev) {
		err = -EOPNOTSUPP;
		goto out;
	}
	if (ro->dev->reg_state != NETREG_REGISTERED) {
		err = -ENODEV;
		goto out;
	}

	ld = lin_get_ml_priv(ro->dev);
	if (!ld) {
		err = -ENODEV;
		goto out;
	}

	/* reject if dev is going down */
	mutex_lock(&ld->policy_lock);
	if (!(ro->dev->flags & IFF_UP) || ld->going_down) {
		mutex_unlock(&ld->policy_lock);
		err = -ENETDOWN;
		goto out;
	}

	/* make or release master claim */
	if (flag) {
		if (!ro->is_master) {
			err = lin_master_claim(ro->dev, sk);
			if (!err)
				ro->is_master = 1;
		}
	} else if (ro->is_master) {
		lin_master_release(ro->dev, sk);
		ro->is_master = 0;
	}
	mutex_unlock(&ld->policy_lock);

out:
	release_sock(sk);
	return err;
}

/* publisher registration helpers */
static int lin_raw_do_publish(struct sock *sk, u8 lin_id, const u8 *data,
			      u8 len, bool enh)
{
	struct lin_raw_sock *ro = lin_raw_sk(sk);

	if (!ro->bound || !ro->dev)
		return -EOPNOTSUPP;
	if (ro->dev->reg_state != NETREG_REGISTERED)
		return -ENODEV;

	return lin_publisher_set(ro->dev, sk, lin_id, data, len, enh);
}

static int lin_raw_do_unpublish(struct sock *sk, u8 lin_id)
{
	struct lin_raw_sock *ro = lin_raw_sk(sk);

	if (!ro->bound || !ro->dev)
		return -EOPNOTSUPP;
	if (lin_id > LIN_ID_MASK)
		return -EINVAL;

	return lin_publisher_clear(ro->dev, sk, lin_id);
}

/* LIN_RAW_PUBLISH: register / update a publisher entry. */

static int lin_raw_set_publish(struct sock *sk, sockptr_t optval,
			       unsigned int optlen)
{
	struct lin_raw_sock *ro = lin_raw_sk(sk);
	struct lin_publish pub;
	struct lin_dev *ld;
	int err;

	if (optlen != sizeof(pub))
		return -EINVAL;
	if (copy_from_sockptr(&pub, optval, sizeof(pub)))
		return -EFAULT;

	if (pub.lin_id > LIN_ID_MASK)
		return -EINVAL;
	if (memchr_inv(pub.__res, 0, sizeof(pub.__res)))
		return -EINVAL;
	if (pub.flags & ~LIN_F_CHK_ENH)
		return -EINVAL;
	if (!pub.len || pub.len > LIN_MAX_DLEN)
		return -EINVAL;

	lock_sock(sk);

	if (!ro->bound || !ro->dev) {
		err = -EOPNOTSUPP;
		goto out;
	}
	if (ro->dev->reg_state != NETREG_REGISTERED) {
		err = -ENODEV;
		goto out;
	}
	ld = lin_get_ml_priv(ro->dev);
	if (!ld) {
		err = -ENODEV;
		goto out;
	}

	/* reject if dev is going down */
	mutex_lock(&ld->policy_lock);
	if (!(ro->dev->flags & IFF_UP) || ld->going_down) {
		mutex_unlock(&ld->policy_lock);
		err = -ENETDOWN;
		goto out;
	}

	err = lin_raw_do_publish(sk, pub.lin_id, pub.data, pub.len,
				 !!(pub.flags & LIN_F_CHK_ENH));
	mutex_unlock(&ld->policy_lock);

out:
	release_sock(sk);
	return err;
}

/* LIN_RAW_UNPUBLISH: release a publisher entry by LIN ID. */

static int lin_raw_set_unpublish(struct sock *sk, sockptr_t optval,
				 unsigned int optlen)
{
	struct lin_raw_sock *ro = lin_raw_sk(sk);
	struct lin_dev *ld;
	int id, err;

	if (optlen != sizeof(id))
		return -EINVAL;
	if (copy_from_sockptr(&id, optval, sizeof(id)))
		return -EFAULT;

	if (id < 0 || id > LIN_ID_MASK)
		return -EINVAL;

	lock_sock(sk);

	if (!ro->bound || !ro->dev) {
		err = -EOPNOTSUPP;
		goto out;
	}
	if (ro->dev->reg_state != NETREG_REGISTERED) {
		err = -ENODEV;
		goto out;
	}
	ld = lin_get_ml_priv(ro->dev);
	if (!ld) {
		err = -ENODEV;
		goto out;
	}

	/* reject if dev is going down */
	mutex_lock(&ld->policy_lock);
	if (!(ro->dev->flags & IFF_UP) || ld->going_down) {
		mutex_unlock(&ld->policy_lock);
		err = -ENETDOWN;
		goto out;
	}

	err = lin_raw_do_unpublish(sk, (u8)id);
	mutex_unlock(&ld->policy_lock);

out:
	release_sock(sk);
	return err;
}

/* LIN_RAW_SCHEDULE_LOAD: upload or update a schedule */
static int lin_raw_set_schedule_load(struct sock *sk, sockptr_t optval,
				     unsigned int optlen)
{
	struct lin_raw_sock *ro = lin_raw_sk(sk);
	struct lin_schedule *schedule;
	struct lin_dev *ld;
	size_t max_bytes;
	int err;

	if (optlen < sizeof(*schedule))
		return -EINVAL;
	max_bytes = sizeof(*schedule) +
		    (size_t)LIN_SCHEDULE_SLOTS_MAX *
		    sizeof(struct lin_schedule_slot);
	if (optlen > max_bytes)
		return -EINVAL;

	schedule = memdup_sockptr(optval, optlen);
	if (IS_ERR(schedule))
		return PTR_ERR(schedule);

	lock_sock(sk);

	if (!ro->bound || !ro->dev) {
		err = -EOPNOTSUPP;
		goto out;
	}

	if (ro->dev->reg_state != NETREG_REGISTERED) {
		err = -ENODEV;
		goto out;
	}
	ld = lin_get_ml_priv(ro->dev);
	if (!ld) {
		err = -ENODEV;
		goto out;
	}

	/* reject if dev is going down */
	mutex_lock(&ld->policy_lock);
	if (!(ro->dev->flags & IFF_UP) || ld->going_down) {
		mutex_unlock(&ld->policy_lock);
		err = -ENETDOWN;
		goto out;
	}

	err = lin_schedule_load(ro->dev, sk, schedule, optlen);
	mutex_unlock(&ld->policy_lock);

out:
	release_sock(sk);
	kfree(schedule);
	return err;
}

/* LIN_RAW_SCHEDULE_DELETE: remove a loaded schedule */
static int lin_raw_set_schedule_delete(struct sock *sk, sockptr_t optval,
				       unsigned int optlen)
{
	struct lin_raw_sock *ro = lin_raw_sk(sk);
	struct lin_dev *ld;
	int sched_id, err;

	if (optlen != sizeof(sched_id))
		return -EINVAL;
	if (copy_from_sockptr(&sched_id, optval, sizeof(sched_id)))
		return -EFAULT;
	if (sched_id < 0 || sched_id >= LIN_SCHEDULES_MAX)
		return -EINVAL;

	lock_sock(sk);

	if (!ro->bound || !ro->dev) {
		err = -EOPNOTSUPP;
		goto out;
	}

	if (ro->dev->reg_state != NETREG_REGISTERED) {
		err = -ENODEV;
		goto out;
	}
	ld = lin_get_ml_priv(ro->dev);
	if (!ld) {
		err = -ENODEV;
		goto out;
	}

	/* reject if dev is going down */
	mutex_lock(&ld->policy_lock);
	if (!(ro->dev->flags & IFF_UP) || ld->going_down) {
		mutex_unlock(&ld->policy_lock);
		err = -ENETDOWN;
		goto out;
	}

	err = lin_schedule_delete(ro->dev, sk, (u8)sched_id);
	mutex_unlock(&ld->policy_lock);

out:
	release_sock(sk);
	return err;
}

/* LIN_RAW_SCHEDULE_ACTIVATE: start running a loaded schedule. */
static int lin_raw_set_schedule_activate(struct sock *sk, sockptr_t optval,
					 unsigned int optlen)
{
	struct lin_raw_sock *ro = lin_raw_sk(sk);
	struct lin_dev *ld;
	int sched_id, err;

	if (optlen != sizeof(sched_id))
		return -EINVAL;
	if (copy_from_sockptr(&sched_id, optval, sizeof(sched_id)))
		return -EFAULT;
	if (sched_id < 0 || sched_id >= LIN_SCHEDULES_MAX)
		return -EINVAL;

	lock_sock(sk);

	if (!ro->bound || !ro->dev) {
		err = -EOPNOTSUPP;
		goto out;
	}
	/* only the master may run a schedule */
	if (!ro->is_master) {
		err = -EPERM;
		goto out;
	}
	if (ro->dev->reg_state != NETREG_REGISTERED) {
		err = -ENODEV;
		goto out;
	}
	ld = lin_get_ml_priv(ro->dev);
	if (!ld) {
		err = -ENODEV;
		goto out;
	}

	/* reject if dev is going down */
	mutex_lock(&ld->policy_lock);
	if (!(ro->dev->flags & IFF_UP) || ld->going_down) {
		mutex_unlock(&ld->policy_lock);
		err = -ENETDOWN;
		goto out;
	}

	err = lin_schedule_activate(ro->dev, sk, (u8)sched_id);
	mutex_unlock(&ld->policy_lock);

out:
	release_sock(sk);
	return err;
}

/* LIN_RAW_SCHEDULE_STOP: stop the currently active schedule. */
static int lin_raw_set_schedule_stop(struct sock *sk, sockptr_t optval,
				     unsigned int optlen)
{
	struct lin_raw_sock *ro = lin_raw_sk(sk);
	struct lin_dev *ld;
	int err;

	/* no arg on this sockopt */
	(void)optval;
	if (optlen != 0)
		return -EINVAL;

	lock_sock(sk);

	if (!ro->bound || !ro->dev) {
		err = -EOPNOTSUPP;
		goto out;
	}
	if (!ro->is_master) {
		err = -EPERM;
		goto out;
	}
	if (ro->dev->reg_state != NETREG_REGISTERED) {
		err = -ENODEV;
		goto out;
	}
	ld = lin_get_ml_priv(ro->dev);
	if (!ld) {
		err = -ENODEV;
		goto out;
	}

	/* reject if dev is going down */
	mutex_lock(&ld->policy_lock);
	if (!(ro->dev->flags & IFF_UP) || ld->going_down) {
		mutex_unlock(&ld->policy_lock);
		err = -ENETDOWN;
		goto out;
	}

	err = lin_schedule_stop(ro->dev, sk);
	mutex_unlock(&ld->policy_lock);

out:
	release_sock(sk);
	return err;
}

/* LIN_RAW_WAKEUP: drive a bus wakeup pulse */
static int lin_raw_set_wakeup(struct sock *sk, sockptr_t optval,
			      unsigned int optlen)
{
	struct lin_raw_sock *ro = lin_raw_sk(sk);
	struct lin_dev *ld;
	int err;

	/* no arg on this sockopt */
	(void)optval;
	if (optlen != 0)
		return -EINVAL;

	lock_sock(sk);

	if (!ro->bound || !ro->dev) {
		err = -EOPNOTSUPP;
		goto out;
	}
	if (ro->dev->reg_state != NETREG_REGISTERED) {
		err = -ENODEV;
		goto out;
	}
	ld = lin_get_ml_priv(ro->dev);
	if (!ld) {
		err = -ENODEV;
		goto out;
	}

	/* reject if dev is going down */
	mutex_lock(&ld->policy_lock);
	if (!(ro->dev->flags & IFF_UP) || ld->going_down) {
		mutex_unlock(&ld->policy_lock);
		err = -ENETDOWN;
		goto out;
	}

	err = lin_wakeup_send(ro->dev);
	mutex_unlock(&ld->policy_lock);

out:
	release_sock(sk);
	return err;
}

/* LIN_RAW_WAKEUP_FILTER: subscribe / unsubscribe to wakeup events. */
static int lin_raw_set_wakeup_filter(struct sock *sk, sockptr_t optval,
				     unsigned int optlen)
{
	struct lin_raw_sock *ro = lin_raw_sk(sk);
	struct net_device *dev;
	int flag, err = 0;
	bool on;

	if (optlen != sizeof(flag))
		return -EINVAL;
	if (copy_from_sockptr(&flag, optval, sizeof(flag)))
		return -EFAULT;
	on = !!flag;

	lock_sock(sk);

	dev = ro->dev;

	if (ro->bound && dev && dev->reg_state != NETREG_REGISTERED) {
		err = -ENODEV;
		goto out;
	}
	if (on == !!ro->wakeup_filter)
		goto out;

	if (ro->bound) {
		if (on) {
			err = lin_raw_enable_wakeupfilter(sock_net(sk), dev,
							  sk, true);
			if (err)
				goto out;
		} else {
			lin_raw_disable_wakeupfilter(sock_net(sk), dev, sk,
						     true);
		}
	}
	ro->wakeup_filter = on;

out:
	release_sock(sk);
	return err;
}

/* LIN_RAW_SLEEP_FILTER: subscribe / unsubscribe to sleep events. */
static int lin_raw_set_sleep_filter(struct sock *sk, sockptr_t optval,
				    unsigned int optlen)
{
	struct lin_raw_sock *ro = lin_raw_sk(sk);
	struct net_device *dev;
	int flag, err = 0;
	bool on;

	if (optlen != sizeof(flag))
		return -EINVAL;
	if (copy_from_sockptr(&flag, optval, sizeof(flag)))
		return -EFAULT;
	on = !!flag;

	lock_sock(sk);

	dev = ro->dev;

	if (ro->bound && dev && dev->reg_state != NETREG_REGISTERED) {
		err = -ENODEV;
		goto out;
	}
	if (on == !!ro->sleep_filter)
		goto out;	/* idempotent */

	if (ro->bound) {
		if (on) {
			err = lin_raw_enable_sleepfilter(sock_net(sk), dev,
							 sk, true);
			if (err)
				goto out;
		} else {
			lin_raw_disable_sleepfilter(sock_net(sk), dev, sk,
						    true);
		}
	}
	ro->sleep_filter = on;

out:
	release_sock(sk);
	return err;
}

/* LIN_RAW_SLEEP: send the LIN sleep command frame */
static int lin_raw_set_sleep(struct sock *sk, sockptr_t optval,
			     unsigned int optlen)
{
	static const u8 sleep_payload[LIN_MAX_DLEN] = {
		0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
	};
	struct lin_raw_sock *ro = lin_raw_sk(sk);
	struct lin_dev *ld;
	int err;

	/* no arg on this sockopt */
	(void)optval;
	if (optlen != 0)
		return -EINVAL;

	lock_sock(sk);

	if (!ro->bound || !ro->dev) {
		err = -EOPNOTSUPP;
		goto out;
	}
	/* master only, slave cannot send sleep command */
	if (!ro->is_master) {
		err = -EPERM;
		goto out;
	}
	if (ro->dev->reg_state != NETREG_REGISTERED) {
		err = -ENODEV;
		goto out;
	}
	ld = lin_get_ml_priv(ro->dev);
	if (!ld) {
		err = -ENODEV;
		goto out;
	}

	/* sleep is gated on LIN_CAP_WAKEUP */
	if (!(ld->caps & LIN_CAP_WAKEUP)) {
		err = -EOPNOTSUPP;
		goto out;
	}

	/* reject if dev is going down */
	mutex_lock(&ld->policy_lock);
	if (!(ro->dev->flags & IFF_UP) || ld->going_down) {
		mutex_unlock(&ld->policy_lock);
		err = -ENETDOWN;
		goto out;
	}
	/* classic checksum per LIN spec for the sleep command. */
	err = lin_header_send(ro->dev, sk, LIN_ID_DIAG_MASTER_REQ,
			      sleep_payload, LIN_MAX_DLEN, false);
	mutex_unlock(&ld->policy_lock);

out:
	release_sock(sk);
	return err;
}

static int lin_raw_setsockopt(struct socket *sock, int level, int optname,
			      sockptr_t optval, unsigned int optlen)
{
	struct sock *sk = sock->sk;

	if (level != SOL_LIN_RAW)
		return -EINVAL;

	switch (optname) {
	case LIN_RAW_FILTER:
		return lin_raw_set_filter(sk, optval, optlen);
	case LIN_RAW_ERR_FILTER:
		return lin_raw_set_err_filter(sk, optval, optlen);
	case LIN_RAW_LOOPBACK:
	case LIN_RAW_RECV_OWN_MSGS:
	case LIN_RAW_JOIN_FILTERS:
		return lin_raw_set_flag(sk, optname, optval, optlen);
	case LIN_RAW_MASTER:
		return lin_raw_set_master(sk, optval, optlen);
	case LIN_RAW_PUBLISH:
		return lin_raw_set_publish(sk, optval, optlen);
	case LIN_RAW_UNPUBLISH:
		return lin_raw_set_unpublish(sk, optval, optlen);
	case LIN_RAW_SCHEDULE_LOAD:
		return lin_raw_set_schedule_load(sk, optval, optlen);
	case LIN_RAW_SCHEDULE_DELETE:
		return lin_raw_set_schedule_delete(sk, optval, optlen);
	case LIN_RAW_SCHEDULE_ACTIVATE:
		return lin_raw_set_schedule_activate(sk, optval, optlen);
	case LIN_RAW_SCHEDULE_STOP:
		return lin_raw_set_schedule_stop(sk, optval, optlen);
	case LIN_RAW_WAKEUP:
		return lin_raw_set_wakeup(sk, optval, optlen);
	case LIN_RAW_WAKEUP_FILTER:
		return lin_raw_set_wakeup_filter(sk, optval, optlen);
	case LIN_RAW_SLEEP:
		return lin_raw_set_sleep(sk, optval, optlen);
	case LIN_RAW_SLEEP_FILTER:
		return lin_raw_set_sleep_filter(sk, optval, optlen);
	default:
		return -ENOPROTOOPT;
	}
}

static int lin_raw_getsockopt(struct socket *sock, int level, int optname,
			      char __user *optval, int __user *optlen)
{
	struct sock *sk = sock->sk;
	struct lin_raw_sock *ro = lin_raw_sk(sk);
	int len, val, err = 0;
	void *data = NULL;

	if (level != SOL_LIN_RAW)
		return -EINVAL;

	if (get_user(len, optlen))
		return -EFAULT;
	if (len < 0)
		return -EINVAL;

	switch (optname) {
	case LIN_RAW_FILTER:
		lock_sock(sk);
		if (ro->count > 0) {
			int fsize = ro->count * sizeof(struct lin_filter);

			/* user space buffer to small for filter list? */
			if (len < fsize) {
				/* return -ERANGE and needed space in optlen */
				err = -ERANGE;
				release_sock(sk);
				if (put_user(fsize, optlen))
					err = -EFAULT;
				return err;
			}
			len = fsize;
			if (copy_to_user(optval, ro->filter, len))
				err = -EFAULT;
		} else {
			len = 0;
		}
		release_sock(sk);

		if (!err)
			err = put_user(len, optlen);
		return err;

	case LIN_RAW_ERR_FILTER:
		if (len < sizeof(__u32))
			return -EINVAL;
		len = sizeof(__u32);
		data = &ro->err_mask;
		break;

	case LIN_RAW_LOOPBACK:
		if (len < sizeof(int))
			return -EINVAL;
		len = sizeof(int);
		val = ro->lin.loopback;
		data = &val;
		break;

	case LIN_RAW_RECV_OWN_MSGS:
		if (len < sizeof(int))
			return -EINVAL;
		len = sizeof(int);
		val = ro->lin.recv_own_msgs;
		data = &val;
		break;

	case LIN_RAW_JOIN_FILTERS:
		if (len < sizeof(int))
			return -EINVAL;
		len = sizeof(int);
		val = ro->join_filters;
		data = &val;
		break;

	case LIN_RAW_SCHEDULE_ACTIVATE: {
		struct lin_dev *ld;
		int active;

		if (len < sizeof(int))
			return -EINVAL;

		lock_sock(sk);
		if (!ro->bound || !ro->dev) {
			release_sock(sk);
			return -EOPNOTSUPP;
		}
		if (ro->dev->reg_state != NETREG_REGISTERED) {
			release_sock(sk);
			return -ENODEV;
		}
		ld = lin_get_ml_priv(ro->dev);
		if (!ld) {
			release_sock(sk);
			return -ENODEV;
		}
		mutex_lock(&ld->policy_lock);
		active = ld->active_schedule;
		mutex_unlock(&ld->policy_lock);
		release_sock(sk);

		len = sizeof(int);
		if (put_user(len, optlen))
			return -EFAULT;
		if (copy_to_user(optval, &active, len))
			return -EFAULT;
		return 0;
	}

	case LIN_RAW_WAKEUP_FILTER:
		if (len < sizeof(int))
			return -EINVAL;
		len = sizeof(int);
		val = ro->wakeup_filter;
		data = &val;
		break;

	case LIN_RAW_SLEEP_FILTER:
		if (len < sizeof(int))
			return -EINVAL;
		len = sizeof(int);
		val = ro->sleep_filter;
		data = &val;
		break;

	default:
		return -ENOPROTOOPT;
	}

	if (put_user(len, optlen))
		return -EFAULT;
	if (copy_to_user(optval, data, len))
		return -EFAULT;
	return 0;
}

/* sendmsg / write: upsert a publisher entry for frame.lin_id */

static int lin_raw_sendmsg(struct socket *sock, struct msghdr *msg,
			   size_t size)
{
	struct sock *sk = sock->sk;
	struct lin_raw_sock *ro = lin_raw_sk(sk);
	struct lin_dev *ld;
	struct lin_frame frame;
	int err;

	if (size != sizeof(frame))
		return -EINVAL;
	if (copy_from_iter(&frame, sizeof(frame), &msg->msg_iter) !=
	    sizeof(frame))
		return -EFAULT;

	/* validate LIN frame */
	if (frame.__pad)
		return -EINVAL;
	if (memchr_inv(frame.__res, 0, sizeof(frame.__res)))
		return -EINVAL;
	if (frame.flags & LIN_F_ERR)
		return -EINVAL;
	if (frame.flags & ~LIN_F_CHK_ENH)
		return -EINVAL;
	if (frame.lin_id > LIN_ID_MASK)
		return -EINVAL;
	if (!frame.len || frame.len > LIN_MAX_DLEN)
		return -EINVAL;

	lock_sock(sk);

	if (!ro->bound || !ro->dev) {
		err = -EOPNOTSUPP;
		goto out;
	}
	if (ro->dev->reg_state != NETREG_REGISTERED) {
		err = -ENODEV;
		goto out;
	}

	if (msg->msg_name) {
		struct sockaddr_lin *addr = (struct sockaddr_lin *)msg->msg_name;

		if (msg->msg_namelen < LIN_RAW_MIN_NAMELEN) {
			err = -EINVAL;
			goto out;
		}
		if (addr->lin_family != AF_LIN) {
			err = -EINVAL;
			goto out;
		}
		if (addr->lin_ifindex != ro->ifindex) {
			err = -EINVAL;
			goto out;
		}
	}

	ld = lin_get_ml_priv(ro->dev);
	if (!ld) {
		err = -ENODEV;
		goto out;
	}

	/* reject if dev is going down */
	mutex_lock(&ld->policy_lock);
	if (!(ro->dev->flags & IFF_UP) || ld->going_down) {
		mutex_unlock(&ld->policy_lock);
		err = -ENETDOWN;
		goto out;
	}

	err = lin_raw_do_publish(sk, frame.lin_id, frame.data, frame.len,
				 !!(frame.flags & LIN_F_CHK_ENH));
	mutex_unlock(&ld->policy_lock);

out:
	release_sock(sk);

	return err ?: (int)size;
}

static int lin_raw_recvmsg(struct socket *sock, struct msghdr *msg,
			   size_t size, int flags)
{
	struct sock *sk = sock->sk;
	struct sk_buff *skb;
	int err = 0;

	if (flags & MSG_ERRQUEUE)
		return sock_recv_errqueue(sk, msg, size,
					  SOL_LIN_RAW, SCM_LIN_RAW_ERRQUEUE);

	skb = skb_recv_datagram(sk, flags, &err);
	if (!skb)
		return err;

	if (size < skb->len)
		msg->msg_flags |= MSG_TRUNC;
	else
		size = skb->len;

	err = memcpy_to_msg(msg, skb->data, size);
	if (err < 0) {
		skb_free_datagram(sk, skb);
		return err;
	}

	sock_recv_cmsgs(msg, sk, skb);

	if (msg->msg_name) {
		__sockaddr_check_size(LIN_RAW_MIN_NAMELEN);
		msg->msg_namelen = LIN_RAW_MIN_NAMELEN;
		memcpy(msg->msg_name, skb->cb, msg->msg_namelen);
	}

	skb_free_datagram(sk, skb);

	return size;
}

static int lin_raw_sock_no_ioctlcmd(struct socket *sock, unsigned int cmd,
				    unsigned long arg)
{
	/* no ioctls for socket layer -> hand it down to NIC layer */
	return -ENOIOCTLCMD;
}

static const struct proto_ops lin_raw_ops = {
	.family		= PF_LIN,
	.release	= lin_raw_release,
	.bind		= lin_raw_bind,
	.connect	= sock_no_connect,
	.socketpair	= sock_no_socketpair,
	.accept		= sock_no_accept,
	.getname	= lin_raw_getname,
	.poll		= datagram_poll,
	.ioctl		= lin_raw_sock_no_ioctlcmd,
	.gettstamp	= sock_gettstamp,
	.listen		= sock_no_listen,
	.shutdown	= sock_no_shutdown,
	.setsockopt	= lin_raw_setsockopt,
	.getsockopt	= lin_raw_getsockopt,
	.sendmsg	= lin_raw_sendmsg,
	.recvmsg	= lin_raw_recvmsg,
	.mmap		= sock_no_mmap,
};

static struct proto lin_raw_proto __read_mostly = {
	.name		= "LIN_RAW",
	.owner		= THIS_MODULE,
	.obj_size	= sizeof(struct lin_raw_sock),
	.init		= lin_raw_init,
};

static const struct lin_proto lin_raw_protocol = {
	.type			= SOCK_RAW,
	.protocol		= LIN_RAW,
	.ops			= &lin_raw_ops,
	.prot			= &lin_raw_proto,
};

static struct notifier_block lin_raw_notifier_block __read_mostly = {
	.notifier_call = lin_raw_notifier,
};

static __init int lin_raw_module_init(void)
{
	int err;

	pr_debug("lin: raw protocol\n");

	err = register_netdevice_notifier(&lin_raw_notifier_block);
	if (err)
		return err;

	err = lin_proto_register(&lin_raw_protocol);
	if (err) {
		pr_err("lin: registration of raw protocol failed\n");
		unregister_netdevice_notifier(&lin_raw_notifier_block);
	}

	return err;
}

static __exit void lin_raw_module_exit(void)
{
	lin_proto_unregister(&lin_raw_protocol);
	unregister_netdevice_notifier(&lin_raw_notifier_block);
}

module_init(lin_raw_module_init);
module_exit(lin_raw_module_exit);
