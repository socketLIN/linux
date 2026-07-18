// SPDX-License-Identifier: (GPL-2.0 OR BSD-3-Clause)
/*
 * af_lin.c - Protocol family LIN core module
 *            (used by different LIN protocol modules)
 *
 * Author: Kyle Bader <kyle.bader94@gmail.com>
 * Copyright (c) 2026 Kyle Bader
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
 *
 */

#include <linux/if_arp.h>
#include <linux/if_ether.h>
#include <linux/init.h>
#include <linux/kmod.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/net.h>
#include <linux/netdevice.h>
#include <linux/rcupdate.h>
#include <linux/skbuff.h>
#include <linux/slab.h>
#include <linux/socket.h>
#include <linux/stddef.h>
#include <linux/lin.h>
#include <linux/lin/core.h>
#include <linux/lin/dev.h>
#include <linux/lin/skb.h>
#include <net/net_namespace.h>
#include <net/netns/generic.h>
#include <net/sock.h>

MODULE_DESCRIPTION("Local Interconnect Network PF_LIN core");
MODULE_LICENSE("Dual BSD/GPL");
MODULE_AUTHOR("Kyle Bader <kyle.bader94@gmail.com>");

MODULE_ALIAS_NETPROTO(PF_LIN);

/* table of registered LIN protocols */
static const struct lin_proto __rcu *proto_tab[LIN_NPROTO] __read_mostly;
static DEFINE_MUTEX(proto_tab_lock);

static atomic_t lin_skbcounter = ATOMIC_INIT(0);

/* af_lin rx dispatcher structures */
struct lin_receiver {
	struct hlist_node	list;
	u8			lin_id;
	u8			id_mask;
	u8			flags;		/* LIN_F_* match bits */
	u8			flags_mask;
	u32			err_mask;	/* 0 => data-frame filter */
	void			(*func)(struct sk_buff *skb, void *data);
	void			*data;
	const char		*ident;
	struct sock		*sk;
	struct rcu_head		rcu;
};

/* af_lin pernet ns state */
struct lin_pernet {
	struct lin_dev_rcv_lists	rx_alldev_list;
	spinlock_t			rcvlists_lock;	/* list writers; readers RCU */
};

static unsigned int lin_pernet_id __read_mostly;
static struct kmem_cache *lin_rcv_cache __read_mostly;

static inline struct lin_pernet *lin_pernet(struct net *net)
{
	return net_generic(net, lin_pernet_id);
}

/* af_lin socket helpers */

void lin_sock_destruct(struct sock *sk)
{
	skb_queue_purge(&sk->sk_receive_queue);
	skb_queue_purge(&sk->sk_error_queue);
}
EXPORT_SYMBOL(lin_sock_destruct);

static const struct lin_proto *lin_get_proto(int protocol)
{
	const struct lin_proto *lp;

	rcu_read_lock();
	lp = rcu_dereference(proto_tab[protocol]);
	if (lp && !try_module_get(lp->prot->owner))
		lp = NULL;
	rcu_read_unlock();

	return lp;
}

static inline void lin_put_proto(const struct lin_proto *lp)
{
	module_put(lp->prot->owner);
}

static int lin_create(struct net *net, struct socket *sock, int protocol,
		      int kern)
{
	const struct lin_proto *lp;
	struct sock *sk;
	int err = 0;

	sock->state = SS_UNCONNECTED;

	if (protocol < 0 || protocol >= LIN_NPROTO)
		return -EINVAL;

	lp = lin_get_proto(protocol);

#ifdef CONFIG_MODULES
	if (!lp) {
		/* try to load the matching protocol module */
		err = request_module("lin-proto-%d", protocol);
		if (err)
			pr_err_ratelimited("lin: request_module (lin-proto-%d) failed.\n",
					   protocol);

		lp = lin_get_proto(protocol);
	}
#endif

	if (!lp)
		return -EPROTONOSUPPORT;

	if (lp->type != sock->type) {
		err = -EPROTOTYPE;
		goto errout;
	}

	sock->ops = lp->ops;

	sk = sk_alloc(net, PF_LIN, GFP_KERNEL, lp->prot, kern);
	if (!sk) {
		err = -ENOMEM;
		goto errout;
	}

	sock_init_data(sock, sk);
	sk->sk_destruct = lin_sock_destruct;

	if (sk->sk_prot->init)
		err = sk->sk_prot->init(sk);

	if (err) {
		sock_orphan(sk);
		sock_put(sk);
		sock->sk = NULL;
	} else {
		sock_prot_inuse_add(net, sk->sk_prot, 1);
	}

errout:
	lin_put_proto(lp);
	return err;
}

/* af_lin protocol registration */

/**
 * lin_proto_register - register a LIN transport protocol
 * @lp: pointer to LIN protocol registration structure
 *
 * Return:
 *  0 on success
 *  -EINVAL invalid (out of range) protocol number
 *  -EBUSY  protocol already in use
 *  any error from proto_register()
 */
int lin_proto_register(const struct lin_proto *lp)
{
	int proto = lp->protocol;
	int err;

	if (proto < 0 || proto >= LIN_NPROTO) {
		pr_err("lin: protocol number %d out of range\n", proto);
		return -EINVAL;
	}

	err = proto_register(lp->prot, 0);
	if (err)
		return err;

	mutex_lock(&proto_tab_lock);

	if (rcu_access_pointer(proto_tab[proto])) {
		pr_err("lin: protocol %d already registered\n", proto);
		err = -EBUSY;
	} else {
		RCU_INIT_POINTER(proto_tab[proto], lp);
	}

	mutex_unlock(&proto_tab_lock);

	if (err)
		proto_unregister(lp->prot);

	return err;
}
EXPORT_SYMBOL(lin_proto_register);

/**
 * lin_proto_unregister - unregister a previously registered LIN protocol
 * @lp: pointer to LIN protocol registration structure
 */
void lin_proto_unregister(const struct lin_proto *lp)
{
	int proto = lp->protocol;

	if (WARN_ON_ONCE(proto < 0 || proto >= LIN_NPROTO)) {
		pr_err("lin: protocol number %d out of range\n", proto);
		return;
	}

	mutex_lock(&proto_tab_lock);
	if (WARN_ON_ONCE(rcu_access_pointer(proto_tab[proto]) != lp)) {
		mutex_unlock(&proto_tab_lock);
		return;
	}
	RCU_INIT_POINTER(proto_tab[proto], NULL);
	mutex_unlock(&proto_tab_lock);

	synchronize_rcu();

	proto_unregister(lp->prot);
}
EXPORT_SYMBOL(lin_proto_unregister);

/* rx subscription list management */

static struct lin_dev_rcv_lists *lin_dev_rcv_lists_find(struct net *net,
							struct net_device *dev)
{
	if (dev)
		return &lin_get_ml_priv(dev)->rcv_lists;
	else
		return &lin_pernet(net)->rx_alldev_list;
}

/* Pick the rcv_list for a new receiver based on its filter shape. */
static struct hlist_head *lin_rcv_list_find(__u8 *lin_id, __u8 *id_mask,
					    __u8 *flags, __u8 flags_mask,
					    __u32 err_mask,
					    struct lin_dev_rcv_lists *dev_rcv_lists)
{
	bool inv = *flags & LIN_FILT_INV;

	/* strip the routing bit so match comparisons use only LIN_F_* */
	*flags &= ~LIN_FILT_INV;

	if (err_mask)
		return &dev_rcv_lists->err;

	if (inv)
		return &dev_rcv_lists->inv;

	/* normalize the ID to the masked bits so by_id lookups are stable */
	*lin_id &= *id_mask;

	/* Single-ID filters land in by_id[]; the dispatch walker there
	 * also checks flags_mask so flag-constrained single-ID filters
	 * behave correctly.
	 */
	if (*id_mask == LIN_ID_MASK)
		return &dev_rcv_lists->by_id[*lin_id & LIN_ID_MASK];

	/* Only filters that impose no constraint at all go in match_all,
	 * because the match_all walker performs unconditional delivery.
	 * Anything with a flags_mask constraint must land in the generic
	 * filter rcv_list so the walker checks flags.
	 */
	if (*id_mask == 0 && flags_mask == 0)
		return &dev_rcv_lists->match_all;

	return &dev_rcv_lists->filter;
}

int lin_rx_register(struct net *net, struct net_device *dev,
		    __u8 lin_id, __u8 id_mask, __u8 flags, __u8 flags_mask,
		    __u32 err_mask,
		    void (*func)(struct sk_buff *, void *),
		    void *data, const char *ident, struct sock *sk)
{
	struct lin_receiver *rcv;
	struct hlist_head *rcv_list;
	struct lin_dev_rcv_lists *dev_rcv_lists;
	struct lin_pernet *lp = lin_pernet(net);

	if (dev && (dev->type != ARPHRD_LIN || !lin_get_ml_priv(dev)))
		return -ENODEV;

	if (dev && !net_eq(net, dev_net(dev)))
		return -ENODEV;

	rcv = kmem_cache_alloc(lin_rcv_cache, GFP_KERNEL);
	if (!rcv)
		return -ENOMEM;

	spin_lock_bh(&lp->rcvlists_lock);

	dev_rcv_lists = lin_dev_rcv_lists_find(net, dev);
	rcv_list = lin_rcv_list_find(&lin_id, &id_mask, &flags, flags_mask,
				   err_mask, dev_rcv_lists);

	rcv->lin_id	= lin_id;
	rcv->id_mask	= id_mask;
	rcv->flags	= flags;
	rcv->flags_mask	= flags_mask;
	rcv->err_mask	= err_mask;
	rcv->func	= func;
	rcv->data	= data;
	rcv->ident	= ident;
	rcv->sk		= sk;

	hlist_add_head_rcu(&rcv->list, rcv_list);
	dev_rcv_lists->entries++;

	spin_unlock_bh(&lp->rcvlists_lock);
	return 0;
}
EXPORT_SYMBOL(lin_rx_register);

static void lin_rx_delete_receiver(struct rcu_head *rp)
{
	struct lin_receiver *rcv = container_of(rp, struct lin_receiver, rcu);
	struct sock *sk = rcv->sk;

	kmem_cache_free(lin_rcv_cache, rcv);
	if (sk)
		sock_put(sk);
}

void lin_rx_unregister(struct net *net, struct net_device *dev,
		       __u8 lin_id, __u8 id_mask, __u8 flags, __u8 flags_mask,
		       __u32 err_mask,
		       void (*func)(struct sk_buff *, void *),
		       void *data)
{
	struct lin_receiver *rcv = NULL;
	struct hlist_head *rcv_list;
	struct lin_pernet *lp = lin_pernet(net);
	struct lin_dev_rcv_lists *dev_rcv_lists;

	if (dev && (dev->type != ARPHRD_LIN || !lin_get_ml_priv(dev)))
		return;

	if (dev && !net_eq(net, dev_net(dev)))
		return;

	spin_lock_bh(&lp->rcvlists_lock);

	dev_rcv_lists = lin_dev_rcv_lists_find(net, dev);
	rcv_list = lin_rcv_list_find(&lin_id, &id_mask, &flags,
				     flags_mask, err_mask, dev_rcv_lists);

	hlist_for_each_entry_rcu(rcv, rcv_list, list,
				 lockdep_is_held(&lp->rcvlists_lock)) {
		if (rcv->lin_id == lin_id &&
		    rcv->id_mask == id_mask &&
		    rcv->flags == flags &&
		    rcv->flags_mask == flags_mask &&
		    rcv->err_mask == err_mask &&
		    rcv->func == func && rcv->data == data)
			break;
	}

	if (WARN_ONCE(!rcv, "lin: receive list entry not found for dev %s, id 0x%02x, mask 0x%02x\n",
		      LIN_DNAME(dev), lin_id, id_mask))
		goto out;

	hlist_del_rcu(&rcv->list);
	dev_rcv_lists->entries--;

out:
	spin_unlock_bh(&lp->rcvlists_lock);

	if (rcv) {
		if (rcv->sk)
			sock_hold(rcv->sk);
		call_rcu(&rcv->rcu, lin_rx_delete_receiver);
	}
}
EXPORT_SYMBOL(lin_rx_unregister);

int lin_rx_register_wakeup(struct net *net, struct net_device *dev,
			   void (*func)(struct sk_buff *, void *),
			   void *data, const char *ident, struct sock *sk)
{
	struct lin_receiver *rcv;
	struct lin_dev_rcv_lists *rcv_list;
	struct lin_pernet *lp = lin_pernet(net);

	if (dev && (dev->type != ARPHRD_LIN || !lin_get_ml_priv(dev)))
		return -ENODEV;

	if (dev && !net_eq(net, dev_net(dev)))
		return -ENODEV;

	rcv = kmem_cache_alloc(lin_rcv_cache, GFP_KERNEL);
	if (!rcv)
		return -ENOMEM;

	spin_lock_bh(&lp->rcvlists_lock);

	rcv_list = lin_dev_rcv_lists_find(net, dev);

	/* Wakeup subscriptions have no filter shape */
	rcv->lin_id	= 0;
	rcv->id_mask	= 0;
	rcv->flags	= 0;
	rcv->flags_mask	= 0;
	rcv->err_mask	= 0;
	rcv->func	= func;
	rcv->data	= data;
	rcv->ident	= ident;
	rcv->sk		= sk;

	hlist_add_head_rcu(&rcv->list, &rcv_list->wakeup);
	rcv_list->entries++;

	spin_unlock_bh(&lp->rcvlists_lock);

	return 0;
}
EXPORT_SYMBOL(lin_rx_register_wakeup);

void lin_rx_unregister_wakeup(struct net *net, struct net_device *dev,
			      void (*func)(struct sk_buff *, void *),
			      void *data)
{
	struct lin_receiver *rcv = NULL;
	struct lin_pernet *lp = lin_pernet(net);
	struct lin_dev_rcv_lists *dev_rcv_lists;

	if (dev && (dev->type != ARPHRD_LIN || !lin_get_ml_priv(dev)))
		return;

	if (dev && !net_eq(net, dev_net(dev)))
		return;

	spin_lock_bh(&lp->rcvlists_lock);

	dev_rcv_lists = lin_dev_rcv_lists_find(net, dev);

	hlist_for_each_entry_rcu(rcv, &dev_rcv_lists->wakeup, list,
				 lockdep_is_held(&lp->rcvlists_lock)) {
		if (rcv->func == func && rcv->data == data)
			break;
	}

	if (WARN_ONCE(!rcv, "lin: wakeup-list entry not found for dev %s\n",
		      LIN_DNAME(dev)))
		goto out;

	hlist_del_rcu(&rcv->list);
	dev_rcv_lists->entries--;

out:
	spin_unlock_bh(&lp->rcvlists_lock);

	if (rcv) {
		if (rcv->sk)
			sock_hold(rcv->sk);
		call_rcu(&rcv->rcu, lin_rx_delete_receiver);
	}
}
EXPORT_SYMBOL(lin_rx_unregister_wakeup);

int lin_rx_register_sleep(struct net *net, struct net_device *dev,
			  void (*func)(struct sk_buff *, void *),
			  void *data, const char *ident, struct sock *sk)
{
	struct lin_receiver *rcv;
	struct lin_dev_rcv_lists *dev_rcv_lists;
	struct lin_pernet *lp = lin_pernet(net);

	if (dev && (dev->type != ARPHRD_LIN || !lin_get_ml_priv(dev)))
		return -ENODEV;

	if (dev && !net_eq(net, dev_net(dev)))
		return -ENODEV;

	rcv = kmem_cache_alloc(lin_rcv_cache, GFP_KERNEL);
	if (!rcv)
		return -ENOMEM;

	spin_lock_bh(&lp->rcvlists_lock);

	dev_rcv_lists = lin_dev_rcv_lists_find(net, dev);

	/* Sleep subscriptions have no filter shape */
	rcv->lin_id	= 0;
	rcv->id_mask	= 0;
	rcv->flags	= 0;
	rcv->flags_mask	= 0;
	rcv->err_mask	= 0;
	rcv->func	= func;
	rcv->data	= data;
	rcv->ident	= ident;
	rcv->sk		= sk;

	hlist_add_head_rcu(&rcv->list, &dev_rcv_lists->sleep);
	dev_rcv_lists->entries++;

	spin_unlock_bh(&lp->rcvlists_lock);

	return 0;
}
EXPORT_SYMBOL(lin_rx_register_sleep);

void lin_rx_unregister_sleep(struct net *net, struct net_device *dev,
			     void (*func)(struct sk_buff *, void *),
			     void *data)
{
	struct lin_receiver *rcv = NULL;
	struct lin_pernet *lp = lin_pernet(net);
	struct lin_dev_rcv_lists *dev_rcv_lists;

	if (dev && (dev->type != ARPHRD_LIN || !lin_get_ml_priv(dev)))
		return;

	if (dev && !net_eq(net, dev_net(dev)))
		return;

	spin_lock_bh(&lp->rcvlists_lock);

	dev_rcv_lists = lin_dev_rcv_lists_find(net, dev);

	hlist_for_each_entry_rcu(rcv, &dev_rcv_lists->sleep, list,
				 lockdep_is_held(&lp->rcvlists_lock)) {
		if (rcv->func == func && rcv->data == data)
			break;
	}

	if (WARN_ONCE(!rcv, "lin: sleep-list entry not found for dev %s\n",
		      LIN_DNAME(dev)))
		goto out;

	hlist_del_rcu(&rcv->list);
	dev_rcv_lists->entries--;

out:
	spin_unlock_bh(&lp->rcvlists_lock);

	if (rcv) {
		if (rcv->sk)
			sock_hold(rcv->sk);
		call_rcu(&rcv->rcu, lin_rx_delete_receiver);
	}
}
EXPORT_SYMBOL(lin_rx_unregister_sleep);

/* rx dispatch */

static inline void lin_deliver(struct sk_buff *skb, struct lin_receiver *rcv)
{
	rcv->func(skb, rcv->data);
}

static void lin_rcv_filter(struct lin_dev_rcv_lists *dev_rcv_lists, struct sk_buff *skb)
{
	struct lin_receiver *rcv;
	const struct lin_frame *lf = (const struct lin_frame *)skb->data;

	if (dev_rcv_lists->entries == 0)
		return;

	/* Wakeup signals route exclusively to the wakeup list */
	if (lf->flags & (LIN_F_WAKEUP | LIN_F_WAKEUP_FAILED)) {
		hlist_for_each_entry_rcu(rcv, &dev_rcv_lists->wakeup, list)
			lin_deliver(skb, rcv);
		return;
	}

	/* Sleep notifications route exclusively to the sleep list */
	if (lf->flags & (LIN_F_SLEEP | LIN_F_SLEEP_TIMEOUT)) {
		hlist_for_each_entry_rcu(rcv, &dev_rcv_lists->sleep, list)
			lin_deliver(skb, rcv);
		return;
	}

	/* check for error message entries */
	if (lf->flags & LIN_F_ERR) {
		hlist_for_each_entry_rcu(rcv, &dev_rcv_lists->err, list) {
			if (lf->err_mask & rcv->err_mask)
				lin_deliver(skb, rcv);
		}
		return;
	}

	/* check for id/flag mask entries */
	hlist_for_each_entry_rcu(rcv, &dev_rcv_lists->by_id[lf->lin_id & LIN_ID_MASK],
				 list) {
		if ((lf->flags & rcv->flags_mask) ==
		    (rcv->flags & rcv->flags_mask))
			lin_deliver(skb, rcv);
	}

	/* unconditional delivery */
	hlist_for_each_entry_rcu(rcv, &dev_rcv_lists->match_all, list)
		lin_deliver(skb, rcv);

	/* mask filter */
	hlist_for_each_entry_rcu(rcv, &dev_rcv_lists->filter, list) {
		if ((lf->lin_id & rcv->id_mask) ==
		    (rcv->lin_id & rcv->id_mask) &&
		    (lf->flags & rcv->flags_mask) ==
		    (rcv->flags & rcv->flags_mask))
			lin_deliver(skb, rcv);
	}

	/* inverted mask filter */
	hlist_for_each_entry_rcu(rcv, &dev_rcv_lists->inv, list) {
		if ((lf->lin_id & rcv->id_mask) !=
		    (rcv->lin_id & rcv->id_mask) ||
		    (lf->flags & rcv->flags_mask) !=
		    (rcv->flags & rcv->flags_mask))
			lin_deliver(skb, rcv);
	}
}

static void lin_receive(struct sk_buff *skb, struct net_device *dev)
{
	struct lin_dev *ld = lin_get_ml_priv(dev);
	struct net *net = dev_net(dev);

	/* create non-zero unique skb identifier together with *skb */
	while (!lin_skb_prv(skb)->skbcnt)
		lin_skb_prv(skb)->skbcnt = atomic_inc_return(&lin_skbcounter);

	rcu_read_lock();
	lin_rcv_filter(&lin_pernet(net)->rx_alldev_list, skb);
	lin_rcv_filter(&ld->rcv_lists, skb);
	rcu_read_unlock();

	consume_skb(skb);
}

static int lin_rcv(struct sk_buff *skb, struct net_device *dev,
		   struct packet_type *pt, struct net_device *orig_dev)
{
	if (unlikely(dev->type != ARPHRD_LIN ||
		     !lin_get_ml_priv(dev) ||
		     !lin_skb_is_valid(skb))) {
		pr_warn_once("PF_LIN: dropped non-conform LIN skbuff: dev type %d, len %d\n",
			     dev->type, skb->len);
		kfree_skb_reason(skb, SKB_DROP_REASON_LIN_RX_INVALID_FRAME);
		return NET_RX_DROP;
	}

	lin_receive(skb, dev);
	return NET_RX_SUCCESS;
}

/* Pernet init / exit */

static int __net_init lin_pernet_init(struct net *net)
{
	struct lin_pernet *lp = lin_pernet(net);

	spin_lock_init(&lp->rcvlists_lock);
	return 0;
}

static void __net_exit lin_pernet_exit(struct net *net)
{
	struct lin_pernet *lp = lin_pernet(net);
	struct lin_dev_rcv_lists *dev_rcv_lists = &lp->rx_alldev_list;
	unsigned int i;

	/* warn if any rcv_lists were not torn down correctly  */
	for (i = 0; i <= LIN_ID_MASK; i++)
		WARN_ONCE(!hlist_empty(&dev_rcv_lists->by_id[i]),
			  "PF_LIN: pernet exit with non-empty rx_alldev_list by_id[%u]\n",
			  i);
	WARN_ONCE(!hlist_empty(&dev_rcv_lists->match_all),
		  "PF_LIN: pernet exit with non-empty rx_alldev_list match_all\n");
	WARN_ONCE(!hlist_empty(&dev_rcv_lists->filter),
		  "PF_LIN: pernet exit with non-empty rx_alldev_list filter\n");
	WARN_ONCE(!hlist_empty(&dev_rcv_lists->inv),
		  "PF_LIN: pernet exit with non-empty rx_alldev_list inv\n");
	WARN_ONCE(!hlist_empty(&dev_rcv_lists->err),
		  "PF_LIN: pernet exit with non-empty rx_alldev_list err\n");
	WARN_ONCE(!hlist_empty(&dev_rcv_lists->wakeup),
		  "PF_LIN: pernet exit with non-empty rx_alldev_list wakeup\n");
	WARN_ONCE(!hlist_empty(&dev_rcv_lists->sleep),
		  "PF_LIN: pernet exit with non-empty rx_alldev_list sleep\n");
	WARN_ONCE(dev_rcv_lists->entries != 0,
		  "PF_LIN: pernet exit with rx_alldev_list entries=%d\n",
		  dev_rcv_lists->entries);
}

static struct pernet_operations lin_pernet_ops __read_mostly = {
	.init	= lin_pernet_init,
	.exit	= lin_pernet_exit,
	.id	= &lin_pernet_id,
	.size	= sizeof(struct lin_pernet),
};

/* af_lin module init / exit */

static const struct net_proto_family lin_family_ops = {
	.family = PF_LIN,
	.create = lin_create,
	.owner  = THIS_MODULE,
};

static struct packet_type lin_packet __read_mostly = {
	.type = cpu_to_be16(ETH_P_LIN),
	.func = lin_rcv,
};

/* @going_down fences driver ops against dev_close()'s
 * ndo_stop().
 * NETDEV_GOING_DOWN sets it under policy_lock (in-flight ops drain,
 * new ones bail -ENETDOWN)
 * NETDEV_UP clears it.
 */
static int lin_netdev_event(struct notifier_block *nb, unsigned long msg,
			    void *ptr)
{
	struct net_device *dev = netdev_notifier_info_to_dev(ptr);
	struct lin_dev *ld;

	if (dev->type != ARPHRD_LIN)
		return NOTIFY_DONE;
	if (msg != NETDEV_GOING_DOWN && msg != NETDEV_UP)
		return NOTIFY_DONE;

	ld = lin_get_ml_priv(dev);
	if (!ld)
		return NOTIFY_DONE;

	mutex_lock(&ld->policy_lock);
	switch (msg) {
	case NETDEV_GOING_DOWN:
		ld->going_down = true;
		break;
	case NETDEV_UP:
		ld->going_down = false;
		break;
	}
	mutex_unlock(&ld->policy_lock);

	return NOTIFY_DONE;
}

/* Priority 1 so this core notifier runs before any protocol notifier */
static struct notifier_block lin_netdev_notifier __read_mostly = {
	.notifier_call	= lin_netdev_event,
	.priority	= 1,
};

static __init int lin_init(void)
{
	int err;

	pr_debug("lin: local interconnect network core\n");

	lin_rcv_cache = kmem_cache_create("lin_receiver",
					  sizeof(struct lin_receiver),
					  0, 0, NULL);
	if (!lin_rcv_cache)
		return -ENOMEM;

	err = register_pernet_subsys(&lin_pernet_ops);
	if (err)
		goto out_cache;

	err = register_netdevice_notifier(&lin_netdev_notifier);
	if (err)
		goto out_pernet;

	err = sock_register(&lin_family_ops);
	if (err)
		goto out_notifier;

	dev_add_pack(&lin_packet);

	return 0;

out_notifier:
	unregister_netdevice_notifier(&lin_netdev_notifier);
out_pernet:
	unregister_pernet_subsys(&lin_pernet_ops);
out_cache:
	kmem_cache_destroy(lin_rcv_cache);
	return err;
}

static __exit void lin_exit(void)
{
	dev_remove_pack(&lin_packet);
	sock_unregister(PF_LIN);
	unregister_netdevice_notifier(&lin_netdev_notifier);
	unregister_pernet_subsys(&lin_pernet_ops);

	rcu_barrier();

	kmem_cache_destroy(lin_rcv_cache);
}

module_init(lin_init);
module_exit(lin_exit);
