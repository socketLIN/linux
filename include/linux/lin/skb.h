/* SPDX-License-Identifier: (GPL-2.0 OR BSD-3-Clause) */
/*
 * linux/lin/skb.h
 *
 * Definitions for the LIN network socket buffer
 *
 * Copyright (C) 2026 Kyle Bader <kyle.bader94@gmail.com>
 *
 */

#ifndef _LIN_SKB_H
#define _LIN_SKB_H

#include <linux/netdevice.h>
#include <linux/types.h>
#include <linux/skbuff.h>
#include <linux/stddef.h>
#include <linux/string.h>
#include <linux/lin.h>
#include <net/sock.h>

struct sk_buff *alloc_lin_skb(struct net_device *dev,
			      const struct lin_frame *frame);
void lin_loopback_rx(struct net_device *dev, const struct lin_frame *frame,
		     unsigned int owner_flags, u8 resp_id);

/**
 * lin_rx_frame - deliver a frame to the stack as bus observed rx.
 * @dev: originating LIN netdev.
 * @frame: the frame to deliver.
 *
 * Allocates the skb and hands it to netif_rx().
 * The skb carries no owner tags, use lin_loopback_rx() for locally
 * sourced frames.
 *
 * Context: Any context. Does not sleep (GFP_ATOMIC via alloc_lin_skb()).
 */
static inline void lin_rx_frame(struct net_device *dev,
				const struct lin_frame *frame)
{
	struct sk_buff *skb = alloc_lin_skb(dev, frame);

	if (skb)
		netif_rx(skb);
}

/**
 * struct lin_skb_priv - private additional data inside LIN sk_buffs
 * @ifindex:	     ifindex of the first interface the LIN frame appeared on
 * @skbcnt:	     atomic counter to have an unique id together with skb pointer
 * @master_owner:    sock whose master claim sourced the header on loopback
 *		     skbs. NULL on bus sourced rx
 * @publisher_owner: sock whose publisher registration sourced the response
 *		     data on loopback skbs. NULL on bus-sourced rx
 *
 * The owner pointers are set only by lin_loopback_rx() and consumed by
 * protocol rx paths to honour LIN_RAW_RECV_OWN_MSGS. Keeping them
 * in skb->cb, rather than looking up ld->master_sk / ld->desc[id].pub_sk at
 * dispatch time, pins provenance to the moment of emission.
 */
struct lin_skb_priv {
	int		ifindex;
	int		skbcnt;
	struct sock	*master_owner;
	struct sock	*publisher_owner;
};

/**
 * lin_skb_prv - LIN private data of an skb.
 * @skb: the skb holding a LIN frame.
 *
 * Asserts at compile time that struct lin_skb_priv fits skb->cb.
 *
 * Context: Any context.
 * Return: the struct lin_skb_priv stored in skb->cb.
 */
static inline struct lin_skb_priv *lin_skb_prv(struct sk_buff *skb)
{
	BUILD_BUG_ON(sizeof(struct lin_skb_priv) >
		     sizeof_field(struct sk_buff, cb));
	return (struct lin_skb_priv *)skb->cb;
}

/**
 * lin_skb_is_valid - validate that an skb carries a valid LIN frame
 * @skb: the skb to inspect
 *
 * Checks total length, flag-bit validity, reserved-field zeroing,
 * and the data/error/wakeup frame invariants
 *
 * Context: Any context. Does not sleep.
 * Return: true if the skb is a valid LIN frame, false otherwise.
 */
static inline bool lin_skb_is_valid(const struct sk_buff *skb)
{
	const struct lin_frame *lf;

	if (skb->len != LIN_MTU)
		return false;

	if (skb_headlen(skb) < sizeof(struct lin_frame))
		return false;

	lf = (const struct lin_frame *)skb->data;

	if (lf->__pad)
		return false;

	if (memchr_inv(lf->__res, 0, sizeof(lf->__res)))
		return false;

	if (lf->flags & ~(LIN_F_ERR | LIN_F_CHK_ENH | LIN_F_WAKEUP |
			  LIN_F_WAKEUP_FAILED | LIN_F_SLEEP | LIN_F_SLEEP_TIMEOUT |
			  LIN_F_EVENT_COLLISION))
		return false;

	if (lf->len > LIN_MAX_DLEN)
		return false;

	if (lf->flags & LIN_F_EVENT_COLLISION) {
		/* Event triggered slot collision notification. Not an error */
		if (lf->flags & (LIN_F_ERR | LIN_F_CHK_ENH))
			return false;
		if (lf->err_mask)
			return false;
		if (lf->lin_id & ~LIN_ID_MASK)
			return false;
		if (lf->len)
			return false;
	} else if (lf->flags & (LIN_F_WAKEUP | LIN_F_WAKEUP_FAILED |
				LIN_F_SLEEP | LIN_F_SLEEP_TIMEOUT)) {
		/* Bus wakeup and sleep signals carry no data, no error class,
		 * and no checksum byte on the wire.
		 * lin_id is LIN_ID_NONE.
		 */
		if (lf->flags & LIN_F_ERR)
			return false;
		if (lf->flags & LIN_F_CHK_ENH)
			return false;
		if (lf->lin_id != LIN_ID_NONE)
			return false;
		if (lf->len)
			return false;
		if (lf->err_mask)
			return false;
	} else if (lf->flags & LIN_F_ERR) {
		if (!lf->err_mask)
			return false;
		if (lf->lin_id != LIN_ID_NONE &&
		    (lf->lin_id & ~LIN_ID_MASK))
			return false;
	} else {
		if (lf->err_mask)
			return false;
		if (lf->lin_id & ~LIN_ID_MASK)
			return false;
		if (lf->lin_id >= LIN_ID_RESERVED_FIRST)
			return false;
		if (lf->len < 1)
			return false;
		/* Diagnostic IDs use classic checksum per LIN spec */
		if ((lf->lin_id == LIN_ID_DIAG_MASTER_REQ ||
		     lf->lin_id == LIN_ID_DIAG_SLAVE_RESP) &&
		    (lf->flags & LIN_F_CHK_ENH))
			return false;
	}

	return true;
}

#endif /* !_LIN_SKB_H */
