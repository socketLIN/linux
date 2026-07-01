/* SPDX-License-Identifier: GPL-2.0 */
/*
 * linux/lin/resp.h - publisher response cache
 *
 * Author: Kyle Bader <kyle.bader94@gmail.com>
 * Copyright (c) 2026 Kyle Bader
 */

#ifndef _LIN_RESP_H
#define _LIN_RESP_H

#include <linux/types.h>
#include <linux/lin.h>

struct lin_resp_entry {
	u8	data[LIN_MAX_DLEN];	/* response payload                  */
	u8	len;			/* payload length, 1..LIN_MAX_DLEN   */
	bool	is_cs_enhanced;		/* enhanced checksum	             */
	bool	present;		/* entry has a registered publisher  */
	bool	dirty;			/* updated since last transmit	     */
};

/**
 * struct lin_resp_table - publisher response cache.
 * @entries: one slot per 6-bit LIN frame ID. The schedule engine
 *           consults these on slot fire and on slave side header rx.
 */
struct lin_resp_table {
	struct lin_resp_entry entries[LIN_ID_MASK + 1];
};

void lin_resp_table_init(struct lin_resp_table *t);

void lin_resp_set(struct lin_resp_table *t, u8 lin_id,
		  const u8 *data, u8 len, bool is_cs_enhanced);

void lin_resp_clear(struct lin_resp_table *t, u8 lin_id);

void lin_resp_mark_dirty(struct lin_resp_table *t, u8 lin_id);

bool lin_resp_get(const struct lin_resp_table *t, u8 lin_id,
		  struct lin_resp_entry *out);

bool lin_resp_consume(struct lin_resp_table *t, u8 lin_id,
		      struct lin_resp_entry *out);

u8 lin_resp_pick_dirty(struct lin_resp_table *t,
		       const u8 *ids, u8 count,
		       struct lin_resp_entry *out);

#endif /* _LIN_RESP_H */
