// SPDX-License-Identifier: GPL-2.0
/*
 * drivers/net/lin/dev/resp.c - publisher response cache.
 *
 * Author: Kyle Bader <kyle.bader94@gmail.com>
 * Copyright (c) 2026 Kyle Bader
 */

#include <linux/export.h>
#include <linux/string.h>

#include <linux/lin/resp.h>

/**
 * lin_resp_table_init - initialise a response table.
 * @t: table to initialise.
 *
 * Zeroes every entry (no presence, no dirty bits).
 *
 * Context: Any context. Call once before the table is used.
 */
void lin_resp_table_init(struct lin_resp_table *t)
{
	memset(t, 0, sizeof(*t));
}
EXPORT_SYMBOL_GPL(lin_resp_table_init);

/**
 * lin_resp_set - register or update a publisher response.
 * @t:        response table.
 * @lin_id:   6-bit frame ID.
 * @data:     response payload (1..LIN_MAX_DLEN bytes).
 * @len:      payload length.
 * @is_cs_enhanced: true if the cluster uses enhanced (LIN 2.x) checksum
 *                  for this ID, false for classic.
 *
 * Inserts or updates the entry and marks it dirty.
 *
 * Context: Caller holds the driver's spinlock.
 */
void lin_resp_set(struct lin_resp_table *t, u8 lin_id,
		  const u8 *data, u8 len, bool is_cs_enhanced)
{
	struct lin_resp_entry *e = &t->entries[lin_id & LIN_ID_MASK];

	memcpy(e->data, data, len);
	e->len = len;
	e->is_cs_enhanced = is_cs_enhanced;
	e->present = true;
	e->dirty = true;
}
EXPORT_SYMBOL_GPL(lin_resp_set);

/**
 * lin_resp_clear - release a publisher's registered response.
 * @t:      response table.
 * @lin_id: 6-bit frame ID.
 *
 * Marks the entry as absent and clears any dirty bit.
 *
 * Context: Caller holds the driver's spinlock.
 */
void lin_resp_clear(struct lin_resp_table *t, u8 lin_id)
{
	struct lin_resp_entry *e = &t->entries[lin_id & LIN_ID_MASK];

	e->present = false;
	e->dirty = false;
	e->len = 0;
}
EXPORT_SYMBOL_GPL(lin_resp_clear);

/**
 * lin_resp_mark_dirty - mark a response as pending.
 * @t:      response table.
 * @lin_id: 6-bit frame ID.
 *
 * Sets the dirty bit without touching the data. Used when a
 * transmission of the response failed (e.g. an event-trigger answer that
 * collided on the bus) so the value is offered until it is sent successfully,
 * per LIN's "clear only on successful transmission" rule.
 *
 * Context: Caller holds the driver's spinlock.
 */
void lin_resp_mark_dirty(struct lin_resp_table *t, u8 lin_id)
{
	struct lin_resp_entry *e = &t->entries[lin_id & LIN_ID_MASK];

	if (e->present)
		e->dirty = true;
}
EXPORT_SYMBOL_GPL(lin_resp_mark_dirty);

/**
 * lin_resp_get - return a response entry.
 * @t:      response table.
 * @lin_id: 6-bit frame ID.
 * @out:    receives a copy of the entry on success.
 *
 * Return a response from the response cache without marking it dirty.
 * Does not mutate the table (dirty bit untouched).
 *
 * Context: Caller holds the driver's spinlock.
 * Return: true if the entry is present (has a registered publisher),
 *         false otherwise.
 */
bool lin_resp_get(const struct lin_resp_table *t, u8 lin_id,
		  struct lin_resp_entry *out)
{
	const struct lin_resp_entry *e = &t->entries[lin_id & LIN_ID_MASK];

	if (!e->present)
		return false;
	*out = *e;
	return true;
}
EXPORT_SYMBOL_GPL(lin_resp_get);

/**
 * lin_resp_consume - return a response entry and mark it as consumed.
 * @t:      response table.
 * @lin_id: 6-bit frame ID.
 * @out:    receives a copy of the entry on success.
 *
 * Return a response from the response cache and mark it as no longer dirty.
 * Like lin_resp_get() but additionally clears the dirty flag,
 * matching the "this member just emitted, no longer fresh" transition
 * that follows a slot fire.
 *
 * Context: Caller holds the driver's spinlock.
 * Return: true when the entry is present, false when absent.
 */
bool lin_resp_consume(struct lin_resp_table *t, u8 lin_id,
		      struct lin_resp_entry *out)
{
	struct lin_resp_entry *e = &t->entries[lin_id & LIN_ID_MASK];

	if (!e->present)
		return false;
	*out = *e;
	e->dirty = false;
	return true;
}
EXPORT_SYMBOL_GPL(lin_resp_consume);

/**
 * lin_resp_pick_dirty - get the first dirty response.
 * @t:        response table.
 * @ids:      array of candidate frame IDs in priority order
 *            (ids[0] highest).
 * @count:    number of valid IDs in @ids
 *            (1..LIN_SLOT_MAX_FRAMES).
 * @out:      receives a copy of the chosen entry on success.
 *
 * For event and sporadic slots.
 * Selects the first present and dirty entry from @ids, and
 * clears its dirty flag. When no frame is present and dirty the slot
 * stays silent.
 *
 * Context: Caller holds the driver's spinlock.
 * Return: the 6-bit ID of the chosen frame (with @out filled), or
 *         LIN_ID_NONE when no frame is present and dirty.
 */
u8 lin_resp_pick_dirty(struct lin_resp_table *t,
		       const u8 *ids, u8 count,
		       struct lin_resp_entry *out)
{
	u8 i;

	for (i = 0; i < count; i++) {
		u8 id = ids[i] & LIN_ID_MASK;
		struct lin_resp_entry *e = &t->entries[id];

		if (e->present && e->dirty) {
			*out = *e;
			e->dirty = false;
			return id;
		}
	}
	return LIN_ID_NONE;
}
EXPORT_SYMBOL_GPL(lin_resp_pick_dirty);
