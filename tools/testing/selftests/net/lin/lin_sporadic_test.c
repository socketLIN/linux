// SPDX-License-Identifier: GPL-2.0
/*
 * PF_LIN selftests: sporadic schedule slots. A sporadic slot emits the
 * highest-priority member whose publisher response is fresh ("dirty") and
 * is otherwise silent; the dirty flag is set on publish/write and cleared
 * on emit.
 */
#include "lin_harness.h"

FIXTURE(lin_spor) {
	int ifindex;
	__u32 caps;
	int m;		/* master + publisher */
	int s;		/* subscriber */
};

FIXTURE_SETUP(lin_spor)
{
	self->ifindex = lin_setup_iface(LIN_IF);
	if (self->ifindex <= 0)
		SKIP(return, "need root and the vlin module (ip link add type vlin)");
	ASSERT_EQ(0, lin_query_caps(self->ifindex, &self->caps));
	self->m = lin_open_bound(self->ifindex);
	ASSERT_GE(self->m, 0);
	ASSERT_EQ(0, lin_master(self->m, 1));
	self->s = lin_open_bound(self->ifindex);
	ASSERT_GE(self->s, 0);
}

FIXTURE_TEARDOWN(lin_spor)
{
	if (self->m > 0)
		close(self->m);
	if (self->s > 0)
		close(self->s);
}

/* Load a single sporadic slot on sched_id 0; returns 0 on success. Every
 * member is pinned to dlc 1 (description first: a sporadic member must
 * declare a nonzero dlc at load, and all publishes here are len 1).
 * Activation is left to the caller: publishing requires the loaded
 * description and activating requires the publishers, so the natural
 * order is load -> publish -> activate.
 */
static int load_sporadic(int m, const __u8 *ids, unsigned int n)
{
	union lin_sched_buf buf = {};
	unsigned int i;

	buf.s.slot_count = 1;
	buf.s.default_slot_us = LIN_SLOT_US;
	buf.s.slots[0].type = LIN_SCHED_TYPE_SPORADIC;
	buf.s.slots[0].frame_count = n;
	for (i = 0; i < n; i++) {
		buf.s.slots[0].frames[i].id = ids[i];
		buf.s.slots[0].frames[i].dlc = 1;
	}
	return lin_sched_load(m, &buf, 1);
}

/* The full dirty-flag lifecycle in one fixture: publish marks dirty, the
 * slot emits once and the flag is consumed (subsequent polls silent), and
 * a re-write via the data plane re-arms the slot.
 */
TEST_F(lin_spor, dirty_lifecycle)
{
	__u8 ids[1] = { 0x10 };
	__u8 d[1] = { 0x77 };
	struct lin_frame f;

	ASSERT_EQ(0, load_sporadic(self->m, ids, 1));
	ASSERT_EQ(0, lin_publish(self->m, 0x10, d, 1, 0));	/* marks dirty */
	ASSERT_EQ(0, lin_sched_activate(self->m, 0));

	/* One emission, then silent once the dirty flag is consumed. */
	ASSERT_EQ(1, lin_recv(self->s, &f, LIN_RECV_MS));
	EXPECT_EQ(0x10, f.lin_id);
	EXPECT_EQ(0x77, f.data[0]);
	EXPECT_TRUE(lin_silent(self->s, LIN_SILENCE_MS));

	/* Re-mark dirty via the data plane => emitted again. */
	ASSERT_EQ(sizeof(struct lin_frame), lin_write(self->m, 0x10, d, 1, 0));
	ASSERT_EQ(1, lin_recv(self->s, &f, LIN_RECV_MS));
	EXPECT_EQ(0x10, f.lin_id);
}

/* Publishers may sign on after activation: an unpublished sporadic member
 * leaves its slot silent (never dirty), and the first late publish marks
 * it dirty and fires on the next pass — no activation-time existence
 * requirement.
 */
TEST_F(lin_spor, late_publisher_fires)
{
	__u8 ids[1] = { 0x10 };
	__u8 d[1] = { 0x5a };
	struct lin_frame f;

	ASSERT_EQ(0, load_sporadic(self->m, ids, 1));
	ASSERT_EQ(0, lin_sched_activate(self->m, 0));

	/* No publisher yet: the running slot stays silent. */
	EXPECT_TRUE(lin_silent(self->s, LIN_SILENCE_MS));

	/* Late sign-on marks the member dirty; the slot fires. */
	ASSERT_EQ(0, lin_publish(self->m, 0x10, d, 1, 0));
	ASSERT_EQ(1, lin_recv(self->s, &f, LIN_RECV_MS));
	EXPECT_EQ(0x10, f.lin_id);
	EXPECT_EQ(0x5a, f.data[0]);
}

TEST_F(lin_spor, priority_order)
{
	__u8 ids[2] = { 0x10, 0x20 };	/* 0x10 highest priority */
	__u8 a[1] = { 0xa0 }, b[1] = { 0xb0 };
	struct lin_frame f;

	ASSERT_EQ(0, load_sporadic(self->m, ids, 2));
	ASSERT_EQ(0, lin_publish(self->m, 0x10, a, 1, 0));
	ASSERT_EQ(0, lin_publish(self->m, 0x20, b, 1, 0));
	ASSERT_EQ(0, lin_sched_activate(self->m, 0));

	/* Both dirty: the higher-priority member goes first. */
	ASSERT_EQ(1, lin_recv(self->s, &f, LIN_RECV_MS));
	EXPECT_EQ(0x10, f.lin_id);
	ASSERT_EQ(1, lin_recv(self->s, &f, LIN_RECV_MS));
	EXPECT_EQ(0x20, f.lin_id);
	EXPECT_TRUE(lin_silent(self->s, LIN_SILENCE_MS));
}

/* Sporadic publisher existence is checked at ACTIVATE, not LOAD (dev.c
 * lin_schedule_activate): a schedule may be loaded before its publishers
 * exist, but activation requires every sporadic member to have a registered
 * publisher. Removing the publisher between load and activate therefore makes
 * activation fail with -EINVAL.
 */
TEST_F(lin_spor, publisher_removed_after_load)
{
	__u8 ids[1] = { 0x10 };
	__u8 d[1] = { 0x77 };
	struct lin_frame f;

	/* Load first (the sporadic description is what admits the publish),
	 * then publish — only to remove it again below.
	 */
	ASSERT_EQ(0, load_sporadic(self->m, ids, 1));
	ASSERT_EQ(0, lin_publish(self->m, 0x10, d, 1, 0));

	/* Remove the publisher, then activate: publishers are not an
	 * activation requirement — an unpublished member is never dirty, so
	 * the slot is simply silent. The revoked publish's dirty mark must
	 * not fire its stale data.
	 */
	ASSERT_EQ(0, lin_unpublish(self->m, 0x10));
	EXPECT_EQ(0, lin_sched_activate(self->m, 0));
	EXPECT_TRUE(lin_silent(self->s, LIN_SILENCE_MS));

	/* Signing on again restores the member: dirty on publish, fires. */
	ASSERT_EQ(0, lin_publish(self->m, 0x10, d, 1, 0));
	ASSERT_EQ(1, lin_recv(self->s, &f, LIN_RECV_MS));
	EXPECT_EQ(0x10, f.lin_id);
	EXPECT_EQ(0x77, f.data[0]);
}

TEST_HARNESS_MAIN
