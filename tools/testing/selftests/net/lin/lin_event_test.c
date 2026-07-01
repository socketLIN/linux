// SPDX-License-Identifier: GPL-2.0
/*
 * PF_LIN selftests: event-triggered slots and collision resolution.
 *
 * Includes regression coverage for the responder-tagging fix: an event
 * response is owner-tagged by the answering frame's ID (resp_id), not the
 * trigger, so RECV_OWN_MSGS works for the answering publisher and the
 * response survives even when the master has loopback disabled.
 */
#include "lin_harness.h"

/* Load CR schedule (sched_id 1) of unconditional @members, an event schedule
 * (sched_id 2) whose slot triggers @trigger -> cr_sched_id 1, and activate 2.
 */
static int setup_event(int m, __u8 trigger, const __u8 *members, unsigned int n,
		       __u8 dlc)
{
	union lin_sched_buf cr = {}, ev = {};
	unsigned int i;
	int ret;

	cr.s.sched_id = 1;
	cr.s.slot_count = n;
	cr.s.default_slot_us = LIN_SLOT_US;
	for (i = 0; i < n; i++) {
		cr.s.slots[i].type = LIN_SCHED_TYPE_UNCOND;
		cr.s.slots[i].frame_count = 1;
		cr.s.slots[i].frames[0].id = members[i];
		cr.s.slots[i].frames[0].dlc = dlc;
	}
	ret = lin_sched_load(m, &cr, n);
	if (ret)
		return ret;

	ev.s.sched_id = 2;
	ev.s.slot_count = 1;
	ev.s.default_slot_us = LIN_SLOT_US;
	ev.s.slots[0].type = LIN_SCHED_TYPE_EVENT;
	ev.s.slots[0].frame_count = 1;
	ev.s.slots[0].frames[0].id = trigger;
	ev.s.slots[0].frames[0].dlc = dlc;
	ev.s.slots[0].cr_sched_id = 1;
	ret = lin_sched_load(m, &ev, 1);
	if (ret)
		return ret;
	return lin_sched_activate(m, 2);
}

#define TRIGGER	0x30

FIXTURE(lin_event) {
	int ifindex;
	__u32 caps;
	int m;		/* master */
	int s;		/* subscriber */
};

FIXTURE_SETUP(lin_event)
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

FIXTURE_TEARDOWN(lin_event)
{
	if (self->m > 0)
		close(self->m);
	if (self->s > 0)
		close(self->s);
}

TEST_F(lin_event, silent_without_fresh_data)
{
	__u8 members[1] = { 0x10 };

	/* No publisher for 0x10 => nothing is fresh => event slot is silent. */
	ASSERT_EQ(0, setup_event(self->m, TRIGGER, members, 1, 2));
	EXPECT_TRUE(lin_silent(self->s, LIN_SILENCE_MS));
}

TEST_F(lin_event, single_responder_under_trigger)
{
	__u8 members[1] = { 0x10 };
	__u8 d[2] = { 0x50, 0x99 };	/* data[0] = PID(0x10), the answerer's PID */
	struct lin_frame f;

	/* Description first: the CR schedule pins 0x10 (dlc 2, classic) before
	 * the publish attaches the fresh response to it.
	 */
	ASSERT_EQ(0, setup_event(self->m, TRIGGER, members, 1, 2));
	ASSERT_EQ(0, lin_publish(self->m, 0x10, d, 2, 0));

	/* Exactly one fresh member => emitted under the trigger ID. */
	ASSERT_EQ(1, lin_recv(self->s, &f, LIN_RECV_MS));
	EXPECT_EQ(TRIGGER, f.lin_id);
	EXPECT_EQ(0, f.flags & (LIN_F_ERR | LIN_F_EVENT_COLLISION));
	EXPECT_EQ(lin_pid(0x10), f.data[0]);

	/* The dirty flag was consumed: further event polls stay silent rather
	 * than re-emitting the stale response.
	 */
	EXPECT_TRUE(lin_silent(self->s, LIN_SILENCE_MS));

	/* Refreshing the response re-arms the responder. */
	ASSERT_EQ(sizeof(struct lin_frame), lin_write(self->m, 0x10, d, 2, 0));
	ASSERT_EQ(1, lin_recv(self->s, &f, LIN_RECV_MS));
	EXPECT_EQ(TRIGGER, f.lin_id);
	EXPECT_EQ(lin_pid(0x10), f.data[0]);
}

/* A CR slot flagged LIN_SCHED_SLOT_F_CR_EXTRA is a non-member extra: a fresh
 * publisher for it must NOT answer the trigger and must not count toward a
 * collision. Only the real member, once fresh, is answered.
 */
TEST_F(lin_event, cr_extra_not_a_member)
{
	union lin_sched_buf cr = {}, ev = {};
	__u8 dm[2] = { 0x50, 0x99 };	/* member 0x10, data[0] = PID(0x10) */
	__u8 dx[2] = { 0x20, 0x77 };	/* extra 0x20, fresh but not a member */
	struct lin_frame f;

	/* CR 1: member 0x10 (dlc 2) + extra 0x20 (flagged non-member). */
	cr.s.sched_id = 1;
	cr.s.slot_count = 2;
	cr.s.default_slot_us = LIN_SLOT_US;
	cr.s.slots[0].type = LIN_SCHED_TYPE_UNCOND;
	cr.s.slots[0].frame_count = 1;
	cr.s.slots[0].frames[0].id = 0x10;
	cr.s.slots[0].frames[0].dlc = 2;
	cr.s.slots[1].type = LIN_SCHED_TYPE_UNCOND;
	cr.s.slots[1].flags = LIN_SCHED_SLOT_F_CR_EXTRA;
	cr.s.slots[1].frame_count = 1;
	cr.s.slots[1].frames[0].id = 0x20;
	cr.s.slots[1].frames[0].dlc = 2;
	ASSERT_EQ(0, lin_sched_load(self->m, &cr, 2));

	ev.s.sched_id = 2;
	ev.s.slot_count = 1;
	ev.s.default_slot_us = LIN_SLOT_US;
	ev.s.slots[0].type = LIN_SCHED_TYPE_EVENT;
	ev.s.slots[0].frame_count = 1;
	ev.s.slots[0].frames[0].id = TRIGGER;
	ev.s.slots[0].frames[0].dlc = 2;
	ev.s.slots[0].cr_sched_id = 1;
	ASSERT_EQ(0, lin_sched_load(self->m, &ev, 1));

	/* Only the extra is fresh: not a member, so the trigger stays silent. */
	ASSERT_EQ(0, lin_publish(self->m, 0x20, dx, 2, 0));
	ASSERT_EQ(0, lin_sched_activate(self->m, 2));
	EXPECT_TRUE(lin_silent(self->s, LIN_SILENCE_MS));

	/* The real member, fresh, is answered under the trigger ID. */
	ASSERT_EQ(0, lin_publish(self->m, 0x10, dm, 2, 0));
	ASSERT_EQ(1, lin_recv(self->s, &f, LIN_RECV_MS));
	EXPECT_EQ(TRIGGER, f.lin_id);
	EXPECT_EQ(0, f.flags & (LIN_F_ERR | LIN_F_EVENT_COLLISION));
	EXPECT_EQ(lin_pid(0x10), f.data[0]);
}

/* R5 (LIN 2.1 §2.3.3): an event member's first data byte must be its protected
 * ID. With the event description loaded, publishing a member with a wrong data[0]
 * is rejected; the correct PID is accepted.
 */
TEST_F(lin_event, member_data0_must_be_pid)
{
	__u8 members[1] = { 0x10 };
	__u8 bad[2]  = { 0x10, 0x99 };	/* data[0] = raw ID, not the PID */
	__u8 good[2] = { 0x50, 0x99 };	/* data[0] = PID(0x10) */

	/* Load the event description first, so 0x10 is a known member at publish. */
	ASSERT_EQ(0, setup_event(self->m, TRIGGER, members, 1, 2));

	EXPECT_EQ(-1, lin_publish(self->m, 0x10, bad, 2, 0));
	EXPECT_EQ(EINVAL, errno);
	EXPECT_EQ(0, lin_publish(self->m, 0x10, good, 2, 0));
}

/* Regression: the answering publisher is owner-tagged by its own ID, so it
 * receives its own event response with RECV_OWN_MSGS enabled.
 */
TEST_F(lin_event, responder_recv_own_msgs)
{
	__u8 members[1] = { 0x10 };
	__u8 d[2] = { 0x50, 0x99 };	/* data[0] = PID(0x10) */
	struct lin_frame f;
	int p = lin_open_bound(self->ifindex);

	ASSERT_GE(p, 0);
	ASSERT_EQ(0, lin_setopt_int(p, LIN_RAW_RECV_OWN_MSGS, 1));
	/* Description first: m's CR schedule pins 0x10 and covers p's publish
	 * (descriptions are per-interface, not per-socket).
	 */
	ASSERT_EQ(0, setup_event(self->m, TRIGGER, members, 1, 2));
	ASSERT_EQ(0, lin_publish(p, 0x10, d, 2, 0));	/* p owns 0x10 */

	/* p must see its own response, carried under the trigger ID. */
	ASSERT_EQ(1, lin_recv(p, &f, LIN_RECV_MS));
	EXPECT_EQ(TRIGGER, f.lin_id);
	EXPECT_EQ(lin_pid(0x10), f.data[0]);
	close(p);
}

/* Regression: with the master's loopback disabled, the answering
 * publisher's vote still keeps the synthesised frame alive, so a third
 * subscriber receives the event response.
 */
TEST_F(lin_event, master_loopback_off_still_delivers)
{
	__u8 members[1] = { 0x10 };
	__u8 d[2] = { 0x50, 0x99 };	/* data[0] = PID(0x10) */
	struct lin_frame f;
	int p = lin_open_bound(self->ifindex);

	ASSERT_GE(p, 0);
	ASSERT_EQ(0, lin_setopt_int(self->m, LIN_RAW_LOOPBACK, 0));
	/* Description first: m's CR schedule pins 0x10 and covers p's publish. */
	ASSERT_EQ(0, setup_event(self->m, TRIGGER, members, 1, 2));
	ASSERT_EQ(0, lin_publish(p, 0x10, d, 2, 0));	/* p loopback on (default) */

	ASSERT_EQ(1, lin_recv(self->s, &f, LIN_RECV_MS));
	EXPECT_EQ(TRIGGER, f.lin_id);
	EXPECT_EQ(lin_pid(0x10), f.data[0]);
	close(p);
}

TEST_F(lin_event, collision_then_resolution)
{
	union lin_sched_buf cr = {}, ev = {};
	__u8 d0[2] = { 0x50, 0xa0 };	/* member 0x10, data[0] = PID(0x10) */
	__u8 d1[2] = { 0x11, 0xb0 };	/* member 0x11, data[0] = PID(0x11) (== 0x11) */
	__u8 d2[1] = { 0x20 };
	struct lin_frame f;

	/* CR schedule (sched_id 1): the two colliding members, polled in order.
	 * Members share the event frame's declared length (dlc 2).
	 */
	cr.s.sched_id = 1;
	cr.s.slot_count = 2;
	cr.s.default_slot_us = LIN_SLOT_US;
	cr.s.slots[0].type = LIN_SCHED_TYPE_UNCOND;
	cr.s.slots[0].frame_count = 1;
	cr.s.slots[0].frames[0].id = 0x10;
	cr.s.slots[0].frames[0].dlc = 2;
	cr.s.slots[1].type = LIN_SCHED_TYPE_UNCOND;
	cr.s.slots[1].frame_count = 1;
	cr.s.slots[1].frames[0].id = 0x11;
	cr.s.slots[1].frames[0].dlc = 2;
	ASSERT_EQ(0, lin_sched_load(self->m, &cr, 2));

	/* Event schedule (sched_id 2): the event trigger slot, then a plain
	 * unconditional 0x20 slot. After the collision diversion resolves, the
	 * engine must resume at the saved slot (this 0x20 slot) — proving the
	 * interrupted schedule continues rather than merely halting.
	 */
	ev.s.sched_id = 2;
	ev.s.slot_count = 2;
	ev.s.default_slot_us = LIN_SLOT_US;
	ev.s.slots[0].type = LIN_SCHED_TYPE_EVENT;
	ev.s.slots[0].frame_count = 1;
	ev.s.slots[0].frames[0].id = TRIGGER;
	ev.s.slots[0].frames[0].dlc = 2;
	ev.s.slots[0].cr_sched_id = 1;
	ev.s.slots[1].type = LIN_SCHED_TYPE_UNCOND;
	ev.s.slots[1].frame_count = 1;
	ev.s.slots[1].frames[0].id = 0x20;
	ev.s.slots[1].frames[0].dlc = 1;
	ASSERT_EQ(0, lin_sched_load(self->m, &ev, 2));

	/* Description first: the loads above pin every published shape. Both
	 * members must be fresh before activation so the first event poll
	 * collides.
	 */
	ASSERT_EQ(0, lin_publish(self->m, 0x10, d0, 2, 0));
	ASSERT_EQ(0, lin_publish(self->m, 0x11, d1, 2, 0));
	ASSERT_EQ(0, lin_publish(self->m, 0x20, d2, 1, 0));
	ASSERT_EQ(0, lin_sched_activate(self->m, 2));

	/* 1. The collision notification comes first, under the trigger ID —
	 *    before any CR response (an engine emitting CR frames ahead of the
	 *    collision would fail here).
	 */
	ASSERT_EQ(1, lin_recv(self->s, &f, LIN_RECV_MS));
	EXPECT_EQ(TRIGGER, f.lin_id);
	EXPECT_NE(0, f.flags & LIN_F_EVENT_COLLISION);

	/* 2. The CR schedule resolves the collision, each member answering in
	 *    its own unconditional slot, in CR order: 0x10 then 0x11.
	 */
	ASSERT_EQ(1, lin_recv(self->s, &f, LIN_RECV_MS));
	EXPECT_EQ(0x10, f.lin_id);
	EXPECT_EQ(0, f.flags & LIN_F_EVENT_COLLISION);
	ASSERT_EQ(1, lin_recv(self->s, &f, LIN_RECV_MS));
	EXPECT_EQ(0x11, f.lin_id);
	EXPECT_EQ(0, f.flags & LIN_F_EVENT_COLLISION);

	/* 3. The engine resumes the interrupted schedule at the saved slot: the
	 *    0x20 slot that followed the event slot fires next. Silence here
	 *    would also pass if the engine simply stopped, and a stuck CR cycle
	 *    would re-emit 0x10 — requiring 0x20 proves a real resume.
	 */
	ASSERT_EQ(1, lin_recv(self->s, &f, LIN_RECV_MS));
	EXPECT_EQ(0x20, f.lin_id);
	EXPECT_EQ(0, f.flags & LIN_F_EVENT_COLLISION);
}

/* Regression for the activation-while-diverted timeout: during a collision
 * diversion the armed delay is the (long) event slot while the active
 * schedule is the (short) CR table. A per-active-schedule activate timeout
 * would expire before the boundary; the engine must instead bound the wait
 * by the maximum slot, so activating another sched_id still succeeds.
 */
TEST_F(lin_event, activation_during_diversion)
{
	union lin_sched_buf cr = {}, ev = {}, tgt = {};
	__u8 d0[2] = { 0x50, 0xa0 }, d1[2] = { 0x11, 0xb0 }, d4[1] = { 0x40 };
	struct lin_frame f;
	int i, got_collision = 0, got_target = 0, h = -2;

	/* CR schedule (sched_id 1): short slots, members share dlc 2. */
	cr.s.sched_id = 1;
	cr.s.slot_count = 2;
	cr.s.default_slot_us = LIN_SLOT_US;
	cr.s.slots[0].type = LIN_SCHED_TYPE_UNCOND;
	cr.s.slots[0].frame_count = 1;
	cr.s.slots[0].frames[0].id = 0x10;
	cr.s.slots[0].frames[0].dlc = 2;
	cr.s.slots[1].type = LIN_SCHED_TYPE_UNCOND;
	cr.s.slots[1].frame_count = 1;
	cr.s.slots[1].frames[0].id = 0x11;
	cr.s.slots[1].frames[0].dlc = 2;
	ASSERT_EQ(0, lin_sched_load(self->m, &cr, 2));

	/* Plain target schedule (sched_id 0). */
	tgt.s.sched_id = 0;
	tgt.s.slot_count = 1;
	tgt.s.default_slot_us = LIN_SLOT_US;
	tgt.s.slots[0].type = LIN_SCHED_TYPE_UNCOND;
	tgt.s.slots[0].frame_count = 1;
	tgt.s.slots[0].frames[0].id = 0x21;
	tgt.s.slots[0].frames[0].dlc = 1;
	ASSERT_EQ(0, lin_sched_load(self->m, &tgt, 1));

	/* Event schedule (sched_id 2) with a deliberately long event slot. */
	ev.s.sched_id = 2;
	ev.s.slot_count = 1;
	ev.s.default_slot_us = 300000;		/* 300 ms keeps the divert open */
	ev.s.slots[0].type = LIN_SCHED_TYPE_EVENT;
	ev.s.slots[0].frame_count = 1;
	ev.s.slots[0].frames[0].id = TRIGGER;
	ev.s.slots[0].frames[0].dlc = 2;
	ev.s.slots[0].cr_sched_id = 1;
	ASSERT_EQ(0, lin_sched_load(self->m, &ev, 1));

	/* Description first: the loads above pin every published shape. Two
	 * fresh members force a collision on the event poll. data[0] is the
	 * member's PID (0x10 -> 0x50, 0x11 -> 0x11).
	 */
	ASSERT_EQ(0, lin_publish(self->m, 0x10, d0, 2, 0));
	ASSERT_EQ(0, lin_publish(self->m, 0x11, d1, 2, 0));
	ASSERT_EQ(0, lin_publish(self->m, 0x21, d4, 1, 0));
	ASSERT_EQ(0, lin_sched_activate(self->m, 2));

	/* Wait for the collision; the engine is now diverted and armed for the
	 * long event slot.
	 */
	for (i = 0; i < 8; i++) {
		if (lin_recv(self->s, &f, LIN_RECV_MS) != 1)
			break;
		if (f.lin_id == TRIGGER && (f.flags & LIN_F_EVENT_COLLISION)) {
			got_collision = 1;
			break;
		}
	}
	ASSERT_TRUE(got_collision);

	/* Switching to another sched_id now must succeed, not time out. */
	EXPECT_EQ(0, lin_sched_activate(self->m, 0));

	/* And the engine must actually be running the target schedule, not
	 * still stuck in the diverted CR table: it should now emit 0x21.
	 */
	ASSERT_EQ(0, lin_sched_active(self->m, &h));
	EXPECT_EQ(0, h);
	for (i = 0; i < 16; i++) {
		if (lin_recv(self->s, &f, LIN_RECV_MS) != 1)
			break;
		if (f.lin_id == 0x21) {
			got_target = 1;
			break;
		}
	}
	EXPECT_TRUE(got_target);
}

/* The event relationship is part of the pinned contract: it cannot be
 * added over an already-published member, cannot be dropped while a
 * member is published, and an identical reload pins nothing. Load order
 * is CR schedule, event schedule, then publish.
 */
TEST_F(lin_event, relationship_pinned_by_member_publisher)
{
	union lin_sched_buf cr = {}, ev = {};
	__u8 d[2] = { lin_pid(0x10), 0x99 };

	cr.s.sched_id = 1;
	cr.s.slot_count = 1;
	cr.s.default_slot_us = LIN_SLOT_US;
	cr.s.slots[0].type = LIN_SCHED_TYPE_UNCOND;
	cr.s.slots[0].frame_count = 1;
	cr.s.slots[0].frames[0].id = 0x10;
	cr.s.slots[0].frames[0].dlc = 2;
	ASSERT_EQ(0, lin_sched_load(self->m, &cr, 1));

	ev.s.sched_id = 2;
	ev.s.slot_count = 1;
	ev.s.default_slot_us = LIN_SLOT_US;
	ev.s.slots[0].type = LIN_SCHED_TYPE_EVENT;
	ev.s.slots[0].frame_count = 1;
	ev.s.slots[0].frames[0].id = TRIGGER;
	ev.s.slots[0].frames[0].dlc = 2;
	ev.s.slots[0].cr_sched_id = 1;

	/* Publish first: adding the relationship over a live member
	 * publisher must be refused.
	 */
	ASSERT_EQ(0, lin_publish(self->m, 0x10, d, 2, 0));
	EXPECT_EQ(-1, lin_sched_load(self->m, &ev, 1));
	EXPECT_EQ(EBUSY, errno);

	/* Contract first: relationship, then publish. */
	ASSERT_EQ(0, lin_unpublish(self->m, 0x10));
	ASSERT_EQ(0, lin_sched_load(self->m, &ev, 1));
	ASSERT_EQ(0, lin_publish(self->m, 0x10, d, 2, 0));

	/* An identical reload changes nothing and stays legal. */
	EXPECT_EQ(0, lin_sched_load(self->m, &ev, 1));

	/* Dropping the relationship under the publisher is refused. */
	EXPECT_EQ(-1, lin_sched_delete(self->m, 2));
	EXPECT_EQ(EBUSY, errno);

	ASSERT_EQ(0, lin_unpublish(self->m, 0x10));
	EXPECT_EQ(0, lin_sched_delete(self->m, 2));
	EXPECT_EQ(0, lin_sched_delete(self->m, 1));
}

TEST_HARNESS_MAIN
