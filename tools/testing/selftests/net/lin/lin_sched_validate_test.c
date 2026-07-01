// SPDX-License-Identifier: GPL-2.0
/*
 * PF_LIN selftests: master schedule validation (synchronous return codes,
 * no bus traffic). Covers structural checks, per-type rules, the event
 * collision-resolving-schedule constraints, and the load/delete/activate
 * ordering rules.
 *
 * The mechanical "tweak one field of a valid schedule, expect EINVAL"
 * branches are bundled into a few umbrella tests so each rejection rule
 * is one sub-case rather than its own TEST_F. Substantive-logic branches
 * (cap interactions, state-dependent EBUSY/ENOENT, CR pinning, sockopt
 * admission) remain individual tests.
 */
#include "lin_harness.h"

static void mk_uncond(union lin_sched_buf *buf, __u8 sched_id, __u8 id)
{
	memset(buf, 0, sizeof(*buf));
	buf->s.sched_id = sched_id;
	buf->s.slot_count = 1;
	buf->s.default_slot_us = LIN_SLOT_US;
	buf->s.slots[0].type = LIN_SCHED_TYPE_UNCOND;
	buf->s.slots[0].frame_count = 1;
	buf->s.slots[0].frames[0].id = id;
	/* Declare the response length (required at load): tests publishing
	 * against this schedule send 1-byte classic frames.
	 */
	buf->s.slots[0].frames[0].dlc = 1;
}

FIXTURE(lin_val) {
	int ifindex;
	__u32 caps;
	int fd;		/* master socket */
};

FIXTURE_SETUP(lin_val)
{
	self->ifindex = lin_setup_iface(LIN_IF);
	if (self->ifindex <= 0)
		SKIP(return, "need root and the vlin module (ip link add type vlin)");
	ASSERT_EQ(0, lin_query_caps(self->ifindex, &self->caps));
	self->fd = lin_open_bound(self->ifindex);
	ASSERT_GE(self->fd, 0);
	ASSERT_EQ(0, lin_master(self->fd, 1));
}

FIXTURE_TEARDOWN(lin_val)
{
	if (self->fd > 0)
		close(self->fd);
}

/* Positive: well-formed payloads load. */
TEST_F(lin_val, accepted_payloads)
{
	union lin_sched_buf buf;

	/* Basic unconditional schedule. */
	mk_uncond(&buf, 0, 0x10);
	EXPECT_EQ(0, lin_sched_load(self->fd, &buf, 1));

	/* No schedule default slot, but every entry carries its own slot_us:
	 * the effective duration is non-zero, so this is valid.
	 */
	mk_uncond(&buf, 1, 0x10);
	buf.s.default_slot_us = 0;
	buf.s.slots[0].slot_us = LIN_SLOT_US;
	EXPECT_EQ(0, lin_sched_load(self->fd, &buf, 1));
}

/* File-level structural rejections: sched_id / slot_count / buffer length /
 * reserved fields / trailing-frames / slot_us bounds. Each sub-case mutates
 * one field of a valid unconditional schedule and expects EINVAL.
 */
TEST_F(lin_val, malformed_structural_payloads)
{
	union lin_sched_buf buf;

	/* sched_id out of range */
	mk_uncond(&buf, LIN_SCHEDULES_MAX, 0x10);
	EXPECT_EQ(-1, lin_sched_load(self->fd, &buf, 1));
	EXPECT_EQ(EINVAL, errno);

	/* slot_count = 0 (and a payload short enough to match) */
	mk_uncond(&buf, 0, 0x10);
	buf.s.slot_count = 0;
	EXPECT_EQ(-1, lin_sched_load(self->fd, &buf, 0));
	EXPECT_EQ(EINVAL, errno);

	/* buffer length disagrees with slot_count */
	mk_uncond(&buf, 0, 0x10);
	buf.s.slot_count = 2;			/* claims 2 ... */
	EXPECT_EQ(-1, lin_sched_load(self->fd, &buf, 1));	/* ... sends 1 */
	EXPECT_EQ(EINVAL, errno);

	/* reserved/undefined flag bits must be zero — schedule-level (s.flags,
	 * all reserved) and slot-level (slot.flags; bit 0 is the defined
	 * LIN_SCHED_SLOT_F_CR_EXTRA, so test an undefined bit here). The
	 * s.__res / per-frame __res variants hit the same validate_reserved
	 * pattern and are not exercised.
	 */
	mk_uncond(&buf, 0, 0x10);
	buf.s.flags = 1;
	EXPECT_EQ(-1, lin_sched_load(self->fd, &buf, 1));
	EXPECT_EQ(EINVAL, errno);

	mk_uncond(&buf, 0, 0x10);
	buf.s.slots[0].flags = 0x02;		/* an undefined slot-flag bit */
	EXPECT_EQ(-1, lin_sched_load(self->fd, &buf, 1));
	EXPECT_EQ(EINVAL, errno);

	/* frames[] beyond frame_count must be zero */
	mk_uncond(&buf, 0, 0x10);
	buf.s.slots[0].frame_count = 1;
	buf.s.slots[0].frames[1].id = 0x12;
	EXPECT_EQ(-1, lin_sched_load(self->fd, &buf, 1));
	EXPECT_EQ(EINVAL, errno);

	/* slot_us above the cap — exercised via the schedule-level default; the
	 * per-slot slot_us hits the same clamp and is not exercised separately.
	 */
	mk_uncond(&buf, 0, 0x10);
	buf.s.default_slot_us = LIN_SCHEDULE_SLOT_MAX_US + 1;
	buf.s.slots[0].slot_us = 0;
	EXPECT_EQ(-1, lin_sched_load(self->fd, &buf, 1));
	EXPECT_EQ(EINVAL, errno);

	/* neither default nor per-slot slot_us set => zero effective duration */
	mk_uncond(&buf, 0, 0x10);
	buf.s.default_slot_us = 0;
	buf.s.slots[0].slot_us = 0;
	EXPECT_EQ(-1, lin_sched_load(self->fd, &buf, 1));
	EXPECT_EQ(EINVAL, errno);
}

/* Per-entry shape and type-specific rejections that don't depend on any
 * driver state.
 */
TEST_F(lin_val, invalid_entry_payloads)
{
	union lin_sched_buf buf;

	/* unknown entry type */
	mk_uncond(&buf, 0, 0x10);
	buf.s.slots[0].type = 0x7f;
	EXPECT_EQ(-1, lin_sched_load(self->fd, &buf, 1));
	EXPECT_EQ(EINVAL, errno);

	/* frame_count over LIN_SLOT_MAX_FRAMES */
	mk_uncond(&buf, 0, 0x10);
	buf.s.slots[0].frame_count = LIN_SLOT_MAX_FRAMES + 1;
	EXPECT_EQ(-1, lin_sched_load(self->fd, &buf, 1));
	EXPECT_EQ(EINVAL, errno);

	/* reserved-range member ID (0x3E) */
	mk_uncond(&buf, 0, 0x10);
	buf.s.slots[0].frames[0].id = LIN_ID_RESERVED_FIRST;
	EXPECT_EQ(-1, lin_sched_load(self->fd, &buf, 1));
	EXPECT_EQ(EINVAL, errno);

	/* member ID bits above the 6-bit range (distinct from the reserved check) */
	mk_uncond(&buf, 0, 0x10);
	buf.s.slots[0].frames[0].id = 0x40;
	EXPECT_EQ(-1, lin_sched_load(self->fd, &buf, 1));
	EXPECT_EQ(EINVAL, errno);

	/* non-event entry must leave cr_sched_id zero */
	mk_uncond(&buf, 0, 0x10);
	buf.s.slots[0].cr_sched_id = 1;
	EXPECT_EQ(-1, lin_sched_load(self->fd, &buf, 1));
	EXPECT_EQ(EINVAL, errno);

	/* UNCOND must carry exactly one member: >1 is rejected, even when the
	 * extra ID is itself valid.
	 */
	mk_uncond(&buf, 0, 0x10);
	buf.s.slots[0].frame_count = 2;
	buf.s.slots[0].frames[1].id = 0x11;
	buf.s.slots[0].frames[1].dlc = 1;
	EXPECT_EQ(-1, lin_sched_load(self->fd, &buf, 1));
	EXPECT_EQ(EINVAL, errno);

	/* TYPE_DIAG slot with a non-diagnostic member ID */
	mk_uncond(&buf, 0, 0x10);
	buf.s.slots[0].type = LIN_SCHED_TYPE_DIAG;
	EXPECT_EQ(-1, lin_sched_load(self->fd, &buf, 1));
	EXPECT_EQ(EINVAL, errno);

	/* TYPE_EVENT slot must carry exactly one member */
	{
		union lin_sched_buf cr, ev;

		mk_uncond(&cr, 1, 0x10);
		ASSERT_EQ(0, lin_sched_load(self->fd, &cr, 1));
		mk_uncond(&ev, 2, 0x20);
		ev.s.slots[0].type = LIN_SCHED_TYPE_EVENT;
		ev.s.slots[0].frame_count = 2;
		ev.s.slots[0].cr_sched_id = 1;
		EXPECT_EQ(-1, lin_sched_load(self->fd, &ev, 1));
		EXPECT_EQ(EINVAL, errno);

		/* TYPE_EVENT cr_sched_id range-checked per entry, before the
		 * "is it loaded" check.
		 */
		mk_uncond(&ev, 2, 0x30);
		ev.s.slots[0].type = LIN_SCHED_TYPE_EVENT;
		ev.s.slots[0].cr_sched_id = LIN_SCHEDULES_MAX;
		EXPECT_EQ(-1, lin_sched_load(self->fd, &ev, 1));
		EXPECT_EQ(EINVAL, errno);
	}
}

TEST_F(lin_val, sporadic_activates_unpublished)
{
	union lin_sched_buf buf;
	__u8 d[1] = { 1 };

	/* Every scheduled frame declares its length: a dlc-0 member is
	 * rejected at load (general rule; sporadic members, which exist to
	 * be published, would be unusable without it).
	 */
	mk_uncond(&buf, 0, 0x10);
	buf.s.slots[0].type = LIN_SCHED_TYPE_SPORADIC;
	buf.s.slots[0].frames[0].dlc = 0;
	EXPECT_EQ(-1, lin_sched_load(self->fd, &buf, 1));
	EXPECT_EQ(EINVAL, errno);

	/* Sporadic members need no publishers at load or at activation: an
	 * unpublished member is never dirty, so the slot is simply silent
	 * (the spec-normal idle state) — publishers may sign on later.
	 */
	mk_uncond(&buf, 0, 0x10);
	buf.s.slots[0].type = LIN_SCHED_TYPE_SPORADIC;
	ASSERT_EQ(0, lin_sched_load(self->fd, &buf, 1));
	EXPECT_EQ(0, lin_sched_activate(self->fd, 0));

	/* A late publisher is admitted against the running schedule (the
	 * load pinned 0x10 to a 1-byte classic frame).
	 */
	EXPECT_EQ(0, lin_publish(self->fd, 0x10, d, 1, 0));
}

/* Description-first publishing: a publish requires a loaded description pinning
 * the ID's shape (publish-before-description is ENOENT), and a live publisher
 * then pins that description — a reload changing the published ID's definition
 * or a delete of the last sched_id describing it is refused with EBUSY until
 * the ID is unpublished. A same-shape reload leaves the publish intact.
 */
TEST_F(lin_val, publisher_pins_desc)
{
	union lin_sched_buf buf;
	__u8 d[4] = { 1, 2, 3, 4 };

	/* No description covers 0x10 yet: the publish is refused. */
	EXPECT_EQ(-1, lin_publish(self->fd, 0x10, d, sizeof(d), 0));
	EXPECT_EQ(ENOENT, errno);

	/* Pin 0x10 to a 4-byte classic frame, then attach the publish. */
	mk_uncond(&buf, 0, 0x10);
	buf.s.slots[0].frames[0].dlc = sizeof(d);
	ASSERT_EQ(0, lin_sched_load(self->fd, &buf, 1));
	ASSERT_EQ(0, lin_publish(self->fd, 0x10, d, sizeof(d), 0));

	/* A reload shrinking the pinned length would invalidate the live
	 * publish: definition-pinning EBUSY.
	 */
	mk_uncond(&buf, 0, 0x10);
	buf.s.slots[0].frames[0].dlc = 2;
	EXPECT_EQ(-1, lin_sched_load(self->fd, &buf, 1));
	EXPECT_EQ(EBUSY, errno);

	/* A different checksum class is likewise pinned. */
	mk_uncond(&buf, 0, 0x10);
	buf.s.slots[0].frames[0].dlc = sizeof(d);
	buf.s.slots[0].frames[0].flags = LIN_F_CHK_ENH;	/* publisher is classic */
	EXPECT_EQ(-1, lin_sched_load(self->fd, &buf, 1));
	EXPECT_EQ(EBUSY, errno);

	/* A same-shape reload loads; the publish survives it. */
	mk_uncond(&buf, 0, 0x10);
	buf.s.slots[0].frames[0].dlc = sizeof(d);
	EXPECT_EQ(0, lin_sched_load(self->fd, &buf, 1));

	/* Deleting the last sched_id describing the published ID would strand
	 * the publish: unpublish first, then the delete succeeds.
	 */
	EXPECT_EQ(-1, lin_sched_delete(self->fd, 0));
	EXPECT_EQ(EBUSY, errno);
	ASSERT_EQ(0, lin_unpublish(self->fd, 0x10));
	EXPECT_EQ(0, lin_sched_delete(self->fd, 0));
}

/* Frame descriptions are unowned, refcounted shared facts: a second socket
 * may load an agreeing definition for an already-described ID (adding a
 * reference), while an inconsistent redefinition is rejected — EINVAL, the
 * consistency rule, not an ownership EBUSY.
 */
TEST_F(lin_val, descriptions_are_shared_facts)
{
	union lin_sched_buf buf;
	int other = lin_open_bound(self->ifindex);

	ASSERT_GE(other, 0);

	mk_uncond(&buf, 0, 0x10);
	ASSERT_EQ(0, lin_sched_load(self->fd, &buf, 1));

	/* Identical definition from a different socket: agreeing reference. */
	mk_uncond(&buf, 5, 0x10);
	EXPECT_EQ(0, lin_sched_load(other, &buf, 1));

	/* Conflicting shape from a different socket: consistency EINVAL. */
	mk_uncond(&buf, 6, 0x10);
	buf.s.slots[0].frames[0].dlc = 4;
	EXPECT_EQ(-1, lin_sched_load(other, &buf, 1));
	EXPECT_EQ(EINVAL, errno);

	/* The shared description survives either definer dropping out: after
	 * self->fd deletes its sched_id, the ID is still described via other's
	 * reference and remains publishable.
	 */
	ASSERT_EQ(0, lin_sched_delete(self->fd, 0));
	{
		__u8 d[1] = { 1 };

		EXPECT_EQ(0, lin_publish(self->fd, 0x10, d, 1, 0));
		ASSERT_EQ(0, lin_unpublish(self->fd, 0x10));
	}
	close(other);
}


/* Diagnostic IDs (0x3C/0x3D) belong only in a TYPE_DIAG slot; UNCOND,
 * SPORADIC, and EVENT slots reject them via the per-type seen_diag checks.
 */
TEST_F(lin_val, diag_id_wrong_type)
{
	union lin_sched_buf buf, cr, ev;
	__u8 d[1] = { 1 };
	int ret;

	/* UNCOND with a diagnostic member — runs on every driver, since UNCOND
	 * + classic checksum is the baseline description.
	 */
	mk_uncond(&buf, 0, LIN_ID_DIAG_MASTER_REQ);
	ret = lin_sched_load(self->fd, &buf, 1);
	EXPECT_EQ(-1, ret);
	EXPECT_EQ(EINVAL, errno);

	/* SPORADIC with a diagnostic member. Publish 0x3C first so the
	 * rejection is the type rule, not sporadic missing-publisher; the
	 * publish itself needs a TYPE_DIAG description pinning 0x3C (high
	 * sched_id to stay clear of the test's own sched_ids).
	 */
	ASSERT_EQ(0, lin_desc_uncond(self->fd, 15, LIN_ID_DIAG_MASTER_REQ,
					 1, 0));
	ASSERT_EQ(0, lin_publish(self->fd, LIN_ID_DIAG_MASTER_REQ,
				 d, 1, 0));
	mk_uncond(&buf, 0, LIN_ID_DIAG_MASTER_REQ);
	buf.s.slots[0].type = LIN_SCHED_TYPE_SPORADIC;
	ret = lin_sched_load(self->fd, &buf, 1);
	EXPECT_EQ(-1, ret);
	EXPECT_EQ(EINVAL, errno);

	/* EVENT with a diagnostic trigger, against a valid loaded CR schedule
	 * so the diagnostic ID is the only fault.
	 */
	mk_uncond(&cr, 1, 0x10);
	ASSERT_EQ(0, lin_sched_load(self->fd, &cr, 1));
	mk_uncond(&ev, 2, LIN_ID_DIAG_MASTER_REQ);
	ev.s.slots[0].type = LIN_SCHED_TYPE_EVENT;
	ev.s.slots[0].cr_sched_id = 1;
	ret = lin_sched_load(self->fd, &ev, 1);
	EXPECT_EQ(-1, ret);
	EXPECT_EQ(EINVAL, errno);
}

TEST_F(lin_val, event_cr_not_loaded)
{
	union lin_sched_buf ev;
	int ret;

	mk_uncond(&ev, 2, 0x20);
	ev.s.slots[0].type = LIN_SCHED_TYPE_EVENT;
	ev.s.slots[0].frame_count = 1;
	ev.s.slots[0].frames[0].dlc = 2;	/* event triggers need a length */
	ev.s.slots[0].cr_sched_id = 5;		/* nothing loaded at 5 */
	ret = lin_sched_load(self->fd, &ev, 1);
	EXPECT_EQ(-1, ret);
	EXPECT_EQ(EINVAL, errno);
}

TEST_F(lin_val, event_cr_must_be_unconditional)
{
	union lin_sched_buf cr, ev;
	__u8 d[1] = { 1 };
	int ret;

	/* CR schedule 1 contains a sporadic entry => not unconditional-only.
	 * Load it first (description-first: it pins 0x10 to a 1-byte classic
	 * frame), then publish the sporadic member.
	 */
	mk_uncond(&cr, 1, 0x10);
	cr.s.slots[0].type = LIN_SCHED_TYPE_SPORADIC;
	ASSERT_EQ(0, lin_sched_load(self->fd, &cr, 1));
	ASSERT_EQ(0, lin_publish(self->fd, 0x10, d, 1, 0));

	mk_uncond(&ev, 2, 0x20);
	ev.s.slots[0].type = LIN_SCHED_TYPE_EVENT;
	ev.s.slots[0].frame_count = 1;
	ev.s.slots[0].frames[0].dlc = 2;	/* non-zero so the uncond-only check is reached */
	ev.s.slots[0].cr_sched_id = 1;
	ret = lin_sched_load(self->fd, &ev, 1);
	EXPECT_EQ(-1, ret);
	EXPECT_EQ(EINVAL, errno);
}

/* R7 (LIN 2.1 §2.3.3): the unconditional frames associated with an event
 * triggered frame "shall not be included directly in the same schedule table
 * as the event triggered frame is scheduled." A table holding both the event
 * slot and one of its members (a frame of the trigger's CR schedule) as a
 * plain unconditional slot is rejected with EINVAL.
 */
TEST_F(lin_val, event_member_not_in_event_table)
{
	union lin_sched_buf cr, ev;

	/* CR schedule 1 holds the member 0x16 (unconditional, dlc 2). */
	mk_uncond(&cr, 1, 0x16);
	cr.s.slots[0].frames[0].dlc = 2;
	ASSERT_EQ(0, lin_sched_load(self->fd, &cr, 1));

	/* Event table 2: the event slot (trigger 0x15, CR=1) PLUS member 0x16
	 * co-located as a plain unconditional slot -> R7 violation -> EINVAL.
	 */
	memset(&ev, 0, sizeof(ev));
	ev.s.sched_id = 2;
	ev.s.slot_count = 2;
	ev.s.default_slot_us = LIN_SLOT_US;
	ev.s.slots[0].type = LIN_SCHED_TYPE_EVENT;
	ev.s.slots[0].frame_count = 1;
	ev.s.slots[0].cr_sched_id = 1;
	ev.s.slots[0].frames[0].id = 0x15;
	ev.s.slots[0].frames[0].dlc = 2;
	ev.s.slots[1].type = LIN_SCHED_TYPE_UNCOND;
	ev.s.slots[1].frame_count = 1;
	ev.s.slots[1].frames[0].id = 0x16;
	ev.s.slots[1].frames[0].dlc = 2;
	EXPECT_EQ(-1, lin_sched_load(self->fd, &ev, 2));
	EXPECT_EQ(EINVAL, errno);

	/* Control: the same event slot WITHOUT the co-located member loads
	 * cleanly, proving the rejection was R7 and not another fault.
	 */
	ev.s.slot_count = 1;
	EXPECT_EQ(0, lin_sched_load(self->fd, &ev, 1));
}

/* R18 (LIN 2.1 §2.3.3): a collision-resolving schedule may carry other
 * unconditional frames besides the trigger's members, and they may be of a
 * different length. Such a frame is flagged LIN_SCHED_SLOT_F_CR_EXTRA: it is
 * exempt from the members' equal-length rule. The same frame left unflagged
 * is a member, and its differing length is then rejected.
 */
TEST_F(lin_val, event_cr_extra_frame_allowed)
{
	union lin_sched_buf cr, ev;

	/* Event schedule 2: trigger 0x15, declared dlc 8, CR = sched_id 1. */
	memset(&ev, 0, sizeof(ev));
	ev.s.sched_id = 2;
	ev.s.slot_count = 1;
	ev.s.default_slot_us = LIN_SLOT_US;
	ev.s.slots[0].type = LIN_SCHED_TYPE_EVENT;
	ev.s.slots[0].frame_count = 1;
	ev.s.slots[0].cr_sched_id = 1;
	ev.s.slots[0].frames[0].id = 0x15;
	ev.s.slots[0].frames[0].dlc = 8;

	/* CR 1: member 0x16 (dlc 8, matches the trigger) + frame 0x20 (dlc 2).
	 * Unflagged, 0x20 is a member whose length disagrees with the trigger,
	 * so the event load is rejected on the equal-length rule.
	 */
	memset(&cr, 0, sizeof(cr));
	cr.s.sched_id = 1;
	cr.s.slot_count = 2;
	cr.s.default_slot_us = LIN_SLOT_US;
	cr.s.slots[0].type = LIN_SCHED_TYPE_UNCOND;
	cr.s.slots[0].frame_count = 1;
	cr.s.slots[0].frames[0].id = 0x16;
	cr.s.slots[0].frames[0].dlc = 8;
	cr.s.slots[1].type = LIN_SCHED_TYPE_UNCOND;
	cr.s.slots[1].frame_count = 1;
	cr.s.slots[1].frames[0].id = 0x20;
	cr.s.slots[1].frames[0].dlc = 2;
	ASSERT_EQ(0, lin_sched_load(self->fd, &cr, 2));
	EXPECT_EQ(-1, lin_sched_load(self->fd, &ev, 1));
	EXPECT_EQ(EINVAL, errno);

	/* Flag 0x20 as a non-member extra: its differing length is now allowed
	 * and the event schedule loads. (CR 1 is reloadable here - the failed
	 * event load above left it unreferenced.)
	 */
	cr.s.slots[1].flags = LIN_SCHED_SLOT_F_CR_EXTRA;
	ASSERT_EQ(0, lin_sched_load(self->fd, &cr, 2));
	EXPECT_EQ(0, lin_sched_load(self->fd, &ev, 1));
}

/* A slot flag is only defined on a collision-resolving extra (TYPE_UNCOND);
 * any other flag bit, or the flag on a non-UNCOND slot, is rejected.
 */
TEST_F(lin_val, slot_flags_rejected)
{
	union lin_sched_buf buf;

	/* Undefined flag bit on a plain unconditional slot. */
	mk_uncond(&buf, 0, 0x10);
	buf.s.slots[0].flags = 0x80;
	EXPECT_EQ(-1, lin_sched_load(self->fd, &buf, 1));
	EXPECT_EQ(EINVAL, errno);

	/* The CR_EXTRA flag on a non-UNCOND (sporadic) slot. */
	mk_uncond(&buf, 0, 0x10);
	buf.s.slots[0].type = LIN_SCHED_TYPE_SPORADIC;
	buf.s.slots[0].flags = LIN_SCHED_SLOT_F_CR_EXTRA;
	EXPECT_EQ(-1, lin_sched_load(self->fd, &buf, 1));
	EXPECT_EQ(EINVAL, errno);
}

/* While a sched_id is the active schedule, both re-LOAD and DELETE against it
 * are refused with EBUSY (the only way to clear it is STOP, then operate).
 */
TEST_F(lin_val, ops_busy_when_active)
{
	union lin_sched_buf buf;

	mk_uncond(&buf, 0, 0x10);
	ASSERT_EQ(0, lin_sched_load(self->fd, &buf, 1));
	ASSERT_EQ(0, lin_sched_activate(self->fd, 0));

	EXPECT_EQ(-1, lin_sched_load(self->fd, &buf, 1));
	EXPECT_EQ(EBUSY, errno);
	EXPECT_EQ(-1, lin_sched_delete(self->fd, 0));
	EXPECT_EQ(EBUSY, errno);
}

/* Operating on a sched_id that isn't loaded returns ENOENT for both
 * SCHEDULE_DELETE and SCHEDULE_ACTIVATE.
 */
TEST_F(lin_val, unloaded_sched_id_rejections)
{
	EXPECT_EQ(-1, lin_sched_delete(self->fd, 7));
	EXPECT_EQ(ENOENT, errno);

	EXPECT_EQ(-1, lin_sched_activate(self->fd, 7));
	EXPECT_EQ(ENOENT, errno);
}

/* A CR sched_id referenced by an event schedule is pinned: both DELETE and
 * re-LOAD against it are refused with EBUSY, even when the referrer is
 * inactive (the unconditional-only property must not change behind it).
 * Dropping the referrer first unblocks the delete.
 */
TEST_F(lin_val, referenced_cr_busy_ops)
{
	union lin_sched_buf cr, ev;

	mk_uncond(&cr, 1, 0x10);
	cr.s.slots[0].frames[0].dlc = 2;	/* member shares the trigger's length */
	ASSERT_EQ(0, lin_sched_load(self->fd, &cr, 1));
	mk_uncond(&ev, 2, 0x20);
	ev.s.slots[0].type = LIN_SCHED_TYPE_EVENT;
	ev.s.slots[0].frame_count = 1;
	ev.s.slots[0].frames[0].dlc = 2;
	ev.s.slots[0].cr_sched_id = 1;
	ASSERT_EQ(0, lin_sched_load(self->fd, &ev, 1));

	/* DELETE while referenced. */
	EXPECT_EQ(-1, lin_sched_delete(self->fd, 1));
	EXPECT_EQ(EBUSY, errno);

	/* Re-LOAD while referenced. */
	mk_uncond(&cr, 1, 0x11);
	EXPECT_EQ(-1, lin_sched_load(self->fd, &cr, 1));
	EXPECT_EQ(EBUSY, errno);

	/* Drop the referrer first, then the referent deletes. */
	ASSERT_EQ(0, lin_sched_delete(self->fd, 2));
	EXPECT_EQ(0, lin_sched_delete(self->fd, 1));
}

/* setsockopt admission: optlen and sched_id-range rejections that the typed
 * helpers never exercise.
 */
TEST_F(lin_val, sockopt_admission)
{
	union lin_sched_buf buf;
	int v = 0, ret;

	mk_uncond(&buf, 0, 0x10);

	/* LOAD: optlen shorter than struct lin_schedule. */
	ret = setsockopt(self->fd, SOL_LIN_RAW, LIN_RAW_SCHEDULE_LOAD, &buf, 1);
	EXPECT_EQ(-1, ret);
	EXPECT_EQ(EINVAL, errno);

	/* LOAD: optlen larger than the maximum schedule (rejected before the
	 * buffer is read).
	 */
	ret = setsockopt(self->fd, SOL_LIN_RAW, LIN_RAW_SCHEDULE_LOAD, &buf,
			 sizeof(struct lin_schedule) +
			 (LIN_SCHEDULE_SLOTS_MAX + 1) *
			 sizeof(struct lin_schedule_slot));
	EXPECT_EQ(-1, ret);
	EXPECT_EQ(EINVAL, errno);

	/* DELETE / ACTIVATE: wrong optlen. */
	ret = setsockopt(self->fd, SOL_LIN_RAW, LIN_RAW_SCHEDULE_DELETE, &v, 1);
	EXPECT_EQ(-1, ret);
	EXPECT_EQ(EINVAL, errno);
	ret = setsockopt(self->fd, SOL_LIN_RAW, LIN_RAW_SCHEDULE_ACTIVATE, &v, 1);
	EXPECT_EQ(-1, ret);
	EXPECT_EQ(EINVAL, errno);

	/* DELETE / ACTIVATE: sched_id out of range. */
	ret = lin_sched_delete(self->fd, LIN_SCHEDULES_MAX);
	EXPECT_EQ(-1, ret);
	EXPECT_EQ(EINVAL, errno);
	ret = lin_sched_activate(self->fd, LIN_SCHEDULES_MAX);
	EXPECT_EQ(-1, ret);
	EXPECT_EQ(EINVAL, errno);

	/* STOP: no-argument sockopt — non-zero optlen rejected. */
	ret = setsockopt(self->fd, SOL_LIN_RAW, LIN_RAW_SCHEDULE_STOP,
			 &v, sizeof(v));
	EXPECT_EQ(-1, ret);
	EXPECT_EQ(EINVAL, errno);
}

/* Slot timing: the core enforces the LIN 2.1 frame time budget,
 * T_Frame_Max = 1.4 * (34 + 10 * (dlc + 1)) bit times, against the
 * configured bit rate. A dedicated interface keeps the bitrate change
 * (down-only) from leaking into the shared fixture interface.
 */
TEST(slot_timing_floor)
{
	union lin_sched_buf buf;
	int ifindex, fd;

	if (lin_run("ip link add tmax0 type vlin"))
		SKIP(return, "need root and the vlin module");
	if (lin_set_bitrate(if_nametoindex("tmax0"), "vlin", 19200) ||
	    lin_run("ip link set tmax0 up")) {
		lin_run("ip link del tmax0");
		SKIP(return, "vlin bitrate or link up failed");
	}
	ifindex = if_nametoindex("tmax0");
	ASSERT_GT(ifindex, 0);
	fd = lin_open_bound(ifindex);
	ASSERT_GE(fd, 0);
	ASSERT_EQ(0, lin_master(fd, 1));

	/* DLC 8 at 19200: budget = 124 bits * 1.4 / 19200 = 9041.7 us.
	 * One microsecond under the budget is rejected, the budget
	 * itself is accepted (9042 us admits 19200 exactly).
	 */
	memset(&buf, 0, sizeof(buf));
	buf.s.sched_id = 0;
	buf.s.slot_count = 1;
	buf.s.default_slot_us = 9041;
	buf.s.slots[0].type = LIN_SCHED_TYPE_UNCOND;
	buf.s.slots[0].frame_count = 1;
	buf.s.slots[0].frames[0].id = 0x10;
	buf.s.slots[0].frames[0].dlc = 8;
	EXPECT_EQ(-1, lin_sched_load(fd, &buf, 1));
	EXPECT_EQ(EINVAL, errno);

	buf.s.default_slot_us = 9042;
	EXPECT_EQ(0, lin_sched_load(fd, &buf, 1));

	/* Per slot slot_us overrides the default and is checked alone. */
	buf.s.sched_id = 1;
	buf.s.default_slot_us = 20000;
	buf.s.slots[0].slot_us = 9041;
	EXPECT_EQ(-1, lin_sched_load(fd, &buf, 1));
	EXPECT_EQ(EINVAL, errno);

	/* Sporadic: the longest candidate governs. dlc 2 fits a 5 ms
	 * slot (4667 us budget), adding a dlc 8 candidate breaks it.
	 */
	memset(&buf, 0, sizeof(buf));
	buf.s.sched_id = 1;
	buf.s.slot_count = 1;
	buf.s.default_slot_us = 5000;
	buf.s.slots[0].type = LIN_SCHED_TYPE_SPORADIC;
	buf.s.slots[0].frame_count = 1;
	buf.s.slots[0].frames[0].id = 0x11;
	buf.s.slots[0].frames[0].dlc = 2;
	EXPECT_EQ(0, lin_sched_load(fd, &buf, 1));
	buf.s.slots[0].frame_count = 2;
	buf.s.slots[0].frames[1].id = 0x12;
	buf.s.slots[0].frames[1].dlc = 8;
	EXPECT_EQ(-1, lin_sched_load(fd, &buf, 1));
	EXPECT_EQ(EINVAL, errno);

	close(fd);
	lin_run("ip link del tmax0");
}

/* The slot timing check is complete at load: a schedule loaded before
 * any bit rate is configured activates unchecked (no wire, no
 * physics), and it CANNOT survive to an activation at a configured
 * rate, because setting the rate requires link down, down releases
 * the master role, and the release unloads every driver-loaded
 * schedule. The mandatory reload then runs the load-time check at the
 * now-known rate. This test asserts each leg of that lifecycle.
 */
TEST(slot_timing_reload_after_bitrate_change)
{
	union lin_sched_buf buf;
	int ifindex, fd;

	if (lin_run("ip link add tmax1 type vlin"))
		SKIP(return, "need root and the vlin module");
	if (lin_run("ip link set tmax1 up")) {
		lin_run("ip link del tmax1");
		SKIP(return, "link up failed");
	}
	ifindex = if_nametoindex("tmax1");
	ASSERT_GT(ifindex, 0);
	fd = lin_open_bound(ifindex);
	ASSERT_GE(fd, 0);
	ASSERT_EQ(0, lin_master(fd, 1));

	/* No bitrate configured: an infeasible-at-19200 slot loads and
	 * activates, there is no rate to be infeasible against.
	 */
	memset(&buf, 0, sizeof(buf));
	buf.s.sched_id = 0;
	buf.s.slot_count = 1;
	buf.s.default_slot_us = 5000;
	buf.s.slots[0].type = LIN_SCHED_TYPE_UNCOND;
	buf.s.slots[0].frame_count = 1;
	buf.s.slots[0].frames[0].id = 0x10;
	buf.s.slots[0].frames[0].dlc = 8;
	ASSERT_EQ(0, lin_sched_load(fd, &buf, 1));
	ASSERT_EQ(0, lin_sched_activate(fd, 0));
	ASSERT_EQ(0, lin_sched_stop(fd));

	/* Configure 19200 (down only). Down forcibly releases the
	 * master role, and the release unloads the driver's schedules.
	 */
	ASSERT_EQ(0, lin_run("ip link set tmax1 down"));
	ASSERT_EQ(0, lin_set_bitrate(ifindex, "vlin", 19200));
	ASSERT_EQ(0, lin_run("ip link set tmax1 up"));

	/* The role is free again and the old schedule is gone from the
	 * driver: activation without a reload is ENOENT, which is what
	 * makes the load-time timing check complete.
	 */
	ASSERT_EQ(0, lin_master(fd, 1));
	EXPECT_EQ(-1, lin_sched_activate(fd, 0));
	EXPECT_EQ(ENOENT, errno);

	/* The mandatory reload meets the check at the configured rate. */
	EXPECT_EQ(-1, lin_sched_load(fd, &buf, 1));
	EXPECT_EQ(EINVAL, errno);

	close(fd);
	lin_run("ip link del tmax1");
}

TEST_HARNESS_MAIN
