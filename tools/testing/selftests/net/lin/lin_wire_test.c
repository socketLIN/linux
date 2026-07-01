// SPDX-License-Identifier: GPL-2.0
/*
 * PF_LIN selftests: on-wire functionality between two real LIN
 * interfaces on the same physical bus.
 *
 * Unlike the rest of the suite, these tests need two LIN-capable
 * interfaces connected via proper LIN transceivers to a shared bus.
 * They are gated by LIN_DUT_IFNAME and LIN_PEER_IFNAME environment
 * variables; without both set the fixtures SKIP cleanly so a routine
 * `make run_tests` invocation without wired hardware stays green. The
 * event-collision fixture additionally needs a third node named by
 * LIN_PEER2_IFNAME and SKIPs without it.
 *
 * Wiring assumed:
 *   - Both UARTs are wired to the same LIN bus through LIN-spec
 *     transceivers (TJA1020 / MCP2003B / SIT1027 / equivalent).
 *   - 1k pull-up to +12V is present on the bus side.
 *   - Both interfaces are already up at the same bit rate.
 *
 * Role convention: the DUT plays the role under test in each fixture;
 * the PEER is the observer / support node. A test failure points at
 * the DUT's implementation of that role, not the peer's.
 *
 * Scope: these tests verify on-wire *driver* behaviour — the byte
 * protocol (break / sync / PID / checksum), real receive timing, and
 * the receiver re-syncing after each break — not LIN core logic
 * (filters, the checksum algorithm, subscription dispatch, schedule
 * policy), which the vlin software-interface tests already cover
 * without needing hardware.
 *
 * The data-path tests run a sustained load rather than a single frame.
 * The corruption mode that bit this driver — a post-break sync
 * mis-sample — is per-frame and intermittent, so a one-frame check
 * passes on luck (the original tests asserted a single recv). Requiring
 * a long run to arrive intact is what actually exercises the re-sync
 * path; see the LIN_WIRE_VOL_* notes below.
 *
 * Frame types covered: unconditional, plus the NO_RESPONSE error path
 * (the one bus error two nodes can stage naturally). Sporadic,
 * event-triggered, diagnostic transport, and the auto-sleep /
 * wakeup-failed power-state variants are deferred.
 */
#include "lin_harness.h"

#include <linux/lin/error.h>

#define LIN_WIRE_SLOT_US	50000		/* 50 ms */
#define LIN_WIRE_RECV_MS	500		/* generous: ≥ 10 cycles at 50 ms */
#define LIN_WIRE_SILENT_MS	100
#define LIN_WIRE_EVENT_TRIES	16		/* event-collision poll attempts: two
						 * software slaves overlap with high
						 * probability per poll at dlc=8, so a
						 * single re-dirtying loop converges
						 * fast; the cap just bounds a stuck run
						 */

#define LIN_WIRE_ID_MASTER_PUB	0x05		/* DUT-master + DUT-publisher */
#define LIN_WIRE_ID_SLAVE_PUB	0x10		/* DUT-slave + PEER-master */
#define LIN_WIRE_ID_NORESP	0x20		/* master polls it; nobody publishes */
#define LIN_WIRE_ID_EVENT_TRIG	0x15		/* event-triggered poll header */
#define LIN_WIRE_ID_EVENT_MEMBER 0x16		/* unconditional member of the trigger */
#define LIN_WIRE_ID_EVENT_MEMBER2 0x17		/* second member (third-node collision) */
/* Event responses must carry the member's protected ID in data[0] (LIN 2.1,
 * enforced at publish). These are the on-wire PIDs of the two members.
 */
#define LIN_WIRE_PID_EVENT_MEMBER  0xD6		/* lin_pid(LIN_WIRE_ID_EVENT_MEMBER) */
#define LIN_WIRE_PID_EVENT_MEMBER2 0x97		/* lin_pid(LIN_WIRE_ID_EVENT_MEMBER2) */
#define LIN_WIRE_ID_SPOR_A	0x18		/* sporadic slot member, priority 0 */
#define LIN_WIRE_ID_SPOR_B	0x19		/* sporadic slot member, priority 1 */

/*
 * Sustained-load parameters. Fire LIN_WIRE_VOL_N frames at a tight slot
 * and require *every* one to arrive intact. The slot (30 ms) is short
 * enough to keep the run quick yet comfortably fits an 8-byte frame at
 * 19200 (~7-12 ms) plus the slave response gap. The per-frame receive
 * window sits between one and two slots: a clean frame arrives within a
 * slot, but a dropped one opens a two-slot gap that trips the timeout,
 * so a silent drop fails the test instead of being papered over by the
 * next schedule cycle. (Corruption that is still delivered is caught by
 * the per-frame data/flags check regardless of timing.) N and the slot
 * are the knobs to turn for more sensitivity or a shorter run.
 */
#define LIN_WIRE_VOL_N		100
#define LIN_WIRE_VOL_SLOT_US	10000		/* 10 ms */
#define LIN_WIRE_VOL_GAP_MS	50		/* > 1 slot, < 2 slots */

/* Live-update test: after changing a published response mid-schedule,
 * tolerate up to LIN_WIRE_UPD_GRACE in-flight frames still carrying the
 * old payload (the update can land just after a fire, and a few frames
 * may already be queued), then require the new payload to appear and
 * hold for LIN_WIRE_UPD_HOLD frames — proving the driver re-reads its
 * response cache every cycle rather than latching the first value.
 */
#define LIN_WIRE_UPD_GRACE	12
#define LIN_WIRE_UPD_HOLD	20

/* Tallies from a sustained-load collection: clean frames matching the
 * expected (id, data, len); frames delivered but wrong; error frames;
 * and whether a receive timed out before @n frames (a delivery gap, the
 * fingerprint of a dropped frame). The caller asserts the verdict.
 */
struct lin_vol {
	int got;
	int bad;
	int errs;
	int gap;
};

static struct lin_vol lin_collect(int fd, __u8 id, const __u8 *data,
				  __u8 len, int n)
{
	struct lin_vol v = {};
	struct lin_frame f;
	int i;

	for (i = 0; i < n; i++) {
		/* The first frame waits out schedule-activation latency; the
		 * rest get the tight inter-frame window so a drop surfaces.
		 */
		int ms = (i == 0) ? LIN_WIRE_RECV_MS : LIN_WIRE_VOL_GAP_MS;

		if (lin_recv(fd, &f, ms) != 1) {
			v.gap = 1;
			break;
		}
		if (f.flags & LIN_F_ERR)
			v.errs++;
		else if (f.lin_id != id || f.len != len ||
			 memcmp(f.data, data, len))
			v.bad++;
		else
			v.got++;
	}
	return v;
}

/* Consume any frames already queued on @fd, returning once the bus has
 * been quiet for LIN_WIRE_SILENT_MS — used to clear one phase's backlog
 * before the next phase's payload starts.
 */
static void lin_drain(int fd)
{
	struct lin_frame f;

	while (lin_recv(fd, &f, LIN_WIRE_SILENT_MS) == 1)
		;
}

/* Verdict of a live-update check; see lin_check_update(). */
struct lin_upd {
	int pre;	/* clean @d1 frames seen before the update */
	int wrote;	/* the update write() succeeded */
	int switched;	/* @d2 appeared on the wire */
	int held;	/* consecutive @d2 frames after the switch */
	int errs;	/* error frames */
	int garbage;	/* frames that were neither @d1 nor @d2 */
	int gap;	/* a receive timed out (delivery gap) */
};

/* With a slot already running @d1, confirm @d1 is live on @obs, update
 * the response on @pub to @d2, then require @d2 to appear within the
 * grace window and hold. Direction-agnostic: the caller arranges who
 * drives the schedule (master self-emit, or peer poll of a slave), the
 * DUT is always @pub and the observer always @obs. The caller asserts
 * the returned tally.
 */
static struct lin_upd lin_check_update(int obs, int pub, __u8 id,
				       const __u8 *d1, const __u8 *d2, __u8 len)
{
	struct lin_upd r = {};
	struct lin_frame f;
	int i;

	for (i = 0; i < 5; i++) {
		if (lin_recv(obs, &f, LIN_WIRE_RECV_MS) != 1) {
			r.gap = 1;
			return r;
		}
		if (f.flags & LIN_F_ERR)
			r.errs++;
		else if (f.lin_id != id || f.len != len ||
			 memcmp(f.data, d1, len))
			r.garbage++;
		else
			r.pre++;
	}

	r.wrote = lin_write(pub, id, d2, len, 0) > 0;

	/* @d2 must appear within a bounded run; pre-switch frames must still
	 * be the clean old payload, not garbage.
	 */
	for (i = 0; i < LIN_WIRE_UPD_GRACE; i++) {
		if (lin_recv(obs, &f, LIN_WIRE_VOL_GAP_MS) != 1) {
			r.gap = 1;
			return r;
		}
		if (f.flags & LIN_F_ERR) {
			r.errs++;
			continue;
		}
		if (!memcmp(f.data, d2, len)) {
			r.switched = 1;
			break;
		}
		if (memcmp(f.data, d1, len))
			r.garbage++;
	}

	/* ...and it must hold, not revert — the cache is re-read each emit. */
	for (i = 0; r.switched && i < LIN_WIRE_UPD_HOLD; i++) {
		if (lin_recv(obs, &f, LIN_WIRE_VOL_GAP_MS) != 1) {
			r.gap = 1;
			break;
		}
		if (f.flags & LIN_F_ERR)
			r.errs++;
		else if (memcmp(f.data, d2, len))
			r.garbage++;
		else
			r.held++;
	}
	return r;
}

/* Load the two schedules an event-triggered frame needs onto @fd: a
 * collision-resolving schedule (sched_id @cr) with one unconditional slot
 * for @member, then an event schedule (sched_id @ev) whose single event slot
 * polls @trig and names @cr. The event frame's DLC (@dlc) and classic
 * checksum are declared so the master sizes and validates the member's
 * response (members share the event frame's class). Loaded actively by a
 * master and passively by a slave alike. Returns 0, or the first failing
 * sockopt's negative-mapped result.
 */
static int lin_load_event_pair(int fd, int cr, int ev, __u8 trig,
			       __u8 member, __u8 dlc)
{
	union lin_sched_buf b = {};
	int rc;

	b.s.sched_id = cr;
	b.s.slot_count = 1;
	b.s.default_slot_us = LIN_WIRE_SLOT_US;
	b.s.slots[0].type = LIN_SCHED_TYPE_UNCOND;
	b.s.slots[0].frame_count = 1;
	b.s.slots[0].frames[0].id = member;
	b.s.slots[0].frames[0].dlc = dlc;
	rc = lin_sched_load(fd, &b, 1);
	if (rc)
		return rc;

	memset(&b, 0, sizeof(b));
	b.s.sched_id = ev;
	b.s.slot_count = 1;
	b.s.default_slot_us = LIN_WIRE_SLOT_US;
	b.s.slots[0].type = LIN_SCHED_TYPE_EVENT;
	b.s.slots[0].frame_count = 1;
	b.s.slots[0].cr_sched_id = cr;
	b.s.slots[0].frames[0].id = trig;
	b.s.slots[0].frames[0].dlc = dlc;
	return lin_sched_load(fd, &b, 1);
}

/* Master-side variant of lin_load_event_pair for a trigger with two members:
 * a collision-resolving schedule (sched_id @cr) that polls @member_a then
 * @member_b as unconditional slots, and an event schedule (sched_id @ev) whose
 * single event slot polls @trig and names @cr. When two slaves answer @trig at
 * once the garbled response diverts the master through @cr, which reads each
 * member out in slot order. Members share the event frame's @dlc and class.
 * Returns 0, or the first failing sockopt's negative-mapped result.
 */
static int lin_load_event_cr2(int fd, int cr, int ev, __u8 trig,
			      __u8 member_a, __u8 member_b, __u8 dlc)
{
	union lin_sched_buf b = {};
	int rc;

	b.s.sched_id = cr;
	b.s.slot_count = 2;
	b.s.default_slot_us = LIN_WIRE_SLOT_US;
	b.s.slots[0].type = LIN_SCHED_TYPE_UNCOND;
	b.s.slots[0].frame_count = 1;
	b.s.slots[0].frames[0].id = member_a;
	b.s.slots[0].frames[0].dlc = dlc;
	b.s.slots[1].type = LIN_SCHED_TYPE_UNCOND;
	b.s.slots[1].frame_count = 1;
	b.s.slots[1].frames[0].id = member_b;
	b.s.slots[1].frames[0].dlc = dlc;
	/* Size the payload by the declared slot count (2 here) — passing a
	 * fixed 1 would under-size the buffer and the validator rejects the
	 * slot_count/length mismatch with -EINVAL.
	 */
	rc = lin_sched_load(fd, &b, b.s.slot_count);
	if (rc)
		return rc;

	memset(&b, 0, sizeof(b));
	b.s.sched_id = ev;
	b.s.slot_count = 1;
	b.s.default_slot_us = LIN_WIRE_SLOT_US;
	b.s.slots[0].type = LIN_SCHED_TYPE_EVENT;
	b.s.slots[0].frame_count = 1;
	b.s.slots[0].cr_sched_id = cr;
	b.s.slots[0].frames[0].id = trig;
	b.s.slots[0].frames[0].dlc = dlc;
	return lin_sched_load(fd, &b, 1);
}

/* Like lin_load_event_pair but the CR schedule also carries a non-member
 * extra frame (@extra, length @extra_dlc) flagged LIN_SCHED_SLOT_F_CR_EXTRA:
 * additional traffic polled during resolution, of a deliberately different
 * length than the member. A slave must never answer the trigger with it.
 */
static int lin_load_event_pair_extra(int fd, int cr, int ev, __u8 trig,
				     __u8 member, __u8 dlc,
				     __u8 extra, __u8 extra_dlc)
{
	union lin_sched_buf b = {};
	int rc;

	b.s.sched_id = cr;
	b.s.slot_count = 2;
	b.s.default_slot_us = LIN_WIRE_SLOT_US;
	b.s.slots[0].type = LIN_SCHED_TYPE_UNCOND;
	b.s.slots[0].frame_count = 1;
	b.s.slots[0].frames[0].id = member;
	b.s.slots[0].frames[0].dlc = dlc;
	b.s.slots[1].type = LIN_SCHED_TYPE_UNCOND;
	b.s.slots[1].flags = LIN_SCHED_SLOT_F_CR_EXTRA;
	b.s.slots[1].frame_count = 1;
	b.s.slots[1].frames[0].id = extra;
	b.s.slots[1].frames[0].dlc = extra_dlc;
	rc = lin_sched_load(fd, &b, b.s.slot_count);
	if (rc)
		return rc;

	memset(&b, 0, sizeof(b));
	b.s.sched_id = ev;
	b.s.slot_count = 1;
	b.s.default_slot_us = LIN_WIRE_SLOT_US;
	b.s.slots[0].type = LIN_SCHED_TYPE_EVENT;
	b.s.slots[0].frame_count = 1;
	b.s.slots[0].cr_sched_id = cr;
	b.s.slots[0].frames[0].id = trig;
	b.s.slots[0].frames[0].dlc = dlc;
	return lin_sched_load(fd, &b, 1);
}

/* ------------------------------------------------------------------ *
 *  master + publisher: DUT runs a schedule for an ID it owns the
 *  response for. PEER observes via LIN_RAW_FILTER and should receive
 *  the complete frame within the recv window.
 * ------------------------------------------------------------------ */

FIXTURE(lin_wire_master) {
	int dut_ifindex;
	int peer_ifindex;
	int dut;	/* master + publisher */
	int peer;	/* subscriber */
};

FIXTURE_SETUP(lin_wire_master)
{
	LIN_REQUIRE_WIRE_PAIR(self->dut_ifindex, self->peer_ifindex);

	self->dut = lin_open_bound(self->dut_ifindex);
	ASSERT_GE(self->dut, 0);
	self->peer = lin_open_bound(self->peer_ifindex);
	ASSERT_GE(self->peer, 0);

	ASSERT_EQ(0, lin_master(self->dut, 1));
}

FIXTURE_TEARDOWN(lin_wire_master)
{
	if (self->dut > 0)
		close(self->dut);
	if (self->peer > 0)
		close(self->peer);
}

TEST_F(lin_wire_master, dut_publishes_and_schedules)
{
	union lin_sched_buf buf = {};
	struct lin_filter flt = {
		.lin_id    = LIN_WIRE_ID_MASTER_PUB,
		.id_mask   = LIN_ID_MASK,
	};
	__u8 data[8] = { 0xA1, 0xA2, 0xA3, 0xA4, 0xA5, 0xA6, 0xA7, 0xA8 };
	struct lin_vol v;

	/* PEER side: filter for the test ID so we can recv-timeout
	 * without burning through every frame on the bus.
	 */
	ASSERT_EQ(0, lin_set_filter(self->peer, &flt, 1));

	/* DUT side: schedule a single uncond slot pinning the response shape
	 * (description first — the slot's dlc/class is the description the publish
	 * must match), then own the response before activating.
	 */
	buf.s.slot_count = 1;
	buf.s.default_slot_us = LIN_WIRE_VOL_SLOT_US;
	buf.s.slots[0].type = LIN_SCHED_TYPE_UNCOND;
	buf.s.slots[0].frame_count = 1;
	buf.s.slots[0].frames[0].id = LIN_WIRE_ID_MASTER_PUB;
	buf.s.slots[0].frames[0].dlc = sizeof(data);
	ASSERT_EQ(0, lin_sched_load(self->dut, &buf, 1));
	ASSERT_EQ(0, lin_publish(self->dut, LIN_WIRE_ID_MASTER_PUB,
				 data, sizeof(data), 0));
	ASSERT_EQ(0, lin_sched_activate(self->dut, 0));

	/* Sustained wire round-trip: every one of LIN_WIRE_VOL_N headers the
	 * DUT emits must reach the PEER intact. A corrupt or dropped frame —
	 * the post-break re-sync failure mode — fails here where the old
	 * single-frame check would have passed on the first good one.
	 */
	v = lin_collect(self->peer, LIN_WIRE_ID_MASTER_PUB, data,
			sizeof(data), LIN_WIRE_VOL_N);
	EXPECT_EQ(0, v.gap);
	EXPECT_EQ(0, v.errs);
	EXPECT_EQ(0, v.bad);
	EXPECT_EQ(LIN_WIRE_VOL_N, v.got);

	(void)lin_sched_stop(self->dut);
}

/* Updating a response already in the running schedule must reach the
 * wire in *both* roles the DUT can play. The driver caches the response
 * in lin-dev resp.c and must re-read it on every emit, whether that
 * emit is its own schedule firing (master) or a reply to a polled header
 * (slave). Those are distinct read sites (lin_resp_consume vs
 * lin_resp_get), and vlin, with its own response table, exercises
 * neither. The update goes through write() (the data-plane upsert),
 * LIN_RAW_PUBLISH reaches the same driver set_response op.
 */
TEST_F(lin_wire_master, dut_reflects_response_updates)
{
	union lin_sched_buf buf = {};
	struct lin_filter flt = {
		.lin_id    = LIN_WIRE_ID_MASTER_PUB,
		.id_mask   = LIN_ID_MASK,
	};
	__u8 m1[8] = { 0xA1, 0xA2, 0xA3, 0xA4, 0xA5, 0xA6, 0xA7, 0xA8 };
	__u8 m2[8] = { 0xB1, 0xB2, 0xB3, 0xB4, 0xB5, 0xB6, 0xB7, 0xB8 };
	__u8 s1[8] = { 0xC1, 0xC2, 0xC3, 0xC4, 0xC5, 0xC6, 0xC7, 0xC8 };
	__u8 s2[8] = { 0xD1, 0xD2, 0xD3, 0xD4, 0xD5, 0xD6, 0xD7, 0xD8 };
	struct lin_upd u;

	ASSERT_EQ(0, lin_set_filter(self->peer, &flt, 1));

	buf.s.slot_count = 1;
	buf.s.default_slot_us = LIN_WIRE_VOL_SLOT_US;
	buf.s.slots[0].type = LIN_SCHED_TYPE_UNCOND;
	buf.s.slots[0].frame_count = 1;
	buf.s.slots[0].frames[0].id = LIN_WIRE_ID_MASTER_PUB;
	buf.s.slots[0].frames[0].dlc = sizeof(m1);	/* pins the publish shape */

	/* Master direction: the DUT (master, per the fixture) drives its own
	 * schedule and updates the response it publishes for the slot it
	 * fires — the snapshot-for-emit read path. The load precedes the
	 * publish: the response claim needs the slot's pinned description.
	 */
	ASSERT_EQ(0, lin_sched_load(self->dut, &buf, 1));
	ASSERT_EQ(0, lin_publish(self->dut, LIN_WIRE_ID_MASTER_PUB,
				 m1, sizeof(m1), 0));
	ASSERT_EQ(0, lin_sched_activate(self->dut, 0));

	u = lin_check_update(self->peer, self->dut, LIN_WIRE_ID_MASTER_PUB,
			     m1, m2, sizeof(m1));
	EXPECT_EQ(0, u.gap);
	EXPECT_EQ(0, u.errs);
	EXPECT_EQ(0, u.garbage);
	EXPECT_EQ(5, u.pre);
	EXPECT_TRUE(u.wrote);
	EXPECT_TRUE(u.switched);
	EXPECT_EQ(LIN_WIRE_UPD_HOLD, u.held);

	/* Hand the bus over, clearing the master-direction backlog first. */
	ASSERT_EQ(0, lin_sched_stop(self->dut));
	lin_drain(self->peer);
	ASSERT_EQ(0, lin_master(self->dut, 0));

	/* Slave direction: the PEER masters and polls the ID, the DUT serves
	 * (and updates) its response from the slave-respond read path
	 * (lin_resp_get on header receive). Dropping the master role
	 * force-released the DUT's driver-loaded schedule (and with it the
	 * description and the publish it pinned) so the DUT re-establishes
	 * both: a passive description load, then the re-publish.
	 */
	ASSERT_EQ(0, lin_master(self->peer, 1));
	ASSERT_EQ(0, lin_desc_uncond(self->dut, 15, LIN_WIRE_ID_MASTER_PUB,
					 sizeof(s1), 0));
	ASSERT_EQ(0, lin_publish(self->dut, LIN_WIRE_ID_MASTER_PUB,
				 s1, sizeof(s1), 0));
	buf.s.slots[0].frames[0].dlc = sizeof(s1);	/* master sizes the reply */
	ASSERT_EQ(0, lin_sched_load(self->peer, &buf, 1));
	ASSERT_EQ(0, lin_sched_activate(self->peer, 0));

	u = lin_check_update(self->peer, self->dut, LIN_WIRE_ID_MASTER_PUB,
			     s1, s2, sizeof(s1));
	EXPECT_EQ(0, u.gap);
	EXPECT_EQ(0, u.errs);
	EXPECT_EQ(0, u.garbage);
	EXPECT_EQ(5, u.pre);
	EXPECT_TRUE(u.wrote);
	EXPECT_TRUE(u.switched);
	EXPECT_EQ(LIN_WIRE_UPD_HOLD, u.held);

	ASSERT_EQ(0, lin_sched_stop(self->peer));
	ASSERT_EQ(0, lin_master(self->peer, 0));
}

/* ------------------------------------------------------------------ *
 *  slave + publisher: DUT publishes for an ID without claiming the
 *  master role. PEER claims master and schedules a slot for that ID;
 *  when the PEER fires the header on the wire, DUT must deliver its
 *  response in time for the PEER's RX to see a complete frame.
 *
 *  This is the timing-tight case: between the PEER's header arriving
 *  on the DUT's UART and the DUT putting its response on the bus is
 *  the LIN spec's inter-byte response gap. A failure here points at
 *  DUT's publisher-response generation latency.
 * ------------------------------------------------------------------ */

FIXTURE(lin_wire_slave) {
	int dut_ifindex;
	int peer_ifindex;
	__u32 dut_caps;
	int dut;	/* publisher (no master claim) */
	int peer;	/* master + observer */
};

FIXTURE_SETUP(lin_wire_slave)
{
	LIN_REQUIRE_WIRE_PAIR(self->dut_ifindex, self->peer_ifindex);
	ASSERT_EQ(0, lin_query_caps(self->dut_ifindex, &self->dut_caps));

	self->dut = lin_open_bound(self->dut_ifindex);
	ASSERT_GE(self->dut, 0);
	self->peer = lin_open_bound(self->peer_ifindex);
	ASSERT_GE(self->peer, 0);

	ASSERT_EQ(0, lin_master(self->peer, 1));
}

FIXTURE_TEARDOWN(lin_wire_slave)
{
	if (self->dut > 0)
		close(self->dut);
	if (self->peer > 0)
		close(self->peer);
}

TEST_F(lin_wire_slave, dut_publishes_response_to_peer_master)
{
	union lin_sched_buf buf = {};
	struct lin_filter flt = {
		.lin_id    = LIN_WIRE_ID_SLAVE_PUB,
		.id_mask   = LIN_ID_MASK,
	};
	__u8 data[8] = { 0xB1, 0xB2, 0xB3, 0xB4, 0xB5, 0xB6, 0xB7, 0xB8 };
	struct lin_vol v;

	/* The DUT slave-publishes: it must meet the spec's header-RX ->
	 * response-TX window, which its UART advertises (per-attach FIFO
	 * probe) as LIN_CAP_PUB_SLAVE. A rig whose DUT port can only master
	 * or observe (e.g. AX99100 - its receiver cannot re-sync on
	 * spec-minimum breaks) skips this test.
	 */
	LIN_SKIP_UNLESS_CAP(self->dut_caps, LIN_CAP_PUB_SLAVE);

	/* DUT side: register publisher; no master claim. Description first: a
	 * passive one-slot load (high sched_id) pins the (id, dlc, class)
	 * shape the publish must match.
	 */
	ASSERT_EQ(0, lin_desc_uncond(self->dut, 15, LIN_WIRE_ID_SLAVE_PUB,
					 sizeof(data), 0));
	ASSERT_EQ(0, lin_publish(self->dut, LIN_WIRE_ID_SLAVE_PUB,
				 data, sizeof(data), 0));

	/* PEER side: filter, then schedule polling that ID. */
	ASSERT_EQ(0, lin_set_filter(self->peer, &flt, 1));

	buf.s.slot_count = 1;
	buf.s.default_slot_us = LIN_WIRE_VOL_SLOT_US;
	buf.s.slots[0].type = LIN_SCHED_TYPE_UNCOND;
	buf.s.slots[0].frame_count = 1;
	buf.s.slots[0].frames[0].id = LIN_WIRE_ID_SLAVE_PUB;
	/* The PEER polls an ID it does not publish; declare the DUT's
	 * response length (per the LDF) so the master sizes and validates
	 * the slave response correctly.
	 */
	buf.s.slots[0].frames[0].dlc = sizeof(data);
	ASSERT_EQ(0, lin_sched_load(self->peer, &buf, 1));
	ASSERT_EQ(0, lin_sched_activate(self->peer, 0));

	/* Sustained round-trip across the timing-tight slave path: PEER
	 * header -> DUT response -> PEER RX, LIN_WIRE_VOL_N times. Every
	 * response must come back intact; this is where a flaky response
	 * gap or a re-sync drop on the DUT's reply shows up.
	 */
	v = lin_collect(self->peer, LIN_WIRE_ID_SLAVE_PUB, data,
			sizeof(data), LIN_WIRE_VOL_N);
	EXPECT_EQ(0, v.gap);
	EXPECT_EQ(0, v.errs);
	EXPECT_EQ(0, v.bad);
	EXPECT_EQ(LIN_WIRE_VOL_N, v.got);

	(void)lin_sched_stop(self->peer);
}

/* ------------------------------------------------------------------ *
 *  wakeup + sleep: the DUT drives the bus power state and the PEER, a
 *  passive observer on the same wire, reflects it. A dominant pulse is
 *  reported as a wakeup only while a node is asleep — during normal
 *  traffic it is the front of a header — so the test first sleeps the
 *  bus with a go-to-sleep command, which is what arms wakeup detection,
 *  and only then wakes it.
 *
 *  Both sides must advertise LIN_CAP_WAKEUP; the DUT must hold the
 *  master role to emit the go-to-sleep command. If either side lacks
 *  the cap the test SKIPs.
 * ------------------------------------------------------------------ */

FIXTURE(lin_wire_wake) {
	int dut_ifindex;
	int peer_ifindex;
	__u32 dut_caps;
	__u32 peer_caps;
	int dut;	/* master: sleeps then wakes the bus */
	int peer;	/* observer */
};

FIXTURE_SETUP(lin_wire_wake)
{
	LIN_REQUIRE_WIRE_PAIR(self->dut_ifindex, self->peer_ifindex);
	ASSERT_EQ(0, lin_query_caps(self->dut_ifindex, &self->dut_caps));
	ASSERT_EQ(0, lin_query_caps(self->peer_ifindex, &self->peer_caps));

	self->dut = lin_open_bound(self->dut_ifindex);
	ASSERT_GE(self->dut, 0);
	self->peer = lin_open_bound(self->peer_ifindex);
	ASSERT_GE(self->peer, 0);
}

FIXTURE_TEARDOWN(lin_wire_wake)
{
	if (self->dut > 0)
		close(self->dut);
	if (self->peer > 0)
		close(self->peer);
}

TEST_F(lin_wire_wake, dut_wakes_sleeping_peer)
{
	struct lin_frame f;
	int peer_sleep, peer_wake;

	LIN_SKIP_UNLESS_CAP(self->dut_caps, LIN_CAP_WAKEUP);
	LIN_SKIP_UNLESS_CAP(self->peer_caps, LIN_CAP_WAKEUP);

	/* PEER observes the two transitions on dedicated, isolated sockets
	 * (default data filter cleared so only the state events arrive).
	 */
	peer_sleep = lin_open_bound(self->peer_ifindex);
	peer_wake = lin_open_bound(self->peer_ifindex);
	ASSERT_GE(peer_sleep, 0);
	ASSERT_GE(peer_wake, 0);
	ASSERT_EQ(0, lin_clear_filter(peer_sleep));
	ASSERT_EQ(0, lin_clear_filter(peer_wake));
	ASSERT_EQ(0, lin_setopt_int(peer_sleep, LIN_RAW_SLEEP_FILTER, 1));
	ASSERT_EQ(0, lin_setopt_int(peer_wake, LIN_RAW_WAKEUP_FILTER, 1));

	/* DUT must master the bus to emit the go-to-sleep command. */
	ASSERT_EQ(0, lin_master(self->dut, 1));

	/* Sleep the bus: the command crosses the wire, and the PEER — having
	 * received and recognised it — enters SLEEP, arming its wakeup
	 * detection. The PEER's LIN_F_SLEEP is the synchronisation point.
	 */
	ASSERT_EQ(0, lin_sleep(self->dut));
	ASSERT_EQ(1, lin_recv(peer_sleep, &f, LIN_WIRE_RECV_MS));
	EXPECT_NE(0, f.flags & LIN_F_SLEEP);
	EXPECT_EQ(LIN_ID_NONE, f.lin_id);

	/* Wake it: the DUT's pulse reaches the now-sleeping PEER, which
	 * reports the wakeup. This is the wire round-trip the state gate
	 * makes meaningful — a pulse on a sleeping bus.
	 */
	ASSERT_EQ(0, lin_wakeup(self->dut));
	ASSERT_EQ(1, lin_recv(peer_wake, &f, LIN_WIRE_RECV_MS));
	EXPECT_NE(0, f.flags & LIN_F_WAKEUP);
	EXPECT_EQ(LIN_ID_NONE, f.lin_id);

	close(peer_sleep);
	close(peer_wake);
}

/* ------------------------------------------------------------------ *
 *  error reporting: the driver must surface the bus error conditions
 *  its receive path detects. The one a two-node bus can stage
 *  naturally is NO_RESPONSE — the DUT masters the bus and schedules a
 *  header for an ID nobody publishes; the response slot stays silent
 *  and the DUT's real receive timeout must synthesise a LIN_F_ERR /
 *  LIN_ERR_NO_RESPONSE frame on that ID. This exercises the driver's
 *  timeout-on-silence path, which the vlin (cooked) tests cannot reach.
 * ------------------------------------------------------------------ */

FIXTURE(lin_wire_error) {
	int dut_ifindex;
	int peer_ifindex;
	int dut;	/* master polling an unpublished ID */
	int peer;	/* present, but publishes nothing */
};

FIXTURE_SETUP(lin_wire_error)
{
	LIN_REQUIRE_WIRE_PAIR(self->dut_ifindex, self->peer_ifindex);

	self->dut = lin_open_bound(self->dut_ifindex);
	ASSERT_GE(self->dut, 0);
	self->peer = lin_open_bound(self->peer_ifindex);
	ASSERT_GE(self->peer, 0);

	ASSERT_EQ(0, lin_master(self->dut, 1));
}

FIXTURE_TEARDOWN(lin_wire_error)
{
	if (self->dut > 0)
		close(self->dut);
	if (self->peer > 0)
		close(self->peer);
}

TEST_F(lin_wire_error, dut_reports_no_response)
{
	union lin_sched_buf buf = {};
	struct lin_frame f;

	/* Subscribe the DUT to error frames; clear the data filter so the
	 * error event is the only thing that can arrive.
	 */
	ASSERT_EQ(0, lin_clear_filter(self->dut));
	ASSERT_EQ(0, lin_err_filter(self->dut, LIN_ERR_NO_RESPONSE));

	/* Poll an ID neither node publishes, declaring a response length so
	 * the master opens a response slot (and then times it out).
	 */
	buf.s.slot_count = 1;
	buf.s.default_slot_us = LIN_WIRE_SLOT_US;
	buf.s.slots[0].type = LIN_SCHED_TYPE_UNCOND;
	buf.s.slots[0].frame_count = 1;
	buf.s.slots[0].frames[0].id = LIN_WIRE_ID_NORESP;
	buf.s.slots[0].frames[0].dlc = 8;
	ASSERT_EQ(0, lin_sched_load(self->dut, &buf, 1));
	ASSERT_EQ(0, lin_sched_activate(self->dut, 0));

	/* The unanswered header must surface as a NO_RESPONSE error frame
	 * tagged with the polled ID.
	 */
	ASSERT_EQ(1, lin_recv(self->dut, &f, LIN_WIRE_RECV_MS));
	EXPECT_NE(0, f.flags & LIN_F_ERR);
	EXPECT_NE(0, f.err_mask & LIN_ERR_NO_RESPONSE);
	EXPECT_EQ(LIN_WIRE_ID_NORESP, f.lin_id);

	(void)lin_sched_stop(self->dut);
}

/* Master-strict checksum: the DUT masters and polls an ID whose response
 * the PEER (a slave) supplies with the *enhanced* checksum, while the
 * DUT's schedule declares *classic* for that slot. A spec-conformant
 * master knows the model from its LDF, so the mismatched response must be
 * rejected as LIN_ERR_CHECKSUM rather than permissively auto-detected.
 *
 * (The other two new error classes can't be staged on a clean two-node
 * bus: a bad-parity PID needs a transmitter that emits one — the driver
 * always computes correct parity — and an overrun needs the host RX path
 * to fall behind, neither of which a test can provoke deterministically.)
 */
TEST_F(lin_wire_error, dut_reports_checksum_mismatch)
{
	union lin_sched_buf buf = {};
	__u8 data[8] = { 0xE1, 0xE2, 0xE3, 0xE4, 0xE5, 0xE6, 0xE7, 0xE8 };
	struct lin_frame f;

	ASSERT_EQ(0, lin_clear_filter(self->dut));
	ASSERT_EQ(0, lin_err_filter(self->dut, LIN_ERR_CHECKSUM));

	/* PEER publishes the response with the enhanced checksum model, under
	 * a passive description (high sched_id) pinning that shape on its own
	 * node. The DUT's classic declaration lives on the DUT's interface,
	 * so the two nodes' descriptions legitimately disagree — that mismatch
	 * IS the test.
	 */
	ASSERT_EQ(0, lin_desc_uncond(self->peer, 15, LIN_WIRE_ID_SLAVE_PUB,
					 sizeof(data), 1 /* enhanced */));
	ASSERT_EQ(0, lin_publish(self->peer, LIN_WIRE_ID_SLAVE_PUB,
				 data, sizeof(data), 1 /* enhanced */));

	/* DUT-master's slot declares classic (flags = 0) for the same ID. */
	buf.s.slot_count = 1;
	buf.s.default_slot_us = LIN_WIRE_SLOT_US;
	buf.s.slots[0].type = LIN_SCHED_TYPE_UNCOND;
	buf.s.slots[0].frame_count = 1;
	buf.s.slots[0].frames[0].id = LIN_WIRE_ID_SLAVE_PUB;
	buf.s.slots[0].frames[0].dlc = sizeof(data);
	buf.s.slots[0].frames[0].flags = 0;	/* expect classic */
	ASSERT_EQ(0, lin_sched_load(self->dut, &buf, 1));
	ASSERT_EQ(0, lin_sched_activate(self->dut, 0));

	/* The wrong-model response must surface as a checksum error on the
	 * polled ID, not be silently accepted.
	 */
	ASSERT_EQ(1, lin_recv(self->dut, &f, LIN_WIRE_RECV_MS));
	EXPECT_NE(0, f.flags & LIN_F_ERR);
	EXPECT_NE(0, f.err_mask & LIN_ERR_CHECKSUM);
	EXPECT_EQ(LIN_WIRE_ID_SLAVE_PUB, f.lin_id);

	(void)lin_sched_stop(self->dut);
}

/* ------------------------------------------------------------------ *
 *  freshness-gated slot types on the wire: event-triggered and
 *  sporadic slots fire (or stay silent) according to whether a
 *  publisher has fresh data, and the answer is interpreted from the
 *  bus — behaviour vlin's self-contained engine cannot reproduce.
 *
 *  For an event trigger the DUT masters and polls; a PEER slave that
 *  knows the trigger->member description (loaded passively) answers with
 *  its fresh member. A single clean answer is delivered under the
 *  trigger's ID; an unanswered poll is "no event", not an error. (A
 *  member collision needs two simultaneous responders — a third node —
 *  so it is left to a future multi-node harness.)
 *
 * ------------------------------------------------------------------ */

FIXTURE(lin_wire_event) {
	int dut_ifindex;
	int peer_ifindex;
	__u32 dut_caps;
	__u32 peer_caps;
	int dut;	/* master: polls the trigger / fires the sporadic slot */
	int peer;	/* slave responder, or observer */
};

FIXTURE_SETUP(lin_wire_event)
{
	LIN_REQUIRE_WIRE_PAIR(self->dut_ifindex, self->peer_ifindex);
	ASSERT_EQ(0, lin_query_caps(self->dut_ifindex, &self->dut_caps));
	ASSERT_EQ(0, lin_query_caps(self->peer_ifindex, &self->peer_caps));

	self->dut = lin_open_bound(self->dut_ifindex);
	ASSERT_GE(self->dut, 0);
	self->peer = lin_open_bound(self->peer_ifindex);
	ASSERT_GE(self->peer, 0);

	ASSERT_EQ(0, lin_master(self->dut, 1));
}

FIXTURE_TEARDOWN(lin_wire_event)
{
	if (self->dut > 0)
		close(self->dut);
	if (self->peer > 0)
		close(self->peer);
}

TEST_F(lin_wire_event, dut_polls_event_peer_answers)
{
	struct lin_filter flt = {
		.lin_id  = LIN_WIRE_ID_EVENT_TRIG,
		.id_mask = LIN_ID_MASK,
	};
	/* data[0] is the answering member's protected ID (LIN convention,
	 * enforced at publish); the rest is arbitrary payload.
	 */
	__u8 data[4] = { LIN_WIRE_PID_EVENT_MEMBER, 0xE2, 0xE3, 0xE4 };
	struct lin_frame f;


	/* PEER: a slave that loads the trigger->member description passively
	 * (no master claim) and publishes a fresh member, so it answers.
	 */
	ASSERT_EQ(0, lin_load_event_pair(self->peer, 0, 1,
					 LIN_WIRE_ID_EVENT_TRIG,
					 LIN_WIRE_ID_EVENT_MEMBER,
					 sizeof(data)));
	ASSERT_EQ(0, lin_publish(self->peer, LIN_WIRE_ID_EVENT_MEMBER,
				 data, sizeof(data), 0));

	/* DUT: master. Filter for the trigger ID (the event response is
	 * delivered under it), load the same pair, and poll.
	 */
	ASSERT_EQ(0, lin_set_filter(self->dut, &flt, 1));
	ASSERT_EQ(0, lin_load_event_pair(self->dut, 0, 1,
					 LIN_WIRE_ID_EVENT_TRIG,
					 LIN_WIRE_ID_EVENT_MEMBER,
					 sizeof(data)));
	ASSERT_EQ(0, lin_sched_activate(self->dut, 1));

	/* The fresh member answers: a clean frame on the trigger ID carrying
	 * the member's payload, no error. (Once consumed, later polls find no
	 * fresh member and are silently "no event".)
	 */
	ASSERT_EQ(1, lin_recv(self->dut, &f, LIN_WIRE_RECV_MS));
	EXPECT_EQ(0, f.flags & LIN_F_ERR);
	EXPECT_EQ(LIN_WIRE_ID_EVENT_TRIG, f.lin_id);
	EXPECT_EQ(sizeof(data), f.len);
	EXPECT_EQ(0, memcmp(f.data, data, sizeof(data)));

	(void)lin_sched_stop(self->dut);
}

TEST_F(lin_wire_event, dut_event_no_answer_is_silent)
{
	struct lin_frame f;


	/* Subscribe to NO_RESPONSE and clear the data filter, so the only
	 * thing that could arrive is a (wrongly synthesised) error frame.
	 */
	ASSERT_EQ(0, lin_clear_filter(self->dut));
	ASSERT_EQ(0, lin_err_filter(self->dut, LIN_ERR_NO_RESPONSE));

	/* Poll the trigger with no node publishing a member. */
	ASSERT_EQ(0, lin_load_event_pair(self->dut, 0, 1,
					 LIN_WIRE_ID_EVENT_TRIG,
					 LIN_WIRE_ID_EVENT_MEMBER, 4));
	ASSERT_EQ(0, lin_sched_activate(self->dut, 1));

	/* An event trigger nobody answers is "no event", not a NO_RESPONSE
	 * error — unlike an unconditional poll (dut_reports_no_response). The
	 * master must stay silent: the receive must time out.
	 */
	EXPECT_EQ(0, lin_recv(self->dut, &f, LIN_WIRE_RECV_MS));

	(void)lin_sched_stop(self->dut);
}

TEST_F(lin_wire_event, dut_sporadic_fires_in_priority)
{
	struct lin_filter flt[2] = {
		{ .lin_id = LIN_WIRE_ID_SPOR_A, .id_mask = LIN_ID_MASK },
		{ .lin_id = LIN_WIRE_ID_SPOR_B, .id_mask = LIN_ID_MASK },
	};
	union lin_sched_buf buf = {};
	__u8 a[3] = { 0x5A, 0x5B, 0x5C };
	__u8 b[3] = { 0x6A, 0x6B, 0x6C };
	struct lin_frame f;


	/* Observe both sporadic members on the PEER. */
	ASSERT_EQ(0, lin_set_filter(self->peer, flt, 2));

	/* DUT (master) owns a two-member sporadic slot. Sporadic members
	 * declare their length at load (description first), and a sporadic slot
	 * requires a publisher for every member, so load, then publish both
	 * fresh — matching the pinned shape — before activating.
	 */
	buf.s.slot_count = 1;
	buf.s.default_slot_us = LIN_WIRE_SLOT_US;
	buf.s.slots[0].type = LIN_SCHED_TYPE_SPORADIC;
	buf.s.slots[0].frame_count = 2;
	buf.s.slots[0].frames[0].id = LIN_WIRE_ID_SPOR_A;
	buf.s.slots[0].frames[0].dlc = sizeof(a);
	buf.s.slots[0].frames[1].id = LIN_WIRE_ID_SPOR_B;
	buf.s.slots[0].frames[1].dlc = sizeof(b);
	ASSERT_EQ(0, lin_sched_load(self->dut, &buf, 1));

	ASSERT_EQ(0, lin_publish(self->dut, LIN_WIRE_ID_SPOR_A,
				 a, sizeof(a), 0));
	ASSERT_EQ(0, lin_publish(self->dut, LIN_WIRE_ID_SPOR_B,
				 b, sizeof(b), 0));
	ASSERT_EQ(0, lin_sched_activate(self->dut, 0));

	/* Both fresh: the slot fires them in priority order — A (index 0)
	 * first, then B — each exactly once as its dirty flag is consumed.
	 */
	ASSERT_EQ(1, lin_recv(self->peer, &f, LIN_WIRE_RECV_MS));
	EXPECT_EQ(0, f.flags & LIN_F_ERR);
	EXPECT_EQ(LIN_WIRE_ID_SPOR_A, f.lin_id);
	EXPECT_EQ(sizeof(a), f.len);
	EXPECT_EQ(0, memcmp(f.data, a, sizeof(a)));

	ASSERT_EQ(1, lin_recv(self->peer, &f, LIN_WIRE_RECV_MS));
	EXPECT_EQ(0, f.flags & LIN_F_ERR);
	EXPECT_EQ(LIN_WIRE_ID_SPOR_B, f.lin_id);
	EXPECT_EQ(sizeof(b), f.len);
	EXPECT_EQ(0, memcmp(f.data, b, sizeof(b)));

	/* Both consumed: the slot now stays silent. */
	EXPECT_EQ(0, lin_recv(self->peer, &f, LIN_WIRE_SILENT_MS));

	(void)lin_sched_stop(self->dut);
}

/* A collision-resolving schedule may carry a non-member extra frame
 * (LIN_SCHED_SLOT_F_CR_EXTRA). A slave that publishes only the extra must NOT
 * answer the event trigger with it — the extra is additional CR traffic, not
 * a member — while the real member, once fresh, is answered as normal.
 */
TEST_F(lin_wire_event, dut_event_ignores_cr_extra)
{
	struct lin_filter flt = {
		.lin_id  = LIN_WIRE_ID_EVENT_TRIG,
		.id_mask = LIN_ID_MASK,
	};
	__u8 member[4] = { LIN_WIRE_PID_EVENT_MEMBER, 0xE2, 0xE3, 0xE4 };
	__u8 extra[2]  = { 0xC1, 0xC2 };	/* different length than the member */
	struct lin_frame f;


	/* PEER loads the trigger description whose CR holds member 0x16 plus a
	 * different-length non-member extra (0x20), and publishes ONLY the
	 * extra fresh.
	 */
	ASSERT_EQ(0, lin_load_event_pair_extra(self->peer, 0, 1,
					       LIN_WIRE_ID_EVENT_TRIG,
					       LIN_WIRE_ID_EVENT_MEMBER,
					       sizeof(member),
					       LIN_WIRE_ID_NORESP, sizeof(extra)));
	ASSERT_EQ(0, lin_publish(self->peer, LIN_WIRE_ID_NORESP,
				 extra, sizeof(extra), 0));

	ASSERT_EQ(0, lin_set_filter(self->dut, &flt, 1));
	ASSERT_EQ(0, lin_load_event_pair_extra(self->dut, 0, 1,
					       LIN_WIRE_ID_EVENT_TRIG,
					       LIN_WIRE_ID_EVENT_MEMBER,
					       sizeof(member),
					       LIN_WIRE_ID_NORESP, sizeof(extra)));
	ASSERT_EQ(0, lin_sched_activate(self->dut, 1));

	/* A fresh extra is not a member: the trigger poll goes unanswered. */
	EXPECT_EQ(0, lin_recv(self->dut, &f, LIN_WIRE_RECV_MS));

	/* Publish the real member fresh: now the trigger is answered, under the
	 * trigger ID, carrying the member's payload.
	 */
	ASSERT_EQ(0, lin_publish(self->peer, LIN_WIRE_ID_EVENT_MEMBER,
				 member, sizeof(member), 0));
	ASSERT_EQ(1, lin_recv(self->dut, &f, LIN_WIRE_RECV_MS));
	EXPECT_EQ(LIN_WIRE_ID_EVENT_TRIG, f.lin_id);
	EXPECT_EQ(0, f.flags & (LIN_F_ERR | LIN_F_EVENT_COLLISION));
	EXPECT_EQ(sizeof(member), f.len);
	EXPECT_EQ(0, memcmp(f.data, member, sizeof(member)));

	(void)lin_sched_stop(self->dut);
}

/* ------------------------------------------------------------------ *
 *  event-triggered frame, three nodes: the full member-collision
 *  lifecycle that a two-node bus cannot exercise. The DUT is a pure
 *  master polling one trigger; PEER and PEER2 are slaves that each
 *  publish a different member of it. With both members fresh, the two
 *  answers garble on the wire and the master must (a) notify a
 *  collision under the trigger ID, (b) divert through the
 *  collision-resolving schedule and read each member out in turn, and
 *  (c) resume — so fresh members collide again. With only one member
 *  fresh, a present-but-clean second node must NOT provoke a collision.
 *
 *  Unlike lin_event's vlin collision_then_resolution (which synthesises
 *  the contention on a single node), the contention here is physical:
 *  two independent transmitters on one bus. dlc=8 maximises the response
 *  overlap so the software slaves reliably collide.
 *
 *  Gated by LIN_PEER2_IFNAME (a third real interface) on top of the
 *  wire pair.
 * ------------------------------------------------------------------ */

FIXTURE(lin_wire_event_triple) {
	int dut_ifindex;
	int peer_ifindex;
	int peer2_ifindex;
	__u32 dut_caps;
	__u32 peer_caps;
	__u32 peer2_caps;
	int dut;	/* master: polls the trigger */
	int peer;	/* slave publishing member A */
	int peer2;	/* slave publishing member B */
};

FIXTURE_SETUP(lin_wire_event_triple)
{
	LIN_REQUIRE_WIRE_TRIPLE(self->dut_ifindex, self->peer_ifindex,
				self->peer2_ifindex);
	ASSERT_EQ(0, lin_query_caps(self->dut_ifindex, &self->dut_caps));
	ASSERT_EQ(0, lin_query_caps(self->peer_ifindex, &self->peer_caps));
	ASSERT_EQ(0, lin_query_caps(self->peer2_ifindex, &self->peer2_caps));

	self->dut = lin_open_bound(self->dut_ifindex);
	ASSERT_GE(self->dut, 0);
	self->peer = lin_open_bound(self->peer_ifindex);
	ASSERT_GE(self->peer, 0);
	self->peer2 = lin_open_bound(self->peer2_ifindex);
	ASSERT_GE(self->peer2, 0);

	ASSERT_EQ(0, lin_master(self->dut, 1));
}

FIXTURE_TEARDOWN(lin_wire_event_triple)
{
	if (self->dut > 0)
		close(self->dut);
	if (self->peer > 0)
		close(self->peer);
	if (self->peer2 > 0)
		close(self->peer2);
}

TEST_F(lin_wire_event_triple, dut_event_collision_resolves)
{
	struct lin_filter flt[3] = {
		{ .lin_id = LIN_WIRE_ID_EVENT_TRIG,	.id_mask = LIN_ID_MASK },
		{ .lin_id = LIN_WIRE_ID_EVENT_MEMBER,	.id_mask = LIN_ID_MASK },
		{ .lin_id = LIN_WIRE_ID_EVENT_MEMBER2,	.id_mask = LIN_ID_MASK },
	};
	/* data[0] is the answering member's protected ID (LIN convention,
	 * enforced at publish). dlc=8 for overlap.
	 */
	__u8 a[8] = { LIN_WIRE_PID_EVENT_MEMBER,  0xA1, 0xA2, 0xA3,
		      0xA4, 0xA5, 0xA6, 0xA7 };
	__u8 b[8] = { LIN_WIRE_PID_EVENT_MEMBER2, 0xB1, 0xB2, 0xB3,
		      0xB4, 0xB5, 0xB6, 0xB7 };
	struct lin_frame f;
	int i, got;


	/* Each slave loads the trigger->member description passively (no master
	 * claim) for its own member; the master loads the event slot plus the
	 * CR schedule that reads both members in order.
	 */
	ASSERT_EQ(0, lin_load_event_pair(self->peer, 0, 1,
					 LIN_WIRE_ID_EVENT_TRIG,
					 LIN_WIRE_ID_EVENT_MEMBER, sizeof(a)));
	ASSERT_EQ(0, lin_load_event_pair(self->peer2, 0, 1,
					 LIN_WIRE_ID_EVENT_TRIG,
					 LIN_WIRE_ID_EVENT_MEMBER2, sizeof(b)));

	ASSERT_EQ(0, lin_set_filter(self->dut, flt, 3));
	ASSERT_EQ(0, lin_load_event_cr2(self->dut, 0, 1,
					LIN_WIRE_ID_EVENT_TRIG,
					LIN_WIRE_ID_EVENT_MEMBER,
					LIN_WIRE_ID_EVENT_MEMBER2, sizeof(a)));
	ASSERT_EQ(0, lin_sched_activate(self->dut, 1));

	/* Keep both members fresh and poll until two simultaneous answers
	 * garble on the wire and the master reports a collision under the
	 * trigger ID. Re-dirtying each iteration makes every poll a fresh
	 * attempt; the collision marker carries no payload.
	 */
	got = 0;
	for (i = 0; i < LIN_WIRE_EVENT_TRIES; i++) {
		ASSERT_EQ(0, lin_publish(self->peer, LIN_WIRE_ID_EVENT_MEMBER,
					 a, sizeof(a), 0));
		ASSERT_EQ(0, lin_publish(self->peer2, LIN_WIRE_ID_EVENT_MEMBER2,
					 b, sizeof(b), 0));
		if (lin_recv(self->dut, &f, LIN_WIRE_RECV_MS) != 1)
			continue;
		if (f.lin_id == LIN_WIRE_ID_EVENT_TRIG &&
		    (f.flags & LIN_F_EVENT_COLLISION)) {
			got = 1;
			break;
		}
	}
	ASSERT_TRUE(got);

	/* The diversion runs the CR schedule, reading each member in slot
	 * order; each answers with its own payload on the real wire.
	 */
	ASSERT_EQ(1, lin_recv(self->dut, &f, LIN_WIRE_RECV_MS));
	EXPECT_EQ(LIN_WIRE_ID_EVENT_MEMBER, f.lin_id);
	EXPECT_EQ(0, f.flags & LIN_F_EVENT_COLLISION);
	EXPECT_EQ(sizeof(a), f.len);
	EXPECT_EQ(0, memcmp(f.data, a, sizeof(a)));

	ASSERT_EQ(1, lin_recv(self->dut, &f, LIN_WIRE_RECV_MS));
	EXPECT_EQ(LIN_WIRE_ID_EVENT_MEMBER2, f.lin_id);
	EXPECT_EQ(0, f.flags & LIN_F_EVENT_COLLISION);
	EXPECT_EQ(sizeof(b), f.len);
	EXPECT_EQ(0, memcmp(f.data, b, sizeof(b)));

	/* Dirty clearing: the resolution consumed both members, so once the
	 * collision backlog drains the resumed event poll stays silent.
	 */
	lin_drain(self->dut);
	EXPECT_EQ(0, lin_recv(self->dut, &f, LIN_WIRE_RECV_MS));

	/* Re-arm: fresh members must collide again, proving the engine resumed
	 * the event schedule after the divert rather than halting on it.
	 */
	got = 0;
	for (i = 0; i < LIN_WIRE_EVENT_TRIES; i++) {
		ASSERT_EQ(0, lin_publish(self->peer, LIN_WIRE_ID_EVENT_MEMBER,
					 a, sizeof(a), 0));
		ASSERT_EQ(0, lin_publish(self->peer2, LIN_WIRE_ID_EVENT_MEMBER2,
					 b, sizeof(b), 0));
		if (lin_recv(self->dut, &f, LIN_WIRE_RECV_MS) != 1)
			continue;
		if (f.lin_id == LIN_WIRE_ID_EVENT_TRIG &&
		    (f.flags & LIN_F_EVENT_COLLISION)) {
			got = 1;
			break;
		}
	}
	EXPECT_TRUE(got);

	(void)lin_sched_stop(self->dut);
}

TEST_F(lin_wire_event_triple, dut_single_emitter_no_collision)
{
	struct lin_filter flt[3] = {
		{ .lin_id = LIN_WIRE_ID_EVENT_TRIG,	.id_mask = LIN_ID_MASK },
		{ .lin_id = LIN_WIRE_ID_EVENT_MEMBER,	.id_mask = LIN_ID_MASK },
		{ .lin_id = LIN_WIRE_ID_EVENT_MEMBER2,	.id_mask = LIN_ID_MASK },
	};
	__u8 a[8] = { LIN_WIRE_PID_EVENT_MEMBER, 0xA1, 0xA2, 0xA3,
		      0xA4, 0xA5, 0xA6, 0xA7 };
	struct lin_frame f;


	/* PEER publishes a fresh member; PEER2 loads the same description but
	 * stays clean. With exactly one fresh answer there must be no
	 * collision even though a second member-capable node is on the bus.
	 */
	ASSERT_EQ(0, lin_load_event_pair(self->peer, 0, 1,
					 LIN_WIRE_ID_EVENT_TRIG,
					 LIN_WIRE_ID_EVENT_MEMBER, sizeof(a)));
	ASSERT_EQ(0, lin_publish(self->peer, LIN_WIRE_ID_EVENT_MEMBER,
				 a, sizeof(a), 0));
	ASSERT_EQ(0, lin_load_event_pair(self->peer2, 0, 1,
					 LIN_WIRE_ID_EVENT_TRIG,
					 LIN_WIRE_ID_EVENT_MEMBER2, sizeof(a)));
	/* PEER2 publishes nothing: description-present, not fresh. */

	ASSERT_EQ(0, lin_set_filter(self->dut, flt, 3));
	ASSERT_EQ(0, lin_load_event_cr2(self->dut, 0, 1,
					LIN_WIRE_ID_EVENT_TRIG,
					LIN_WIRE_ID_EVENT_MEMBER,
					LIN_WIRE_ID_EVENT_MEMBER2, sizeof(a)));
	ASSERT_EQ(0, lin_sched_activate(self->dut, 1));

	/* A clean single answer under the trigger ID — no collision flag,
	 * no error, carrying PEER's payload.
	 */
	ASSERT_EQ(1, lin_recv(self->dut, &f, LIN_WIRE_RECV_MS));
	EXPECT_EQ(LIN_WIRE_ID_EVENT_TRIG, f.lin_id);
	EXPECT_EQ(0, f.flags & (LIN_F_ERR | LIN_F_EVENT_COLLISION));
	EXPECT_EQ(sizeof(a), f.len);
	EXPECT_EQ(0, memcmp(f.data, a, sizeof(a)));

	/* Dirty clearing: the lone member was consumed, later polls are
	 * "no event" — silent, not a NO_RESPONSE error.
	 */
	lin_drain(self->dut);
	EXPECT_EQ(0, lin_recv(self->dut, &f, LIN_WIRE_RECV_MS));

	(void)lin_sched_stop(self->dut);
}

/* ------------------------------------------------------------------ *
 *  teardown quiesce: taking the DUT's interface down (or closing its
 *  socket) must silence the wire and clear the device's response
 *  state. Only a wire observer can prove the engine actually stopped
 *  and the response table actually emptied; the vlin (cooked) tests
 *  cannot reach a driver that keeps transmitting after ifdown.
 *
 *  These tests mutate the DUT's link state and restore it in
 *  teardown. The PEER interface is never touched.
 * ------------------------------------------------------------------ */

FIXTURE(lin_wire_teardown) {
	int dut_ifindex;
	int peer_ifindex;
	__u32 dut_caps;
	const char *dut_name;
	int dut;
	int peer;
};

FIXTURE_SETUP(lin_wire_teardown)
{
	LIN_REQUIRE_WIRE_PAIR(self->dut_ifindex, self->peer_ifindex);
	ASSERT_EQ(0, lin_query_caps(self->dut_ifindex, &self->dut_caps));
	self->dut_name = getenv("LIN_DUT_IFNAME");

	self->dut = lin_open_bound(self->dut_ifindex);
	ASSERT_GE(self->dut, 0);
	self->peer = lin_open_bound(self->peer_ifindex);
	ASSERT_GE(self->peer, 0);
}

FIXTURE_TEARDOWN(lin_wire_teardown)
{
	char cmd[128];

	/* Restore the rig invariant (both interfaces up) even when a
	 * test failed mid-way with the DUT still down.
	 */
	if (self->dut_name) {
		snprintf(cmd, sizeof(cmd), "ip link set %s up",
			 self->dut_name);
		(void)lin_run(cmd);
	}
	if (self->dut > 0)
		close(self->dut);
	if (self->peer > 0)
		close(self->peer);
}

/* Run a one-slot schedule publishing @data on LIN_WIRE_ID_MASTER_PUB
 * from @fd (which claims master), and point @obs's filter at the ID.
 */
static int lin_teardown_start_traffic(int fd, int obs, const __u8 *data)
{
	union lin_sched_buf buf = {};
	struct lin_filter flt = {
		.lin_id  = LIN_WIRE_ID_MASTER_PUB,
		.id_mask = LIN_ID_MASK,
	};
	int ret;

	ret = lin_set_filter(obs, &flt, 1);
	if (ret)
		return ret;
	ret = lin_master(fd, 1);
	if (ret)
		return ret;
	buf.s.slot_count = 1;
	buf.s.default_slot_us = LIN_WIRE_SLOT_US;
	buf.s.slots[0].type = LIN_SCHED_TYPE_UNCOND;
	buf.s.slots[0].frame_count = 1;
	buf.s.slots[0].frames[0].id = LIN_WIRE_ID_MASTER_PUB;
	buf.s.slots[0].frames[0].dlc = 8;
	ret = lin_sched_load(fd, &buf, 1);
	if (ret)
		return ret;
	ret = lin_publish(fd, LIN_WIRE_ID_MASTER_PUB, data, 8, 0);
	if (ret)
		return ret;
	return lin_sched_activate(fd, 0);
}

/* Bounded drain: consume the post-event backlog, failing fast (rather
 * than spinning until the kselftest timeout) if frames never stop —
 * which is exactly the broken-quiesce symptom under test.
 */
static int lin_teardown_wire_quiets(int fd)
{
	struct lin_frame f;
	int i;

	for (i = 0; i < 32; i++)
		if (lin_recv(fd, &f, LIN_WIRE_SILENT_MS) != 1)
			return 1;
	return 0;
}

TEST_F(lin_wire_teardown, dut_ifdown_silences_wire)
{
	__u8 data[8] = { 0xC1, 0xC2, 0xC3, 0xC4, 0xC5, 0xC6, 0xC7, 0xC8 };
	struct lin_frame f;
	char cmd[128];

	ASSERT_EQ(0, lin_teardown_start_traffic(self->dut, self->peer, data));
	ASSERT_EQ(1, lin_recv(self->peer, &f, LIN_WIRE_RECV_MS));

	snprintf(cmd, sizeof(cmd), "ip link set %s down", self->dut_name);
	ASSERT_EQ(0, lin_run(cmd));

	/* Ifdown must halt the schedule engine: after the in-flight
	 * backlog, the PEER hears nothing. A driver whose engine keeps
	 * firing after ifdown fails the bounded drain.
	 */
	ASSERT_EQ(1, lin_teardown_wire_quiets(self->peer));
	EXPECT_TRUE(lin_silent(self->peer, 6 * LIN_WIRE_SLOT_US / 1000));

	snprintf(cmd, sizeof(cmd), "ip link set %s up", self->dut_name);
	ASSERT_EQ(0, lin_run(cmd));
}

TEST_F(lin_wire_teardown, dut_close_silences_wire)
{
	__u8 data[8] = { 0xD1, 0xD2, 0xD3, 0xD4, 0xD5, 0xD6, 0xD7, 0xD8 };
	struct lin_frame f;

	ASSERT_EQ(0, lin_teardown_start_traffic(self->dut, self->peer, data));
	ASSERT_EQ(1, lin_recv(self->peer, &f, LIN_WIRE_RECV_MS));

	/* close() on a live interface performs the full hardware drain
	 * (off rtnl, in the closing syscall). The wire must go quiet.
	 */
	close(self->dut);
	self->dut = -1;

	ASSERT_EQ(1, lin_teardown_wire_quiets(self->peer));
	EXPECT_TRUE(lin_silent(self->peer, 6 * LIN_WIRE_SLOT_US / 1000));
}

/* A DUT slave-publisher's response must not survive an ifdown/ifup
 * bounce of the DUT: the going-down drain clears the publisher from
 * the device, so the PEER's next poll times out to NO_RESPONSE instead
 * of receiving a stale answer resurrected from driver (or firmware)
 * state.
 */
TEST_F(lin_wire_teardown, dut_ifdown_clears_responses)
{
	union lin_sched_buf buf = {};
	struct lin_filter flt = {
		.lin_id  = LIN_WIRE_ID_SLAVE_PUB,
		.id_mask = LIN_ID_MASK,
	};
	__u8 data[8] = { 0xE1, 0xE2, 0xE3, 0xE4, 0xE5, 0xE6, 0xE7, 0xE8 };
	struct lin_frame f;
	char cmd[128];
	int deadline;

	LIN_SKIP_UNLESS_CAP(self->dut_caps, LIN_CAP_PUB_SLAVE);

	/* DUT slave-publishes (description first, no master claim). */
	buf.s.slot_count = 1;
	buf.s.default_slot_us = LIN_WIRE_SLOT_US;
	buf.s.slots[0].type = LIN_SCHED_TYPE_UNCOND;
	buf.s.slots[0].frame_count = 1;
	buf.s.slots[0].frames[0].id = LIN_WIRE_ID_SLAVE_PUB;
	buf.s.slots[0].frames[0].dlc = 8;
	ASSERT_EQ(0, lin_sched_load(self->dut, &buf, 1));
	ASSERT_EQ(0, lin_publish(self->dut, LIN_WIRE_ID_SLAVE_PUB,
				 data, 8, 0));

	/* PEER masters the same slot and hears the DUT's answer. */
	ASSERT_EQ(0, lin_set_filter(self->peer, &flt, 1));
	ASSERT_EQ(0, lin_err_filter(self->peer, LIN_ERR_NO_RESPONSE));
	ASSERT_EQ(0, lin_master(self->peer, 1));
	ASSERT_EQ(0, lin_sched_load(self->peer, &buf, 1));
	ASSERT_EQ(0, lin_sched_activate(self->peer, 0));

	ASSERT_EQ(1, lin_recv(self->peer, &f, LIN_WIRE_RECV_MS));
	ASSERT_EQ(0, f.flags & LIN_F_ERR);
	ASSERT_EQ(0, memcmp(f.data, data, sizeof(data)));

	/* Bounce the DUT interface; its publisher is force-released and
	 * MUST NOT be replayed from any driver- or firmware-side cache.
	 */
	ASSERT_EQ(0, lin_sched_stop(self->peer));
	snprintf(cmd, sizeof(cmd), "ip link set %s down", self->dut_name);
	ASSERT_EQ(0, lin_run(cmd));
	snprintf(cmd, sizeof(cmd), "ip link set %s up", self->dut_name);
	ASSERT_EQ(0, lin_run(cmd));
	lin_drain(self->peer);

	/* Poll again: the slot must time out to NO_RESPONSE. Any clean
	 * data frame carrying the old payload is a stale-table bug.
	 */
	ASSERT_EQ(0, lin_sched_activate(self->peer, 0));
	for (deadline = 0; deadline < 16; deadline++) {
		ASSERT_EQ(1, lin_recv(self->peer, &f, LIN_WIRE_RECV_MS));
		if (f.flags & LIN_F_ERR) {
			EXPECT_NE(0, f.err_mask & LIN_ERR_NO_RESPONSE);
			break;
		}
		/* A data frame must not be the stale response. */
		ASSERT_NE(0, memcmp(f.data, data, sizeof(data)));
	}
	EXPECT_LT(deadline, 16);

	(void)lin_sched_stop(self->peer);
}

TEST_HARNESS_MAIN
