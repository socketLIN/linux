// SPDX-License-Identifier: GPL-2.0
/*
 * PF_LIN selftests: bus wakeup (LIN_RAW_WAKEUP / WAKEUP_FILTER) and the
 * sleep command (LIN_RAW_SLEEP).
 */
#include "lin_harness.h"

static int activate_dummy(int m)
{
	union lin_sched_buf buf = {};
	__u8 d[1] = { 1 };
	int ret;

	/* Description first: load the schedule pinning 0x10's shape (dlc 1,
	 * classic) before the publish attaches data to it.
	 */
	buf.s.slot_count = 1;
	buf.s.default_slot_us = LIN_SLOT_US;
	buf.s.slots[0].type = LIN_SCHED_TYPE_UNCOND;
	buf.s.slots[0].frame_count = 1;
	buf.s.slots[0].frames[0].id = 0x10;
	buf.s.slots[0].frames[0].dlc = 1;
	ret = lin_sched_load(m, &buf, 1);
	if (ret)
		return ret;
	ret = lin_publish(m, 0x10, d, 1, 0);
	if (ret)
		return ret;
	return lin_sched_activate(m, 0);
}

FIXTURE(lin_wake) {
	int ifindex;
	__u32 caps;
};

FIXTURE_SETUP(lin_wake)
{
	self->ifindex = lin_setup_iface(LIN_IF);
	if (self->ifindex <= 0)
		SKIP(return, "need root and the vlin module (ip link add type vlin)");
	ASSERT_EQ(0, lin_query_caps(self->ifindex, &self->caps));
}

FIXTURE_TEARDOWN(lin_wake)
{
}

/* WAKEUP_FILTER gates wakeup delivery: a subscriber with the filter set
 * receives the wakeup frame (LIN_ID_NONE, LIN_F_WAKEUP), and a subscriber
 * with only the default data filter does not. Wakeup is role-agnostic: any
 * bound socket may drive it.
 */
TEST_F(lin_wake, wakeup_filter_toggles_delivery)
{
	LIN_SKIP_UNLESS_CAP(self->caps, LIN_CAP_WAKEUP);
	int filt = lin_open_bound(self->ifindex);
	int plain = lin_open_bound(self->ifindex);	/* default data filter only */
	int w = lin_open_bound(self->ifindex);
	struct lin_frame f;

	ASSERT_GE(filt, 0);
	ASSERT_GE(plain, 0);
	ASSERT_GE(w, 0);
	ASSERT_EQ(0, lin_setopt_int(filt, LIN_RAW_WAKEUP_FILTER, 1));

	ASSERT_EQ(0, lin_wakeup(w));

	ASSERT_EQ(1, lin_recv(filt, &f, LIN_RECV_MS));
	EXPECT_NE(0, f.flags & LIN_F_WAKEUP);
	EXPECT_EQ(LIN_ID_NONE, f.lin_id);

	EXPECT_TRUE(lin_silent(plain, LIN_SILENCE_MS));
	close(filt);
	close(plain);
	close(w);
}

/* Wakeup and sleep both refuse to fire while a schedule is active — wakeup
 * because the bus is awake, sleep because its one-shot header would collide
 * with a scheduled slot.
 */
TEST_F(lin_wake, busy_when_scheduled)
{
	int m = lin_open_bound(self->ifindex);

	ASSERT_GE(m, 0);
	ASSERT_EQ(0, lin_master(m, 1));
	ASSERT_EQ(0, activate_dummy(m));

	if (self->caps & LIN_CAP_WAKEUP) {
		EXPECT_EQ(-1, lin_wakeup(m));
		EXPECT_EQ(EBUSY, errno);
	}
	EXPECT_EQ(-1, lin_sleep(m));
	EXPECT_EQ(EBUSY, errno);
	close(m);
}

TEST_F(lin_wake, wakeup_when_down_netdown)
{
	LIN_REQUIRE_MANAGED_IFACE();
	LIN_SKIP_UNLESS_CAP(self->caps, LIN_CAP_WAKEUP);
	int w = lin_open_bound(self->ifindex);
	int ret;

	ASSERT_GE(w, 0);
	ASSERT_EQ(0, lin_run("ip link set " LIN_IF " down"));
	ret = lin_wakeup(w);
	EXPECT_EQ(-1, ret);
	EXPECT_EQ(ENETDOWN, errno);
	close(w);
}

TEST_F(lin_wake, sleep_command_emitted)
{
	int m = lin_open_bound(self->ifindex);
	int s = lin_open_bound(self->ifindex);
	struct lin_frame f;
	int i;

	ASSERT_GE(m, 0);
	ASSERT_GE(s, 0);
	ASSERT_EQ(0, lin_master(m, 1));

	ASSERT_EQ(0, lin_sleep(m));

	/* Per spec, the go-to-sleep command is a classic-checksum 0x3C frame
	 * carrying { 0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF }.
	 */
	ASSERT_EQ(1, lin_recv(s, &f, LIN_RECV_MS));
	EXPECT_EQ(LIN_ID_DIAG_MASTER_REQ, f.lin_id);
	EXPECT_EQ(LIN_MAX_DLEN, f.len);
	EXPECT_EQ(0x00, f.data[0]);
	for (i = 1; i < LIN_MAX_DLEN; i++)
		EXPECT_EQ(0xff, f.data[i]);
	EXPECT_EQ(0, f.flags & LIN_F_CHK_ENH);	/* classic checksum */
	EXPECT_EQ(0, f.flags & LIN_F_ERR);

	/* The emitting master owns the frame (a one shot carries both
	 * the MASTER and PUBLISHER roles) and has not asked for its own
	 * messages back, so the command must not echo to it. This is
	 * the delivery half of the header_send ownership rule in
	 * lin-driver-api.rst, uniform across vlin, the UART engine and
	 * mcppks.
	 */
	EXPECT_TRUE(lin_silent(m, LIN_SILENCE_MS));
	close(m);
	close(s);
}

TEST_F(lin_wake, sleep_needs_master)
{
	int fd = lin_open_bound(self->ifindex);
	int ret;

	ASSERT_GE(fd, 0);
	ret = lin_sleep(fd);		/* not the master */
	EXPECT_EQ(-1, ret);
	EXPECT_EQ(EPERM, errno);
	close(fd);
}

/* Sleep emits the go-to-sleep command via the master header-send primitive on
 * LIN_ID_DIAG_MASTER_REQ. A master-supplied response on an ID that already has
 * a registered publisher would put two different responses on one slot, so
 * header_send (and thus LIN_RAW_SLEEP) is refused with EBUSY. A
 * classic-checksum publisher may be registered on 0x3C.
 */
TEST_F(lin_wake, sleep_busy_when_diag_published)
{
	int m = lin_open_bound(self->ifindex);
	__u8 d[1] = { 0x00 };
	int ret;

	ASSERT_GE(m, 0);
	ASSERT_EQ(0, lin_master(m, 1));
	ASSERT_EQ(0, lin_desc_uncond(m, 15, LIN_ID_DIAG_MASTER_REQ, 1, 0));
	ASSERT_EQ(0, lin_publish(m, LIN_ID_DIAG_MASTER_REQ, d, 1, 0));

	ret = lin_sleep(m);
	EXPECT_EQ(-1, ret);
	EXPECT_EQ(EBUSY, errno);
	close(m);
}

/* SLEEP_FILTER gates sleep-event delivery, the power-state counterpart of
 * WAKEUP_FILTER. A subscriber with the filter set receives the go-to-sleep
 * notification (LIN_ID_NONE, LIN_F_SLEEP); a plain subscriber does not. The
 * default data filter is cleared on both so the 0x3C command frame itself
 * does not mask the state event under test.
 */
TEST_F(lin_wake, sleep_filter_toggles_delivery)
{
	int filt = lin_open_bound(self->ifindex);
	int plain = lin_open_bound(self->ifindex);
	int m = lin_open_bound(self->ifindex);
	struct lin_frame f;

	ASSERT_GE(filt, 0);
	ASSERT_GE(plain, 0);
	ASSERT_GE(m, 0);
	ASSERT_EQ(0, lin_clear_filter(filt));
	ASSERT_EQ(0, lin_clear_filter(plain));
	ASSERT_EQ(0, lin_setopt_int(filt, LIN_RAW_SLEEP_FILTER, 1));
	ASSERT_EQ(0, lin_master(m, 1));

	ASSERT_EQ(0, lin_sleep(m));

	ASSERT_EQ(1, lin_recv(filt, &f, LIN_RECV_MS));
	EXPECT_NE(0, f.flags & LIN_F_SLEEP);
	EXPECT_EQ(LIN_ID_NONE, f.lin_id);
	EXPECT_EQ(0, f.flags & LIN_F_ERR);

	EXPECT_TRUE(lin_silent(plain, LIN_SILENCE_MS));
	close(filt);
	close(plain);
	close(m);
}

/* With no schedule driving the bus, a node auto-sleeps after the LIN slave
 * inactivity timeout (4 s, fixed by spec) and reports LIN_F_SLEEP_TIMEOUT.
 * A wakeup resets the countdown from a known point so the wait is
 * deterministic; the test is slow by construction. The wakeup itself is
 * delivered on the wakeup filter, not the sleep filter, so it does not
 * race the event under test.
 */
TEST_F(lin_wake, auto_sleep_after_inactivity)
{
	LIN_SKIP_UNLESS_CAP(self->caps, LIN_CAP_WAKEUP);
	int s = lin_open_bound(self->ifindex);
	struct lin_frame f;

	ASSERT_GE(s, 0);
	ASSERT_EQ(0, lin_clear_filter(s));
	ASSERT_EQ(0, lin_setopt_int(s, LIN_RAW_SLEEP_FILTER, 1));

	ASSERT_EQ(0, lin_wakeup(s));	/* reset the inactivity countdown */

	/* 4 s spec timeout + generous margin. */
	ASSERT_EQ(1, lin_recv(s, &f, 4000 + 4 * LIN_RECV_MS));
	EXPECT_NE(0, f.flags & LIN_F_SLEEP_TIMEOUT);
	EXPECT_EQ(LIN_ID_NONE, f.lin_id);
	EXPECT_EQ(0, f.flags & LIN_F_ERR);
	close(s);
}

TEST_F(lin_wake, wakeup_sleep_reject_nonzero_optlen)
{
	int fd = lin_open_bound(self->ifindex);
	int v = 1, ret;

	ASSERT_GE(fd, 0);

	/* Both are no-argument sockopts; a nonzero optlen is rejected. */
	ret = setsockopt(fd, SOL_LIN_RAW, LIN_RAW_WAKEUP, &v, sizeof(v));
	EXPECT_EQ(-1, ret);
	EXPECT_EQ(EINVAL, errno);

	ret = setsockopt(fd, SOL_LIN_RAW, LIN_RAW_SLEEP, &v, sizeof(v));
	EXPECT_EQ(-1, ret);
	EXPECT_EQ(EINVAL, errno);
	close(fd);
}

TEST_HARNESS_MAIN
