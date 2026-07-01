// SPDX-License-Identifier: GPL-2.0
/*
 * PF_LIN selftests: device lifecycle. Bringing the interface down drains
 * per-bus policy (master / publishers / schedules and the frame descriptions
 * they carry) while the binding and filters survive; deleting the
 * interface unbinds the socket.
 */
#include "lin_harness.h"

#include <sys/wait.h>

static int run_uncond(int m, __u8 id)
{
	union lin_sched_buf buf = {};
	__u8 d[1] = { 0x5a };
	int ret;

	/* Description first: the schedule pins the publish shape (dlc 1,
	 * classic checksum), then the publish attaches to it.
	 */
	buf.s.slot_count = 1;
	buf.s.default_slot_us = LIN_SLOT_US;
	buf.s.slots[0].type = LIN_SCHED_TYPE_UNCOND;
	buf.s.slots[0].frame_count = 1;
	buf.s.slots[0].frames[0].id = id;
	buf.s.slots[0].frames[0].dlc = 1;
	ret = lin_sched_load(m, &buf, 1);
	if (ret)
		return ret;
	ret = lin_publish(m, id, d, 1, 0);
	if (ret)
		return ret;
	return lin_sched_activate(m, 0);
}

FIXTURE(lin_life) {
	int ifindex;
	__u32 caps;
};

FIXTURE_SETUP(lin_life)
{
	self->ifindex = lin_setup_iface(LIN_IF);
	if (self->ifindex <= 0)
		SKIP(return, "need root and the vlin module (ip link add type vlin)");
	ASSERT_EQ(0, lin_query_caps(self->ifindex, &self->caps));
	LIN_REQUIRE_MANAGED_IFACE();
}

FIXTURE_TEARDOWN(lin_life)
{
}

TEST_F(lin_life, down_drains_policy)
{
	__u8 d[1] = { 1 };
	int m = lin_open_bound(self->ifindex);
	int p, h = -2;

	ASSERT_GE(m, 0);
	ASSERT_EQ(0, lin_master(m, 1));
	ASSERT_EQ(0, run_uncond(m, 0x10));	/* description + publisher 0x10 + schedule 0 */
	ASSERT_EQ(0, lin_sched_active(m, &h));
	ASSERT_EQ(0, h);

	ASSERT_EQ(0, lin_run("ip link set " LIN_IF " down"));
	ASSERT_EQ(0, lin_run("ip link set " LIN_IF " up"));

	/* The schedule was dropped by the drain ... */
	ASSERT_EQ(0, lin_sched_active(m, &h));
	EXPECT_EQ(-1, h);
	/* ... and the master role was released, so it can be re-claimed. */
	EXPECT_EQ(0, lin_master(m, 1));

	/* The loaded schedule was deleted, not merely deactivated: the old
	 * sched_id is no longer loaded, so re-activating it fails with ENOENT.
	 */
	EXPECT_EQ(-1, lin_sched_activate(m, 0));
	EXPECT_EQ(ENOENT, errno);

	/* The drain evicted m's publisher entry together with the description
	 * that covered 0x10: a bare re-publish, with no description re-loaded,
	 * now fails with ENOENT.
	 */
	p = lin_open_bound(self->ifindex);
	ASSERT_GE(p, 0);
	EXPECT_EQ(-1, lin_publish(p, 0x10, d, 1, 0));
	EXPECT_EQ(ENOENT, errno);
	/* Once a fresh description covers 0x10 again, a different socket can
	 * register the released publisher entry.
	 */
	ASSERT_EQ(0, lin_desc_uncond(p, 15, 0x10, 1, 0));
	EXPECT_EQ(0, lin_publish(p, 0x10, d, 1, 0));
	close(p);
	close(m);
}

TEST_F(lin_life, sk_err_enetdown_on_down)
{
	int m = lin_open_bound(self->ifindex);
	int soerr = 0;
	socklen_t l = sizeof(soerr);

	ASSERT_GE(m, 0);
	ASSERT_EQ(0, lin_run("ip link set " LIN_IF " down"));

	ASSERT_EQ(0, getsockopt(m, SOL_SOCKET, SO_ERROR, &soerr, &l));
	EXPECT_EQ(ENETDOWN, soerr);
	close(m);
}

TEST_F(lin_life, policy_op_enetdown_when_down)
{
	int m = lin_open_bound(self->ifindex);
	int ret;

	ASSERT_GE(m, 0);
	ASSERT_EQ(0, lin_run("ip link set " LIN_IF " down"));
	ret = lin_master(m, 1);
	EXPECT_EQ(-1, ret);
	EXPECT_EQ(ENETDOWN, errno);
	close(m);
}

/* Once the interface is down, the schedule sockopts split by whether they are
 * master-gated. SCHEDULE_LOAD and SCHEDULE_DELETE are not (any socket loads a
 * passive frame descriptions; delete is owner-gated), so they reach the link-state
 * check and return -ENETDOWN. ACTIVATE/STOP/SLEEP are master-gated and their
 * is_master check precedes the link-state check; the going-down drain
 * force-releases the master claim (and it cannot be re-acquired while down),
 * so they return -EPERM. Contrast policy_op_enetdown_when_down, where the
 * role-agnostic LIN_RAW_MASTER claim returns -ENETDOWN.
 */
TEST_F(lin_life, master_ops_eperm_after_down)
{
	union lin_sched_buf buf = {};
	int m = lin_open_bound(self->ifindex);

	ASSERT_GE(m, 0);
	ASSERT_EQ(0, lin_master(m, 1));
	ASSERT_EQ(0, lin_run("ip link set " LIN_IF " down"));

	/* A well-formed schedule payload so LIN_RAW_SCHEDULE_LOAD reaches the
	 * link-state check rather than failing optlen validation first; the other
	 * ops take a valid in-range sched_id (0) for the same reason.
	 */
	buf.s.slot_count = 1;
	buf.s.default_slot_us = LIN_SLOT_US;
	buf.s.slots[0].type = LIN_SCHED_TYPE_UNCOND;
	buf.s.slots[0].frame_count = 1;
	buf.s.slots[0].frames[0].id = 0x10;
	buf.s.slots[0].frames[0].dlc = 1;

	/* Ungated ops reach the link-state check -> ENETDOWN. */
	EXPECT_EQ(-1, lin_sched_load(m, &buf, 1));
	EXPECT_EQ(ENETDOWN, errno);
	EXPECT_EQ(-1, lin_sched_delete(m, 0));
	EXPECT_EQ(ENETDOWN, errno);
	/* Master-gated ops hit the is_master check first; the master claim was
	 * force-released on going-down -> EPERM.
	 */
	EXPECT_EQ(-1, lin_sched_activate(m, 0));
	EXPECT_EQ(EPERM, errno);
	EXPECT_EQ(-1, lin_sched_stop(m));
	EXPECT_EQ(EPERM, errno);
	EXPECT_EQ(-1, lin_sleep(m));
	EXPECT_EQ(EPERM, errno);
	close(m);
}

TEST_F(lin_life, filters_survive_down_up)
{
	struct lin_filter flt = { .lin_id = 0x10, .id_mask = LIN_ID_MASK };
	int s = lin_open_bound(self->ifindex);
	struct lin_frame f;
	int soerr = 0, m, i;
	socklen_t l = sizeof(soerr);

	ASSERT_GE(s, 0);
	ASSERT_EQ(0, lin_set_filter(s, &flt, 1));

	ASSERT_EQ(0, lin_run("ip link set " LIN_IF " down"));
	ASSERT_EQ(0, lin_run("ip link set " LIN_IF " up"));

	/* down set sk_err = ENETDOWN on the bound subscriber; consume it so
	 * the next recv() returns a frame rather than the stale error.
	 */
	getsockopt(s, SOL_SOCKET, SO_ERROR, &soerr, &l);

	/* Re-establish master, description, publisher and schedule after up
	 * (all per-bus policy was dropped); the subscriber's filter is still
	 * in effect without being re-set.
	 */
	m = lin_open_bound(self->ifindex);
	ASSERT_GE(m, 0);
	ASSERT_EQ(0, lin_master(m, 1));
	ASSERT_EQ(0, run_uncond(m, 0x10));

	ASSERT_EQ(1, lin_recv(s, &f, LIN_RECV_MS));
	EXPECT_EQ(0x10, f.lin_id);
	close(m);		/* stop the 0x10 emitter */

	/* Prove the surviving filter is still 0x10-specific, not silently
	 * reset to the default match-all: drain queued 0x10 frames, then emit
	 * 0x20 and require silence (match-all would have delivered it).
	 * Bounded: if close() failed to stop the 0x10 emitter, fail fast here
	 * instead of looping until the kselftest timeout.
	 */
	for (i = 0; i < 16; i++) {
		if (lin_recv(s, &f, LIN_SLOT_US / 1000 + 5) != 1)
			break;
	}
	EXPECT_LT(i, 16);
	m = lin_open_bound(self->ifindex);
	ASSERT_GE(m, 0);
	ASSERT_EQ(0, lin_master(m, 1));
	ASSERT_EQ(0, run_uncond(m, 0x20));
	EXPECT_TRUE(lin_silent(s, LIN_SILENCE_MS));
	close(s);
	close(m);
}

TEST_F(lin_life, delete_unbinds_socket)
{
	int m = lin_open_bound(self->ifindex);
	int ret;

	ASSERT_GE(m, 0);
	ASSERT_EQ(0, lin_master(m, 1));

	ASSERT_EQ(0, lin_run("ip link del " LIN_IF));

	/* After the interface is gone the socket is unbound; per-bus ops are
	 * no longer supported.
	 */
	ret = lin_master(m, 1);
	EXPECT_EQ(-1, ret);
	EXPECT_EQ(EOPNOTSUPP, errno);
	close(m);
}

/* close() on a socket whose interface already went down must complete
 * promptly (the going-down drain already released its claims, so the
 * close-side drop finds nothing) and must leave no stale claim behind
 * after the interface returns.
 */
TEST_F(lin_life, close_during_down_is_clean)
{
	__u8 d[1] = { 1 };
	int m = lin_open_bound(self->ifindex);
	int p;

	ASSERT_GE(m, 0);
	ASSERT_EQ(0, lin_master(m, 1));
	ASSERT_EQ(0, run_uncond(m, 0x10));

	ASSERT_EQ(0, lin_run("ip link set " LIN_IF " down"));
	close(m);
	ASSERT_EQ(0, lin_run("ip link set " LIN_IF " up"));

	/* No stale master claim or publisher survives the down + close. */
	p = lin_open_bound(self->ifindex);
	ASSERT_GE(p, 0);
	EXPECT_EQ(0, lin_master(p, 1));
	ASSERT_EQ(0, lin_desc_uncond(p, 15, 0x10, 1, 0));
	EXPECT_EQ(0, lin_publish(p, 0x10, d, 1, 0));
	close(p);
}

/* Rebinding away from a downed interface: the socket must arrive
 * cleanly on the new interface and the old one must come back up with
 * its policy free.
 */
TEST_F(lin_life, rebind_away_while_down)
{
	struct sockaddr_lin addr = {};
	socklen_t len = sizeof(addr);
	int m = lin_open_bound(self->ifindex);
	int vlin1_idx, other;

	ASSERT_GE(m, 0);
	ASSERT_EQ(0, lin_run("ip link add vlin1 type vlin"));
	ASSERT_EQ(0, lin_run("ip link set vlin1 up"));
	vlin1_idx = if_nametoindex("vlin1");
	ASSERT_GT(vlin1_idx, 0);

	ASSERT_EQ(0, lin_master(m, 1));
	ASSERT_EQ(0, run_uncond(m, 0x10));
	ASSERT_EQ(0, lin_run("ip link set " LIN_IF " down"));

	ASSERT_EQ(0, lin_bind(m, vlin1_idx));
	ASSERT_EQ(0, getsockname(m, (struct sockaddr *)&addr, &len));
	EXPECT_EQ(vlin1_idx, addr.lin_ifindex);
	EXPECT_EQ(0, lin_master(m, 1));

	ASSERT_EQ(0, lin_run("ip link set " LIN_IF " up"));
	other = lin_open_bound(self->ifindex);
	ASSERT_GE(other, 0);
	EXPECT_EQ(0, lin_master(other, 1));
	close(other);
	close(m);
}

/* A master claim racing another socket's teardown (here: close(), whose
 * drain scrubs the holder's hardware state) sees the documented errno
 * surface: every failed attempt is -EBUSY (the role is genuinely held),
 * and once the holder's close has completed a retried claim succeeds.
 * The holder runs in a forked child so its close() is the socket's last
 * reference while the parent races claims against it.
 */
TEST_F(lin_life, claim_racing_release_sees_ebusy_then_wins)
{
	int pipefd[2];
	int other, i, ret;
	pid_t pid;
	char byte;

	ASSERT_EQ(0, pipe(pipefd));

	other = lin_open_bound(self->ifindex);
	ASSERT_GE(other, 0);

	pid = fork();
	ASSERT_GE(pid, 0);
	if (!pid) {
		__u8 d[1] = { 1 };
		union lin_sched_buf buf = {};
		int m = lin_open_bound(self->ifindex);
		int id;

		if (m < 0)
			_exit(1);
		if (lin_master(m, 1))
			_exit(1);
		/* Give the drain real work: one driver-loaded schedule
		 * describing eight IDs, each published.
		 */
		buf.s.slot_count = 8;
		buf.s.default_slot_us = LIN_SLOT_US;
		for (id = 0; id < 8; id++) {
			buf.s.slots[id].type = LIN_SCHED_TYPE_UNCOND;
			buf.s.slots[id].frame_count = 1;
			buf.s.slots[id].frames[0].id = 0x10 + id;
			buf.s.slots[id].frames[0].dlc = 1;
		}
		if (lin_sched_load(m, &buf, 8))
			_exit(1);
		for (id = 0; id < 8; id++)
			if (lin_publish(m, 0x10 + id, d, 1, 0))
				_exit(1);
		/* Signal the parent, then release everything via close()
		 * (the process exit closes m as its last reference).
		 */
		if (write(pipefd[1], "x", 1) != 1)
			_exit(1);
		_exit(0);
	}

	/* Close the parent's copy of the write end first: if the child
	 * _exit()s on a setup failure without writing, read() then sees
	 * EOF (0) and the ASSERT fails cleanly instead of blocking until
	 * the kselftest timeout.
	 */
	close(pipefd[1]);
	ASSERT_EQ(1, read(pipefd[0], &byte, 1));

	/* Race the claim against the child's teardown. The only legal
	 * failure is EBUSY, and the claim must succeed within a bounded
	 * number of retries once the child has exited.
	 */
	for (i = 0; i < 5000; i++) {
		ret = lin_master(other, 1);
		if (!ret)
			break;
		ASSERT_EQ(EBUSY, errno);
		usleep(1000);
	}
	EXPECT_EQ(0, ret);
	ASSERT_EQ(pid, waitpid(pid, &i, 0));
	EXPECT_TRUE(WIFEXITED(i) && !WEXITSTATUS(i));
	close(pipefd[0]);
	close(other);
}

/* The cluster bitrate is configuration-time state: every peer is
 * configured independently and the protocol cannot announce a change, so
 * a reprogram on a live interface is refused (SocketCAN's bit-timing
 * rule). The check precedes the driver capability gate, so it fires even
 * on vlin, which has no set_bitrate op at all.
 */
TEST_F(lin_life, bitrate_change_requires_down)
{
	LIN_REQUIRE_MANAGED_IFACE();

	ASSERT_EQ(0, lin_run("ip link set " LIN_IF " up"));
	EXPECT_EQ(-1, lin_set_bitrate(self->ifindex, "vlin", 19200));
	EXPECT_EQ(EBUSY, errno);

	/* Down, the state gate passes and the write lands: vlin accepts
	 * any spec legal rate (no wire), which arms the core's schedule
	 * slot timing validation. The rate stays configured on the
	 * shared interface afterwards, benign because every slot in
	 * this suite is at least LIN_SLOT_US (20 ms), far above the
	 * largest frame budget at 19200 (9042 us for DLC 8).
	 */
	ASSERT_EQ(0, lin_run("ip link set " LIN_IF " down"));
	EXPECT_EQ(0, lin_set_bitrate(self->ifindex, "vlin", 19200));

	ASSERT_EQ(0, lin_run("ip link set " LIN_IF " up"));
}

TEST_HARNESS_MAIN
