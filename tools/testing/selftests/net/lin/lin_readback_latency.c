// SPDX-License-Identifier: GPL-2.0
/*
 * Measure mcppks local TX readback latency through the PF_LIN UAPI.
 *
 * This is a hardware diagnostic, not an automatic kselftest. It claims the
 * master role, publishes one unconditional response and receives the
 * physically read-back frame with LIN_RAW_RECV_OWN_MSGS enabled.
 *
 * By default the schedule contains only the measured slot. mcppks therefore
 * emits the completed frame through its 150 ms RX-idle timer. The program
 * reports both the directly observable activation-to-socket latency and an
 * estimate of activation-to-final-CBUF2-report latency with that known timer
 * floor removed. That estimate is the number to compare with the historical
 * approximately 50 ms readback assumption.
 *
 * Passing -d uses a one-byte response and adds an unpublished delimiter slot
 * 5 ms after the measured slot. Its break closes the frame without the idle
 * timer, measuring normal scheduled UAPI delivery. DLC 1 is intentional: at
 * 19.2 kbit/s a DLC 8 frame takes about 6.46 ms on the wire and cannot fit in a
 * 5 ms slot. This mode includes the slot interval and the next header's
 * USB/event-stream latency, so it is a useful cross-check rather than a raw
 * USB-IN timestamp.
 *
 * Neither mode identifies the instant the first or last byte reached the RX
 * completion callback. Exact driver-internal or on-wire timing needs usbmon,
 * tracepoints, or an external LIN analyser.
 */

#include <errno.h>
#include <inttypes.h>
#include <poll.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

#include <net/if.h>
#include <sys/socket.h>

#include <linux/lin.h>
#include <linux/lin/bus.h>
#include <linux/lin/raw.h>
#include <linux/time_types.h>

#ifndef AF_LIN
#define AF_LIN 46
#endif
#ifndef PF_LIN
#define PF_LIN AF_LIN
#endif

#define TEST_ID                  0x10
#define DELIMITER_ID             0x11
#define IDLE_TEST_DLC            LIN_MAX_DLEN
#define DELIMITED_TEST_DLC       1U
#define TEST_SCHED_ID            0
#define IDLE_SLOT_US             LIN_SCHEDULE_SLOT_MAX_US
#define DELIMITER_SLOT_US        5000U
#define TEST_TIMEOUT_MS          800
#define DEFAULT_SAMPLES          50U
#define WARMUP_SAMPLES           3U

/* Current mcppks implementation detail, not a UAPI guarantee. */
#define MCPPKS_RX_IDLE_FLOOR_US  150000LL

union schedule_buffer {
	struct lin_schedule schedule;
	unsigned char bytes[sizeof(struct lin_schedule) +
			    2 * sizeof(struct lin_schedule_slot)];
};

struct sample {
	int64_t delivery_us;
	int64_t estimated_ingress_us;
	int64_t activate_us;
};

static int64_t timespec_diff_us(const struct timespec *end,
				const struct timespec *start)
{
	return (int64_t)(end->tv_sec - start->tv_sec) * 1000000LL +
	       (end->tv_nsec - start->tv_nsec) / 1000;
}

static int64_t kernel_timespec_diff_us(const struct __kernel_timespec *end,
				       const struct timespec *start)
{
	return (end->tv_sec - (int64_t)start->tv_sec) * 1000000LL +
	       (end->tv_nsec - start->tv_nsec) / 1000;
}

static int compare_i64(const void *a, const void *b)
{
	const int64_t av = *(const int64_t *)a;
	const int64_t bv = *(const int64_t *)b;

	return (av > bv) - (av < bv);
}

static int setopt_int(int fd, int option, int value)
{
	return setsockopt(fd, SOL_LIN_RAW, option, &value, sizeof(value));
}

static int open_lin_socket(const char *ifname)
{
	struct sockaddr_lin addr = {
		.lin_family = AF_LIN,
	};
	unsigned int ifindex;
	int fd;

	ifindex = if_nametoindex(ifname);
	if (!ifindex) {
		fprintf(stderr, "%s: unknown interface: %s\n", ifname,
			strerror(errno));
		return -1;
	}

	fd = socket(PF_LIN, SOCK_RAW, LIN_RAW);
	if (fd < 0) {
		perror("socket(PF_LIN)");
		return -1;
	}

	addr.lin_ifindex = ifindex;
	if (bind(fd, (struct sockaddr *)&addr, sizeof(addr)) < 0) {
		perror("bind(PF_LIN)");
		close(fd);
		return -1;
	}

	return fd;
}

static void fill_payload(uint8_t data[LIN_MAX_DLEN], uint8_t dlc)
{
	struct timespec now;
	uint32_t nonce;
	unsigned int i;

	if (clock_gettime(CLOCK_REALTIME, &now) < 0)
		now.tv_nsec = 0;
	nonce = (uint32_t)now.tv_nsec ^ (uint32_t)getpid();
	for (i = 0; i < dlc; i++)
		data[i] = (nonce >> (8 * (i % sizeof(nonce)))) ^ (0xa0 + i);
}

static int publish(int fd, const uint8_t data[LIN_MAX_DLEN], uint8_t dlc)
{
	struct lin_publish pub = {
		.lin_id = TEST_ID,
		.len = dlc,
	};

	memcpy(pub.data, data, dlc);
	return setsockopt(fd, SOL_LIN_RAW, LIN_RAW_PUBLISH, &pub, sizeof(pub));
}

static int load_schedule(int fd, bool delimited, uint8_t dlc)
{
	union schedule_buffer table = {};
	struct lin_schedule_slot *slot;
	unsigned int slots = delimited ? 2 : 1;
	socklen_t size = sizeof(table.schedule) +
			 slots * sizeof(struct lin_schedule_slot);

	table.schedule.sched_id = TEST_SCHED_ID;
	table.schedule.slot_count = slots;
	table.schedule.default_slot_us = IDLE_SLOT_US;

	slot = &table.schedule.slots[0];
	slot->type = LIN_SCHED_TYPE_UNCOND;
	slot->frame_count = 1;
	slot->slot_us = delimited ? DELIMITER_SLOT_US : IDLE_SLOT_US;
	slot->frames[0].id = TEST_ID;
	slot->frames[0].dlc = dlc;

	if (delimited) {
		slot = &table.schedule.slots[1];
		slot->type = LIN_SCHED_TYPE_UNCOND;
		slot->frame_count = 1;
		slot->slot_us = IDLE_SLOT_US;
		slot->frames[0].id = DELIMITER_ID;
		slot->frames[0].dlc = dlc;
	}

	return setsockopt(fd, SOL_LIN_RAW, LIN_RAW_SCHEDULE_LOAD,
			  &table, size);
}

static void drain_socket(int fd)
{
	struct lin_frame frame;

	while (recv(fd, &frame, sizeof(frame), MSG_DONTWAIT) >= 0)
		;
}

/* Receive the frame carrying @data and return its software RX timestamp. */
static int receive_sample(int fd, const uint8_t data[LIN_MAX_DLEN], uint8_t dlc,
			  struct __kernel_timespec *rx_timestamp)
{
	struct timespec deadline, now;

	if (clock_gettime(CLOCK_MONOTONIC, &deadline) < 0)
		return -1;
	deadline.tv_nsec += TEST_TIMEOUT_MS * 1000000L;
	deadline.tv_sec += deadline.tv_nsec / 1000000000L;
	deadline.tv_nsec %= 1000000000L;

	for (;;) {
		struct sockaddr_lin addr;
		struct lin_frame frame;
		char control[CMSG_SPACE(sizeof(*rx_timestamp))];
		struct iovec iov = {
			.iov_base = &frame,
			.iov_len = sizeof(frame),
		};
		struct msghdr msg = {
			.msg_name = &addr,
			.msg_namelen = sizeof(addr),
			.msg_iov = &iov,
			.msg_iovlen = 1,
			.msg_control = control,
			.msg_controllen = sizeof(control),
		};
		struct pollfd pfd = {
			.fd = fd,
			.events = POLLIN,
		};
		struct cmsghdr *cmsg;
		int64_t remaining_us;
		int timeout;
		int poll_ret;
		ssize_t len;

		if (clock_gettime(CLOCK_MONOTONIC, &now) < 0)
			return -1;
		remaining_us = timespec_diff_us(&deadline, &now);
		if (remaining_us <= 0) {
			errno = ETIMEDOUT;
			return -1;
		}
		timeout = (remaining_us + 999) / 1000;

		do {
			poll_ret = poll(&pfd, 1, timeout);
		} while (poll_ret < 0 && errno == EINTR);
		if (poll_ret < 0)
			return -1;
		if (!poll_ret) {
			errno = ETIMEDOUT;
			return -1;
		}

		memset(&frame, 0, sizeof(frame));
		memset(control, 0, sizeof(control));
		len = recvmsg(fd, &msg, 0);
		if (len < 0)
			return -1;
		if (msg.msg_flags & (MSG_TRUNC | MSG_CTRUNC)) {
			errno = EMSGSIZE;
			return -1;
		}
		if (len != sizeof(frame) || frame.lin_id != TEST_ID ||
		    frame.len != dlc || memcmp(frame.data, data, dlc))
			continue;

		for (cmsg = CMSG_FIRSTHDR(&msg); cmsg;
		     cmsg = CMSG_NXTHDR(&msg, cmsg)) {
			if (cmsg->cmsg_level == SOL_SOCKET &&
			    cmsg->cmsg_type == SO_TIMESTAMPNS_NEW &&
			    cmsg->cmsg_len >= CMSG_LEN(sizeof(*rx_timestamp))) {
				memcpy(rx_timestamp, CMSG_DATA(cmsg),
				       sizeof(*rx_timestamp));
				return 0;
			}
		}

		errno = ENOMSG;
		return -1;
	}
}

static unsigned int percentile_index(unsigned int count, unsigned int pct)
{
	return ((count * pct + 99) / 100) - 1;
}

static void print_summary(const char *name, const struct sample *samples,
			  unsigned int count, size_t offset)
{
	int64_t *values;
	int64_t sum = 0;
	unsigned int i;

	values = calloc(count, sizeof(*values));
	if (!values) {
		perror("calloc(summary)");
		return;
	}

	for (i = 0; i < count; i++) {
		values[i] = *(const int64_t *)((const char *)&samples[i] + offset);
		sum += values[i];
	}
	qsort(values, count, sizeof(*values), compare_i64);

	printf("%-27s min=%8" PRId64 "  mean=%8" PRId64
	       "  p50=%8" PRId64 "  p95=%8" PRId64 "  p99=%8" PRId64
	       "  max=%8" PRId64 " us\n",
	       name, values[0], sum / count,
	       values[percentile_index(count, 50)],
	       values[percentile_index(count, 95)],
	       values[percentile_index(count, 99)], values[count - 1]);
	free(values);
}

static void usage(const char *program)
{
	fprintf(stderr,
		"Usage: %s [-d] IFACE [SAMPLES]\n"
		"  default: one idle slot; report an inferred final-CBUF2 time\n"
		"  -d: use a DLC-1 frame and a delimiter after 5000 us\n",
		program);
}

int main(int argc, char **argv)
{
	struct lin_filter filter = {
		.lin_id = TEST_ID,
		.id_mask = LIN_ID_MASK,
	};
	struct sample *samples = NULL;
	unsigned int count = DEFAULT_SAMPLES;
	unsigned int completed = 0;
	unsigned int iteration;
	bool schedule_active = false;
	bool schedule_loaded = false;
	bool delimited = false;
	bool published = false;
	bool master = false;
	uint8_t data[LIN_MAX_DLEN];
	uint8_t dlc;
	int timestamping = 1;
	int sched_id = TEST_SCHED_ID;
	int fd = -1;
	int option;
	int ret = EXIT_FAILURE;

	while ((option = getopt(argc, argv, "dh")) != -1) {
		switch (option) {
		case 'd':
			delimited = true;
			break;
		case 'h':
			usage(argv[0]);
			return EXIT_SUCCESS;
		default:
			usage(argv[0]);
			return EXIT_FAILURE;
		}
	}

	if (optind >= argc || optind + 2 < argc) {
		usage(argv[0]);
		return EXIT_FAILURE;
	}
	if (optind + 1 < argc) {
		char *end;
		unsigned long value = strtoul(argv[optind + 1], &end, 0);

		if (*end || !value || value > 10000) {
			fprintf(stderr, "invalid sample count: %s\n",
				argv[optind + 1]);
			return EXIT_FAILURE;
		}
		count = value;
	}
	dlc = delimited ? DELIMITED_TEST_DLC : IDLE_TEST_DLC;

	samples = calloc(count, sizeof(*samples));
	if (!samples) {
		perror("calloc");
		return EXIT_FAILURE;
	}

	fd = open_lin_socket(argv[optind]);
	if (fd < 0)
		goto out;
	if (setsockopt(fd, SOL_SOCKET, SO_TIMESTAMPNS_NEW,
		       &timestamping, sizeof(timestamping)) < 0) {
		perror("SO_TIMESTAMPNS_NEW");
		goto out;
	}
	if (setsockopt(fd, SOL_LIN_RAW, LIN_RAW_FILTER,
		       &filter, sizeof(filter)) < 0) {
		perror("LIN_RAW_FILTER");
		goto out;
	}
	if (setopt_int(fd, LIN_RAW_RECV_OWN_MSGS, 1) < 0) {
		perror("LIN_RAW_RECV_OWN_MSGS");
		goto out;
	}
	if (setopt_int(fd, LIN_RAW_MASTER, 1) < 0) {
		perror("LIN_RAW_MASTER");
		goto out;
	}
	master = true;

	if (load_schedule(fd, delimited, dlc) < 0) {
		perror("LIN_RAW_SCHEDULE_LOAD");
		goto out;
	}
	schedule_loaded = true;

	fill_payload(data, dlc);
	if (publish(fd, data, dlc) < 0) {
		perror("LIN_RAW_PUBLISH");
		goto out;
	}
	published = true;

	printf("interface=%s id=0x%02x dlc=%u samples=%u warmups=%u\n",
	       argv[optind], TEST_ID, dlc, count, WARMUP_SAMPLES);
	if (delimited) {
		printf("mode=delimiter delimiter-id=0x%02x interval=%u us\n",
		       DELIMITER_ID, DELIMITER_SLOT_US);
		puts("The 5 ms mode requires roughly 15.2 kbit/s or faster.");
		printf("Values include the slot interval and next-header delivery; "
		       "no idle-timer subtraction is applied.\n\n");
	} else {
		printf("mode=idle slot=%u us idle-close=%lld us\n",
		       IDLE_SLOT_US, MCPPKS_RX_IDLE_FLOOR_US);
		puts("The CBUF2 estimate subtracts the current driver's idle-close floor.");
		puts("It is not a tracepoint measurement and assumes bitrate >= 1158 baud.\n");
	}
	printf("sample  activate-call(us)  socket-delivery(us)");
	if (!delimited)
		printf("  estimated-CBUF2(us)");
	putchar('\n');

	for (iteration = 0; iteration < count + WARMUP_SAMPLES; iteration++) {
		struct __kernel_timespec rx;
		struct timespec before, after;
		struct sample result;

		drain_socket(fd);

		/* SO_TIMESTAMPNS uses the realtime clock. Timestamp before the
		 * activation call because the first slot is queued asynchronously
		 * and may fire before setsockopt() returns.
		 */
		if (clock_gettime(CLOCK_REALTIME, &before) < 0) {
			perror("clock_gettime");
			goto out;
		}
		if (setopt_int(fd, LIN_RAW_SCHEDULE_ACTIVATE, sched_id) < 0) {
			perror("LIN_RAW_SCHEDULE_ACTIVATE");
			goto out;
		}
		schedule_active = true;
		if (clock_gettime(CLOCK_REALTIME, &after) < 0) {
			perror("clock_gettime");
			goto out;
		}

		if (receive_sample(fd, data, dlc, &rx) < 0) {
			fprintf(stderr, "iteration %u: no matching readback: %s\n",
				iteration, strerror(errno));
			goto out;
		}

		if (setsockopt(fd, SOL_LIN_RAW, LIN_RAW_SCHEDULE_STOP,
			       NULL, 0) < 0) {
			perror("LIN_RAW_SCHEDULE_STOP");
			goto out;
		}
		schedule_active = false;
		/* Avoid phase-locking every activation to a periodic firmware or
		 * USB flush interval. This is outside the measured interval.
		 */
		usleep(5000U + (iteration * 7919U) % 20000U);

		result.activate_us = timespec_diff_us(&after, &before);
		result.delivery_us = kernel_timespec_diff_us(&rx, &before);
		result.estimated_ingress_us = result.delivery_us -
					      MCPPKS_RX_IDLE_FLOOR_US;

		if (iteration < WARMUP_SAMPLES)
			continue;

		samples[completed] = result;
		printf("%6u  %17" PRId64 "  %19" PRId64,
		       completed, result.activate_us, result.delivery_us);
		if (!delimited)
			printf("  %19" PRId64, result.estimated_ingress_us);
		putchar('\n');
		completed++;
	}

	putchar('\n');
	print_summary("socket delivery", samples, completed,
		      offsetof(struct sample, delivery_us));
	if (!delimited)
		print_summary("estimated CBUF2 arrival", samples, completed,
			      offsetof(struct sample, estimated_ingress_us));
	print_summary("schedule activation call", samples, completed,
		      offsetof(struct sample, activate_us));
	ret = EXIT_SUCCESS;

out:
	if (fd >= 0) {
		if (schedule_active)
			(void)setsockopt(fd, SOL_LIN_RAW, LIN_RAW_SCHEDULE_STOP,
					 NULL, 0);
		if (published)
			(void)setopt_int(fd, LIN_RAW_UNPUBLISH, TEST_ID);
		if (schedule_loaded)
			(void)setopt_int(fd, LIN_RAW_SCHEDULE_DELETE,
					 TEST_SCHED_ID);
		if (master)
			(void)setopt_int(fd, LIN_RAW_MASTER, 0);
		close(fd);
	}
	free(samples);
	return ret;
}
