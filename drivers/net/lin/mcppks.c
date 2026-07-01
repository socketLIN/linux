// SPDX-License-Identifier: GPL-2.0
/*
 * mcppks.c - LIN over the Microchip PICkit Serial analyzer family
 *
 * Author: Kyle Bader <kyle.bader94@gmail.com>
 * Copyright (c) 2026 Kyle Bader
 *
 * Protocol provenance. The analyzer runs a derivative of the PICkit
 * Serial Analyzer firmware, whose sources Microchip publishes, so the
 * wire format below is documented rather than guessed:
 *
 *   - PICkit Serial Analyzer firmware v0305 sources (PKS-0305.zip,
 *     comm_lin.h / comm_lin.c) define the LIN tag namespace this
 *     driver speaks. Tags are direction specific and the two
 *     directions overlap numerically: 0x86 is SPROFILE_ID_WRITE
 *     inbound but EVENT_CHECKSUM_ERR outbound, 0x87 is
 *     SPROFILE_ID_READ inbound but EVENT_IDPARITY_ERR outbound.
 *   - PICkit Serial Analyzer User's Guide (DS51647C) chapter 11
 *     documents the Exec layer (0x05 = CBUF3_WRITE) and the subset of
 *     LIN tags present in the base product. Table 11-46 note 1 states
 *     that transmitted frames must carry a host computed checksum,
 *     "data bytes are simply transmitted verbatim", which is why
 *     mcppks_send_header() appends one.
 *   - PICkitS DLL function prototypes v2.4 (page 61) documents
 *     Write_Slave_Profile() as changing "the data associated with an
 *     existing slave profile only".
 *   - The LIN Serial Analyzer guide (rev 2) delegates both firmware
 *     and DLL documentation to DS51647.
 */

#define pr_fmt(fmt) KBUILD_MODNAME ": " fmt

#include <linux/atomic.h>
#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/errno.h>
#include <linux/if_arp.h>
#include <linux/init.h>
#include <linux/module.h>
#include <linux/netdevice.h>
#include <linux/overflow.h>
#include <linux/skbuff.h>
#include <linux/slab.h>
#include <linux/usb.h>
#include <linux/workqueue.h>

#include <linux/lin.h>
#include <linux/lin/bus.h>
#include <linux/lin/dev.h>
#include <linux/lin/error.h>
#include <linux/lin/sched.h>
#include <uapi/linux/lin/bus.h>

#define DRV_NAME		"mcppks"

#define MCPPKS_VENDOR_ID	0x04d8	/* Microchip Technology, Inc. */
#define MCPPKS_APGDT001_ID	0x0a04	/* LIN Serial Analyzer (APGDT001) */
#define MCPPKS_DV164122_ID	0x0036	/* PICkit Serial Analyzer (DV164122) */

/* Single 64-byte HID report per direction (per device descriptor). */
#define MCPPKS_PACKET_SIZE	64

/* Floor for the RX frame timeout, the deadline after which a frame still
 * sitting in the builder is closed because no further bus activity is
 * coming to end it.
 *
 * This is a HOST side inactivity bound, not a wire time measurement. The
 * firmware batches events in CBUF2 and flushes them on a byte count
 * or a timer (CB[3] / CB[4], ~1.2 ms here), so a frame's bytes can
 * legitimately arrive split across two flushes. The floor must
 * outlast a flush interval plus a USB polling interval, roughly
 * 2.3 ms, or the close would fire between them and truncate a frame
 * that was merely still in the device. Sized an order of magnitude
 * above that and well below the 500 ms the on wire selftests allow.
 *
 * Only frames of unknown length reach this at all: a frame whose
 * description supplies a length closes on the last byte, and a
 * running schedule closes the rest by the next slot's break. So in
 * practice this only ends an unknown length frame after the bus goes
 * quiet, which is exactly the case nothing else is coming for.
 */
#define MCPPKS_RX_TIMEOUT_FLOOR_MS	20

/* Settle time between cold reset and the next command. The Java demo
 * uses Thread.sleep(500) between bring-up steps; on bare metal much
 * less is fine — 50 ms covers the firmware's internal reset path with
 * plenty of margin without slowing the bring-up sequence noticeably.
 */
#define MCPPKS_RESET_SETTLE_MS	50
/* One ceiling for every bounded wait on the device: a TX completion
 * and the status reply. Neither waits on firmware work; the reference
 * source's service loop is delay free (its only
 * blocking waits are the bootloader reboot delay and the EEPROM write
 * spin, behind commands this driver never sends), so every wait here
 * is bounded by USB transport alone. The worst legitimate case is the
 * status reply at roughly one OUT exchange plus one IN polling
 * interval, near 12 ms at stock polling, so this ceiling is margin,
 * not expectation: it exists to fail a wedged device or controller
 * quickly instead of hanging process context.
 */
#define MCPPKS_DEV_TIMEOUT_MS	200

/* Pool sizes. RX is sized to absorb back-to-back events without missing
 * a poll; the firmware emits at most one report per IN poll, so 4
 * in-flight URBs keeps the endpoint covered while completions are
 * processed. TX retains four general asynchronous contexts for burst
 * headroom, plus one dedicated policy context below. Runtime users of
 * the general pool fail soft on exhaustion: a dropped header refires
 * next slot, a failed retire keeps its freshness claim and repolls, and
 * a missed wake pulse retries next tick. A burst can exceed any fixed
 * pool (one RX completion can fire several retires), which is why the
 * design leans on fail soft rather than sizing.
 */
#define MCPPKS_RX_BUF_CNT	4
#define MCPPKS_TX_BUF_CNT	4

/* --- MCPPKS wire-format constants (from LINWriteProcessor / LINReadParserFrame) --- */

/* IN report discriminators, the EXEC tag at byte 0. A status packet
 * (reply to cmd 0x01 0x02 or 0x0B id) opens with EXEC_TAG_PACKET_ID,
 * a CBUF2 event packet opens with EXEC_TAG_CBUF2_DATA followed by a
 * payload byte count. No other leading tag is a packet type the
 * firmware emits.
 */
#define MCPPKS_EXEC_TAG_PACKET_ID	0x88
#define MCPPKS_EXEC_TAG_CBUF2_DATA	0x86

/* Status packet fixed layout (exec_packet_status): a skeleton of EXEC
 * tags at fixed offsets wrapping the firmware version, the 24 byte
 * control block echo, the 20 byte status block, and the three cbuf
 * used/unused pairs. 58 bytes, always a single report (exec_svc emits
 * at most one per pass, status before any CBUF2 flush).
 */
#define MCPPKS_ST_LEN		58
#define MCPPKS_ST_ID		1	/* echoed request cookie */
#define MCPPKS_ST_FW_MINOR	3
#define MCPPKS_ST_FW_MAJOR	4
#define MCPPKS_ST_SB(n)		(31 + (n))	/* status block */
#define MCPPKS_ST_CBUF3_USED	56
#define MCPPKS_ST_CBUF3_UNUSED	57
/* skeleton tags, verified before any offset above is trusted */
#define MCPPKS_EXEC_TAG_FW_VER	0x81	/* at [2] */
#define MCPPKS_EXEC_TAG_CB_DATA	0x82	/* at [5] */
#define MCPPKS_EXEC_TAG_SB_DATA	0x83	/* at [30] */
#define MCPPKS_EXEC_TAG_CBUFS	0x84	/* at [51] */

/* Status block bytes the health check consumes. All of these are
 * sticky until a firmware side clear, so the consumer acts on rising
 * edges against the last seen value only.
 */
#define MCPPKS_SB0_CBUF1_OVF	BIT(1)	/* script buffer overflowed */
#define MCPPKS_SB0_CBUF2_OVF	BIT(2)	/* event buffer overflowed */
#define MCPPKS_SB0_CBUF3_OVF	BIT(3)	/* profile buffer overflowed */
#define MCPPKS_SB0_DATA_ERR	BIT(4)	/* malformed OUT report */
#define MCPPKS_SB4_INIT_ERR	BIT(2)	/* mode init failed */
#define MCPPKS_SB4_BAD_CMND	BIT(4)	/* script engine rejected a tag */
#define MCPPKS_SB4_CBUF2_OVF	BIT(5)	/* comm level event overflow */

/* COMM mode register values (CB[8] request, SB[6] live readback). */
#define MCPPKS_COMM_MODE_LIN	0x0a

/* Ceiling on the reseat report's profile payload (count byte value):
 * the 64 byte report less the three header bytes and the end of data
 * tag. Stricter than any plausible CBUF3 capacity reading until a
 * multi report upload exists.
 */
#define MCPPKS_PROF_PAYLOAD_MAX	(MCPPKS_PACKET_SIZE - 4)

/* Main command bytes (byte 0 of an OUT report). MCPPKS_CMD_CONTROL
 * takes a sub-command byte: 00 cold reset, 01 warm reset, 02 status
 * request, 07 comm clear.
 */
#define MCPPKS_CMD_CONTROL	0x01
#define MCPPKS_CMD_WRITE_CB	0x02	/* write Control Block (config) */
#define MCPPKS_CMD_SCRIPT	0x03	/* run firmware script (incl. TX) */

/* Synchronous header_send op: wait margin covering firmware command
 * digestion after the device has confirmed taking the report.
 */
#define MCPPKS_HEADER_SEND_MARGIN_MS	20
#define MCPPKS_CMD_SLAVE_PROF	0x05	/* slave-profile data */
#define MCPPKS_CMD_CLR_CBUF1	0x08	/* clear circular buffer 1 */
#define MCPPKS_CMD_CLR_CBUF2	0x09	/* clear circular buffer 2 */
#define MCPPKS_CMD_CLR_CBUF3	0x0a	/* clear circular buffer 3 */
#define MCPPKS_CMD_SPECIAL_STAT	0x0b	/* status rq, operand echoed at
					 * reply byte 1 (vendor used 0xAB)
					 */

/* Control sub-commands (byte 1 when main = MCPPKS_CMD_CONTROL). */
#define MCPPKS_SUB_COLD_RESET	0x00
#define MCPPKS_SUB_WARM_RESET	0x01
#define MCPPKS_SUB_STATUS_REQ	0x02	/* legacy form, replies with id 0,
					 * superseded by CMD_SPECIAL_STAT
					 */
#define MCPPKS_SUB_COMM_CLEAR	0x07

/* Control Block layout (offsets within the 24-byte CB region, as
 * carved out by the Java demo's CB_START_INDEX=7 / START_OF_STATUS_BLOCK=32
 * split of the 65-byte buffer):
 *   CB+0   flags: bit7 = flush_on_time, bit6 = flush_on_count
 *   CB+3   flush byte count
 *   CB+4   flush interval (units of 0.409 ms)
 *   CB+22  baud register low byte
 *   CB+23  baud register high byte
 *
 * Baud register encoding (from LINWriteProcessor.loadStatusPacketWithBaudRate):
 *   reg = round(20e6 / baud / 4) - 1
 *       = round(5e6 / baud) - 1
 * Default reg = 499 (= 10000 baud). For 19200 baud, reg = 259.
 */
#define MCPPKS_CB_REG_BAUD_LO	22
#define MCPPKS_CB_REG_BAUD_HI	23

/* CBUF2 tagged event stream — tag classifier */
#define MCPPKS_TAG_COMMON_MASK	0x10	/* common tag range 0x10..0x1F */
#define MCPPKS_TAG_LIN_MASK	0x80	/* LIN tag range 0x80..0x88 */

/* Common (cross-protocol) event tags. */
#define MCPPKS_TAG_DATA_BYTE	0x10	/* + 1 byte */
#define MCPPKS_TAG_DATA_BYTES	0x11	/* + count, + count bytes */
#define MCPPKS_TAG_MACRO_LOOP	0x12	/* + 2 bytes count */
#define MCPPKS_TAG_EVENT_TIME	0x13	/* + 2 bytes LE */
#define MCPPKS_TAG_TIME_ROLLOVER	0x14
#define MCPPKS_TAG_MACRO_DONE	0x15	/* + 2 bytes */
#define MCPPKS_TAG_MACRO_ROLLOVER	0x16
#define MCPPKS_TAG_MACRO_ABORT	0x17	/* + 2 bytes count */
#define MCPPKS_TAG_TIMEOUT_AB0	0x18
#define MCPPKS_TAG_TIMEOUT_AB1	0x19
#define MCPPKS_TAG_STATUS_ERR	0x1a	/* + 1 byte */
#define MCPPKS_TAG_END_OF_SCRIPT	0x1b
#define MCPPKS_TAG_MARKER		0x1c	/* + 1 byte (0x77 = script complete) */

/* LIN-specific event tags. */
#define MCPPKS_TAG_LIN_BYTE_RX	0x80
#define MCPPKS_TAG_LIN_BYTE_TX	0x81
#define MCPPKS_TAG_LIN_STATUS_ERR	0x82	/* + 1 byte SB[12] register */
#define MCPPKS_TAG_LIN_BREAK_RX	0x83
#define MCPPKS_TAG_LIN_BREAK_TX	0x84
#define MCPPKS_TAG_LIN_AUTO_BAUD	0x85	/* + 2 bytes */
#define MCPPKS_TAG_LIN_CHECKSUM_ERR 0x86	/* + 1 byte profile PID */
#define MCPPKS_TAG_LIN_ID_PARITY_ERR 0x87	/* + 1 byte received PID */
#define MCPPKS_TAG_LIN_SPROF_DATA	0x88	/* + id, nbytes, data bytes */

/* SB[12] LIN status error register bits, the 0x82 event payload (also
 * readable in the status packet's status block).
 */
#define MCPPKS_LIN_STAT_FERR	BIT(0)	/* UART framing error */
#define MCPPKS_LIN_STAT_OERR	BIT(1)	/* UART receive overrun */
#define MCPPKS_LIN_STAT_AFAULT	BIT(2)	/* bus activity fault */
#define MCPPKS_LIN_STAT_ABAUDERR	BIT(3)	/* autobaud out of range */
#define MCPPKS_LIN_STAT_INITERR	BIT(6)	/* mode init failure */
#define MCPPKS_LIN_STAT_KNOWN	(MCPPKS_LIN_STAT_FERR | \
				 MCPPKS_LIN_STAT_OERR | \
				 MCPPKS_LIN_STAT_AFAULT | \
				 MCPPKS_LIN_STAT_ABAUDERR | \
				 MCPPKS_LIN_STAT_INITERR)

/* Outbound script tags (CMD_SCRIPT payload). Inbound event tag numbers
 * overlap these with different meanings, keep the namespaces apart
 * (see the direction table in the file header comment).
 */
#define MCPPKS_SCRIPT_LIN_XMT_FRAME	0x84	/* break + sync + operand */
#define MCPPKS_SCRIPT_LIN_XMT_DATA	0x81	/* raw bytes, no break, no sync */
#define MCPPKS_SCRIPT_MARKER	0x1f	/* echoes operand as a 0x1C event */
/* Marker operand: comes back in the 0x1C event when the script engine
 * passes it, and 0x77 specifically also forces a CBUF2 flush (a
 * hardcoded firmware hook), so the value is load bearing, not a cookie.
 */
#define MCPPKS_SCRIPT_COMPLETE	0x77

/* --- driver state --- */

/* A URB and its DMA-coherent one-report buffer, the unit of both
 * pools: TX slots are allocated and released per command, RX URBs
 * stay armed from probe to disconnect.
 */
struct mcppks_urb_buf {
	struct urb	*urb;
	u8		*buf;
};

/* Frame builder state: the firmware delivers LIN bytes one at a time
 * via the common DATA_BYTE tag; we assemble them into a frame (PID +
 * data + checksum) and emit an skb when the build terminates. The
 * Java reference (LIN.java) uses the same "9 bytes including PID and
 * checksum" upper bound; we follow it.
 *
 * Termination is by the frame's known length where the description
 * supplies one (the common case, and the only one that matters for
 * event answers), otherwise by the next break, by the timeout close when
 * the bus goes quiet with a frame still open, or by a device error
 * event.
 * NOT by the script marker: the firmware's script engine advances
 * while the last transmitted byte is still in the shift register, a
 * full character time before that byte's receive echo, so the marker
 * arrives mid frame for anything we transmit with a payload.
 */
#define MCPPKS_BUILDER_MAX	(1 + LIN_MAX_DLEN + 1)	/* PID + 8 data + chk */

struct mcppks_rx_assembler {
	u8	bytes[MCPPKS_BUILDER_MAX];
	u8	count;
	/* Response bytes past the builder's capacity, saturating. A
	 * legal LIN response cannot overflow it, so any surplus means
	 * the response was longer than the protocol allows (or two
	 * nodes answered over each other) and the frame is tagged
	 * LIN_ERR_DLC rather than silently truncated to something that
	 * could validate as clean.
	 */
	u8	surplus;
	bool	have_pid;
	/* Total bytes this frame should carry (PID + data + checksum), or 0
	 * while the length is still unknown. Resolved from the frame
	 * description once the PID, and for an event trigger the answering
	 * member in data[0], have arrived. Reaching it closes the frame
	 * without waiting for the next break.
	 */
	u8	expect;
	/* The frame was closed on its known length, so the response is over
	 * and only a break may legitimately follow. Any further data byte is
	 * a responder overrunning its declared DLC: count it as surplus
	 * rather than letting it open a new frame with a bogus PID.
	 */
	bool	awaiting_break;
	u32	err_mask;	/* accumulated LIN_ERR_* bits for this frame */
};

/* General TX. The URB pool is allocated from @free_mask under
 * @lock. Policy commands do not draw from the pool at all:
 * they go through the kernel's synchronous helper (see
 * mcppks_submit_cmd_sync) with @sync_cmd_buf as their one
 * DMA-able report, safe because the core's policy_lock admits
 * one policy operation at a time.
 */
struct mcppks_tx_ctx {
	spinlock_t		lock;		/* @free_mask */
	unsigned long		free_mask;	/* bit i = buf[i] free */
	struct mcppks_urb_buf	buf[MCPPKS_TX_BUF_CNT];
	u8			*sync_cmd_buf;
};

/* RX capture: the always armed URB ring and the frame assembler
 * it feeds, everything below @lock is under it.
 */
struct mcppks_rx_ctx {
	struct mcppks_urb_buf	buf[MCPPKS_RX_BUF_CNT];
	/* Serialises the RX assembler between the URB completions
	 * and the frame timeout timer, which is the only other context
	 * that touches the builder. Nests outside @resp_lock (emit
	 * reads the response table under it) and is taken with
	 * interrupts disabled so the process context scrub in
	 * ndo_open cannot be preempted by a completion on the same
	 * CPU.
	 */
	spinlock_t		lock;
	/* Closes a frame the bus never ends. Armed whenever the
	 * builder holds something and stood down when it does not,
	 * so it fires only when activity stops mid frame, see
	 * mcppks_rx_timeout_arm().
	 */
	struct timer_list	timeout;
	/* Frames may reach sockets. Closed across the whole of
	 * ndo_open, because netif_running() is already true there
	 * (__dev_open sets the START bit before calling us) and so
	 * cannot serve as the delivery gate: everything the parser
	 * sees during a bring-up belongs to the previous session or
	 * to the reset sequence. Written and read under @lock,
	 * which every emit path holds.
	 */
	bool			deliver;
	/* Assembler state. All RX URBs sit on one interrupt-IN pipe
	 * and an HCD gives back interrupt transfers from a single
	 * work item, so completions are strictly serialised and
	 * ordered even though several URBs are armed. The only
	 * writer outside that path is the ndo_open scrub, which
	 * runs when no session is delivering (the @deliver gate in
	 * mcppks_emit_frame is still closed).
	 */
	struct mcppks_rx_assembler	assembler;
	/* Reassembly of a tag split across report boundaries:
	 * supported device output under sustained traffic, the
	 * vendor parser keeps its array and resumes
	 * (LINReadParserFrame, m_we_need_next_packet_to_continue),
	 * so a truncated tag is normal, not damage. The incomplete
	 * tail waits here for the next report. RX completion
	 * context only, like @build.
	 */
	u8			carry[MCPPKS_PACKET_SIZE];
	u8			carry_len;
	/* One shot header_send expectation. Armed before the
	 * script is submitted so the echo cannot beat it, matched
	 * by the readback (a master one shot's header and payload
	 * are both ours), cleared on the first close of that ID or
	 * at op exit so a stale expectation cannot claim a later
	 * unrelated frame. The op is serialised by the core's
	 * policy_lock, one at a time. Grants the frame MASTER and
	 * PUBLISHER ownership and gives close on length the exact
	 * length of an ID no description covers.
	 */
	bool			hs_pending;
	u8			hs_id;
	u8			hs_len;
	bool			hs_enh;
	u8			hs_data[LIN_MAX_DLEN];
	/* Running bus timestamp accumulator. The firmware emits
	 * per-event 16-bit µs offsets (TAG_EVENT_TIME, units of
	 * 409.6 µs) and bumps a rollover counter every ~26.84 s
	 * (TAG_TIME_ROLLOVER). We keep the running sum here so
	 * cross-rollover frames carry a monotonic timestamp. Not
	 * yet plumbed to the skb; surfacing it is a follow-up.
	 */
	u64			evtime_rollover_us;
};

/* Bus sleep state (LIN_CAP_WAKEUP), all under @rx.lock, which is
 * where bus activity is observed. The firmware has no sleep mode
 * and never stops capturing, so the state is purely host side
 * classification: any wire content while asleep is a wakeup,
 * matching the UART engine's wake on activity. @wake_pending
 * tracks a running pulse cluster, confirmed by remote activity
 * or exhausted into LIN_F_WAKEUP_FAILED. @echo_pending arms
 * consumption of our own pulse read back by the capture, which
 * must neither seed the frame builder nor confirm our own
 * cluster. @wake_earliest spaces clusters LIN_WAKE_INTER_GAP_NS
 * apart. @idle_work is the idle auto sleep, re armed by every
 * observed byte or break, @wake_work drives the cluster.
 */
struct mcppks_sleep {
	enum lin_sleep_state	state;
	bool			wake_pending;
	u8			wake_pulses;
	bool			echo_pending;
	u8			echo_byte;
	ktime_t			wake_earliest;
	struct delayed_work	idle_work;
	struct delayed_work	wake_work;
};

/* Status request machinery. @done is signalled by the RX path on
 * the status packet whose echoed id matches the armed cookie,
 * turning a status request into a synchronous barrier, now used
 * once per interface open (the post warm reset verification, the
 * sequence's single status round trip).
 *
 * @lock serialises status requesters. Correlation is the
 * rotating cookie: one outstanding request at a time, its reply
 * matched by the echoed id, so a reply left floating by a timed
 * out barrier mismatches every later barrier and is dropped
 * instead of satisfying one it does not answer. @cookie_seq is
 * the rotation counter under @lock, @cookie is the armed
 * expectation (0 = no waiter, never a valid cookie, the legacy
 * id-less request form echoes 0), @buf the matched reply.
 * @rx_lock makes the RX side's match, copy and complete one
 * atom against the requester's arm and disarm: without it a
 * reply abandoned by a timed out waiter can pass the cookie
 * test, stall, and then complete a newly armed waiter with the
 * stale packet.
 */
struct mcppks_status {
	struct mutex		lock;		/* one requester */
	spinlock_t		rx_lock;	/* RX vs requester */
	u8			id_seq;
	u8			await_id;
	u8			buf[MCPPKS_PACKET_SIZE];
	struct completion	done;
	/* Last seen sticky status block error bytes, RX
	 * completion context only, for edge triggered health
	 * reporting.
	 */
	u8			health_sb0;
	u8			health_sb4;
	u8			health_sb12;
};

struct mcppks {
	struct usb_device	*udev;
	struct usb_interface	*intf;
	struct net_device	*netdev;

	/* Endpoint addresses (cached at probe). */
	u8			ep_in;
	u8			ep_out;
	int			ep_in_interval;
	int			ep_out_interval;

	struct mcppks_tx_ctx	tx;
	struct mcppks_rx_ctx	rx;
	struct mcppks_sleep	sleep;

	atomic_t		stopping;	/* set by disconnect: fail all
						 * later command submits fast
						 * (-ENODEV), the device is gone
						 */

	/* Master schedule engine.
	 *
	 * The device firmware has no hardware schedule engine, so the
	 * shared lin_scheduler state machine (dev/sched.c) runs here on
	 * a software cadence: @engine is a per slot delayed work that
	 * fires the due slot and re arms itself with the slot's
	 * duration. lin_scheduler_advance() still arms the library's
	 * @next_slot deadline, but the work's own delay is the cadence.
	 * The ktime gate in lin_scheduler_due_slot() is for deadline
	 * driven engines (the UART kthread), a jiffies rounded work
	 * firing marginally early must not skip a slot.
	 *
	 * Per-slot timing is the slot's slot_us measured from the
	 * previous slot's fire. The TX itself is async (URB submit),
	 * the engine does not block for completion, so the slot_us
	 * cadence is honoured at the host even if a TX URB takes a few
	 * ms to actually leave the host.
	 *
	 * @sched_lock is the caller lock every lin_scheduler_* helper
	 * expects, and also covers the driver's divert hand off and
	 * event window state. The master role claim rides the
	 * scheduler's LIN_SCHED_F_MASTER_RUNNING bit, written by the
	 * master_start/master_stop ops under the core's policy_lock,
	 * read lock free from the RX path (an unanswered header is
	 * reportable only while every header on the bus is ours).
	 */
	spinlock_t		sched_lock;
	struct lin_scheduler	scheduler;
	struct mcppks_status	status;

	struct delayed_work	engine;

	/* Event-triggered slot resolution.
	 *
	 * After firing a trigger header the engine notes the awaited trigger
	 * (@ev_await/@ev_trigger) and its collision-resolving schedule
	 * (@ev_cr_sched_id). The RX path (mcppks_emit_frame) interprets the
	 * answer from the wire: a corrupt response — two members answering one
	 * trigger garble the slot (checksum/bus/parity) — sets @cr_request to
	 * 1 + the CR sched_id; a clean answer or silence needs nothing. The
	 * engine services @cr_request at a slot boundary through the
	 * scheduler's divert state, running the CR schedule for one
	 * pass and resuming the interrupted schedule where it left off.
	 *
	 * @ev_await/@ev_trigger/@ev_cr_sched_id are engine-written under
	 * @sched_lock and read lock-free from the RX completion (best-effort
	 * match hints); @cr_request is the atomic hand-off carrying the
	 * actual divert decision.
	 */
	bool			ev_await;
	/* Two-boundary expiry for @ev_await: the buffered echo can trail
	 * into the next slot's dispatch, so a still-armed window survives
	 * one extra boundary and expires at the second. Engine context
	 * under @sched_lock.
	 */
	bool			ev_stale;
	u8			ev_trigger;
	u8			ev_cr_sched_id;
	atomic_t		cr_request;	/* 0 = none; else 1 + CR sched_id */

	/* Reseats in flight (a policy op and an RX completion retire can
	 * each run one). While one is in flight the response table is
	 * being replaced, so the schedule engine stands its slots down
	 * (mcppks_reseat_pending) and RX side retires defer
	 * (mcppks_ev_retire_locked).
	 */
	atomic_t		resync_busy;

	/* Slave-publisher response table.
	 *
	 * Each set_response stores one entry here; clear_response drops one.
	 * After every mutation we reseat the firmware: clear CBUF3 and
	 * resend the full encoded set in ONE report (transport confirmed
	 * for every policy op, sufficient because the firmware digests
	 * in order on receipt, see mcppks_reseat_sync()), the entry
	 * encoding mirroring what
	 * SlaveFXMLController.onAddToTheSlaveProfile does in the LIN
	 * Analyzer GUI: a contiguous byte array of [tag][PID][data..]
	 * triplets.
	 *
	 * Entry tag layout: bit 7 entry marker, bit 4 PUBLISH, bit 6
	 * CHKSUMDATA (stored bytes carry the checksum, firmware sends
	 * them verbatim), bit 5 ENHANCED_CS, bits 3..0 the exact
	 * response payload byte count.
	 */
	/* Admission budget for the encoded profile (entries plus
	 * terminator), read under @resp_lock. Defaults to the empirical
	 * fallback and is re-latched from the status reply's cbuf3
	 * counters at ndo_open, when the buffer is provably empty.
	 */
	unsigned int		cbuf3_budget;
	spinlock_t		resp_lock;	/* @resp, @ev_pub, @ev_prev */
	struct mcppks_response {
		u8	data[LIN_MAX_DLEN];
		u8	len;
		bool	is_cs_enhanced;
		bool	present;
		/* @dirty: the published data is fresh, set on set_response
		 * and consumed when the bytes provably reach the wire:
		 * either a sporadic slot claims it at poll time (restored
		 * if that poll turns out not to have been transmitted), or
		 * a readback confirms the current generation on the wire,
		 * through the trigger's slot or the member's own
		 * unconditional slot alike (lin_resp_consume parity). A
		 * corrupted readback restores it for retry. Drives
		 * sporadic-slot selection and event answer uploads;
		 * ignored for plain unconditional slots, which poll every
		 * cycle.
		 */
		bool	dirty;
		/* Previous published generation, retained one update deep.
		 * The readback carries no generation token, so an echo
		 * still in flight when a set_response rewrites the table
		 * would otherwise mismatch the new bytes and be reported as
		 * LIN_ERR_TX_READBACK corruption. Matching either
		 * generation absolves it. One generation covers all but
		 * a pathological cadence: outrunning it takes two
		 * transport confirmed rewrites inside one readback's
		 * flight, and that race costs one spurious
		 * LIN_ERR_TX_READBACK plus a re-poll, self healing.
		 */
		u8	prev_data[LIN_MAX_DLEN];
		u8	prev_len;
		bool	prev_enh;
		bool	prev_valid;
	} resp[LIN_ID_MASK + 1];

	/* Event publishing: @ev_pub[trigger] is the member whose response
	 * is currently uploaded under the TRIGGER's PID, or LIN_ID_NONE.
	 * On the wire an event slot is identified by the trigger's PID
	 * (member PIDs differentiate responses at the description level
	 * only), so the firmware serves a member's answer from a trigger
	 * keyed entry. Written under @resp_lock. @ev_suppress blocks the
	 * upload while this node masters the bus (a master does not self
	 * answer its own event poll, the documented subsystem rule).
	 * A shadow is retired inline by mcppks_ev_retire_locked() once its
	 * answer is confirmed on the wire.
	 */
	u8			ev_pub[LIN_ID_MASK + 1];
	/* Previous generation of @ev_pub, retained one profile rewrite
	 * deep so a buffered echo in flight across a resync can still be
	 * verified and owner-attributed (absolve only, never accuses).
	 */
	u8			ev_prev[LIN_ID_MASK + 1];
	bool			ev_suppress;
};

/* TAG_EVENT_TIME unit is 409.6 µs (Timer0 tick, 2048 instruction
 * cycles at FOSC 20 MHz). TAG_TIME_ROLLOVER marks the 16 bit tick
 * counter wrapping, 65536 ticks = 26.844 s added to the rollover base.
 * The integer unit constant truncates the .6, per event offsets are
 * consumed no finer than whole microseconds.
 */
#define MCPPKS_EVTIME_UNIT_US		409
#define MCPPKS_EVTIME_ROLLOVER_US	26843546ULL

/* --- forward decls --- */
static void mcppks_rx_complete(struct urb *urb);
static void mcppks_tx_complete(struct urb *urb);
static void mcppks_engine_halt(struct mcppks *p);
static int mcppks_build_reseat_locked(struct mcppks *p, u8 *buf);
static int mcppks_reseat_locked(struct mcppks *p, int slot);
static int mcppks_reseat_sync(struct mcppks *p);
static int mcppks_ev_retire_locked(struct mcppks *p, u8 member);
static int  mcppks_send_header(struct lin_dev *ld, u8 lin_id,
			       const u8 *data, u8 len, bool enhanced_checksum,
			       bool sync);
static int mcppks_status_request(struct mcppks *p, u8 cookie);
static void mcppks_emit_frame(struct mcppks *p);

/* --- TX URB pool helpers --- */

/* Return index of a free general TX slot or -ENOMEM if all are in
 * flight. Caller holds @tx.lock.
 */
static int mcppks_tx_alloc_locked(struct mcppks *p)
{
	unsigned long avail = p->tx.free_mask;
	int i;

	if (!avail)
		return -ENOMEM;

	i = __ffs(avail);
	p->tx.free_mask &= ~BIT(i);
	return i;
}

static void mcppks_tx_release(struct mcppks *p, int slot)
{
	unsigned long flags;

	spin_lock_irqsave(&p->tx.lock, flags);
	p->tx.free_mask |= BIT(slot);
	spin_unlock_irqrestore(&p->tx.lock, flags);
}

/* Send a fully formed 64-byte HID report through @ctx. @cmd must point
 * at exactly MCPPKS_PACKET_SIZE bytes.
 *
 * Context: any; GFP_ATOMIC submission permits callers holding
 * @resp_lock.
 * Return: 0 on submission, else -errno.
 */
static int mcppks_tx_submit_ctx(struct mcppks *p,
				struct mcppks_urb_buf *ctx, const u8 *cmd,
				usb_complete_t complete)
{
	memcpy(ctx->buf, cmd, MCPPKS_PACKET_SIZE);

	usb_fill_int_urb(ctx->urb, p->udev,
			 usb_sndintpipe(p->udev, p->ep_out & 0x0f),
			 ctx->buf, MCPPKS_PACKET_SIZE, complete, p,
			 p->ep_out_interval);

	return usb_submit_urb(ctx->urb, GFP_ATOMIC);
}

/* Send through one allocated general TX slot. An immediate submission
 * failure returns ownership; completion returns it after an
 * accepted submission.
 */
static int mcppks_tx_submit_slot(struct mcppks *p, int slot, const u8 *cmd)
{
	int ret;

	ret = mcppks_tx_submit_ctx(p, &p->tx.buf[slot], cmd,
				   mcppks_tx_complete);
	if (ret)
		mcppks_tx_release(p, slot);
	return ret;
}

static int mcppks_submit_cmd(struct mcppks *p, const u8 *cmd)
{
	unsigned long flags;
	int slot;

	if (atomic_read(&p->stopping))
		return -ENODEV;

	spin_lock_irqsave(&p->tx.lock, flags);
	slot = mcppks_tx_alloc_locked(p);
	spin_unlock_irqrestore(&p->tx.lock, flags);
	if (slot < 0)
		return slot;

	return mcppks_tx_submit_slot(p, slot, cmd);
}

/* Submit one command and wait for the device to take it, the
 * synchronous sibling of mcppks_submit_cmd(). The
 * kernel's synchronous helper is the whole mechanism: it sleeps, and
 * on timeout kills and drains the transfer before returning, which
 * keeps rollback reuse deterministic. The core's policy_lock
 * serialises every caller, making the single @tx.sync_cmd_buf safe.
 *
 * Context: process context, may sleep, must hold no spinlock, core
 * holds policy_lock.
 * Return: 0 when the device took the report, else -errno (a timeout
 * surfaces as the helper's own -ETIMEDOUT after its kill and drain).
 */
static int mcppks_submit_cmd_sync(struct mcppks *p, const u8 *cmd)
{
	int ret;

	lockdep_assert_held(&lin_get_ml_priv(p->netdev)->policy_lock);

	if (atomic_read(&p->stopping))
		return -ENODEV;

	memcpy(p->tx.sync_cmd_buf, cmd, MCPPKS_PACKET_SIZE);
	/* actual_length is deliberately not checked: a 64 byte full
	 * speed interrupt OUT is a single packet, it completes fully or
	 * it errors, a short successful OUT is not a real outcome.
	 */
	ret = usb_interrupt_msg(p->udev,
				usb_sndintpipe(p->udev, p->ep_out & 0x0f),
				p->tx.sync_cmd_buf, MCPPKS_PACKET_SIZE, NULL,
				MCPPKS_DEV_TIMEOUT_MS);
	if (ret && ret != -ENODEV && ret != -ESHUTDOWN &&
	    !atomic_read(&p->stopping)) {
		/* Unplug class errors are the expected sound of a device
		 * leaving and are not bus errors.
		 */
		p->netdev->stats.tx_errors++;
		netdev_warn(p->netdev, "sync command failed: %d\n", ret);
	}
	return ret;
}

/* --- TX URB completions --- */

static void mcppks_tx_complete(struct urb *urb)
{
	struct mcppks *p = urb->context;
	bool reseat;
	bool error;
	int slot;

	/* Identify which slot this URB belongs to. Linear scan is cheap
	 * (MCPPKS_TX_BUF_CNT == 4) and keeps the URB context pointer free for
	 * the driver-wide @p.
	 */
	for (slot = 0; slot < MCPPKS_TX_BUF_CNT; slot++)
		if (p->tx.buf[slot].urb == urb)
			break;
	if (slot == MCPPKS_TX_BUF_CNT) {
		netdev_warn(p->netdev, "TX complete on unknown URB\n");
		return;
	}

	/* A reseat transaction is the one command whose report leads
	 * with the CBUF3 clear tag. The slot is still ours and its buffer
	 * is stable until the release below.
	 */
	reseat = p->tx.buf[slot].buf[0] == MCPPKS_CMD_CLR_CBUF3;
	error = urb->status && urb->status != -ENOENT &&
		urb->status != -ECONNRESET && urb->status != -ESHUTDOWN;

	if (error) {
		/* tx_packets is counted at submit (kthread parity), so an
		 * asynchronous failure must book the error here or the
		 * transfer counts as delivered.
		 */
		p->netdev->stats.tx_errors++;
		netdev_warn(p->netdev, "TX URB error: %d\n", urb->status);
	}

	mcppks_tx_release(p, slot);

	if (reseat && error && !atomic_read(&p->stopping)) {
		/* The whole report was lost, so the firmware still
		 * answers from the OLD table (never a half applied one,
		 * that is the point of the single report). No retry: for
		 * the retire path this means an already delivered event
		 * answer repeats until the next publish or release
		 * rebuilds the table, which is self clearing and the
		 * error direction the subsystem documents as tolerable
		 * (see the stale repeat notes in lin-devnotes.rst).
		 */
		if (net_ratelimit())
			netdev_warn(p->netdev,
				    "reseat lost in transport, an event answer may repeat until the next publish or release\n");
	}
}

/* --- RX event stream parser ---
 *
 * Tag-stream protocol (post 2-byte CBUF2 header):
 *   - "common" tags 0x10..0x1F: cross-protocol events (data bytes, time,
 *     markers, script control). Classified by the bit 4 set in the tag.
 *   - "LIN" tags 0x80..0x88: LIN-specific events (raw bus bytes, break,
 *     UART/checksum/parity errors, auto-baud, profile read replies).
 *
 * Frame assembly: a LIN frame starts on TAG_LIN_BREAK_{RX,TX}. Frame
 * content arrives via TAG_DATA_BYTE (0x10), the first byte after a
 * break is the PID (the sync byte is never posted), the rest are data
 * then checksum. The frame is emitted when the next break arrives, on
 * TAG_END_OF_SCRIPT, or on TAG_TIMEOUT_AB{0,1}.
 *
 * Tags split across a 64-byte report boundary are legitimate device
 * output: the firmware slices CBUF2 into reports by raw byte count
 * with no tag awareness, so the parser carries an incomplete tail
 * into the next report (see mcppks_parse_events). The longest tag any
 * LIN mode path posts is 11 bytes, well inside the 64-byte carry.
 */

/* Flush the current frame builder to an skb and post it to the stack.
 * No-op if the builder is empty (no PID, no errors).
 */
/* Pick the event member whose response should answer @trigger's poll,
 * the first present and dirty associated frame in association order,
 * matching lin_resp_pick_dirty in the UART engine. IDs with no
 * association list (not event triggers) never yield a pick.
 *
 * Context: any, caller holds @resp_lock.
 * Return: the member ID, or LIN_ID_NONE when no member has news.
 */
static u8 mcppks_ev_pick_locked(const struct mcppks *p, u8 trigger)
{
	u8 members[LIN_ID_MASK + 1];
	unsigned int n, i;

	n = lin_desc_associated_frames(p->netdev, trigger, members,
				       ARRAY_SIZE(members));
	for (i = 0; i < n; i++) {
		u8 id = members[i] & LIN_ID_MASK;

		if (p->resp[id].present && p->resp[id].dirty)
			return id;
	}
	return LIN_ID_NONE;
}

/* Compare an assembled self published response against a reference
 * generation: payload bytes AND the checksum byte the firmware generated
 * for it. The checksum is part of what we put on the wire, so a
 * corruption that only hits it is a readback failure like any other. The
 * class comes from the reference, it is what the profile entry was
 * programmed with.
 *
 * Context: caller holds @resp_lock and has verified @b->count >= 2.
 * Return: %true when the wire bytes match this generation exactly.
 */
static bool mcppks_readback_matches(const struct mcppks_rx_assembler *b,
				    u8 data_len, const u8 *data, u8 len,
				    bool enhanced)
{
	u8 want;

	if (len != data_len || memcmp(data, &b->bytes[1], data_len))
		return false;

	want = enhanced ? lin_enhanced_checksum(b->bytes[0], data, len) :
			  lin_classic_checksum(data, len);
	return b->bytes[b->count - 1] == want;
}

/* Verify the assembled echo against one candidate member's current or
 * retained generation.
 *
 * Context: caller holds @resp_lock.
 * Return: -1 when @m has no present entry, 0 on mismatch, 1 on a
 * current generation match, 2 on a previous generation match.
 */
static int mcppks_readback_try(struct mcppks *p,
			       const struct mcppks_rx_assembler *b,
			       u8 data_len, u8 m)
{
	const struct mcppks_response *r = &p->resp[m];

	if (!r->present)
		return -1;
	if (mcppks_readback_matches(b, data_len, r->data, r->len,
				    r->is_cs_enhanced))
		return 1;
	if (r->prev_valid &&
	    mcppks_readback_matches(b, data_len, r->prev_data, r->prev_len,
				    r->prev_enh))
		return 2;
	return 0;
}

/* Retire the trigger keyed shadow serving @member, now that its news has
 * been confirmed on the wire, by rebuilding the firmware table without
 * it (the pick that produced it requires a dirty member, and the caller
 * has just consumed that).
 *
 * Runs in RX completion context: USB submission is legal there and a
 * retire needs no readiness barrier. The schedule engine cannot be
 * competing for TX slots, shadows exist only while this node is not
 * mastering.
 *
 * Context: RX completion, caller holds @resp_lock.
 * Return: 0 when the transaction was queued (or there was no shadow),
 * -EBUSY when it deferred behind a policy reseat, or another -errno
 * when it was lost in transport. In every non zero case the caller
 * keeps the freshness claim, so the next poll answers again and the
 * retire retries then.
 */
static int mcppks_ev_retire_locked(struct mcppks *p, u8 member)
{
	bool shadowed = false;
	unsigned int t;
	int slot, ret;

	/* Defer behind an in flight policy reseat. The policy op raises
	 * @resync_busy before it takes @resp_lock to build its snapshot,
	 * and this function runs entirely under @resp_lock, so a retire
	 * that sees busy clear completes its submission before the
	 * policy build can start, and one that sees it raised defers.
	 * No interleaving remains in which the policy snapshot, built
	 * before this retire and submitted after it, could land last
	 * and resurrect the withdrawn shadow.
	 */
	if (atomic_read(&p->resync_busy))
		return -EBUSY;

	for (t = 0; t <= LIN_ID_MASK; t++)
		if (p->ev_pub[t] == member) {
			shadowed = true;
			break;
		}
	if (!shadowed)
		return 0;

	atomic_inc(&p->resync_busy);
	spin_lock(&p->tx.lock);
	slot = mcppks_tx_alloc_locked(p);
	spin_unlock(&p->tx.lock);
	ret = slot < 0 ? slot : mcppks_reseat_locked(p, slot);
	atomic_dec(&p->resync_busy);
	return ret;
}

/* --- bus sleep state (LIN_CAP_WAKEUP) --- */

/* Deliver a flag only frame under LIN_ID_NONE, the subsystem's sleep
 * and wakeup notification shape, matching vlin_emit_sleep_event.
 *
 * Context: any, lin_rx_frame is GFP_ATOMIC.
 * Return: none.
 */
static void mcppks_sleep_event(struct net_device *dev, u32 flags)
{
	struct lin_frame f = {
		.lin_id = LIN_ID_NONE,
		.flags  = flags,
		.len    = 0,
	};

	lin_rx_frame(dev, &f);
}

/* Observed wire content (a byte or a break). Re arm the idle auto
 * sleep, confirm a running wake cluster, or wake a sleeping bus and
 * say so. The optimistic LIN_F_WAKEUP of a cluster start was already
 * delivered, so confirmation is silent.
 *
 * Context: RX completion, caller holds @rx.lock.
 * Return: none.
 */
static void mcppks_bus_activity_locked(struct mcppks *p)
{
	mod_delayed_work(system_wq, &p->sleep.idle_work,
			 msecs_to_jiffies(LIN_BUS_IDLE_SLEEP_MS));
	if (p->sleep.wake_pending) {
		p->sleep.wake_pending = false;
		cancel_delayed_work(&p->sleep.wake_work);
	} else if (p->sleep.state == LIN_BUS_SLEEP) {
		p->sleep.state = LIN_BUS_AWAKE;
		mcppks_sleep_event(p->netdev, LIN_F_WAKEUP);
	}
}

/* Enter sleep and say why (@flags is LIN_F_SLEEP for the command,
 * LIN_F_SLEEP_TIMEOUT for the idle clock). Idempotent while asleep.
 *
 * Context: caller holds @rx.lock.
 * Return: none.
 */
static void mcppks_go_sleep_locked(struct mcppks *p, u32 flags)
{
	if (p->sleep.state != LIN_BUS_AWAKE)
		return;
	p->sleep.state = LIN_BUS_SLEEP;
	cancel_delayed_work(&p->sleep.idle_work);
	mcppks_sleep_event(p->netdev, flags);
}

/* Context: process context (work callback), takes @rx.lock.
 * Return: none.
 */
static void mcppks_sleep_work_fn(struct work_struct *w)
{
	struct mcppks *p = container_of(to_delayed_work(w),
					struct mcppks, sleep.idle_work);
	unsigned long flags;

	spin_lock_irqsave(&p->rx.lock, flags);
	mcppks_go_sleep_locked(p, LIN_F_SLEEP_TIMEOUT);
	spin_unlock_irqrestore(&p->rx.lock, flags);
}

/* Wakeup pulse byte for @bitrate. XMT_DATA transmits raw bytes at the
 * programmed rate with no break and no sync, and a UART byte's
 * dominant stretch is the start bit plus its consecutive low LSBs, so
 * the byte sets the pulse width: 0x80 drives 8 dominant bit times
 * (417 us at 19200, the spec's own recommended wakeup byte), inside
 * the LIN 2.1 250 us to 5 ms window for every rate of 1600 and up.
 * Below that (the core admits down to 1000), 8 bit times overruns
 * 5 ms, so 0xF8 drives 4 (2.5 to 4 ms across 1000..1599).
 *
 * Context: any.
 * Return: the pulse byte.
 */
static u8 mcppks_wake_byte(u32 bitrate)
{
	return bitrate >= 1600 ? 0x80 : 0xF8;
}

/* Fire one wakeup pulse: a script transmitting a single raw byte,
 * marker appended so the echo flushes promptly. Fire and forget, a
 * lost report is one missed pulse and the cluster tick retries.
 *
 * Context: process context (work callback).
 * Return: 0 on submission, else -errno.
 */
static int mcppks_send_wake_pulse(struct mcppks *p, u8 byte)
{
	u8 buf[MCPPKS_PACKET_SIZE] = { 0 };

	buf[0] = MCPPKS_CMD_SCRIPT;
	buf[1] = 5;
	buf[2] = MCPPKS_SCRIPT_LIN_XMT_DATA;
	buf[3] = 1;
	buf[4] = byte;
	buf[5] = MCPPKS_SCRIPT_MARKER;
	buf[6] = MCPPKS_SCRIPT_COMPLETE;
	/* buf[7] = 0, the EXEC end of data tag. */
	return mcppks_submit_cmd(p, buf);
}

/* One cluster tick: pulse until remote activity confirms the wake
 * (mcppks_bus_activity_locked clears @sleep.wake_pending) or the cluster is
 * exhausted, which returns the bus to sleep with LIN_F_WAKEUP_FAILED,
 * the UART engine's kthread_step_sleep_state semantics.
 *
 * Context: process context (work callback), takes @rx.lock.
 * Return: none.
 */
static void mcppks_wake_work_fn(struct work_struct *w)
{
	struct mcppks *p = container_of(to_delayed_work(w),
					struct mcppks, sleep.wake_work);
	unsigned long flags;
	u32 bitrate;
	u8 byte;

	if (atomic_read(&p->stopping))
		return;

	spin_lock_irqsave(&p->rx.lock, flags);
	if (!p->sleep.wake_pending) {
		spin_unlock_irqrestore(&p->rx.lock, flags);
		return;
	}
	if (p->sleep.wake_pulses >= LIN_WAKE_PULSES_PER_CLUSTER) {
		p->sleep.wake_pending = false;
		p->sleep.state = LIN_BUS_SLEEP;
		cancel_delayed_work(&p->sleep.idle_work);
		spin_unlock_irqrestore(&p->rx.lock, flags);
		mcppks_sleep_event(p->netdev, LIN_F_WAKEUP_FAILED);
		return;
	}
	bitrate = lin_get_ml_priv(p->netdev)->bitrate ?: LIN_BITRATE_DEFAULT;
	byte = mcppks_wake_byte(bitrate);
	p->sleep.echo_byte = byte;
	p->sleep.echo_pending = true;
	p->sleep.wake_pulses++;
	spin_unlock_irqrestore(&p->rx.lock, flags);

	(void)mcppks_send_wake_pulse(p, byte);
	queue_delayed_work(system_wq, &p->sleep.wake_work,
			   nsecs_to_jiffies(LIN_WAKE_INTRA_GAP_NS));
}

/* Begin a wakeup cluster: LIN_F_WAKEUP is delivered optimistically at
 * the request like the UART engine does, remote activity confirms it,
 * exhaustion retracts it with LIN_F_WAKEUP_FAILED. Clusters are
 * spaced LIN_WAKE_INTER_GAP_NS apart, mirroring
 * lin_uart_wakeup_request.
 *
 * Context: process context, core holds policy_lock.
 * Return: 0, or -EAGAIN inside the inter cluster gap.
 */
static int mcppks_op_wakeup_send(struct lin_dev *ld)
{
	u64 cluster_ns = LIN_WAKE_PULSES_PER_CLUSTER * LIN_WAKE_INTRA_GAP_NS;
	struct mcppks *p = netdev_priv(ld->dev);
	ktime_t now = ktime_get();
	unsigned long flags;

	spin_lock_irqsave(&p->rx.lock, flags);
	if (ktime_before(now, p->sleep.wake_earliest)) {
		spin_unlock_irqrestore(&p->rx.lock, flags);
		return -EAGAIN;
	}
	p->sleep.wake_earliest = ktime_add_ns(now,
					      cluster_ns + LIN_WAKE_INTER_GAP_NS);
	p->sleep.wake_pending = true;
	p->sleep.wake_pulses = 0;
	p->sleep.state = LIN_BUS_AWAKE;
	mod_delayed_work(system_wq, &p->sleep.idle_work,
			 msecs_to_jiffies(LIN_BUS_IDLE_SLEEP_MS));
	spin_unlock_irqrestore(&p->rx.lock, flags);

	mcppks_sleep_event(p->netdev, LIN_F_WAKEUP);
	queue_delayed_work(system_wq, &p->sleep.wake_work, 0);
	return 0;
}

static void mcppks_emit_frame(struct mcppks *p)
{
	struct mcppks_rx_assembler *b = &p->rx.assembler;
	struct net_device *dev = p->netdev;
	struct lin_frame_desc desc;
	struct lin_frame f = {0};
	bool readback_checked = false;
	bool desc_known = false;
	u8 resp_owner = LIN_ID_NONE;
	unsigned int owner;
	bool id_valid;
	struct sk_buff *skb;
	u8 data_len = 0;

	if (!b->have_pid && b->err_mask == 0) {
		/* Byte-empty is not state-empty: device-controlled tag
		 * sequences must not latch direction state into the next
		 * frame. Every emit exit resets the builder.
		 */
		memset(b, 0, sizeof(*b));
		return;
	}

	/* The RX URBs stay armed from probe to disconnect (ndo_open's
	 * status barrier needs replies before the interface is up), so the
	 * frame delivery gate lives here. It cannot be netif_running():
	 * __dev_open sets the START bit BEFORE calling ndo_open, so that
	 * would already be true throughout a bring-up and would let the
	 * previous session's buffered tail reach sockets. @rx.deliver is the
	 * explicit session boundary instead, opened only once the device
	 * is configured and about to carry traffic.
	 */
	if (!p->rx.deliver) {
		memset(b, 0, sizeof(*b));
		return;
	}

	/* More bytes than the frame could legally carry, either past the
	 * builder's capacity or past a length that the description
	 * declared. Folded in before the header-only test below, because a
	 * length closed frame leaves an EMPTY builder behind and the
	 * overrun would otherwise be discarded by it unreported.
	 */
	if (b->surplus)
		b->err_mask |= LIN_ERR_DLC;

	/* A header with no response bytes. When this node holds the master
	 * role the header was ours (a LIN bus has exactly one master), the
	 * slot went unanswered, and that is reportable, which is what the
	 * UART engine does for a local header and what lin.rst promises for
	 * an unanswered unconditional poll. Event triggers are exempt:
	 * silence there is the documented "no member has news" outcome,
	 * not an error. A header observed while another node masters is
	 * not ours to judge, and a bare emit would produce a len 0 data
	 * frame that lin_skb_is_valid() rejects downstream anyway.
	 *
	 * The exemption is decided from the frame description rather than
	 * the engine's event window, so it holds however late the buffered
	 * echo arrives.
	 */
	if (b->count < 2 && !b->err_mask) {
		u8 assoc;

		if (!b->have_pid ||
		    !test_bit(LIN_SCHED_F_MASTER_RUNNING, &p->scheduler.flags) ||
		    lin_desc_associated_frames(dev, b->bytes[0] & LIN_ID_MASK,
					       &assoc, 1)) {
			memset(b, 0, sizeof(*b));
			return;
		}
		b->err_mask |= LIN_ERR_NO_RESPONSE;
	}

	/* Error frames with no PID, and PID parity faults (whose decoded
	 * ID is exactly the byte that failed), carry LIN_ID_NONE like the
	 * UART engine, never a fake filterable ID. @id_valid also guards
	 * every table lookup below against indexing with LIN_ID_NONE.
	 */
	id_valid = b->have_pid && !(b->err_mask & LIN_ERR_PID_PARITY);
	if (id_valid)
		f.lin_id = b->bytes[0] & LIN_ID_MASK;
	else
		f.lin_id = LIN_ID_NONE;

	/* Layout after PID: 0..8 data bytes + 1 checksum. We do not know
	 * the published data length without ID context, so:
	 *   count == 1: header only, no response (len = 0)
	 *   count >= 2: assume last byte is checksum, len = count - 2
	 * Userspace can re-check the checksum from f.data if it cares.
	 */
	if (b->count >= 2) {
		data_len = b->count - 2;
		if (data_len > LIN_MAX_DLEN)
			data_len = LIN_MAX_DLEN;
		memcpy(f.data, &b->bytes[1], data_len);
	}
	f.len = data_len;

	/* Readback verify for our own published response: the wire bytes
	 * must match the response table entry byte for byte. A mismatch
	 * means a contender corrupted our transmission on the wire,
	 * LIN_ERR_TX_READBACK, matching the UART engine's RESPONSE_SENT
	 * verify. An 8-bit checksum aliases roughly 1 in 256 corruptions,
	 * the byte compare does not.
	 *
	 * The gate is the response table itself, which is what the driver
	 * actually knows: holding a live entry for this ID means the
	 * firmware answered the header from it, because that is the only
	 * thing the table is for. mcppks_readback_try() reports -1 for an
	 * ID with no entry, including one cleared inside the buffered
	 * readback window, and such a frame is handed to the received
	 * frame validation below instead of sailing past every check.
	 */
	if (id_valid && b->count >= 2) {
		struct mcppks_response *r;
		unsigned long flags;
		int res, pres;
		u8 cand, pm;

		spin_lock_irqsave(&p->resp_lock, flags);
		cand = f.lin_id;
		if (p->ev_pub[cand] != LIN_ID_NONE) {
			/* A trigger keyed event answer: read back against
			 * the member whose response is uploaded under this
			 * trigger's PID. The frame keeps the TRIGGER as
			 * its lin_id (the wire identity of the slot, what
			 * subscribers filter on), the member only becomes
			 * the response owner for loopback, matching
			 * lin_uart_deliver_rx (wire buffer ID vs frame.id)
			 * and vlin_emit_response (header_id vs resp_id).
			 */
			cand = p->ev_pub[cand];
		}
		res = mcppks_readback_try(p, b, data_len, cand);
		/* The echo can still predate a map rewrite (a reseat runs
		 * the instant a publish lands), so before declaring
		 * corruption or an orphan, absolve against the previous
		 * generation's member for this trigger.
		 */
		pm = p->ev_prev[f.lin_id];
		if (res <= 0 && pm != LIN_ID_NONE && pm != cand) {
			pres = mcppks_readback_try(p, b, data_len, pm);
			if (pres > 0) {
				cand = pm;
				res = pres;
			}
		}
		if (res >= 0) {
			r = &p->resp[cand];
			readback_checked = true;
			resp_owner = cand;
			/* the class the profile was programmed with, matching
			 * vlin's emit_response and the UART engine's stage
			 */
			if (r->is_cs_enhanced)
				f.flags |= LIN_F_CHK_ENH;
			if (res == 0) {
				b->err_mask |= LIN_ERR_TX_READBACK;
				/* The bytes reached the wire corrupted, so
				 * this publish has not been delivered
				 * intact. Restore freshness, matching the
				 * UART engine, so a sporadic slot retries
				 * it instead of the corruption standing as
				 * the published value.
				 */
				r->dirty = true;
			} else if (res == 1 && r->dirty) {
				/* The news reached the wire intact, through
				 * the trigger's slot or through the member's
				 * own unconditional/CR slot, either delivery
				 * consumes freshness (lin_resp_consume
				 * parity, the LIN pending-flag rule). A prev
				 * generation match consumes nothing, the
				 * current news is still untransmitted. When
				 * a trigger shadow serves this member, drop
				 * it now so the stale answer stops being
				 * served. The removal is not instant (the
				 * echo is a few milliseconds old and the
				 * removal takes a reseat to reach the
				 * firmware), so a repoll
				 * inside that window is answered again with
				 * these bytes, unavoidable on this device
				 * and documented in lin-devnotes.rst.
				 */
				r->dirty = false;
				/* If the retire cannot be queued, keep the
				 * claim: the shadow is still live and still
				 * means news pending, so the next poll
				 * transmits it again and retries.
				 */
				if (mcppks_ev_retire_locked(p, cand))
					r->dirty = true;
			}
		}
		spin_unlock_irqrestore(&p->resp_lock, flags);
	}

	/* A master one shot: no table entry serves it, the expectation
	 * armed by header_send does. Byte exact like the table compare,
	 * and a mismatch leaves the frame unowned rather than accusing.
	 * The expectation is consumed by the first close of its ID
	 * either way.
	 */
	if (!readback_checked && id_valid && p->rx.hs_pending &&
	    f.lin_id == p->rx.hs_id) {
		if (b->count >= 2 && data_len == p->rx.hs_len &&
		    !memcmp(f.data, p->rx.hs_data, data_len)) {
			readback_checked = true;
			if (p->rx.hs_enh)
				f.flags |= LIN_F_CHK_ENH;
		}
		p->rx.hs_pending = false;
	}

	/* A confirmed echo of our own response is this node's
	 * transmission: count it at the readback, mcppks's send
	 * equivalent, matching the UART engine counting its slave
	 * answers at send time.
	 */
	if (readback_checked) {
		dev->stats.tx_packets++;
		dev->stats.tx_bytes += data_len;
	}

	/* Description-strict validation for covered IDs: the declared DLC
	 * and checksum class replace the permissive auto-detection below.
	 * A length mismatch is LIN_ERR_DLC with the actual bytes delivered
	 * as evidence (short AND over-length, the per-byte tags plus break
	 * delimiters make the true response length frame-scoped here,
	 * which the UART engine cannot always do). The checksum is only
	 * judged when the length matches, a wrong length frame has no
	 * trustworthy checksum position. Our own published responses are
	 * already byte-verified above.
	 */
	if (!readback_checked && id_valid)
		desc_known = lin_desc_get(dev, f.lin_id, &desc);
	if (desc_known) {
		f.flags |= desc.flags & LIN_F_CHK_ENH;
		if (b->count >= 2 && data_len != desc.dlc) {
			b->err_mask |= LIN_ERR_DLC;
		} else if (b->count >= 2 &&
			   !(b->err_mask & LIN_ERR_CHECKSUM)) {
			u8 rx_chk = b->bytes[b->count - 1];
			u8 want = (desc.flags & LIN_F_CHK_ENH) ?
				  lin_enhanced_checksum(b->bytes[0],
							&b->bytes[1], data_len) :
				  lin_classic_checksum(&b->bytes[1], data_len);

			if (rx_chk != want)
				b->err_mask |= LIN_ERR_CHECKSUM;
		}
	}

	/* Software checksum backstop, independent of the firmware's
	 * TAG_LIN_CHECKSUM_ERR (0x86) tag: a response whose trailing byte
	 * matches neither the classic nor the is_cs_enhanced checksum of the
	 * assembled data is corrupt. This is the signal the event path relies
	 * on to detect a member collision (two slaves answering one trigger
	 * garble the response). The Microchip tool validates
	 * checksums in software the same way; doing it here means the collision
	 * signal does not depend solely on the firmware emitting 0x86. We test
	 * against both checksum types because the wire does not tell us which
	 * the frame used; a valid frame matches exactly one. Header-only frames
	 * (count < 2) carry no checksum byte.
	 */
	if (b->count >= 2 && !readback_checked && !desc_known &&
	    !(b->err_mask & LIN_ERR_CHECKSUM)) {
		u8 rx_chk = b->bytes[b->count - 1];

		if (rx_chk != lin_classic_checksum(&b->bytes[1], data_len) &&
		    rx_chk != lin_enhanced_checksum(b->bytes[0], &b->bytes[1],
						    data_len))
			b->err_mask |= LIN_ERR_CHECKSUM;
	}

	if (b->err_mask) {
		f.flags |= LIN_F_ERR;
		f.err_mask = b->err_mask;
		/* Attach the received bytes as context only where the payload
		 * is the evidence: a checksum mismatch (or a corrupt TX
		 * readback). Bus and PID-parity
		 * faults are about the wire or the header, not the payload, so
		 * deliver them data-less - consistent with the UART engine.
		 */
		if (!(b->err_mask & (LIN_ERR_CHECKSUM | LIN_ERR_TX_READBACK |
				     LIN_ERR_DLC))) {
			memset(f.data, 0, sizeof(f.data));
			data_len = 0;
			f.len = 0;
		}
	}

	/* Event-trigger answer interpretation. If this frame is the response
	 * to a trigger the engine just polled, a corrupt answer (checksum/bus/
	 * parity — two members answering one trigger garble the slot) requests
	 * a divert to the collision-resolving schedule; a clean answer or
	 * silence needs nothing. The skb is delivered to subscribers either
	 * way. Lock-free against the engine (which arms ev_* under
	 * @sched_lock); a missed/stale match only delays collision resolution
	 * to the next event cycle.
	 */
	if (b->have_pid && READ_ONCE(p->ev_await)) {
		bool corrupt = b->err_mask & (LIN_ERR_CHECKSUM | LIN_ERR_BUS |
					      LIN_ERR_PID_PARITY |
					      LIN_ERR_TX_READBACK |
					      LIN_ERR_DLC);

		/* The trigger's answer is identified by the header, not by
		 * its payload: the master transmits the trigger PID and the
		 * members collide only in the response space (an event
		 * response carries the answering member's ID in data[0], so
		 * a collision garbles that, not the PID). Any other frame
		 * reaching here while the window is armed belongs to an
		 * earlier slot, flushed late by the trigger's break, and
		 * must keep its own identity, a corrupt one is a genuine
		 * error frame for its own ID and not a member collision.
		 */
		if (f.lin_id == READ_ONCE(p->ev_trigger)) {
			WRITE_ONCE(p->ev_await, false);
			if (corrupt) {
				/* Member collision on the trigger: request the
				 * CR divert and surface a collision notification
				 * under the trigger ID (no payload, not an error)
				 * in place of the garbled bytes — the
				 * event-collision protocol the core and
				 * subscribers expect, matching the UART engine.
				 */
				u8 trig = READ_ONCE(p->ev_trigger);

				atomic_set(&p->cr_request,
					   1 + READ_ONCE(p->ev_cr_sched_id));
				memset(&f, 0, sizeof(f));
				f.lin_id = trig;
				f.flags = LIN_F_EVENT_COLLISION;
				data_len = 0;
			} else if (b->err_mask == LIN_ERR_NO_RESPONSE) {
				/* Silence on an event poll is the normal "no
				 * member has news" outcome, not an error.
				 * Deliver nothing, matching vlin and the UART
				 * engine.
				 */
				memset(b, 0, sizeof(*b));
				return;
			}
		}
	}

	/* Count what survived event interpretation: silence on an event
	 * poll returned above and a member collision became a protocol
	 * notification, neither is a reception error. Taxonomy matches the
	 * UART engine: checksum -> rx_crc_errors, overrun -> rx_over_errors,
	 * bus and PID parity -> rx_frame_errors, every class -> rx_errors,
	 * and a corrupted own transmission -> tx_errors.
	 */
	if (f.flags & LIN_F_ERR) {
		dev->stats.rx_errors++;
		if (f.err_mask & LIN_ERR_CHECKSUM)
			dev->stats.rx_crc_errors++;
		if (f.err_mask & LIN_ERR_DEV)
			dev->stats.rx_over_errors++;
		if (f.err_mask & (LIN_ERR_BUS | LIN_ERR_PID_PARITY))
			dev->stats.rx_frame_errors++;
		if (f.err_mask & LIN_ERR_TX_READBACK)
			dev->stats.tx_errors++;
	}

	/* Ownership drives LIN_RAW_RECV_OWN_MSGS: a socket that did not
	 * ask for its own messages back is skipped when it owns the frame
	 * (lin_raw_rcv), so a tag means "this socket caused these bytes",
	 * not merely "this socket was involved".
	 *
	 * Exact parity with the UART engine's lin_uart_deliver_rx: the
	 * publisher tag when a live local response entry served the frame
	 * (@readback_checked), and the master tag only NESTED inside it,
	 * when we also sourced the header. A header we fired that a peer
	 * answered therefore carries no tag at all and reaches the polling
	 * master socket as ordinary rx, which is the whole point, the
	 * response is news to us, not an echo.
	 *
	 * We sourced the header whenever we hold the master role, since a
	 * LIN bus has exactly one master. That is the same protocol fact
	 * the unanswered poll report rests on, and it needs no direction
	 * echo from the device.
	 *
	 * An untagged frame (nobody local owns it, e.g. a publish whose
	 * entry was cleared inside the readback window) goes plain, never
	 * through loopback where it would be dropped for every socket.
	 * Error and collision notifications stay plain too, lin_raw_rcv
	 * exempts them from owner filtering.
	 */
	owner = 0;
	if (readback_checked) {
		owner |= LIN_OWNER_PUBLISHER;
		if (test_bit(LIN_SCHED_F_MASTER_RUNNING, &p->scheduler.flags))
			owner |= LIN_OWNER_MASTER;
	}

	if (owner && !(f.flags & (LIN_F_ERR | LIN_F_EVENT_COLLISION))) {
		/* @resp_owner diverges from the frame ID only for an event
		 * answer (owned by the member, delivered under the
		 * trigger). A master one-shot has no owning entry and
		 * self-matches on the wire ID.
		 */
		if (resp_owner == LIN_ID_NONE)
			resp_owner = f.lin_id;
		dev->stats.rx_packets++;
		dev->stats.rx_bytes += data_len;
		lin_loopback_rx(dev, &f, owner, resp_owner);
	} else {
		skb = alloc_lin_skb(dev, &f);
		if (skb) {
			/* error frames are booked by the error counters
			 * above, not as received packets
			 */
			if (!(f.flags & LIN_F_ERR)) {
				dev->stats.rx_packets++;
				dev->stats.rx_bytes += data_len;
			}
			netif_rx(skb);
		}
	}

	/* The go to sleep command sleeps the bus whoever sent it, ours
	 * arrives here through the readback like any other frame. Same
	 * condition as the UART engine and vlin, no error gate.
	 */
	if (f.lin_id == LIN_ID_DIAG_MASTER_REQ && data_len >= 1 &&
	    f.data[0] == 0x00)
		mcppks_go_sleep_locked(p, LIN_F_SLEEP);

	memset(b, 0, sizeof(*b));
}

/* Resolve how many bytes this frame should carry, so it can be closed
 * the moment the last one arrives instead of waiting for the next
 * break.
 *
 * The device gives us no frame boundary of its own: it ships tagged
 * bytes and flushes on byte count or a timer, never on a break (the
 * firmware's four flush triggers are all count or time based). So the
 * payload is already here, and only our delimiter holds it. Where the
 * description supplies a length we can stop holding it.
 *
 * An event trigger is the case this exists for. Its wire PID is the
 * trigger, but the LENGTH belongs to whichever member answered, and
 * the core guarantees the member names itself in data[0] (it rejects a
 * publish whose data[0] is not the member's own protected PID), so the
 * length becomes knowable one byte into the response, whether the
 * answer came from our own table or from a remote node.
 *
 * A frame whose ID has no description keeps the old behaviour and
 * waits for the break, which is the right answer for passive traffic
 * we know nothing about.
 *
 * Context: RX completion, caller holds @rx.lock.
 * Return: none, sets @b->expect when the length becomes known.
 */
static void mcppks_resolve_expect(struct mcppks *p, struct mcppks_rx_assembler *b)
{
	struct lin_frame_desc d;
	u8 dlc;

	/* A bad PID is not a trustworthy key for a table lookup. */
	if (!b->count || (b->err_mask & LIN_ERR_PID_PARITY))
		return;
	if (!lin_desc_get(p->netdev, b->bytes[0] & LIN_ID_MASK, &d)) {
		/* A master one shot has no description, the armed
		 * header_send expectation knows its exact length.
		 */
		if (p->rx.hs_pending &&
		    (b->bytes[0] & LIN_ID_MASK) == p->rx.hs_id)
			b->expect = 1 + p->rx.hs_len + 1;
		return;
	}

	if (d.type == LIN_FRAME_TYPE_EVENT_HEADER) {
		/* Wait for data[0], the answering member's PID. */
		if (b->count < 2)
			return;
		if (!lin_desc_get(p->netdev, b->bytes[1] & LIN_ID_MASK, &d))
			return;
	}

	dlc = d.dlc;
	if (dlc < 1 || dlc > LIN_MAX_DLEN)
		return;
	b->expect = 1 + dlc + 1;
}

/* Handle a "common" tag (0x10..0x1F).
 * Returns bytes consumed from @buf (including the tag byte), or 0 if
 * the tag's payload is truncated (caller stops parsing this packet).
 */
static int mcppks_parse_common(struct mcppks *p, const u8 *buf, int avail)
{
	struct mcppks_rx_assembler *b = &p->rx.assembler;
	u8 tag = buf[0];

	switch (tag) {
	case MCPPKS_TAG_DATA_BYTE:
		/* A LIN frame byte. The firmware delivers a frame's PID and its
		 * data + checksum one byte at a time, each wrapped in a
		 * DATA_BYTE (0x10) common tag — the first byte after a break is
		 * the PID, the rest are data then checksum. Accumulate into the
		 * builder; emit_frame slices PID/data/checksum out on flush.
		 */
		if (avail < 2)
			return 0;
		/* Our own wakeup pulse read back off the wire: consume it
		 * silently. It must not seed the builder as a PID, must
		 * not confirm our own wake cluster, and must not re arm
		 * the idle clock as if a peer answered. Only an empty
		 * builder position can be the echo, and the value must
		 * match. A remote PID that collides (0x80 is ID 0x00's
		 * valid PID) inside the one pulse window loses this one
		 * byte and self heals at the master's next poll.
		 */
		if (p->sleep.echo_pending && !b->count && !b->awaiting_break &&
		    buf[1] == p->sleep.echo_byte) {
			p->sleep.echo_pending = false;
			return 2;
		}
		mcppks_bus_activity_locked(p);
		if (b->awaiting_break || b->count >= MCPPKS_BUILDER_MAX) {
			/* Past the declared length, or past any legal frame:
			 * a responder is overrunning. Count it, never let it
			 * seed the next frame's PID.
			 */
			if (b->surplus < U8_MAX)
				b->surplus++;
			return 2;
		}

		/* Verify PID parity in software, the firmware's 0x87 event
		 * is disabled in our control block and lin_pid matches the
		 * firmware's parity table for all 64 IDs.
		 */
		if (b->count == 0 && lin_pid(buf[1] & LIN_ID_MASK) != buf[1])
			b->err_mask |= LIN_ERR_PID_PARITY;
		b->bytes[b->count++] = buf[1];
		b->have_pid = true;

		if (!b->expect)
			mcppks_resolve_expect(p, b);
		if (b->expect && b->count >= b->expect) {
			/* The frame is complete by its own description, so
			 * deliver it now. For an event answer this is what
			 * lets the freshness claim be consumed and the
			 * trigger keyed shadow retired within the slot,
			 * instead of a slot later when the next break
			 * arrives.
			 */
			mcppks_emit_frame(p);
			b->awaiting_break = true;
		}
		return 2;

	case MCPPKS_TAG_STATUS_ERR:
		if (avail < 2)
			return 0;
		return 2;

	case MCPPKS_TAG_DATA_BYTES:
		if (avail < 2)
			return 0;
		if (avail < 2 + buf[1])
			return 0;
		/* Batch byte delivery is dropped (the per byte 0x10 form
		 * carries frame content on this firmware) but the bytes
		 * were on the bus, which is what the sleep state cares
		 * about.
		 */
		mcppks_bus_activity_locked(p);
		return 2 + buf[1];

	case MCPPKS_TAG_EVENT_TIME:
		/* Per-event µs offset; absolute event time = rollover_base
		 * + ticks * 409 µs. We don't yet plumb the per-frame
		 * timestamp onto the skb (netif_rx applies its own
		 * __net_timestamp), so this is a no-op for now beyond
		 * consuming the 3 bytes. A follow-up commit can store the
		 * absolute time on the builder and attach via
		 * skb_hwtstamps() when LIN-side HW timestamping lands.
		 */
		if (avail < 3)
			return 0;
		return 3;

	case MCPPKS_TAG_TIME_ROLLOVER:
		p->rx.evtime_rollover_us += MCPPKS_EVTIME_ROLLOVER_US;
		return 1;

	case MCPPKS_TAG_MACRO_LOOP:
	case MCPPKS_TAG_MACRO_DONE:
	case MCPPKS_TAG_MACRO_ABORT:
		/* Each carries a 16 bit macro loop count. Macros are unused
		 * by this driver, only the width matters.
		 */
		if (avail < 3)
			return 0;
		return 3;

	case MCPPKS_TAG_MACRO_ROLLOVER:
		return 1;

	case MCPPKS_TAG_TIMEOUT_AB0:
	case MCPPKS_TAG_TIMEOUT_AB1:
		/* A firmware script timer expired. These are generic script
		 * engine timers, not a LIN response timeout, and they are
		 * doubly unreachable for us: our control block leaves their
		 * event enables clear and we never emit the arming script
		 * tags. Host side timing is the real NO_RESPONSE source (see
		 * mcppks_emit_frame). Handled anyway so a derivative that
		 * arms them cannot desynchronise the stream, and because the
		 * meaning would be right if it ever did.
		 */
		p->rx.assembler.err_mask |= LIN_ERR_NO_RESPONSE;
		mcppks_emit_frame(p);
		return 1;

	case MCPPKS_TAG_END_OF_SCRIPT:
		mcppks_emit_frame(p);
		return 1;

	case MCPPKS_TAG_MARKER:
		/* Our script reached its host marker, so the command has
		 * been executed. That is all it means. It is NOT a frame
		 * boundary: the firmware advances the script on TXIF, with
		 * the last transmitted byte still in the shift register, so
		 * the marker is posted a full character time before that
		 * byte's receive echo. Closing a frame here dropped the last
		 * data byte of every payload carrying master frame and
		 * mistook the byte before it for the checksum. Frame
		 * delimitation belongs to the break, the timeout close and the
		 * error events.
		 */
		if (avail < 2)
			return 0;
		return 2;

	default:
		/* Unknown common tag (still in the 0x10..0x1F window):
		 * skip 1 byte to make progress; counters not yet plumbed.
		 */
		return 1;
	}
}

/* Handle a LIN-specific tag (0x80..0x88).
 * Returns bytes consumed, or 0 if truncated.
 */
static int mcppks_parse_lin(struct mcppks *p, const u8 *buf, int avail)
{
	struct mcppks_rx_assembler *b = &p->rx.assembler;
	u8 tag = buf[0];

	switch (tag) {
	case MCPPKS_TAG_LIN_BYTE_RX:
	case MCPPKS_TAG_LIN_BYTE_TX:
		/* Byte-level direction echoes, carrying no frame payload:
		 * the content arrives via the DATA_BYTE (0x10) common tag,
		 * and the byte repeated here is a stale firmware global on
		 * the TX side anyway. Ownership is derived from the master
		 * role and the response table instead (see
		 * mcppks_emit_frame), so these are consumed and dropped.
		 * Both are disabled in our control block and so never
		 * arrive, handled for a derivative that enables them.
		 */
		if (avail < 2)
			return 0;
		return 2;

	case MCPPKS_TAG_LIN_BREAK_RX:
	case MCPPKS_TAG_LIN_BREAK_TX:
		/* A break starts a new frame, so flush whatever was
		 * pending. This is the primary frame delimiter, the only
		 * one driven by the bus itself.
		 */
		mcppks_bus_activity_locked(p);
		mcppks_emit_frame(p);
		return 1;

	case MCPPKS_TAG_LIN_STATUS_ERR:
		/* Composite LIN status error carrying the SB[12] error
		 * register (the reference firmware's post site is commented
		 * out, handled in case the APGDT001 derivative re-enabled it).
		 * Wire level faults taint the frame as LIN_ERR_BUS, local
		 * faults (receive overrun, autobaud fail, init fail) as
		 * LIN_ERR_DEV, matching the UART engine's overrun mapping.
		 */
		if (avail < 2)
			return 0;
		if (buf[1] & (MCPPKS_LIN_STAT_FERR | MCPPKS_LIN_STAT_AFAULT))
			b->err_mask |= LIN_ERR_BUS;
		if (buf[1] & (MCPPKS_LIN_STAT_OERR | MCPPKS_LIN_STAT_ABAUDERR |
			      MCPPKS_LIN_STAT_INITERR))
			b->err_mask |= LIN_ERR_DEV;
		if (!(buf[1] & MCPPKS_LIN_STAT_KNOWN))
			b->err_mask |= LIN_ERR_BUS;
		if (buf[1] & MCPPKS_LIN_STAT_FERR)
			p->netdev->stats.rx_frame_errors++;
		if (buf[1] & MCPPKS_LIN_STAT_OERR)
			p->netdev->stats.rx_over_errors++;
		return 2;

	case MCPPKS_TAG_LIN_CHECKSUM_ERR:
		/* The payload byte is the stored profile PID whose slave
		 * mode response failed the firmware's verify. The wire
		 * stream already carries the PID through 0x10, so the byte
		 * is consumed, not decoded.
		 */
		if (avail < 2)
			return 0;
		b->err_mask |= LIN_ERR_CHECKSUM;
		return 2;

	case MCPPKS_TAG_LIN_ID_PARITY_ERR:
		/* The payload byte is the received PID that failed parity.
		 * Parity fault frames deliberately carry LIN_ID_NONE (the
		 * decoded ID is exactly the byte that failed), so the byte
		 * is consumed, not decoded.
		 */
		if (avail < 2)
			return 0;
		b->err_mask |= LIN_ERR_PID_PARITY;
		return 2;

	case MCPPKS_TAG_LIN_AUTO_BAUD:
		/* 16-bit measured baud follows; ignore for now. */
		if (avail < 3)
			return 0;
		return 3;

	case MCPPKS_TAG_LIN_SPROF_DATA:
		/* Reply to a profile read (0x87 outbound): 0x88, id,
		 * nbytes, then nbytes data bytes (nbytes is 0 for an
		 * unknown id). The driver never issues reads today, so the
		 * reply is skipped at its true width, not acted on.
		 */
		if (avail < 3)
			return 0;
		if (avail < 3 + buf[2])
			return 0;
		return 3 + buf[2];

	default:
		return 1;
	}
}

/* Arm or stand down the frame timeout after the builder changed.
 *
 * Rearmed once per report rather than per byte: a report either
 * advances the frame, which pushes the deadline out, or it does not,
 * and the deadline is generous enough that the distinction inside one
 * report does not matter.
 *
 * Context: any, caller holds @rx.lock.
 * Return: none.
 */
static void mcppks_rx_timeout_arm(struct mcppks *p)
{
	const struct mcppks_rx_assembler *b = &p->rx.assembler;
	unsigned int wire_ms;
	u32 bitrate;

	if (!b->have_pid && !b->err_mask && !b->count && !b->surplus) {
		timer_delete(&p->rx.timeout);
		return;
	}

	/* Two orthogonal bounds on the gap between one frame's bytes as
	 * the host sees them: @wire_ms is the spec frame budget at the
	 * configured rate (a slow bus spaces bytes out on the wire), and
	 * the floor is the device's delivery pipeline (event batching
	 * plus the USB polling interval spaces them out host side even
	 * when the wire was continuous). Closing earlier than either
	 * would chop a frame that is still legitimately arriving.
	 */
	bitrate = lin_get_ml_priv(p->netdev)->bitrate ?: LIN_BITRATE_DEFAULT;
	wire_ms = LIN_FRAME_TMAX_MS(LIN_MAX_DLEN, bitrate);
	if (wire_ms < MCPPKS_RX_TIMEOUT_FLOOR_MS)
		wire_ms = MCPPKS_RX_TIMEOUT_FLOOR_MS;
	mod_timer(&p->rx.timeout, jiffies + msecs_to_jiffies(wire_ms));
}

/* Close a frame the bus went quiet on.
 *
 * Every other delimiter is driven by device traffic, so the last
 * frame before an idle bus has nothing to end it: a one-shot poll on
 * an otherwise silent bus would sit in the builder indefinitely, and
 * an unanswered header would never be reported. This is that
 * backstop, and the only source of LIN_ERR_NO_RESPONSE when no
 * further slot follows.
 *
 * Context: timer softirq, takes @rx.lock.
 * Return: none.
 */
static void mcppks_rx_timeout_fn(struct timer_list *t)
{
	struct mcppks *p = timer_container_of(p, t, rx.timeout);
	unsigned long flags;

	spin_lock_irqsave(&p->rx.lock, flags);
	mcppks_emit_frame(p);
	spin_unlock_irqrestore(&p->rx.lock, flags);
}

/* Walk the tagged event stream in one 64-byte report.
 * @raw points at the start of the report; @len is the URB actual_length.
 * The report layout is:
 *   raw[0]      EXEC_TAG_CBUF2_DATA (0x86), checked by the dispatcher
 *   raw[1]      payload byte count (number of stream bytes that follow)
 *   raw[2..]    tagged event stream (a trailing end of data tag sits
 *               outside the count and is never parsed)
 */
static void mcppks_parse_events(struct mcppks *p, const u8 *raw, int len)
{
	u8 walk[2 * MCPPKS_PACKET_SIZE];	/* carried tail + fresh report */
	unsigned long flags;
	int i, end;

	if (len < 2)
		return;

	spin_lock_irqsave(&p->rx.lock, flags);

	end = 2 + raw[1];
	if (end > len)
		end = len;

	/* Prepend the tail carried from the previous report, the tag
	 * stream is continuous across report boundaries.
	 */
	memcpy(walk, p->rx.carry, p->rx.carry_len);
	memcpy(walk + p->rx.carry_len, raw + 2, end - 2);
	end = p->rx.carry_len + (end - 2);
	p->rx.carry_len = 0;

	i = 0;
	while (i < end) {
		u8 tag = walk[i];
		int consumed;

		if (tag & MCPPKS_TAG_COMMON_MASK)
			consumed = mcppks_parse_common(p, walk + i, end - i);
		else
			consumed = mcppks_parse_lin(p, walk + i, end - i);

		if (consumed <= 0) {
			/* Incomplete tag at the report edge: supported
			 * device output (the vendor parser reassembles),
			 * carry the tail and complete it from the next
			 * report. A tail a whole appended report could not
			 * complete is genuinely malformed, that evidence
			 * must not be silent.
			 */
			/* The firmware sizes every tag to fit one report,
			 * so a split tag's tail is bounded by one report
			 * and always completes with the next. A longer
			 * tail can never complete, it is malformed, drop
			 * it rather than growing carry state without
			 * bound.
			 */
			if (end - i <= MCPPKS_PACKET_SIZE) {
				memcpy(p->rx.carry, walk + i, end - i);
				p->rx.carry_len = end - i;
			} else {
				p->netdev->stats.rx_dropped++;
				p->rx.assembler.err_mask |= LIN_ERR_DEV;
				if (net_ratelimit())
					netdev_warn(p->netdev,
						    "unterminated tag 0x%02x, dropped %d carried bytes\n",
						    tag, end - i);
			}
			break;
		}
		i += consumed;
	}

	mcppks_rx_timeout_arm(p);
	spin_unlock_irqrestore(&p->rx.lock, flags);
}

/* Status packet arrival. Verify the fixed skeleton before trusting
 * any offset, run the edge triggered health checks on every genuine
 * reply (the flags are sticky until a firmware side clear, so only
 * rising edges are news), then hand the report to a matching barrier
 * waiter. A mismatched cookie is a reply abandoned by a timed out
 * barrier, dropped by design.
 *
 * Context: RX completion.
 */
static void mcppks_status_rx(struct mcppks *p, const u8 *rep, int len)
{
	u8 sb0, sb4, sb12, rise;

	if (len < MCPPKS_ST_LEN ||
	    rep[2] != MCPPKS_EXEC_TAG_FW_VER ||
	    rep[5] != MCPPKS_EXEC_TAG_CB_DATA ||
	    rep[30] != MCPPKS_EXEC_TAG_SB_DATA ||
	    rep[51] != MCPPKS_EXEC_TAG_CBUFS) {
		p->netdev->stats.rx_dropped++;
		if (net_ratelimit())
			netdev_warn(p->netdev,
				    "malformed status packet, length %d\n",
				    len);
		return;
	}

	sb0 = rep[MCPPKS_ST_SB(0)];
	sb4 = rep[MCPPKS_ST_SB(4)];
	sb12 = rep[MCPPKS_ST_SB(12)];

	rise = sb0 & ~p->status.health_sb0;
	if (rise & MCPPKS_SB0_CBUF1_OVF)
		p->netdev->stats.tx_dropped++;
	if (rise & MCPPKS_SB0_DATA_ERR)
		p->netdev->stats.tx_errors++;
	if (rise & (MCPPKS_SB0_CBUF1_OVF | MCPPKS_SB0_CBUF2_OVF |
		    MCPPKS_SB0_CBUF3_OVF | MCPPKS_SB0_DATA_ERR))
		netdev_warn(p->netdev,
			    "firmware fault, SB0 0x%02x (buffer overflow or rejected report)\n",
			    sb0);

	rise = sb4 & ~p->status.health_sb4;
	if (rise & MCPPKS_SB4_CBUF2_OVF)
		p->netdev->stats.rx_fifo_errors++;
	if (rise & MCPPKS_SB4_BAD_CMND)
		/* The script engine parks on a rejected tag and nothing
		 * reaches the bus until a reset (recovery is a later
		 * follow-up), the one fault here that is terminal.
		 */
		netdev_warn(p->netdev,
			    "firmware script engine rejected a command, TX is dead until the interface cycles\n");
	if (rise & MCPPKS_SB4_INIT_ERR)
		netdev_warn(p->netdev, "firmware mode init failed\n");

	rise = sb12 & ~p->status.health_sb12;
	if (rise & MCPPKS_LIN_STAT_FERR)
		p->netdev->stats.rx_frame_errors++;
	if (rise & MCPPKS_LIN_STAT_OERR)
		p->netdev->stats.rx_over_errors++;
	if (rise & (MCPPKS_LIN_STAT_AFAULT | MCPPKS_LIN_STAT_ABAUDERR))
		netdev_warn(p->netdev,
			    "LIN receiver fault, SB12 0x%02x (bus activity or autobaud)\n",
			    sb12);

	p->status.health_sb0 = sb0;
	p->status.health_sb4 = sb4;
	p->status.health_sb12 = sb12;

	spin_lock(&p->status.rx_lock);
	if (rep[MCPPKS_ST_ID] && rep[MCPPKS_ST_ID] == p->status.await_id) {
		memcpy(p->status.buf, rep, MCPPKS_PACKET_SIZE);
		p->status.await_id = 0;
		complete(&p->status.done);
	}
	spin_unlock(&p->status.rx_lock);
}

static void mcppks_rx_complete(struct urb *urb)
{
	struct mcppks *p = urb->context;
	unsigned long flags;
	int ret;

	if (atomic_read(&p->stopping))
		return;

	switch (urb->status) {
	case 0:
		break;
	case -ENOENT:
	case -ECONNRESET:
	case -ESHUTDOWN:
		return;
	default:
		netdev_warn(p->netdev, "RX URB error: %d\n", urb->status);
		/* A transfer was damaged or lost. The in-progress frame
		 * (if any) cannot be trusted, and subscribers deserve the
		 * device error notification either way, matching the UART
		 * engine's LIN_ERR_DEV on receiver overrun. Flushing now
		 * delivers a PID-less LIN_ERR_DEV frame under LIN_ID_NONE
		 * when nothing was in progress.
		 */
		spin_lock_irqsave(&p->rx.lock, flags);
		p->rx.assembler.err_mask |= LIN_ERR_DEV;
		p->rx.carry_len = 0;
		mcppks_emit_frame(p);
		mcppks_rx_timeout_arm(p);
		spin_unlock_irqrestore(&p->rx.lock, flags);
		goto resubmit;
	}

	if (urb->actual_length >= 2) {
		const u8 *buf = urb->transfer_buffer;

		/* Dispatch on the leading EXEC tag: a status packet goes to
		 * the health check and the cookie matched barrier waiter
		 * and stays out of the event parser, a CBUF2 packet flows
		 * into it. Anything else is not a packet type the
		 * firmware emits, feeding it to the tag parser would
		 * decode noise, so it is dropped and booked.
		 */
		if (buf[0] == MCPPKS_EXEC_TAG_PACKET_ID) {
			mcppks_status_rx(p, buf, urb->actual_length);
		} else if (buf[0] == MCPPKS_EXEC_TAG_CBUF2_DATA) {
			mcppks_parse_events(p, buf, urb->actual_length);
		} else {
			p->netdev->stats.rx_dropped++;
			if (net_ratelimit())
				netdev_warn(p->netdev,
					    "unknown IN packet type 0x%02x\n",
					    buf[0]);
		}
	}

resubmit:
	ret = usb_submit_urb(urb, GFP_ATOMIC);
	if (ret && ret != -EPERM)
		netdev_warn(p->netdev, "RX URB resubmit failed: %d\n", ret);
}

/* --- LIN core ops --- */

/* All ops are stubs returning -EOPNOTSUPP until the protocol path
 * commits land. The skeleton exists so the netdev registers cleanly
 * and userspace can see the interface; correctness gates real ops
 * via the LIN_CAP_* bits, which we leave at zero here.
 */

/* The firmware has no separate "enter master mode" command — it is
 * always ready to transmit when asked via the script TX path. master_
 * start/stop just acknowledge the role claim from the LIN core. The
 * firmware's "OPMODE" surface (display/listen/transmit) in the Java
 * library is a display filter, not a wire-level mode.
 */
static int mcppks_master_start(struct lin_dev *ld)
{
	/* Claiming the role makes every header on the bus ours, which is
	 * what lets the RX path report an unanswered one.
	 */
	struct mcppks *p = netdev_priv(ld->dev);

	set_bit(LIN_SCHED_F_MASTER_RUNNING, &p->scheduler.flags);
	return 0;
}

static int mcppks_master_stop(struct lin_dev *ld)
{
	/* The core also calls schedule_stop on master release, but a
	 * driver-side halt here belts-and-braces against any path that
	 * skips that — e.g. interface shutdown via lin_unregister_netdev.
	 */
	struct mcppks *p = netdev_priv(ld->dev);

	clear_bit(LIN_SCHED_F_MASTER_RUNNING, &p->scheduler.flags);
	mcppks_engine_halt(p);
	return 0;
}

/* --- master schedule engine ---
 *
 * A software cadence around the shared lin_scheduler state machine
 * (dev/sched.c). The device firmware has no on-board scheduler; a
 * per-slot delayed_work calls mcppks_send_header for each entry.
 *
 * All four slot types are fired here: UNCOND/DIAG poll every cycle,
 * SPORADIC polls the highest-priority dirty member, and EVENT polls the
 * trigger and lets the RX path interpret the wire answer (a corrupt
 * answer is a member collision that diverts to the collision-resolving
 * schedule for one pass). The engine sends header-only — published
 * responses come from the firmware's slave-profile table (set_response),
 * so the master never embeds response data in the header.
 *
 * Concurrency: @sched_lock protects @scheduler (the caller lock the
 * lin_scheduler_* helpers expect). The work callback never sleeps
 * (header_send uses async URB submit), so the lock is a spinlock. The
 * event-answer hand-off to the RX completion (@ev_* / @cr_request) is
 * lock-free (see the struct comment). The lin_dev_ops run under the
 * core's policy_lock (a mutex) and so may sleep on
 * cancel_delayed_work_sync inside engine_halt.
 */

/* True while a firmware table rebuild is in flight or still inside its
 * settle window, during which the firmware silently drops any header
 * it is polled with.
 *
 * Context: any.
 * Return: true when the engine must stand down for this slot.
 */
static bool mcppks_reseat_pending(const struct mcppks *p)
{
	return atomic_read(&p->resync_busy);
}

/* Per-slot duration in jiffies, the library resolves the fallback. */
static unsigned long mcppks_slot_delay(const struct lin_schedule *s,
				       const struct lin_schedule_slot *slot)
{
	return usecs_to_jiffies(ktime_to_us(lin_schedule_slot_duration(s, slot)));
}

/* Fire one TYPE_UNCOND or TYPE_DIAG slot — header only. frames[0].id is
 * the ID. Caller holds @sched_lock; we drop it across the header_send
 * because mcppks_send_header acquires @tx.lock and we don't want
 * nested-lock surprises.
 */
static void mcppks_run_uncond(struct mcppks *p, struct lin_dev *ld,
			      const struct lin_schedule_slot *slot)
	__releases(&p->sched_lock)
	__acquires(&p->sched_lock)
{
	u8 id = slot->frames[0].id;

	spin_unlock(&p->sched_lock);
	if (mcppks_send_header(ld, id, NULL, 0, false, false))
		p->netdev->stats.tx_errors++;
	spin_lock(&p->sched_lock);
}

/* Fire one TYPE_SPORADIC slot. The slot lists candidate frames in
 * priority order (frames[0] highest); the master polls the highest-
 * priority one whose published response is dirty (updated since it last
 * went out), and stays silent if none is fresh. As with unconditional
 * slots we send header-only — the device auto-answers from its slave
 * profile (set via set_response) — so all this picks is whether, and for
 * which ID, to poll this cycle. Caller holds @sched_lock; we take
 * @resp_lock nested under it to read/clear the dirty flags, then drop
 * @sched_lock across header_send exactly like mcppks_run_uncond.
 */
static void mcppks_run_sporadic(struct mcppks *p, struct lin_dev *ld,
				const struct lin_schedule_slot *slot)
	__releases(&p->sched_lock)
	__acquires(&p->sched_lock)
{
	u8 send_id = LIN_ID_NONE;
	unsigned long flags;
	unsigned int i;

	/* Pick the highest priority member with news, but do NOT consume
	 * the claim here. Freshness is consumed where delivery is proven,
	 * by the readback in mcppks_emit_frame.
	 *
	 * This used to be an optimistic clear with a restore on failure,
	 * because the readback confirmation was believed to arrive far
	 * too late to gate on. That was an artefact of the driver holding
	 * frames until the next break: once a frame closes on its known
	 * length and CBUF2 is flushed promptly, the confirmation lands
	 * within a few milliseconds, well inside a slot. Consuming on
	 * proof of delivery is both simpler and more accurate, and it
	 * removes the guesswork about whether a header that was merely
	 * submitted actually reached the wire.
	 *
	 * The claim therefore survives a poll that the firmware dropped,
	 * a corrupted response (the readback restores it explicitly), and
	 * a lost readback, each of which simply re-polls next cycle. The
	 * cost is that a member holds its priority for one extra cycle if
	 * its confirmation outruns the slot, which is a duplicate poll,
	 * never a lost publish.
	 */
	spin_lock_irqsave(&p->resp_lock, flags);
	for (i = 0; i < slot->frame_count; i++) {
		u8 id = slot->frames[i].id & LIN_ID_MASK;

		if (p->resp[id].present && p->resp[id].dirty) {
			send_id = id;
			break;
		}
	}
	spin_unlock_irqrestore(&p->resp_lock, flags);

	if (send_id == LIN_ID_NONE)
		return;		/* nothing fresh this cycle — silent slot */

	spin_unlock(&p->sched_lock);
	if (mcppks_send_header(ld, send_id, NULL, 0, false, false))
		p->netdev->stats.tx_errors++;
	spin_lock(&p->sched_lock);
}

/* Fire one TYPE_EVENT slot: poll the trigger header (frames[0].id) and let
 * the bus answer. The outcome is read from the wire by the RX path, not
 * from master-local state: a clean single answer is delivered to
 * subscribers as usual; a corrupt one is a member collision that the RX
 * path turns into a CR-divert request the engine services; silence is just
 * "no event". A master that also publishes a member does not self-answer
 * here — the device keys slave profiles by header ID and the trigger has
 * no profile. We arm the answer match before the header goes out. Caller
 * holds @sched_lock; we drop it across header_send like the other slots.
 */
static void mcppks_run_event(struct mcppks *p, struct lin_dev *ld,
			     const struct lin_schedule_slot *slot)
	__releases(&p->sched_lock)
	__acquires(&p->sched_lock)
{
	u8 trigger = slot->frames[0].id & LIN_ID_MASK;

	WRITE_ONCE(p->ev_trigger, trigger);
	WRITE_ONCE(p->ev_cr_sched_id, slot->cr_sched_id);
	WRITE_ONCE(p->ev_await, true);
	p->ev_stale = false;

	spin_unlock(&p->sched_lock);
	if (mcppks_send_header(ld, trigger, NULL, 0, false, false))
		p->netdev->stats.tx_errors++;
	spin_lock(&p->sched_lock);
}

static void mcppks_engine_work(struct work_struct *w)
{
	struct mcppks *p = container_of(to_delayed_work(w),
					struct mcppks, engine);
	struct lin_dev *ld = lin_get_ml_priv(p->netdev);
	struct lin_scheduler *sched = &p->scheduler;
	const struct lin_schedule *s;
	const struct lin_schedule_slot *slot;
	unsigned long delay;
	int req;

	spin_lock(&p->sched_lock);

	/* Service a collision-resolving divert requested by the RX path:
	 * switch to the CR schedule for one pass, remembering where to
	 * resume. The scheduler struct is caller locked, so the entry
	 * writes its divert fields directly, the same way the UART
	 * kthread's divert does. Skipped if a divert is already running,
	 * the engine is idle, or the CR schedule isn't loaded.
	 */
	req = atomic_xchg(&p->cr_request, 0);
	if (req && !sched->diverted &&
	    test_bit(LIN_SCHED_F_RUNNING, &sched->flags) &&
	    sched->active >= 0) {
		u8 cr = req - 1;

		if (cr < LIN_SCHEDULES_MAX && sched->schedules[cr]) {
			sched->saved_sched_id = sched->active;
			sched->saved_slot = sched->slot;
			sched->active = cr;
			sched->slot = 0;
			sched->diverted = true;
		}
	}

	/* Apply a deferred activation at this slot boundary: the previous
	 * slot's slot_us has elapsed, so the switch here honours the
	 * activate-at-boundary rule. An explicit activate overrides any
	 * in-flight CR divert (the library clears it), awaited event, and
	 * any not yet serviced divert request (which referenced the old
	 * schedule's CR table). The library completes @switch_done, waking
	 * the blocked schedule_activate() caller.
	 */
	if (test_bit(LIN_SCHED_F_RUNNING, &sched->flags) &&
	    sched->switch_req) {
		lin_scheduler_switch_active(sched);
		WRITE_ONCE(p->ev_await, false);
		atomic_set(&p->cr_request, 0);
	}

	if (!test_bit(LIN_SCHED_F_RUNNING, &sched->flags) ||
	    sched->active < 0 || !sched->schedules[sched->active]) {
		spin_unlock(&p->sched_lock);
		return;
	}

	/* Defensive clamp, mirroring the library's own advance wrap: a
	 * divert resume can land past the end of a schedule that was
	 * replaced while diverted from (the core rejects replacing the
	 * ACTIVE schedule, not the diverted one).
	 */
	s = sched->schedules[sched->active];
	if (sched->slot >= s->slot_count)
		sched->slot = 0;

	/* The previous slot's response window ends at this boundary: an
	 * event answer that has not arrived by now is silence, and any
	 * later corrupt frame belongs to the new slot, not the trigger.
	 * This bounds the collision classification near the event slot
	 * (run_event re-arms below for a new event slot). The answer now
	 * normally lands within its own slot, so the extra boundary is
	 * margin rather than necessity, kept because a short slot can
	 * still be outrun by the readback, and it can
	 * into this dispatch legitimately, so a still-armed window
	 * survives one extra boundary and expires at the second. The
	 * identity gate in emit keeps other frames unaffected meanwhile.
	 */
	if (READ_ONCE(p->ev_await) && p->ev_stale)
		WRITE_ONCE(p->ev_await, false);
	p->ev_stale = READ_ONCE(p->ev_await);

	slot = &s->slots[sched->slot];

	/* Stand every slot type down while a table rebuild is in
	 * flight: a header polled mid swap could be answered from either
	 * generation, which no readback could attribute to a publish.
	 * Unconditional and diagnostic slots lose only a poll, but
	 * losing it silently
	 * would stall the whole schedule with nothing reported, so the
	 * skip is booked. The slot still advances, keeping the
	 * schedule's phase, which is what the sporadic path already did.
	 */
	if (mcppks_reseat_pending(p)) {
		p->netdev->stats.tx_dropped++;
	} else {
		switch (slot->type) {
		case LIN_SCHED_TYPE_UNCOND:
		case LIN_SCHED_TYPE_DIAG:
			mcppks_run_uncond(p, ld, slot);
			break;
		case LIN_SCHED_TYPE_SPORADIC:
			mcppks_run_sporadic(p, ld, slot);
			break;
		case LIN_SCHED_TYPE_EVENT:
			mcppks_run_event(p, ld, slot);
			break;
		default:
			break;
		}
	}

	delay = mcppks_slot_delay(s, slot);

	/* The run_* helpers drop @sched_lock across header_send, so an
	 * engine halt can land mid slot: re-check before the advance,
	 * which dereferences the active schedule (the old open coded
	 * advance was a bare increment and did not need this).
	 */
	if (!test_bit(LIN_SCHED_F_RUNNING, &sched->flags) ||
	    sched->active < 0 || !sched->schedules[sched->active]) {
		spin_unlock(&p->sched_lock);
		return;
	}

	/* Advance through the library: it wraps the pass, resumes a
	 * completed CR divert, and arms @next_slot (consumed by deadline
	 * driven engines, our cadence is the work delay below).
	 */
	lin_scheduler_advance(sched);

	schedule_delayed_work(&p->engine, delay);

	spin_unlock(&p->sched_lock);
}

/* Stop the engine and forget the active schedule. Safe to call with
 * nothing active. Runs from a lin_dev_op under the core's policy_lock
 * (a mutex); cancel_delayed_work_sync may sleep, which is fine because
 * the work callback never takes policy_lock.
 */
static void mcppks_engine_halt(struct mcppks *p)
{
	unsigned long flags;
	bool need = false;
	int id;

	spin_lock(&p->sched_lock);
	lin_scheduler_stop(&p->scheduler);
	WRITE_ONCE(p->ev_await, false);
	spin_unlock(&p->sched_lock);

	atomic_set(&p->cr_request, 0);
	cancel_delayed_work_sync(&p->engine);

	/* Mastering suppressed the trigger keyed event answers. With the
	 * engine silent this node serves as a plain slave again, so
	 * reconcile if any member has pending news to answer a remote
	 * master's polls with.
	 */
	WRITE_ONCE(p->ev_suppress, false);
	spin_lock_irqsave(&p->resp_lock, flags);
	for (id = 0; id <= LIN_ID_MASK; id++)
		if (mcppks_ev_pick_locked(p, (u8)id) != LIN_ID_NONE) {
			need = true;
			break;
		}
	spin_unlock_irqrestore(&p->resp_lock, flags);
	/* Skipped on the teardown paths, where netif_running() is already
	 * false and the cold reset wipes the table anyway.
	 */
	if (need && netif_running(p->netdev))
		(void)mcppks_reseat_sync(p);
}

static int mcppks_schedule_load(struct lin_dev *ld,
				const struct lin_schedule *schedule)
{
	struct mcppks *p = netdev_priv(ld->dev);
	struct lin_schedule *copy, *old;

	copy = kmemdup(schedule, struct_size(schedule, slots, schedule->slot_count),
		       GFP_KERNEL);
	if (!copy)
		return -ENOMEM;

	/* The core rejects (re)loading the active sched_id, so @copy never
	 * replaces a schedule the engine is currently running.
	 */
	spin_lock(&p->sched_lock);
	old = lin_scheduler_load(&p->scheduler, copy);
	spin_unlock(&p->sched_lock);

	kfree(old);
	return 0;
}

static int mcppks_schedule_delete(struct lin_dev *ld, u8 sched_id)
{
	struct mcppks *p = netdev_priv(ld->dev);
	struct lin_schedule *old;

	spin_lock(&p->sched_lock);
	old = lin_scheduler_remove(&p->scheduler, sched_id);
	spin_unlock(&p->sched_lock);

	kfree(old);
	return 0;
}

static int mcppks_schedule_activate(struct lin_dev *ld, u8 sched_id)
{
	struct mcppks *p = netdev_priv(ld->dev);
	unsigned long timeout;
	unsigned long flags;
	bool live = false;
	int id;

	/* Becoming master: retract any trigger keyed event answers
	 * before the engine can fire its first slot, a master does not
	 * self answer its own event poll. The suppression flag is raised
	 * first so the retraction resync (and every later one) uploads
	 * none, and endpoint order guarantees the firmware digests the
	 * retraction before the first header, which queues behind it on
	 * the same OUT pipe. On the running-to-running switch leg the
	 * flag is already up and @ev_pub already empty.
	 */
	WRITE_ONCE(p->ev_suppress, true);
	spin_lock_irqsave(&p->resp_lock, flags);
	for (id = 0; id <= LIN_ID_MASK; id++)
		if (p->ev_pub[id] != LIN_ID_NONE) {
			live = true;
			break;
		}
	spin_unlock_irqrestore(&p->resp_lock, flags);
	if (live) {
		int ret = mcppks_reseat_sync(p);

		if (ret) {
			/* Do not start mastering with our own event answers
			 * still live in the firmware, a master must not
			 * self answer its event polls. Whatever failed
			 * (report wrap at build or transport), the report
			 * never reached the firmware, which still holds
			 * the unretracted table. Unwind the suppression
			 * and reconcile back to the unsuppressed slave
			 * state.
			 */
			WRITE_ONCE(p->ev_suppress, false);
			(void)mcppks_reseat_sync(p);
			return ret;
		}
	}

	spin_lock(&p->sched_lock);

	/* No schedule in flight: start from slot 0 immediately. */
	if (!test_bit(LIN_SCHED_F_RUNNING, &p->scheduler.flags)) {
		p->scheduler.active = sched_id;
		p->scheduler.slot = 0;
		set_bit(LIN_SCHED_F_RUNNING, &p->scheduler.flags);
		/* A racing RX classification can outlive engine_halt's
		 * clears (ev_await sampled just before the halt), scrub the
		 * divert hand-off before the first slot fires.
		 */
		WRITE_ONCE(p->ev_await, false);
		atomic_set(&p->cr_request, 0);
		schedule_delayed_work(&p->engine, 0);
		spin_unlock(&p->sched_lock);
		return 0;
	}

	/* A schedule is running: wait for the in-flight slot to finish,
	 * then the engine switches at the next slot boundary and
	 * completes us. Bound the wait by the spec's per-slot maximum.
	 */
	reinit_completion(&p->scheduler.switch_done);
	p->scheduler.switch_to = sched_id;
	p->scheduler.switch_req = true;
	timeout = usecs_to_jiffies(LIN_SCHEDULE_SLOT_MAX_US) +
		  msecs_to_jiffies(100);
	spin_unlock(&p->sched_lock);

	if (!wait_for_completion_timeout(&p->scheduler.switch_done, timeout)) {
		int ret = -ETIMEDOUT;

		/* The engine may have applied the switch in the same
		 * instant the timeout fired. Re-check.
		 */
		spin_lock(&p->sched_lock);
		if (!p->scheduler.switch_req && p->scheduler.active == sched_id)
			ret = 0;
		else
			p->scheduler.switch_req = false;
		spin_unlock(&p->sched_lock);
		return ret;
	}
	return 0;
}

static int mcppks_schedule_stop(struct lin_dev *ld)
{
	mcppks_engine_halt(netdev_priv(ld->dev));
	return 0;
}

/* Send one LIN header (and optional data + checksum) onto the bus.
 *
 * On the wire we build a "run script" command — Microchip-style firmware
 * script encoding the BREAK_TX opcode followed by PID and an optional
 * data payload. Layout matches LINWriteProcessor.LINTransmitProcess()
 * from the LIN Analyzer GUI:
 *
 *   byte 0   0x03            MCPPKS_CMD_SCRIPT
 *   byte 1   5 + len         script length
 *   byte 2   0x84            XMT_FRAME opcode (break + sync implied)
 *   byte 3   op_len          operand length (PID + data + checksum)
 *   byte 4   PID             6-bit ID with parity bits
 *   bytes 5..5+len-1         data (omitted for len == 0)
 *   byte 5+len               checksum (omitted for len == 0)
 *   next 3 bytes             0x1F 0x77 (host marker), 0x00 (end of data)
 *
 * The firmware transmits the script operand verbatim, so for a
 * payload-carrying send the checksum byte is ours to compute and
 * append, selected by @enhanced_checksum. This is the vendor stack's
 * own division of labour (its host-side encoder appends the checksum,
 * and its force-debug mode omits it precisely to emit malformed
 * frames), and it is now also what the slave-profile path does: both
 * transmit paths carry a host computed checksum, see the entry
 * encoding comment for why the firmware's generator is bypassed.
 *
 * The TX bytes the firmware actually puts on the wire come back to us
 * as TAG_LIN_BYTE_TX events in the RX stream, which the parser folds
 * into the standard frame builder.
 *
 * @sync selects how far the call waits: the schedule engine fires and
 * forgets, returning on URB submission, because its slot timer paces
 * the cadence. The one-shot lin_dev_ops entry point waits for the
 * device to actually take the report, see mcppks_op_header_send.
 */
static int mcppks_send_header(struct lin_dev *ld, u8 lin_id,
			      const u8 *data, u8 len, bool enhanced_checksum,
			      bool sync)
{
	struct mcppks *p = netdev_priv(ld->dev);
	u8 buf[MCPPKS_PACKET_SIZE];
	u8 op_len;
	u8 pid;
	int ret;

	if (len > LIN_MAX_DLEN)
		return -EINVAL;

	pid = lin_pid(lin_id);

	op_len = 1 + len + (len ? 1 : 0);

	memset(buf, 0, sizeof(buf));
	buf[0] = MCPPKS_CMD_SCRIPT;
	buf[1] = 4 + op_len;
	buf[2] = MCPPKS_SCRIPT_LIN_XMT_FRAME;
	buf[3] = op_len;
	buf[4] = pid;

	if (len) {
		memcpy(&buf[5], data, len);
		/* The firmware transmits the script operand verbatim, the
		 * vendor stack appends the checksum in host software (its
		 * force debug mode omits it precisely to emit malformed
		 * frames), so the checksum byte is ours to supply.
		 */
		buf[5 + len] = enhanced_checksum ?
			lin_enhanced_checksum(pid, data, len) :
			lin_classic_checksum(data, len);
	}

	/* Host marker + end of data after the operand (or after the PID
	 * for a header-only send). The marker echoes its operand back as
	 * a 0x1C event when the script engine reaches it, and the 0x77
	 * operand doubles as the firmware's hardcoded CBUF2 flush
	 * trigger. The 0x00 is the EXEC end of data tag closing the
	 * report.
	 */
	buf[4 + op_len + 0] = MCPPKS_SCRIPT_MARKER;
	buf[4 + op_len + 1] = MCPPKS_SCRIPT_COMPLETE;
	buf[4 + op_len + 2] = 0x00;

	ret = sync ? mcppks_submit_cmd_sync(p, buf) :
		     mcppks_submit_cmd(p, buf);
	if (ret)
		return ret;

	ld->dev->stats.tx_packets++;
	ld->dev->stats.tx_bytes += len;
	return 0;
}

/* lin_dev_ops.header_send: one-shot header + payload for the core
 * (LIN_RAW_SLEEP today). The op contract is synchronous and the caller
 * may activate a schedule immediately after return, so this waits in
 * two stages.
 *
 * First for the device to take the report, which is a real event now
 * rather than an estimate: a successful submit only means queued, and
 * the report has to reach the device before its script can run.
 *
 * Then for the wire, still an estimate: the firmware acknowledges no
 * script and its only completion signal, the 0x1C marker, comes back
 * through the buffered event readback tens of milliseconds later,
 * which would cost more latency than it buys. It buys little because
 * the firmware executes CBUF1 in order, so a schedule header queued
 * behind this one cannot overtake it on the wire, whether or not we
 * waited. Sized as the spec's 1.4x nominal allowance over 34 header
 * bits plus 10 per response byte, and the margin now covers firmware
 * digestion alone.
 */
static int mcppks_op_header_send(struct lin_dev *ld, u8 lin_id,
				 const u8 *data, u8 len,
				 bool enhanced_checksum)
{
	u32 bitrate = ld->bitrate ?: LIN_BITRATE_DEFAULT;
	struct mcppks *p = netdev_priv(ld->dev);
	unsigned long flags;
	int ret;

	/* Arm the ownership expectation before the script can echo:
	 * the readback that closes this frame tags it MASTER and
	 * PUBLISHER (see mcppks_emit_frame), matching the UART engine
	 * and vlin for a payload carrying one shot.
	 */
	spin_lock_irqsave(&p->rx.lock, flags);
	p->rx.hs_id = lin_id & LIN_ID_MASK;
	p->rx.hs_len = len;
	p->rx.hs_enh = enhanced_checksum;
	memcpy(p->rx.hs_data, data, len);
	p->rx.hs_pending = true;
	spin_unlock_irqrestore(&p->rx.lock, flags);

	ret = mcppks_send_header(ld, lin_id, data, len, enhanced_checksum,
				 true);
	if (!ret)
		msleep(LIN_FRAME_TMAX_MS(len, bitrate) +
		       MCPPKS_HEADER_SEND_MARGIN_MS);

	/* Normally consumed by the readback closing the frame inside
	 * the wait above. Disarm on the failure path and on a readback
	 * that never arrived, a stale expectation must not linger.
	 */
	spin_lock_irqsave(&p->rx.lock, flags);
	p->rx.hs_pending = false;
	spin_unlock_irqrestore(&p->rx.lock, flags);
	return ret;
}

/* --- slave-publisher response table ---
 *
 * Entry encoding (one per registered ID, concatenated in the
 * CMD_SLAVE_PROF packet payload), confirmed against the reference
 * firmware source (comm_lin.h tag bit names, the iddef walker):
 *
 *   byte 0: tag = 0xD0 | ((len + 1) & 0x0F)
 *           bit 7: 1, entry marker (the walker stops on a clear bit 7)
 *           bit 6: CHKSUMDATA, the stored bytes already include the
 *                  checksum and the firmware transmits them verbatim,
 *                  which is what we do, see below
 *           bit 5: ENHANCED_CS, firmware seeds its own checksum with
 *                  the received PID. Inert once bit 6 is set, and we
 *                  deliberately leave it clear rather than assert
 *                  something the firmware will not act on
 *           bit 4: 1, PUBLISH, answer the header (clear would store a
 *                  subscriber entry that only validates)
 *           bits 3..0: STORED byte count, which is len + 1 because the
 *                      checksum is stored with the data. The walker
 *                      uses this to step to the next entry and the
 *                      transmitter uses it as the byte count, so both
 *                      cover the checksum (1..9 here, the 4-bit field
 *                      would syntactically allow 0..15)
 *   byte 1: PID (LIN ID with parity bits), matched byte for byte
 *           against the received header PID
 *   bytes 2..1+len: response data
 *   byte 2+len: checksum over that data, computed host side
 *
 * WHY WE SUPPLY THE CHECKSUM. The firmware can generate it, but its
 * enhanced seed is applied only when the stored PID byte is below
 * 0x3C, a 6 bit ID threshold compared against a full PID
 * (comm_lin.c:1028). Since the stored key is the protected PID, the
 * seed lands only when both parity bits happen to be zero: exactly 15
 * of 64 IDs. The other 49 would silently transmit a CLASSIC checksum
 * while the description says enhanced. Storing our own bytes with bit
 * 6 set bypasses the generator entirely (comm_lin.c:1133 transmits
 * verbatim and appends nothing), so the model on the wire is always
 * the one the description declares.
 *
 * For an event answer the stored key is the TRIGGER's PID, which is
 * what appears on the wire, so seeding the enhanced checksum from it
 * is the LIN event frame rule and is what the encoder does.
 *
 * If a derivative ignored bit 6 it would append a second, wrong
 * checksum byte. That does not fail silently: the readback verify
 * would flag LIN_ERR_TX_READBACK on every publish.
 */
#define MCPPKS_SLAVE_ENTRY_TAG_BASE	0x90
#define MCPPKS_SLAVE_ENTRY_TAG_CHK_ENH	0x20	/* unused, see above */
#define MCPPKS_SLAVE_ENTRY_TAG_CHKDATA	0x40

/* Firmware-side CBUF3 budget fallback. The published reference
 * firmware declares CBUF3_LEN 255, but the APGDT001 derivative shrank the
 * buffer to 40: the vendor GUI's buffer display (which the decompiled
 * stack shows is device reported, used plus unused from the status
 * packet) observed 40, and the status reply latch in ndo_open read
 * exactly 40 from the device on 2026-08-16, so this fallback and the
 * silicon agree. That makes the device, not the 64 byte report, the
 * capacity limit, which is why no multi report upload exists: it
 * would buy nothing. The practical ceiling is three DLC 8 publishers
 * (3 entries of 11 bytes plus the terminator), event answer shadows
 * counting as additional entries against the same budget.
 *
 * Storage is the wire-format packet payload verbatim:
 *
 *   per entry: 3 (tag + PID + checksum) + N (data) bytes
 *   per list:  1 byte terminator (0x00) after the last entry
 *
 * The checksum is stored rather than generated at emission time (see
 * the entry encoding above), so it costs a byte of capacity per
 * entry. The list-level terminator persists in CBUF3 even after the
 * entry list is emptied, which surfaces in the GUI as a 1-byte
 * residue after clear.
 *
 * Budget arithmetic: total_used = sum(3 + len_i) + 1 (terminator),
 * bounded by MCPPKS_CBUF3_BUDGET, one byte SHORT of capacity: the
 * firmware's ring put pre-increments its write index, so upload byte
 * N lands at index N and byte number CBUF3_SIZE would wrap to index
 * 0, where the linear profile walker (it starts at index 1 and never
 * wraps) cannot find it.
 */
#define MCPPKS_CBUF3_SIZE		40
/* Fallback admission budget, superseded at ndo_open by the capacity
 * the status reply reports (@cbuf3_budget).
 */
#define MCPPKS_CBUF3_BUDGET		(MCPPKS_CBUF3_SIZE - 1)
#define MCPPKS_SLAVE_ENTRY_OVERHEAD	3	/* tag + PID + checksum */
#define MCPPKS_SLAVE_LIST_OVERHEAD	1
#define MCPPKS_SLAVE_PACKET_TERMINATOR	0x00

/* The checksum byte stored with an entry's data, in the model the
 * description declared.
 *
 * @wire_pid is the PID that will appear on the wire for this entry,
 * which is the entry's own key: its own PID for an ordinary
 * publisher, the TRIGGER's PID for an event answer. The enhanced
 * checksum covers it, the classic one does not.
 *
 * Context: any, caller holds @resp_lock.
 * Return: the checksum byte.
 */
static u8 mcppks_entry_checksum(u8 wire_pid, const struct mcppks_response *r)
{
	return r->is_cs_enhanced ?
	       lin_enhanced_checksum(wire_pid, r->data, r->len) :
	       lin_classic_checksum(r->data, r->len);
}

/* Sum the CBUF3 usage of all currently-present entries plus the
 * one-shot list terminator. Caller holds @resp_lock. Returns 0 when
 * the table is empty (the terminator is only counted when at least
 * one entry exists — matches what the firmware reports after we
 * clear CBUF3 with cmd 0A).
 */
static unsigned int mcppks_cbuf3_used_locked(const struct mcppks *p)
{
	unsigned int used = 0;
	bool any = false;
	int id;

	for (id = 0; id <= LIN_ID_MASK; id++) {
		if (!p->resp[id].present)
			continue;
		used += MCPPKS_SLAVE_ENTRY_OVERHEAD + p->resp[id].len;
		any = true;
	}
	/* Trigger keyed event answers, reserved at worst case: any
	 * PRESENT member can become the trigger's pick later with no
	 * further capacity check (readback corruption and failed or
	 * resync-overlapped sporadic polls all restore dirty), so the
	 * reservation charges the largest present member per trigger.
	 * Counted even while the engine masters and suppresses the
	 * upload, so a publish admitted mid schedule still fits at the
	 * halt time reupload.
	 */
	for (id = 0; id <= LIN_ID_MASK; id++) {
		u8 members[LIN_ID_MASK + 1];
		unsigned int n, i, worst = 0;

		n = lin_desc_associated_frames(p->netdev, (u8)id, members,
					       ARRAY_SIZE(members));
		for (i = 0; i < n; i++) {
			u8 m = members[i] & LIN_ID_MASK;

			if (p->resp[m].present)
				worst = max_t(unsigned int, worst,
					      MCPPKS_SLAVE_ENTRY_OVERHEAD +
					      p->resp[m].len);
		}
		if (worst) {
			used += worst;
			any = true;
		}
	}
	if (any)
		used += MCPPKS_SLAVE_LIST_OVERHEAD;
	return used;
}

/* Build the single report reseat transaction from the current
 * response table. Report layout:
 *
 *   buf[0]   = MCPPKS_CMD_CLR_CBUF3 (0x0a), no operands
 *   buf[1]   = MCPPKS_CMD_SLAVE_PROF (0x05)
 *   buf[2]   = payload byte count (entries + 1 terminator)
 *   buf[3..] = concatenated entries, then a 0x00 terminator, then a
 *              zero end of data tag outside the count
 *
 * The firmware's EXEC layer processes a report's tags sequentially in
 * one pass, so the clear can never arrive without its rebuild: both
 * split brain shapes of the old two report scheme (clear lost, upload
 * appended behind the old terminator; clear landed, upload lost, the
 * OLD entries still answering from the backing array) are
 * structurally gone. Also rebuilds @ev_pub/@ev_prev to match the
 * assembled table.
 *
 * Context: any, caller holds @resp_lock.
 * Return: 0 on success, or -ENOSPC when the encoded payload exceeds
 * one 64-byte report (a stricter limit than the CBUF3 budget, the
 * report also carries the header bytes and the end of data tag).
 */
static int mcppks_build_reseat_locked(struct mcppks *p, u8 *buf)
{
	unsigned int payload = 0;
	int id;

	memset(buf, 0, MCPPKS_PACKET_SIZE);

	for (id = 0; id <= LIN_ID_MASK; id++) {
		const struct mcppks_response *r = &p->resp[id];
		unsigned int wire_entry;
		u8 tag, pid;

		if (!r->present)
			continue;

		/* Wire-format entry size: tag + PID + data + checksum. */
		wire_entry = MCPPKS_SLAVE_ENTRY_OVERHEAD + r->len;

		/* The report must accommodate: 3 (clear + cmd + count) +
		 * payload so far + this entry + 1 (terminator) + 1 (end
		 * of data). The CBUF3 budget is enforced separately in
		 * set_response, this check guards the report wrap.
		 */
		if (3 + payload + wire_entry + 2 > MCPPKS_PACKET_SIZE)
			return -ENOSPC;

		pid = lin_pid((u8)id);
		tag = MCPPKS_SLAVE_ENTRY_TAG_BASE |
		      MCPPKS_SLAVE_ENTRY_TAG_CHKDATA |
		      ((r->len + 1) & 0x0F);

		buf[3 + payload + 0] = tag;
		buf[3 + payload + 1] = pid;
		memcpy(&buf[3 + payload + 2], r->data, r->len);
		buf[3 + payload + 2 + r->len] = mcppks_entry_checksum(pid, r);

		payload += wire_entry;
	}

	/* Event answers, keyed by the TRIGGER's PID: on the wire an event
	 * slot carries the trigger's PID, so that is the entry the
	 * firmware must match to serve a member's response. Uploaded only
	 * while the member has news (dirty) and only while this node is
	 * not mastering the bus. The stored checksum covers the TRIGGER's
	 * PID, which is the one on the wire and exactly the event frame
	 * checksum rule, and the payload is the member's verbatim,
	 * matching the UART engine's answer (no synthesized member PID
	 * byte).
	 */
	memcpy(p->ev_prev, p->ev_pub, sizeof(p->ev_prev));
	memset(p->ev_pub, LIN_ID_NONE, sizeof(p->ev_pub));
	if (!READ_ONCE(p->ev_suppress)) {
		for (id = 0; id <= LIN_ID_MASK; id++) {
			const struct mcppks_response *r;
			unsigned int wire_entry;
			u8 member, tag, pid;

			member = mcppks_ev_pick_locked(p, (u8)id);
			if (member == LIN_ID_NONE)
				continue;

			r = &p->resp[member];
			wire_entry = MCPPKS_SLAVE_ENTRY_OVERHEAD + r->len;
			if (3 + payload + wire_entry + 2 >
			    MCPPKS_PACKET_SIZE) {
				memset(p->ev_pub, LIN_ID_NONE,
				       sizeof(p->ev_pub));
				return -ENOSPC;
			}

			/* Keyed by the TRIGGER's PID, which is also what
			 * the enhanced checksum must cover.
			 */
			pid = lin_pid((u8)id);
			tag = MCPPKS_SLAVE_ENTRY_TAG_BASE |
			      MCPPKS_SLAVE_ENTRY_TAG_CHKDATA |
			      ((r->len + 1) & 0x0F);

			buf[3 + payload + 0] = tag;
			buf[3 + payload + 1] = pid;
			memcpy(&buf[3 + payload + 2], r->data, r->len);
			buf[3 + payload + 2 + r->len] =
				mcppks_entry_checksum(pid, r);
			payload += wire_entry;

			p->ev_pub[id] = member;
		}
	}

	/* Wire time CBUF3 backstop: the admission reservation should make
	 * this unreachable, later re-dirtying is pre-reserved, but the
	 * firmware's circular buffer must never be overfilled (the vendor
	 * library refuses host side), so verify the assembled table too.
	 */
	if (payload &&
	    payload + MCPPKS_SLAVE_LIST_OVERHEAD > p->cbuf3_budget) {
		memset(p->ev_pub, LIN_ID_NONE, sizeof(p->ev_pub));
		return -ENOSPC;
	}

	buf[3 + payload] = MCPPKS_SLAVE_PACKET_TERMINATOR;
	payload += 1;

	buf[0] = MCPPKS_CMD_CLR_CBUF3;
	buf[1] = MCPPKS_CMD_SLAVE_PROF;
	buf[2] = (u8)payload;

	return 0;
}

/* Queue the reseat transaction on @slot: rebuild the firmware's
 * response table from the driver's in one report (see
 * mcppks_build_reseat_locked). CBUF3 has no per entry removal, so
 * every change is a wipe and reseat. Concurrent reseats serialise on
 * the OUT pipe and the last report queued is the newest snapshot.
 *
 * Context: any, caller holds @resp_lock and owns @slot.
 * Return: 0 when the transaction was queued, or -errno with the slot
 * released.
 */
static int mcppks_reseat_locked(struct mcppks *p, int slot)
{
	u8 buf[MCPPKS_PACKET_SIZE];
	int ret;

	ret = mcppks_build_reseat_locked(p, buf);
	if (ret) {
		mcppks_tx_release(p, slot);
		return ret;
	}

	return mcppks_tx_submit_slot(p, slot, buf);
}

/* Reseat from process context: queue the transaction and wait for
 * its transport completion. Digestion needs no separate confirmation
 * on this firmware: exec_svc() consumes OUT reports in arrival order,
 * one per pass of a free running loop, and exec_packet_proc() applies
 * the whole clear plus upload synchronously before the buffer is
 * released, so a transport confirmed reseat is applied before any
 * locally sourced traffic queued behind it on the same endpoint,
 * headers included. Measured on hardware, a reseat is answered by
 * the very next 5 ms slot.
 *
 * A remote master is not ordered by our endpoint: its header enters
 * through the firmware's UART receive interrupt, which searches the
 * profile buffer directly, and the transmit interrupt fetches
 * response bytes from that buffer mid frame. A remote poll in the
 * sub millisecond gap before the parse is answered from the previous
 * table, inside the answer commit window every slave engine has, and
 * one racing the rewrite itself can read a torn table. Both are
 * device properties no host side fence closes, self healed by the
 * master's next poll, documented in lin-devnotes.rst.
 *
 * Context: process context, may sleep, must not hold @resp_lock.
 * Return: 0 when the transaction is transport confirmed, else -errno
 * when it cannot be trusted to have reached the firmware, which then
 * still answers from the previous table.
 */
static int mcppks_reseat_sync(struct mcppks *p)
{
	u8 buf[MCPPKS_PACKET_SIZE];
	unsigned long flags;
	int ret;

	atomic_inc(&p->resync_busy);

	if (atomic_read(&p->stopping)) {
		ret = -ENODEV;
		goto out;
	}

	/* The snapshot is built under the response-table lock, the send
	 * runs unlocked (the synchronous helper sleeps). An RX-side
	 * retire cannot slip its newer table into the gap: it defers
	 * whenever @resync_busy is raised, which happened above, before
	 * this build could start (see mcppks_ev_retire_locked for the
	 * lock order argument).
	 *
	 * On a transport failure the report either never arrived, and
	 * the firmware still answers from the previous table, or in the
	 * lost-ACK corner the device consumed a report the host calls
	 * failed. Both converge: the caller's rollback reseats the
	 * driver's table, and that report lands after this one.
	 */
	spin_lock_irqsave(&p->resp_lock, flags);
	ret = mcppks_build_reseat_locked(p, buf);
	spin_unlock_irqrestore(&p->resp_lock, flags);
	if (!ret)
		ret = mcppks_submit_cmd_sync(p, buf);
out:
	atomic_dec(&p->resync_busy);
	return ret;
}

/* Adaptive readiness barrier: the firmware answers a status request
 * only after digesting every preceding command (and it holds the
 * reply while a freshly written control block is still unprocessed),
 * so the round trip returns exactly when it is ready to work again.
 * The request carries a rotating non zero cookie and the RX path
 * completes the wait only for the reply echoing it, so a reply left
 * floating by a timed out barrier mismatches every later barrier and
 * is dropped rather than answering one it does not belong to.
 * Requesters are serialised by @status.lock, and @status.rx_lock
 * makes the RX side's match and copy atomic against arming, see the
 * struct comment.
 *
 * Context: process context, may sleep.
 * Return: 0 with the 64 byte report copied to @rep (when @rep is
 * not NULL), -ETIMEDOUT when no matching reply arrived inside the
 * window, else the -errno of a failed submission.
 */
static int mcppks_status_barrier(struct mcppks *p, u8 *rep)
{
	unsigned long flags;
	u8 cookie;
	bool ok;
	int ret;

	mutex_lock(&p->status.lock);
	if (++p->status.id_seq == 0)
		p->status.id_seq = 1;
	cookie = p->status.id_seq;
	spin_lock_irqsave(&p->status.rx_lock, flags);
	reinit_completion(&p->status.done);
	p->status.await_id = cookie;
	spin_unlock_irqrestore(&p->status.rx_lock, flags);
	ret = mcppks_status_request(p, cookie);
	if (ret) {
		/* Nothing went out, so nothing will answer: fail now
		 * instead of sleeping the full window for a reply that
		 * was never solicited, and with the submit errno rather
		 * than a mislabelled timeout.
		 */
		spin_lock_irqsave(&p->status.rx_lock, flags);
		p->status.await_id = 0;
		spin_unlock_irqrestore(&p->status.rx_lock, flags);
		mutex_unlock(&p->status.lock);
		return ret;
	}
	ok = wait_for_completion_timeout(&p->status.done,
					 msecs_to_jiffies(MCPPKS_DEV_TIMEOUT_MS)) != 0;
	spin_lock_irqsave(&p->status.rx_lock, flags);
	p->status.await_id = 0;
	if (ok && rep)
		memcpy(rep, p->status.buf, MCPPKS_PACKET_SIZE);
	spin_unlock_irqrestore(&p->status.rx_lock, flags);
	mutex_unlock(&p->status.lock);
	return ok ? 0 : -ETIMEDOUT;
}

static int mcppks_set_response(struct lin_dev *ld, u8 lin_id,
			       const u8 *data, u8 len, bool enhanced_checksum)
{
	struct mcppks *p = netdev_priv(ld->dev);
	u8 id = lin_id & LIN_ID_MASK;
	struct mcppks_response old;
	unsigned long flags;
	int ret;

	if (len < 1 || len > LIN_MAX_DLEN)
		return -EINVAL;

	spin_lock_irqsave(&p->resp_lock, flags);
	old = p->resp[id];

	/* Retain the outgoing generation for in-flight readback echoes. */
	if (p->resp[id].present) {
		memcpy(p->resp[id].prev_data, p->resp[id].data,
		       p->resp[id].len);
		p->resp[id].prev_len = p->resp[id].len;
		p->resp[id].prev_enh = p->resp[id].is_cs_enhanced;
		p->resp[id].prev_valid = true;
	} else {
		p->resp[id].prev_valid = false;
	}

	memcpy(p->resp[id].data, data, len);
	p->resp[id].len = len;
	p->resp[id].is_cs_enhanced = enhanced_checksum;
	p->resp[id].present = true;
	p->resp[id].dirty = true;	/* fresh data to publish */

	/* CBUF3 budget, measured on the applied state rather than
	 * predicted by deltas: the trigger keyed event shadows follow
	 * from the whole table's dirty state (one member may shadow
	 * several triggers, an update may already be shadowed), so
	 * apply first, measure exactly, and roll back on overflow.
	 * Nothing has reached the firmware yet, and @old restores
	 * everything including the retained generation.
	 */
	if (mcppks_cbuf3_used_locked(p) > p->cbuf3_budget) {
		p->resp[id] = old;
		spin_unlock_irqrestore(&p->resp_lock, flags);
		return -ENOSPC;
	}
	spin_unlock_irqrestore(&p->resp_lock, flags);

	/* Transport confirmation is the whole handshake: the firmware
	 * consumes OUT reports in arrival order and applies the rebuild
	 * synchronously on receipt, so a confirmed reseat is applied
	 * before the next locally mastered header can leave, headers
	 * queue behind it on the same endpoint. Measured on hardware,
	 * the new bytes answer the very next 5 ms slot. A remote
	 * master's polls are not so ordered, see mcppks_reseat_sync()
	 * and lin-devnotes.rst for the windows that leaves. The
	 * digestion barrier that used to follow here checked a fact now
	 * established, and its timeout was the one ambiguous failure in
	 * the path, rolling back a table the firmware had almost
	 * certainly applied.
	 */
	ret = mcppks_reseat_sync(p);
	if (ret) {
		/* Restore the previous entry so the core's reject matches
		 * the driver state, then reseat the old table, which fit
		 * before, so coexisting publishes recover (reached on the
		 * -ENOSPC report wrap, a transport failure, or a dying
		 * device).
		 */
		spin_lock_irqsave(&p->resp_lock, flags);
		p->resp[id] = old;
		spin_unlock_irqrestore(&p->resp_lock, flags);
		if (mcppks_reseat_sync(p))
			netdev_warn(p->netdev,
				    "publish rollback resync failed, firmware response table stale until the next publish\n");
		return ret;
	}
	return 0;
}

static int mcppks_clear_response(struct lin_dev *ld, u8 lin_id)
{
	struct mcppks *p = netdev_priv(ld->dev);
	u8 id = lin_id & LIN_ID_MASK;
	unsigned long flags;

	spin_lock_irqsave(&p->resp_lock, flags);
	p->resp[id].present = false;
	p->resp[id].len = 0;
	p->resp[id].is_cs_enhanced = false;
	p->resp[id].dirty = false;
	p->resp[id].prev_valid = false;
	memset(p->resp[id].data, 0, sizeof(p->resp[id].data));
	spin_unlock_irqrestore(&p->resp_lock, flags);

	/* Transport confirmed like every reseat, one URB completion per
	 * clear, so a publisher teardown drains in milliseconds. See
	 * mcppks_reseat_sync() for why digestion needs no separate wait.
	 */
	return mcppks_reseat_sync(p);
}

/* Known-good Control Block (EXEC_CB_LENGTH, 24 bytes) with the
 * firmware defaults from LINModel.m_default_LIN_data. Lives at
 * outbound bytes 1..24 of a CMD_WRITE_CB packet, byte 25 stays zero as
 * the EXEC end of data tag, only the baud-register bytes (CB[22],
 * CB[23]) are overlaid per-call.
 *
 * The firmware copies the block verbatim with no validation (a plain
 * 24 byte loop into exec_control_B), and a CB write alone never
 * touches the live baud generator: only comm_lin_clear() latches
 * SPBRG from CB[22..23], reachable via the warm reset (COMM_INIT_MODE)
 * or COMM_CLEAR. Writing only the baud bytes from a stale read-back
 * therefore appeared to be "silently rejected" on the bench, the block
 * was stored but never latched. Re-seeding the full default CB on
 * every set_bitrate matches what the Java demo does via
 * Configure_PICKit_Serial + Change_LIN_BAUD_Rate.
 */
static const u8 mcppks_default_cb[24] = {
	[0]  = 0xC0,	/* flush flags: bit7 flush_on_time, bit6 flush_on_count */
	/* Flush parameters. The vendor GUI programs 10 / 24 at connect
	 * (LINFXMLController.initializeLINAnalyzer), which is a ~10 ms
	 * flush ceiling. We flush far more eagerly, because once a frame
	 * is closed on its known length the CBUF2 flush becomes the
	 * binding term in receive latency, and the vendor values leave a
	 * frame's tail waiting up to a full flush interval.
	 *
	 *   CB[3] = 2   flush byte count, exceeded by the first LIN byte
	 *               of a frame (a data byte costs 5 CBUF2 bytes with
	 *               event timestamps on), so a flush is requested
	 *               almost continuously while a frame is arriving.
	 *   CB[4] = 3   flush interval in Timer0 overflows. The tick is
	 *               409.6 us (FOSC 20 MHz, T0CON prescale 1:8, 8 bit
	 *               rollover: 200 ns * 8 * 256), so 3 ticks is
	 *               1.23 ms, sized as two LIN byte times at the
	 *               default rate (2 * 10 bits / 19200 = 1.04 ms =
	 *               2.54 ticks).
	 *
	 * There is no point going below about a millisecond: the IN
	 * endpoint's bInterval is 1, EXEC_DFLUSH_FLAG is a level rather
	 * than a queue, and exec_svc emits at most one report per pass,
	 * so the poll interval is the real floor.
	 *
	 * Flushing this eagerly cannot overload anything. The send is
	 * gated on USB_XMTBUF_READY_FLAG and the flag is only cleared
	 * once a report is actually built, so the device cannot get
	 * ahead of the host, and a host that stops collecting simply
	 * backs the data up in CBUF2, which drops with
	 * COMM_SB_CBUF2_OVF_FLAG rather than wrapping (comm_gen.c's
	 * comm_post_cbuf2). At 19200 with timestamps the fill rate is
	 * ~9.6 bytes/ms against a ~62 bytes/ms drain, so roughly six
	 * times the headroom.
	 *
	 * Never let CB[4] reach 0: DS51647C documents it as "minimum"
	 * but the firmware substitutes 255, which is 104 ms.
	 */
	[3]  = 4,	/* 1 LIN byte */
	[4]  = 1,	/* 0.409 ms */
	[8]  = 0x0A,
	[9]  = 0x33,
	[10] = 0x20,
	/* CB[16] holds firmware feature flags. Base value from
	 * m_default_LIN_data is 0xC8; we OR in bit 5 (0x20) unconditionally
	 * to enable slave-publisher matching against entries in CBUF3.
	 * The LIN Analyzer GUI sets the same bit via a read-modify-write of
	 * the live CB before each set_response call (see
	 * LINAdd_LIN_Slave_Profile_To_PKS.execute); baking it into the
	 * pre-built CB lets us skip that round-trip with no observable
	 * downside (with no profiles registered the firmware has nothing
	 * to match against).
	 */
	[16] = 0xE8,
	/* Event enables: bit3 BREAK_RX, bit4 AUTOBAUD, bit7 STAT_ERR.
	 *
	 * Bits 0/1/2, the byte and TX break direction echoes, are off:
	 * nothing consumes them. Ownership comes from the master role and
	 * the response table, and the byte a TX echo carries is a stale
	 * firmware global rather than the byte transmitted.
	 *
	 * Bit 5, the checksum error event, is off because it is
	 * unreachable for us by construction: the firmware posts it only
	 * from its SUBSCRIBER path, for a matched profile entry whose
	 * PUBLISH flag is clear, and every entry we upload sets PUBLISH.
	 * It would become meaningful only alongside subscriber entries.
	 *
	 * Bit 6, the ID parity error event, is off because the software
	 * check in mcppks_parse_common supersedes it: same polynomial,
	 * verified against the firmware for all 64 IDs, and it runs for
	 * every frame rather than only while the firmware's slave flag is
	 * set. Enabling it would add CBUF2 traffic to say what we already
	 * know.
	 */
	[17] = 0x98,
	/* Inert in LIN mode, USART control bits inherited from the
	 * vendor's shared default block.
	 */
	[18] = 0x0F,
	[22] = 0xF3,	/* baud register low byte (factory default = 10000 baud) */
	[23] = 0x01,	/* baud register high byte */
	/* All other indices implicitly 0 (zero-initialised). */
};

/* Baud-register encoding: reg = round(5e6 / baud) - 1, BRG16=1 and
 * BRGH=1 at FOSC 20 MHz, confirmed against the firmware source and
 * the guide's baud table. reg must fit in 16 bits, so bitrate must be
 * at least 77 (76 rounds to 65788, wrapping u16 into a silent ~19763
 * baud). In practice LIN tops out at 20000 baud (LIN 2.x spec), we
 * accept the wider range because the firmware never validates or
 * clamps the register value it is given.
 */
static inline u16 mcppks_baud_to_reg(u32 bitrate)
{
	return (u16)(DIV_ROUND_CLOSEST(5000000U, bitrate) - 1);
}

/* Program the firmware's baud register. We build a CMD_WRITE_CB packet
 * carrying a freshly-seeded default CB with the requested baud
 * overlaid in CB[22] / CB[23]. The firmware stores the block without
 * validation and without touching the live baud generator, SPBRG
 * latches from the stored CB at the next warm reset, so this op
 * stages the rate rather than applying it. Netlink only permits
 * bitrate changes while the interface is down and ndo_open always
 * warm resets, so the staged rate is live before any frame moves,
 * and ndo_open verifies the LATCH against the status reply's live
 * BRG readback, the only proof worth taking (a stored block that
 * never latched was exactly F9's defect, so storage is deliberately
 * not verified here, see the body comment). COMM_CLEAR cannot make
 * this op self applying, the
 * firmware dispatches it on the live mode register and every call
 * site here runs after a cold reset with the mode still IDLE, where
 * it clears buffers and latches nothing.
 */
static int mcppks_set_bitrate(struct lin_dev *ld, u32 bitrate)
{
	struct mcppks *p = netdev_priv(ld->dev);
	u8 buf[MCPPKS_PACKET_SIZE] = { 0 };
	u16 reg;

	if (bitrate < 77 || bitrate > 5000000U)
		return -EINVAL;

	reg = mcppks_baud_to_reg(bitrate);

	buf[0] = MCPPKS_CMD_WRITE_CB;
	memcpy(&buf[1], mcppks_default_cb, sizeof(mcppks_default_cb));
	buf[1 + MCPPKS_CB_REG_BAUD_LO] = reg & 0xff;
	buf[1 + MCPPKS_CB_REG_BAUD_HI] = (reg >> 8) & 0xff;
	/* buf[25] = 0 (already zeroed) is the EXEC end of data tag. */

	/* Storage is not verified here: a CB write alone never latches
	 * the baud generator (only a warm reset does), so the honest
	 * verification is the live SPBRG readback in the open sequence's
	 * single status round trip, which proves latching, a strictly
	 * stronger fact than a stored echo. A write staged by a
	 * changelink while the link is down is wiped by open's cold
	 * reset and programmed again from ld->bitrate.
	 */
	return mcppks_submit_cmd(p, buf);
}

static const struct lin_dev_ops mcppks_lin_ops = {
	.master_start		= mcppks_master_start,
	.master_stop		= mcppks_master_stop,
	.schedule_load		= mcppks_schedule_load,
	.schedule_delete	= mcppks_schedule_delete,
	.schedule_activate	= mcppks_schedule_activate,
	.schedule_stop		= mcppks_schedule_stop,
	.header_send		= mcppks_op_header_send,
	.set_response		= mcppks_set_response,
	.clear_response		= mcppks_clear_response,
	.set_bitrate		= mcppks_set_bitrate,
	/* schedule_* are stubs returning -EOPNOTSUPP. The device firmware
	 * has no hardware schedule engine; if we ever wire one up it'll
	 * be entirely software in this driver, the same pattern vlin uses.
	 * The LIN core requires master ops be all-or-none, so the stubs
	 * exist to satisfy registration while header_send carries the
	 * one-shot master TX path today.
	 *
	 * wakeup_send: an earlier revision declared this impossible from
	 * the decompiled DLL, but the DLL is not the firmware. The
	 * XMT_DATA script opcode transmits raw bytes with no break and
	 * no sync (comm_lin.c:412), so a byte chosen from the bit rate
	 * is a spec legal dominant pulse, see mcppks_wake_byte.
	 */
	.wakeup_send		= mcppks_op_wakeup_send,
};

/* --- netdev ops --- */

/* Issue a cold reset. Fire-and-forget — the firmware does not respond
 * to this command. Returns 0 on submission success.
 */
static int mcppks_cold_reset(struct mcppks *p)
{
	u8 buf[MCPPKS_PACKET_SIZE] = { 0 };

	buf[0] = MCPPKS_CMD_CONTROL;
	buf[1] = MCPPKS_SUB_COLD_RESET;
	return mcppks_submit_cmd(p, buf);
}

/* Warm reset (firmware COMM_INIT_MODE): enter the mode named by CB[8]
 * and re-derive all mode state from the stored control block. For LIN
 * this is what latches SPBRG from CB[22..23] and starts bus capture,
 * and it also wipes CBUF3 (the mode init clears the slave profile
 * table), so publishers must be reuploaded afterwards (ndo_open does).
 * The vendor's ConfigurePICKitSerial does cold-reset -> write CB ->
 * warm-reset, the one ordering that works: a cold reset reloads the
 * ROM default CB, discarding any block written earlier. Returns 0 on
 * submission success.
 */
static int mcppks_warm_reset(struct mcppks *p)
{
	u8 buf[MCPPKS_PACKET_SIZE] = { 0 };

	buf[0] = MCPPKS_CMD_CONTROL;
	buf[1] = MCPPKS_SUB_WARM_RESET;
	return mcppks_submit_cmd(p, buf);
}

/* Status request carrying @cookie, echoed at reply byte 1. The 0x0B
 * EXEC opcode stores the operand and the firmware answers with the
 * full status packet. The legacy 0x01 0x02 form answers with id 0,
 * which is why 0 is never a valid cookie. Requests only leave through
 * the barrier, which owns arming and matching.
 */
static int mcppks_status_request(struct mcppks *p, u8 cookie)
{
	u8 buf[MCPPKS_PACKET_SIZE] = { 0 };

	buf[0] = MCPPKS_CMD_SPECIAL_STAT;
	buf[1] = cookie;
	return mcppks_submit_cmd(p, buf);
}

/* Bring the LIN link up: reset the firmware to a known state, then
 * program the user-requested bit rate (or our default if none was
 * set via IFLA_LIN_BITRATE). The carrier transitions to "on" only
 * after both steps submit cleanly; on error we leave it off and
 * surface the failure to userspace.
 */
static int mcppks_ndo_open(struct net_device *dev)
{
	struct mcppks *p = netdev_priv(dev);
	struct lin_dev *ld = lin_get_ml_priv(dev);
	u8 rep[MCPPKS_PACKET_SIZE];
	unsigned long flags;
	unsigned int cap;
	u32 bitrate;
	u16 reg;
	int ret;

	/* Scrub assembler state from the previous session: a partial
	 * frame, its err_mask, and the direction latches must not leak
	 * into this session's first frame. The firmware is quiet after
	 * ndo_stop's cold reset, and if it was not, the @rx.deliver gate
	 * has been discarding anyway, one torn frame self-heals at the
	 * next break.
	 */
	spin_lock_irqsave(&p->rx.lock, flags);
	p->rx.deliver = false;
	memset(&p->rx.assembler, 0, sizeof(p->rx.assembler));
	p->rx.carry_len = 0;
	spin_unlock_irqrestore(&p->rx.lock, flags);
	/* The cold reset below wipes the firmware table, keep the upload
	 * bookkeeping in agreement until the first resync rebuilds both.
	 */
	memset(p->ev_pub, LIN_ID_NONE, sizeof(p->ev_pub));
	memset(p->ev_prev, LIN_ID_NONE, sizeof(p->ev_prev));

	ret = mcppks_cold_reset(p);
	if (ret) {
		netdev_err(dev, "cold reset failed: %d\n", ret);
		return ret;
	}

	/* The firmware processes the reset asynchronously and drops
	 * requests outright mid reset, so nothing can be sent, or even
	 * asked, until this settle passes. The one fixed delay in the
	 * driver: a device that is not listening cannot be queried for
	 * readiness.
	 */
	msleep(MCPPKS_RESET_SETTLE_MS);
	/* The subsystem default applies when no IFLA_LIN_BITRATE was set,
	 * and the device is programmed on EVERY open: its factory baud
	 * (10000) is legal but unusually slow for any production node,
	 * and the vendor stack overrides it the same way on first use.
	 */
	bitrate = ld->bitrate ? ld->bitrate : LIN_BITRATE_DEFAULT;
	ret = mcppks_set_bitrate(ld, bitrate);
	if (ret) {
		netdev_err(dev, "set_bitrate(%u) failed: %d\n", bitrate, ret);
		return ret;
	}
	ld->bitrate = bitrate;

	/* Commit the control block just written. The firmware holds the new
	 * config after the cold-reset + CB write but only starts capturing the
	 * bus once warm-reset — this mirrors the vendor's ConfigurePICKitSerial
	 * (Write_And_Verify_Config_Block with reset) and is what makes RX flow.
	 */
	ret = mcppks_warm_reset(p);
	if (ret) {
		netdev_err(dev, "warm reset failed: %d\n", ret);
		return ret;
	}
	/* Adaptive barrier instead of a fixed settle: the firmware
	 * answers status only once the warm reset has been digested and
	 * capture is live, and the reply arriving at all proves the RX
	 * pipeline works. Carrier stays off on timeout, the device is
	 * not exchanging frames.
	 */
	ret = mcppks_status_barrier(p, rep);
	if (ret) {
		netdev_err(dev, "no status reply after warm reset: %d\n", ret);
		/* The warm reset already started capture and __dev_open does
		 * not call ndo_stop on an ndo_open failure, so quiesce the
		 * firmware ourselves. Best effort, the @rx.deliver gate in
		 * emit_frame keeps sockets clean even if this submit fails.
		 */
		(void)mcppks_cold_reset(p);
		return ret;
	}
	/* The reply proves the round trip, these prove the session: the
	 * live mode register says the device really entered LIN mode,
	 * and the live baud generator readback says the warm reset
	 * latched the staged rate. Both are refreshed by the firmware's
	 * own service pass, not echoes of our request.
	 */
	reg = mcppks_baud_to_reg(bitrate);
	if (rep[MCPPKS_ST_SB(6)] != MCPPKS_COMM_MODE_LIN ||
	    rep[MCPPKS_ST_SB(18)] != (reg & 0xff) ||
	    rep[MCPPKS_ST_SB(19)] != (reg >> 8)) {
		netdev_err(dev,
			   "firmware failed to enter LIN mode at the staged rate (mode 0x%02x, brg %02x%02x, expected 0x%02x, %04x)\n",
			   rep[MCPPKS_ST_SB(6)], rep[MCPPKS_ST_SB(19)],
			   rep[MCPPKS_ST_SB(18)], MCPPKS_COMM_MODE_LIN, reg);
		(void)mcppks_cold_reset(p);
		return -EIO;
	}
	/* Same reply, third verification: the resets re-initialised
	 * CBUF3 and publishers reupload only after open, so used must
	 * be 0 and used + unused is the true capacity. Latch the
	 * admission budget from it, clamped to what one report can
	 * upload, keeping the empirical fallback when the reading is
	 * implausible (a budget that cannot hold one full size
	 * publisher entry plus the terminator is a misread, and the
	 * comparison is arranged so a zero capacity cannot underflow).
	 */
	cap = rep[MCPPKS_ST_CBUF3_USED] + rep[MCPPKS_ST_CBUF3_UNUSED];
	if (rep[MCPPKS_ST_CBUF3_USED] == 0 &&
	    cap >= 1 + MCPPKS_SLAVE_ENTRY_OVERHEAD + LIN_MAX_DLEN +
		   MCPPKS_SLAVE_LIST_OVERHEAD)
		p->cbuf3_budget = min_t(unsigned int, cap - 1,
					MCPPKS_PROF_PAYLOAD_MAX);
	netdev_dbg(dev,
		   "firmware v%u.%u, cbuf3 %u bytes, budget %u, IN polling every %d frames\n",
		   rep[MCPPKS_ST_FW_MAJOR], rep[MCPPKS_ST_FW_MINOR],
		   cap, p->cbuf3_budget, p->ep_in_interval);

	/* Session boundary. Everything parsed up to here belonged to the
	 * previous session or to the reset sequence, and the resets have
	 * flushed the device's event buffer, so start the session from a
	 * clean assembler and open the delivery gate.
	 */
	spin_lock_irqsave(&p->rx.lock, flags);
	memset(&p->rx.assembler, 0, sizeof(p->rx.assembler));
	p->rx.carry_len = 0;
	p->rx.deliver = true;
	p->sleep.state = LIN_BUS_AWAKE;
	p->sleep.wake_pending = false;
	p->sleep.echo_pending = false;
	spin_unlock_irqrestore(&p->rx.lock, flags);

	mod_delayed_work(system_wq, &p->sleep.idle_work,
			 msecs_to_jiffies(LIN_BUS_IDLE_SLEEP_MS));
	netif_carrier_on(dev);
	netif_start_queue(dev);
	return 0;
}

/* Tear the link down: cold reset so the firmware stops sourcing TX
 * activity and drops any in-flight slave-profile / schedule state.
 * Errors are not propagated, the link is going down regardless, but a
 * transient TX slot shortage is retried: the teardown drain that just
 * ran can have every general TX URB in flight, and completions free slots
 * within an endpoint interval.
 */
static int mcppks_ndo_stop(struct net_device *dev)
{
	struct mcppks *p = netdev_priv(dev);
	unsigned long flags;
	int attempts = 3;
	int ret;

	netif_stop_queue(dev);
	netif_carrier_off(dev);

	/* Close the session first so nothing else reaches sockets, then
	 * stop the frame timeout before the URBs go. Safe to wait here, the
	 * callback only takes @rx.lock and this path holds nothing.
	 */
	spin_lock_irqsave(&p->rx.lock, flags);
	p->rx.deliver = false;
	p->sleep.wake_pending = false;
	p->sleep.echo_pending = false;
	spin_unlock_irqrestore(&p->rx.lock, flags);
	timer_delete_sync(&p->rx.timeout);
	cancel_delayed_work_sync(&p->sleep.idle_work);
	cancel_delayed_work_sync(&p->sleep.wake_work);

	for (;;) {
		ret = mcppks_cold_reset(p);
		if (ret != -ENOMEM || !--attempts)
			break;
		usleep_range(5000, 10000);
	}
	if (ret)
		netdev_warn(dev,
			    "cold reset on stop failed (%d), firmware may keep sourcing bus activity until reopen\n",
			    ret);
	return 0;
}

static netdev_tx_t mcppks_ndo_start_xmit(struct sk_buff *skb,
					 struct net_device *dev)
{
	/* TX is gated behind the LIN core via lin_dev_ops.header_send;
	 * raw skbs arriving on the qdisc path are unexpected.
	 */
	kfree_skb(skb);
	dev->stats.tx_dropped++;
	return NETDEV_TX_OK;
}

static const struct net_device_ops mcppks_netdev_ops = {
	.ndo_open	= mcppks_ndo_open,
	.ndo_stop	= mcppks_ndo_stop,
	.ndo_start_xmit	= mcppks_ndo_start_xmit,
};

/* --- URB allocation / teardown --- */

static void mcppks_free_urb_ctx(struct mcppks *p,
				struct mcppks_urb_buf *ctx)
{
	if (!ctx->urb)
		return;

	if (ctx->buf)
		usb_free_coherent(p->udev, MCPPKS_PACKET_SIZE, ctx->buf,
				  ctx->urb->transfer_dma);
	usb_free_urb(ctx->urb);
	ctx->buf = NULL;
	ctx->urb = NULL;
}

static void mcppks_free_urbs(struct mcppks *p)
{
	int i;

	/* Poison the whole TX set before freeing any member so a still
	 * running RX completion (a retire submits TX from that context)
	 * cannot start a new transfer into a context being freed.
	 */
	for (i = 0; i < MCPPKS_TX_BUF_CNT; i++)
		usb_poison_urb(p->tx.buf[i].urb);

	/* RX callbacks only resubmit their own URB, but poisoning them also
	 * prevents a final event-readback callback from starting new TX while
	 * the contexts above are being released.
	 */
	for (i = 0; i < MCPPKS_RX_BUF_CNT; i++)
		usb_poison_urb(p->rx.buf[i].urb);

	for (i = 0; i < MCPPKS_RX_BUF_CNT; i++)
		mcppks_free_urb_ctx(p, &p->rx.buf[i]);
	for (i = 0; i < MCPPKS_TX_BUF_CNT; i++)
		mcppks_free_urb_ctx(p, &p->tx.buf[i]);
	kfree(p->tx.sync_cmd_buf);
	p->tx.sync_cmd_buf = NULL;
}

static int mcppks_alloc_urb_ctx(struct mcppks *p,
				struct mcppks_urb_buf *ctx)
{
	ctx->urb = usb_alloc_urb(0, GFP_KERNEL);
	if (!ctx->urb)
		return -ENOMEM;

	ctx->buf = usb_alloc_coherent(p->udev, MCPPKS_PACKET_SIZE,
				      GFP_KERNEL, &ctx->urb->transfer_dma);
	if (!ctx->buf)
		return -ENOMEM;

	ctx->urb->transfer_flags |= URB_NO_TRANSFER_DMA_MAP;
	return 0;
}

static int mcppks_alloc_urbs(struct mcppks *p)
{
	int i;
	int ret;

	for (i = 0; i < MCPPKS_RX_BUF_CNT; i++) {
		ret = mcppks_alloc_urb_ctx(p, &p->rx.buf[i]);
		if (ret)
			return ret;

		usb_fill_int_urb(p->rx.buf[i].urb, p->udev,
				 usb_rcvintpipe(p->udev, p->ep_in & 0x0f),
				 p->rx.buf[i].buf, MCPPKS_PACKET_SIZE,
				 mcppks_rx_complete, p,
				 p->ep_in_interval);
	}

	for (i = 0; i < MCPPKS_TX_BUF_CNT; i++) {
		ret = mcppks_alloc_urb_ctx(p, &p->tx.buf[i]);
		if (ret)
			return ret;
	}
	p->tx.sync_cmd_buf = kmalloc(MCPPKS_PACKET_SIZE, GFP_KERNEL);
	if (!p->tx.sync_cmd_buf)
		return -ENOMEM;

	p->tx.free_mask = (1UL << MCPPKS_TX_BUF_CNT) - 1;
	return 0;
}

static int mcppks_submit_rx(struct mcppks *p)
{
	int i, ret;

	for (i = 0; i < MCPPKS_RX_BUF_CNT; i++) {
		ret = usb_submit_urb(p->rx.buf[i].urb, GFP_KERNEL);
		if (ret)
			return ret;
	}
	return 0;
}

/* --- USB probe / disconnect --- */

static int mcppks_match_endpoints(struct usb_interface *intf, struct mcppks *p)
{
	struct usb_host_interface *alt = intf->cur_altsetting;
	int i;

	for (i = 0; i < alt->desc.bNumEndpoints; i++) {
		struct usb_endpoint_descriptor *ep = &alt->endpoint[i].desc;

		if (!usb_endpoint_is_int_in(ep) && !usb_endpoint_is_int_out(ep))
			continue;
		if (usb_endpoint_maxp(ep) < MCPPKS_PACKET_SIZE)

			continue;

		if (usb_endpoint_dir_in(ep) && !p->ep_in) {
			p->ep_in = ep->bEndpointAddress;
			p->ep_in_interval = ep->bInterval;
		} else if (usb_endpoint_dir_out(ep) && !p->ep_out) {
			p->ep_out = ep->bEndpointAddress;
			p->ep_out_interval = ep->bInterval;
		}
	}

	if (!p->ep_in || !p->ep_out)
		return -ENODEV;
	return 0;
}

static int mcppks_probe(struct usb_interface *intf,
			const struct usb_device_id *id)
{
	struct usb_device *udev = interface_to_usbdev(intf);
	struct net_device *netdev;
	struct mcppks *p;
	int ret;

	netdev = alloc_lindev(sizeof(*p), &mcppks_lin_ops);
	if (!netdev)
		return -ENOMEM;

	p = netdev_priv(netdev);
	p->udev = usb_get_dev(udev);
	p->intf = intf;
	p->netdev = netdev;
	spin_lock_init(&p->tx.lock);
	spin_lock_init(&p->sched_lock);
	spin_lock_init(&p->resp_lock);
	atomic_set(&p->stopping, 0);

	lin_scheduler_init(&p->scheduler);
	atomic_set(&p->cr_request, 0);
	atomic_set(&p->resync_busy, 0);
	spin_lock_init(&p->rx.lock);
	spin_lock_init(&p->status.rx_lock);
	timer_setup(&p->rx.timeout, mcppks_rx_timeout_fn, 0);
	p->cbuf3_budget = MCPPKS_CBUF3_BUDGET;
	init_completion(&p->status.done);
	mutex_init(&p->status.lock);
	INIT_DELAYED_WORK(&p->engine, mcppks_engine_work);
	INIT_DELAYED_WORK(&p->sleep.idle_work, mcppks_sleep_work_fn);
	INIT_DELAYED_WORK(&p->sleep.wake_work, mcppks_wake_work_fn);
	memset(p->ev_pub, LIN_ID_NONE, sizeof(p->ev_pub));
	memset(p->ev_prev, LIN_ID_NONE, sizeof(p->ev_prev));

	ret = mcppks_match_endpoints(intf, p);
	if (ret) {
		dev_err(&intf->dev, "no usable interrupt endpoints\n");
		goto err_put_dev;
	}

	netdev->netdev_ops = &mcppks_netdev_ops;
	SET_NETDEV_DEV(netdev, &intf->dev);

	/* The software schedule engine runs unconditional, diagnostic,
	 * sporadic and event-triggered slots; event collisions are
	 * detected from the wire (corrupt trigger answer) and resolved
	 * by diverting to the slot's collision-resolving schedule.
	 * WAKEUP: pulses via the raw byte script opcode, wake on any
	 * observed bus activity (the firmware never stops capturing),
	 * see the bus sleep state block.
	 */
	lin_get_ml_priv(netdev)->caps = LIN_CAP_PUB_SLAVE | LIN_CAP_WAKEUP;

	/* Seed an initial bit rate so the rtnetlink view is meaningful
	 * before the first set_bitrate call. ndo_open replaces this
	 * with whatever IFLA_LIN_BITRATE the user requested (or this
	 * default if none was set).
	 */
	lin_get_ml_priv(netdev)->bitrate = LIN_BITRATE_DEFAULT;

	ret = mcppks_alloc_urbs(p);
	if (ret) {
		dev_err(&intf->dev, "URB allocation failed: %d\n", ret);
		goto err_free_urbs;
	}

	usb_set_intfdata(intf, p);

	ret = lin_register_netdev(netdev);
	if (ret) {
		dev_err(&intf->dev, "lin_register_netdev: %d\n", ret);
		goto err_free_urbs;
	}

	ret = mcppks_submit_rx(p);
	if (ret) {
		dev_err(&intf->dev, "RX URB submit failed: %d\n", ret);
		goto err_unregister;
	}

	dev_info(&intf->dev, "%s attached as %s\n",
		 udev->product ?: "Microchip PICkit Serial family LIN analyzer",
		 netdev_name(netdev));
	return 0;

err_unregister:
	lin_unregister_netdev(netdev);
err_free_urbs:
	mcppks_free_urbs(p);
	usb_set_intfdata(intf, NULL);
err_put_dev:
	usb_put_dev(p->udev);
	free_lindev(netdev);
	return ret;
}

static void mcppks_disconnect(struct usb_interface *intf)
{
	struct mcppks *p = usb_get_intfdata(intf);

	if (!p)
		return;

	atomic_set(&p->stopping, 1);
	lin_unregister_netdev(p->netdev);
	timer_delete_sync(&p->rx.timeout);
	cancel_delayed_work_sync(&p->sleep.idle_work);
	cancel_delayed_work_sync(&p->sleep.wake_work);

	/* Engine must be stopped before tearing down URBs: the engine's
	 * header_send path submits TX URBs.
	 */
	mcppks_engine_halt(p);
	lin_scheduler_destroy(&p->scheduler);

	mcppks_free_urbs(p);
	usb_set_intfdata(intf, NULL);
	usb_put_dev(p->udev);
	free_lindev(p->netdev);
}

 /* We only include the APGDT001 here. The PICkit Serial Analyzer is a
  * multiprotocol device. We do provide no HID quirk for PICkit so that
  * it can be used with vendor software for other protocols.
  */
static const struct usb_device_id mcppks_table[] = {
	{ USB_DEVICE(MCPPKS_VENDOR_ID, MCPPKS_APGDT001_ID) },
	{ }
};
MODULE_DEVICE_TABLE(usb, mcppks_table);

static struct usb_driver mcppks_driver = {
	.name		= DRV_NAME,
	.probe		= mcppks_probe,
	.disconnect	= mcppks_disconnect,
	.id_table	= mcppks_table,
};

module_usb_driver(mcppks_driver);

MODULE_DESCRIPTION("LIN over the Microchip PICkit Serial analyzer family");
MODULE_AUTHOR("Kyle Bader <kyle.bader94@gmail.com>");
MODULE_LICENSE("GPL");
