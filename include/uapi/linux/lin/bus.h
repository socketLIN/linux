/* SPDX-License-Identifier: ((GPL-2.0-only WITH Linux-syscall-note) OR BSD-3-Clause) */
/*
 * linux/lin/bus.h
 *
 * Definitions for LIN bus policy (publisher responses and master schedules)
 *
 * Author: Kyle Bader <kyle.bader94@gmail.com>
 * Copyright (c) 2026 Kyle Bader
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in the
 *    documentation and/or other materials provided with the distribution.
 * 3. Neither the name of the copyright holder nor the names of its
 *    contributors may be used to endorse or promote products derived from
 *    this software without specific prior written permission.
 *
 * Alternatively, provided that this notice is retained in full, this
 * software may be distributed under the terms of the GNU General
 * Public License ("GPL") version 2, in which case the provisions of the
 * GPL apply INSTEAD OF those given above.
 *
 * The provided data structures and external interfaces from this code
 * are not restricted to be used by modules with a GPL compatible license.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR
 * A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT
 * OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL,
 * SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT
 * LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE,
 * DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY
 * THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
 * (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 * OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH
 * DAMAGE.
 */

#ifndef _UAPI_LIN_BUS_H
#define _UAPI_LIN_BUS_H

#include <linux/lin.h>

/**
 * struct lin_publish - argument for LIN_RAW_PUBLISH
 * @lin_id: 6-bit frame ID (0..LIN_ID_MASK). The raw ID, not the  PID
 * @flags:  LIN_F_CHK_ENH selects enhanced checksum, else classic
 * @len:    response payload length (1..LIN_MAX_DLEN)
 * @data:   initial response payload
 * @__res:  reserved, must be zero
 *
 * Registers the socket as the publisher for @lin_id.
 * see: "The master and publisher model" in Documentation/networking/lin.rst.
 */
struct lin_publish {
	__u8	lin_id;
	__u8	flags;
	__u8	len;
	__u8	data[LIN_MAX_DLEN];
	__u8	__res[9];
};

#define LIN_SCHED_TYPE_UNCOND	0x00	/* unconditional frame slot */
#define LIN_SCHED_TYPE_SPORADIC	0x01	/* master's sporadic frame slot */
#define LIN_SCHED_TYPE_EVENT	0x02	/* event triggered frame slot */
#define LIN_SCHED_TYPE_DIAG	0x03	/* diagnostic frame slot (0x3C/0x3D) */

/* Flags for struct lin_schedule_slot.flags. */
#define LIN_SCHED_SLOT_F_CR_EXTRA 0x01	/* cr schedule unassociated frame */

#define LIN_SLOT_MAX_FRAMES	8 /* Maximum frames per schedule slot */

/**
 * struct lin_slot_frame - one frame within a schedule slot
 * @id:    6-bit frame ID
 * @dlc:   expected response length (1..LIN_MAX_DLEN); 0 = unspecified
 * @flags: LIN_F_CHK_ENH selects enhanced checksum, else classic; other bits reserved
 * @__res: reserved, must be zero
 *
 * Schedule frame slot metadata.
 * see "Schedules" in Documentation/networking/lin.rst.
 */
struct lin_slot_frame {
	__u8	id;
	__u8	dlc;
	__u8	flags;
	__u8	__res[3];
};

/**
 * struct lin_schedule_slot - one slot in a master schedule
 * @type:        LIN_SCHED_TYPE_*
 * @flags:       LIN_SCHED_SLOT_F_CR_EXTRA, else zero
 * @frame_count: number of valid @frames (1..LIN_SLOT_MAX_FRAMES)
 * @cr_sched_id:   TYPE_EVENT only: collision-resolving schedule's sched_id, else zero
 * @slot_us:     slot duration (us). 0 = inherit lin_schedule.default_slot_us
 * @frames:      frames in this slot. Entries past @frame_count must be zero
 *
 * Per-type slot semantics are described under "Schedules" in
 * Documentation/networking/lin.rst.
 */
struct lin_schedule_slot {
	__u8	type;
	__u8	flags;
	__u8	frame_count;
	__u8	cr_sched_id;
	__u32	slot_us;
	struct lin_slot_frame frames[LIN_SLOT_MAX_FRAMES];
};

/**
 * struct lin_schedule - argument for LIN_RAW_SCHEDULE_LOAD
 * @sched_id:          caller assigned sched_id (0..LIN_SCHEDULES_MAX - 1)
 * @flags:           reserved, must be zero
 * @slot_count:      number of @slots (1..LIN_SCHEDULE_SLOTS_MAX)
 * @default_slot_us: default slot duration (us) for slots whose slot_us is zero
 * @__res:           reserved, must be zero
 * @slots:           flexible array of @slot_count slots
 *
 * Uploads or replaces a schedule and/or frame descriptions
 * See: "Schedules" and "Frame descriptions"
 * in Documentation/networking/lin.rst.
 */
struct lin_schedule {
	__u8	sched_id;
	__u8	flags;
	__u16	slot_count;
	__u32	default_slot_us;
	__u8	__res[8];
	struct lin_schedule_slot slots[];
};

#endif /* !_UAPI_LIN_BUS_H */
