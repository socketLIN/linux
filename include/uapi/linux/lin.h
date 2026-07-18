/* SPDX-License-Identifier: ((GPL-2.0-only WITH Linux-syscall-note) OR BSD-3-Clause) */
/*
 * linux/lin.h
 *
 * Definitions for LIN network layer (socket addr / LIN frame / LIN filter)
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
 * 3. Neither the name of Volkswagen nor the names of its contributors
 *    may be used to endorse or promote products derived from this software
 *    without specific prior written permission.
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

#ifndef _UAPI_LINUX_LIN_H
#define _UAPI_LINUX_LIN_H

#include <linux/types.h>
#include <linux/socket.h>
#include <linux/stddef.h>	/* for offsetof */

/* Local Interconnect Network (LIN) kernel definitions */

#define LIN_MAX_DLEN		8	/* max LIN payload bytes (ISO 17987-3) */
#define LIN_ID_MASK		0x3FU	/* valid bits in a 6-bit frame ID */
#define LIN_BITRATE_DEFAULT	19200	/* LIN 1.x classic default bitrate */

/* Nominal wire bits of one frame, break through checksum: 34 header
 * bits (break, sync, PID) plus 10 per byte for the response's @dlc
 * data bytes and its checksum. The LIN 2.x frame time budget
 * (T_Frame_Maximum) is 1.4 times this.
 */
#define LIN_FRAME_BITS(dlc)	(34 + 10 * ((dlc) + 1))
#define LIN_BITRATE_MIN		1000	/* LIN spec minimum bitrate */
#define LIN_BITRATE_MAX		20000	/* LIN spec maximum bitrate */

/* Bus schedule limits; the schedule structures live in linux/lin/bus.h. */
#define LIN_SCHEDULES_MAX		16	 /* max schedules per interface */
#define LIN_SCHEDULE_SLOTS_MAX		256	 /* max slots per schedule */
#define LIN_SCHEDULE_SLOT_MAX_US	1000000U /* max frame slot duration */

/* Reserved LIN frame IDs */
#define LIN_ID_DIAG_MASTER_REQ	0x3CU	/* diagnostic master request */
#define LIN_ID_DIAG_SLAVE_RESP	0x3DU	/* diagnostic slave response */
#define LIN_ID_RESERVED_FIRST	0x3EU	/* first reserved ID (>= this rejected) */
#define LIN_ID_NONE		0xFFU	/* no associated ID (error / bus-event frames) */

/* Flag bits in lin_frame.flags, lin_filter.flags, flags_mask */
#define LIN_F_ERR		0x01	/* error frame; err_mask carries the class(es) */
#define LIN_F_CHK_ENH		0x02	/* enhanced checksum used (else classic) */
#define LIN_F_WAKEUP		0x04	/* bus wakeup signal */
#define LIN_F_EVENT_COLLISION	0x08	/* event-triggered slot collision */
#define LIN_F_SLEEP		0x10	/* bus entered sleep (go-to-sleep command) */
#define LIN_F_WAKEUP_FAILED	0x20	/* local wakeup sequence gave up */
#define LIN_F_SLEEP_TIMEOUT	0x40	/* bus entered sleep (inactivity timeout) */

/**
 * struct lin_frame - a LIN frame exchanged over PF_LIN sockets
 * @lin_id:   6-bit frame ID, or LIN_ID_NONE on an error frame
 * @flags:    LIN_F_* flag bits
 * @len:      payload length (0..LIN_MAX_DLEN data)
 * @__pad:    reserved, must be zero
 * @err_mask: LIN_ERR_* classes on error frames, else zero
 * @data:     payload, or class-specific context on error frames
 * @__res:    reserved, must be zero
 *
 * See "LIN frames" in Documentation/networking/lin.rst.
 */
struct lin_frame {
	__u8	lin_id;
	__u8	flags;
	__u8	len;
	__u8	__pad;
	__u32	err_mask;
	__u8	data[LIN_MAX_DLEN];
	__u8	__res[8];
};

#define LIN_MTU		(sizeof(struct lin_frame))

/* particular protocols of the protocol family PF_LIN */
#define LIN_RAW		1	/* RAW sockets */
#define LIN_NPROTO	2

#define SOL_LIN_RAW			288

/**
 * struct sockaddr_lin - the sockaddr structure for LIN sockets
 * @lin_family:  address family number AF_LIN
 * @lin_ifindex: LIN interface index, or zero to bind across all LIN interfaces
 * @lin_addr:    protocol specific address information (reserved)
 */
struct sockaddr_lin {
	__kernel_sa_family_t lin_family;
	int		lin_ifindex;
	union {
		__u8 __reserved[16];	/* reserved for future LIN protocols */
	} lin_addr;
};

/* Filter flag in lin_filter.flags */
#define LIN_FILT_INV	0x80	/* invert the filter match */

/**
 * struct lin_filter - a data-frame filter for LIN_RAW_FILTER
 * @lin_id:     6-bit frame ID bits of interest (0..LIN_ID_MASK)
 * @id_mask:    mask over @lin_id (LIN_ID_MASK = exact ID, 0 = any ID)
 * @flags:      LIN_F_* bits of interest
 * @flags_mask: mask over the LIN_F_* bits of @flags (LIN_FILT_INV unaffected)
 * @__res:      reserved, must be zero
 *
 * Matches when both hold, then inverted if LIN_FILT_INV is set in @flags::
 *
 *   (received_lin_id & id_mask) == (lin_id & id_mask)
 *   (received_flags  & flags_mask) == (flags  & flags_mask)
 *
 * Data frames only, error frames subscribe separately via LIN_RAW_ERR_FILTER.
 * See "Receiving frames" in Documentation/networking/lin.rst.
 */
struct lin_filter {
	__u8	lin_id;
	__u8	id_mask;
	__u8	flags;
	__u8	flags_mask;
	__u8	__res[4];
};

#endif /* !_UAPI_LINUX_LIN_H */
