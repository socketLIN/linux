/* SPDX-License-Identifier: ((GPL-2.0-only WITH Linux-syscall-note) OR BSD-3-Clause) */
/*
 * linux/lin/raw.h
 *
 * Definitions for raw LIN sockets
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

#ifndef _UAPI_LIN_RAW_H
#define _UAPI_LIN_RAW_H

#include <linux/lin.h>
#include <linux/lin/bus.h>

#define LIN_RAW_FILTER_MAX	64 /* maximum number of lin_filters */

enum {
	SCM_LIN_RAW_ERRQUEUE = 1,
};

/* for socket options affecting the socket (not the global system) */

enum {
	LIN_RAW_FILTER = 1,		/* set 0 .. n lin_filter(s)	     */
	LIN_RAW_ERR_FILTER,		/* set filter for error frames	     */
	LIN_RAW_WAKEUP_FILTER,		/* subscribe to wakeup events (bool) */
	LIN_RAW_SLEEP_FILTER,		/* subscribe to sleep events (bool)  */
	LIN_RAW_LOOPBACK,		/* local loopback (default:on) 	     */
	LIN_RAW_RECV_OWN_MSGS,		/* receive my own msgs (default:off) */
	LIN_RAW_JOIN_FILTERS,		/* AND-combine filters (default:off) */
	LIN_RAW_MASTER,			/* claim(1)/release(0) master role   */
	LIN_RAW_PUBLISH,		/* register/update a publisher entry */
	LIN_RAW_UNPUBLISH,		/* release a publisher entry 	     */
	LIN_RAW_SCHEDULE_LOAD,		/* upload/replace a schedule         */
	LIN_RAW_SCHEDULE_DELETE,	/* remove a schedule by sched_id       */
	LIN_RAW_SCHEDULE_ACTIVATE,	/* switch active schedule            */
	LIN_RAW_SCHEDULE_STOP,		/* stop the active schedule          */
	LIN_RAW_WAKEUP,			/* initiate a bus wakeup sequence    */
	LIN_RAW_SLEEP,			/* send the LIN sleep command frame  */
};

#endif /* !_UAPI_LIN_RAW_H */
