.. SPDX-License-Identifier: GPL-2.0

=========================================
PF_LIN - Local Interconnect Network (LIN)
=========================================

Overview
========

LIN (Local Interconnect Network, ISO 17987) is a low-cost, single-master
serial bus widely used in automotive body electronics for subsystems where
CAN is oversized: door and seat modules, window lifts, climate flaps, rain
and light sensors, and similar. One master node drives the bus by sending
frame *headers* according to a *schedule*; slave nodes supply the *response*
that follows a header.

PF_LIN provides socket-based access to LIN interfaces, following the same
model as SocketCAN (PF_CAN): LIN controllers are network interfaces of type
``ARPHRD_LIN``, and applications exchange frames and configure bus policy
through the BSD socket API. Programmers familiar with SocketCAN should find
the API immediately recognisable; the LIN-specific differences are called
out throughout this document and summarised at the end.

The kernel side splits cleanly: the LIN core validates userspace requests,
enforces cross-socket policy (single master, single publisher per ID,
schedule reference integrity), and forwards the resulting state to the bound
driver. The *driver* owns the timing-sensitive work - executing the schedule
and holding the hardware response table - because real LIN controllers
implement that autonomously. See `Network drivers`_ below.

Addressing and sockets
======================

A raw LIN socket is created with::

    int s = socket(PF_LIN, SOCK_RAW, LIN_RAW);

and bound to an interface with ``struct sockaddr_lin``::

    struct sockaddr_lin addr = {
        .lin_family  = AF_LIN,
        .lin_ifindex = if_nametoindex("vlin0"),
    };
    bind(s, (struct sockaddr *)&addr, sizeof(addr));

A ``lin_ifindex`` of 0 binds across every LIN interface in the socket's
network namespace as a passive *observer*: receive filters and error/wakeup
subscriptions apply to all interfaces, but operations that claim a per-bus
resource (master role, publisher ownership, schedules) require a non-zero
ifindex and otherwise return ``-EOPNOTSUPP``.

.. kernel-doc:: include/uapi/linux/lin.h
   :identifiers: sockaddr_lin

LIN frames
==========

Frames are exchanged as ``struct lin_frame``::

    struct lin_frame {
        __u8  lin_id;       /* 6-bit frame ID (no parity) */
        __u8  flags;        /* LIN_F_* */
        __u8  len;          /* payload length */
        __u8  __pad;
        __u32 err_mask;     /* LIN_ERR_* on error frames */
        __u8  data[LIN_MAX_DLEN];
        __u8  __res[8];
    };

The on-wire header/response split is resolved by the kernel and is not
visible here: a received slot is delivered as one ``lin_frame`` regardless of
whether the master or a slave supplied the response. The protected-identifier
parity bits and the checksum byte are likewise handled below the socket -
the protected identifier's parity is computed on transmit and verified on
receive (a bad PID is reported as ``LIN_ERR_PID_PARITY``), and the checksum
is validated, or its failure reported as an error frame, by the driver. A
master validates a polled response against the checksum class its loaded
schedule declares for that ID, so a slave answering with the wrong class is
reported as ``LIN_ERR_CHECKSUM``. An observer of third-party traffic has no
authoritative class, so it accepts either and reports which one validated in
``LIN_F_CHK_ENH`` (see below).

``lin_id`` is the 6-bit ID (``0..LIN_ID_MASK``). ``0x3C``/``0x3D`` are the
diagnostic IDs, ``0x3E``/``0x3F`` are reserved. ``flags`` carries:

``LIN_F_ERR``
    Error frame. ``err_mask`` is an OR of ``LIN_ERR_*`` classes (see
    ``<linux/lin/error.h>``); ``data`` carries optional class context.
``LIN_F_CHK_ENH``
    Enhanced checksum (data + PID) vs. classic (data only). On transmit it
    selects the class; on receive it reports the class that actually
    validated. The kernel does not enforce a checksum class for observed
    (non-mastered) traffic - it has no schedule to know the expected class
    and must stay permissive for sniffing. A slave/observer that wants
    strict per-ID enforcement does it in userspace: compare this flag on
    each received frame against the class its LDF defines for that ID. The
    raw checksum byte itself is not exposed - the kernel validates it; only
    the resulting class is reported.
``LIN_F_WAKEUP``
    Bus wakeup signal (see `Wakeup and sleep`_).
``LIN_F_WAKEUP_FAILED``
    A locally-initiated wakeup cluster completed without the bus waking
    (see `Wakeup and sleep`_).
``LIN_F_SLEEP``
    Bus entered sleep via an explicit go-to-sleep command (see
    `Wakeup and sleep`_).
``LIN_F_SLEEP_TIMEOUT``
    Bus entered sleep via the 4 s inactivity timeout (see
    `Wakeup and sleep`_).
``LIN_F_EVENT_COLLISION``
    Event-triggered slot collision notification (see
    `Event-triggered frames`_).

Receiving frames
================

A newly bound socket receives every non-error data frame on its interface
(a default match-all filter). Subscriptions are configured per socket:

``LIN_RAW_FILTER``
    Install an array of ``struct lin_filter`` (max ``LIN_RAW_FILTER_MAX``).
    A frame matches when ``(lin_id & id_mask) == (filter.lin_id & id_mask)``
    and the ``flags_mask`` bits match; ``LIN_FILT_INV`` inverts a filter.
    Setting ``optlen == 0`` **clears** all data filters - the socket then
    receives no data frames (matching ``CAN_RAW_FILTER``). This is the way a
    master/publisher socket opts out of the default match-all subscription.

``LIN_RAW_ERR_FILTER``
    A ``__u32`` mask of ``LIN_ERR_*`` classes to receive as error frames.
    Default 0 (no error frames).

``LIN_RAW_WAKEUP_FILTER``
    Boolean; subscribe to ``LIN_F_WAKEUP`` and ``LIN_F_WAKEUP_FAILED``
    frames. Wakeup frames route through a dedicated list, disjoint from
    data and error frames.

``LIN_RAW_SLEEP_FILTER``
    Boolean; subscribe to ``LIN_F_SLEEP`` and ``LIN_F_SLEEP_TIMEOUT``
    frames. The power-state counterpart of ``LIN_RAW_WAKEUP_FILTER``,
    routed through its own dedicated list.

``LIN_RAW_JOIN_FILTERS``
    Boolean; AND-combine the filter set (a frame must match every filter)
    instead of the default OR.

``LIN_RAW_LOOPBACK`` / ``LIN_RAW_RECV_OWN_MSGS``
    See `Loopback`_.

.. kernel-doc:: include/uapi/linux/lin.h
   :identifiers: lin_filter

Error frames
============

When a driver detects a problem with a frame it generates an *error
frame*: a frame with ``LIN_F_ERR`` set and ``err_mask`` an OR of the
``LIN_ERR_*`` classes below (``data`` may carry optional class context).
Error frames reach only sockets that subscribe with
``LIN_RAW_ERR_FILTER`` - a ``__u32`` mask selecting the classes of
interest, default 0 (off). ``LIN_ERR_MASK_ALL`` subscribes to every
class.

Most classes name a specific bus-level fault. ``LIN_ERR_BUS`` is the
catch-all for a wire error with no more specific class, and
``LIN_ERR_DEV`` is the one class describing a fault in the local
interface rather than on the wire. The split is diagnostic: a bus error
points at the physical layer (cabling, termination, noise, a node), a
device error at the local adapter or host.

``LIN_ERR_SYNC``
    The frame's sync field was malformed - the break/sync at the head of
    the frame could not be established, so the slot's header failed.
``LIN_ERR_PID_PARITY``
    The protected identifier's parity bits (P0/P1) did not match its
    six-bit frame ID.
``LIN_ERR_CHECKSUM``
    The response's trailing checksum byte matched neither the classic
    (data only) nor the enhanced (data + PID) checksum of the data.
``LIN_ERR_NO_RESPONSE``
    A header was sent but no response arrived within the frame slot - the
    polled ID had no responder. (On an event trigger, silence instead
    reports no error and a member collision reports
    ``LIN_F_EVENT_COLLISION``; see `Event-triggered frames`_.)
``LIN_ERR_DLC``
    The response did not match the shape the frame description declares for
    that ID - the responder either stopped short of the declared length or
    ran past it. ``data`` carries the bytes that did arrive. Nothing is wrong
    on the wire - the remedy is to correct the description (or the LDF it
    came from) or the responder, not the cabling. Only reportable for IDs a
    description covers; an uncovered ID has no declared length to disagree
    with.

    An over-length response is reported only when the driver can attribute
    the surplus bytes to the frame. When it can, the report arrives as
    ``LIN_ERR_DLC | LIN_ERR_CHECKSUM`` - the extra byte landed where the
    checksum was expected and was rejected as one; the length is the fault,
    the checksum mismatch is how it surfaced - or as ``LIN_ERR_DLC`` alone
    if the truncated frame happened to validate. Plain UART transports
    usually cannot make that attribution, and an over-length response there
    surfaces as ``LIN_ERR_CHECKSUM``; hardware that delimits frames
    explicitly can always classify it. Applications that want to
    distinguish corruption from a length violation should test
    ``LIN_ERR_DLC`` first.
``LIN_ERR_TX_READBACK``
    Bytes this node drove onto the bus read back differently than it
    sent - bus contention or a transceiver fault corrupted its own
    transmission, so the frame did not go out cleanly.
``LIN_ERR_BUS``
    A wire-level error with no more specific class: a UART framing error,
    line noise, or a driver's generic bus-fault report.
``LIN_ERR_DEV``
    A fault in the local interface, not the bus: a receiver overrun (the
    host could not drain bytes fast enough), a dropped byte, or an
    adapter-internal error.

The master and publisher model
==============================

LIN is single-master. Exactly one socket per interface may hold the master
role; it is claimed and released with ``LIN_RAW_MASTER``::

    int on = 1;
    setsockopt(s, SOL_LIN_RAW, LIN_RAW_MASTER, &on, sizeof(on));

Slaves (and a master that also sources data) register *publisher* responses.
A publisher supplies the bytes transmitted whenever its frame ID's header is
seen. **Description first**: an ID must be described by a loaded schedule
before it can be published — the publish takes the ID's single responder
slot (one publisher per ID) and attaches data to the description. So a
plain slave first loads a passive one-slot description declaring the frame's
shape, then publishes matching data::

    /* claim: describe 0x10 as a 2-byte classic unconditional frame */
    union lin_sched_buf buf = { .s = {
        .sched_id = 0, .slot_count = 1, .default_slot_us = 20000,
    } };
    buf.s.slots[0] = (struct lin_schedule_slot){
        .type = LIN_SCHED_TYPE_UNCOND, .frame_count = 1,
        .frames = { { .id = 0x10, .dlc = 2 } },
    };
    setsockopt(s, SOL_LIN_RAW, LIN_RAW_SCHEDULE_LOAD, &buf,
               lin_sched_bytes(1));

    /* attach data: take the responder slot */
    struct lin_publish pub = {
        .lin_id = 0x10, .len = 2, .data = { 0x12, 0x34 },
    };
    setsockopt(s, SOL_LIN_RAW, LIN_RAW_PUBLISH, &pub, sizeof(pub));

The contract extends to *event relationships*. A frame that answers an
event-triggered header must be a known associated frame **before** it is
published: load the collision-resolving schedule and the event schedule
that references it first, then publish. Once any associated frame holds a
publisher the relationship is pinned - loading a schedule that would add,
redirect, or drop that relationship, or deleting the establishing
schedule, fails with ``EBUSY`` until the member publishers are released.
This ordering is what lets a driver materialise the relationship into
hardware (a firmware response table, for instance) at publish time and
trust it for the publisher's lifetime, and it guarantees the
member-payload rule (PID in ``data[0]``) is enforced on every event
member's publish.

A publish on an undescribed ID returns ``-ENOENT``; the description must pin
the described shape, and the
publish must match it exactly (``-EINVAL`` otherwise). At most one socket
may publish a given ID on a given interface (``-EBUSY``).

Note: an event-triggered frame's trigger ID is not publisher-owned - no
socket registers a response for it; it is only a poll header. Each responder
in the group publishes its own associated unconditional frame ID, under the
normal one-publisher-per-ID rule (see `Event-triggered frames`_).

``LIN_RAW_UNPUBLISH`` releases an owned ID. While an ID is published, its
description is *pinned*: deleting or reloading the last schedule describing it
returns ``-EBUSY`` (unpublish first). A forced release — socket close,
interface down or unregister — evicts the publisher together with the dying
description (see `Frame descriptions`_).

.. kernel-doc:: include/uapi/linux/lin/bus.h
   :identifiers: lin_publish

.. _sendmsg-upsert:

write()/sendmsg() updates a response, does not transmit a frame
---------------------------------------------------------------

This is the most important deviation from ``CAN_RAW``. On a LIN bus the
*schedule* decides when a frame's header goes out; a publisher only supplies
the response bytes. Accordingly, ``write()``/``sendmsg()`` of a
``struct lin_frame`` does **not** put a frame on the bus. It upserts this
socket's sticky publisher response for ``frame.lin_id`` (identical to
``LIN_RAW_PUBLISH`` with the frame's content, including the description-first
requirement), and the bytes are transmitted later, when the running schedule
reaches that ID::

    /* refresh the response for ID 0x10 at the sensor's sample rate
     * (0x10 described as a 2-byte frame beforehand, as above)
     */
    struct lin_frame f = { .lin_id = 0x10, .len = 2 };
    while (read_sensor(f.data)) write(s, &f, sizeof(f));


Schedules
=========

The master drives the bus by running a *schedule table*: an ordered list of
slots, each firing one header and waiting a per-slot duration (``slot_us``).
An application may pre-load several schedules (identified by caller-assigned
sched_id, ``0..LIN_SCHEDULES_MAX-1``) and switch between them - e.g. a
"normal" schedule and a "diagnostic" schedule.

A slot must be long enough to contain the frame it fires. The core enforces
the LIN 2.1 frame time budget, ``T_Frame_Max = 1.4 * T_Frame_Nominal`` with
``T_Frame_Nominal = (34 + 10 * (dlc + 1))`` bit times at the configured bit
rate: ``SCHEDULE_LOAD`` fails with ``EINVAL`` when a slot's effective
duration (``slot_us``, or ``default_slot_us`` where that is zero) is below
the budget of the largest frame the slot can fire. The load-time check is
complete: the bit rate can only change while the interface is down, and
going down releases the master role, which unloads every driver-loaded
schedule, so a schedule is always activated at the bit rate it was last
loaded under. With no bit rate configured the check is skipped.

A schedule is an array of ``struct lin_schedule_slot``; each slot carries a
``type`` and one or more ``struct lin_slot_frame`` entries in ``frames[]``.
A frame descriptor pairs the 6-bit ``id`` with the LDF-derived metadata the
master needs to drive and validate it:

* ``dlc`` - the expected response length (``1..LIN_MAX_DLEN``). A spec-compliant
  master knows every frame's length from its LDF; when the master *polls* a
  frame it does not itself publish (a slave supplies the response), this is how
  the master learns how many bytes to expect and where the checksum is.
  ``dlc == 0`` leaves the master in a permissive unknown-length mode (it
  collects what arrives and validates the trailing checksum) for sniffer-style
  use. It is ignored for frames this socket publishes - the publisher entry
  carries the real length.
* ``flags`` - ``LIN_F_CHK_ENH`` selects the enhanced checksum (data + PID);
  cleared selects classic (data only). It is ignored for ``LIN_SCHED_TYPE_DIAG``
  frames, which always use the classic checksum per the LIN spec.

Each slot's ``type``:

``LIN_SCHED_TYPE_UNCOND``
    One frame; its header fires every cycle.

``LIN_SCHED_TYPE_SPORADIC``
    One or more frames in priority order (``frames[0]`` highest). The
    master fires the header for the highest-priority frame whose publisher
    response has been *updated* since it was last sent; the slot stays silent
    when no frame has fresh data.

``LIN_SCHED_TYPE_DIAG``
    A diagnostic slot (``0x3C``/``0x3D``).

``LIN_SCHED_TYPE_EVENT``
    An event-triggered frame; see `Event-triggered frames`_.

The schedule sockopts are::

    LIN_RAW_SCHEDULE_LOAD      /* upload/replace a schedule by sched_id */
    LIN_RAW_SCHEDULE_ACTIVATE  /* begin executing a loaded sched_id     */
    LIN_RAW_SCHEDULE_STOP      /* stop the active schedule            */
    LIN_RAW_SCHEDULE_DELETE    /* remove a loaded schedule by sched_id  */

Loading is permitted while a *different* sched_id is active; loading over the
active sched_id returns ``-EBUSY`` (stop it first). ``LIN_RAW_SCHEDULE_ACTIVATE``
with no argument can be read back with ``getsockopt`` to obtain the active
sched_id. Drivers will switch schedules at the end of the current slot,
so ``LIN_RAW_SCHEDULE_ACTIVATE`` will not interrupt the current frame transmission.

The ``LIN_RAW_SCHEDULE_LOAD`` argument is built from these structures:

.. kernel-doc:: include/uapi/linux/lin/bus.h
   :identifiers: lin_schedule lin_schedule_slot lin_slot_frame

Sporadic frames
---------------

A sporadic slot models "send this frame only when its value changed." The
driver keeps a per-frame *dirty* flag, set when the frame's publisher
response is updated (``LIN_RAW_PUBLISH`` or ``write()``) and cleared when the
frame is emitted. On each sporadic slot the highest-priority (lowest index)
dirty frame is sent;
if none is dirty the slot is silent. The ``frames[]`` index order is
the priority description from userspace to the driver. Members need no
registered publishers at load or at activation: an unpublished member is
never dirty, so its slot simply stays silent — the same idle state as a
published-but-unrefreshed member — until a publisher signs on (before or
after activation, e.g. a responder process starting later than the
master) and marks it dirty (see `Frame descriptions`_).

Event-triggered frames
----------------------

An event-triggered frame lets a group of slaves share one trigger header,
saving schedule bandwidth when updates are infrequent. A slave answers only
when its associated unconditional frame has fresh data. Because the response
space is shared, **two or more slaves may answer in the same slot and collide**
That possibility is intrinsic to event-triggered frames, and resolving it is
what the collision-resolving schedule is for.
Note that although all associated members of an event-triggered header answer the
same PID, they are internally identified within the core by a distinct PID.
The associated frames PID is always present in the response's
first data byte to allow the master to identify which member answered.

An event slot therefore carries:

* ``frames[0].id`` - the event-trigger ID, and
* ``cr_sched_id`` - the sched_id of a separate *collision-resolving schedule*: a
  designer-authored schedule that lists (at least) the group's unconditional
  frames so each can be polled individually. It must contain **only**
  unconditional (``LIN_SCHED_TYPE_UNCOND``) slots - the core rejects an
  event slot whose ``cr_sched_id`` names a schedule with any other slot type
  (see below).

  By default every unconditional slot in the collision-resolving schedule is
  one of the trigger's *members*. The schedule may also carry unrelated
  unconditional frames - additional traffic the master keeps polling during
  resolution - by flagging those slots ``LIN_SCHED_SLOT_F_CR_EXTRA``. An
  extra is **not** a member: it is exempt from the members' equal-length /
  same-checksum rule (it may be of any length) and a slave never answers the
  trigger with it. Members shall not also appear directly in the table that
  schedules the event slot.

Participating as a responder
~~~~~~~~~~~~~~~~~~~~~~~~~~~~

A slave joins an event group by loading the relationship as a passive
description - a collision-resolving schedule listing the member it publishes,
and a schedule whose event slot names that ``cr_sched_id`` (the same structures
the master loads, restricted to this slave's own member; see
`Frame descriptions`_) - and registering a publisher for that member. When
the master
polls the trigger, the slave answers with its member's response if that
response is fresh (dirty), and stays silent otherwise. Each member's bytes
must carry its own protected ID in ``data[0]`` (LIN 2.1) so the master can
tell which member answered; the core enforces this when the member is
published (a member whose ``data[0]`` is not its protected ID is rejected
with ``-EINVAL``).

A member's "fresh" flag is cleared only once its response has been
*successfully* transmitted. On a UART driver the slave reads its own
transmission back and compares it: if a collision (or any corruption)
garbled it, the value stays pending and is offered again - on the next
trigger poll, or via the collision-resolving schedule below - until it gets
through. So a colliding member is never lost even if the master switches
schedules before resolution.

How the master interprets the poll
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

The master fires the trigger header every cycle and reads the result off the
wire:

* **one clean response** - delivered as a normal frame on the trigger ID,
  carrying the answering member's bytes (``data[0]`` identifies which member);
* **silence** - no member had fresh data. This is "no event", not an error:
  no ``LIN_ERR_NO_RESPONSE`` is reported (unlike an unanswered unconditional
  poll);
* **a garbled response** - two or more members answered at once. The master
  emits a ``LIN_F_EVENT_COLLISION`` notification (a non-error frame on the
  trigger ID), switches to the collision-resolving schedule, runs it once so
  every member answers in its own unconditional slot, then resumes the
  interrupted schedule.

The event frame's declared ``dlc`` and checksum class are shared by all its
members (a LIN requirement); the master sizes and validates each response
from them. An event trigger and its members must therefore declare a
non-zero ``dlc`` (the permissive ``dlc`` 0 of an ordinary unconditional
frame is rejected for an event slot), and all members must declare the same
length and class as the trigger. This is enforced when the event schedule is
loaded - a trigger with ``dlc`` 0, or whose declared length or class
disagrees with a member, is rejected (``-EINVAL``) - and again when a member
is published (a publisher whose shape violates the description is rejected; see
`Frame descriptions`_). Non-member extras (``LIN_SCHED_SLOT_F_CR_EXTRA``) are
not held to this rule and may be of any length.

Limitations
~~~~~~~~~~~

* A node that masters the bus does not answer its own event poll from a member
  it also publishes - event members are expected to live on slave nodes (the
  master polls; remote slaves respond).

.. _schedule-lifecycle:

Schedule reference ordering
---------------------------

Because an event slot *references* another schedule by sched_id, the two must
be set up and torn down in dependency order. The rules:

* **Setup (load order):** the collision-resolving schedule must be loaded
  before the schedule that references it. Loading a schedule whose event
  slot names an unloaded ``cr_sched_id`` - or one that is not
  unconditional-only - returns ``-EINVAL``. (The unconditional-only rule
  also means a collision-resolving schedule can never contain an event slot,
  so a collision can never nest.)
* **Teardown (delete order):** a collision-resolving schedule cannot be
  deleted while any loaded schedule references it -
  ``LIN_RAW_SCHEDULE_DELETE`` returns ``-EBUSY``. Delete the referencing
  schedule first. (There is no cascade delete: a collision-resolving
  schedule may be shared by several referrers, so each sched_id is managed
  explicitly.)
* A schedule that is currently active cannot be deleted (``-EBUSY``; stop
  it first). A collision-resolving schedule referenced by *any* loaded
  schedule is pinned: it can be neither deleted nor replaced by reloading
  its sched_id (``-EBUSY`` either way), so its unconditional-only property
  cannot change behind a referrer. Drop the referrer first to edit it.

Putting it together, with sched_id 0 a normal schedule, sched_id 1 a
collision-resolving schedule, and sched_id 2 a schedule containing an event
slot that references sched_id 1::

    /* setup: collision-resolving schedule (1) before its referrer (2) */
    load(sched_id=1, <unconditional frames of the event group>);
    load(sched_id=2, <... event slot with cr_sched_id=1 ...>);   /* needs 1 loaded */
    load(sched_id=0, <normal schedule>);

    activate(sched_id=2);     /* run the event schedule */
    ...
    activate(sched_id=0);     /* switch schedules at any time */
    ...

    /* teardown: stop, then delete referrer (2) before its CR schedule (1) */
    stop();                 /* or activate() a different sched_id */
    delete(sched_id=2);       /* delete(1) here would return -EBUSY */
    delete(sched_id=1);
    delete(sched_id=0);

For the common "I am finished" case none of this is required: closing the
socket (or releasing the master role, or bringing the interface down)
releases every schedule the socket loaded, in the right order, automatically.

Frame descriptions
==================

Loading a schedule does more than give the master something to run. The core
derives a per-ID *description* from every loaded schedule's slots - each frame's
expected length (``dlc``), checksum class (``LIN_F_CHK_ENH`` or classic) and
role (unconditional, sporadic member, or event trigger). The description is the
core's view of the cluster's LDF; it validates observed traffic and gates
event responses without a separate per-frame configuration API.

Active and passive loads
------------------------

Holding the master claim at load time is what makes a load *active*:

* The **master** loads the active schedule - the one the driver runs. Its
  slots both drive the bus and contribute to the description.
* **Any other socket** may load a schedule (or just its own portion of one)
  as a *passive description*. A passive load is never run or forwarded to a
  driver; it exists only as the core's description. A slave uses it to declare
  the frames it participates in, so the core knows their length and checksum
  class and - for an event group - which unconditional members answer which
  trigger (see `Event-triggered frames`_).

Both kinds share one per-interface sched_id space and the same
``LIN_RAW_SCHEDULE_LOAD`` / ``LIN_RAW_SCHEDULE_DELETE`` calls. One socket owns
each loaded *sched_id*, but the frame descriptions themselves are unowned,
refcounted shared facts: any socket may add a reference by loading an
agreeing definition — every node on a bus holds the same LDF, so "who
declared it first" carries no meaning — while an inconsistent redefinition
(different length, class, or role) is rejected (``-EINVAL``). A description
lives while any sched_id references it. Closing a socket drops the schedules
it loaded, active and passive alike; a publisher that must survive other
sockets' teardown should therefore back its publish with its *own* agreeing
definition, so the description (and with it the publish) outlives anyone
else's schedules.

Honouring the description
-------------------------

Publishing *requires* the description: the load states the frame's shape;
the publish takes the ID's single responder slot against it. ``LIN_RAW_PUBLISH`` / ``write()`` on an undescribed ID
returns ``-ENOENT``, and returns ``-EINVAL`` if the description does not pin the
shape: if the response length or checksum class
disagrees with it, or if the ID is an event trigger (a trigger is polled,
never published). In turn, a live publisher pins its description: a
``LIN_RAW_SCHEDULE_DELETE`` or reload that would change or drop a published
ID's definition returns ``-EBUSY`` until the ID is unpublished, while forced
releases (socket close, interface down/unregister) evict the publisher along
with the description. Only observation is description-free: a sniffer needs no
schedule at all.

On receive, a slave or observer validates a covered frame *strictly* against
its described checksum class - a class mismatch is a real
``LIN_ERR_CHECKSUM``, not auto-detected - and sizes it from the described
length. Uncovered traffic is collected permissively, with the class
auto-detected.

Setup order
-----------

Both roles follow the same order - **load, then publish, then activate** -
and description-first makes the first step mandatory, not merely natural:

1. load the schedule (master) or passive description (slave);
2. register publisher responses for the frames this socket owns - admitted
   and validated against the description from step 1 (``-ENOENT`` without it);
3. the master activates a schedule; slaves are then ready to answer.

Neither loading nor activation requires the publishers to exist yet:
publishers may sign on at any point, and a slot without one is simply
silent (see `Sporadic frames`_) or unanswered until they do.

Wakeup and sleep
================

Each interface carries a node-local power state, **awake** or **asleep**,
that the driver maintains. The state matters because a dominant pulse on the
bus means two different things depending on it: while asleep it is a *wakeup
signal*; while awake it is the front of a header. Both transitions are
reported to subscribed sockets as no-data events
(``lin_id == LIN_ID_NONE``, ``len == 0``).

Entering sleep. A node sleeps either on an explicit go-to-sleep command or,
per the LIN spec, after **4 s** of bus inactivity:

``LIN_RAW_SLEEP``
    Sends the go-to-sleep command - the master request frame ``0x3C`` with
    payload ``{0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF}`` - and moves
    the bus to sleep. Requires the master role, no active schedule, and
    ``LIN_CAP_WAKEUP`` on the driver (``-EOPNOTSUPP`` without it): a node that
    cannot wake the bus must not command it to sleep, or it could never bring
    the bus back. Does **not** require diagnostic-transport support. Reported
    as ``LIN_F_SLEEP``.

The 4 s inactivity sleep is automatic (no sockopt) and reported as
``LIN_F_SLEEP_TIMEOUT``. It is keyed to frames on the wire: a running
schedule whose slots all stay silent (nothing dirty to send) sleeps the
bus too, and its next emitted frame wakes it (``LIN_F_WAKEUP``). A
schedule with more than 4 s between emitted frames therefore cycles
sleep/wake by design - slot durations are typically 5-50 ms, so this
only occurs on an idle application.
Subscribe to either cause with ``LIN_RAW_SLEEP_FILTER``.

Leaving sleep. Any node may wake the bus (no master role needed, only
``LIN_CAP_WAKEUP`` on the driver):

``LIN_RAW_WAKEUP``
    Asks the driver to wake the bus. The call is **asynchronous**: it returns
    once the cluster has started. One call drives exactly one cluster of
    three wakeup signals (200 ms apart), stopping the instant the bus answers
    a header (success). The cluster does not block reception, so an incoming
    header is seen promptly. If it completes without the bus waking, the
    driver reports ``LIN_F_WAKEUP_FAILED``.

    **Retrying is the caller's job.** The driver never loops clusters on your
    behalf; it only enforces the spec's 1.5 s minimum between them. A call
    made while a cluster is still running, or less than 1.5 s after the
    previous one finished, is rejected with ``-EAGAIN`` rather than silently
    absorbed - so on ``LIN_F_WAKEUP_FAILED``, wait ~1.5 s before asking
    again.

    Requires ``LIN_CAP_WAKEUP`` and a quiescent bus (no active schedule),
    else ``-EOPNOTSUPP`` / ``-EBUSY``.

A received wakeup pulse is reported as ``LIN_F_WAKEUP`` only while the node is
asleep. Subscribe to wakeup success and failure with ``LIN_RAW_WAKEUP_FILTER``.

A software interface (vlin) has no physical layer to signal against, so a
wakeup wakes it immediately; the wakeup cluster and ``LIN_F_WAKEUP_FAILED``
are properties of the real-wire drivers (sllin, sdlin).

Device lifecycle
================

A socket may be bound while the interface is administratively down. While it
is down, the role-agnostic operations (master, publish, unpublish, wakeup,
and ``write()``) return ``-ENETDOWN``. The master-gated operations (schedule
load/delete/activate/stop and sleep) instead return ``-EPERM``: the
master-role check runs before the link-state check, and no socket can hold
the role while down - the going-down drain (below) force-releases the claim
and ``LIN_RAW_MASTER`` itself returns ``-ENETDOWN`` while down, so the role
cannot be re-acquired until the interface is back up. Subscription-only
sockopts (filters, loopback flags) work regardless of link state.

When the interface goes down, the kernel quiesces LIN policy at
``NETDEV_GOING_DOWN`` - before the driver's stop callback - force-releasing
the master claim and publisher entries and stopping/deleting schedules, so a
policy operation never races the driver's ``ndo_stop()``. Filters, the
binding, and the netdev reference survive a down/up cycle (the socket remains
a passive observer), but per-bus policy state is **not** replayed: after the
interface returns, userspace must re-claim the master role, re-register
publishers, and re-load/activate schedules.

The claim scrub is real hardware work: ``close()``, a rebind, and an
explicit master release clear the socket's responses and schedules from
the device before returning, so those calls can block for a short,
driver-dependent time.

Loopback
========

Like SocketCAN, every emission is observable from every socket on the bus.
Because LIN frames are generated by the driver's schedule engine rather than
by a socket ``write()``, the LIN core synthesises a tagged loopback frame at
emission time and feeds it through the normal receive path. The synthesised
frame is owner-tagged so ``LIN_RAW_RECV_OWN_MSGS`` (default off - do not
deliver a socket its own emissions) and ``LIN_RAW_LOOPBACK`` (default on -
make emissions visible to other sockets) behave as in ``CAN_RAW``. Drivers
must not also deliver their own hardware readback/echo; the core synth is the
single source of owner-tagged loopback.

Network drivers
===============

Per-driver user documentation lives in
Documentation/networking/device_drivers/lin/ (device setup, hardware
limits, and device-specific binding instructions).

A LIN driver registers a network interface of type ``ARPHRD_LIN`` and
implements ``struct lin_dev_ops`` - the description through which the core
forwards validated policy (master start/stop, response table updates,
schedule load/activate/stop/delete, the one-shot header used for the sleep
command, and the wakeup pulse). The driver advertises the optional features
it supports via ``LIN_CAP_*`` flags. Hardware drivers allocate with
``alloc_lindev()`` and register with ``lin_register_netdev()`` (mirroring
``alloc_candev()`` / ``register_candev()``).

Capability advertisement (rtnetlink)
------------------------------------

Drivers advertise their supported ``LIN_CAP_*`` set to userspace via
rtnetlink: the per-link uapi header ``<linux/lin/netlink.h>`` defines an
``IFLA_LIN_*`` attribute namespace carried inside ``IFLA_INFO_DATA``.
Today the only attribute is ``IFLA_LIN_CAPS`` - the supported-capability
bitmask. Userspace reads it with ``RTM_GETLINK`` (or ``ip -d link show
<if>``) and gates on it; the PF_LIN selftest suite uses this to skip
cap-gated cases cleanly when a driver does not implement the feature.
Every conforming LIN driver is expected to advertise this attribute.

Hardware drivers going through the standard ``alloc_lindev()`` /
``lin_register_netdev()`` path inherit advertisement automatically: the
LIN core registers a shared ``lin_link_ops`` at module init and
``alloc_lindev()`` assigns it to each new device, the same model
SocketCAN uses with ``can_link_ops``. Drivers that register their own
``rtnl_link_ops`` to support a userspace-creatable link type (vlin's
case, for ``ip link add type vlin``) plug
``lin_link_get_size()`` / ``lin_link_fill_info()`` into their own ops
instead - the rtnl core's per-kind ops take precedence at link-creation
time.

``IFLA_LIN_BITRATE`` carries the cluster bitrate, in bit/s, nested in
``IFLA_LINKINFO``/``IFLA_INFO_DATA`` on an ``RTM_NEWLINK`` request, and
is accepted only while the interface is **down**. iproute2 has no LIN
link-type plugin yet, so the attribute is set over netlink directly (see
``lin_set_bitrate()`` in the selftest harness); once CLI support lands
the workflow is the familiar one::

    ip link set lin0 down
    ip link set lin0 type lin bitrate 19200
    ip link set lin0 up

A LIN cluster's bitrate is a property of its description, not a runtime
knob: every node is configured independently and the protocol has no way
to announce a change, so reprogramming a live interface would not corrupt
one frame, it would corrupt every frame until the entire cluster was
reconfigured. Changing it on a running interface therefore fails with
``EBUSY``, the same rule (and the same reason) as SocketCAN's bit timing.
A driver with no runtime bitrate control at all fails with ``EOPNOTSUPP``.

Controller state, LIN xstats, and other per-link settings are
deliberately deferred - they will land alongside the first real (hardware)
driver that needs them, so the UAPI shape can be designed against a
concrete consumer rather than in the abstract.

Known Limitations
=================

Slave-publisher timing (``LIN_CAP_PUB_SLAVE``)
----------------------------------------------

A LIN slave that publishes a response to a header it observed on the wire
has only a small latency budget to put its first response byte on the
bus. The LIN spec requires the slave to respond within the frame slot.
However, the duration of the frame slot is not fixed by the spec;
it is determined by the cluster designer and can vary by implementation.
According to the LIN spec the maximum frame slot duration is
``T_Frame_Max = 1.4 * T_Frame_Nominal``. The actual slot duration
is typically rounded up from ``1.4 * T_Frame_Nominal`` to the nearest
integer multiple of the timebase tick, with typical timebase ticks of 5 or 10ms.

With a 5ms timebase tick, the worst case scenario is a frame with DLC of 2.
At 19200 baud:

T_Frame_Nominal = bits x bit_time
T_Frame_Nominal = 64 x 52.08us = 3.33ms
T_Frame_Max = 1.4 x 3.33ms = 4.66ms
T_Slot = 5ms (4.66ms rounded up to the nearest 5ms tick)

T_Frame_Allowable_Response_Delay = T_Slot - T_Frame_Nominal
T_Frame_Allowable_Response_Delay = 5ms - 3.33ms = 1.67ms

On UART-based LIN interfaces, the RX FIFO will timeout before triggering
the RX fill level interrupt. Most UARTS have a FIFO RX timeout equal to
4x the character time, which is 2.08ms at 19200 baud. This already exceeds
the LIN spec's maximum response delay for a 2 byte response on a 5ms timebase
tick(1.67ms). Therefore, it is necessary for UART-based LIN drivers to disable
the RX FIFO or set the fill level to 1 byte, so that the RX interrupt is
triggered immediately when the first response byte arrives,
giving the driver the best chance to meet the LIN spec's timing requirements.

Furthermore, CPU constrained devices (single core or heavy workload),
can have considerable scheduling latency(100s to 1000s of ms). Therefore,
the LIN core enforces a policy gate for slave publishers:
the ``LIN_CAP_PUB_SLAVE`` capability bit.

Drivers advertise the ``LIN_CAP_PUB_SLAVE`` flag when their transport
can realistically meet the slave response timing requirements;
the LIN core enforces it by rejecting ``LIN_RAW_PUBLISH`` from sockets that do
not also hold ``LIN_RAW_MASTER`` with ``-EOPNOTSUPP`` on devices without the cap.
i.e., slave responses are NOT allowed without the ``LIN_CAP_PUB_SLAVE`` flag.

The master-with-publish path (a socket that holds ``LIN_RAW_MASTER`` and
also publishes its own slot responses) is always allowed regardless of
this cap - master-side response timing is governed by the master's own
schedule, not by reception of an external header.

What's still supported on devices without ``LIN_CAP_PUB_SLAVE``:

* full master role (drives schedule, fires headers, publishes own slot
  responses; a master that registers no publishers polls-and-logs
  externally sourced responses without needing a distinct role)
* bus observer (no master, no publish, just receive)

UART-based drivers (``sllin``, ``sdlin``) advertise this cap if
they can program the UART for single-byte RX interrupt latency, or FIFO disabled
outright, which together with the ``SCHED_FIFO`` schedule engine gives the
kthread the best chance to react inside the budget. This is queried through the
Universal FIFO Control framework (see
``Documentation/ABI/testing/sysfs-tty`` and the API in
``include/linux/serial_core.h``). UART drivers not yet ported to that
framework return ``-EOPNOTSUPP`` from ``uart_get_fifo_control()``;
sllin treats this as "transport cannot guarantee sub-frame RX latency"
and withholds the cap. To enable ``LIN_CAP_PUB_SLAVE`` on such a UART,
extend its driver to support the FIFO control framework, or see below
for override options.

USB serial bridges (FT232, CH340, PL2303, CP210x, etc.) have
inherent host-to-device latency on the order of 1-2 ms even in
low-latency mode and cannot meet the LIN timing window. They do not advertise
the cap, so they can only be used as master publishers or passive observers,
not as slave publishers.

On-chip LIN devices that sched_id bus timing internally advertise the cap
unconditionally; the timing constraint is satisfied by the device's
firmware, not by host-side interrupt latency.

Operator override
~~~~~~~~~~~~~~~~~

The ``LIN_CAP_PUB_SLAVE`` gate can be overridden on a per-link basis via
the ``IFLA_LIN_FORCE_PUB_SLAVE`` rtnetlink attribute::

    ip link set lin0 type lin force_pub_slave on
    ip -d link show lin0     # reports the override state

When set, the LIN core admits ``LIN_RAW_PUBLISH`` from non-master
sockets regardless of whether the driver advertised the cap. This is
intended for:

* **Use with a permissive master.** If a user determines that the master
  has sufficient slot timing to accommodate their high-latency slave publisher,
  they can enable this override to allow the slave to operate without the cap.
* **Exercising the slave-publisher code path** on host hardware whose
  UART has not yet been ported to the FIFO control framework.
  i.e., older 8250 or 16450 based UARTs that have no FIFO but have not been
  implemented into the FIFO control framework.
* **Custom protocols layered on the LIN PHY** that intentionally
  relax the spec's slot timing.

When the override is on, the slave's response may exceed the LIN spec's
slot-time bound. A strict master will discard the late frame, log a
``LIN_ERR_NO_RESPONSE`` for the missed slot, and possibly increment
its own slave-deadline-miss counter - none of which are observable from
the slave side. **Forcing the cap on against a strict master will
silently produce out-of-spec frames; the resulting behaviour is the
operator's problem.** The LIN core logs each transition at INFO level
so the choice is auditable in dmesg.

Break and sync timing on generic UARTs
--------------------------------------

A LIN frame opens with a break (>= 13 bit-times dominant) followed by
a recessive break delimiter (>= 1 bit-time)

Some UARTs require a minimum recessive period after the break to reliably
resynchronise the bit sampling. On 16550A-class UARTs, the datasheet
claims a minimum break delimiter of 2 bit-times. In practice however,
a longer delimiter is often needed to resync especially after shorter breaks.

For example, to reliably resync bit sampling after break on an
AX99100 at 19200 baud, the following is required:

==========  ==============
break       min. delimiter
==========  ==============
13 bits     4 bit-times
14 bits     4 bit-times
15 bits     2 bit-times
==========  ==============

``sllin`` / ``sdlin`` emit a **15-bit break + 2-bit delimiter** - the most
efficient reliable point, with the delimiter matching the ~2 bit-times of
post-break idle the 16550A datasheet cites. Both are above the LIN spec
minimums (13-bit break, 1-bit delimiter)

These thresholds are hardware-dependent - another UART may need different
values. They live as ``LIN_UART_BREAK_BITS`` and
``LIN_UART_BREAK_DELIMITER_BITS_X10`` in ``drivers/net/lin/dev/uart.c``.

TODO: allow user adjustable break and delimiter timing.

Note that the LIN spec technically allows break and delimiter timing below the
thresholds needed for reliable resync on a generic UART, in which case data
corruption will occur when receiving frames. A user requiring reliable
communication with a master using short breaks and/or delimiters should consider
non-UART-based hardware (i.e. USB or SPI).

Known hardware limitations
--------------------------

The break/delimiter padding above protects a *remote* receiver while this node
is the master. It does nothing for the converse: when a UART node *reads* the
bus -- as a slave/responder or a passive observer -- it must resynchronise on
the break + sync of every header, and that timing is chosen by the bus master,
not by this node. A UART whose receiver needs more recovery than the master
provides mis-samples the sync and drops the frame.

The ASIX **AX99100** (``125b:9100``) is a known example: its receiver needs a
4-bit delimiter behind a 13-bit break, so it cannot reliably receive a
spec-minimum break -- for instance the Microchip LIN Serial Analyzer's fixed
13-bit / ~3-bit-delimiter header. It is therefore reliable **only as a LIN
master**, where it controls its own break timing; it is not reliable as a
slave/responder or as an observer. This is an analog receiver property --
independent of the kernel UART type (confirmed in both 16C950 and 16750
modes), with no receive-side software workaround. The WCH **CH382**
(``1c00:3253``) receives the same break cleanly. See :doc:`lin-devnotes` for
the measured recovery curve, the mechanism, and diagnosis steps.

vlin - the virtual LIN interface
--------------------------------

``vlin`` is the software-only LIN interface, the analogue of ``vcan``. It has
no hardware: the interface is its own bus. A master socket's schedule drives
headers, registered publishers supply responses, and every resulting frame is
looped back to the sockets bound to the interface. The full master schedule
surface (unconditional, sporadic, diagnostic, and event-triggered slots,
including collision resolution), publisher responses, wakeup, and sleep are
all simulated in software; there is no baud-rate (byte) timing, but the
schedule's ``slot_us`` cadence is honoured.

Create an instance with::

    ip link add dev vlin0 type vlin
    ip link set vlin0 up

vlin is the recommended way to develop and test PF_LIN applications without
LIN hardware.

Interface statistics
--------------------

``ip -s link`` reports per-interface counters. Because ``vlin`` *is* the bus
rather than a single node, it counts every frame its schedule engine emits as
both one transmit and one receive - the same convention ``vcan`` uses for a
virtual loopback interface - so ``rx_packets``/``tx_packets`` track total bus
traffic. The count is taken at emission, so a frame the loopback gate drops
(no interested socket) still registers as having been on the wire.
``tx_dropped`` counts frames pushed down the ``ndo_start_xmit`` path (for
example an ``AF_PACKET`` injection), which LIN does not use for emission.

A real LIN node sits on the bus in a single role, and a per-node driver
attributes counters by role:

* **as master** it transmits headers and its own published responses, and
  receives the responses published by slaves;
* **as slave** it transmits only the responses it publishes, and receives the
  headers and other responses on the bus.

``vlin`` cannot make that split because one interface hosts the master and
every slave at once, so the aggregate count is the meaningful one for a
virtual bus.

Differences from SocketCAN
==========================

* ``write()``/``sendmsg()`` updates a sticky publisher response; it does not immediately
  transmit a frame (see :ref:`sendmsg-upsert`). The frame will be transmitted whenever
  a master transmits a header for that ID, according to the running schedule.
* ``struct lin_frame`` exposes ``lin_id``/``flags``/``len`` as separate
  fields rather than packing them, since LIN IDs are 6-bit.
* Cross-socket bus policy is first-class: a single-master claim, one
  publisher per ID, and kernel-managed, reference-tracked schedule tables -
  none of which CAN has.
* Frame emission timing is owned by the driver's schedule engine, not by the
  qdisc/``ndo_start_xmit`` path.
