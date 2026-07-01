.. SPDX-License-Identifier: GPL-2.0

===========================================
PF_LIN Internals: the LIN Driver Interface
===========================================

This document is for authors of LIN interface drivers and developers
working on the LIN core. It covers the contract between the core and
its drivers: the ops vtable, locking, and the shared machinery behind
them. Socket-API documentation lives in
:doc:`lin`; the UART drivers are described in :doc:`lin-uart`;
hardware quirks in :doc:`lin-devnotes`.

The moving parts:

* ``net/lin`` - the protocol core: PF_LIN sockets, per-interface policy
  (master claim, publishers, schedules, frame descriptions), rx
  dispatch.
* ``drivers/net/lin/dev`` - shared driver helpers (lin-dev.ko): skb
  constructors, owner-tagged loopback, rtnetlink glue, and shared UART
  transport helpers.
* the drivers - vlin, sllin, sdlin, mcppks - each registering a
  ``struct lin_dev_ops`` vtable against the core.

Driver Ops
==========

Every driver registers a ``struct lin_dev_ops`` vtable.
``lin_register_netdev()`` requires every op except ``wakeup_send`` and
``set_bitrate``, which are optional.

.. kernel-doc:: include/linux/lin/dev.h
   :identifiers: lin_dev_ops

Optional Driver Capabilities
----------------------------

Two capability flags, advertised by a driver at registration and reported
to userspace via ``IFLA_LIN_CAPS``, declare what a device can do beyond the
mandatory behaviour. A driver omits a flag it cannot honour, and the core
then rejects the user operation that flag gates. These capabilities are
detailed below.

Slave Publishing (LIN_CAP_PUB_SLAVE)
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

Some devices do not meet the strict timing requirements necessary to respond
to a frame header as a slave. A slave must detect the incoming break,
decode the PID, and begin transmitting its response inside the frame's
scheduled slot. Some devices have considerable latency between when the PID
is physically received, and when the PID is available to be processed.
Therefore, they cannot respond as a slave, though they can still participate
as a master or a passive observer (sniffer).
This is largely only a prevalent issue with the UART related drivers, such as
sllin and sdlin. See :doc:`lin-uart` for more details.

A driver advertises ``LIN_CAP_PUB_SLAVE`` only when it can meet the slave
response timing requirements. This is the case with most LIN hardware.
The core then gates slave response publishing on the cap:
``LIN_RAW_PUBLISH`` from a non-master socket returns ``-EOPNOTSUPP``
without the cap.

The ``IFLA_LIN_FORCE_PUB_SLAVE`` rtnetlink attribute overrides the gate for
an operator who knows the hardware meets the response timing requirements.
See :doc:`lin-uart`.

Wakeup and Sleep (LIN_CAP_WAKEUP)
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

Every driver which supports ``LIN_CAP_WAKEUP`` maintains an internal bus power
state, ``AWAKE`` or ``SLEEP`` (``enum lin_bus_state``):

* ``AWAKE`` -> ``SLEEP`` on an explicit sleep command, or after
  ``LIN_BUS_IDLE_SLEEP_MS`` (4s of bus silence per LIN 2.1 - Section 2.6.3).
* ``SLEEP`` -> ``AWAKE`` on a wakeup signal or any bus activity.

The state matters because the wire is ambiguous without it. A dominant
pulse received while asleep is a *wakeup signal*, the same level while
awake is the break field of a header. State transitions are reported to
userspace via the RX path as:

* ``LIN_F_WAKEUP`` - A wakeup pulse or frame header was sent or detected
  and the bus is now awake.
* ``LIN_F_SLEEP`` - A sleep command was received and the bus is now
  asleep.
* ``LIN_F_SLEEP_TIMEOUT`` - Bus activity timed out and the bus is now
  asleep.

To avoid putting the bus into a sleep state a device cannot wake from, the
core gates the go-to-sleep command on this capability: ``LIN_RAW_SLEEP``
returns ``-EOPNOTSUPP`` on an interface that does not advertise
``LIN_CAP_WAKEUP``. A driver need not reject the command itself - omitting the
cap is enough.

Wakeup requests are asynchronous. The ``wakeup_send`` op only queues the
request. Wakeup pulse shape and timeout duration are implementation
specific. The LIN spec (LIN 2.1 - Section 2.6.3) recommends three pulses
per wake command, with pulses 200ms apart and 1.5s between wakeup
patterns. If possible the driver should implement the spec's wake pulse
pattern, however the spec only strictly requires that slaves be able to
detect a single dominant pulse to wake the node. Receiving a frame break
field during sleep should also wake the node (although the frame MAY not
be processed). A wakeup request which does not succeed in waking the bus
is reported as ``LIN_F_WAKEUP_FAILED`` (no header arrived before timeout)
on the RX path.

One ``LIN_RAW_WAKEUP`` drives exactly one cluster; retrying is the caller's
decision, not the driver's. A driver MUST NOT loop clusters on the node's
behalf. It instead enforces the spec's 1.5s minimum between clusters and
returns ``-EAGAIN`` from ``wakeup_send`` for a request that arrives sooner,
including one that arrives while a cluster is still running. Rejecting
rather than silently absorbing the request is deliberate: a caller reacting
to ``LIN_F_WAKEUP_FAILED`` must be able to tell that its retry came too
early instead of watching it vanish.

Sleep requests are synchronous. The ``LIN_RAW_SLEEP`` command is routed
to the driver through the ``header_send`` op, which blocks until the
frame containing the sleep command is transmitted.

Locking and Driver Op Timeouts
------------------------------

All ops run with the owning interface's ``policy_lock`` held. Ops may
sleep, but while one is in flight every other op on the same interface
is serialised behind it. Because the core cannot cancel an op once it
is running, and driver ops are called during socket and interface
teardown after taking ``rtnl_lock``, a slow or blocked op has the potential
to block system-wide network configuration. Therefore drivers MUST give
every op its own timeout, and driver op runtime should be minimized to the
furthest possible extent.

The core fences ops at interface teardown: at ``NETDEV_GOING_DOWN`` -
before ``ndo_stop``, while the driver is still live - it quiesces all bus
policy under ``policy_lock`` and refuses new policy operations until the
interface comes back up. A driver's ``ndo_stop`` therefore never races a
driver op, and no op arrives on a downed interface; drivers need no
locking of their own against op-vs-stop races.

LIN helpers
===========

The checksum byte is the bitwise inverse of the eight bit
one's complement sum (modulo 255 with end around carry) over the
response data bytes. The LIN 2.x *enhanced* form additionally includes
the protected identifier (PID). The *classic* form covers the data
bytes only. Diagnostic frames (0x3C / 0x3D) always use the classic form
per spec LIN 2.1 - Section 2.3.1.5

``lin_classic_checksum()`` / ``lin_enhanced_checksum()`` in
``<linux/lin/dev.h>`` are the single canonical checksum implementations.
Drivers compute the checksum on transmit and validate it on receive
(a mismatch is reported up as ``LIN_F_ERR | LIN_ERR_CHECKSUM``).

``lin_pid()`` maps a 6-bit frame ID to its PID: the ID with parity
bits P0/P1 in bits 6/7, where ``P0 = ID0^ID1^ID2^ID4`` and
``P1 = !(ID1^ID3^ID4^ID5)``. It is the single canonical implementation,
used by the core and every driver. The 6 bit frame ID is obtained by
masking the PID's parity bits with ``LIN_ID_MASK`` (e.g. ``pid & LIN_ID_MASK``).

Loopback and emission tagging
=============================

LIN frames are generated by the driver's scheduler, not directly by a
socket ``sendmsg()``, so ownership of an emission cannot be inferred
from a transmit path. ``lin_loopback_rx()`` is the single source of
correctly owner tagged loopback. The driver reports what it put on the
wire, tagged with ``enum lin_owner_flags`` describing which roles
sourced it:

* ``LIN_OWNER_MASTER``: the master schedule (or a ``header_send`` op)
  fired the header.
* ``LIN_OWNER_PUBLISHER``: a locally sourced response payload formed
  the data portion, a registered publisher's table entry or the
  payload a ``header_send`` op carried. For a ``header_send`` frame
  the core guarantees no publisher is registered on the ID, so the
  publisher tag resolves to no socket and suppression rests on the
  master tag alone, which resolves to the sending socket.

The two are combinable: a frame whose header was master emitted and
whose response came from a local publisher carries both bits, and the
synthesised skb tags both owning sockets so each subscriber's
``LIN_RAW_RECV_OWN_MSGS`` setting is honoured on dispatch.

The loopback path is taken only when the *response* was locally
sourced. A locally fired header answered by a remote publisher is the
bus answering the poll: it is delivered as plain rx via
``lin_rx_frame()``, never suppressed by owner filtering, so the
polling master socket receives the data it asked for. This preserves
the SocketCAN-style "every emission is observable from every socket on
the bus" abstraction.

Two hard rules for drivers:

1. **Never deliver your own transmissions as rx.** Most LIN
   controllers read back the line to validate their own byte stream.
   That echo arrives untagged (no owning sock) and would both
   double deliver and defeat ``LIN_RAW_RECV_OWN_MSGS``. Drop the echo
   and rely on ``lin_loopback_rx()``.
2. **Wakeup pulses are not synthesised through the loopback helper.**
   Wakeup events always flow through the normal rx path with
   the ownership tags left NULL. Every socket always receives
   ``LIN_F_WAKEUP`` and ``LIN_F_WAKEUP_FAILED``, provided it has
   ``LIN_RAW_WAKEUP_FILTER`` set.

Error reporting
===============

Drivers surface bus and device faults as *error frames*: an rx frame with
``LIN_F_ERR`` set and ``err_mask`` an OR of the ``LIN_ERR_*`` classes in
``<linux/lin/error.h>``. Like wakeup events, error frames flow through the
normal rx path with the owner tags left NULL, so the core delivers them to
sockets subscribed via ``LIN_RAW_ERR_FILTER`` (whose mask matches the class),
never gated by ``LIN_RAW_RECV_OWN_MSGS``. The user-facing class descriptions
live in :doc:`lin`.

Two conventions keep the classes meaningful across transports:

**Report by fault domain, not by transport.** ``LIN_ERR_BUS`` is the
catch-all for a wire error with no more specific class (a UART framing error,
line noise, a firmware "bad frame" report); ``LIN_ERR_DEV`` is for a fault in
the local interface rather than on the wire (a receiver overrun, an
adapter-internal error). Map transport-specific conditions onto these -
framing to ``LIN_ERR_BUS``, overrun to ``LIN_ERR_DEV`` - rather than adding
UART-flavoured classes. Reach for the specific wire classes
(``LIN_ERR_SYNC``, ``LIN_ERR_PID_PARITY``, ``LIN_ERR_CHECKSUM``,
``LIN_ERR_NO_RESPONSE``) whenever the fault can be identified precisely.

``LIN_ERR_DLC`` sits outside both domains: nothing is wrong electrically and
nothing is wrong locally - a peer is emitting a shape the cluster's frame
description does not declare, so the remedy is the description or the
responder rather than the hardware. Report it only for an ID a description
covers, since an uncovered ID declares no length to disagree with.

The two directions reach it differently. A **short** response is visible as
soon as the frame's byte budget expires with the response incomplete, and
every driver reports it. An **over-length** response is not directly
visible at all: the surplus byte occupies the checksum slot and fails
validation there, and at the moment of rejection that is indistinguishable
from ordinary corruption. A driver may add ``LIN_ERR_DLC`` to the report
only when it can attribute surplus bytes to the completed frame - bytes
already buffered past the declared end (the shared UART engine's master
poll does this), or hardware that tags frame boundaries (a byte-tagging
analyser). A driver that cannot tell the two apart must report plain
``LIN_ERR_CHECKSUM``: under-report, never guess. In practice this means an
over-length response on a UART transport usually surfaces as a checksum
error - the response tail rarely sits in the buffer at completion - and
that is the accepted trade; classifying it reliably requires holding the
checksum verdict across frames, machinery whose cost outweighs a better
label on what is a commissioning-time configuration fault.

**Attach payload only when it is the evidence.** An error frame MAY carry the
offending bytes in ``data`` (``len`` 1..``LIN_MAX_DLEN``), but a driver does
so only for the three classes where the payload is what went wrong:

* ``LIN_ERR_CHECKSUM`` - the complete, well-framed response whose checksum
  failed; the bytes show userspace what arrived.
* ``LIN_ERR_TX_READBACK`` - the corrupt bytes the driver's own transmission
  read back off the wire.
* ``LIN_ERR_DLC`` - the response bytes that did arrive, so userspace can see
  how far the responder got, or where it should have stopped.

Every other class is delivered data-less (``len == 0``). ``LIN_ERR_SYNC`` and
``LIN_ERR_NO_RESPONSE`` have no bytes to report; ``LIN_ERR_BUS`` and
``LIN_ERR_DEV`` arise from framing, overrun, or adapter faults where the
buffer is partial or byte-boundary corrupt, so attaching it would mislead
more than inform. Keeping the payload rule identical across drivers means the
same fault produces the same frame shape whether the interface is a UART
bridge or a USB analyzer.

rtnetlink wiring
================

lin-dev registers a shared ``rtnl_link_ops`` (``lin_link_ops``) at module
init, and ``alloc_lindev()`` assigns it to every device, so a hardware
driver advertises ``IFLA_LIN_CAPS`` with no link ops of its own. A driver
that needs its own ``rtnl_link_ops`` (only vlin, for
``ip link add type vlin``) reuses lin-dev's fill, policy, and changelink
helpers, so writable attributes (today ``IFLA_LIN_BITRATE``) follow the
same path across every driver.

Capabilities are always advertised this way. Userspace and the selftests
read ``RTM_GETLINK`` rather than feature-probing.

Frame descriptions and bus policy
=================================

The frame description model, the master claim, the per-ID response claim,
and the locking discipline that ties them all together are documented at the
implementation:

.. kernel-doc:: net/lin/bus.c
   :doc: LIN bus state

Interface reference
===================

.. kernel-doc:: include/linux/lin/dev.h
   :internal:
   :no-identifiers: lin_dev_ops

.. kernel-doc:: drivers/net/lin/dev/dev.c
   :export:

.. kernel-doc:: drivers/net/lin/dev/skb.c
   :export:

.. kernel-doc:: include/linux/lin/uart.h
   :internal:

.. kernel-doc:: drivers/net/lin/dev/uart.c
   :export:

.. kernel-doc:: drivers/net/lin/dev/kthread.c
   :export:
