.. SPDX-License-Identifier: GPL-2.0

==========================================
LIN over UART: the sllin and sdlin drivers
==========================================

LIN's wire format was designed to be spoken by an ordinary UART: 8N1
framing at 1000..20000 bps, with only the break pulse falling outside
plain byte traffic. ``sllin`` and ``sdlin`` exploit that: they turn a
kernel UART into a PF_LIN network interface, with the host CPU running
the byte-level wire protocol. No LIN transceiver-specific controller is
required — only a UART (plus, electrically, a LIN transceiver on TX/RX).

The two drivers are the *same bus engine behind two attach paths*. Both
embed the shared lin-dev UART helpers (``drivers/net/lin/dev/uart.c``):
the break/sync/PID/data/checksum state machine, the master schedule
kthread, and the publisher response cache. Feature support and runtime
behaviour are identical; the only difference is how a UART becomes a
LIN interface:

===============  ==============================  ===============================
\                sllin                           sdlin
===============  ==============================  ===============================
Attach           runtime, from userspace         driver-model probe time
Mechanism        TTY ldisc (``N_LIN``, 31)       serdev, matched from firmware
Described by     operator command                Device Tree / ACPI
Interface name   ``sllinN``                      ``sdlinN``
Typical user     lab / retrofit / analyzer use   embedded ECU, production boards
===============  ==============================  ===============================

A given UART port can be claimed either as a TTY (available to sllin) or
as a serdev controller (available to sdlin), never both at once. Choose
sdlin when bring-up timing matters: an ECU that must answer bus headers
within hundreds of milliseconds of power-on cannot wait for userspace to
run ``ldattach``. sllin's userspace attach is the flexible choice
everywhere else — any ``/dev/ttyXX`` can become a LIN interface on
demand and revert when the discipline detaches.

This document covers using the two drivers. For the socket API see
:doc:`lin`; for UART hardware quirks that affect LIN service (break
re-synchronisation, receivers that cannot slave) see :doc:`lin-devnotes`.

sllin: the TTY line discipline
==============================

Attach line discipline 31 (``N_LIN``) to a serial device::

    ldattach 31 /dev/ttyS0

This requires ``CAP_NET_ADMIN`` and creates a ``sllinN`` netdev bound to
the TTY for the lifetime of the attachment (rename it afterwards with
``ip link set lin0 name ...`` if desired). Killing the ``ldattach``
process (or otherwise closing the TTY) detaches the discipline and
unregisters the interface.

The underlying UART driver must implement ``break_ctl`` — it is the only
break-generation path; attach fails with ``EOPNOTSUPP`` on drivers
without it. In practice this is not a constraint: 8250, pl011, imx,
amba and effectively every other in-tree UART driver provide it. (The
out-of-tree sllin's ``break_by_baud`` fallback, which faked the break by
temporarily halving the baud rate, was deliberately not carried over.)

The link's bit rate is seeded from the TTY's termios speed at attach
time (falling back to the LIN classic default of 19200 bps if the TTY
does not advertise one) and can be changed per-link at runtime::

    ip link set lin0 down
    ip link set lin0 type lin bitrate 10417
    ip link set lin0 up

Non-standard rates such as 10417 bps (SAE J2602) are programmed via the
``BOTHER`` termios mechanism and work on any UART with a programmable
divisor.

sdlin: the serdev driver
========================

sdlin binds at probe time against a firmware description of a LIN
transceiver hanging off a UART, so the interface exists as soon as the
driver probes — before userspace, in the same wave as the rest of the
device tree. The binding is ``lin-transceiver`` (see
``Documentation/devicetree/bindings/net/lin/lin-transceiver.yaml``)::

    &uart3 {
        lin {
            compatible = "lin-transceiver";
            current-speed = <19200>;
        };
    };

A board-specific node may chain a vendor compatible through the generic
one — ``compatible = "nxp,tja1021", "lin-transceiver";`` — to document
the actual transceiver part while still matching this driver.

The bit rate is resolved in order: the node's ``current-speed``
property, the UART parent's ``current-speed``, then the 19200 bps
default. As with sllin, it can be changed at runtime via
``ip link set linN type lin bitrate ...``.

Feature set
===========

Both drivers implement the full master role — unconditional, sporadic,
diagnostic and event-triggered schedule slots, including collision
resolution — plus bus wakeup (``LIN_CAP_WAKEUP`` is always advertised),
the sleep command, and passive observation. A socket-level view of all
of these is in :doc:`lin`.

Transmitted breaks are padded to 15 bit-times plus a 2 bit-time
delimiter (against the spec minimum of 13 + 1) so that generic UART
receivers on the far end re-synchronise reliably; see :doc:`lin-devnotes`
for why near-minimum breaks defeat 8250-class receivers.

Slave publishing and LIN_CAP_PUB_SLAVE
--------------------------------------

Answering another master's headers is the one capability that depends
on the underlying UART driver, not just on sllin/sdlin. A LIN slave must
recognise a header and start its response within the frame slot, which
requires the RX path to deliver *every byte as it arrives*. A UART FIFO
configured to interrupt at half-full defeats that: on a 12-byte-maximum
bus the parser would routinely learn about a header one frame too late.

At attach/probe time the driver therefore probes the UART's FIFO
control support and programs an RX trigger of one byte (sllin via the
serial core's FIFO-control hooks, sdlin via
``serdev_device_{get,set}_fifo_control``). Only if that succeeds is
``LIN_CAP_PUB_SLAVE`` advertised. The FIFO-control hooks are a recent
serial-core addition and individual UART drivers must be ported to
them, so absence of the capability on an otherwise working link is
expected, not a bug. USB UARTs are doubly excluded: their drivers have
no FIFO-control path, and USB transfer scheduling adds RX latency that
busts the response window regardless of FIFO settings. In all such
cases the link still works as master, observer and wakeup source — the
publisher role is refused with ``EOPNOTSUPP``.

The probe reflects a real timing property, not a driver whim, but it is
conservative: an operator who knows the hardware meets the window (or
does not care) can override it per-link::

    ip link set lin0 type lin force_pub_slave on
    ip -d link show lin0     # reports the override state

See the "Slave-publisher timing" section of :doc:`lin` for the timing
budget behind the capability.

Note that response latency is only one of the two gates on slave
operation, and the override lifts only that one. A slave must also
*frame the incoming header*, and some UART receivers (notably the
AX99100's) mis-sample the sync byte after a near-spec-minimum break and
never recognise the header at all — no FIFO setting or override helps a
frame that is never seen. Such devices remain supported as master and
observer; see :doc:`lin-devnotes` for the failure mechanism and the
per-role consequences.

Internals
=========

Everything below the attach path lives in the shared lin-dev helper
module and is common to both drivers:

* ``struct lin_uart`` (``include/linux/lin/uart.h``) — the byte-level
  wire protocol: break/sync/PID generation, RX parsing with per-frame
  timeout (hrtimer), checksum computation and validation for both
  classic and enhanced classes.
* ``lin_sched_kthread_fn`` — the master schedule engine, one kthread
  per link (``sllin/<ifname>`` / ``sdlin/<ifname>``). It fires slot
  headers, enforces per-slot budgets, performs sporadic dirty-frame
  selection and event collision resolution, and generates wakeup
  pulse clusters.
* ``struct lin_resp_table`` — the publisher response cache: sticky
  per-ID response bytes that answer matching headers until cleared,
  with dirty marking driving sporadic slots.

The transport-specific code in each driver reduces to a small io_ops
vtable (write, break_ctl, set_baud, flush) plus the attach/detach
plumbing shown above.

Hardware caveats
================

UARTs differ in how faithfully they receive LIN's break-plus-sync
opening, and some cannot act as LIN slaves at all. These notes —
including the AX99100's inability to re-synchronise on spec-minimum
breaks and the resulting role restrictions — are collected in
:doc:`lin-devnotes` rather than here.
