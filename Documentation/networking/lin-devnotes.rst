.. SPDX-License-Identifier: GPL-2.0

============================================
PF_LIN developer notes: UART hardware quirks
============================================

This file collects hardware-specific notes for developers working on the LIN
UART drivers (``sllin``, ``sdlin``) and on interoperability between LIN
nodes built from different UARTs. It is not needed to *use* the subsystem --
see :doc:`lin` for that. It records quirks that cost real bring-up time so the
next person does not have to rediscover them.

UART break re-synchronisation
=============================

A LIN frame opens with a *break*: at least 13 bit-times of dominant (low),
followed by a recessive *break delimiter* (at least 1 bit-time) and then the
``0x55`` *sync* byte. A purpose-built LIN/SCI receiver treats the break as a
distinct bus condition and resynchronises cleanly. A generic UART
(8250 / 16550-class) pressed into LIN service does not: through the long
dominant break its receive bit-clock free-runs with no edges to lock to, and
it must re-arm its start-bit detector during the recessive delimiter --
*before* the sync byte's leading edge arrives.

If the break and delimiter are too short for that particular UART, the
receiver is still off-phase when the sync arrives and **mis-samples the sync
byte** (e.g. ``0x55`` read as ``0x5c``, frequently with a framing error on the
following byte). The bit clock then re-locks on the sync's own start edge, so
the PID and data bytes decode correctly; only the sync -- and therefore the
*framing* of the header -- is lost.

The consequence depends on the node's role:

* **Master / scheduler** -- harmless. The master sources the break itself,
  and scheduled frames re-fire every slot, so an occasional lost sync is
  invisible. ``sllin`` / ``sdlin`` additionally pad their *transmitted* break
  to 15 bit-times plus a 2 bit-time delimiter (``LIN_UART_BREAK_BITS`` and
  ``LIN_UART_BREAK_DELIMITER_BITS_X10`` in ``drivers/net/lin/dev/uart.c``)
  precisely so a generic UART on the *other* end re-syncs reliably.

* **Passive observer** -- **unreliable.** It reads every frame on the bus,
  each header's break and sync included. When the bus master emits a near-
  spec-minimum break -- which you do not control when observing someone
  else's traffic -- the sync is mis-sampled and the frame is dropped, and
  unlike a master there is no per-slot re-fire to recover it.

* **Slave / responder** -- **broken.** A slave must frame the incoming header
  to recognise its protected ID and answer inside the response window. If the
  sync is mis-sampled the header never frames, the PID is never matched, and
  the slave stays silent. The master observes "header, no response."

The break width and the delimiter share a recovery budget: a longer break
leaves less to do in the delimiter, so a shorter break demands a longer
delimiter, and vice versa. That trade-off is why ``sllin`` transmits 15 + 2
rather than the spec minimum of 13 + 1.

AX99100: reliable only as a LIN master
======================================

The ASIX AX99100 (PCIe-to-multi-I/O, ``125b:9100``) has a comparatively
strict receiver recovery curve. Measured at 19200 baud, the minimum break
delimiter it needs to re-sync the sync byte is:

=========== ===============
break       min. delimiter
=========== ===============
13 bits     4 bit-times
14 bits     4 bit-times
15 bits     2 bit-times
=========== ===============

(The same table appears in :doc:`lin` from the *transmit* side -- it is the
constraint ``sllin``'s TX break/delimiter timing is chosen to satisfy.)

This is fine while the AX99100 is the *master* -- it controls its own break
timing. It becomes a problem the moment the AX99100 must *read* a header off
the bus, as a **slave** (to answer) or an **observer** (to capture), on a bus
whose master's break is at or near the spec minimum. A concrete case: the
Microchip LIN Serial Analyzer (APGDT001)
(``mcppks``) emits a firmware-fixed break of about **13 bit-times with a
~3 bit-time delimiter**, and that timing cannot be changed from software. So
mcppks drives ``(13, 3)`` -- one delimiter-bit short of the AX99100's
``(13 -> 4)`` requirement. The result is exactly the failure described above:
the AX99100 mis-samples mcppks's sync (``0x55`` -> ``0x5c``), never frames the
header, and never answers mcppks's polls. The defect is marginal (one bit, not
four), which is why the mis-sample is a deterministic near-miss rather than
total garbage.

The same mcppks master on a **WCH / Nanjing QinHeng CH352/CH382**
(``1c00:3253``) works: that receiver decodes mcppks's ``(13, 3)`` break
cleanly -- a clean ``0x55`` sync, not even an off-phase phantom byte -- frames
the header, and answers normally.

Guidance
--------

* The AX99100 is reliable **only as a LIN master** (``sllin`` / ``sdlin``
  master), where it controls its own break timing.
* It is **not reliable as a slave/responder, nor as a passive observer** --
  both must read headers off the bus, and a near-spec-minimum break from the
  bus master corrupts the sync re-sync, which you cannot control when reading
  another node's traffic. For those roles use a CH382-class UART or a
  dedicated LIN/SCI transceiver.
* This is a *receiver* hardware limitation, not a LIN protocol or driver bug.
  mcppks's break is spec-compliant (>= 13 bit-times), and the LIN code paths
  are identical regardless of the underlying UART. There is no software fix on
  the slave side: the sync byte is corrupted in the UART's sampling logic
  before it reaches the line discipline, and the ldisc only learns of the
  break long afterwards (via the deferred tty receive buffer), far too late to
  intervene within the ~50-100 us delimiter window.

Diagnosing receiver re-sync problems
====================================

Symptom: a master (``sllin`` / ``sdlin`` / ``mcppks``) puts clean headers on
the bus -- confirm on a logic analyser: correct baud, correct PID, no error
flags -- but an external slave never answers.

* On a logic analyser, measure the master's **break width** and the
  **recessive delimiter before the sync**, both in bit-times, and compare
  against the receiver's curve (above for the AX99100; other parts differ).
* In the slave, the receive byte stream shows where it breaks down: a clean
  sequence is break-flag, ``0x55`` sync, PID; a re-sync failure shows the sync
  arriving as something other than ``0x55`` (commonly ``0x5c``) and no framed
  header.
* Bisect transmitter vs. receiver by moving the slave onto a different UART
  part on the same bus (e.g. AX99100 vs. CH382). If one part answers and the
  other does not for the same master, it is the receiver curve, not the
  master's timing.

mcppks: buffered readback and deferred response removal
-------------------------------------------------------

The Microchip analyzer serves published responses from a firmware
table and reports what it put on the wire through a buffered readback.
The device batches receive events and flushes them on a byte count or
a timer, never on a frame boundary, so the readback trails the
transmission by a flush interval plus a USB polling interval, a few
milliseconds with the flush parameters this driver programs. Two
consequences are visible on the bus and worth knowing before
diagnosing a capture.

A response that has just been delivered is only known to have been
delivered when its readback arrives, so an event answer is withdrawn
from the firmware table a readback later, plus one table rewrite of a
few milliseconds (USB transport only -- the firmware applies a rewrite
synchronously on receipt, confirmed by measurement). A master polling
the trigger again inside that window is answered a second time with
the same bytes.
The subsequent poll is silent, which is the correct "no news" outcome;
nothing is lost, and the repeat is unavoidable without a per-entry
removal opcode, which this firmware does not offer. A withdrawal lost
in USB transport (rare, and logged) extends this repeat window until
the next publish or release rebuilds the table; the driver deliberately
does not retry -- the repeat is self-clearing and is the error
direction this subsystem tolerates by design.

For the same reason, stopping a schedule returns before the node has
finished restoring the event answers it suppressed while mastering: a
remote master's trigger poll in that gap sees silence rather than an
answer. Again this is a legal no-news outcome and no publish is lost.

The analyzer's publisher capacity is small and worth planning around:
its slave-profile buffer is 40 bytes (the published reference firmware
declares 255, the APGDT001 derivative shrank it, confirmed by reading the
device's own capacity report), of which 39 are usable. An entry costs
3 bytes plus the payload, so the device serves at most **three
simultaneous 8-byte publishers** (or around nine 1-byte ones), and
event-answer shadows count as additional entries against the same
budget. ``set_response`` fails with ``-ENOSPC`` beyond the budget. A
node that must publish more than this needs different hardware.

One firmware property deserves its own warning: the analyzer serves
responses from the same buffer a table rewrite mutates -- any rewrite:
a publish, a removal, an event-answer retirement -- with no double
buffering. The receive interrupt searches that buffer when a header
arrives, and the transmit interrupt fetches response bytes from it
*while the response is on the wire*. A remote poll landing inside the
rewrite (microseconds), or a response already in flight when the
rewrite lands (up to a whole response time), can therefore transmit a
torn mix of old and new bytes, or fall silent for one cycle. The tear
is almost always *detected* rather than believed: this driver stores
a host-computed checksum with every entry and the firmware transmits
that stored byte verbatim instead of accumulating one over what it
sends, so a torn payload fails the checksum at the receiving master
and is discarded -- only a ~1/255 checksum collision admits one. No
driver-side ordering can close the race, and masking firmware
interrupts around the rewrite would not either (transmission would
resume fetching the new bytes); it would take snapshotting the
response at header match, or double buffering, neither of which this
firmware has. One poll cycle self-heals -- a torn or silent answer
never consumes the publisher's freshness claim, since the readback
mismatch restores it -- and a locally mastered schedule cannot start
a slot during a rewrite (the driver stands its engine down), though a
response already in flight is exposed like any other.
