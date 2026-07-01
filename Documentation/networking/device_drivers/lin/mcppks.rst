.. SPDX-License-Identifier: GPL-2.0

==================================================
mcppks: Microchip PICkit Serial family LIN driver
==================================================

The ``mcppks`` driver supports Microchip's PICkit Serial analyzer
firmware family as PF_LIN network interfaces (``lin%d``): the LIN
Serial Analyzer (APGDT001, USB ``04d8:0a04``, bound automatically)
and the PICkit Serial Analyzer (DV164122, ``04d8:0036``, bound
explicitly, see below). See
Documentation/networking/lin.rst for the socket API this device is
driven through, and Documentation/networking/lin-devnotes.rst for
hardware quirks that matter when debugging a bus.

The analyzer has no hardware schedule engine: the driver runs the
master schedule host-side and sends one header per slot. Slave
responses are served autonomously by the device from a firmware
response table, which is what makes the node a spec-compliant
responder regardless of host latency.

Advertised capabilities: ``LIN_CAP_PUB_SLAVE`` (publish responses
while not mastering) and ``LIN_CAP_WAKEUP`` (drive and detect bus
wakeup).

Configuration
=============

The bit rate is set over rtnetlink while the interface is down, and
defaults to 19200::

    ip link set lin0 down
    # set the bitrate via IFLA_LIN_BITRATE (see lin.rst, "Bit rate")
    ip link set lin0 up

Bring-up programs the device from scratch on every open (the vendor
reset, configure, warm-start sequence), so no state persists across
down/up cycles except what the subsystem core re-applies.

Device limits
=============

* **Publisher capacity.** The device stores published responses in a
  40-byte firmware buffer (its own capacity report, read at every
  open), of which 39 are usable. An entry costs 3 bytes plus payload,
  so at most **three simultaneous 8-byte publishers** fit (around nine
  1-byte ones), and event-triggered answer shadows count as
  additional entries. ``LIN_RAW_PUBLISH`` fails with ``-ENOSPC``
  beyond the budget.
* **Receive latency.** Frames are delivered a few milliseconds after
  they complete on the wire: the firmware batches events and the USB
  polling interval adds its own delay. See the buffered-readback
  notes in lin-devnotes.rst.
* **Wakeup pulse.** The driver transmits the wakeup pulse as a raw
  byte at the configured bit rate, choosing the byte so the dominant
  time stays inside the LIN specification's 250 us to 5 ms window at
  every supported rate.

Using a PICkit Serial Analyzer (04d8:0036)
==========================================

The LIN Serial Analyzer's firmware is a derivative of the PICkit Serial
Analyzer's published firmware (PKS-0305), and the USB protocol this
driver speaks is validated against that source. A base PICkit Serial
Analyzer is therefore expected to be protocol compatible.

The driver deliberately does **not** claim the PICkit automatically.
It is a multi-protocol tool (I2C, SPI, USART and LIN) enumerating as
a HID device, and binding it to this driver removes it from every
other use, including the vendor software. Whether the device is on
LIN duty is the owner's call, so it is an explicit opt-in via USB
dynamic IDs::

    # find the PICkit's interface (e.g. 1-4:1.0) with lsusb -t, then
    # release it from usbhid:
    echo -n "1-4:1.0" > /sys/bus/usb/drivers/usbhid/unbind
    modprobe mcppks
    echo "04d8 0036" > /sys/bus/usb/drivers/mcppks/new_id

To return the device to HID use, unbind it from mcppks and rebind
usbhid (or simply replug it)::

    echo -n "1-4:1.0" > /sys/bus/usb/drivers/mcppks/unbind
    echo -n "1-4:1.0" > /sys/bus/usb/drivers/usbhid/bind

Caveats:

* This path is validated against the published firmware source, not
  yet against PICkit hardware. Reports welcome.
* Firmware v3.05 or later is recommended (earlier firmware may lack
  the slave-profile commands the publisher path uses). The driver
  logs the device's reported firmware version at open when dynamic
  debug is enabled for the module.
* Capacity differences take care of themselves: the driver reads the
  device's own capacity report, and a base PICkit's larger buffer
  raises the publisher budget to what one 64-byte command report can
  carry (60 bytes, about five 8-byte publishers).
* The base PICkit requests 1 ms USB polling natively, so its receive
  latency is lower than the LIN Serial Analyzer's.
