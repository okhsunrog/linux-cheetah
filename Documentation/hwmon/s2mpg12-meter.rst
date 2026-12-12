.. SPDX-License-Identifier: GPL-2.0-only

Kernel driver s2mpg12-meter
===========================

Supported chips:

  * Samsung S2MPG12 (main PMIC of Google's gs201)

    Prefix: 's2mpg12'

  * Samsung S2MPG13 (sub PMIC of Google's gs201)

    Prefix: 's2mpg13'

Description
-----------

Each PMIC has twelve power meter channels. The device tree assigns each
channel to one of the PMIC's bucks or LDOs, or to an external shunt
resistor, and names it. The PMIC samples every channel at 125 Hz and adds
up the power in an accumulator; the driver latches and clears the
accumulators when a value is read and at least ``update_interval``
milliseconds have passed since the last latch, and every 30 minutes so
that the sample counter never saturates.

The energy of a window is its average power times its length, i.e. the
sample rate is measured from the sample count, as Google's driver does: the
PMIC's clock is only good to 12.5%. A window with fewer than 20 samples, a
slow latch, or a rate outside 7/8 to 9/8 of 125 Hz (a meter that was stopped
or reset meanwhile) is counted at the nominal rate, i.e. only the samples
taken count.

The meter can get stuck, with a saturated sample count and latched values
that no longer change; turning it off and on does not help. Its software
reset (a bit in the PMIC's meter trim block) recovers it. The driver resets
the meter when a latch returns a saturated count, more samples than the time
since the previous latch allows, or the same values as the previous latch,
at most once per ten minutes; that window is dropped. It does not reset the
meter at probe unless the ``reset_at_probe`` module parameter is set, because
on S2MPG13 the same reset restarts the NTC thermistor engine (s2mpg13-adc),
which also carries the PMIC's own over-temperature shutdown. Around a reset
of the S2MPG13 the NTC thresholds, sample rate and channel enables are read,
and written back should the reset have changed them.

The other way round, s2mpg13-adc resets and stops the meter when it
restarts the NTC engine. Every latch therefore reads the meter configuration
back (CTRL1 to MUXSEL11) and writes it again when it differs; that window is
dropped.

A window longer than the sample counter's range (about 2 hours, e.g. a long
suspend) saturates it; it is dropped as well. The driver latches on suspend
and resume, so the sleep is one window of its own, but it does not wake the
system to latch: sleeps longer than that are not counted.

Debugfs
-------

``/sys/kernel/debug/s2mpg1[23]-meter/stats`` has the number of latches, the
count, length and measured rate of the last window, and how many windows
were counted at the nominal rate, short of samples, dropped, and how often
the configuration was restored or the meter reset.

Sysfs entries
-------------

======================= ==================================================
update_interval         Minimum time between two latches, in ms (RW,
                        100 to 60000, default 1000)
power[1-12]_average     Average power of the channel over the last latch
                        window, in microwatts
power[1-12]_label       Rail name from the device tree
energy[1-12]_input      Energy of the channel since the driver was
                        loaded, in microjoules
energy[1-12]_label      Rail name from the device tree
======================= ==================================================

Only the channels the device tree describes are shown.
