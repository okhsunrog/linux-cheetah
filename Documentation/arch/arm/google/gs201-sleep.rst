.. SPDX-License-Identifier: GPL-2.0-only

=====================================
GS201 system sleep on the Pixel 7 Pro
=====================================

Cheetah uses the PSCI SYSTEM_SUSPEND operation. The PSCI feature check
says nothing about whether the board is ready for it. Keep
CONFIG_GS201_SLEEP built in. Its syscore veto is installed before setup,
so suspend to RAM cannot skip the coordinator if a prerequisite is
missing. The DT keeps suspend-to-idle as the initial selection. Userspace
can explicitly select deep sleep on a system with matching drivers and
device tree.

Device constraints
==================

* Blank the panel and finish pending DECON flips. Keep the display domains
  powered. Live scanout has no independent suspend context.
* Leave charging supervision running while external power is present.
  A direct PM request can bypass the userspace wakeup count handshake.
  The charger driver must reject unsafe transitions itself.
* The BCM4389 can keep its firmware while the PCIe link and PHY go down.
  Disable PCI wake only when the system does not need wake on WLAN.
  The host checks both PCI functions before requesting L2. PERST resets
  the TCM window, so brcmfmac must resynchronise it before reading rings.
* The UFS supply, reset and reference clock pins must match the retention
  setup. Restore the host's address filter and DMA coherency before I/O.
* A bound AoC must have an acknowledged power vote. The unclaimed EH
  block must release the coherent interconnect. Do not copy this sequence
  to a board with an active EH consumer or modem.

Ordering and recovery
=====================

The device PM prepare callback owns a single request. It can still sleep
while arranging temporary S2MPG13 rail modes. Complete restores the modes
even after a later driver veto. Both the normal PM interface and optional
debugfs rehearsals use the same transaction lock.

With only CPU0 online, the late callback verifies the power state of
secondary CPUs and PHYs, the FlexPMU snapshot, ACPM idle, retained pins
and wake masks. The Power key on GPA10-0 is SPI 42 and wake bit 43.
The EINT mask has a reserved bit. Linux IRQ numbers vary by boot.

Save the GPU and EH contexts, prepare the wake sources, set CPU0's
sleep hint to 4 and save registers outside the clock framework. Check the
hint at CPU_PM_ENTER. On a failure before successful syscore suspend,
the failing callback must unwind its own operations. The PM core only
resumes callbacks which already succeeded.

A pending wake can abort entry after that point. On resume use the SoC
counter to distinguish this path from power loss. For a full transition
restore DMA controls and pin state before releasing the pads. An undo
failure blocks further attempts. A missing critical isolation or clock
context can make it unsafe to return to the device drivers.

Validation
==========

First check the board driver at /sys/devices/gs201-sleep. Use an
independent RTC alarm when verifying a new physical wake path. Record
the boot ID, PM success and failure counters, the wake IRQ and the
following debugfs files before and after the test.

* gs201_flexpmu gives separate sleep_soc_down, sleep_mif_down and
  sleep_early counters. A complete test of memory collapse requires both
  down counters to advance and the early counter to remain unchanged.
* gs201_sleep reports the latest attempt including its before and after
  snapshots, masks, wake latches, rail checks and rollback status.
  Suspend-to-idle does not update that record. Treat the record as stale
  unless it matches the current interval.

Verify real I/O on resume, including UFS, network reassociation, USB,
a GPU frame and an AoC client. A UFS host reset is expected at system
PM level 5. Check link errors, aborts and data integrity separately.
Avoid bulk PMU register reads and any access to a gated domain.
