# grblHAL-glowforge

A [grblHAL](https://github.com/grblHAL) driver for the **stock Glowforge
(Basic, Plus, Pro) control board**: the factory NXP i.MX6 SOM running Linux.
It is the GRBL-mode controller of
[ForgeFIRM](https://github.com/openglow-org/forgefirm), which replaces the
cloud-dependent factory firmware with an open, locally controlled image, with
no hardware modification.

The grblHAL core (the project's fork, a git submodule at `src/grbl`; its
changes are listed in the fork's `FORK-CHANGES.md`) runs as a Linux userspace
process. Steps are not fired from a GPIO interrupt handler: the driver streams
**pulse bytes**, one byte per machine tick, into the kernel module's SDMA and
EPIT playback engine. That is the same jitter-free hardware step generator the
factory firmware used, fed live from grblHAL's planner instead of from a
cloud-generated file.

The machine constants (steps per millimeter, maximum rates, accelerations) are
measured from the factory machine and its own pulse streams;
`src/boards/glowforge.h` names the sources.

## Documentation

Everything is on **<https://docs.forgefirm.org/>**. This README is an index
card.

| Subject | Page |
|---|---|
| This driver: the threads, G-code to pulse bytes, the laser path, the armed window, the lid and button, faults, the cooling client | [The grblHAL driver](https://docs.forgefirm.org/technical/forgefirm/grblhal-driver/) |
| The byte format and the playback engine | [The step engine](https://docs.forgefirm.org/technical/machine/step-engine/) |
| What a feeder must obey | [Pulse feeder contract](https://docs.forgefirm.org/technical/forgefirm/pulse-feeder-contract/) |
| The laser hardware and the tube's own thresholds | [The laser](https://docs.forgefirm.org/technical/machine/laser/) |
| Geometry, speeds, limits, the lens | [Motion hardware](https://docs.forgefirm.org/technical/machine/motion-hardware/) |
| Building it, and every environment variable | [Build](https://docs.forgefirm.org/developers/building/) |
| Connecting a sender | [GRBL mode](https://docs.forgefirm.org/usage/grbl-mode/), [LightBurn](https://docs.forgefirm.org/usage/lightburn/) |

## Build and test

```sh
cmake -B build -DGFMCODE_WAIT_S=5.0 && cmake --build build
for t in switch_map_test laser_arm_test latch_test cooling_test switches_test \
         serial_test lens_home_test xy_scale_test ctlport_test; do ./build/$t; done
```

On a host without `GFSINK` the driver runs the real core, planner and stream
code against a **null sink**, which is what makes the laser path testable
without hardware. Eleven harnesses drive that build over TCP and live in the
`forgefirm` repository, under `scripts/bench/`:

```sh
for h in laser_stream_test laser_lifecycle_test z_envelope_test xy_mode_test planner_blocks_test \
         ctlport_test mcode_test envelope_test manual_home_test cool_report_test tray_test; do
  python3 $h.py build/grblHAL_glowforge
done
```

`.github/workflows/build.yml` runs these, an armhf build and the unit tests
under the sanitizers; [AGENTS.md](AGENTS.md) and the
[Test](https://docs.forgefirm.org/developers/testing/) page say what each
proves.

The board binary is a cross-build with the i.MX6 toolchain:
`forgefirm/scripts/bench/build-glowforge.sh`.

## Run it on the board

Under the ForgeFIRM image the driver is a supervised child of `forgectrl`,
which hands it the pulse device. You do not start it yourself. For bench work
it runs standalone once the supervisor has released the device:

```sh
GFSINK=/dev/glowforge grblHAL_glowforge -p 23 -e /data/forgefirm/EEPROM-glowforge.DAT
```

## Safety

The first laser-on of a job requires the **operator's physical button press**.
The kernel laser latch stays locked until then and relocks on disarm, alarm
and reset; fire only ever rides the motion segments of laser blocks; and an
armed underrun fails safe. The hardware safety chain is authoritative
regardless of anything this driver does.

## Contributing

[AGENTS.md](AGENTS.md) carries the rules for this repository and for the
project. They apply to human contributors too.

## Lineage and license

Derived from the [grblHAL Simulator](https://github.com/grblHAL/Simulator):
the platform layer, and the shape of the stream and NVS code.
GPL-3.0-or-later; see `COPYING`. The grblHAL core is copyright Terje Io and
contributors; the Simulator platform code is copyright Jens Geisler and Adam
Shelly; the Glowforge driver is copyright 514 LLC d/b/a OpenGlow.

---

Glowforge is a trademark of Glowforge, Inc. This project is not affiliated
with, authorized by, or endorsed by Glowforge, Inc.
