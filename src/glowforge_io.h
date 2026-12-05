/*
  glowforge_io.h - Glowforge kernel-driver sysfs / pulse-device access

  Part of grblHAL-glowforge.
  Copyright 2026 514 LLC d/b/a OpenGlow
  Written by Scott Wiederhold
  SPDX-License-Identifier: GPL-3.0-or-later
*/
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>

#include "grbl/settings.h"

// The test hooks: GF_SWITCH_DEV moves the switch device, GF_SWITCH_FILE
// the file-backed switch source, GF_VERDICT_FILE the cooling verdict file,
// GF_LED_ROOT the LED class (default /sys/class/leds), GF_STATE_DIR
// the state directory (default /run/forgefirm), and GFSINK_PROTO_STALL_MS
// stalls the protocol thread once in a cycle (driver.c), for a
// host harness or a host test. The controller honors
// a test hook only in a null-sink run, that is with GFSINK unset or empty:
// there this returns the variable's value. With GFSINK set it returns NULL,
// so each reader takes its default. The sources read a test hook only
// through this gate.
static inline const char *gfio_test_hook (const char *hook)
{
    const char *sink = getenv("GFSINK");
    return sink == NULL || *sink == '\0' ? getenv(hook) : NULL;
}

// Attribute paths are relative to /sys/glowforge/ (e.g. "cnc/state",
// "pic/x_step_current"). All return 0 on success, -1 on failure.
void gfio_set_hw (bool active);
// A null-sink instance writes no attribute. With GFSINK_ATTR_LOG set it
// appends "<attr> <value>" to that file instead, so a host harness can see
// what the hardware would have been told.
// 0 on a complete write; GFIO_ENOATTR when the attribute does not exist
// (module not loaded / older kernel); GFIO_EREJECT when the store refused
// or truncated the value.
#define GFIO_ENOATTR (-2)
#define GFIO_EREJECT (-1)
int gfio_wr_attr (const char *attr, const char *val);
int gfio_rd_attr (const char *attr, char *buf, size_t len);
// A binary attribute (cnc/position): up to len bytes as the kernel wrote
// them, nothing stripped. Returns the byte count, or -1.
int gfio_rd_bin (const char *attr, void *buf, size_t len);

// Open the pulse device and take the exclusive flock (the kernel dead
// man's switch). Returns the fd, or -1. The _nb variant fails instead
// of blocking when another process still holds the lock. Under the
// forgectrl device broker (GF_PULSE_FD in the environment) both return
// the inherited fd instead of opening - see glowforge_io.c.
int gfio_open_pulse_dev (const char *path);
int gfio_open_pulse_dev_nb (const char *path);

// True when the pulse device came in from the broker: the device stays
// open across handovers (never close it; the rail never cycled, so no
// settle is needed on takeover).
bool gfio_pulse_inherited (void);

// Factory analog machine config (print-header ground truth), with the XY
// microstep mode in force in place of the factory's x8: mixed-decay mode
// (decay mode 1), every axis in the pulse stream, PIC hold currents. The
// kernel does not restore any of this after a module reload. The laser
// latch is not written here: every latch write goes through the stream
// engine's one writer (gf_stream_laser_latch), which locks it first.
// Returns false when a write of the stepper drivers' configuration (the
// X and Y microstep mode and decay, the motor lock) did not take: the
// caller refuses to start on it. The head's Z mode and enable are named
// when they fail and refuse nothing.
bool gfio_analog_config (void);

// Factory run/idle current scheme: full torque only while motion plays.
// Written on the protocol thread only. Return false when the X or Y step
// current did not take; a failed write (the lens's too) is logged once
// per episode.
bool gfio_currents_run (void);
bool gfio_currents_hold (void);

// The motor release (glowforge_release.c): while it is held, the run and
// hold postures write 0 to the X and Y step currents and nothing else, so
// no path through the scheme can energize a released gantry. Z is not
// released. Setting it writes nothing by itself.
void gfio_xy_released_set (bool released);

// The shared machine config /data/forgefirm/forgefirm.conf ("key = value" lines,
// '#' comments; GFHOME_CONF overrides the path). Written by the
// forgectrl web UI; consumers re-read at their natural boundaries
// (homing per $H, cooling per flood start). Returns 0 when the key
// exists with a value that fits `len`; a longer value (or a line longer
// than the reader's 255 characters) is refused, logged once per key, and
// the caller's default stands. The float variant falls back on a missing
// key or a value that is not wholly a number.
int gfio_conf_read (const char *key, char *val, size_t len);
float gfio_conf_read_float (const char *key, float fallback);

// The path of a file beside the shared config (in its directory): 0, or -1
// when it does not fit `len`.
int gfio_conf_sibling (const char *name, char *buf, size_t len);

// The XY microstep mode in force: xy_microsteps in the shared config (8,
// 16 or 32; unset or anything else reads as x32, logged once). Read at
// the first call and fixed for the session: the DRV8825 MODE pins are
// written from it at the controller's start, at idle, and $100/$101,
// the machine tick and the kernel stop ramp are derived from the same
// number (boards/glowforge.h). A change of the key takes a controller
// restart, which forgectrl does for an idle machine.
unsigned gfio_xy_microsteps (void);

// The derivations, pure, so the wiring and the host test share them.

// The mode a config value names, or 0 when it is not 8, 16 or 32.
static inline unsigned gfio_xy_mode_parse (const char *val)
{
    char *end;
    unsigned long v = strtoul(val, &end, 10);
    if(end == val || *end != '\0')
        return 0;
    return v == 8 || v == 16 || v == 32 ? (unsigned)v : 0;
}

// The mode over x8: 1, 2 or 4.
static inline unsigned gfio_xy_scale_of (unsigned mode)
{
    return mode / XY_MICROSTEPS_BASE;
}

// $100/$101 for a mode, three decimals like the x8 base so a
// settings dump is stable per mode.
static inline float gfio_xy_steps_per_mm_of (unsigned mode)
{
    switch(mode) {
        case 16: return 106.667f;
        case 32: return 213.333f;
        default: return DEFAULT_X_STEPS_PER_MM;
    }
}

// The machine tick for a mode: the factory travel tick at x8, scaled so
// the ticks per step stay the same at every mode.
static inline unsigned gfio_xy_tick_hz_of (unsigned mode)
{
    return GF_TICK_X8_HZ * gfio_xy_scale_of(mode);
}

// The kernel stop ramp (Hz/s of tick frequency) that decelerates over
// the same distance at a given tick as the factory ramp does at its
// tick: the ramp scales with the tick, whatever set the tick.
static inline unsigned gfio_xy_ramp_for_tick (unsigned tick_hz)
{
    unsigned long long ramp = (unsigned long long)GF_RAMP_X8_HZ_PER_S * tick_hz / GF_TICK_X8_HZ;
    if(ramp < 10000)
        ramp = 10000;               /* the kernel's bounds */
    if(ramp > 500000)
        ramp = 500000;
    return (unsigned)ramp;
}

// The fastest feed (mm/min) a stream at tick_hz carries for an axis at
// steps_per_mm: one step per tick per axis.
static inline float gfio_xy_rate_ceiling (unsigned tick_hz, float steps_per_mm)
{
    return (float)tick_hz * 60.0f / steps_per_mm;
}

// The bounds on the motion settings: $110-$112 at most the board's
// defaults (mm/min), $120-$122 at least half of them (mm/s^2). A stop
// lasts the speed over the acceleration, and the cooling pause's first
// hold decelerates lit (glowforge_cooling.c), so they hold the longest
// stop to the largest of the axes' rate over its floor: Y, 200 mm/s over
// 295 mm/s^2, 0.68 s.
static inline float gfio_rate_cap (uint_fast8_t axis)
{
    return axis == X_AXIS ? DEFAULT_X_MAX_RATE : axis == Y_AXIS ? DEFAULT_Y_MAX_RATE : DEFAULT_Z_MAX_RATE;
}

static inline float gfio_accel_floor (uint_fast8_t axis)
{
    return 0.5f * (axis == X_AXIS ? DEFAULT_X_ACCELERATION :
                   axis == Y_AXIS ? DEFAULT_Y_ACCELERATION : DEFAULT_Z_ACCELERATION);
}

// A typed $<id> past its bound, which the driver refuses before the core
// stores it: a rate above its cap, an acceleration below its floor, or
// either not a number. Every other setting is not this check's.
static inline bool gfio_motion_setting_refused (unsigned id, float value)
{
    if(id >= 110 && id <= 112)
        return !(value <= gfio_rate_cap((uint_fast8_t)(id - 110)));
    if(id >= 120 && id <= 122)
        return !(value >= gfio_accel_floor((uint_fast8_t)(id - 120)));
    return false;
}

// The machine's pinned $-settings, re-asserted on every settings
// dispatch, in RAM only (the stored values are never written from here,
// and a typed one is overwritten on the spot): $100/$101 from the XY
// microstep mode, $110/$111 held under the feed the tick carries, $102
// the lens screw's constant (a typed 0 would turn the Z envelope into
// NaN and silently drop the Z soft limit), $32 laser mode (the laser's
// M3/M4 semantics are the machine's, not a sender's choice), $63 at 3:
// bit 0, "disable laser during hold", on, and bit 2, "set RPM to
// minimum during hold", off (a held job's laser is off whatever a sender
// typed; the armed window's grace counts in a hold whatever the laser
// reads, glowforge_laser.c, so a resume past it, a sender's or the
// cooling verdict's own clear, asks for the button), and bit 1,
// "restore spindle on resume", on (with it clear a resumed job's laser
// stays off after its buffered blocks while the job runs on, and no
// watch stops it), $34 at 0 (the laser's off value: the core turns the
// laser off between blocks with 0, and fire is judged against $34, so
// any other value reads that off as fire), the $22 bits of the core's homing cycle off (enabled,
// single-axis commands, the start-up lock, set origin, manual, override
// locks: the core's cycle drives an axis for one and a half times its
// travel toward a switch this machine does not have, so $H, $HX, $HY and
// $HZ answer that homing is disabled whatever a sender typed; the other
// bits of the word are left alone, keep-on-reset among them, which the
// reset-actions setting, $676, writes), $341, the tool-change mode, at
// 4, "ignore M6" (a laser has no tool to change; under the default mode,
// 0, an M6 parks the job in Tool Change with the laser state on, which
// is not a hold, so the core never turns the laser off there, a lit
// job's window stays open with nothing to bound it, and the sender's
// cycle start resumes it; modes 1 to 3 run the core's tool change, which
// turns the laser off and moves the lens to its home position), $673,
// the coolant on-delay, at 0 (M8 and M9 drive the fan profile here, and
// the delay runs inside a hold's resume, after the laser is restored and
// before the cycle starts, long enough for the window's grace to close
// under the resume, which would then run on dark), $394 and $539, the
// laser's on and off delays, at 0 (in laser mode an M3, M4 or M5 that
// changes the laser's state drains the planner and then waits the delay
// at rest, so the window's grace runs down in the wait: a wait that runs
// it out closes the window, and after an M3 the job runs on dark with no
// alarm, since the core records the M3 only once the wait returns), $60
// bit 0, overrides back to 100 % at M2 and M30, on (a power override
// raised in one job would otherwise light the next one at that level;
// bit 1, back to G54, stays the sender's), $9 bit 0, the laser output
// enabled, on (with it clear the next arm leaves the power mapping frozen
// at its last bounds, and after a restart every lit move is dark; the
// other bits do nothing here), $130 and $131, the X and Y travel, at the
// board's (the far edge of a home where envelope_x_mm or envelope_y_mm is
// unset; nothing else holds them to the machine, and the core drops an
// axis's homed bit, and with it the bed limit, when its travel changes,
// so a write is answered before the core stores it, driver.c, and what
// this pin holds is a stored value that differs), and $44-$46, the homing
// cycle masks, at the core's defaults (Z, then X and Y). The driver's $H
// never runs the core's cycles, but the core
// recomputes its homing mask from them after every write of one and
// keeps an axis homed only while the union names it: a typed $44 that
// left Z out would drop the Z homed bit that the lens hold rests on
// (gfhome_apply_z_limit), and the unreferenced lens would move. The
// dispatch runs before that recomputation, so the pinned masks are what
// it reads. $110-$112 and $120-$122 are held inside their bounds
// (gfio_rate_cap, gfio_accel_floor): a write past one is refused before
// it is stored (driver.c), and a value that reached the settings all the
// same (stored by an earlier firmware, or by a $ line that writes the
// setting's number another way, such as $0120=; driver.c refuses a G65 P1
// write) is
// held at the bound here, at the controller's start and on every write.
// The core keeps the acceleration in mm/min^2. Returns the axes whose
// max rate was held down under the tick's ceiling, for the caller to log.
static inline uint8_t gfio_apply_machine_pins (settings_t *s, unsigned mode, unsigned tick_hz)
{
    float spm = gfio_xy_steps_per_mm_of(mode);
    float ceiling = gfio_xy_rate_ceiling(tick_hz, spm);
    uint8_t held = 0;
    const uint_fast8_t axes[] = { X_AXIS, Y_AXIS };

    for(uint_fast8_t axis = 0; axis < N_AXIS; axis++) {
        float floor_mm_min2 = gfio_accel_floor(axis) * 3600.0f;
        if(!(s->axis[axis].max_rate <= gfio_rate_cap(axis)))
            s->axis[axis].max_rate = gfio_rate_cap(axis);
        if(!(s->axis[axis].acceleration >= floor_mm_min2))
            s->axis[axis].acceleration = floor_mm_min2;
    }
    for(uint_fast8_t i = 0; i < 2; i++) {
        s->axis[axes[i]].steps_per_mm = spm;
        if(s->axis[axes[i]].max_rate > ceiling) {
            s->axis[axes[i]].max_rate = ceiling;
            held |= (uint8_t)(1u << axes[i]);
        }
    }
    s->axis[Z_AXIS].steps_per_mm = DEFAULT_Z_STEPS_PER_MM;
    s->mode = Mode_Laser;
    s->flags.disable_laser_during_hold = On;
    s->flags.restore_after_feed_hold = On;
    s->flags.set_rpm_0_during_hold = Off;
    s->pwm_spindle.pwm_off_value = 0.0f;
    s->homing.flags.enabled = Off;
    s->homing.flags.single_axis_commands = Off;
    s->homing.flags.init_lock = Off;
    s->homing.flags.force_set_origin = Off;
    s->homing.flags.manual = Off;
    s->homing.flags.override_locks = Off;
    s->tool_change.mode = ToolChange_Ignore;
    s->coolant.on_delay = 0;
    s->spindle.on_delay = 0;
    s->spindle.off_delay = 0;
    s->flags.restore_overrides = On;
    s->pwm_spindle.flags.pwm_disable = Off;
    s->axis[X_AXIS].max_travel = -DEFAULT_X_MAX_TRAVEL;     /* stored negative, as the core keeps it */
    s->axis[Y_AXIS].max_travel = -DEFAULT_Y_MAX_TRAVEL;
    _Static_assert(N_AXIS == 3, "the pin covers $44-$46: one homing cycle per axis");
    s->homing.cycle[0].mask = DEFAULT_HOMING_CYCLE_0;
    s->homing.cycle[1].mask = DEFAULT_HOMING_CYCLE_1;
    s->homing.cycle[2].mask = DEFAULT_HOMING_CYCLE_2;
    return held;
}
