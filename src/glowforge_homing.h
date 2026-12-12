/*
  glowforge_homing.h - homing method dispatch (see glowforge_homing.c)

  Part of grblHAL-glowforge.
  Copyright 2026 514 LLC d/b/a OpenGlow
  Written by Scott Wiederhold
  SPDX-License-Identifier: GPL-3.0-or-later
*/
#pragma once

#include <math.h>
#include <stdbool.h>
#include <stdint.h>

#include "grbl/errors.h"

// Z is the focal point's height above the tray, or above the floor of the
// cut area with the tray out (glowforge_tray.c). After a home the lens
// sits on the hall's rising edge, whose focal height above the tray the
// focus card measured (lens_hall_edge_z_mm). The controller counts whole steps, so
// a height is placed on the step grid first: the stored position, the
// home position, and the reported Z then agree.
static inline long gfhome_z_steps (float z_mm, float z_spm)
{
    return lroundf(z_mm * z_spm);
}

static inline float gfhome_grid_z (float z_mm, float z_spm)
{
    return (float)gfhome_z_steps(z_mm, z_spm) / z_spm;
}

// The park after a home: the half-steps from the edge to the park
// height, kept inside the window every head reaches without touching a
// stop (`down` below the edge, `up` above it).
static inline int gfhome_park_steps (float edge_z_mm, float park_z_mm, float z_spm, int down, int up)
{
    long k = gfhome_z_steps(park_z_mm, z_spm) - gfhome_z_steps(edge_z_mm, z_spm);
    return k < -down ? -down : k > up ? up : (int)k;
}

// The homing session's budget, seconds, held to 30..3600, the range the
// daemon's settings page holds the key to: a value out of range lands on
// the nearer end, and one that is not a number (NaN, an unparsable key)
// takes `dflt`. The session runs with the pulse device handed over, so it
// is always bounded.
#define GFHOME_TIMEOUT_MIN_S 30.0f
#define GFHOME_TIMEOUT_MAX_S 3600.0f

static inline float gfhome_clamp_timeout_s (float s, float dflt)
{
    if(!(s == s))
        return dflt;
    return s < GFHOME_TIMEOUT_MIN_S ? GFHOME_TIMEOUT_MIN_S
         : s > GFHOME_TIMEOUT_MAX_S ? GFHOME_TIMEOUT_MAX_S : s;
}

// The runner's share of a budget, seconds from the session's start: the
// controller ends the session at the budget, so the runner stops its own
// session this long before and keeps the rest for its last steps (the lens
// reference and park, its stop, its socket close). 30 s are kept from a
// budget over 60 s, half of a shorter one, so the share is always under
// the budget and never nothing.
static inline float gfhome_runner_share_s (float timeout_s)
{
    return timeout_s > 60.0f ? timeout_s - 30.0f : timeout_s / 2.0f;
}

// The coordinate a home declares. Each homing provider has its own pair of
// keys and reads no other's.
//
// A manual home (manual_home_x, _y) reads how far in front of the gantry
// stops the origin lies: 0 to `travel` (the axis's travel, positive),
// never negative, and the head at the stops is declared at minus that.
//
// A camera home (gfcloud_home_x, _y) declares where the service leaves the
// head, and that may lie behind the origin the operator calibrated: it is
// held to `travel` either side of the origin.
//
// A value that is not a number is the origin in both.
static inline float gfhome_clamp_home_mm (float mm, float travel)
{
    if(!(mm == mm))
        return 0.0f;
    return mm < 0.0f ? 0.0f : mm > travel ? travel : mm;
}

static inline float gfhome_clamp_cloud_home_mm (float mm, float travel)
{
    if(!(mm == mm))
        return 0.0f;
    return mm < -travel ? -travel : mm > travel ? travel : mm;
}

// The work envelope's far edges in X and Y (envelope_x_mm, _y): what the
// operator measured with the Setup page's bed check, in place of the axis
// travel ($130, $131), which is what an unset key stands for. Held to
// GFHOME_ENVELOPE_MIN_MM up to the travel plus GFHOME_ENVELOPE_EXTRA_MM: a
// margin the factory took for its tolerances can be given back, and no
// more than that.
#define GFHOME_ENVELOPE_MIN_MM   50.0f
#define GFHOME_ENVELOPE_EXTRA_MM 30.0f

static inline float gfhome_clamp_envelope_mm (float mm, float travel)
{
    if(!(mm == mm) || mm <= 0.0f)
        return travel;
    float hi = travel + GFHOME_ENVELOPE_EXTRA_MM;
    return mm < GFHOME_ENVELOPE_MIN_MM ? GFHOME_ENVELOPE_MIN_MM : mm > hi ? hi : mm;
}

// The bed check's two steps (the port's envelope op). open: X's and Y's far
// edges at the widest they may be, the travel plus GFHOME_ENVELOPE_EXTRA_MM,
// so the operator can jog to the machine's own ends; apply: the far edges
// from the keys again, as a home sets them. Both need X and Y homed, the
// machine Idle, and no armed window. A home, a soft reset, and a sender's
// line close an open envelope. 0, -1 not homed, -2 not Idle or a window
// open.
int gfhome_envelope (bool open);

bool gfhome_envelope_is_open (void);

// Closes an open envelope: the far edges it had before it was opened. From
// the driver's reset hook, and from the port when a sender's line arrives
// (ctlport.c): an open envelope is the port's jogs' alone.
void gfhome_envelope_close (void);

// The lens is never moved without a reference. The Z soft limit is
// always on: until Z is referenced it holds Z where it is (a jog is
// refused, a program move raises the soft-limit alarm before it starts);
// a home references the lens on its hall edge and opens the envelope to
// the head's free travel. gfhome_reference_z applies a reference (the
// focal height above the tray at the edge, which the tray mode's shift is
// added to, and the free half-steps below and above it: pass 0 for either
// to take the settings, else the fallback);
// gfhome_apply_z_limit re-applies the standing state (after a settings
// change, at the driver's start, and when the reference is dropped).
// The X and Y soft limits are the driver's as well: on after a
// successful home (the envelope is the bed), off while the position is
// not trusted. The core's $20 stays off ($22 is off by design).
void gfhome_reference_z (float z_mm, int below, int above);
void gfhome_apply_z_limit (void);

// The tray mode changed (glowforge_tray.c): the Z frame moves by `delta`
// half-steps, and everything that says where Z is moves with it, in one
// place: the position, the home position, the envelope (a referenced one,
// or the one pinned where an unreferenced lens stands), and the anchor's Z.
// Nothing moves. The kernel has to be idle.
void gfhome_tray_shift (long delta);

// Take the lens reference forgectrl left before this controller started
// (the lens stands on its hall edge, and the marker says so). Called once
// from the driver's settings-changed hook, where the step scale the
// reference needs is finally loaded. Silent when there is no marker: the
// lens then stays unreferenced and Z stays pinned where it stands.
void gfhome_startup_reference (void);

// Register the "$H" system command (shadows the core's; dispatches on
// the homing_mode key in /data/forgefirm/forgefirm.conf, GFHOME_CONF overrides
// the path). Called from driver_init().
void gfhome_init (void);

// homing_mode names the manual provider.
bool gfhome_manual_mode (void);

// The manual home, as $H runs it with the motors released: energize,
// declare the head where it stands, jog to the origin an offset asks for.
status_code_t gfhome_manual (void);

// Drop the /run position anchor: the homed reference is no longer
// trustworthy (stream fault, position lost). Homing success rewrites it.
void gfhome_invalidate (void);

// Wait, pumping the protocol, until the kernel has finished playing what a
// move left queued (its decel tail), or the time runs out. False on a
// timeout or an abort.
bool gfhome_wait_kernel_idle (uint32_t timeout_ms);

// Drop the X and Y reference alone: the head is about to be moved by hand
// (a motor release), or late steps owed X or Y a full step. Z keeps its
// reference and the anchor keeps carrying it.
void gfhome_invalidate_xy (void);

// Drop the lens reference alone: late steps owed the lens a full step. Z
// is held until it is referenced again; X and Y keep theirs and the anchor
// keeps carrying them.
void gfhome_invalidate_z (void);

// An unreferenced lens holds one half-step (its envelope is that step's
// cell: a new block plans no Z step, and lines that move X and Y alone
// run). While planned motion may still move it (after a late-step drop
// mid-move, after a reset) the step is the planner's, where every queued
// block ends; at rest it is taken again where the lens stands: this, from
// the realtime hook, every pass.
void gfhome_z_hold_poll (uint_fast16_t state);

// A reset read back where the motion stopped: an unreferenced lens's hold
// is taken again at rest. From the driver's reset, after the readback.
void gfhome_z_hold_reset (void);
