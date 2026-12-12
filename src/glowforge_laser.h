/*
  glowforge_laser.h - laser spindle + operator arming (see glowforge_laser.c)

  Part of grblHAL-glowforge.
  Copyright 2026 514 LLC d/b/a OpenGlow
  Written by Scott Wiederhold
  SPDX-License-Identifier: GPL-3.0-or-later
*/
#pragma once

#include <stdbool.h>

// Register the laser spindle (M3/M4 + S -> pulse-stream power bytes and
// the per-tick FIRE bit). Called from driver_init().
void gflaser_init (void);

// Periodic work on the protocol thread (realtime hook): close the armed
// window (idle grace / alarm / homing -> relock the kernel laser latch)
// and surface deferred warnings from the producer thread.
void gflaser_poll (void);

// Called by the sender's stream each time the core's main loop reads its
// input (hal.stream.read), on the protocol thread. Every line before that
// read has been executed and its motion planned, and the core has run no
// real-time processing since, so nothing it planned has started: this is
// where the dark-job watch stops a cutting move planned with the laser
// off before it moves (dark_watch_poll in glowforge_laser.c). One flag
// test when the watch is not set.
void gflaser_input_poll (void);

// Immediate disarm + latch relock (driver reset / stream fault paths).
// Idempotent; the relock does not depend on the window: the latch is
// locked whenever this process unlocked it.
void gflaser_disarm (void);

// The cooling verdict's fail tier, from the cooling client: the window
// closes, the latch locks, and the job is reset with ALARM:3; nothing
// resumes it. The pause tier needs no hook: the client holds the job
// and the fire gate masks the stream, and the latch is never written
// (a lock sets the hardware button latch, which only a press clears).
void gflaser_verdict_fail (const char *name);

// The dose model in force: true for density, which is every machine
// (false only in the host harness's analog reference mode). The cooling
// client and the published state file report it.
bool gflaser_density (void);

// The dose curve in force, for the reports and the published state
// file: "bench-default", "custom", "off", or "invalid: bench-default".
const char *gflaser_curve (void);

/* The corner rolloff exponent in force (laser_corner_gamma, reloaded
 * at every arm and by M102). */
float gflaser_gamma (void);

// True while the operator-armed window is open (the published state
// file reports it beside the arming wait).
bool gflaser_armed (void);

// True while an arm waits: the first arm from its unlock to its window
// (the press, then the engine's acknowledgment), and a held job's re-arm.
// A press is the arm's, and the button toggle must not act on it
// (glowforge_switches.c); a second sender is refused (serial.c).
bool gflaser_arming (void);

// A feed hold byte from the sender while an arm waits: the first arm is
// canceled (the alarm and the reset, the latch relocked), a held job's
// re-arm ends with the job held, and the byte is taken here. False, and
// nothing changes, outside an arm.
bool gflaser_feed_hold_cancels_arm (void);

// The receive ring overran while an arm waits: the arm is refused (the
// latch relocked, the alarm, the reset) with its own words. False, and
// nothing changes, outside an arm.
bool gflaser_overrun_cancels_arm (void);

// A feed hold byte from the sender that goes on to the core: in a held
// job it withdraws a cycle start still pending, so the hold wins, and a
// hold the cooling client took becomes the operator's.
void gflaser_operator_hold (void);

// The alarm-3 raises this module made itself (a refused or canceled arm,
// the alarm owed after a standstill reset, the emission witness), since
// the process started. Published in grbl.state.
unsigned gflaser_alarm3_count (void);

// The gate every cycle start passes on its way to the core. A held
// laser job whose armed window has closed re-arms first: the press is
// collected from the poll and the cycle start is issued once the window
// is open. Returns true when the gate took the request (the caller must
// not enqueue the cycle start), false when the job resumes as it is.
bool gflaser_resume_gate (void);

// The gate for a resume asked by a press of the machine's button. As
// gflaser_resume_gate, and a re-arm it starts takes that same press as the
// operator's consent when the press is still down once the latch is
// unlocked and has cleared the button latch; a press that ended first
// leaves the re-arm waiting for the next one.
bool gflaser_resume_press (void);

// The code that asks for a feed hold says why the job is held, for the
// button's lamp and the published state: "mcode" for a job held at an
// M-code. Called with the hold's request; kept until that hold has ended.
void gflaser_held_because (const char *why);

// What the button's lamp says and why, as the published state carries it.
// lamp: off, press, run, wait, act, alarm, resume, armed. why: empty, arm, pause, cooling,
// service, sender, mcode, lid, alarm.
void gflaser_indication (const char **lamp, const char **why);
