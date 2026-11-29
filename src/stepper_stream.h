/*
  stepper_stream.h - pulse-stream stepper engine (see stepper_stream.c)

  Part of grblHAL-glowforge.
  Copyright 2026 514 LLC d/b/a OpenGlow
  Written by Scott Wiederhold
  SPDX-License-Identifier: GPL-3.0-or-later
*/
#pragma once

#include <stdbool.h>
#include <stdint.h>

// Hardware PWM resolution: the power byte carries 7 bits, written raw
// into PWMSAR against this period, so 127 is full duty.
#define GF_PWM_PERIOD 127

// Init (reads GFSINK/GFSINK_RATE/GFSINK_DEPTH_MS, takes the machine tick
// from the XY microstep mode unless GFSINK_RATE overrides it, opens the
// pulse device when GFSINK is set, applies the analog machine config,
// the tick and the stop ramp, spawns the producer and shipper threads).
// Called from driver_init().
void gf_stream_init (void);

// Virtual step-clock frequency for hal.f_step_timer: 1000 x machine tick.
uint32_t gf_stream_vclk (void);
// Machine tick (pulse byte rate) in Hz.
uint32_t gf_stream_rate (void);

// hal.stepper entry points (call with the core lock held; the driver's
// handlers in driver.c take it). reset tells go_idle that a soft reset
// is pending (EXEC_RESET): a live stream that it ends is then the
// reset's, and so is a stream that the core's own idle already ended
// while the engine still holds the device; gf_stream_reset stops the
// kernel with its ramp. With the device handed over nothing is marked.
// step_bits and dir_bits are then the step the core has counted for its
// next pulse start, which never comes (grblHAL bit order; 0 for none):
// the reset owes it back with the rest.
void gf_stream_wakeup (void);
void gf_stream_go_idle (bool reset, uint8_t step_bits, uint8_t dir_bits);
void gf_stream_cycles_per_tick (uint32_t cycles);
void gf_stream_pulse (uint8_t step_bits, uint8_t dir_bits); // grblHAL bit order

// Laser power/fire transition at the current virtual time (call with the
// core lock held). power is the raw 7-bit PWM duty (127 = full); fire
// drives the per-tick FIRE bit from this stream position onward. Dropped
// while the stream is idle: every laser block re-asserts power at its
// first segment, and the end-of-data backstop keeps the lines low.
void gf_stream_laser (uint8_t power, bool fire);

// Laser dose model. The per-segment value the core computes is rendered
// by the shipper either as an analog duty (a power byte, period 0 here)
// or as FIRE-bit density at full duty: a fixed base period of
// period_ticks whose on-count is dithered between adjacent integers,
// the remainder carried so densities finer than one tick per period
// still average out. Density is what the tube's dead band below its
// lasing threshold requires - every pulse it emits is full-power, so no
// commanded level lands in the band.
//
// Both tick counts are ticks of the x8 reference tick (28160 Hz, the
// unit the setup's laser keys are in) and are scaled to the tick
// in force, so the laser timing is the same at every microstep mode.
//
// min_ticks is the shortest pulse worth emitting: below it a period is
// skipped and its debt carried, so a low level arrives as fewer
// full-width pulses instead of stubs too short for the supply to strike
// (measured: a 36 us stub drew no discharge at all, while the factory
// never emits below one 100 us tick). The debt is conserved either way,
// so the average density is the same. Selected per arm.
// A change of model zeroes the shipper's current power, so the next run
// leads dark until the commanded power lands: cur_power holds an analog
// duty under one model and a density level under the other.
void gf_stream_laser_model (uint32_t period_ticks, uint32_t min_ticks);

// Laser arming state (glowforge_laser.c owns the policy). While armed an
// underrun faults the stream instead of the stop/run retry: a restarted
// run resets the hardware PWM duty to zero, so the queued fire bits would
// replay at zero duty, not at the power they were made for. Fire events
// are masked with it at the producer as well: a transition queued after
// the window closed carries no fire.
void gf_stream_laser_arm (bool armed);
void gf_stream_jog (bool jog);

// A run has ended (the core's go-idle with no reset). Called off the
// producer (the core stopped the run: st_reset), the stream wants nothing
// lit until the core pushes a laser state again, so the next run's first
// byte relights only a push made after this. Called on the producer (the
// run ran out of segments), the wanted state stays for the rest of the
// block.
void gf_stream_run_end (void);

// True on the producer thread, where every laser update is a segment's.
bool gf_stream_on_producer (void);
bool gf_stream_kernel_idle (void);

// The per-tick fire gate: the armed window AND the cooling verdict, as
// glowforge_laser.c publishes them (refreshed on every poll and on every
// arm and disarm). The shipper masks the FIRE bit with it on every tick;
// on its falling edge it clears the fire state in flight and every
// queued fire-on, so fire returns only when the core asserts it again.
void gf_stream_fire_gate (bool open);

// The FIRE ticks the shipper has written since the process started, mod
// 2^32: physical output commanded, the gate and the dose model applied.
// Returns true when every byte the producer has made has shipped (no
// motion in progress, nothing left in the ring), so the count is final
// for the motion so far. Any thread; takes the stream lock.
bool gf_stream_lit_ticks (uint32_t *lit);

// Serialized cnc/laser_latch write (lock = 1 locks the latch). Every
// latch write in the process goes through here: the writer records which
// way this process last wrote the latch (gf_stream_latch_locked_by_us),
// and a reset and a disarm lock the latch only when that record says this
// process unlocked it. A run start writes no latch. A lock is retried and,
// if it still fails, faults the stream (the realtime hook alarms and
// disarms). An unlock that fails returns false and unlocks nothing; an
// unlock the kernel refuses because the cooling engine holds the latch
// is not retried (gf_stream_latch_refused). An unlock of a latch this
// process already believes unlocked writes nothing (it would undo
// someone else's lock). With GFSINK_LATCH_LOG set, every write appends
// one line to that file (the host harnesses' sideband).
bool gf_stream_laser_latch (bool lock);

// True while this process's last latch write was a lock.
bool gf_stream_latch_locked_by_us (void);

// True when the last unlock was refused by the kernel because the
// cooling engine holds the latch (its own holder, which no controller
// unlock undoes).
bool gf_stream_latch_refused (void);

// hal.driver_reset hook body. A reset that ends a live stream (a reset
// during motion) drops the unshipped backlog and stops the kernel with
// its ramp (cnc/stop); the residue that the ramp does not reach is
// cleared once the kernel is idle. A reset at rest does the same for an
// ended stream's tail that the kernel still plays or the shipper still
// holds: a reset stops whatever plays, and a kernel state it cannot read
// is taken as playing. A kernel that reads underrun or fault under a
// stream the engine still owns is the stream fault, raised by the reset,
// with nothing read back: the read-back answers -1. A reset after a
// stream fault acknowledges the fault the same way. Call only when
// sys.reset_pending.
void gf_stream_reset (void);

// The position read-back that gf_stream_reset owes the core after it
// stopped a stream the core went idle under. Waits up to wait_ms for the
// ramp to end and the residue to be cleared, then gives the X, Y and Z
// steps that the core counted and the kernel never played: the step of
// the pulse start that never came, the backlog the reset dropped, and the
// residue, which the kernel's step counters (cnc/position) give. 1 with
// steps filled in, 0 when nothing is owed, -1 when the position cannot be
// read back (the counters or their base cannot be read, the clear did not
// take or did not land in time, a write failed under the reset, or the
// reset raised the stream fault over an underrun or a fault). A
// read-back owed by a reset at rest that ends -1 also raises the stream
// fault: the core was not in motion and does not count its position
// lost. Call on the protocol thread, after gf_stream_reset.
int gf_stream_readback (int32_t steps[3], uint32_t wait_ms);

// Nonzero when the shipper hit an unrecoverable stream fault (underrun /
// write failure). Clears the flag; caller raises the alarm.
bool gf_stream_fault_take (void);

// The last stream fault's cause in plain words, for the sender ("the kernel
// stopped mid-run"), or NULL when none was recorded. Clears it.
const char *gf_stream_fault_cause (void);

// The references late steps have cost: late steps clamped outside an armed
// window that owed X or Y a full step (the microstep mode's count of steps,
// gfio_xy_microsteps) give GF_LATE_XY, ones that owed the lens two
// half-steps give GF_LATE_Z, each once per stream. Steps can have been lost
// there while every counter agrees, so the caller drops that reference: X
// and Y's together, the lens's alone. GF_UNTRUSTED: the shipper met a
// kernel underrun at a run start outside the armed window and restarted
// the run, so no counter proves the position: the take drops the whole
// reference itself (gfhome_invalidate), on the caller's thread, since the
// shipper never calls core code. 0 when none is owed. Clears what it
// returns. Protocol thread.
#define GF_LATE_XY 0x01
#define GF_LATE_Z  0x02
#define GF_UNTRUSTED 0x04
uint8_t gf_stream_clamp_take (void);

// True when the kernel has played out a stream and the motors are owed
// their hold currents, which the caller writes (gfio_currents_hold): the
// drop and a start's run currents both happen on the protocol thread, so
// they never cross, and no real-time thread writes the PIC. False once a
// new stream has started. Clears the owed drop. Protocol thread.
bool gf_stream_hold_take (void);

// Zero the kernel position counters (homing established a reference;
// external status readers add the home offset to the counters). The
// zero is a new base for the read-back.
void gf_stream_clear_position (void);

// Hand the pulse device to another process (the gfcloud homing runner)
// and take it back. Suspend succeeds only from a fully idle stream AND
// kernel (closing the flock'd fd mid-program is an emergency stop) -
// callers retry until it returns true. Resume reopens the device and
// re-applies the analog config, step_freq and stream state; false =
// device lost (raise an alarm). On the null sink both only record the
// handover (gf.suspended), so a reset during the session takes no mark.
bool gf_stream_suspend (void);
bool gf_stream_resume (void);

void gf_stream_shutdown (void);
