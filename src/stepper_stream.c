/*
  stepper_stream.c - pulse-stream stepper engine for the Glowforge board

  Part of grblHAL-glowforge. This module is the step "timer": it turns
  grblHAL stepper events directly into the kernel pulse-byte stream.

  Contract (the pulse feeder contract,
  https://docs.forgefirm.org/technical/forgefirm/pulse-feeder-contract/):
  one byte per machine tick (kernel step_freq); velocity is
  step density; byte layout bit0 X_STEP, bit1 X_DIR (set = -X), bit2
  Y_STEP, bit3 Y_DIR (set = +Y), bit5 Z_STEP, bit6 Z_DIR (set = +Z, lens
  up); streaming=1 while live-feeding (underrun is fault-like), cleared
  before the terminal end-of-data; the fd stays open and flock'd for the
  process lifetime. Under forgectrl the fd is the broker's, inherited
  (GF_PULSE_FD): the controller's exit is never the final close, and the
  supervisor is the dead man for its writers (pulse-feeder-contract.md).

  Laser (bit 4 FIRE + bit-7 power bytes): the producer records power/
  fire transitions on the same tick grid as the steps (gf_stream_laser,
  called from the core's per-segment spindle update under the core
  lock); the shipper applies them as it emits - a power byte
  (0x80 | duty) ahead of the first tick byte the transition covers,
  then the FIRE bit OR'd into every tick byte while fire is on.
  Contract rules handled here: a power byte costs NO machine tick (the
  SDMA script processes the following byte in the same EPIT interrupt,
  so power bytes are extra stream bytes that leave the tick/due math
  untouched); consecutive power bytes would be dropped by the script
  (transitions are coalesced per tick, so a power byte always has a
  tick byte directly behind it); and every plain run start resets the
  hardware duty to zero, so a power byte leads every kernel run before
  any fire bit can occur. Arming policy lives in glowforge_laser.c: the
  kernel laser latch stays locked except inside an operator-armed job
  window, and while armed an underrun faults instead of the stop/run
  retry (a restarted run resets the duty to zero - queued fire bits
  would replay at zero duty, not at their power).

  The FIRE bit is a request, never a permission. The core's fire state
  (cur_fire) says what the job asked for; the fire gate says whether it
  may leave the process: the armed window AND the cooling verdict,
  published by glowforge_laser.c from the protocol thread and sampled by
  the shipper once per pass (SHIP_PERIOD_NS), for every tick that pass
  ships. The gate follows the protocol thread's publication, not the
  verdict's own deadline: a stalled protocol thread starves the segments
  too, and the ring's depth bounds what still plays. A gate that falls
  clears the fire state in flight and every
  queued fire-on, so fire returns only when the core asserts it again
  (the first segment after a hold does), never because the gate rose.

  The latch has an owner. Every cnc/laser_latch write in the process
  goes through gf_stream_laser_latch, which records which way this
  process last wrote it. A run start writes no latch: a lock (this
  process's, the supervisor's, or the controller's hold that the cooling
  engine's lock takes with it) stays until the arm that opens the next
  window unlocks it, and a job under it goes dark. The cooling engine locks through its own
  holder in the kernel, and while it holds, the kernel refuses every
  unlock from this process.

  Threading model (three actors):

  - The grbl protocol thread runs the planner and calls the hal.stepper
    entry points below via driver.c (always under the recursive core
    lock).
  - The PRODUCER thread: while armed it runs
    hal.stepper.interrupt_callback() under the core
    lock, advances a virtual clock (hal.f_step_timer = 1000 x machine
    tick) by the latched cycles_per_tick, and maps each pulse event onto
    the byte grid (exact /1000). It is wall-clock paced to stay within
    [wall, wall + ~2 ms]: the core's internal segment lookahead is only
    ~40-90 ms and is refilled from the protocol thread, so production
    must not run ahead of real time (the queue depth is supplied by pad
    PRELOAD, not by producing early).
  - The SHIPPER thread (SCHED_FIFO when permitted) writes due bytes to
    /dev/glowforge every ~10 ms (due = wall-elapsed x rate + depth, per
    the UAPI pacing rule) and owns the kernel state machine: run start,
    underrun ack/retry, streaming=1/0, and the moment the PIC hold
    currents are owed (only after the kernel has drained its queue and
    idled - the decel tail lives there). The PIC writes themselves, run
    and hold, are the protocol thread's: the shipper writes no PIC
    register, so it never waits on the PIC's lock, and the two writes
    have one owner.

  Lock order is strictly core -> gf. The shipper takes only gf.lock and
  NEVER calls core APIs; stream faults are surfaced through an atomic
  flag polled by the protocol thread's realtime hook. The shipper builds
  each chunk under gf.lock and writes it to the kernel with the lock
  released, so a write that blocks never holds the producer. The one-byte
  dark pads that end a stream dark (at its end, after a fault, after a
  reset) are written under gf.lock: a full ring there is a kernel that has
  stopped consuming, and the write's back-off bound (about 0.5 s) holds
  the lock at most that long. A producer
  that falls behind real time has its late events clamped forward and
  counted, and once one axis has owed a full step in a stream its
  reference drops, X and Y's together or the lens's (steps can be lost
  while the counters agree); inside an armed window the clamp faults the
  stream,
  because the burst it compresses onto later bytes is energy where it
  was not commanded.

  Without GFSINK the module runs in null-sink mode: producer, ring and
  shipper all operate identically but no device/sysfs I/O happens -
  used for hardware-less protocol/motion verification.

  Copyright 2026 514 LLC d/b/a OpenGlow
  Written by Scott Wiederhold
  SPDX-License-Identifier: GPL-3.0-or-later
*/

#include <errno.h>
#include <pthread.h>
#include <sched.h>
#include <stdatomic.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

#include "fflog.h"
#include "stepper_stream.h"
#include "glowforge_homing.h"
#include "glowforge_io.h"
#include "driver.h"

#include "grbl/hal.h"

/* After the grbl headers: glibc's stat.h (via fcntl.h) defines an
 * st_mtime macro that would otherwise mangle the field of that name in
 * vfs.h. */
#include <fcntl.h>

/* Stream ring: 1 << 17 = 131072 machine ticks of headroom (4.65 s at the
 * x8 tick of 28160 Hz, 1.16 s at x32's 112640 Hz). With the producer
 * wall-paced the lead over the shipped cursor stays near the preload
 * depth; the guard below is a second failsafe. */
#define RING_BITS 17
#define RING_SIZE (1u << RING_BITS)
#define RING_MASK (RING_SIZE - 1)

/* Ship chunk: the bytes of one write (9.1 ms of stream at the x8 tick,
 * 2.3 ms at x32, where a 10 ms pass takes about five writes). Must be
 * well under the preload depth or the kernel starves between ships. */
#define SHIP_CHUNK 256

/* Virtual step-clock ticks per pulse byte: hal.f_step_timer is defined as
 * 1000 x the machine tick, so this is exact. */
#define VTICKS_PER_BYTE 1000

/* The producer's covered cursor after an advance to @vticks: the slot the
 * next fire's events map to, so every slot below it holds all of its own.
 * The shipper sets FIRE only below it. */
static inline uint64_t covered_cursor (uint64_t base, uint64_t vticks)
{
    return base + vticks / VTICKS_PER_BYTE;
}

/* Producer pacing: run interrupt callbacks while virtual time is less than
 * wall + SLACK; sleep in PACE_SLICE steps while ahead. */
#define PACE_SLICE_NS 1000000   /* 1 ms */

/* Producer lead: how far ahead of wall clock virtual time may run, and so
 * the whole margin absorbing a scheduling stall. The queue depth does NOT
 * contribute to it - the shipper's due index carries the same + gf.depth
 * the producer's base starts at, so the two cancel and this is the only
 * slack there is. A stall longer than the lead maps events behind the ship
 * cursor, where they clamp forward into step bursts.
 *
 * Producing further ahead costs nothing on the safing path: unshipped bytes
 * live in the userspace ring and gf_stream_reset discards them (with their
 * laser transitions) on abort, so the FIRE tail is unchanged. It does defer
 * a feed hold by up to the lead, on top of the queue depth already in the
 * kernel - motion responsiveness, not emission.
 *
 * The ceiling is the cycle-churn path, not capacity or safety. gf_stream_wakeup
 * only re-bases production onto the wall cursor when the cursor has passed it
 * (due_now > produced); a lead large enough to keep production ahead of the
 * cursor across an idle gap skips that re-base, so the overshoot survives the
 * cycle and accumulates as dark pad bytes. Measured on the churn harness: 2 and
 * 10 ms both give an identical 64790-byte stream, 2301 ms of playout; 15 ms
 * inflates it to 5899 ms and 50 ms to 8005 ms, and every added byte is dark pad
 * the machine still has to play after the sender has been told the job is done.
 * The overshoot cannot be taken back once the bytes are the kernel's, so the
 * ceiling is ENFORCED here rather than only described: raising it needs the
 * producer to pace against the absolute cursor instead of the cycle's own
 * epoch, so a cycle cannot inherit the lead of the one before it. The churn
 * stream's length is held by rule 17 of the laser stream harness. */
#define GFSINK_LEAD_MS_DEFAULT 10
#define GFSINK_LEAD_MS_MIN 2
#define GFSINK_LEAD_MS_MAX 10

/* Soft real time for the two threads whose wakeup latency IS step timing.
 * The shipper sits above the producer because its writes carry a hard
 * deadline, while the producer can absorb a little jitter against the
 * queue depth. Both fall back to normal scheduling without privileges. */
#define SCHED_PRIO_SHIPPER 10
#define SCHED_PRIO_PRODUCER 9

/* Shipper cadence. */
#define SHIP_PERIOD_NS 10000000 /* 10 ms */

/* The longest a reset's clear may wait for the kernel (a state that
 * reads, and not running) before a stream with bytes behind it is the
 * stream fault: the read-back's own bound (driver.c READBACK_WAIT_MS). */
#define CLEAR_WAIT_S 1.0

/* GFSINK_RATE / GFSINK_DEPTH_MS bounds. The machine tick is the XY
 * microstep mode's (glowforge_io.h: the factory travel tick at x8,
 * doubled at x16, quadrupled at x32, so the ticks per step and the top
 * speed stay the same); GFSINK_RATE overrides it for the bench. The rate
 * ceiling is the kernel script's effective per-byte playback limit
 * (~165 kHz); the depth floor keeps at least one ship chunk in flight per
 * shipper period, and the ceiling (RING_SIZE / 2 bytes at the chosen
 * rate) is applied at init. */
#define GFSINK_RATE_MIN 1000
#define GFSINK_RATE_MAX 165000
#define GFSINK_DEPTH_MS_DEFAULT 200
#define GFSINK_DEPTH_MS_MIN 20

/* Laser transition queue: must cover the transitions in flight between
 * the producer and the shipped cursor (~preload depth of stream time).
 * Grayscale engraving is the heavy case - a power change per pixel can
 * queue hundreds across a 200 ms window. */
/* Longest base period the density model will take, in ticks of the x8
 * reference tick: 36 ms at 28160 Hz (the factory works at 7 ticks of its
 * 10 kHz print rate, 700 us). The model's ticks arrive in the reference
 * tick and are scaled to the stream's, so the bound is a time. */
#define DITH_PERIOD_MAX 1024

#define LEV_BITS 12
#define LEV_N (1u << LEV_BITS)   /* 4096 */
#define LEV_MASK (LEV_N - 1)

struct laser_ev {
    uint64_t idx;             /* stream tick index the transition covers */
    uint8_t power;            /* raw 7-bit duty, 127 = full */
    uint8_t fire;             /* FIRE bit state from idx onward */
};

/* The position read-back a reset owes (gf.readback): none; the residue,
 * once the stop's ramp has ended and the clear has run; the steps the
 * kernel never played, ready; or a position that cannot be read back. */
enum { RB_NONE = 0, RB_WAIT, RB_DONE, RB_LOST };

static struct {
    bool active;              /* device I/O enabled (GFSINK set) */
    bool suspended;           /* device handed to another process */
    const char *dev;          /* pulse device path (GFSINK) */
    int fd;
    int dump_fd;              /* GFSINK_DUMP: copy of the shipped stream */
    uint32_t rate;            /* machine tick = kernel step_freq */
    uint32_t depth;           /* preload/queue depth in bytes (ticks) */
    double lead_s;            /* producer lead over wall clock, seconds */
    int64_t min_margin;       /* closest any event came to the ship cursor,
                               * in bytes, this run; negative means clamped */

    pthread_mutex_t lock;     /* guards everything below (lock order: core -> gf) */
    unsigned char ring[RING_SIZE];
    uint64_t produced;        /* stream index: next unwritten slot (producer) */
    uint64_t shipped;         /* stream index: next slot to ship (shipper) */
    uint64_t base;            /* stream index of the current wakeup's epoch */
    bool streaming;           /* motion in progress (wake_up .. go_idle) */
    bool kernel_running;      /* we believe a kernel run is active */
    bool run_pending;         /* bytes shipped while the kernel played: the
                                 run request waits, and dies with the stream */
    bool live_flag;           /* cnc/streaming as this process last wrote it:
                                 set where the shipper writes the 1, cleared
                                 where a 0 is written */
    bool clear_pending;       /* a reset stopped the kernel mid-motion: drop
                                 its unplayed residue once it is idle */
    double clear_at;          /* wall time the pending clear was ordered */
    bool hold_pending;        /* drop to hold currents once kernel idles */
    _Atomic bool hold_due;    /* the kernel idled: the protocol thread drops
                                 to the hold currents (gf_stream_hold_take) */
    uint8_t late_noted;       /* the GF_LATE_ references this stream has cost: reported */
    uint32_t late_steps[3];   /* X, Y and Z steps this stream pushed forward */
    bool config_pending;      /* a resume's driver configuration did not take: each
                                 start writes it again, and refuses until it takes
                                 (protocol thread only) */
    double hold_poll_at;      /* wall time of the next kernel-state poll */
    uint32_t written;         /* bytes the ring took since its last seek-clear,
                                 mod 2^32, as the kernel's processed count wraps */
    uint32_t run_base;        /* written as of the current run's first byte */
    bool killed;              /* a reset during motion: the core went idle
                                 under the reset (gf_stream_go_idle) with the
                                 stream live or just ended by its own idle */
    unsigned char kill_step;  /* the step the core counted at that idle and
                                 never output, as a pulse byte */
    /* The position read-back. steps counts the X, Y and Z steps of every
     * tick byte the ring took, mod 2^32, the way the kernel's counters
     * count them. The base is steps and the kernel's counters at the last
     * time the ring held none of the stream's bytes unplayed: then
     * everything counted in steps since the base and not in the counters
     * is still in the ring. unplayed is what a reset owes the core: the
     * steps it counted that the kernel never played. */
    uint32_t steps[3];
    uint32_t base_steps[3];
    uint32_t base_counts[3];
    bool base_valid;
    uint32_t zeros;           /* counter zeros so far (gf_stream_clear_position) */
    int readback;             /* RB_*: the read-back a reset owes */
    bool readback_at_rest;    /* owed by a reset at rest, for an ended stream's
                                 tail: the core does not count its position
                                 lost, so one that cannot be read back is a
                                 stream fault (gf_stream_readback) */
    uint32_t unplayed[3];
    _Atomic bool failed;      /* unrecoverable; stop feeding (read lock-free
                                 by the entry points; written under gf.lock) */
    double ship_t0;           /* wall time when shipping started */
    uint64_t clamped;         /* events pushed forward (late vs cursor) */

    /* Laser transitions: produced on the tick grid, consumed by the
     * shipper as it emits. cur_* is the state already written into the
     * stream; power_sent guards the leading power byte per kernel run. */
    struct laser_ev lev[LEV_N];
    uint32_t lev_head;        /* consumer (shipper) */
    uint32_t lev_tail;        /* producer */
    uint8_t cur_power;
    bool cur_fire;            /* the core's fire request in force at the cursor */
    bool gate_seen;           /* the fire gate as of the last ship pass (edge detect) */
    bool last_lit;            /* the last shipped tick byte carried FIRE */
    bool power_sent;
    bool lev_overflow_warned;

    /* Dose model (gf_stream_laser_model): 0 = analog duty, the value
     * shipped as a power byte. Otherwise FIRE-bit density at full duty -
     * dith_period ticks per period, cur_power/GF_PWM_PERIOD of them
     * firing, the on-count dithered between adjacent integers by the
     * carried remainder so finer densities average out across periods.
     * Written at arm, read by the shipper; all under gf.lock. */
    uint32_t dith_period;
    uint32_t dith_min;        /* shortest pulse worth emitting, in ticks */
    uint32_t dith_left;       /* ticks left in this period */
    uint32_t dith_on;         /* on-ticks left in this period */
    uint32_t dith_acc;        /* carried debt, in 1/GF_PWM_PERIOD ticks */

    /* The laser state the core last asked for, recorded whether or not
     * the stream was running: a change made while idle has no event to
     * ride, so the next run re-asserts it at its first byte. A run the
     * core stops from off the producer forgets the fire
     * (gf_stream_run_end): only a push made after it lights the next run. */
    uint8_t want_power;
    bool want_fire;
    bool jogging;               /* the core is in STATE_JOG: fire masked */

    /* Producer state: vticks/period written only under the core lock. */
    uint64_t vticks;          /* virtual step-clock time since wakeup epoch */
    /* The producer's covered cursor: every slot below it holds every step
     * and laser event the core will put there (a later one is late, and
     * clamps). Stored by the producer after each advance and by the wakeup,
     * read by the shipper, which sets FIRE only below it. */
    _Atomic uint64_t covered;
    double wall_epoch;        /* wall time of the wakeup epoch */
    uint32_t period_latched;  /* current cycles_per_tick; persists across jobs
                                 (the core's own cache does too - wake_up must
                                 never reset this, see stepper.c cache reset) */

    pthread_mutex_t wake_mx;
    pthread_cond_t wake_cv;
    pthread_t producer_tid;
    pthread_t shipper_tid;
    bool threads_started;
} gf = {
    .fd = -1,
    .dump_fd = -1,
    .period_latched = VTICKS_PER_BYTE,
    .lock = PTHREAD_MUTEX_INITIALIZER,
    .wake_mx = PTHREAD_MUTEX_INITIALIZER,
    .wake_cv = PTHREAD_COND_INITIALIZER,
};

static _Atomic bool armed = false;
static _Atomic bool quit = false;
static _Atomic bool fault_flag = false;
/* The last stream fault's cause in plain words, a string literal, for the
 * sender's message (gf_stream_fault_cause). */
static const char *_Atomic fault_cause = NULL;

static void raise_fault (const char *cause)
{
    atomic_store(&fault_cause, cause);
    fault_flag = true;
}

/* Late events clamped outside an armed window that owed an axis a full
 * step: the GF_LATE_ references the protocol thread drops
 * (gf_stream_clamp_take). */
static _Atomic uint8_t late_flags = 0;
static _Atomic bool laser_armed = false;
/* The fire gate (gf_stream_fire_gate), sampled once per ship pass: the
 * armed window and the cooling verdict, as glowforge_laser.c last
 * published them. */
static _Atomic bool fire_gate = false;

/* Serializes every cnc/laser_latch write in this process, and orders the
 * shipper's run request against a reset's stop (reset_stop, below) and
 * against a stream fault: the request is made only for a stream that has
 * not failed, and gf.failed is read again behind a request that took, with
 * a stop written behind the run when it is set (issue_run). The fault's
 * writer does not take this lock: the producer never waits on the
 * shipper's sysfs writes. Leaf lock: never held while taking gf.lock or
 * the core lock. */
static pthread_mutex_t latch_mx = PTHREAD_MUTEX_INITIALIZER;
/* A reset has ordered the kernel stopped and the ring cleared, and the
 * clear has not run yet. Set under gf.lock before the reset writes its
 * stop; the stop and the shipper's run request are both written under
 * latch_mx, and the request is made only with this clear, so no run is
 * asked for behind a reset's stop. A stream fault is ordered the same way,
 * by gf.failed (latch_mx, above). Cleared with the clear (pending_pass)
 * and at a resume. */
static _Atomic bool reset_stop = false;
/* Which way this process last wrote the latch (under latch_mx). The
 * latch is locked by default and at init, so the record starts locked.
 * Nothing but this process ever unlocks the latch, so a record of
 * "unlocked" that the hardware does not share means someone else locked
 * it: that lock is never undone here. */
static bool latch_locked_by_us = true;
/* The last unlock was refused: the cooling engine holds the latch (under
 * latch_mx). */
static bool latch_refused;
static bool latch_fail_reported;
static int latch_log_fd = -1;       /* GFSINK_LATCH_LOG: one line per latch write */

static void rt_log (const char *msg);

static double wall_s (void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (double)ts.tv_sec + ts.tv_nsec / 1e9;
}

static void sleep_ns (long ns)
{
    struct timespec ts = { .tv_sec = 0, .tv_nsec = ns };
    nanosleep(&ts, NULL);
}

/* The latch sideband for the host harnesses: with GFSINK_LATCH_LOG set,
 * every latch write appends one line, so a harness can assert the
 * ownership sequence against the null-sink build. */
static void latch_log (const char *what)
{
    if(latch_log_fd < 0)
        return;
    char line[32];
    int n = snprintf(line, sizeof(line), "%s\n", what);
    if(n > 0 && write(latch_log_fd, line, (size_t)n) < 0) { /* sideband only */ }
}

/* One latch write with retries. A sysfs store that fails is retried
 * LATCH_RETRIES times, LATCH_RETRY_NS apart; the record follows only a
 * write that took. An unlock the kernel refuses with EBUSY is not
 * retried: the cooling engine holds the latch through its own holder,
 * which no controller unlock undoes, and it releases it on its own
 * clock; nothing changed. An unlock of a latch this process already
 * believes unlocked writes nothing: the write would undo a lock someone
 * else made. Call with latch_mx held. */
#define LATCH_RETRIES 3
#define LATCH_RETRY_NS 10000000L    /* 10 ms */

static bool latch_write_locked (bool lock)
{
    latch_refused = false;
    if(!lock && !latch_locked_by_us) {
        latch_log("unlock-skipped");
        return true;
    }
    const char *val = lock ? "1" : "0";
    int rc = gfio_wr_attr("cnc/laser_latch", val);
    bool refused = rc != 0 && !lock && errno == EBUSY;
    for(int i = 0; rc != 0 && !refused && i < LATCH_RETRIES; i++) {
        sleep_ns(LATCH_RETRY_NS);
        rc = gfio_wr_attr("cnc/laser_latch", val);
        refused = rc != 0 && !lock && errno == EBUSY;
    }
    latch_refused = refused;
    if(rc == 0) {
        latch_locked_by_us = lock;
        latch_fail_reported = false;
        latch_log(lock ? "lock" : "unlock");
    } else
        latch_log(refused ? "unlock-refused" : lock ? "lock-failed" : "unlock-failed");
    return rc == 0;
}

/* A latch write that failed after its retries faults the stream: the
 * realtime hook disarms, drops the homing anchor and alarms. Reported
 * once per episode; a write that takes clears it. */
static void latch_fault (const char *msg)
{
    pthread_mutex_lock(&latch_mx);
    bool report = !latch_fail_reported;
    latch_fail_reported = true;
    pthread_mutex_unlock(&latch_mx);
    if(!report)
        return;
    rt_log(msg);
    pthread_mutex_lock(&gf.lock);
    gf.failed = true;
    pthread_mutex_unlock(&gf.lock);
    raise_fault("the laser latch could not be written");
}

bool gf_stream_laser_latch (bool lock)
{
    pthread_mutex_lock(&latch_mx);
    bool ok = latch_write_locked(lock);
    pthread_mutex_unlock(&latch_mx);
    if(!ok && lock)
        latch_fault("gfstream: laser latch lock failed after retries - faulting the stream\n");
    return ok;
}

bool gf_stream_latch_locked_by_us (void)
{
    pthread_mutex_lock(&latch_mx);
    bool locked = latch_locked_by_us;
    pthread_mutex_unlock(&latch_mx);
    return locked;
}

bool gf_stream_latch_refused (void)
{
    pthread_mutex_lock(&latch_mx);
    bool refused = latch_refused;
    pthread_mutex_unlock(&latch_mx);
    return refused;
}

void gf_stream_fire_gate (bool open)
{
    fire_gate = open;
}

/* FIRE ticks shipped, mod 2^32 (gf_stream_lit_ticks). Written by the
 * shipper under gf.lock. */
static uint32_t lit_shipped;

bool gf_stream_lit_ticks (uint32_t *lit)
{
    pthread_mutex_lock(&gf.lock);
    *lit = lit_shipped;
    bool drained = !gf.streaming && gf.shipped >= gf.produced;
    pthread_mutex_unlock(&gf.lock);
    return drained;
}

/* Logging from the SCHED_FIFO shipper, or from under gf.lock: a raw
 * write(2) instead of stdio, so a real-time thread never queues on the
 * stdio FILE lock behind a normal-priority thread that is mid-write to
 * slow storage, and on a descriptor of its own that never blocks: under
 * forgectrl stderr is the daemon's log relay, a pipe, and a relay that
 * stops reading would otherwise park the thread on a full pipe. A line
 * the pipe has no room for is dropped. rt_log_open reopens stderr for it
 * (a pipe reopened this way is a new open file description, so stderr's
 * own writers keep their blocking writes); a stderr that cannot be
 * reopened (a socket) is written as it is. */
static int rt_fd = STDERR_FILENO;

static void rt_log_open (void)
{
    int fd = open("/proc/self/fd/2", O_WRONLY | O_APPEND | O_NONBLOCK | O_CLOEXEC);
    if(fd >= 0)
        rt_fd = fd;
}

static void rt_log (const char *msg)
{
    size_t len = strlen(msg);
    while(len) {
        ssize_t w = write(rt_fd, msg, len);
        if(w < 0 && errno == EINTR)
            continue;
        if(w <= 0)
            break;
        msg += w;
        len -= (size_t)w;
    }
}

/* Pulse-device write with the UAPI's backpressure semantics: -ENOMEM
 * (ring full) is "back off", not failure - retried on a short sleep for
 * a bounded time; EINTR is retried; a partial write is completed. The
 * bound is generous because the wall-clock pacing keeps the queue
 * shallow, so a ring that stays full is a kernel that has stopped
 * consuming: every few back-offs the kernel state is read, and a
 * faulted or underrun kernel ends the write at once. The shipper calls
 * this without gf.lock, so the producer and a reset are never held up
 * by the back-off. Returns 0 or -1 with errno set. */
#define PULSE_WRITE_BACKOFF_NS 2000000L   /* 2 ms */
#define PULSE_WRITE_BACKOFF_MAX 250       /* ~0.5 s of ring-full retries */
#define PULSE_WRITE_STATE_EVERY 10        /* back-offs between kernel state reads */

static int pulse_write (int fd, const unsigned char *buf, size_t len)
{
    int backoffs = 0;

    while(len) {
        ssize_t w = write(fd, buf, len);
        if(w > 0) {
            buf += w;
            len -= (size_t)w;
            continue;
        }
        if(w < 0 && errno == EINTR)
            continue;
        if(w < 0 && errno == ENOMEM &&
            ++backoffs <= PULSE_WRITE_BACKOFF_MAX) {
            if(backoffs % PULSE_WRITE_STATE_EVERY == 0) {
                char state[16] = "";
                if(gfio_rd_attr("cnc/state", state, sizeof(state)) == 0 &&
                   (strcmp(state, "fault") == 0 || strcmp(state, "underrun") == 0)) {
                    errno = EIO;
                    return -1;
                }
            }
            sleep_ns(PULSE_WRITE_BACKOFF_NS);
            continue;
        }
        if(w == 0)
            errno = EIO;
        return -1;
    }
    return 0;
}

/* Host-only stall knobs for the harnesses, read at init (never with a
 * device). GFSINK_STALL_MS starves the producer once, that long, half a
 * second into a run: the scheduling stall that maps events behind the
 * ship cursor. GFSINK_WRITE_STALL_MS holds the null sink's write that
 * long once, the way a full kernel ring holds the real one: the
 * back-off the shipper must serve without gf.lock. GFSINK_DRAIN_MS
 * gives the null sink a kernel that drains: it reads idle only once the
 * wall clock has passed the due time of the last shipped byte, and that
 * many milliseconds more, so a wait for the kernel's idle can be judged
 * on the host. Unset, the null sink reads idle at once. */
static uint32_t stall_ms, write_stall_ms;
static bool stalled, write_stalled;
static double sink_drain_s = -1.0;      /* < 0: no drain model */

/* The sink's write: the pulse device, or the null sink (a no-op that
 * can stall once for the harness). Called without gf.lock. */
static int sink_write (bool active, int fd, const unsigned char *buf, size_t len, double run_s)
{
    if(active)
        return pulse_write(fd, buf, len);
    if(write_stall_ms && !write_stalled && run_s > 0.5) {
        write_stalled = true;
        sleep_ns((long)write_stall_ms * 1000000L);
    }
    return 0;
}

uint32_t gf_stream_vclk (void)
{
    return gf.rate * VTICKS_PER_BYTE;
}

uint32_t gf_stream_rate (void)
{
    return gf.rate;
}

/* --- hal.stepper entry points (called under the core lock) --------------- */

void gf_stream_cycles_per_tick (uint32_t cycles)
{
    gf.period_latched = cycles == 0 ? 1 : cycles;
}

/* A producer event that maps behind the ship cursor: the lead was
 * exhausted (the producer was kept off the CPU), and pushing the event
 * forward compresses it onto later bytes, a step burst the counters
 * still trust. Unarmed that is counted and warned, and the steps it
 * pushes forward are counted per axis (clamp_steps_locked). Inside an
 * armed window it is a fault (the hook disarms, drops the homing anchor
 * and alarms), because the burst is also energy where it was not
 * commanded. Returns true when the caller must drop the event. Call
 * under gf.lock. */
static bool clamp_locked (void)
{
    gf.clamped++;
    if(!laser_armed)
        return false;
    if(!gf.failed) {
        rt_log("gfstream: late events while the laser is armed - faulting the stream\n");
        gf.failed = true;
        raise_fault("late steps while the laser was armed");
        /* The bytes already in the kernel play on until it is told to
         * stop: the ramp starts here, the hook locks the latch, and the
         * reset clears what the ramp did not reach. The stream is marked
         * failed before this stop is written: issue_run's stop behind a
         * run request rests on that order. */
        if(gf.active)
            gfio_wr_attr("cnc/stop", "1");
    }
    return true;
}

/* The steps an unarmed clamp pushes forward, counted per axis for the
 * stream from the event's step bits (its direction bits are no step). The
 * burst ships them one per tick, faster than any planned move; a motor
 * whose command jumps ahead by less than one full step follows it, and
 * one that owes a full step or more can lose steps while every counter
 * agrees. So once X or Y has owed a full step in this stream (the
 * microstep mode's count of steps, read where the controller's start
 * cached it), the X and Y reference drops, and once the lens has owed two
 * half-steps (its full step), the lens reference drops: the hook, once a
 * stream each. Under that the clamp is the log line alone. Call under
 * gf.lock. */
static void clamp_steps_locked (uint8_t step_bits)
{
    uint32_t full = gfio_xy_microsteps();
    uint8_t owed = 0;

    for(int a = 0; a < 3; a++)
        if(step_bits & (1u << a))
            gf.late_steps[a]++;
    if(gf.late_steps[X_AXIS] >= full || gf.late_steps[Y_AXIS] >= full)
        owed |= GF_LATE_XY;
    if(gf.late_steps[Z_AXIS] >= 2)
        owed |= GF_LATE_Z;
    owed &= (uint8_t)~gf.late_noted;
    if(owed) {
        gf.late_noted |= owed;
        atomic_fetch_or(&late_flags, owed);
    }
}

/* A step event as a pulse byte. grblHAL bits: bit0=X bit1=Y bit2=Z, dir
 * bit set = negative direction. Pulse byte: X_DIR set = -X (direct),
 * Y_DIR set = +Y (inverted), Z_DIR set = +Z/up (inverted). */
static unsigned char pulse_byte (uint8_t step_bits, uint8_t dir_bits)
{
    unsigned char b = 0;
    if(step_bits & 0x01)
        b |= 0x01 | ((dir_bits & 0x01) ? 0x02 : 0);
    if(step_bits & 0x02)
        b |= 0x04 | ((dir_bits & 0x02) ? 0 : 0x08);
    if(step_bits & 0x04)
        b |= 0x20 | ((dir_bits & 0x04) ? 0 : 0x40);
    return b;
}

/* Producer/pulse: map a step event at the current virtual time onto the
 * pulse-byte grid. */
void gf_stream_pulse (uint8_t step_bits, uint8_t dir_bits)
{
    if(gf.failed)
        return;

    unsigned char b = pulse_byte(step_bits, dir_bits);
    if(b == 0)
        return;

    pthread_mutex_lock(&gf.lock);
    if(gf.streaming) {
        uint64_t idx = gf.base + gf.vticks / VTICKS_PER_BYTE;
        /* How close this event came to the ship cursor, before any
         * correction: the real headroom, measured rather than derived from
         * the pacing constants. Negative means the lead was exhausted. */
        int64_t margin = (int64_t)idx - (int64_t)gf.shipped;
        if(margin < gf.min_margin)
            gf.min_margin = margin;
        if(idx < gf.shipped) {          /* produced late vs wall clock: push forward */
            if(clamp_locked()) {
                pthread_mutex_unlock(&gf.lock);
                return;
            }
            clamp_steps_locked(step_bits);
            idx = gf.shipped;
        }
        if(idx < gf.produced)           /* same machine tick as a previous event */
            idx = gf.produced;
        if(idx - gf.shipped >= RING_SIZE - 1) {
            rt_log("gfstream: ring overflow (producer runaway)\n");
            gf.failed = true;
            raise_fault("the step stream overflowed");
        } else {
            /* slots between produced and idx stay 0x00 (zeroed after ship) */
            gf.ring[idx & RING_MASK] = b;
            gf.produced = idx + 1;
        }
    }
    pthread_mutex_unlock(&gf.lock);
}

/* Adds the steps of one tick byte to s (X, Y, Z, mod 2^32) as the
 * kernel's counters count them: X_DIR set is -X, Y_DIR set is +Y, Z_DIR
 * set is +Z. Every core step is one step bit of one byte (gf_stream_pulse),
 * so the count is the core's too. */
static void tick_steps (uint32_t s[3], uint8_t b)
{
    if(b & 0x01)
        s[0] += (b & 0x02) ? UINT32_MAX : 1u;
    if(b & 0x04)
        s[1] += (b & 0x08) ? 1u : UINT32_MAX;
    if(b & 0x20)
        s[2] += (b & 0x40) ? 1u : UINT32_MAX;
}

/* Producer/laser: map a power/fire transition at the current virtual
 * time onto the pulse-byte grid. Idle-time calls are dropped: the core
 * re-asserts spindle power at the first segment of every laser block
 * (update_spindle_rpm is forced for laser blocks), and the kernel's
 * end-of-data backstop keeps the physical lines low between streams -
 * so nothing persists that the next stream does not restate. This also
 * keeps non-laser motion (jogs, homing) fire-free by construction. */
/* Restart the dither. The accumulator carries across periods, and
 * across segments, so that a level too fine to express inside one
 * period still averages out over a run of them; it resets only where
 * the dose itself restarts - a run boundary, fire going off, a disarm
 * or an abort - never per segment. Call under gf.lock. */
static void dither_reset (void)
{
    gf.dith_left = gf.dith_on = gf.dith_acc = 0;
}

/* One tick of the density model: true when this tick fires. The on-ticks
 * lead each period, so a level renders as one burst per period rather
 * than isolated ticks - the pulse the supply sees is
 * on_count x tick, not a single tick. Call under gf.lock. */
static bool dither_tick (void)
{
    if(gf.dith_left == 0) {
        uint32_t want = (uint32_t)gf.cur_power * gf.dith_period + gf.dith_acc;
        uint32_t on = want / GF_PWM_PERIOD;
        if(on < gf.dith_min) {
            /* Too short to strike: skip this period and carry the whole
             * debt, so a low level arrives as fewer full-width pulses
             * rather than as stubs the supply cannot strike at all. The
             * debt is conserved, so the average density is unchanged. */
            gf.dith_on = 0;
        } else {
            if(on > gf.dith_period)
                on = gf.dith_period;          /* a period cannot overfill */
            gf.dith_on = on;
            want -= on * GF_PWM_PERIOD;
        }
        gf.dith_acc = want;
        gf.dith_left = gf.dith_period;
    }
    gf.dith_left--;
    if(gf.dith_on) {
        gf.dith_on--;
        return true;
    }
    return false;
}

/* Ticks of the x8 reference tick (the unit of the setup's laser keys) into
 * ticks of the stream in force: a whole number, never below one. */
static uint32_t ref_ticks_to_stream (uint32_t ref_ticks)
{
    uint64_t t = ((uint64_t)ref_ticks * gf.rate + GF_TICK_X8_HZ / 2) / GF_TICK_X8_HZ;
    return t < 1 ? 1 : (uint32_t)t;
}

void gf_stream_laser_model (uint32_t period_ticks, uint32_t min_ticks)
{
    if(period_ticks > DITH_PERIOD_MAX)
        period_ticks = DITH_PERIOD_MAX;
    if(period_ticks)
        period_ticks = ref_ticks_to_stream(period_ticks);
    if(min_ticks < 1)
        min_ticks = 1;
    if(period_ticks)
        min_ticks = ref_ticks_to_stream(min_ticks);
    if(min_ticks > period_ticks)
        min_ticks = period_ticks;     /* a whole period is the longest pulse */

    pthread_mutex_lock(&gf.lock);
    if((gf.dith_period != 0) != (period_ticks != 0)) {
        /* The models keep different things in cur_power: the analog
         * duty byte, or the density level behind a pinned full duty. A
         * switch happens with fire off between runs, and the next run
         * leads with cur_power until the commanded power lands, so it
         * must not carry the other model's number: lead dark instead. */
        gf.cur_power = 0;
        /* And the next tick leads with the new model's duty, whether or
         * not this run has sent one: the density model's full duty, or
         * the analog model's zero, never the other model's byte still in
         * force in the kernel. */
        gf.power_sent = false;
    }
    gf.dith_period = period_ticks;
    gf.dith_min = min_ticks;
    dither_reset();
    pthread_mutex_unlock(&gf.lock);
}

/* Queue one laser transition at the current virtual time. Call with
 * gf.lock held and the stream running. */
static void laser_event_locked (uint8_t power, bool fire)
{
    if(gf.streaming) {
        uint64_t idx = gf.base + gf.vticks / VTICKS_PER_BYTE;
        if(idx < gf.shipped) {
            if(clamp_locked())
                return;
            idx = gf.shipped;
        }

        uint32_t pending = gf.lev_tail - gf.lev_head;
        if(pending > 0 && gf.lev[(gf.lev_tail - 1) & LEV_MASK].idx == idx) {
            /* same machine tick: one transition per tick, last wins */
            struct laser_ev *e = &gf.lev[(gf.lev_tail - 1) & LEV_MASK];
            e->power = power;
            e->fire = fire;
        } else if(pending >= LEV_N) {
            /* queue full: merge into the newest slot so the final state
             * is exact (intermediate power steps are lost) */
            struct laser_ev *e = &gf.lev[(gf.lev_tail - 1) & LEV_MASK];
            e->power = power;
            e->fire = fire;
            if(!gf.lev_overflow_warned) {
                gf.lev_overflow_warned = true;
                rt_log("gfstream: laser transition queue overflow (merging)\n");
            }
        } else {
            gf.lev[gf.lev_tail & LEV_MASK] =
                (struct laser_ev){ .idx = idx, .power = power, .fire = fire };
            gf.lev_tail++;
        }
    }
}

void gf_stream_laser (uint8_t power, bool fire)
{
    if(gf.failed)
        return;

    power &= 0x7f;

    pthread_mutex_lock(&gf.lock);
    gf.want_power = power;
    gf.want_fire = fire;
    laser_event_locked(power, fire && laser_armed && !gf.jogging);
    pthread_mutex_unlock(&gf.lock);
}

void gf_stream_laser_arm (bool state)
{
    laser_armed = state;
}

/* A run has ended (the core's go-idle, no reset). A run the core stopped
 * from off the producer (st_reset after a canceled jog, a stop) leaves
 * the stream wanting nothing lit: the next run's first byte lights only
 * what the core pushes after this. A run that ran out of prepared
 * segments on the producer (the planner ran dry, a hold, the end of a
 * cancel's deceleration) keeps the wanted fire, so the rest of a block
 * that a starve cut in two relights at the next run's first byte: the
 * core sends that rest no update of its own. */
void gf_stream_run_end (void)
{
    if(gf_stream_on_producer())
        return;
    pthread_mutex_lock(&gf.lock);
    gf.want_fire = false;
    pthread_mutex_unlock(&gf.lock);
}

/* True on the producer thread: a laser update there is a segment's, which
 * the core has recorded in its power cache before it made the call. */
bool gf_stream_on_producer (void)
{
    return gf.threads_started && pthread_equal(pthread_self(), gf.producer_tid);
}

/* True when the kernel reports idle (or cannot be asked: no device). A
 * read that fails reads as "not idle" for the callers that wait on it,
 * which are all bounded. */
bool gf_stream_kernel_idle (void)
{
    char state[16] = "";
    if(!gf.active) {
        if(sink_drain_s < 0.0)
            return true;
        pthread_mutex_lock(&gf.lock);
        double due = gf.shipped ? gf.ship_t0 + (double)gf.shipped / gf.rate + sink_drain_s : 0.0;
        pthread_mutex_unlock(&gf.lock);
        return wall_s() >= due;
    }
    if(gfio_rd_attr("cnc/state", state, sizeof(state)) != 0)
        return false;
    return strcmp(state, "idle") == 0;
}

/* The core is jogging, or has stopped. The core plans a laser jog at zero
 * power; the mask holds fire off as well, from the transition into
 * STATE_JOG (queued at the current virtual time, ahead of the jog's own
 * ticks) until the transition out, where the core's wanted state is
 * re-asserted for whatever follows. */
void gf_stream_jog (bool jog)
{
    if(gf.failed)
        return;

    pthread_mutex_lock(&gf.lock);
    gf.jogging = jog;
    laser_event_locked(gf.want_power, gf.want_fire && laser_armed && !jog);
    pthread_mutex_unlock(&gf.lock);
}

void gf_stream_wakeup (void)
{
    if(gf.failed)
        return;

    /* Factory run/idle scheme: full torque only while motion plays.
     * Playback starts a queue-depth behind, so the PIC settles first.
     * PIC writes ride SPI (milliseconds) - never under gf.lock. This runs
     * on the protocol thread, as the hold drop does (gf_stream_hold_take),
     * so the two current writes never cross. A run current that does not
     * take is no run: the stream faults, and the hook alarms on the
     * protocol thread, before a step plays at currents nobody set. So is a
     * stepper driver configuration a resume could not write: it is written
     * again at each start until it takes. The null sink writes nothing
     * (GFSINK_ATTR_LOG records what the hardware would get). */
    const char *refused = NULL;
    if(gf.active && gf.config_pending) {
        gf.config_pending = !gfio_analog_config();
        if(gf.config_pending)
            refused = "gfstream: the stepper drivers' configuration did not take - no motion, alarming\n";
    }
    if(refused == NULL && !gfio_currents_run())
        refused = "gfstream: the run currents did not take - no motion, alarming\n";
    if(refused != NULL) {
        pthread_mutex_lock(&gf.lock);
        bool report = !gf.failed;
        gf.failed = true;
        pthread_mutex_unlock(&gf.lock);
        if(report) {
            rt_log(refused);
            raise_fault("the stepper drivers did not take their settings");
        }
        return;
    }

    pthread_mutex_lock(&gf.lock);
    gf.killed = false;              /* a new stream: no reset ended this one */
    gf.kill_step = 0;
    if(!gf.streaming) {
        gf.streaming = true;
        gf.vticks = 0;
        gf.wall_epoch = wall_s();
        gf.hold_pending = false;
        gf.hold_due = false;        /* the run currents stand: no drop owed */
        gf.late_noted = 0;          /* a new stream owes no late steps yet */
        memset(gf.late_steps, 0, sizeof(gf.late_steps));
        if(!gf.kernel_running) {
            /* Fresh stream after a completed one: restart the stream-
             * relative index space (produced/shipped/due must share an
             * origin) and preload one depth of pad slots. The shipper
             * ships only the part of them the kernel's queue is short of
             * (ship_pass), so a kernel still playing the last stream's
             * tail is topped up to one depth, never a depth behind the
             * tail. Laser transitions carry indices from the OLD space -
             * stale ones would clog the queue head forever; the previous
             * stream shipped out completely, so dropping them loses
             * nothing. */
            gf.shipped = 0;
            gf.produced = gf.depth;
            gf.lev_head = gf.lev_tail;
            gf.cur_fire = false;
        } else {
            /* Continuation while the kernel still drains: the due/ship
             * cursor kept marching through the idle gap between cycles,
             * so production must resume AT the cursor's current wall
             * position, not at the old stream end - otherwise every new
             * event maps behind the cursor and clamps forward into step
             * bursts (a back-to-back return move loses steps with
             * thousands of clamps). The skipped slots ship as
             * zero pads: the machine really was idle for that time. */
            uint64_t due_now = (uint64_t)((wall_s() - gf.ship_t0) * gf.rate) + gf.depth;
            if(due_now > gf.produced) {
                /* The machine was idle across the gap, so the pads must
                 * ship dark whatever state the ended cycle left behind
                 * (belt and braces under the go_idle laser-off event).
                 * The fire-off goes at the old stream's end, not at the
                 * cursor: the shipper may not have played the ended
                 * run's lit tail yet, and that tail ships as it was
                 * made. */
                if(gf.cur_fire || gf.lev_head != gf.lev_tail) {
                    uint32_t pending = gf.lev_tail - gf.lev_head;
                    struct laser_ev *t = pending ?
                        &gf.lev[(gf.lev_tail - 1) & LEV_MASK] : NULL;
                    if(t && (t->idx >= gf.produced || pending >= LEV_N))
                        t->fire = false;    /* coalesce: the newest event wins */
                    else {
                        gf.lev[gf.lev_tail & LEV_MASK] = (struct laser_ev){
                            .idx = gf.produced,
                            .power = t ? t->power : gf.cur_power,
                            .fire = false };
                        gf.lev_tail++;
                    }
                }
                gf.produced = due_now;
            }
        }
        gf.base = gf.produced;
        /* Nothing past the epoch is covered until the producer's first
         * advance; everything before it is the last stream's, or pads. */
        atomic_store_explicit(&gf.covered, gf.base, memory_order_release);

        /* Re-assert the core's laser state at the first byte of the run.
         * Without this a change made across the idle gap is lost: a
         * standalone S word executed while nothing was streaming has no
         * event to ride, and the run plays at a stale duty - or dark,
         * since the branches above clear cur_fire. Fire is re-asserted
         * only inside an armed window, so a window that closed during
         * the gap cannot be resurrected here; the leading power byte
         * still precedes it, because the shipper drains events before
         * emitting the tick. The event is queued whatever the shipper
         * plays now: the fire state at the cursor is not the state at
         * the run's first byte while the ended run's laser-off still
         * waits in the queue for that byte. The core's first segment
         * update, when it sends one, lands on the same byte and wins. */
        bool want_fire = gf.want_fire && laser_armed && !gf.jogging;
        if(gf.lev_tail - gf.lev_head < LEV_N) {
            gf.lev[gf.lev_tail & LEV_MASK] = (struct laser_ev){
                .idx = gf.base, .power = gf.want_power, .fire = want_fire };
            gf.lev_tail++;
        }

        /* The live flag is the shipper's to write, once the run's first
         * chunk is in the ring (ship_pass): until then the kernel's end
         * of data is the last stream's own, a normal end. */
    }
    pthread_mutex_unlock(&gf.lock);

    /* Arm the producer. NOTE: st_wake_up calls go_idle(true) first, so a
     * back-to-back job disarms/re-arms; the shipper may slip into that gap
     * and treat the stream as finished - benign (an extra streaming
     * toggle, and a preload that tops the queue up), see the design
     * notes. */
    pthread_mutex_lock(&gf.wake_mx);
    armed = true;
    pthread_cond_signal(&gf.wake_cv);
    pthread_mutex_unlock(&gf.wake_mx);
}

void gf_stream_go_idle (bool reset, uint8_t step_bits, uint8_t dir_bits)
{
    armed = false;

    pthread_mutex_lock(&gf.lock);
    /* Under a reset the core declares the motion lost and goes idle with
     * no deceleration of its own: the reset that follows stops the kernel
     * with its ramp and reads the position back (gf_stream_reset). That
     * holds as well when the core's own end-of-buffer idle has ended the
     * stream just before: mc_reset can run before the protocol thread
     * takes the cycle complete, so the core still counts a reset during
     * motion, and the kernel can still be playing the stream's tail. A
     * live stream owes the step the core counted for the pulse start it
     * never makes: the reset owes it back with the backlog. A stream that
     * has already ended owes none, since the callback that ended it
     * output its step, and a mark made while it was live keeps its step.
     * A device handed to another process is not the engine's to stop. */
    if(reset && (gf.streaming || !gf.suspended)) {
        if(gf.streaming)
            gf.kill_step = pulse_byte(step_bits, dir_bits);
        else if(!gf.killed)
            gf.kill_step = 0;
        gf.killed = true;
    }
    if(gf.streaming) {
        /* The cycle's laser-off must be recorded HERE: the core issues
         * its spindle-off update after st_go_idle (and only for dynamic
         * blocks), when this stream no longer accepts transitions - so
         * without this event the FIRE bit would be inherited by the pad
         * bytes covering the idle gap to the next cycle: a stationary
         * full-power dwell burn at every planner starve. */
        if(gf.cur_fire || gf.lev_head != gf.lev_tail) {
            uint64_t idx = gf.produced > gf.shipped ? gf.produced : gf.shipped;
            uint32_t pending = gf.lev_tail - gf.lev_head;
            struct laser_ev *t = pending ?
                &gf.lev[(gf.lev_tail - 1) & LEV_MASK] : NULL;
            if(t && (t->idx >= idx || pending >= LEV_N))
                t->fire = false;    /* coalesce: the newest event wins */
            else {
                gf.lev[gf.lev_tail & LEV_MASK] = (struct laser_ev){
                    .idx = idx,
                    .power = t ? t->power : gf.cur_power,
                    .fire = false };
                gf.lev_tail++;
            }
        }
        gf.streaming = false;
    }
    pthread_mutex_unlock(&gf.lock);
}

/* --- producer thread ----------------------------------------------------- */

/* The advance after one virtual timer fire: virtual time moves on by the
 * latched period (the interval after this fire), and the covered cursor
 * follows it, since every event of the fire just made maps below the new
 * slot. Called under the core lock. */
static inline void producer_advance (void)
{
    gf.vticks += gf.period_latched;
    atomic_store_explicit(&gf.covered, covered_cursor(gf.base, gf.vticks),
                          memory_order_release);
}

static void *producer_thread (void *arg)
{
    (void)arg;

    /* This thread advances virtual time, so its wakeup latency IS step
     * timing: every interval it is kept off the CPU is an interval the
     * grid does not advance, and the events that follow map behind the
     * ship cursor and clamp forward into step bursts. It paces itself
     * with timed sleeps and is blocked for most of a run, so it does not
     * crowd the protocol thread; the kernel's RT throttle bounds the
     * flat-out catch-up path. Fall back silently without privileges. */
    struct sched_param sp = { .sched_priority = SCHED_PRIO_PRODUCER };
    bool fifo = pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp) == 0;
    if(!fifo)
        rt_log("gfstream: producer SCHED_FIFO unavailable, using default scheduling\n");

    for(;;) {
        pthread_mutex_lock(&gf.wake_mx);
        while(!armed && !quit)
            pthread_cond_wait(&gf.wake_cv, &gf.wake_mx);
        pthread_mutex_unlock(&gf.wake_mx);

        if(quit)
            break;

        uint64_t n_calls = 0, slept = 0;
        double t_run = wall_s(), max_behind = 0.0;

        pthread_mutex_lock(&gf.lock);
        uint64_t clamped0 = gf.clamped;
        gf.min_margin = INT64_MAX;
        pthread_mutex_unlock(&gf.lock);

        while(armed && !quit) {

            gf_core_lock();
            if(!armed) {
                gf_core_unlock();
                break;
            }
            /* One virtual timer fire. The callback may: emit a pulse (we
             * map it at the CURRENT vticks), change the period (applies to
             * the interval after this fire, matching hardware timer reload
             * semantics), or go idle (buffer drained / job done). */
            hal.stepper.interrupt_callback();
            producer_advance();
            double vtime = (double)gf.vticks / (double)gf_stream_vclk();
            double epoch = gf.wall_epoch;
            gf_core_unlock();

            n_calls++;
            /* One clock read per callback serves the lateness and the
             * pace below: on the board every clock read is a system
             * call. */
            double elapsed = wall_s() - epoch;
            double behind = elapsed - vtime;
            if(behind > max_behind)
                max_behind = behind;

            /* The harness's scheduling stall: once, half a second in. */
            if(stall_ms && !stalled && !gf.active && wall_s() - t_run > 0.5) {
                stalled = true;
                sleep_ns((long)stall_ms * 1000000L);
            }

            /* Pace: keep virtual time within [wall, wall + slack] of the
             * wakeup epoch. Sleeps are sliced so disarm is noticed fast
             * even inside a multi-second G4 tick. Running flat out under
             * normal scheduling it yields, so the protocol thread gets
             * lock windows; under SCHED_FIFO a yield reaches only a thread
             * of the same priority, and none shares the producer's, so it
             * makes none. */
            if(vtime > elapsed + gf.lead_s) {
                do {
                    slept++;
                    sleep_ns(PACE_SLICE_NS);
                } while(armed && !quit && vtime > (wall_s() - epoch) + gf.lead_s);
            } else if(!fifo)
                sched_yield();
        }

        if(n_calls) {
            pthread_mutex_lock(&gf.lock);
            uint64_t clamped_run = gf.clamped - clamped0;
            int64_t margin = gf.min_margin;
            pthread_mutex_unlock(&gf.lock);
            /* The margin is what the lead is actually worth on this machine:
             * bytes between the latest event and the ship cursor at the
             * worst moment of the run. Reported in ms of stream time so it
             * compares directly against the lead. */
            double margin_ms = margin == INT64_MAX ? 0.0
                             : (double)margin * 1e3 / (double)gf.rate;
            fflog(LOG_DEBUG, "gfstream: run: %llu callbacks in %.3f s (%.1f us/call incl. pacing), "
                  "%llu pace sleeps, max behind %.1f ms, min margin %.1f ms of %.0f, clamped %llu",
                  (unsigned long long)n_calls, wall_s() - t_run,
                  (wall_s() - t_run) * 1e6 / (double)n_calls,
                  (unsigned long long)slept, max_behind * 1e3,
                  margin_ms, gf.lead_s * 1e3,
                  (unsigned long long)clamped_run);
            /* Clamping corrupts step timing while the ring stays fed, so
             * cnc/underruns reads 0 through it: without this line the
             * condition is invisible at the default level. */
            if(clamped_run)
                fflog(LOG_WARNING, "gfstream: run: %llu late events clamped "
                      "(max behind %.1f ms, lead %.0f ms) - step generation was "
                      "starved of CPU", (unsigned long long)clamped_run,
                      max_behind * 1e3, gf.lead_s * 1e3);
        }
    }

    return NULL;
}

/* --- shipper thread ------------------------------------------------------ */

/* Ship due bytes. Returns with gf.lock released. */
/* Start a kernel run on the bytes shipped so far, once run_gate has passed
 * them. Returns 1 when the run is playing (or a stalled one was
 * recovered), 0 when the kernel is busy (the caller keeps the request
 * pending, and it ends with the stream), 2 when the kernel is idle with
 * nothing queued (everything was already consumed), 3 when a reset has
 * ordered its stop or the stream has failed (no request is made), and -1
 * on a fault (flagged). Called without gf.lock. */
static int issue_run (void)
{
    char state[16] = "";
    int rc = 1;

    /* The kernel parks the FIRE line Hi-Z at every run end (its
     * laser-safe stop) and restores the drive at the next run start by
     * itself while the latch is unlocked. A run start writes no latch:
     * a lock stays until the arm that opens the next window unlocks it. */
    pthread_mutex_lock(&latch_mx);
    /* A reset that has ordered its stop takes the bytes with it: no run
     * is asked for over them. The reset writes its stop under this same
     * lock, so a request made here is ahead of that stop, which then ends
     * the run it started. A stream that has failed gets no run either:
     * the fault's own stop (the armed clamp's) can have met the kernel
     * idle and gone with nothing to stop. */
    if(atomic_load(&reset_stop) || atomic_load(&gf.failed)) {
        pthread_mutex_unlock(&latch_mx);
        return 3;
    }
    bool retried = false;
    while(gfio_wr_attr("cnc/run", "1") != 0) {
        int err = errno;
        /* Each answer is read with the state after it, the retry's too:
         * a state that cannot be read is no state, which refuses the run
         * as a fault, never the state read before the retry. A fault
         * here raises the alarm only for a stream that had not failed:
         * a fault another thread landed meanwhile raised its own. */
        if(gfio_rd_attr("cnc/state", state, sizeof(state)) != 0)
            state[0] = '\0';
        if(strcmp(state, "underrun") == 0 && !laser_armed && !retried) {
            /* Late detection of a starve: ack, then retry once. The
             * counters no longer prove position, so the homing
             * anchor must not survive the retry. The retry's answer
             * is read like the first request's: a retry that starts
             * no run (the ring drained, a stop that landed) must
             * never report a run in flight. */
            retried = true;
            rt_log("gfstream: kernel underrun; recovering - "
                   "position untrusted, re-home before an armed job\n");
            atomic_fetch_or(&late_flags, GF_UNTRUSTED);     /* the protocol thread drops it */
            gfio_wr_attr("cnc/stop", "1");
            continue;
        }
        if(strcmp(state, "underrun") == 0) {
            /* Laser armed: a restarted run resets the hardware duty
             * to zero, so replaying the queued bytes would play the
             * remaining fire bits at zero duty, not at their power.
             * At the retry, the underrun outlasted its
             * acknowledgment: the stop write did not
             * take, and the run is asked for again once, never more.
             * Either way, ack the underrun and fail safe; the alarm
             * path relocks the latch. The log line names the entry
             * by retried, never by laser_armed: an arm or a disarm
             * can land between the check above and the line. */
            rt_log(retried ? "gfstream: kernel underrun outlasted its acknowledgment - failing safe\n"
                           : "gfstream: kernel underrun while laser armed - failing safe\n");
            gfio_wr_attr("cnc/stop", "1");
            if(!atomic_exchange(&gf.failed, true))
                raise_fault("the kernel ran out of steps");
            rc = -1;
        } else if(strcmp(state, "running") == 0) {
            /* Busy: the kernel is still playing the previous stream's
             * tail or decelerating from a stop. The request waits as the
             * gate's does: the bytes play as a continuation, or the
             * kernel stops running under the live stream, which faults
             * it. */
            rc = 0;
        } else if(strcmp(state, "idle") == 0 && err == ENODATA) {
            rc = 2;                     /* nothing queued: already consumed */
        } else {
            char msg[64];
            snprintf(msg, sizeof(msg), "gfstream: run refused (state=%s)\n", state);
            rt_log(msg);
            if(!atomic_exchange(&gf.failed, true))
                raise_fault("the kernel refused the run");
            rc = -1;
        }
        break;
    }
    /* A fault that landed across a request that took: its writer does not
     * take this lock, so the armed clamp's stop can have reached the
     * kernel before the run, and gone. A stop goes in behind the run,
     * which it then ends. A fault that lands after this read is after the
     * run: the clamp's own stop ends it, as any fault's alarm reset does. */
    if(rc == 1 && atomic_load(&gf.failed))
        gfio_wr_attr("cnc/stop", "1");
    pthread_mutex_unlock(&latch_mx);

    return rc;
}

/* The kernel's byte counts, from cnc/position (bytes 12 to 19,
 * little-endian): the bytes it has processed, a 32-bit counter that wraps
 * as this process's own count does, and the bytes the ring took, a tally
 * that saturates at 4 GiB. False when the record cannot be read. */
static bool kernel_counts (uint32_t *processed, uint32_t *took)
{
    unsigned char pos[32];

    if(gfio_rd_bin("cnc/position", pos, sizeof(pos)) < 20)
        return false;
    *processed = (uint32_t)pos[12] | (uint32_t)pos[13] << 8 |
                 (uint32_t)pos[14] << 16 | (uint32_t)pos[15] << 24;
    *took = (uint32_t)pos[16] | (uint32_t)pos[17] << 8 |
            (uint32_t)pos[18] << 16 | (uint32_t)pos[19] << 24;
    return true;
}

/* The kernel's step counters, from cnc/position (bytes 0 to 11, X, Y and
 * Z, signed 32-bit little-endian, mod 2^32 here): the steps it has
 * played, which only a position clear zeroes. False when the record
 * cannot be read. */
static bool kernel_steps (uint32_t counts[3])
{
    unsigned char pos[32];

    if(gfio_rd_bin("cnc/position", pos, sizeof(pos)) < 12)
        return false;
    for(int a = 0; a < 3; a++)
        counts[a] = (uint32_t)pos[4 * a] | (uint32_t)pos[4 * a + 1] << 8 |
                    (uint32_t)pos[4 * a + 2] << 16 | (uint32_t)pos[4 * a + 3] << 24;
    return true;
}

/* The gate before a stream's run request: a run starts only over the
 * bytes that the stream wrote for it.
 *
 * A kernel that reads running gets no request. The bytes went in behind
 * what it plays, and under the live flag it plays them as a continuation
 * or it stops running, which faults the stream (pending_pass,
 * check_kernel_state). A request made anyway can meet the kernel idle
 * after another writer's stop, and start that stop's residue.
 *
 * An underrun or a fault is issue_run's to answer: an underrun drained
 * the ring, and a fault refuses the run.
 *
 * Any other state can start a run, so the ring must hold exactly this
 * run's bytes, none of them played. Between its seek-clears the ring
 * takes only this process's bytes. So the kernel must have processed
 * every byte that the ring took before the run's first byte and none
 * after, and its tally must match this process's count until the tally
 * saturates. Anything else is the residue of a stop another writer made
 * (the cooling engine's safing stop, a halt) after the previous stream
 * ended, motion the core counted that never played, or bytes that are
 * not this process's. A run would replay either from a standstill at the
 * full tick rate.
 *
 * Returns 1 to ask for the run, 0 when the kernel plays (the request
 * waits), and -1 on a fault (flagged): the residue, or a state or a count
 * that cannot be read. Called without gf.lock. */
static int run_gate (uint32_t base, uint32_t written)
{
    char state[16] = "";
    uint32_t processed = 0, took = 0;
    char msg[192];

    if(gfio_rd_attr("cnc/state", state, sizeof(state)) != 0)
        snprintf(msg, sizeof(msg), "gfstream: the kernel state cannot be read at a run start - "
                 "alarming, no run\n");
    else if(strcmp(state, "running") == 0)
        return 0;
    else if(strcmp(state, "underrun") == 0 || strcmp(state, "fault") == 0)
        return 1;
    else if(!kernel_counts(&processed, &took))
        snprintf(msg, sizeof(msg), "gfstream: the kernel byte counts cannot be read at a run "
                 "start - alarming, no run\n");
    else if(processed != base || (took != written && took != UINT32_MAX))
        snprintf(msg, sizeof(msg), "gfstream: the ring holds bytes this run did not write "
                 "(processed %u, run start %u, took %u, written %u) - alarming, no run\n",
                 (unsigned)processed, (unsigned)base, (unsigned)took, (unsigned)written);
    else
        return 1;

    pthread_mutex_lock(&gf.lock);
    bool report = !atomic_exchange(&gf.failed, true);
    pthread_mutex_unlock(&gf.lock);
    if(report) {
        rt_log(msg);
        raise_fault("the kernel's ring did not match this run");
    }
    return -1;
}

/* A new base for the position read-back: the ring holds none of the
 * stream's bytes unplayed, and counts are the kernel's step counters now.
 * Call under gf.lock. */
static void rebase_locked (const uint32_t counts[3])
{
    for(int a = 0; a < 3; a++) {
        gf.base_steps[a] = gf.steps[a];
        gf.base_counts[a] = counts[a];
    }
    gf.base_valid = true;
}

/* A reset's clear that has waited past CLEAR_WAIT_S for the kernel (its
 * state cannot be read, or it still runs) holds every byte a new stream
 * produces behind it: they would ship at whatever later moment the clear
 * runs, a job starting by itself. A stream with bytes waiting there is
 * the stream fault instead, once: the hook alarms, and the next reset
 * drops the bytes. Nothing of the stream has shipped. */
static void clear_overdue (void)
{
    pthread_mutex_lock(&gf.lock);
    bool report = gf.clear_pending && !gf.failed && (gf.streaming || gf.produced > gf.shipped) &&
                  wall_s() - gf.clear_at >= CLEAR_WAIT_S;
    if(report)
        gf.failed = true;
    pthread_mutex_unlock(&gf.lock);
    if(report) {
        rt_log("gfstream: the clear after a reset cannot reach the kernel - no motion, alarming\n");
        raise_fault("the kernel could not be cleared after a reset");
    }
}

/* Kernel-side follow-ups on the shipper's cadence: a mid-motion reset's
 * unplayed residue is dropped once the stop has played out, which holds
 * shipping until it is done (a clear must not eat a new job's bytes), the
 * position read-back the reset owes is taken there, and a run request
 * that met a playing kernel waits on it. The request never
 * starts a run: its stream's bytes went in behind what the kernel played,
 * so they play as a continuation, or the kernel stops running under them,
 * which faults the stream. The request dies with the stream that made
 * it: at the stream's end, with its fault, or with the reset. Returns
 * false when shipping must wait. */
static bool pending_pass (void)
{
    pthread_mutex_lock(&gf.lock);
    bool clear = gf.clear_pending, run = gf.run_pending, active = gf.active;
    uint32_t zeros = gf.zeros;
    /* A failed stream's request goes with the fault: what the ring still
     * holds belongs to the reset, which stops the kernel and clears it. A
     * request whose stream no longer owns bytes in the kernel goes too. */
    if(run && !clear && (gf.failed || !gf.kernel_running))
        gf.run_pending = run = false;
    if(clear && gf.last_lit) {
        /* A stream that a reset ended behind a lit byte still ends dark:
         * one pad tick behind it, the termination rule, whatever the ramp
         * reaches. Written on this thread, so it lands behind every chunk
         * the stream shipped; the clear removes it with the residue. */
        unsigned char dark = 0x00;
        if(gf.dump_fd >= 0 && write(gf.dump_fd, &dark, 1) < 0) { /* debug copy only */ }
        if(active && pulse_write(gf.fd, &dark, 1) < 0)
            rt_log("gfstream: the dark pad after the reset did not land; the stop parks FIRE\n");
        else if(active)
            gf.written++;
        gf.last_lit = false;
    }
    pthread_mutex_unlock(&gf.lock);

    if(!clear && (!active || !run))
        return true;

    char state[16] = "";
    if(active) {
        /* No state, or still playing: the clear waits. */
        if(gfio_rd_attr("cnc/state", state, sizeof(state)) != 0 || strcmp(state, "running") == 0) {
            if(clear)
                clear_overdue();
            return !clear;
        }
    }

    if(clear) {
        /* Idle after the stop: whatever the ramp did not reach is stale
         * motion (and stale fire bits) that must never replay. The null
         * sink took every byte it was given, so it holds no residue, and
         * its counters are the steps it took. */
        bool cleared = !active || lseek(gf.fd, 1, SEEK_SET) >= 0;
        if(!cleared)
            rt_log("gfstream: could not clear the kernel residue after the reset\n");
        uint32_t counts[3] = { 0, 0, 0 };
        bool counted = cleared && (!active || kernel_steps(counts));
        pthread_mutex_lock(&gf.lock);
        if(!active)
            memcpy(counts, gf.steps, sizeof(counts));
        /* A counter zero that landed since the snapshot made the counts
         * stale, and took a base of its own. */
        bool stale = gf.zeros != zeros;
        if(cleared && active)
            gf.written = 0;              /* the clear zeroed the ring's counts */
        /* The read-back a reset owes: the steps counted since the base and
         * not played since then were in the ring, the residue the clear
         * removed. They join the backlog the reset dropped. */
        if(gf.readback == RB_WAIT) {
            if(counted && !stale && gf.base_valid) {
                for(int a = 0; a < 3; a++)
                    gf.unplayed[a] += (gf.steps[a] - gf.base_steps[a]) -
                                      (counts[a] - gf.base_counts[a]);
                gf.readback = RB_DONE;
            } else
                gf.readback = RB_LOST;
        }
        if(counted && !stale)
            rebase_locked(counts);       /* the ring is empty now */
        else if(!stale)
            gf.base_valid = false;
        gf.clear_pending = false;
        atomic_store(&reset_stop, false);
        gf.run_pending = false;
        gf.kernel_running = false;
        gf.power_sent = false;
        dither_reset();
        pthread_mutex_unlock(&gf.lock);
        return true;
    }

    /* A kernel that has stopped running while it owns bytes of the live
     * stream has ended this stream's run, mid-run. An underrun starved
     * it: the bytes behind the pending request were queued behind what
     * the kernel was playing, it consumed them, and the ring is drained.
     * An idle or disabled kernel was stopped by another writer (the
     * cooling engine's safing stop, a halt): the live flag turns a run
     * out of bytes into an underrun, never into idle, so what the ring
     * still holds is that stop's residue, motion the core counted that
     * never played. A fault is the kernel's own. None of them gets a
     * run: a retry or a deferred start would replay the rest of the
     * stream from a standstill at the full tick rate. The rule is
     * check_kernel_state's: alarm; the reset acknowledges the underrun
     * and clears the residue. Re-checked under the lock: a reset that
     * landed since the snapshot has dropped the request and owns the
     * recovery, and a fault that landed since raised its own alarm: one
     * per stream. */
    pthread_mutex_lock(&gf.lock);
    bool ours = gf.run_pending && gf.kernel_running;
    bool report = ours && !gf.failed;
    if(ours) {
        gf.run_pending = false;
        gf.failed = true;
    }
    pthread_mutex_unlock(&gf.lock);
    if(report) {
        char msg[80];
        snprintf(msg, sizeof(msg), "gfstream: kernel %s under a pending run - alarming\n", state);
        rt_log(msg);
        raise_fault("the kernel stopped under a pending run");
    }
    return true;
}

static void ship_pass (void)
{
    static unsigned char chunk[SHIP_CHUNK];

    /* A waiting run request or a residue clear first; a clear holds
     * shipping. */
    if(!pending_pass())
        return;

    pthread_mutex_lock(&gf.lock);

    if(gf.failed || gf.suspended) {
        /* A faulted stream still ends dark: one pad tick behind the last
         * lit byte it shipped, so the kernel's queue ends with FIRE clear
         * whatever the ramp reaches; the end-of-data backstop covers a
         * pad that does not land. */
        if(gf.failed && gf.last_lit) {
            unsigned char dark = 0x00;
            if(gf.dump_fd >= 0 && write(gf.dump_fd, &dark, 1) < 0) { /* debug copy only */ }
            if(gf.active && pulse_write(gf.fd, &dark, 1) < 0)
                rt_log("gfstream: the dark pad after the fault did not land; the end-of-data backstop covers it\n");
            else if(gf.active)
                gf.written++;
            gf.last_lit = false;
            gf.cur_fire = false;
        }
        pthread_mutex_unlock(&gf.lock);
        return;
    }

    /* The fire gate, sampled once per pass. On its falling edge the fire
     * state in flight and every queued fire-on are cleared: the bytes
     * from here on ship dark, and fire returns only once the core
     * asserts it again (the first segment after a hold does), never
     * because the gate rose. */
    bool gate = atomic_load(&fire_gate);
    if(gate != gf.gate_seen) {
        gf.gate_seen = gate;
        if(!gate) {
            gf.cur_fire = false;
            for(uint32_t i = gf.lev_head; i != gf.lev_tail; i++)
                gf.lev[i & LEV_MASK].fire = false;
            dither_reset();
        }
    }

    bool streaming = gf.streaming;
    uint64_t backlog = gf.produced > gf.shipped ? gf.produced - gf.shipped : 0;
    /* What a fresh stream's preload found and shipped, for the log: 0 no
     * count read this pass, 1 read, -1 the counts could not be read. */
    int preload_read = 0;
    uint32_t preload_held = 0, preload_pads = 0;

    if(!streaming && backlog == 0) {
        /* stream finished: tell the kernel the next end-of-data is normal */
        if(gf.kernel_running) {
            if(gf.last_lit) {
                /* Termination per the UAPI: a stream's last bytes must
                 * carry FIRE clear - the end-of-data backstop is the
                 * underrun safety net, never the normal path. If the
                 * final shipped byte fired, close the run with one
                 * dark pad tick. */
                unsigned char dark = 0x00;
                if(gf.dump_fd >= 0 && write(gf.dump_fd, &dark, 1) < 0) { /* debug copy only */ }
                /* Under gf.lock, as the fault's and the reset's pads
                 * are (the file's head): a full ring at a stream's end is
                 * a kernel that stopped consuming, and the end-of-data
                 * backstop still lands if this does not. */
                if(gf.active && pulse_write(gf.fd, &dark, 1) < 0) {
                    char msg[96];
                    snprintf(msg, sizeof(msg), "gfstream: the dark pad did not land (%s); the "
                             "end-of-data backstop covers it\n", strerror(errno));
                    rt_log(msg);
                } else if(gf.active)
                    gf.written++;
                gf.shipped++;
                gf.produced = gf.shipped;
                gf.cur_fire = false;
                gf.last_lit = false;
            }
            if(gf.active)
                gfio_wr_attr("cnc/streaming", "0");
            gf.live_flag = false;
            gf.kernel_running = false;   /* kernel drains the queue and idles */
            /* The run request dies with its stream. The kernel plays the
             * stream's bytes as a continuation of what it was playing, or
             * a stop another writer made ends its run, whose residue the
             * next run start's gate finds. */
            gf.run_pending = false;
            gf.power_sent = false;       /* the next run resets the duty */
            dither_reset();
            gf.hold_pending = true;
            gf.hold_poll_at = wall_s() + 0.1;
        }
        /* Motors keep run current until the kernel has actually played out
         * its queue (the decel tail lives there); then the drop to hold is
         * owed. The protocol thread writes it (gf_stream_hold_take): this
         * thread runs at real-time priority and takes no PIC write, and
         * the run currents of the next start are written there too. */
        if(gf.hold_pending && wall_s() >= gf.hold_poll_at) {
            char state[16] = "";
            if(!gf.active) {
                /* The null sink has no queue to drain: the drop is owed
                 * all the same, so GFSINK_ATTR_LOG shows it. */
                gf.hold_due = true;
                gf.hold_pending = false;
            } else if(gfio_rd_attr("cnc/state", state, sizeof(state)) == 0 &&
                       strcmp(state, "idle") == 0) {
                gf.hold_due = true;
                gf.hold_pending = false;
            } else
                gf.hold_poll_at = wall_s() + 0.1;
        }
        pthread_mutex_unlock(&gf.lock);
        return;
    }

    /* Wall-clock due index: keep the kernel exactly depth ahead of real
     * time. Until the first ship, ship_t0 anchors the stream to the wall. */
    if(gf.shipped == 0 || !gf.kernel_running) {
        if(backlog < (streaming ? gf.depth : 1)) {  /* wait for the preload */
            pthread_mutex_unlock(&gf.lock);
            return;
        }
        /* A fresh stream's preload fills the kernel's queue to one depth,
         * and no further. A kernel that still plays the last stream's
         * tail holds part of that depth already (the bytes the ring took
         * less the bytes the kernel has processed), so that many of the
         * leading pad slots are skipped: they hold no step and no laser
         * event, since every event of the stream maps at or past its
         * base, one depth in. At least one pad ships, so the stream owns
         * bytes in the kernel from this pass on. A count that cannot be
         * read, or an empty queue, ships the whole depth; the run gate
         * below still judges what the ring holds. The count is read with
         * gf.lock released (the read is a transaction with the pulse
         * engine, and the producer needs the lock); a reset, a fault or a
         * handover that lands under it ends the pass, and the next one
         * starts over. */
        if(gf.shipped == 0 && gf.active && gf.depth > 1) {
            uint32_t written = gf.written, processed = 0, took = 0;
            pthread_mutex_unlock(&gf.lock);
            bool counted = kernel_counts(&processed, &took);
            pthread_mutex_lock(&gf.lock);
            if(gf.failed || gf.suspended || gf.clear_pending || gf.shipped != 0 ||
               gf.written != written || gf.produced < gf.depth) {
                pthread_mutex_unlock(&gf.lock);
                return;
            }
            if(counted) {
                uint32_t held = written - processed;
                gf.shipped = held < gf.depth ? held : gf.depth - 1;
                preload_held = held;
            }
            preload_read = counted ? 1 : -1;
            preload_pads = gf.depth - (uint32_t)gf.shipped;
            streaming = gf.streaming;
        }
        gf.ship_t0 = wall_s();
    }

    uint64_t due = (uint64_t)((wall_s() - gf.ship_t0) * gf.rate) + gf.depth;
    bool start_run = false;

    while(gf.shipped < due && (streaming || gf.shipped < gf.produced)) {
        uint32_t n = 0, chunk_steps[3] = { 0, 0, 0 };

        /* Up to 2 bytes per tick (power byte + tick byte). */
        while(n < SHIP_CHUNK - 1 && gf.shipped < due &&
               (streaming || gf.shipped < gf.produced)) {
            /* Apply the laser transitions this tick reaches, coalesced
             * to ONE power byte (the script drops back-to-back power
             * bytes; the tick byte below always follows it). A power
             * byte also MUST lead every kernel run (!power_sent): the
             * run start resets the hardware duty to zero, and only a
             * power byte ahead of the first fire bit makes the first
             * fire bits play at their power. Power bytes cost no
             * machine tick, so insertions leave the due math
             * untouched. */
            bool due_ev = false;
            uint8_t ev_power = gf.cur_power;
            while(gf.lev_head != gf.lev_tail &&
                   gf.lev[gf.lev_head & LEV_MASK].idx <= gf.shipped) {
                struct laser_ev *e = &gf.lev[gf.lev_head & LEV_MASK];
                ev_power = e->power;
                gf.cur_fire = e->fire;
                gf.lev_head++;
                due_ev = true;
            }
            if(due_ev && !gf.cur_fire)
                dither_reset();
            if(gf.dith_period) {
                /* Density model: the duty is pinned at full and sent
                 * once per run, and the level rides the FIRE bits
                 * below - so a level change costs no stream byte at
                 * all, and never a second power byte the script would
                 * drop. */
                gf.cur_power = ev_power;
                if(!gf.power_sent) {
                    gf.power_sent = true;
                    chunk[n++] = 0x80 | GF_PWM_PERIOD;
                }
            } else if((due_ev && ev_power != gf.cur_power) || !gf.power_sent) {
                gf.cur_power = ev_power;
                gf.power_sent = true;
                chunk[n++] = 0x80 | gf.cur_power;
            }

            uint32_t slot = gf.shipped & RING_MASK;
            uint8_t b = gf.ring[slot];
            gf.ring[slot] = 0;           /* re-zero for the next lap */
            /* The core's fire request, masked three times, never sourced:
             * the gate (armed window and cooling verdict) withholds it as
             * permission, the producer's covered cursor withholds it from a
             * slot the producer has not reached (a producer kept off the
             * CPU past the lead and the depth: the head may have stopped
             * there, and the clamp faults at its first late event), and the
             * density model withholds ticks of it as dose. Emission stays
             * exactly where the core commanded it. */
            bool covered = gf.shipped < atomic_load_explicit(&gf.covered, memory_order_acquire);
            if(gf.cur_fire && gate && covered && (!gf.dith_period || dither_tick())) {
                b |= 0x10;
                lit_shipped++;
            }
            gf.last_lit = (b & 0x10) != 0;
            tick_steps(chunk_steps, b);
            chunk[n++] = b;
            gf.shipped++;
        }
        if(n == 0)
            break;
        /* The bytes are the kernel's from here: a reset that lands under
         * the write below then stops the kernel and clears the ring
         * residue, run or no run yet. */
        bool first = !gf.kernel_running;
        gf.kernel_running = true;
        if(first)
            gf.run_base = gf.written;    /* what the ring took before this run */
        int fd = gf.fd, dump_fd = gf.dump_fd;
        bool active = gf.active;
        double run_s = wall_s() - gf.ship_t0;
        /* The write and its back-off run without gf.lock: the producer
         * keeps mapping events at wall pace behind a full ring, the fault
         * poll keeps its cadence, and a reset can drop the backlog. */
        pthread_mutex_unlock(&gf.lock);
        if(dump_fd >= 0 && write(dump_fd, chunk, n) < 0) { /* debug copy only */ }
        int wrc = sink_write(active, fd, chunk, n, run_s);
        pthread_mutex_lock(&gf.lock);
        if(wrc < 0) {
            char msg[96];
            snprintf(msg, sizeof(msg), "gfstream: pulse write failed: %s\n",
                     strerror(errno));
            rt_log(msg);
            gf.failed = true;
            raise_fault("a step write to the kernel failed");
            /* Part of the chunk can have landed, uncounted: the steps no
             * longer tell what the ring holds. */
            gf.base_valid = false;
            if(gf.readback == RB_WAIT)
                gf.readback = RB_LOST;
            break;
        }
        if(active)
            gf.written += n;             /* the ring took the chunk */
        for(int a = 0; a < 3; a++)
            gf.steps[a] += chunk_steps[a];
        if(gf.failed || gf.suspended || gf.clear_pending)
            break;                      /* a fault or a reset landed under the write */
        if(first)
            start_run = true;
        /* The live flag, once a chunk of a stream that has more to give
         * is in the ring and the flag is not set: from here an end of
         * data is this stream starved. For a run's first chunk that is
         * this pass; a stream that takes over bytes shipped with no flag
         * (the last stream ended with nothing more to give, and this one
         * started before the shipper ended it) gets the flag at its own
         * first chunk. Written before the chunk, the flag would turn the
         * last stream's normal end, reached ahead of it, into an
         * underrun. Under gf.lock, and only for a stream that has met no
         * fault, reset or handover (the break above): a 1 written after
         * a reset's 0 would stand at an idle kernel, and the next
         * holder's run would end in an underrun. */
        if(active && !gf.live_flag && (gf.streaming || gf.shipped < gf.produced)) {
            gfio_wr_attr("cnc/streaming", "1");
            gf.live_flag = true;
        }
        streaming = gf.streaming;
    }

    uint32_t base = gf.run_base, written = gf.written;
    pthread_mutex_unlock(&gf.lock);

    /* The preload's line goes out through the shipper's own path
     * (rt_log), ahead of the run request: the count read at the debug
     * level only (the level is read without a lock), a count that cannot
     * be read always. */
    if(preload_read < 0 || (preload_read > 0 && fflog_level() >= LOG_DEBUG)) {
        char msg[128];
        if(preload_read > 0)
            snprintf(msg, sizeof(msg), "gfstream: preload: the kernel held %u bytes; %u pads "
                     "shipped of a depth of %u\n", (unsigned)preload_held, (unsigned)preload_pads,
                     (unsigned)gf.depth);
        else
            snprintf(msg, sizeof(msg), "gfstream: preload: the kernel's byte counts cannot be "
                     "read; the whole depth shipped (%u pads)\n", (unsigned)preload_pads);
        rt_log(msg);
    }

    /* A reset that landed since the chunk has ordered the kernel stopped
     * and the ring cleared: issue_run makes no run request behind it. */
    if(start_run && gf.active && !gf.failed) {
        int rc = run_gate(base, written);
        if(rc > 0)
            rc = issue_run();
        if(rc == 0) {
            /* The kernel plays: the stream's bytes went in behind what it
             * plays, and the request waits on it (pending_pass) until the
             * stream ends. kernel_running stays set: the shipped bytes are
             * the kernel's now, one way or the other. */
            pthread_mutex_lock(&gf.lock);
            gf.run_pending = true;
            pthread_mutex_unlock(&gf.lock);
        } else if(rc == 2) {
            /* Idle with nothing queued right after a write: the bytes
             * just shipped are no longer in the kernel. It played them
             * as a continuation of the previous tail and ran out (the
             * underrun the retry acknowledged is then this stream's), or
             * the ring was cleared under us. The motion the core counted
             * no longer matches the machine: a fault, as an underrun
             * under a live stream is. The reset clears what is left. */
            pthread_mutex_lock(&gf.lock);
            bool report = !atomic_exchange(&gf.failed, true);
            pthread_mutex_unlock(&gf.lock);
            if(report) {
                rt_log("gfstream: the run start found the stream's bytes gone - alarming\n");
                raise_fault("the run's bytes were gone at its start");
            }
        }
    }
}

/* Mid-run fault detection at the shipper's cadence: the ring accepting
 * writes says nothing about playback, so a starve or a stepper-driver
 * fault would otherwise leave the sender planning and counting against
 * a motionless gantry until the NEXT run start. A stop another writer
 * made (the cooling engine's safing stop, a halt) is the same: the live
 * flag turns a run out of bytes into an underrun, never into idle, so a
 * kernel that reads anything but running while it owns bytes of the
 * live stream has ended this stream's run, and what the ring still
 * holds is motion the core counted that never played. cnc/state is
 * cheap to read (free is the attr the UAPI forbids polling); read
 * outside gf.lock.
 * driver.c turns the fault flag into disarm + anchor invalidation +
 * alarm on the protocol thread. */
static void check_kernel_state (void)
{
    bool running;

    pthread_mutex_lock(&gf.lock);
    running = gf.active && gf.kernel_running && !gf.failed && !gf.suspended;
    pthread_mutex_unlock(&gf.lock);
    if(!running)
        return;

    char state[16] = "";
    if(gfio_rd_attr("cnc/state", state, sizeof(state)) != 0)
        return;
    if(strcmp(state, "running") != 0) {
        /* A fault that landed since the snapshot raised its own alarm. */
        pthread_mutex_lock(&gf.lock);
        bool report = !atomic_exchange(&gf.failed, true);
        pthread_mutex_unlock(&gf.lock);
        if(report) {
            char msg[64];
            snprintf(msg, sizeof(msg), "gfstream: kernel %s mid-run - alarming\n", state);
            rt_log(msg);
            raise_fault("the kernel stopped mid-run");
        }
    }
}

static void *shipper_thread (void *arg)
{
    (void)arg;

    /* Soft real time for the feeder per the UAPI recommendation; fall back
     * silently to normal scheduling without privileges. */
    struct sched_param sp = { .sched_priority = SCHED_PRIO_SHIPPER };
    if(pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp) != 0)
        rt_log("gfstream: shipper SCHED_FIFO unavailable, using default scheduling\n");

    while(!quit) {
        ship_pass();
        check_kernel_state();
        sleep_ns(SHIP_PERIOD_NS);
    }

    return NULL;
}

/* --- reset / fault / lifecycle ------------------------------------------- */

/* Drop the unshipped backlog. The producer writes each step byte into a
 * ring slot ahead of the ship cursor, and only the ship zeroes a slot,
 * so a dropped slot would keep its byte for whichever later stream
 * reaches that index: a step in an old direction that no event of that
 * stream asked for. The drop zeroes the slots it drops, and adds their
 * steps to `dropped` when the caller gives it. Call under gf.lock. */
static void drop_backlog_locked (uint32_t dropped[3])
{
    for(uint64_t i = gf.shipped; i < gf.produced; i++) {
        if(dropped)
            tick_steps(dropped, gf.ring[i & RING_MASK]);
        gf.ring[i & RING_MASK] = 0;
    }
    gf.produced = gf.shipped;
}

void gf_stream_reset (void)
{
    /* Soft reset. Two cases:
     * - the reset ends a live stream. The core went idle under the reset
     *   (gf_stream_go_idle with the reset set, as mc_reset does for every
     *   reset during motion, also right after the core's own idle ended
     *   the stream), or the stream is still live. The core produces no
     *   deceleration of its own, so the unshipped backlog drops and the
     *   KERNEL decelerates (cnc/stop ramps down at
     *   ramp_rate): nothing slams mechanically. The shipped bytes that the
     *   ramp does not reach stay in the kernel ring and would replay at the
     *   start of the NEXT run, stale motion in an old direction: they are
     *   cleared once the kernel is idle (pending_pass), and a stream that
     *   shipped a lit last byte gets its dark pad first. After an idle
     *   under the reset the stop goes to the kernel whether or not the run
     *   is still the stream's: the shipper can end the stream between the
     *   core's idle and the reset while the kernel still plays it, and a
     *   stop at an idle kernel has no effect. The core counted every step
     *   it produced, so the reset owes it the steps that never played: the
     *   one it counted for a pulse start that never came, the backlog it
     *   drops, and the residue that the clear removes, read back from the
     *   kernel's counters once the ramp has ended (gf_stream_readback). A
     *   stream still live with no idle under the reset gets the stop only
     *   while its run is the kernel's, and no read-back: its producer can
     *   still be armed.
     * - the stream ended before the reset and no idle under the reset
     *   marked it (the core goes idle under a reset only in a motion
     *   state). A kernel that still plays is playing that stream's tail,
     *   up to one queue depth of motion the core has counted. The shipper
     *   can still hold the last of it unshipped, or have shipped it with
     *   the run request still to come. A reset stops whatever plays or
     *   would play, so this reset gets the same backlog drop, stop, clear
     *   and read-back as a reset during motion, with no step owed for a
     *   pulse start. A kernel state that cannot be read is taken as
     *   playing: the same stop, clear and read-back, and a read-back that
     *   then cannot be made is the stream fault (gf_stream_readback). A
     *   kernel that reads idle or disabled has nothing playing, and the
     *   shipper's end-of-stream logic finishes as it always does. A
     *   device handed to another process is not the engine's to stop.
     * - the kernel reads underrun or fault while the engine still owns a
     *   stream there (live, ended under the reset, unshipped, or shipped
     *   and not yet ended by the shipper). The kernel stopped dead or
     *   faulted under bytes the core counted, and the shipper has not
     *   seen it yet. The counters are not to be trusted, and the stop
     *   below would acknowledge an underrun: the reset raises the stream
     *   fault itself (the hook alarms and drops the reference), reads
     *   nothing back (the read-back answers that the position cannot be
     *   read back, and the sender is told so), and stops and clears as
     *   it does after any fault.
     * A stream fault (an underrun, a kernel fault, a refused run, a write
     * error, a ring overflow) ended the run and alarmed the core. The reset
     * is the operator's acknowledgment of the alarm: stop and re-arm the
     * kernel, clear what the ring still holds once it is idle, and arm the
     * producer again, so an unlock restores a controller that moves. The
     * homing anchor stays invalid (the position is not trusted until a
     * re-home), it owes no read-back, and the alarm path has locked the
     * latch already.
     * The sysfs writes happen after the lock is dropped: the shipper needs
     * it every 10 ms. The null sink logs them (GFSINK_ATTR_LOG). */
    bool stop_kernel = false, acknowledged = false, pad = false, raised = false;

    /* What the kernel does now, read before the lock: the shipper needs
     * the lock, and a tail that ends between this read and the stop
     * leaves a stop with no effect and a clear of an empty ring. A state
     * that cannot be read is taken as playing. */
    bool playing = false, broken = false;
    char state[16] = "";
    if(gf.active) {
        if(gfio_rd_attr("cnc/state", state, sizeof(state)) != 0) {
            state[0] = '\0';
            playing = true;
        } else {
            playing = strcmp(state, "running") == 0;
            broken = strcmp(state, "underrun") == 0 || strcmp(state, "fault") == 0;
        }
    }

    pthread_mutex_lock(&gf.lock);
    bool killed = gf.killed;
    bool clear_was_pending = gf.clear_pending;
    gf.killed = false;
    gf.readback = RB_NONE;
    gf.readback_at_rest = false;
    /* An underrun or a fault under a stream the engine still owns, which
     * the shipper has not seen: the stream fault, raised here. */
    if(broken && !gf.suspended && !gf.failed &&
       (gf.streaming || killed || gf.produced > gf.shipped || gf.kernel_running)) {
        gf.failed = true;
        raised = true;
    }
    /* An ended stream's tail: what the kernel still plays, what the
     * shipper has not shipped yet, and bytes the engine still owns in the
     * kernel (shipped, with the shipper's run request for them still to
     * come: no request is made behind this reset's stop, issue_run). */
    bool tail = !gf.suspended && !gf.streaming && !killed &&
                (playing || gf.produced > gf.shipped || gf.kernel_running);
    if(gf.streaming || killed || tail) {
        uint32_t dropped[3] = { 0, 0, 0 };
        if(killed)
            tick_steps(dropped, gf.kill_step);
        drop_backlog_locked(dropped);
        gf.streaming = false;
        gf.lev_head = gf.lev_tail;   /* unshipped laser transitions die with the backlog */
        gf.cur_fire = false;
        gf.want_fire = false;        /* nothing re-asserts fire after an abort */
        gf.power_sent = false;
        dither_reset();
        if(killed || tail || gf.kernel_running) {
            stop_kernel = true;
            gf.kernel_running = false;
            gf.run_pending = false;
            gf.clear_pending = true;
            gf.hold_pending = true;
            gf.hold_poll_at = wall_s() + 0.2;
            pad = gf.last_lit;       /* the shipper ends the stream dark (pending_pass) */
        }
        if((killed || tail) && !gf.failed) {
            memcpy(gf.unplayed, dropped, sizeof(dropped));
            gf.readback = gf.base_valid ? RB_WAIT : RB_LOST;
            gf.readback_at_rest = tail;
        }
    }
    if(gf.failed) {
        if(gf.active)
            stop_kernel = true;
        acknowledged = true;
        gf.failed = false;
        gf.kernel_running = false;
        gf.run_pending = false;
        gf.clear_pending = true;
        /* The fault left the motors at run current: the hold drop is owed
         * once the kernel reads idle, as at a stream's end. */
        gf.hold_pending = true;
        gf.hold_poll_at = wall_s() + 0.2;
        drop_backlog_locked(NULL);
        gf.streaming = false;
        gf.lev_head = gf.lev_tail;
        gf.cur_fire = false;
        gf.want_fire = false;
        gf.power_sent = false;
        dither_reset();
    }
    /* The stream fault this reset raised: the position the core holds is
     * one that cannot be read back, and the protocol thread says so
     * (gf_stream_readback answers -1). */
    if(raised)
        gf.readback = RB_LOST;
    gf.last_lit = pad;
    if(stop_kernel)
        gf.live_flag = false;
    if(gf.clear_pending) {
        if(!clear_was_pending)
            gf.clear_at = wall_s();
        atomic_store(&reset_stop, true);
    }
    pthread_mutex_unlock(&gf.lock);

    if(stop_kernel) {
        /* Under the lock the shipper's run request is made under: a
         * request is ahead of this stop, or is not made (issue_run). The
         * live flag's 0 goes first: a ramp that runs out of bytes after
         * the stop then ends at idle, not in an underrun that the next
         * run start would take for a lost position. */
        pthread_mutex_lock(&latch_mx);
        gfio_wr_attr("cnc/streaming", "0");
        gfio_wr_attr("cnc/stop", "1");
        pthread_mutex_unlock(&latch_mx);
    }
    if(raised) {
        char msg[96];
        snprintf(msg, sizeof(msg), "gfstream: kernel %s at a reset - alarming, position untrusted\n",
                 state);
        rt_log(msg);
        raise_fault("the kernel stopped under a reset");
    } else if(acknowledged) {
        /* A latch write that failed is reported again after the
         * acknowledgment: the next failure is a new episode. */
        pthread_mutex_lock(&latch_mx);
        latch_fail_reported = false;
        pthread_mutex_unlock(&latch_mx);
        rt_log("gfstream: fault acknowledged by the reset; the stream is armed again\n");
    }
}

/* The wait polls at this period: the shipper's clear lands on its 10 ms
 * cadence once the ramp has ended. */
#define READBACK_POLL_NS 2000000L       /* 2 ms */

int gf_stream_readback (int32_t steps[3], uint32_t wait_ms)
{
    double end = wall_s() + (double)wait_ms / 1000.0;

    for(;;) {
        pthread_mutex_lock(&gf.lock);
        int rb = gf.readback;
        if(rb != RB_WAIT || wall_s() >= end) {
            /* Taken once: a clear that lands after the wait has ended
             * only takes its new base. */
            if(rb == RB_DONE)
                for(int a = 0; a < 3; a++)
                    steps[a] = (int32_t)gf.unplayed[a];
            gf.readback = RB_NONE;
            bool at_rest = gf.readback_at_rest;
            gf.readback_at_rest = false;
            pthread_mutex_unlock(&gf.lock);
            int rc = rb == RB_NONE ? 0 : rb == RB_DONE ? 1 : -1;
            /* A reset during motion that cannot be read back is the
             * core's to answer: it counts its position lost. A reset at
             * rest left the core sure of a position that the stopped tail
             * never reached, so a tail that cannot be read back is a
             * stream fault: the hook alarms and drops the reference. */
            if(rc < 0 && at_rest) {
                rt_log("gfstream: the tail a reset stopped cannot be read back - "
                       "alarming, position untrusted\n");
                raise_fault("the position a reset stopped at cannot be read back");
            }
            return rc;
        }
        pthread_mutex_unlock(&gf.lock);
        sleep_ns(READBACK_POLL_NS);
    }
}

bool gf_stream_fault_take (void)
{
    return atomic_exchange(&fault_flag, false);
}

const char *gf_stream_fault_cause (void)
{
    return atomic_exchange(&fault_cause, NULL);
}

uint8_t gf_stream_clamp_take (void)
{
    uint8_t late = atomic_exchange(&late_flags, 0);
    /* A run the shipper restarted after an underrun: the counters prove
     * nothing, and the reference goes here, on the protocol thread, not
     * on the shipper. */
    if(late & GF_UNTRUSTED)
        gfhome_invalidate();
    return late;
}

/* The hold drop the shipper found owed, taken on the protocol thread. A
 * stream's start (gf_stream_wakeup) and a handover (gf_stream_suspend),
 * both on this thread, clear it, so a drop is never taken over a start's
 * run currents or into a device another process holds. Lock-free: every
 * protocol pass asks. */
bool gf_stream_hold_take (void)
{
    return atomic_exchange(&gf.hold_due, false);
}

void gf_stream_clear_position (void)
{
    pthread_mutex_lock(&gf.lock);
    if(gf.active && gf.fd >= 0) {
        /* Zero the kernel position counters. A home ends at an idle
         * kernel, with none of the stream's bytes unplayed: a new base
         * for the read-back. A clear that does not take leaves none. */
        static const uint32_t zero[3] = { 0, 0, 0 };
        gf.zeros++;
        if(lseek(gf.fd, 2, SEEK_SET) >= 0)
            rebase_locked(zero);
        else
            gf.base_valid = false;
    }
    pthread_mutex_unlock(&gf.lock);
}

/* A new base at a takeover of the device: a clear that took leaves the
 * ring empty (the kernel refuses a clear while it runs), so the kernel's
 * counters then hold every step of the stream. A clear that did not take,
 * or counters that cannot be read, leave no base: a read-back owed before
 * the next clear or counter zero then fails. Called without gf.lock. */
static void rebase_at_takeover (bool emptied)
{
    uint32_t counts[3] = { 0, 0, 0 };
    bool ok = emptied && kernel_steps(counts);

    pthread_mutex_lock(&gf.lock);
    if(ok)
        rebase_locked(counts);
    else
        gf.base_valid = false;
    pthread_mutex_unlock(&gf.lock);
}

bool gf_stream_suspend (void)
{
    if(!gf.active) {
        /* The null sink has no device to hand over, and records the
         * handover all the same: a reset during the session finds the
         * device another process's, as it does on the machine, and an
         * owed hold drop is written before it, as there. */
        pthread_mutex_lock(&gf.lock);
        gf.suspended = true;
        bool drop = gf.hold_pending || gf.hold_due;
        gf.hold_pending = false;
        gf.hold_due = false;
        pthread_mutex_unlock(&gf.lock);
        if(drop)
            gfio_currents_hold();
        return true;
    }

    bool idle, drop_hold = false, closed = false;

    pthread_mutex_lock(&gf.lock);
    /* A pending residue clear must land before the device changes hands:
     * stale bytes would replay in the other holder's first run. */
    idle = !gf.streaming && !gf.kernel_running && !gf.clear_pending &&
            gf.produced == gf.shipped;
    if(idle) {
        /* The kernel may still be playing out its queue (the decel tail
         * lives there); closing a flock'd fd mid-program is an emergency
         * stop, so hand over only from a truly idle device. */
        char state[16] = "";
        idle = gfio_rd_attr("cnc/state", state, sizeof(state)) == 0 &&
                strcmp(state, "idle") == 0;
    }
    if(idle) {
        if(gf.hold_pending || gf.hold_due) {
            drop_hold = true;
            gf.hold_pending = false;
            gf.hold_due = false;
        }
        gf.suspended = true;
        /* Under the broker the device stays open across the handover
         * (the homing runner inherits the same description through its
         * environment); the producer is gated by the suspended flag.
         * Standalone, the close is the handover. */
        if(!gfio_pulse_inherited()) {
            close(gf.fd);
            gf.fd = -1;
            closed = true;
        }
    }
    pthread_mutex_unlock(&gf.lock);

    if(drop_hold)
        gfio_currents_hold();   /* PIC-SPI: never under gf.lock */

    /* Standalone, the close was the final close of the pulse device and
     * the kernel relocked the latch on it: a lock this process made. */
    if(closed) {
        pthread_mutex_lock(&latch_mx);
        latch_locked_by_us = true;
        latch_log("lock");
        pthread_mutex_unlock(&latch_mx);
    }

    return idle;
}

/* The 40 V motor rail tolerates a clean power-up but not a fast off/on
 * bounce: re-enabling within ~tens of ms of the previous drop can leave
 * the supply folded back, where the SDMA stream plays and counts
 * normally while the motors produce no torque or stall mid-move. A
 * standalone takeover (no broker) that finds the rail off (the device
 * disabled, or a state that cannot be read) waits out a settle period
 * before the enable that follows powers it up. A rail that is up is left
 * up: an off period there would be the bounce itself. Under forgectrl's
 * broker the rail is the daemon's and this never runs.
 * Conf key: rail_settle_s (seconds, 0 disables; standalone only). */
#define RAIL_SETTLE_S_DEFAULT 2.5f

static void rail_settle (void)
{
    float s = gfio_conf_read_float("rail_settle_s", RAIL_SETTLE_S_DEFAULT);
    if(s <= 0.0f)
        return;
    char state[16] = "";
    if(gfio_rd_attr("cnc/state", state, sizeof(state)) == 0 && strcmp(state, "disabled") != 0)
        return;
    fflog(LOG_INFO, "gfstream: settling motor rail for %.1f s", s);
    for(double end = wall_s() + (double)s; wall_s() < end; )
        sleep_ns(50000000);
}

/* The machine tick, and with it the kernel stop ramp: the ramp is Hz/s
 * of tick frequency, so it follows the tick to keep a controlled stop
 * over the same distance at every mode (glowforge_io.h). */
static bool apply_tick (void)
{
    char val[16];
    snprintf(val, sizeof(val), "%u", gf.rate);
    bool ok = gfio_wr_attr("cnc/step_freq", val) == 0;
    snprintf(val, sizeof(val), "%u", gfio_xy_ramp_for_tick(gf.rate));
    if(gfio_wr_attr("cnc/ramp_rate", val) != 0)
        fflog(LOG_WARNING, "gfstream: cannot set ramp_rate %s", val);
    return ok;
}

bool gf_stream_resume (void)
{
    if(!gf.active) {
        pthread_mutex_lock(&gf.lock);
        gf.suspended = false;
        pthread_mutex_unlock(&gf.lock);
        return true;
    }

    int fd;
    if(gfio_pulse_inherited()) {
        /* Broker: we kept the fd across the handover and the device
         * never closed - the rail never dropped, so there is nothing
         * to settle. */
        fd = gf.fd;
    } else {
        /* The previous owner has exited but its fd close can lag; take
         * the lock non-blocking with a short retry so the protocol
         * thread never hangs here. */
        fd = -1;
        for(int tries = 0; fd < 0 && tries < 50; tries++) {
            if((fd = gfio_open_pulse_dev_nb(gf.dev)) < 0)
                sleep_ns(100000000);   /* 100 ms */
        }
        if(fd < 0) {
            fflog(LOG_ERR, "gfstream: cannot reacquire %s", gf.dev);
            return false;
        }
    }

    /* All of the following runs outside gf.lock: gf.suspended keeps the
     * shipper out until the final state swap, and rail_settle alone is
     * seconds - a SCHED_FIFO thread must never wait on that. */

    /* Standalone, a rail the exiting session left off settles before the
     * enable below powers it up (rail_settle). */
    if(!gfio_pulse_inherited())
        rail_settle();

    /* The homing session reconfigured the machine; re-apply the full
     * analog config and stream state exactly as at init. The latch is
     * locked first, through the process's one writer; a lock that does
     * not take is a lost device, and so is a stepper driver configuration
     * that does not take (the drivers would run at the session's mode
     * under this controller's scale). */
    bool ok = gf_stream_laser_latch(true);
    bool config_ok = gfio_analog_config();
    ok = config_ok && ok;
    ok = apply_tick() && ok;
    bool emptied = lseek(fd, 1, SEEK_SET) >= 0;   /* clear pulse data + byte counters */
    gfio_wr_attr("cnc/stop", "1");    /* ack a stale underrun if latched */
    gfio_wr_attr("cnc/streaming", "0");   /* and a stale stream flag with it */
    if(!gfio_pulse_inherited())
        gfio_wr_attr("cnc/enable", "1");  /* standalone: steppers on; under the broker the rail is forgectrl's */
    /* The session moved the machine with bytes that were not the stream's
     * and can have zeroed the counters. */
    rebase_at_takeover(emptied);

    pthread_mutex_lock(&gf.lock);
    gf.fd = fd;
    gf.killed = false;
    gf.kill_step = 0;
    gf.readback = RB_NONE;
    gf.produced = gf.shipped = 0;
    /* The clear above zeroed the ring's counts. A clear that did not take
     * shows at the next run start's gate. */
    gf.written = 0;
    gf.live_flag = false;
    atomic_store(&reset_stop, false);
    gf.streaming = false;
    gf.kernel_running = false;
    gf.hold_pending = false;
    gf.hold_due = false;
    gf.failed = false;
    /* A configuration that did not take stays refused past the session's
     * alarm: the next start writes it again and does not stream until it
     * takes (gf_stream_wakeup). */
    gf.config_pending = !config_ok;
    gf.suspended = false;
    gf.lev_head = gf.lev_tail;
    gf.cur_power = 0;
    gf.cur_fire = false;
    gf.last_lit = false;
    gf.power_sent = false;
    dither_reset();
    pthread_mutex_unlock(&gf.lock);

    if(!ok)
        fflog(LOG_ERR, "gfstream: cannot restore the latch lock, the stepper drivers' configuration "
              "or step_freq");

    return ok;
}

/* The device's configuration at the controller's start, each part of
 * which the start needs: the laser latch locked (glowforge_laser.c unlocks
 * it only inside an operator-armed job window), through the process's one
 * writer; the full factory analog configuration (modes, decay, motor
 * lock, hold currents), since drivers left at another holder's mode would
 * step under this controller's scale; and the machine tick. NULL when all
 * three took, else what did not: the controller does not start. */
static const char *start_config (void)
{
    if(!gf_stream_laser_latch(true))
        return "cannot lock the laser latch";
    if(!gfio_analog_config())
        return "the stepper drivers' configuration did not take";
    if(!apply_tick())
        return "cannot set step_freq";
    return NULL;
}

/* gf.lock and latch_mx are contended by the SCHED_FIFO shipper against
 * normal-priority threads on a uniprocessor (latch_mx is held across the
 * latch writer's retry sleeps): priority inheritance bounds the inversion
 * when a preempted holder blocks the shipper. Rebuilt at init, before any
 * user of either lock runs. */
static void stream_locks_init (void)
{
    pthread_mutexattr_t ma;
    pthread_mutexattr_init(&ma);
    pthread_mutexattr_setprotocol(&ma, PTHREAD_PRIO_INHERIT);
    pthread_mutex_destroy(&gf.lock);
    pthread_mutex_init(&gf.lock, &ma);
    pthread_mutex_destroy(&latch_mx);
    pthread_mutex_init(&latch_mx, &ma);
    pthread_mutexattr_destroy(&ma);
}

void gf_stream_init (void)
{
    const char *dev = getenv("GFSINK"), *opt;

    stream_locks_init();
    rt_log_open();

    /* Hardware writes stay gated off for null-sink instances. */
    gfio_set_hw(dev != NULL && *dev != '\0');

    /* Machine tick and queue depth. Out-of-range values fall back to the
     * defaults with a warning rather than being applied: a zero rate is
     * a division by zero in the pacing math, a rate above the kernel's
     * effective playback ceiling underruns by construction, and a depth
     * the stream ring cannot hold faults on the first ship. The stream's
     * knobs (the tick, the depth, the lead, the byte dump and the latch
     * sideband) are test hooks: honored in a null-sink run only, so an
     * environment that reaches a machine's controller (the supervisor
     * passes its own on) cannot widen the lit tail a disarm leaves in the
     * kernel. */
    unsigned xy_mode = gfio_xy_microsteps();
    gf.rate = gfio_xy_tick_hz_of(xy_mode);
    if((opt = gfio_test_hook("GFSINK_RATE")) && *opt) {
        long v = strtol(opt, NULL, 10);
        if(v >= GFSINK_RATE_MIN && v <= GFSINK_RATE_MAX)
            gf.rate = (uint32_t)v;
        else
            fflog(LOG_WARNING, "gfstream: GFSINK_RATE '%s' out of range (%u-%u); using %u",
                  opt, GFSINK_RATE_MIN, GFSINK_RATE_MAX, gf.rate);
    }
    uint32_t depth_ms = GFSINK_DEPTH_MS_DEFAULT;
    if((opt = gfio_test_hook("GFSINK_DEPTH_MS")) && *opt) {
        long v = strtol(opt, NULL, 10);
        if(v >= GFSINK_DEPTH_MS_MIN && (uint64_t)gf.rate * (uint64_t)v / 1000 <= RING_SIZE / 2)
            depth_ms = (uint32_t)v;
        else
            fflog(LOG_WARNING, "gfstream: GFSINK_DEPTH_MS '%s' out of range at %u Hz; using %u",
                  opt, gf.rate, GFSINK_DEPTH_MS_DEFAULT);
    }
    gf.depth = (uint32_t)((uint64_t)gf.rate * depth_ms / 1000);

    /* Producer lead. Tunable so the bench can sweep it against the measured
     * min margin without a rebuild; the ring holds seconds, so the ceiling
     * is about feed-hold responsiveness, not capacity. */
    /* The harness stall knobs, host only. */
    if(dev == NULL || *dev == '\0') {
        if((opt = getenv("GFSINK_STALL_MS")) && *opt)
            stall_ms = (uint32_t)strtoul(opt, NULL, 10);
        if((opt = getenv("GFSINK_WRITE_STALL_MS")) && *opt)
            write_stall_ms = (uint32_t)strtoul(opt, NULL, 10);
        if((opt = getenv("GFSINK_DRAIN_MS")) && *opt)
            sink_drain_s = (double)strtoul(opt, NULL, 10) / 1000.0;
    }

    uint32_t lead_ms = GFSINK_LEAD_MS_DEFAULT;
    if((opt = gfio_test_hook("GFSINK_LEAD_MS")) && *opt) {
        long v = strtol(opt, NULL, 10);
        if(v >= GFSINK_LEAD_MS_MIN && v <= GFSINK_LEAD_MS_MAX)
            lead_ms = (uint32_t)v;
        else
            fflog(LOG_WARNING, "gfstream: GFSINK_LEAD_MS '%s' out of range (%u-%u); using %u",
                  opt, GFSINK_LEAD_MS_MIN, GFSINK_LEAD_MS_MAX, GFSINK_LEAD_MS_DEFAULT);
    }
    gf.lead_s = (double)lead_ms / 1000.0;

    /* Bench/debug: mirror every shipped byte to a file for offline
     * stream inspection (works in null-sink mode too), and every latch
     * write to the sideband the harnesses read. */
    if((opt = gfio_test_hook("GFSINK_DUMP")) && *opt)
        gf.dump_fd = open(opt, O_WRONLY | O_CREAT | O_TRUNC | O_CLOEXEC, 0644);
    if((opt = gfio_test_hook("GFSINK_LATCH_LOG")) && *opt)
        latch_log_fd = open(opt, O_WRONLY | O_CREAT | O_APPEND | O_CLOEXEC, 0644);

    if(dev != NULL && *dev != '\0') {

        gf.dev = dev;
        if((gf.fd = gfio_open_pulse_dev(dev)) < 0) {
            fflog(LOG_ERR, "gfstream: cannot open %s", dev);
            exit(1);
        }

        /* Standalone, a rail the previous holder left off settles before
         * the enable below powers it up (rail_settle). Under the broker
         * the device (and the rail's state) is continuous across our
         * restarts. */
        if(!gfio_pulse_inherited())
            rail_settle();
        else
            fflog(LOG_INFO, "gfstream: pulse device inherited from the broker");

        const char *refused = start_config();
        if(refused != NULL) {
            fflog(LOG_ERR, "gfstream: %s", refused);
            exit(1);
        }
        /* Fresh stream state. */
        bool emptied = lseek(gf.fd, 1, SEEK_SET) >= 0;    /* clear pulse data + byte counters */
        rebase_at_takeover(emptied);
        gfio_wr_attr("cnc/stop", "1");    /* ack a stale underrun if latched */
        /* The flag says a stream is live, and only the end of one clears
         * it. A controller that died mid-stream never reached that end,
         * and the fd is the broker's, so nothing closed the device on its
         * way out: the kernel is left believing the dead session is still
         * feeding it. This session is the one feeding it now. */
        gfio_wr_attr("cnc/streaming", "0");
        if(!gfio_pulse_inherited())
            gfio_wr_attr("cnc/enable", "1");  /* standalone: steppers on; under the broker the rail is forgectrl's */

        gf.active = true;
    } else {
        /* Null-sink: the writes go nowhere (glowforge_io gates them), but
         * with GFSINK_ATTR_LOG set a harness sees the start the way the
         * hardware would: the hold currents, or 0 for X and Y when a
         * release is being taken over. The sink takes every byte it is
         * given, so its counters are the steps it took: none yet. */
        gfio_analog_config();
        gf.base_valid = true;
    }

    if(pthread_create(&gf.producer_tid, NULL, producer_thread, NULL) != 0 ||
        pthread_create(&gf.shipper_tid, NULL, shipper_thread, NULL) != 0) {
        fflog(LOG_ERR, "gfstream: cannot start stream threads");
        exit(1);
    }
    gf.threads_started = true;

    atexit(gf_stream_shutdown);
    fflog(LOG_INFO, "gfstream: %s, x%u microsteps, %u Hz machine tick, %u ms depth, %u ms producer lead",
          gf.active ? dev : "null-sink (no GFSINK)", xy_mode, gf.rate, depth_ms, lead_ms);
}

/* The exit's stop, decided on what the kernel does, not on what the
 * shipper last asked of it: a live run gets the ramp, and a tail the
 * shipper has finished shipping (the stream ended, the kernel still
 * plays its last depth) plays out, dark under the latch that
 * gf_stream_shutdown locked first. Either is waited for, 2 s at most;
 * only a kernel that still has not come to idle is halted. */
static void exit_stop (void)
{
    gfio_wr_attr("cnc/streaming", "0");
    if(!gf_stream_kernel_idle()) {
        if(gf.kernel_running)
            gfio_wr_attr("cnc/stop", "1");
        for(int i = 0; i < 100 && !gf_stream_kernel_idle(); i++)
            sleep_ns(20 * 1000 * 1000L);
    }
    if(!gf_stream_kernel_idle())
        gfio_wr_attr("cnc/halt", "1");
}

void gf_stream_shutdown (void)
{
    static bool done = false;

    if(done || !gf.threads_started)
        return;
    done = true;

    /* FIRE is severed at the exit's request, before anything drains: the
     * stream's fire flags, so whatever the shipper still ships goes dark,
     * and the latch, so what the kernel still plays of the job (an ended
     * stream's last depth) plays dark. Under the broker this close
     * is not the final close of the pulse device, so the kernel's
     * close-relock does not fire; the lock is written here (a no-op when
     * already locked), with the retries. The supervisor's exit safing
     * writes the same lock again on the reap. */
    laser_armed = false;
    fire_gate = false;
    if(gf.active) {
        pthread_mutex_lock(&latch_mx);
        bool ok = latch_write_locked(true);
        pthread_mutex_unlock(&latch_mx);
        if(!ok)
            fflog(LOG_CRIT, "gfstream: laser latch relock failed at exit");
    }

    quit = true;
    armed = false;
    pthread_mutex_lock(&gf.wake_mx);
    pthread_cond_signal(&gf.wake_cv);
    pthread_mutex_unlock(&gf.wake_mx);
    pthread_join(gf.producer_tid, NULL);
    pthread_join(gf.shipper_tid, NULL);

    if(gf.active && !gf.suspended)
        exit_stop();
    if(gf.clamped)
        fflog(LOG_WARNING, "gfstream: %llu late events clamped",
              (unsigned long long)gf.clamped);
    if(gf.fd >= 0) {
        close(gf.fd);
        gf.fd = -1;
    }
    if(gf.dump_fd >= 0) {
        close(gf.dump_fd);
        gf.dump_fd = -1;
    }
}
