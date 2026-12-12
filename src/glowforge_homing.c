/*
  glowforge_homing.c - homing method dispatch for the Glowforge board

  Part of grblHAL-glowforge. The machine has no limit or home switches;
  homing method is selected at runtime by the operator (forgectrl web
  UI) through the shared config file /data/forgefirm/forgefirm.conf:

    homing_mode = gfcloud   $H runs the Glowforge web-service homing
                            sequence via the external one-shot runner
                            (gfhome.py: cloud vision homes X/Y to the
                            factory home corner, Z to the hall sensor).
    homing_mode = manual    the operator has pushed the head against the
                            gantry stops by hand (with the motors released,
                            glowforge_release.c), and $H declares that spot:
                            X0 Y0 by default, or minus manual_home_x,
                            manual_home_y (how far in front of the stops
                            the origin lies, never negative), and then
                            jogs the head to the origin. Z is left as it
                            is.
    homing_mode = switches  $H is refused: no limit switch backend exists.
    homing_mode = none      $H falls through to the core, which rejects
                            it: homing is disabled, and $22's homing bits
                            are pinned off (glowforge_io.h), so $HX, $HY
                            and $HZ are rejected in every mode.

  The registered "H" system command shadows the core's (the command
  chain searches driver registrations first) and re-reads the config on
  every invocation, so mode changes apply without a restart. The modes
  are rows of one provider table, homing_providers[].

  The gfcloud path hands /dev/glowforge to the runner for the whole
  session: the stream engine is suspended (only possible from a fully
  idle kernel - see gf_stream_suspend), the runner is spawned through
  /bin/sh, and the protocol loop keeps pumping real-time traffic so
  senders get status reports for the minutes the session can take. On
  success the machine position is set to the configured post-homing
  coordinates: the factory home corner is machine origin (back-left,
  workspace all-positive); the runner leaves the lens on the hall
  sensor's rising edge, whose focal height the focus card measured, and
  parks it the half-steps the driver hands it (GFHOME_PARK_HALF_STEPS,
  inside the head's free travel as the focus card found it) at the park
  height, so Z after a home is the park height. A soft
  reset (^X) aborts the session (SIGTERM, then SIGKILL); failures raise
  the homing-fail alarm.

  grblHAL is free software: you can redistribute it and/or modify
  it under the terms of the GNU General Public License as published by
  the Free Software Foundation, either version 3 of the License, or
  (at your option) any later version.

  Copyright 2026 514 LLC d/b/a OpenGlow
  Written by Scott Wiederhold
  SPDX-License-Identifier: GPL-3.0-or-later
*/

/* grbl headers first: glibc's stat.h (via fcntl.h) defines an st_mtime
 * macro that would otherwise mangle the field of that name in vfs.h */
#include "fflog.h"
#include "driver.h"
#include "glowforge_cooling.h"
#include "glowforge_homing.h"
#include "glowforge_laser.h"
#include "glowforge_release.h"
#include "glowforge_io.h"
#include "glowforge_tray.h"
#include "stepper_stream.h"
#include "serial.h"

#include "grbl/hal.h"
#include "grbl/motion_control.h"
#include "grbl/planner.h"
#include "grbl/protocol.h"
#include "grbl/report.h"
#include "grbl/state_machine.h"
#include "grbl/system.h"

#include <ctype.h>
#include <errno.h>
#include <math.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/types.h>
#include <sys/wait.h>
#include <time.h>
#include <unistd.h>

#define CMD_DEFAULT       "/usr/sbin/gfhome.py"
#define TIMEOUT_S_DEFAULT 300.0f
#define SUSPEND_WAIT_MS   3000     /* decel tail + hold-current drop */
#define KILL_GRACE_MS     5000

/* Position anchor for external status readers (forgectrl): written on
 * homing success, right after the kernel position counters are zeroed,
 * so anchor + counters = machine position from then on. Removed
 * whenever the reference stops being trustworthy: controller start, a
 * homing session starting (the runner moves the machine and clears the
 * counters), or a stream fault. In a null-sink run GF_STATE_DIR, the
 * state files' test hook, moves it into that directory with them. */
#define HOMED_ANCHOR_PATH "/run/grblhal.homed"

static const char *homed_anchor (void)
{
    static char path[160];
    if(path[0] == '\0') {
        const char *dir = gfio_test_hook("GF_STATE_DIR");
        if(dir && *dir)
            snprintf(path, sizeof(path), "%s/grblhal.homed", dir);
        else
            snprintf(path, sizeof(path), "%s", HOMED_ANCHOR_PATH);
    }
    return path;
}
#define HOMED_ANCHOR homed_anchor()

/* The "key = value" config parser lives in glowforge_io (shared with
 * the cooling tunables); these are kept as local names only. */
#define cfg_read       gfio_conf_read
#define cfg_read_float gfio_conf_read_float

/* The Z reference: whether Z is referenced, and the envelope it opened. */
static bool z_referenced;
static float z_env_min, z_env_max;

/* An unreferenced lens holds one half-step: the envelope is that step's
 * cell, this many half-steps each side of it, under half of one. Every Z
 * a line can name inside rounds to that step, so a new block plans no Z
 * step; the parser's Z, which rounds to it, passes, so lines that move X
 * and Y alone run. */
#define Z_HOLD_HALF_CELL 0.49f

/* Motion that was planned before the reference dropped may still move the
 * lens (the rest of a move after a late-step drop, the motion a reset cut
 * short): until the lens is at rest the held step is the planner's, where
 * every queued block ends and every new block starts, and at rest it is
 * taken again where the lens stands (gfhome_z_hold_poll). */
static bool z_hold_moving;

/* The step an unreferenced lens holds. */
static int32_t z_hold_step (void)
{
    if(z_hold_moving)
        return (int32_t)lroundf(plan_get_position()[Z_AXIS] * settings.axis[Z_AXIS].steps_per_mm);
    return sys.position[Z_AXIS];
}

/* What the anchor file holds, so it can be rewritten for fewer axes. */
static float anchor_home[N_AXIS];
static uint8_t anchor_axes;
static char anchor_source[16];

void gfhome_apply_z_limit (void)
{
    float z_spm = settings.axis[Z_AXIS].steps_per_mm;
    if(z_referenced) {
        sys.work_envelope.min.values[Z_AXIS] = z_env_min;
        sys.work_envelope.max.values[Z_AXIS] = z_env_max;
    } else {
        /* Unreferenced: Z holds its step. */
        float z = (float)z_hold_step();
        sys.work_envelope.min.values[Z_AXIS] = (z - Z_HOLD_HALF_CELL) / z_spm;
        sys.work_envelope.max.values[Z_AXIS] = (z + Z_HOLD_HALF_CELL) / z_spm;
    }
    /* The core checks the limit on homed axes only: Z is always
     * referenced, to the edge or to where it stands. X and Y are
     * limited to the bed while they are homed (a gfcloud home sets
     * them, an invalidated position clears them): the core's own $20
     * cannot be turned on with $22 off, so the mask is the driver's. */
    sys.homed.mask |= Z_AXIS_BIT;
    sys.soft_limits.mask |= Z_AXIS_BIT;
    if(sys.homed.mask & X_AXIS_BIT)
        sys.soft_limits.mask |= X_AXIS_BIT;
    if(sys.homed.mask & Y_AXIS_BIT)
        sys.soft_limits.mask |= Y_AXIS_BIT;
}

/* The free travel each way from the edge: the values given, else the
 * focus card's settings, else the fallback window. */
static void lens_window (int *below, int *above)
{
    if(*below < 1 || *below > 40) {
        float f = cfg_read_float("lens_stop_below_steps", 0.0f);
        *below = f >= 1.0f && f <= 40.0f ? (int)f : LENS_WINDOW_DOWN;
    }
    if(*above < 1 || *above > 40) {
        float f = cfg_read_float("lens_stop_above_steps", 0.0f);
        *above = f >= 1.0f && f <= 40.0f ? (int)f : LENS_WINDOW_UP;
    }
}

void gfhome_reference_z (float z_mm, int below, int above)
{
    float z_spm = settings.axis[Z_AXIS].steps_per_mm;
    long steps = gfhome_z_steps(z_mm, z_spm) + gftray_shift_steps();
    lens_window(&below, &above);
    sys.position[Z_AXIS] = steps;
    sys.home_position[Z_AXIS] = (float)steps / z_spm;
    /* A half-step of slack at each end: the free travel is already two
     * short of the contact. */
    z_env_min = (float)(steps - below - 1) / z_spm;
    z_env_max = (float)(steps + above + 1) / z_spm;
    z_referenced = true;
    sys.homed.mask |= Z_AXIS_BIT;
    gfhome_apply_z_limit();
    sync_position();
    fflog(LOG_INFO, "lens referenced at Z%.2f, free %d half-steps below and %d above",
          (double)sys.home_position[Z_AXIS], below, above);
}

static void anchor_write (const float *home, uint8_t axes, const char *source);

/* The lens reference forgectrl took before this controller started. The
 * daemon sweeps the lens onto the hall sensor's rising edge in the
 * motion-verify window, and again when a setup step hands the machine
 * back, and leaves this marker in the state directory; a lens that could
 * not reach its edge leaves no marker (a motion fault at the probe, so no
 * controller starts; after a setup step, a controller that holds Z
 * unreferenced). The focal height of the edge is ours to know, not the
 * daemon's: it comes from the same settings a gfcloud home reads, in the
 * frame of the tray mode that stands. */
void gfhome_startup_reference (void)
{
    const char *dir = gfio_test_hook("GF_STATE_DIR");
    char path[160], buf[64];
    snprintf(path, sizeof(path), "%s/lens.home",
             dir && *dir ? dir : "/run/forgefirm");
    FILE *f = fopen(path, "re");
    if(f == NULL)
        return;
    char *line = fgets(buf, sizeof(buf), f);
    fclose(f);
    if(line == NULL || strncmp(buf, "edge", 4) != 0)
        return;
    gfhome_reference_z(cfg_read_float("lens_hall_edge_z_mm",
                                      DEFAULT_LENS_HALL_EDGE_Z_MM), 0, 0);

    /* The daemon stepped the lens over GPIO, which the kernel counters
     * never saw, so they no longer describe where the lens is. Zero
     * them and anchor Z on the edge: the counters and the anchor agree
     * again from here, and a reader adding them lands on the same Z the
     * controller holds. X and Y carry no reference and stay relative. */
    float home[N_AXIS] = {0};
    home[Z_AXIS] = sys.home_position[Z_AXIS];
    gf_stream_clear_position();
    anchor_write(home, Z_AXIS_BIT, "startup");
}

void gfhome_invalidate (void)
{
    unlink(HOMED_ANCHOR);
    anchor_axes = 0;
    z_referenced = false;
    /* The position is not trusted: X and Y are no longer homed, and
     * their soft limits go with the reference. */
    sys.homed.mask &= (uint8_t)~(X_AXIS_BIT | Y_AXIS_BIT);
    sys.soft_limits.mask &= (uint8_t)~(X_AXIS_BIT | Y_AXIS_BIT);
    gfhome_apply_z_limit();
}

void gfhome_invalidate_xy (void)
{
    /* X and Y no longer follow the counters (a motor release, or late
     * steps that owed X or Y a full step): they lose their reference. The
     * lens keeps its own, and the anchor keeps carrying it: the Z counter
     * was not cleared, so the anchor's Z plus the counter is still the
     * lens. */
    if(anchor_axes & Z_AXIS_BIT)
        anchor_write(anchor_home, Z_AXIS_BIT, anchor_source);
    else {
        unlink(HOMED_ANCHOR);
        anchor_axes = 0;
    }
    sys.homed.mask &= (uint8_t)~(X_AXIS_BIT | Y_AXIS_BIT);
    sys.soft_limits.mask &= (uint8_t)~(X_AXIS_BIT | Y_AXIS_BIT);
    gfhome_apply_z_limit();
    report_add_realtime(Report_Homed);
}

void gfhome_invalidate_z (void)
{
    /* The lens no longer follows its counter (late steps that owed it a
     * full step): it loses its reference. The blocks already planned run
     * to their end, and the lens is held on the step they end on, then
     * where it comes to rest. X and Y keep theirs, and the anchor keeps
     * carrying them without Z. */
    z_referenced = false;
    if(anchor_axes & (X_AXIS_BIT | Y_AXIS_BIT))
        anchor_write(anchor_home, anchor_axes & (uint8_t)~Z_AXIS_BIT, anchor_source);
    else {
        unlink(HOMED_ANCHOR);
        anchor_axes = 0;
    }
    z_hold_moving = true;
    gfhome_apply_z_limit();
}

void gfhome_z_hold_reset (void)
{
    /* A reset cut the motion short and read back where the lens stopped:
     * the core syncs the planner to it, and the hold follows at rest. */
    if(!z_referenced)
        z_hold_moving = true;
}

void gfhome_z_hold_poll (uint_fast16_t state)
{
    /* At rest (Idle, nothing left for the kernel to play) the counters
     * are where the lens stopped: hold it there. */
    if(z_hold_moving && state == STATE_IDLE && gf_stream_kernel_idle()) {
        z_hold_moving = false;
        if(!z_referenced)
            gfhome_apply_z_limit();
    }
}

/* `axes` names which components carry a reference: a full home writes
 * all three, the lens reference at startup writes Z alone. `source` names
 * what set it (a provider id, or "startup"), so a reader can tell a
 * position a hand declared from one the machine found. A reader that
 * takes only the three coordinates sees what it always saw. */
static void anchor_write (const float *home, uint8_t axes, const char *source)
{
    FILE *f = fopen(HOMED_ANCHOR, "we");
    if(f) {
        fprintf(f, "%.3f %.3f %.3f %u %s\n",
                home[X_AXIS], home[Y_AXIS], home[Z_AXIS], axes, source);
        fclose(f);
    }
    if(home != anchor_home)
        memcpy(anchor_home, home, sizeof(anchor_home));
    anchor_axes = axes;
    /* A rewrite passes the kept source back in: never a copy onto itself. */
    if(source != anchor_source)
        snprintf(anchor_source, sizeof(anchor_source), "%s", source);
}

/* A Z on the step grid, moved by whole half-steps. */
static float z_grid_shift (float z, long delta, float z_spm)
{
    return (float)(lroundf(z * z_spm) + delta) / z_spm;
}

void gfhome_tray_shift (long delta)
{
    float z_spm = settings.axis[Z_AXIS].steps_per_mm;

    sys.position[Z_AXIS] += (int32_t)delta;
    sys.home_position[Z_AXIS] = z_grid_shift(sys.home_position[Z_AXIS], delta, z_spm);
    if(z_referenced) {
        z_env_min = z_grid_shift(z_env_min, delta, z_spm);
        z_env_max = z_grid_shift(z_env_max, delta, z_spm);
    }
    gfhome_apply_z_limit();     /* an unreferenced lens is pinned where it now reads */
    /* The anchor's Z is where the lens stood when the counters were
     * zeroed: an outside reader adds the Z counter to it. */
    if(anchor_axes) {
        anchor_home[Z_AXIS] = z_grid_shift(anchor_home[Z_AXIS], delta, z_spm);
        anchor_write(anchor_home, anchor_axes, anchor_source);
    }
    sync_position();
}

/* ---- the envelope's far edges ---- */

static bool envelope_is_open;
static float envelope_closed[2];                 /* X's and Y's far edges before the envelope was opened */

/* An axis's far edge: the measured one (envelope_x_mm, _y) for X and Y,
 * the travel for Z. max_travel is stored negative. */
static float far_edge (uint_fast8_t a)
{
    float travel = -settings.axis[a].max_travel;
    if(a > Y_AXIS)
        return travel;
    static const char *const keys[] = { "envelope_x_mm", "envelope_y_mm" };
    float key = cfg_read_float(keys[a], -1.0f), edge = gfhome_clamp_envelope_mm(key, travel);
    if(key > 0.0f && edge != key)
        fflog(LOG_WARNING, "gfhome: %s %g is out of range; using %g", keys[a], (double)key, (double)edge);
    return edge;
}

int gfhome_envelope (bool open)
{
    if((sys.homed.mask & (X_AXIS_BIT | Y_AXIS_BIT)) != (X_AXIS_BIT | Y_AXIS_BIT))
        return -1;
    if(state_get() != STATE_IDLE || gflaser_armed())
        return -2;
    char msg[120];
    for(uint_fast8_t a = X_AXIS; a <= Y_AXIS; a++) {
        if(open && !envelope_is_open)
            envelope_closed[a] = sys.work_envelope.max.values[a];
        sys.work_envelope.max.values[a] = open ? -settings.axis[a].max_travel + GFHOME_ENVELOPE_EXTRA_MM : far_edge(a);
    }
    envelope_is_open = open;
    snprintf(msg, sizeof(msg), open ? "Envelope open for the bed check: X to %.1f, Y to %.1f; jog carefully"
                                    : "Envelope: X to %.1f, Y to %.1f",
             (double)sys.work_envelope.max.values[X_AXIS], (double)sys.work_envelope.max.values[Y_AXIS]);
    report_message(msg, open ? Message_Warning : Message_Info);
    fflog(LOG_NOTICE, "gfhome: %s", msg);
    return 0;
}

bool gfhome_envelope_is_open (void)
{
    return envelope_is_open;
}

void gfhome_envelope_close (void)
{
    if(envelope_is_open) {
        sys.work_envelope.max.values[X_AXIS] = envelope_closed[X_AXIS];
        sys.work_envelope.max.values[Y_AXIS] = envelope_closed[Y_AXIS];
        envelope_is_open = false;
    }
}

/* What every provider does once the machine stands at its home and
 * sys.position says so: the limits, the planner, the counters and the
 * anchor, the core's completion event, and the state. `homed` is what this
 * home referenced; `anchored` is what the anchor carries, which also names
 * an axis whose earlier reference still stands. */
static void home_completed (const float *home, uint8_t homed, uint8_t anchored, const char *source)
{
    gfhome_apply_z_limit();
    sync_position();

    gf_stream_clear_position();
    anchor_write(home, anchored, source);

    if(grbl.on_homing_completed)
        grbl.on_homing_completed((axes_signals_t){ .mask = homed }, true);
    report_add_realtime(Report_Homed);

    state_set(STATE_IDLE);
    st_go_idle();
    grbl.report.feedback_message(Message_None);
}

/* --- session orchestration -------------------------------------------- */

/* Pump the protocol while blocked in the session: flush/collect serial
 * traffic and run the real-time executive (status reports, overrides,
 * reset). Returns false once the system is aborting. */
static bool pump (long timeout_us)
{
    serial_wait(timeout_us);
    serial_poll();
    return protocol_execute_realtime();
}

/* A move that has just ended may still be playing out its decel tail in the
 * kernel. Wait for it, pumping the protocol, for a bounded time. */
bool gfhome_wait_kernel_idle (uint32_t timeout_ms)
{
    uint32_t give_up = hal.get_elapsed_ticks() + timeout_ms;
    while(!gf_stream_kernel_idle()) {
        if((int32_t)(give_up - hal.get_elapsed_ticks()) <= 0 || !pump(20000))
            return false;
    }
    return true;
}

extern char **environ;

/* The runner's environment: this process's, less any copy of the names it
 * hands over, with the given NAME=value entries in front (NULL ones left
 * out). One allocation the caller frees; NULL when it cannot be made. */
static char **runner_env (char *a, char *b, char *c)
{
    char *given[] = { a, b, c };
    size_t n = 0;
    while(environ[n])
        n++;
    char **envp = calloc(n + 4, sizeof(char *));
    if(envp == NULL)
        return NULL;
    size_t k = 0;
    for(int g = 0; g < 3; g++)
        if(given[g])
            envp[k++] = given[g];
    for(size_t i = 0; i < n; i++) {
        bool handed = false;
        for(int g = 0; g < 3 && !handed; g++) {
            const char *eq = given[g] ? strchr(given[g], '=') : NULL;
            handed = eq && !strncmp(environ[i], given[g], (size_t)(eq - given[g]) + 1);
        }
        if(!handed)
            envp[k++] = environ[i];
    }
    envp[k] = NULL;
    return envp;
}

static status_code_t gfcloud_home (sys_state_t entry_state)
{
    char cmd[256];
    /* The command override is a host-test hook: a config file cannot
     * choose what runs as root on the machine. */
    const char *sink = getenv("GFSINK");
    if((sink != NULL && *sink != '\0') ||
       cfg_read("gfcloud_home_cmd", cmd, sizeof(cmd)) != 0 || cmd[0] == '\0')
        strcpy(cmd, CMD_DEFAULT);

    float timeout_key = cfg_read_float("gfcloud_home_timeout_s", TIMEOUT_S_DEFAULT);
    float timeout_s = gfhome_clamp_timeout_s(timeout_key, TIMEOUT_S_DEFAULT);
    if(timeout_s != timeout_key)
        fflog(LOG_WARNING, "gfhome: gfcloud_home_timeout_s %g is out of range; using %g s",
              (double)timeout_key, (double)timeout_s);
    uint32_t timeout_ms = (uint32_t)(timeout_s * 1000.0f);

    /* The window closes before anything of the session runs: the poll
     * would close it only at its first pass in the homing state, which can
     * come after the runner has started. */
    gflaser_disarm();
    state_set(STATE_HOMING);
    gfhome_invalidate();   /* the session moves the machine */

    /* Hand the pulse device over; a just-finished move may still be
     * playing out its decel tail in the kernel. */
    bool suspended = false;
    uint32_t give_up = hal.get_elapsed_ticks() + SUSPEND_WAIT_MS;
    while(!(suspended = gf_stream_suspend()) &&
           (int32_t)(give_up - hal.get_elapsed_ticks()) > 0) {
        if(!pump(20000))
            break;
    }
    if(!suspended) {
        state_set(entry_state);
        return sys.abort ? Status_OK : Status_IdleError;
    }

    fflog(LOG_INFO, "gfhome: starting homing session: %s", cmd);

    /* Hand the runner its share of the budget as a time on the monotonic
     * clock it shares with this process (GFHOME_DEADLINE, seconds), so the
     * runner's own start-up counts against it and it gives up before the
     * SIGTERM below. The runner's environment is built here, before the
     * fork (the child calls only async-signal-safe functions), and this
     * process's own is never written: other threads read it (fflog). */
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    char deadline_kv[48];
    snprintf(deadline_kv, sizeof(deadline_kv), "GFHOME_DEADLINE=%.3f",
             (double)ts.tv_sec + (double)ts.tv_nsec / 1e9 + (double)gfhome_runner_share_s(timeout_s));
    /* The park: from the edge to the park height, in whole half-steps,
     * inside the window every head reaches without touching a stop. The
     * runner takes the steps after its reference; Z below is set to
     * match. */
    float edge_z = cfg_read_float("lens_hall_edge_z_mm", DEFAULT_LENS_HALL_EDGE_Z_MM);
    float park_z = cfg_read_float("lens_park_z_mm", DEFAULT_LENS_PARK_Z_MM);
    float z_spm = settings.axis[Z_AXIS].steps_per_mm;
    /* The head's free travel each way from the edge, as the focus card
     * found its stops; the fallback window until then. */
    int below = 0, above = 0;
    lens_window(&below, &above);
    int park = gfhome_park_steps(edge_z, park_z, z_spm, below, above);
    char park_kv[48];
    snprintf(park_kv, sizeof(park_kv), "GFHOME_PARK_HALF_STEPS=%d", park);
    /* The runner reports job state in the cooling client's place while it
     * holds the machine (the client is quiet in STATE_HOMING), and the
     * report channel asks for the supervisor's secret: without it every
     * report is refused, the engine hears silence, and its dead-man stops
     * the first motion that plays. The runner's client takes it out of
     * its own environment once read. */
    const char *secret = gfcool_report_secret();
    char secret_kv[64];
    snprintf(secret_kv, sizeof(secret_kv), "GF_REPORT_SECRET=%s", secret);
    char **envp = runner_env(deadline_kv, park_kv, *secret ? secret_kv : NULL);

    pid_t pid = envp ? fork() : -1;
    if(pid == 0) {
        setpgid(0, 0);   /* own process group: SIGTERM reaches the whole tree */
        char sh[] = "sh", dash_c[] = "-c";
        char *argv[] = { sh, dash_c, cmd, NULL };
        execve("/bin/sh", argv, envp);
        _exit(127);
    }
    /* The group is set from this side too, so a signal sent before the
     * child has run its own call still reaches the group. */
    if(pid > 0)
        setpgid(pid, pid);
    free(envp);
    if(pid < 0) {
        fflog(LOG_ERR, "gfhome: cannot spawn the homing runner");
        if(!gf_stream_resume()) {
            report_message("Homing failed: the pulse device could not be taken back", Message_Warning);
            system_set_exec_alarm(Alarm_HomingFail);
        }
        state_set(entry_state);
        return Status_IdleError;
    }

    int wstatus = 0;
    bool exited = false, aborted = false, term_sent = false, kill_sent = false;
    uint32_t deadline = hal.get_elapsed_ticks() + timeout_ms;
    uint32_t kill_at = 0;

    while(!exited) {
        pid_t r = waitpid(pid, &wstatus, WNOHANG);
        if(r == pid)
            exited = true;
        else if(r < 0 && errno == EINTR)
            continue;
        else if(r < 0) {
            /* The child can no longer be waited for: it is not left to
             * run on with the device. */
            fflog(LOG_ERR, "gfhome: the homing runner cannot be waited for (%s) - killing it",
                  strerror(errno));
            kill(-pid, SIGKILL);
            break;
        } else {
            if(!pump(50000) && !aborted) {
                aborted = true;
                fflog(LOG_WARNING, "gfhome: abort - terminating the homing session");
            }
            bool overdue = (int32_t)(hal.get_elapsed_ticks() - deadline) > 0;
            if((aborted || overdue) && !term_sent) {
                if(overdue)
                    fflog(LOG_WARNING, "gfhome: homing session timed out");
                kill(-pid, SIGTERM);
                term_sent = true;
                kill_at = hal.get_elapsed_ticks() + KILL_GRACE_MS;
            } else if(term_sent && !kill_sent &&
                       (int32_t)(hal.get_elapsed_ticks() - kill_at) > 0) {
                kill(-pid, SIGKILL);
                kill_sent = true;
            }
        }
    }

    bool homed = exited && !aborted && !term_sent &&
                  WIFEXITED(wstatus) && WEXITSTATUS(wstatus) == 0;

    bool resumed = gf_stream_resume();

    if(!resumed || !homed) {
        if(exited && !aborted && !term_sent && !homed)
            fflog(LOG_ERR, "gfhome: homing runner failed (status %d)",
                  WIFEXITED(wstatus) ? WEXITSTATUS(wstatus) : -1);
        /* Same shape as a failed core homing cycle: back to idle with
         * the alarm queued - the protocol loop broadcasts ALARM and
         * enters the alarm state. On a clean abort the reset path owns
         * both; a lost device alarms unconditionally. */
        if(!resumed || !aborted) {
            /* ALARM:18 alone says only that homing failed: the sender is
             * told which way, ahead of it. */
            char msg[96];
            if(!resumed)
                snprintf(msg, sizeof(msg), "Homing failed: the pulse device could not be taken back");
            else if(term_sent)
                snprintf(msg, sizeof(msg), "Homing failed: the homing session timed out");
            else
                snprintf(msg, sizeof(msg), "Homing failed: the homing runner exited with status %d",
                         exited && WIFEXITED(wstatus) ? WEXITSTATUS(wstatus) : -1);
            report_message(msg, Message_Warning);
            system_set_exec_alarm(Alarm_HomingFail);
            if(state_get() == STATE_HOMING)
                state_set(STATE_IDLE);
        }
        return Status_OK;
    }

    /* Homed: the head sits at the factory home position. Machine origin
     * is that corner (back-left, +Y toward the front), workspace all-
     * positive. Z is the focal point's height above the tray: the runner
     * left the lens on the hall sensor's rising edge, whose focal height
     * the focus card measured (lens_hall_edge_z_mm; the default is the
     * bench reference machine's), then parked it the half-steps handed
     * to it, so Z is the edge's height on the step grid plus the park.
     * With the tray out the edge is the tray offset higher
     * (glowforge_tray.c), and the park, counted from the edge, stays
     * where it is physically. The Z envelope is the head's free travel
     * around the edge.
     * NOTE: settings.axis[].max_travel is stored negative. */
    long edge_steps = gfhome_z_steps(edge_z, z_spm) + gftray_shift_steps();
    float home[N_AXIS];
    static const char *const home_keys[] = { "gfcloud_home_x", "gfcloud_home_y" };
    for(uint_fast8_t a = X_AXIS; a <= Y_AXIS; a++) {
        float key = cfg_read_float(home_keys[a], 0.0f);
        home[a] = gfhome_clamp_cloud_home_mm(key, -settings.axis[a].max_travel);
        if(home[a] != key)
            fflog(LOG_WARNING, "gfhome: %s %g is out of range; using %g", home_keys[a],
                  (double)key, (double)home[a]);
    }
    home[Z_AXIS] = (float)(edge_steps + park) / z_spm;

    /* The envelope is the bed. A camera home may lie behind the origin (a
     * negative gfcloud_home_x or _y): the head stands there, so the envelope
     * reaches back to it, or no move from the home could land. */
    uint_fast8_t idx;
    for(idx = 0; idx < N_AXIS; idx++) {
        sys.position[idx] = lroundf(home[idx] * settings.axis[idx].steps_per_mm);
        /* On the step grid, so the head never starts a rounding error
         * outside an envelope that begins where it stands. */
        home[idx] = (float)sys.position[idx] / settings.axis[idx].steps_per_mm;
        sys.home_position[idx] = home[idx];
        sys.work_envelope.min.values[idx] = idx <= Y_AXIS && home[idx] < 0.0f ? home[idx] : 0.0f;
        sys.work_envelope.max.values[idx] = far_edge(idx);
    }
    envelope_is_open = false;
    /* The Z envelope: the head's free travel around the edge, a
     * half-step of slack at each end; the Z soft limit stands on it. */
    z_env_min = (float)(edge_steps - below - 1) / z_spm;
    z_env_max = (float)(edge_steps + above + 1) / z_spm;
    z_referenced = true;
    sys.homed.mask = X_AXIS_BIT|Y_AXIS_BIT|Z_AXIS_BIT;
    home_completed(home, X_AXIS_BIT|Y_AXIS_BIT|Z_AXIS_BIT, X_AXIS_BIT|Y_AXIS_BIT|Z_AXIS_BIT, "gfcloud");

    fflog(LOG_NOTICE, "gfhome: homed - X%.2f Y%.2f Z%.2f (the hall edge at Z%.2f, the lens "
          "parked %+d half-steps from it)",
          home[X_AXIS], home[Y_AXIS], home[Z_AXIS], (double)((float)edge_steps / z_spm), park);

    return Status_OK;
}

/* The jog to the origin runs inside $H, where the core's own jog cancel
 * does not reach it: the core cancels a jog when its main loop reads the
 * cancel out of the input stream, and that loop is waiting for $H. While
 * the jog runs, a jog cancel (a sender's, or the cooling verdict's) ends
 * it here instead. */
static volatile bool origin_jog;
static on_jog_cancel_ptr jog_cancel_chain;

static void origin_jog_cancel (sys_state_t state)
{
    if(origin_jog && state == STATE_JOG)
        system_set_exec_state_flag(EXEC_MOTION_CANCEL);
    if(jog_cancel_chain)
        jog_cancel_chain(state);
}

/* A manual home with an offset: the head stands at the gantry stops, in
 * front of the origin, and goes straight to X0 Y0 as a jog, the one motion
 * that ships dark whatever the modal spindle state is (the stream masks
 * FIRE while the core jogs). Like every jog it runs with the lid open (the
 * door is hidden from the core while it jogs), and a jog cancel, a feed
 * hold, a cooling verdict or a reset ends it. $H answers once the head has
 * stopped, so a sender's next line never meets the jog. The home stands
 * however the move ends, since the position is known all the way, unless
 * the stream drops it under the move as it would under any other (an
 * underrun, late steps that owed X or Y a full step). */
static void manual_home_to_origin (void)
{
    parser_block_t block;
    plan_line_data_t pl;
    char msg[96];

    memset(&block, 0, sizeof(block));
    for(uint_fast8_t a = 0; a < N_AXIS; a++)
        block.values.xyz[a] = gc_state.position[a];
    block.values.xyz[X_AXIS] = block.values.xyz[Y_AXIS] = 0.0f;
    block.values.f = min(settings.axis[X_AXIS].max_rate, settings.axis[Y_AXIS].max_rate);
    plan_data_init(&pl);

    /* As the parser does for a $J= line: the parser's position is the
     * target once the jog is planned, and a cancel syncs it back. */
    status_code_t status = mc_jog_execute(&pl, &block, gc_state.position);
    if(status == Status_OK)
        memcpy(gc_state.position, block.values.xyz, sizeof(gc_state.position));
    else {
        snprintf(msg, sizeof(msg), "Manual home: the move to the origin was refused (error %d)", (int)status);
        report_message(msg, Message_Warning);
        fflog(LOG_WARNING, "gfhome: manual home - %s", msg);
        return;
    }

    origin_jog = true;
    while(pump(20000) && (plan_get_current_block() != NULL || state_get() == STATE_JOG));
    origin_jog = false;
    if(sys.abort || !gfhome_wait_kernel_idle(SUSPEND_WAIT_MS))
        return;

    float x = (float)sys.position[X_AXIS] / settings.axis[X_AXIS].steps_per_mm;
    float y = (float)sys.position[Y_AXIS] / settings.axis[Y_AXIS].steps_per_mm;
    if(sys.position[X_AXIS] == 0 && sys.position[Y_AXIS] == 0)
        fflog(LOG_NOTICE, "gfhome: manual home - the head is at the origin");
    else {
        snprintf(msg, sizeof(msg), "Manual home: the move to the origin stopped at X%.3f Y%.3f",
                 (double)x, (double)y);
        report_message(msg, Message_Warning);
        fflog(LOG_WARNING, "gfhome: %s", msg);
    }
}

/* The manual provider: the operator has put the head against the gantry
 * stops by hand (back-left, the stops the operator installed) and $H
 * declares it. There is no session, no runner, and no lid gate: the lid is
 * open while the head is being pushed. X and Y are homed, and the bed
 * becomes their envelope, which is exactly as true as the placement; the
 * sender is told so at every home. With no offset the stops are X0 Y0 and
 * nothing moves; with one the head jogs to the origin. Z is left as it
 * is: the lens carries its own reference from the start.
 *
 * With manual_home_release on (the default; "0" turns it off) a $H that
 * finds the motors energized releases them instead (home_cmd), so the
 * operator can push the head there, and the release's end runs this: the
 * lid closed, the button pressed, or $ME (glowforge_release.c). A $H that
 * finds them released runs it at once. */
static status_code_t manual_home (sys_state_t entry_state)
{
    (void)entry_state;

    /* The counters are cleared below: the kernel has to be done playing. */
    if(!gfhome_wait_kernel_idle(SUSPEND_WAIT_MS))
        return sys.abort ? Status_OK : Status_IdleError;

    /* The declared position has to be one the motors hold. */
    status_code_t status = gfrelease_energize();
    if(status != Status_OK)
        return status;

    /* How far in front of the gantry stops the origin lies (manual_home_x
     * and _y): 0 unless the operator says otherwise, and never negative.
     * They belong to this provider alone. The head at the stops is minus
     * the offsets, and the envelope starts at the origin, so the strip
     * between the stops and the origin is outside it. */
    float home[N_AXIS];
    bool offset = false;
    static const char *const home_keys[] = { "manual_home_x", "manual_home_y" };
    for(uint_fast8_t a = X_AXIS; a <= Y_AXIS; a++) {
        float key = cfg_read_float(home_keys[a], 0.0f);
        float mm = gfhome_clamp_home_mm(key, -settings.axis[a].max_travel);
        if(mm != key)
            fflog(LOG_WARNING, "gfhome: %s %g is out of range; using %g", home_keys[a],
                  (double)key, (double)mm);
        sys.position[a] = -lroundf(mm * settings.axis[a].steps_per_mm);
        home[a] = (float)sys.position[a] / settings.axis[a].steps_per_mm;     /* on the step grid */
        sys.home_position[a] = home[a];
        sys.work_envelope.min.values[a] = 0.0f;
        sys.work_envelope.max.values[a] = far_edge(a);
        offset |= sys.position[a] != 0;
    }
    envelope_is_open = false;
    /* The counters are cleared for all three axes, so the anchor carries
     * where the lens stands now. */
    home[Z_AXIS] = (float)sys.position[Z_AXIS] / settings.axis[Z_AXIS].steps_per_mm;

    sys.homed.mask |= X_AXIS_BIT|Y_AXIS_BIT;
    home_completed(home, X_AXIS_BIT|Y_AXIS_BIT,
                   X_AXIS_BIT|Y_AXIS_BIT|(z_referenced ? Z_AXIS_BIT : 0), "manual");

    report_message("Manual home: position set where the head was placed. "
                   "Soft limits may not match the machine.", Message_Warning);
    fflog(LOG_NOTICE, "gfhome: manual home - X%.2f Y%.2f declared where the head stands, Z%.2f kept",
          (double)home[X_AXIS], (double)home[Y_AXIS], (double)home[Z_AXIS]);

    if(offset) {
        char msg[96];
        snprintf(msg, sizeof(msg), "Manual home: the head is at X%.3f Y%.3f; moving it to the origin",
                 (double)home[X_AXIS], (double)home[Y_AXIS]);
        report_message(msg, Message_Info);
        manual_home_to_origin();
    }

    return Status_OK;
}

/* No limit switch backend exists: the core's cycle would drive the gantry
 * into the frame for the full search distance against signals that never
 * assert. */
static status_code_t switches_home (sys_state_t entry_state)
{
    (void)entry_state;
    report_message("homing_mode = switches: no limit switches on this machine yet", Message_Warning);
    return Status_SettingDisabled;
}

/* The providers of the homing role: homing_mode names one by id. The kind
 * is a property of the code, never of configuration. A builtin provider is
 * a function in this driver. A runner-fd provider hands the pulse device
 * to a root process that moves the machine for minutes; it suspends and
 * resumes the stream engine around its session, and it is refused while
 * the motors are released, because it would energize them. */
typedef enum {
    HomingProvider_Builtin,
    HomingProvider_RunnerFd
} homing_provider_kind_t;

typedef struct {
    const char *id;
    homing_provider_kind_t kind;
    status_code_t (*run)(sys_state_t entry_state);
} homing_provider_t;

static const homing_provider_t homing_providers[] = {
    { "gfcloud",  HomingProvider_RunnerFd, gfcloud_home },
    { "manual",   HomingProvider_Builtin,  manual_home },
    { "switches", HomingProvider_Builtin,  switches_home }
};

static status_code_t home_cmd (sys_state_t state, char *args)
{
    (void)args;

    char mode[24] = "";
    cfg_read("homing_mode", mode, sizeof(mode));

    const homing_provider_t *provider = NULL;
    for(size_t i = 0; i < sizeof(homing_providers) / sizeof(homing_providers[0]); i++) {
        if(!strcmp(mode, homing_providers[i].id))
            provider = &homing_providers[i];
    }
    if(provider == NULL) {
        if(!gfrelease_active())
            return Status_Unhandled;   /* none (or unset): core $H semantics, disabled */
        gfrelease_report();            /* and never the core's cycle over a released gantry */
        return Status_SystemGClock;
    }

    if(!(state == STATE_IDLE || state == STATE_ALARM))
        return Status_IdleError;

    if(provider->kind == HomingProvider_RunnerFd && gfrelease_active()) {
        gfrelease_report();
        return Status_SystemGClock;
    }

    if(provider->run == manual_home && !gfrelease_active()) {
        char on[8] = "";
        if(cfg_read("manual_home_release", on, sizeof(on)) != 0 || strcmp(on, "0") != 0)
            return gfrelease_for_home();
    }

    return provider->run(state);
}

bool gfhome_manual_mode (void)
{
    char mode[24] = "";

    return cfg_read("homing_mode", mode, sizeof(mode)) == 0 && !strcmp(mode, "manual");
}

status_code_t gfhome_manual (void)
{
    return manual_home(state_get());
}

static const sys_command_t homing_command_list[] = {
    { "H", home_cmd, { .flags = 0 }, { .str = NULL } }
};

static sys_commands_t homing_commands = {
    .n_commands = sizeof(homing_command_list) / sizeof(sys_command_t),
    .commands = homing_command_list
};

void gfhome_init (void)
{
    gfhome_invalidate();   /* a fresh controller is not homed */
    system_register_commands(&homing_commands);

    jog_cancel_chain = grbl.on_jog_cancel;
    grbl.on_jog_cancel = origin_jog_cancel;
}
