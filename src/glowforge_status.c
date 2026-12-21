/*
  glowforge_status.c - publish the controller's state for the machine daemon

  Part of grblHAL-glowforge. forgectrl cannot read the Grbl socket beside
  a sender (the session is one sender's at a time), so the
  panel cannot see what a sender sees. This module publishes it the
  other way, mirroring the cooling verdict file forgectrl already
  publishes for this controller: two files under one tmpfs directory,
  written atomically (tmp + rename), that any local reader may poll.

    grbl.settings   the $$ view - every $N=value line, captured from the
                    core's own settings report so the bytes match what a
                    sender sees. Rewritten when a setting changes and
                    when the derived floor moves (a precompute loads
                    the floor key into $35 in RAM without a settings
                    write, so the poll watches the value).
    grbl.state      one JSON object: ts_mono (CLOCK_MONOTONIC, for age),
                    the machine state and alarm code, the count of the
                    alarm-3 raises the laser module made itself
                    (alarm3_raised: a refused or canceled arm, the alarm
                    owed after a standstill reset, the emission witness;
                    the daemon tells them from a soft reset's), the sender session
                    (connected, generation, seconds connected, peer
                    address), the laser (armed window, arming wait, dose
                    model, its floor, the curve and the corner gamma), the
                    exact [GC:...] modal report
                    the sender would get, the feed and rapid override
                    percents, the travel limits in force (travel: the
                    low and high edge of X, Y and Z in machine
                    millimeters, null for an axis that is not homed and
                    so has no limit), and the driver version.
                    Rewritten on
                    change and on a slow heartbeat so age stays honest.

  Edges only, never a feed: position, buffer fill and live feed rate
  change per segment and stay with the kernel counters and the sender's
  own status polls. Everything here runs on the protocol thread (the
  realtime hook), and a write is a render into a small buffer, a
  compare, and an atomic rename only when something changed.

  The directory is /run/forgefirm. In a null-sink run GF_STATE_DIR, a
  test hook, moves it, so the host harnesses can point it at a workdir.
  A write that fails (a full tmpfs, no descriptor left) is logged once
  and retried on the heartbeat until one succeeds, which is logged too:
  the reader judges the file by its ts_mono meanwhile.

  grblHAL is free software: you can redistribute it and/or modify
  it under the terms of the GNU General Public License as published by
  the Free Software Foundation, either version 3 of the License, or
  (at your option) any later version.

  Copyright 2026 514 LLC d/b/a OpenGlow
  Written by Scott Wiederhold
  SPDX-License-Identifier: GPL-3.0-or-later
*/

#include "driver.h"
#include "glowforge_status.h"
#include "glowforge_io.h"
#include "glowforge_laser.h"
#include "serial.h"
#include "fflog.h"

#include "grbl/hal.h"
#include "grbl/report.h"
#include "grbl/settings.h"
#include "grbl/state_machine.h"
#include "grbl/system.h"

#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>

#define STATE_DIR_DEFAULT "/run/forgefirm"
#define HEARTBEAT_S 5.0

static char state_dir[128];
static bool active = false;
static bool failing;                /* the last pass failed a write: retried on the heartbeat */
static double retry_at;
static const char *fail_name;       /* the file and the error of the pass that failed */
static int fail_errno;
static bool settings_dirty = true;
static char last_state[896];        /* the state JSON minus ts_mono */
static double next_heartbeat;
static on_settings_changed_ptr settings_changed_chain;

static double mono_s (void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (double)ts.tv_sec + ts.tv_nsec / 1e9;
}

/* Capture writer: the core's report functions write through a
 * stream_write_ptr; pointed here they fill cap_buf instead. */
static char cap_buf[4096];
static size_t cap_len;

static void cap_write (const char *s)
{
    size_t n = strlen(s);
    if(cap_len + n >= sizeof(cap_buf))
        n = sizeof(cap_buf) - 1 - cap_len;
    memcpy(cap_buf + cap_len, s, n);
    cap_len += n;
    cap_buf[cap_len] = '\0';
}

/* Atomic publish: write whole, rename into place. A failure is noted
 * (the file, errno) for gfstatus_poll, which logs it and retries on the
 * heartbeat rather than every tick. */
static bool write_file (const char *name, const char *body, size_t len)
{
    char path[192], tmp[200];
    snprintf(path, sizeof(path), "%s/%s", state_dir, name);
    snprintf(tmp, sizeof(tmp), "%s.tmp", path);
    FILE *f = fopen(tmp, "we");
    if(f != NULL) {
        bool ok = fwrite(body, 1, len, f) == len;
        ok = fclose(f) == 0 && ok;
        if(ok && rename(tmp, path) == 0)
            return true;
        fail_errno = errno;
        unlink(tmp);
    } else
        fail_errno = errno;
    fail_name = name;
    return false;
}

static const char *state_name (sys_state_t st)
{
    switch(st) {
        case STATE_IDLE:        return "Idle";
        case STATE_CYCLE:       return "Run";
        case STATE_HOLD:        return "Hold";
        case STATE_JOG:         return "Jog";
        case STATE_HOMING:      return "Home";
        case STATE_ESTOP:
        case STATE_ALARM:       return "Alarm";
        case STATE_CHECK_MODE:  return "Check";
        case STATE_SAFETY_DOOR: return "Door";
        case STATE_SLEEP:       return "Sleep";
        case STATE_TOOL_CHANGE: return "Tool";
        default:                return "unknown";
    }
}

/* The settings file: the $$ view through the core's own reporter. The
 * report writes through hal.stream.write; swap it for the capture and
 * restore (the same redirection fs_ram uses for its settings dump). */
static bool publish_settings (void)
{
    stream_write_ptr saved = hal.stream.write;
    cap_len = 0;
    cap_buf[0] = '\0';
    hal.stream.write = cap_write;
    report_grbl_settings(true, NULL);
    hal.stream.write = saved;
    return write_file("grbl.settings", cap_buf, cap_len);
}

/* The state JSON. Rendered without ts_mono first so an unchanged state
 * costs a compare, not a write; the heartbeat rewrites it with a fresh
 * timestamp so the reader's age stays meaningful. False only when the
 * write failed; the next call then renders and writes again. */
static bool publish_state (bool force)
{
    /* The render costs a modal report and a JSON body; it runs only when
     * something cheap to read has changed, or the heartbeat is due. */
    static struct {
        sys_state_t state;
        uint8_t alarm;
        unsigned alarm3;
        bool connected, armed, arming;
        unsigned generation;
        int feed, rapid;
        float gamma;
        const char *lamp, *why;     /* the indication's words: static strings */
        uint8_t homed;
        work_envelope_t envelope;
    } seen;
    sys_state_t st_now = state_get();
    const char *lamp, *why;
    gflaser_indication(&lamp, &why);
    bool changed = force || st_now != seen.state || (uint8_t)sys.alarm != seen.alarm ||
                   gflaser_alarm3_count() != seen.alarm3 ||
                   serial_client_connected() != seen.connected ||
                   serial_client_generation() != seen.generation ||
                   gflaser_armed() != seen.armed || gflaser_arming() != seen.arming ||
                   gflaser_gamma() != seen.gamma ||
                   (int)sys.override.feed_rate != seen.feed ||
                   (int)sys.override.rapid_rate != seen.rapid ||
                   !seen.lamp || strcmp(lamp, seen.lamp) != 0 || strcmp(why, seen.why) != 0 ||
                   sys.homed.mask != seen.homed ||
                   memcmp(&sys.work_envelope, &seen.envelope, sizeof(seen.envelope)) != 0;
    if(!changed && mono_s() < next_heartbeat)
        return true;
    seen.state = st_now;
    seen.alarm = (uint8_t)sys.alarm;
    seen.alarm3 = gflaser_alarm3_count();
    seen.connected = serial_client_connected();
    seen.generation = serial_client_generation();
    seen.armed = gflaser_armed();
    seen.arming = gflaser_arming();
    seen.gamma = gflaser_gamma();
    seen.feed = (int)sys.override.feed_rate;
    seen.rapid = (int)sys.override.rapid_rate;
    seen.lamp = lamp;
    seen.why = why;
    seen.homed = sys.homed.mask;
    seen.envelope = sys.work_envelope;

    /* The limits the travel check holds a move to. It holds an axis only
     * once it is homed, which Z always is: it has its lens window. */
    char travel[3][40];
    for(uint_fast8_t a = X_AXIS; a <= Z_AXIS; a++) {
        if(sys.homed.mask & bit(a))
            snprintf(travel[a], sizeof(travel[a]), "[%.3f,%.3f]",
                     (double)sys.work_envelope.min.values[a], (double)sys.work_envelope.max.values[a]);
        else
            strcpy(travel[a], "null");
    }

    char modals[256] = "";
    cap_len = 0;
    cap_buf[0] = '\0';
    report_gcode_modes(cap_write);
    /* One line, "[GC:...]" with the line ending stripped. */
    size_t n = strcspn(cap_buf, "\r\n");
    if(n >= sizeof(modals))
        n = sizeof(modals) - 1;
    memcpy(modals, cap_buf, n);
    modals[n] = '\0';

    sys_state_t st = state_get();
    char body[sizeof(last_state)];
    snprintf(body, sizeof(body),
        "\"state\":\"%s\",\"alarm\":%d,\"alarm3_raised\":%u,"
        "\"indication\":{\"lamp\":\"%s\",\"why\":\"%s\"},"
        "\"sender\":{\"connected\":%s,\"generation\":%u,\"for_s\":%.0f,\"peer\":\"%s\"},"
        "\"laser\":{\"armed\":%s,\"arming\":%s,\"model\":\"%s\",\"floor_pct\":%g,\"curve\":\"%s\","
        "\"gamma\":%.2f},"
        "\"modals\":\"%s\","
        "\"overrides\":{\"feed\":%d,\"rapid\":%d},"
        "\"travel\":{\"x\":%s,\"y\":%s,\"z\":%s},"
        "\"driver\":\"%s\"}",
        state_name(st), (int)sys.alarm, seen.alarm3,
        lamp, why,
        serial_client_connected() ? "true" : "false",
        serial_client_generation(),
        serial_client_connected() ? mono_s() - serial_client_since() : 0.0,
        serial_client_peer(),
        gflaser_armed() ? "true" : "false",
        gflaser_arming() ? "true" : "false",
        gflaser_density() ? "density" : "analog",
        (double)settings.pwm_spindle.pwm_min_value,
        gflaser_curve(),
        (double)gflaser_gamma(),
        modals,
        (int)sys.override.feed_rate, (int)sys.override.rapid_rate,
        travel[X_AXIS], travel[Y_AXIS], travel[Z_AXIS],
        hal.driver_version ? hal.driver_version : "");

    double now = mono_s();
    if(!force && strcmp(body, last_state) == 0 && now < next_heartbeat)
        return true;
    strcpy(last_state, body);
    next_heartbeat = now + HEARTBEAT_S;

    char out[sizeof(body) + 48];
    int len = snprintf(out, sizeof(out), "{\"ts_mono\":%.3f,%s\n", now, body);
    if(write_file("grbl.state", out, (size_t)len))
        return true;
    last_state[0] = '\0';
    next_heartbeat = 0.0;
    return false;
}

static void onSettingsChanged (settings_t *stg, settings_changed_flags_t changed)
{
    settings_dirty = true;

    if(settings_changed_chain)
        settings_changed_chain(stg, changed);
}

void gfstatus_poll (void)
{
    /* A poll that runs inside a write waiting on the TX ring (its blocking
     * callback runs this hook) renders nothing: the core's reporters
     * share static buffers with the line still being written. */
    if(!active || serial_tx_blocked() || (failing && mono_s() < retry_at))
        return;

    /* The derived floor changes without a settings write (the spindle
     * precompute derives it in RAM): watch the value. */
    static float last_floor = -1.0f;
    if(settings.pwm_spindle.pwm_min_value != last_floor) {
        last_floor = settings.pwm_spindle.pwm_min_value;
        settings_dirty = true;
    }

    bool ok = true;
    if(settings_dirty) {
        settings_dirty = !publish_settings();
        ok = !settings_dirty;
    }
    ok = publish_state(false) && ok;

    /* One line per episode, at its start and at its end. */
    if(!ok && !failing)
        fflog(LOG_ERR, "gfstatus: %s/%s not published (%s): retrying every %.0f s",
              state_dir, fail_name, strerror(fail_errno), HEARTBEAT_S);
    else if(ok && failing)
        fflog(LOG_NOTICE, "gfstatus: the state files are published again");
    failing = !ok;
    if(failing)
        retry_at = mono_s() + HEARTBEAT_S;
}

void gfstatus_init (void)
{
    const char *dir = gfio_test_hook("GF_STATE_DIR");
    snprintf(state_dir, sizeof(state_dir), "%s",
             dir && *dir ? dir : STATE_DIR_DEFAULT);
    /* The daemon owns the directory on the machine; create it when
     * running standalone (a host harness workdir already exists). */
    mkdir(state_dir, 0755);
    struct stat sb;
    active = stat(state_dir, &sb) == 0 && S_ISDIR(sb.st_mode);

    settings_changed_chain = grbl.on_settings_changed;
    grbl.on_settings_changed = onSettingsChanged;
}
