/*
  cooling_test.c - host unit test for the cooling client's verdict tiers

  grblHAL is free software: you can redistribute it and/or modify it
  under the terms of the GNU General Public License as published by the
  Free Software Foundation, either version 3 of the License, or (at your
  option) any later version.

  Copyright 2026 514 LLC d/b/a OpenGlow
  Written by Scott Wiederhold
  SPDX-License-Identifier: GPL-3.0-or-later

  The cooling client reads the engine's verdict file and enforces it in
  process. This test includes the client source, publishes verdicts into
  a temporary file the way the engine does, and drives gfcool_poll():

  - inside an open armed window, a verdict named FIRE, CRASH, EMISSION, AIRFLOW or
    CRITICAL is the fail tier (the laser module is told to end the job),
    and every other fire_ok=false verdict, and a stale one, is the pause
    tier (the job is held, said once, and the latch is never written);
  - a verdict stamped ahead of the reader's clock, or stamped NaN, is no
    verdict, as a stale one is: fire stays blocked and the job is held;
  - a document without its closing brace is no verdict (the cache
    stands), and an absent fire_ok blocks and an absent hold holds;
  - inside the window a verdict that blocks fire holds the cycle whether
    or not it asks for the hold, and a jog under a holding verdict is
    canceled and said once, as is one under a stale verdict with the
    window open or M8 on;
  - the freshness deadline never wraps: one 2^31 ms in the past is stale,
    and before the first verdict nothing is fresh at any uptime, one in
    [2^31, 2^32) ms included (the client's clock is moved on there);
  - a clean verdict with resume_ok resumes the hold the client took, once
    the hold has completed;
  - the pause tier's lit deceleration is bounded: a hold the core did not
    take ends it and stops the job with a reset, and a hold that has not
    completed inside the longest stop the settings allow ends it too (at
    the defaults, at the floors, and at the 60 s cap), and it runs only
    under a fresh verdict: a stale one's hold is dark, and a verdict gone
    stale ends a lit deceleration for good;
  - outside the window a blocking verdict is neither tier;
  - every change of the armed bit is reported at once, whatever the
    sender's M8/M9 state;
  - the per-tick gate's input is the verdict's own fire_ok, without the
    engine's acknowledgment of the window, which gfcool_fire_ok() still
    waits on;
  - the acknowledgment is the window's own: a change of the window clears
    it at once, and a verdict read gives it again only when it began after
    the engine answered that window's report (its 200; a refused report
    answers only a harness that publishes its own verdicts);
  - no report answered for 3 s reads as a stale reporter, an answer the
    reporter stamps after the check has read its clock reads fresh, and
    the hold's log gets the last answer's age, the last report's, and the
    longest gap between two polls in the last 5 s;
  - an episode of unanswered reports is logged once at its start and once
    at its end, and a send that stops before an answer could be read (no
    socket, a connection that does not open, a request that is not
    written) is an unanswered report too;
  - a report secret that is not 32 hex digits is dropped and said once;
  - the verdict's reason goes to the sender once per change, and its
    latest warning once per change of the warning's number, the one
    standing on the file at the start included.
*/
#include <math.h>
#include <pthread.h>
#include <signal.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* --- controllable + observable stubs (defined before the include so the
   driver source links against them) ------------------------------------ */

static int   fail_calls;
static char  fail_name[16];
static bool  armed_val;                 /* gflaser_armed() */
static uint8_t cmds[32];
static int   ncmds;
static char  last_message[160];
static char  all_messages[4096];
static char  wr_log[32][48];
static int   wr_n;

void gflaser_verdict_fail (const char *name)
{ fail_calls++; snprintf(fail_name, sizeof(fail_name), "%s", name); }
bool gflaser_armed (void) { return armed_val; }
bool gflaser_resume_gate (void) { return false; }
bool gflaser_density (void) { return true; }
bool protocol_enqueue_realtime_command (uint8_t c) { if(ncmds < 32) cmds[ncmds] = c; ncmds++; return true; }
int  gfio_wr_attr (const char *attr, const char *val)
{
    if(wr_n < 32)
        snprintf(wr_log[wr_n], sizeof(wr_log[0]), "%s=%s", attr, val);
    wr_n++;
    return 0;
}
/* Log lines the test's own thread makes (the reporter thread's are not
   counted: it sends on its own clock). */
static pthread_t main_tid;
static int main_logs;
void fflog (int prio, const char *fmt, ...)
{
    (void)prio; (void)fmt;
    if(pthread_equal(pthread_self(), main_tid))
        main_logs++;
}

/* The client's clock, and the test's: CLOCK_MONOTONIC moved on by
   clock_offset_ms, so a case can stand at an uptime the host does not
   have. Zero for every case but the one that sets it. A case that sets
   clock_frozen stands the monotonic clock at clock_base: only the case's
   own steps move it, however long the host takes between them. */
#include <time.h>
static long long clock_offset_ms;
static int clock_frozen;
static struct timespec clock_base;
/* A case that sets answer_after_read has the reporter stamp an answer
   right after the test thread's next read of the clock, a millisecond
   later than that reading. */
static int answer_after_read;
static void answer_stamped_after (const struct timespec *ts);
static int offset_clock_gettime (clockid_t id, struct timespec *ts)
{
    int r = clock_gettime(id, ts);
    if(clock_frozen && id == CLOCK_MONOTONIC)
        *ts = clock_base;
    long long ns = (long long)ts->tv_sec * 1000000000LL + ts->tv_nsec + clock_offset_ms * 1000000LL;
    ts->tv_sec = (time_t)(ns / 1000000000LL);
    ts->tv_nsec = (long)(ns % 1000000000LL);
    if(answer_after_read && id == CLOCK_MONOTONIC && pthread_equal(pthread_self(), main_tid)) {
        answer_after_read = 0;
        answer_stamped_after(ts);
    }
    return r;
}
#define clock_gettime offset_clock_gettime

/* The reporter's send, stopped at a step when the test thread asks for it:
   no socket, a connection that does not open, a request that is not
   written. Every other call goes to the system's. */
#include <sys/socket.h>
#include <errno.h>
#include <unistd.h>
static int stop_socket, stop_connect, stop_write;
static int test_socket (int domain, int type, int proto)
{
    if(stop_socket && pthread_equal(pthread_self(), main_tid)) {
        errno = EMFILE;
        return -1;
    }
    return socket(domain, type, proto);
}
static int test_connect (int fd, const struct sockaddr *sa, socklen_t len)
{
    if(pthread_equal(pthread_self(), main_tid)) {
        if(stop_connect) {
            errno = ENETUNREACH;
            return -1;
        }
        if(stop_write)
            return 0;               /* open, as far as the send can tell: its write fails (EPIPE) */
    }
    return connect(fd, sa, len);
}
#define socket(d, t, p) test_socket(d, t, p)
#define connect(f, a, l) test_connect(f, a, l)

/* A read of the verdict file that takes its time: when a case sets
   slow_read, the next fopen moves the clock on 20 ms and records what the
   stepper producer would see from gfcool_decel_lit() while the read is
   under way. */
#include <stdio.h>
static int slow_read;
static int seen_during_read = -1;
static FILE *slow_fopen (const char *path, const char *mode);
#define fopen slow_fopen

/* --- driver source under test ---------------------------------------- */
#include "../src/glowforge_cooling.c"

#undef socket
#undef connect
static void answer_stamped_after (const struct timespec *ts)
{
    atomic_store(&rep_answered_ms, (uint64_t)ts->tv_sec * 1000 + (uint64_t)ts->tv_nsec / 1000000 + 1);
}

#undef fopen
static FILE *slow_fopen (const char *path, const char *mode)
{
    if(slow_read) {
        slow_read = 0;
        clock_offset_ms += 20;
        seen_during_read = gfcool_decel_lit();
    }
    return fopen(path, mode);
}

/* --- grbl core stubs (declared by the headers the source pulled in) --- */
system_t sys;
settings_t settings;
static sys_state_t cur_state = STATE_IDLE;
sys_state_t state_get (void) { return cur_state; }
static message_type_t last_type;
void report_message (const char *msg, message_type_t type)
{
    last_type = type;
    snprintf(last_message, sizeof(last_message), "%s", msg ? msg : "");
    size_t n = strlen(all_messages);
    snprintf(all_messages + n, sizeof(all_messages) - n, "%s\n", msg ? msg : "");
}

/* The lines the sender has been sent since the case's reset. */
static int message_lines (void)
{
    int n = 0;
    for(const char *p = all_messages; *p; p++)
        n += *p == '\n';
    return n;
}

/* --- test driver ----------------------------------------------------- */

static int failures;

#define CHECK(cond, msg) do { \
    if (cond) { printf("  ok: %s\n", msg); } \
    else { printf("  FAIL: %s\n", msg); failures++; } \
} while (0)

static char verdict_path[] = "/tmp/cooling_test.XXXXXX";
/* Fields a case adds to the published document (the ack_wait field). */
static const char *publish_extra = "";

/* Publish a verdict the way the engine does: the whole document, then a
   rename into place. age_s backdates ts_mono (a stale publisher); a
   negative age_s stamps it ahead of the reader's clock. */
static void publish (bool fire_ok, const char *name, bool hold, bool resume_ok,
                     bool armed, double age_s)
{
    char tmp[64];
    snprintf(tmp, sizeof(tmp), "%s.tmp", verdict_path);
    FILE *f = fopen(tmp, "w");
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    /* One millisecond back: the engine prints ts_mono to the
       millisecond, and a reader that follows within that millisecond
       must not see a timestamp from its future. */
    double now = (double)ts.tv_sec + ts.tv_nsec / 1e9 - 0.001;
    fprintf(f, "{\"seq\":1,\"ts_mono\":%.3f,\"fire_ok\":%s,\"verdict\":\"%s\",\"hold\":%s,"
               "\"resume_ok\":%s,\"armed\":%s,\"reason\":\"%s\"%s,\"down_c\":20.0,\"up_c\":20.0}\n",
            now - age_s, fire_ok ? "true" : "false", name, hold ? "true" : "false",
            resume_ok ? "true" : "false", armed ? "true" : "false",
            fire_ok ? "" : "test: fire blocked", publish_extra);
    fclose(f);
    rename(tmp, verdict_path);
    next_verdict_ms = mono_ms();        /* the next poll reads it */
    /* A stale file does not touch the cache; the cache expires on its
       own clock. A backdated publish models the engine gone for that
       long, so the cache's deadline is moved back the same way. */
    if(age_s > 0.0)
        atomic_store(&v_fresh_until_ms, mono_ms64() - 1);
}

/* Publish a document the engine never would: `rest` follows a fresh
   ts_mono, and the case writes the closing brace or leaves it out. */
static void publish_raw (const char *rest)
{
    char tmp[64];
    snprintf(tmp, sizeof(tmp), "%s.tmp", verdict_path);
    FILE *f = fopen(tmp, "w");
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    fprintf(f, "{\"seq\":1,\"ts_mono\":%.3f,%s\n", (double)ts.tv_sec + ts.tv_nsec / 1e9 - 0.001, rest);
    fclose(f);
    rename(tmp, verdict_path);
    next_verdict_ms = mono_ms();
}

/* A cut in progress: the job in its cycle, seen once under a clean
   verdict, as every running cut has been before a verdict turns on it. */
static void cut_in_progress (void)
{
    cur_state = STATE_CYCLE;
    publish(true, "OK", false, true, true, 0.0);
    gfcool_poll();
}

static bool enqueued (uint8_t c)
{
    for(int i = 0; i < ncmds && i < 32; i++)
        if(cmds[i] == c)
            return true;
    return false;
}

static bool wrote (const char *what)
{
    for(int i = 0; i < wr_n && i < 32; i++)
        if(!strcmp(wr_log[i], what))
            return true;
    return false;
}

/* Any write of the attribute, whatever its value. */
static bool wrote_attr (const char *attr)
{
    size_t n = strlen(attr);
    for(int i = 0; i < wr_n && i < 32; i++)
        if(!strncmp(wr_log[i], attr, n) && wr_log[i][n] == '=')
            return true;
    return false;
}

static void reset_state (void)
{
    fail_calls = 0;
    fail_name[0] = '\0';
    ncmds = 0;
    wr_n = 0;
    last_message[0] = all_messages[0] = '\0';
    cur_state = STATE_IDLE;
    memset(&sys, 0, sizeof(sys));
    armed_val = false;
    hold_ours = hold_asked = hold_refused = cycle_ok = op_held = false;
    hold_misses = 0;
    rehold_said = stale_warned = fallback_done = pause_said = jog_warned = false;
    atomic_store(&decel_lit, false);
    laser_on_window = false;
    coolant_reported.flood = Off;
    atomic_store(&v_fresh_until_ms, 0);
    v_reason_shown[0] = '\0';
    v_warning_shown = 0;
    publish_extra = "";
}

/* The reporter thread answers a window's report on its own clock (a
   refused report answers this harness). True once it has answered the
   current window's, waited for at most 2 s: a read the case needs to
   carry the acknowledgment begins after that. */
static bool window_answered (void)
{
    struct timespec step = { 0, 1000000L };
    for(int i = 0; i < 2000 && atomic_load(&rep_answered_gen) != win_gen; i++)
        nanosleep(&step, NULL);
    return atomic_load(&rep_answered_gen) == win_gen;
}

int main (void)
{
    int fd = mkstemp(verdict_path);
    if(fd < 0) {
        printf("FAIL: cannot create the verdict file\n");
        return 1;
    }
    close(fd);
    setenv("GF_VERDICT_FILE", verdict_path, 1);
    setenv("FORGECTRL_PORT", "1", 1);   /* the reporter's POSTs fail fast */
    setenv("GF_REPORT_SECRET", "not-a-secret", 1);
    main_tid = pthread_self();

    /* A null-sink run: the cases below publish to verdict_path (the test
       hook's gate is xy_scale_test's; the reporter sends to a port that
       refuses at once). A malformed report secret is dropped and said,
       never kept. */
    int logs0 = main_logs;
    gfcool_init();
    CHECK(report_secret[0] == '\0' && main_logs == logs0 + 1 && getenv("GF_REPORT_SECRET") == NULL,
          "a malformed report secret is dropped, said once, and out of the environment");

    printf("the armed bit is reported on every change:\n");

    reset_state();
    coolant_reported.flood = On;        /* the sender's M8 is already on */
    unsigned seq0 = rep_seq;
    gfcool_laser_armed(true);
    CHECK(rep_seq == seq0 + 1, "arming under M8 reports at once");
    CHECK(rep_armed, "the report carries armed");
    gfcool_laser_armed(true);
    CHECK(rep_seq == seq0 + 1, "an unchanged armed bit reports nothing");
    gfcool_laser_armed(false);
    CHECK(rep_seq == seq0 + 2 && !rep_armed, "disarming under M8 reports at once");

    printf("the per-tick gate's input against the arm-time gate:\n");

    reset_state();
    bool answered = window_answered();  /* the disarm's report, above */
    laser_on_window = true;
    publish(true, "OK", false, true, false, 0.0);
    verdict_read();
    CHECK(gfcool_verdict_fire_ok(), "the verdict's own fire_ok is the gate's input");
    CHECK(!gfcool_fire_ok(), "the arm-time gate still waits on the engine's acknowledgment");
    publish(true, "OK", false, true, true, 0.0);
    verdict_read();
    CHECK(answered && gfcool_fire_ok(), "the acknowledged verdict passes the arm-time gate");
    publish(true, "OK", false, true, true, 3.0);
    verdict_read();
    CHECK(!gfcool_verdict_fire_ok(), "a stale verdict is no verdict");
    reset_state();
    publish(true, "OK", false, true, true, NAN);
    verdict_read();
    CHECK(!gfcool_verdict_fire_ok(), "a verdict stamped NaN is no verdict");

    printf("a document the engine never writes:\n");

    /* A body without its closing brace is a torn or oversized read: the
       cache keeps the verdict it had. */
    reset_state();
    publish(true, "OK", false, true, true, 0.0);
    verdict_read();
    publish_raw("\"fire_ok\":false,\"verdict\":\"OVERTEMP\",\"hold\":true");
    verdict_read();
    CHECK(gfcool_verdict_fire_ok() && !atomic_load(&v_hold),
          "a document without its closing brace is no verdict: the cache stands");
    /* An absent key takes the safe side: no fire_ok blocks, no hold holds. */
    reset_state();
    publish_raw("\"verdict\":\"OK\",\"hold\":false,\"resume_ok\":true,\"armed\":true}");
    verdict_read();
    CHECK(!gfcool_verdict_fire_ok(), "a verdict without fire_ok blocks fire");
    publish_raw("\"fire_ok\":true,\"verdict\":\"OK\",\"resume_ok\":true,\"armed\":true}");
    verdict_read();
    CHECK(atomic_load(&v_hold), "a verdict without hold holds");

    printf("the tiers inside an open window:\n");

    /* The pause tier: OVERTEMP holds, says so once, writes no latch. */
    reset_state();
    armed_val = true;
    laser_on_window = true;
    cut_in_progress();
    publish(false, "OVERTEMP", true, false, true, 0.0);
    gfcool_poll();
    CHECK(fail_calls == 0, "OVERTEMP is not the fail tier");
    CHECK(enqueued(CMD_FEED_HOLD) && hold_ours, "the pause tier holds the job");
    CHECK(gfcool_decel_lit(), "the first hold of the episode decelerates lit");
    CHECK(pause_said, "the pause tier says what it did");
    CHECK(!wrote("cnc/laser_latch=1"), "the pause tier writes no latch");
    cur_state = STATE_HOLD;
    sys.holding_state = Hold_Pending;   /* still decelerating */
    gfcool_poll();
    CHECK(gfcool_decel_lit(), "the gate stays open while the head decelerates");
    sys.holding_state = Hold_Complete;
    publish(false, "OVERTEMP", true, false, true, 0.0);
    gfcool_poll();
    CHECK(!gfcool_decel_lit(), "the gate closes once the head has stopped");
    CHECK(pause_said, "a standing pause is said once, and not again");
    /* A ~ under the standing verdict: held again, dark this time. */
    cur_state = STATE_CYCLE;
    ncmds = 0;
    gfcool_poll();
    CHECK(enqueued(CMD_FEED_HOLD) && !gfcool_decel_lit(),
          "a resume under the standing verdict is held again with the gate closed");
    CHECK(hold_ours, "the hold taken again is the client's");
    cur_state = STATE_HOLD;
    /* The clean verdict resumes the hold the client took. */
    ncmds = 0;
    publish(true, "OK", false, true, true, 0.0);
    gfcool_poll();
    CHECK(enqueued(CMD_CYCLE_START) && !hold_ours, "the clean verdict resumes the hold the client took");
    CHECK(!pause_said, "the clean verdict ends the episode");
    CHECK(fail_calls == 0 && !wrote("cnc/laser_latch=1") && !wrote("cnc/laser_latch=0"),
          "the whole pause episode wrote no latch");
    CHECK(!gfcool_decel_lit(), "the clean verdict leaves no lit-deceleration grace behind");

    /* A cycle that starts under a verdict that already blocks fire (the
     * job sat at Idle, in a dwell or between two lines, when the verdict
     * turned): it is held, and no lit deceleration comes with the hold.
     * There is no cut in progress to finish, and its first move is dark. */
    reset_state();
    armed_val = true;
    laser_on_window = true;
    cur_state = STATE_IDLE;
    publish(false, "OVERTEMP", true, false, true, 0.0);
    gfcool_poll();
    cur_state = STATE_CYCLE;            /* the job's next cut starts */
    gfcool_poll();
    CHECK(enqueued(CMD_FEED_HOLD) && hold_ours, "a cycle that starts under the verdict is held");
    CHECK(!gfcool_decel_lit(), "and its hold is dark: the gate stays closed");

    /* A hold the core does not take (the sender's M53 P0 disables feed
     * hold): two requests in a row have been executed and the job is
     * still in its cycle. The lit deceleration ends there and the job is
     * stopped. A request the core has not executed yet is waited for, and
     * one executed request is not yet a refusal: the poll can run between
     * the core's taking a request and its acting on it. */
    reset_state();
    armed_val = true;
    laser_on_window = true;
    cut_in_progress();
    publish(false, "OVERTEMP", true, false, true, 0.0);
    gfcool_poll();
    CHECK(enqueued(CMD_FEED_HOLD) && gfcool_decel_lit(), "the pause tier asks for its hold, lit");
    sys.rt_exec_state = EXEC_FEED_HOLD; /* the request is still pending */
    ncmds = 0;
    gfcool_poll();
    CHECK(gfcool_decel_lit() && !enqueued(CMD_RESET), "a hold the core has not executed yet is waited for");
    sys.rt_exec_state = 0;              /* taken by the core, and the job is still in its cycle */
    ncmds = 0;
    gfcool_poll();
    CHECK(gfcool_decel_lit() && !enqueued(CMD_RESET) && enqueued(CMD_FEED_HOLD),
          "one request taken with the job still in its cycle is asked for again, not yet a refusal");
    ncmds = 0;
    gfcool_poll();                      /* the second one taken too, and still no hold */
    CHECK(!gfcool_decel_lit(), "a hold the core did not take ends the lit deceleration");
    CHECK(enqueued(CMD_RESET) && !enqueued(CMD_FEED_HOLD), "and the job is stopped with a reset");
    ncmds = 0;
    gfcool_poll();
    CHECK(ncmds == 0, "the stop is asked for once");

    /* The first request acted on between two polls: the job is in its
     * hold, and nothing is stopped. */
    reset_state();
    armed_val = true;
    laser_on_window = true;
    cur_state = STATE_CYCLE;
    publish(false, "OVERTEMP", true, false, true, 0.0);
    gfcool_poll();
    gfcool_poll();                      /* taken, not yet acted on: asked for again */
    cur_state = STATE_HOLD;             /* the core acts on the first */
    sys.holding_state = Hold_Pending;
    ncmds = 0;
    gfcool_poll();
    cur_state = STATE_CYCLE;            /* a resume under the standing verdict */
    gfcool_poll();
    gfcool_poll();
    CHECK(!enqueued(CMD_RESET), "a hold the core took between two polls is no refusal, and the count starts over at the next cycle");

    /* The lit deceleration's time bound: the longest stop the settings
     * allow, the largest of the axes' rate over acceleration, plus 0.5 s.
     * A hold that has not completed by then no longer holds the gate
     * open. At the board's defaults Y's stop is the longest (200 mm/s over
     * 590 mm/s^2, 339 ms; X 286 ms, Z 100 ms): 839 ms. At the floors, half
     * the defaults, Y again (200 over 295, 678 ms): 1178 ms. And a
     * nonsense acceleration, which the settings dispatch never leaves in
     * force, is held to the 60 s cap: 60.5 s. */
    static const struct {
        const char *what;
        float ax, ay, az;               /* $120-$122, mm/s^2 */
        long long bound_ms;
    } bounds[] = {
        { "the defaults", 700.0f, 590.0f, 50.0f, 839 },
        { "the floors", 350.0f, 295.0f, 25.0f, 1178 },
        { "a nonsense X acceleration", 1e-6f, 590.0f, 50.0f, 60500 },
    };
    for(int i = 0; i < 3; i++) {
        reset_state();
        clock_gettime(CLOCK_MONOTONIC, &clock_base);
        clock_frozen = 1;               /* the bound is judged on the case's clock alone */
        memset(&settings, 0, sizeof(settings));
        settings.axis[X_AXIS].max_rate = 12000.0f;
        settings.axis[Y_AXIS].max_rate = 12000.0f;
        settings.axis[Z_AXIS].max_rate = 300.0f;
        settings.axis[X_AXIS].acceleration = bounds[i].ax * 3600.0f;
        settings.axis[Y_AXIS].acceleration = bounds[i].ay * 3600.0f;
        settings.axis[Z_AXIS].acceleration = bounds[i].az * 3600.0f;
        armed_val = true;
        laser_on_window = true;
        cut_in_progress();
        publish(false, "OVERTEMP", true, false, true, 0.0);
        gfcool_poll();
        cur_state = STATE_HOLD;
        sys.holding_state = Hold_Pending;   /* decelerating, and it stays that way */
        /* The engine publishes every second and the client polls far more
           often, so the verdict stays fresh all the way to the bound. */
        for(long long left = bounds[i].bound_ms - 50; left > 0; left -= 1000) {
            clock_offset_ms += left < 1000 ? left : 1000;
            publish(false, "OVERTEMP", true, false, true, 0.0);
            gfcool_poll();
        }
        char msg[128];
        snprintf(msg, sizeof(msg), "%s: the gate stays open 50 ms inside the %lld ms bound",
                 bounds[i].what, bounds[i].bound_ms);
        CHECK(gfcool_decel_lit(), msg);
        clock_offset_ms += 100;
        publish(false, "OVERTEMP", true, false, true, 0.0);
        gfcool_poll();
        snprintf(msg, sizeof(msg), "%s: 50 ms past it, a hold that has not completed no longer holds it open",
                 bounds[i].what);
        CHECK(!gfcool_decel_lit(), msg);
        clock_frozen = 0;
    }

    /* A verdict that clears while the hold still decelerates: the core
     * drops a cycle start until the hold completes, so the client keeps
     * the hold and resumes it once the head has stopped. */
    reset_state();
    armed_val = true;
    laser_on_window = true;
    cut_in_progress();
    publish(false, "OVERTEMP", true, false, true, 0.0);
    gfcool_poll();
    cur_state = STATE_HOLD;
    sys.holding_state = Hold_Pending;
    ncmds = 0;
    publish(true, "OK", false, true, true, 0.0);
    gfcool_poll();
    CHECK(!enqueued(CMD_CYCLE_START) && hold_ours && !strstr(all_messages, "resuming"),
          "a verdict that clears while the hold decelerates resumes nothing yet, the hold kept");
    sys.holding_state = Hold_Complete;
    gfcool_poll();
    CHECK(enqueued(CMD_CYCLE_START) && !hold_ours && strstr(all_messages, "resuming"),
          "once the hold completes, the client resumes it");
    /* The operator's own feed hold inside the client's hold: the hold is
     * the operator's, and the verdict that clears resumes nothing. */
    hold_ours = true;
    ncmds = 0;
    all_messages[0] = '\0';
    gfcool_operator_hold();
    publish(true, "OK", false, true, true, 0.0);
    gfcool_poll();
    CHECK(!enqueued(CMD_CYCLE_START) && !hold_ours && !strstr(all_messages, "resuming") &&
          strstr(all_messages, "resume with ~"),
          "after the operator's own feed hold the clean verdict resumes nothing");
    /* The same while the client's hold still decelerates, and in the pass
     * where the client asked for its hold and the core has not taken it
     * yet (the job still in its cycle). */
    for (int when = 0; when < 2; when++) {
        cur_state = when ? STATE_CYCLE : STATE_HOLD;
        sys.holding_state = when ? Hold_NotHolding : Hold_Pending;
        hold_ours = true;
        sys.rt_exec_state = when ? EXEC_FEED_HOLD : 0;     /* the client's request, not yet taken */
        gfcool_operator_hold();
        sys.rt_exec_state = 0;
        cur_state = STATE_HOLD;
        sys.holding_state = Hold_Complete;
        ncmds = 0;
        publish(true, "OK", false, true, true, 0.0);
        gfcool_poll();
        CHECK(!enqueued(CMD_CYCLE_START) && !hold_ours,
              when ? "a feed hold before the core took the client's hold is the operator's: no resume"
                   : "a feed hold during the client's lit deceleration is the operator's: no resume");
    }

    /* The operator's ! in the client's pass, then a poll that runs again
     * before the core acts on the hold (a status report written to a full
     * transmit ring runs the hook between the core's take and its act): the
     * hold stays the operator's, and the clear resumes nothing. */
    reset_state();
    armed_val = true;
    laser_on_window = true;
    cut_in_progress();
    publish(false, "OVERTEMP", true, false, true, 0.0);
    gfcool_poll();                      /* the client's pass: hold_take, the claim */
    gfcool_operator_hold();             /* the operator's ! in the same pass */
    sys.rt_exec_state = 0;              /* the core took the request, the job still in its cycle */
    gfcool_poll();                      /* the pass run inside the core's status write */
    int reclaimed = hold_ours;
    cur_state = STATE_HOLD;             /* the core acts on the hold */
    sys.holding_state = Hold_Complete;
    ncmds = 0;
    publish(true, "OK", false, true, true, 0.0);
    gfcool_poll();
    CHECK(!reclaimed && !enqueued(CMD_CYCLE_START),
          "a poll before the core acts on the hold takes no claim back from the operator's !: no resume");
    /* The operator's hold ends with that hold: the cycle the operator
     * resumes is a new one, and a verdict's hold in it is the client's. */
    cur_state = STATE_CYCLE;
    sys.holding_state = Hold_NotHolding;
    cut_in_progress();
    publish(false, "OVERTEMP", true, false, true, 0.0);
    gfcool_poll();
    CHECK(hold_ours, "in the cycle the operator resumed, a verdict's hold is the client's again");
    /* The operator's ! first (the job in its cycle, no claim yet), then,
     * before the core has acted on it, a poll that reads a pause-tier
     * verdict (a hook pass run by a blocked write): no claim. */
    reset_state();
    armed_val = true;
    laser_on_window = true;
    cut_in_progress();
    gfcool_operator_hold();             /* the operator's !, the core not yet in its hold */
    publish(false, "OVERTEMP", true, false, true, 0.0);
    gfcool_poll();                      /* still Cycle: hold_take claims it */
    int claimed2 = hold_ours;
    cur_state = STATE_HOLD;
    sys.holding_state = Hold_Complete;
    ncmds = 0;
    publish(true, "OK", false, true, true, 0.0);
    gfcool_poll();
    CHECK(!claimed2 && !enqueued(CMD_CYCLE_START),
          "an operator's ! the core has not acted on, then the verdict: the client claims nothing, no resume");

    /* The same after a cut run clean (a lit deceleration would be due):
     * the client asks for the hold all the same, claims none, and starts
     * no lit deceleration of its own. */
    reset_state();
    armed_val = true;
    laser_on_window = true;
    cut_in_progress();
    publish(true, "OK", false, true, true, 0.0);
    gfcool_poll();                      /* a cut in progress under a clean verdict */
    gfcool_operator_hold();             /* the operator's !, the core not yet in its hold */
    ncmds = 0;
    publish(false, "OVERTEMP", true, false, true, 0.0);
    gfcool_poll();
    CHECK(enqueued(CMD_FEED_HOLD) && !hold_ours && !gfcool_decel_lit(),
          "after the operator's !, the client asks for the hold, claims none, and lights no deceleration");

    /* Under the operator's hold too, a hold the core does not take ends
     * at the second miss with the reset. */
    reset_state();
    armed_val = true;
    laser_on_window = true;
    cut_in_progress();
    gfcool_operator_hold();
    publish(false, "OVERTEMP", true, false, true, 0.0);
    ncmds = 0;
    gfcool_poll();                      /* asks */
    sys.rt_exec_state = 0;
    gfcool_poll();                      /* the core executed it, the job still in its cycle: a miss */
    sys.rt_exec_state = 0;
    gfcool_poll();                      /* the second: the reset */
    CHECK(enqueued(CMD_RESET), "a hold the core does not take ends with the reset under the operator's hold too");

    /* A fail-tier verdict (EMISSION) inside a cooling hold the operator
     * made theirs ends the job, as in a cycle, and nothing resumes it. */
    reset_state();
    armed_val = true;
    laser_on_window = true;
    cut_in_progress();
    publish(false, "OVERTEMP", true, false, true, 0.0);
    gfcool_poll();
    cur_state = STATE_HOLD;
    sys.holding_state = Hold_Complete;
    gfcool_operator_hold();
    publish(false, "EMISSION", true, false, true, 0.0);
    gfcool_poll();
    CHECK(fail_calls == 1 && !strcmp(fail_name, "EMISSION"),
          "EMISSION inside the operator's cooling hold is the fail tier");
    ncmds = 0;
    publish(true, "OK", false, true, true, 0.0);
    gfcool_poll();
    CHECK(!enqueued(CMD_CYCLE_START), "and nothing resumes it after");

    /* A fault that waits for its Acknowledge: the cause gone, the verdict
     * ACK (fire blocked, no hold, resume_ok): the held job stays held, and
     * the Acknowledge (a clean verdict) resumes it. */
    reset_state();
    armed_val = true;
    laser_on_window = true;
    cur_state = STATE_CYCLE;
    publish(false, "SENSOR", true, false, true, 0.0);
    gfcool_poll();
    CHECK(hold_ours, "SENSOR holds the job");
    cur_state = STATE_HOLD;
    sys.holding_state = Hold_Complete;
    laser_on_window = false;            /* the window closed during the hold */
    armed_val = false;
    ncmds = 0;
    publish(false, "ACK", false, true, false, 0.0);
    gfcool_poll();
    gfcool_poll();
    CHECK(!enqueued(CMD_CYCLE_START) && hold_ours, "under ACK the held job is not resumed");
    publish(true, "OK", false, true, false, 0.0);
    gfcool_poll();
    CHECK(enqueued(CMD_CYCLE_START) && !hold_ours, "the Acknowledge resumes it");

    /* The acknowledgment is its own field: ack_wait says a fault waits
     * for its Acknowledge under any verdict name, the name ACK says it
     * without the field, a document without the field says nothing, and
     * a stale verdict says nothing at all. */
    reset_state();
    publish_extra = ",\"ack_wait\":true";
    publish(false, "OVERTEMP", true, false, false, 0.0);
    verdict_read();
    CHECK(gfcool_ack_waits(), "ack_wait true under another verdict's name: a fault waits for its Acknowledge");
    publish_extra = "";
    publish(false, "OVERTEMP", true, false, false, 0.0);
    verdict_read();
    CHECK(!gfcool_ack_waits(), "no ack_wait field reads as false");
    publish_extra = ",\"ack_wait\":false";
    publish(false, "ACK", false, true, false, 0.0);
    verdict_read();
    CHECK(gfcool_ack_waits(), "the name ACK still says it");
    publish_extra = ",\"ack_wait\":true";
    publish(false, "OVERTEMP", true, false, false, 0.0);
    verdict_read();
    atomic_store(&v_fresh_until_ms, mono_ms64() - 1);
    CHECK(!gfcool_ack_waits(), "a stale verdict's ack_wait says nothing");
    /* The control panel's prompt that has the machine's button is its own
     * field too: button_reserved says so under any name, a document
     * without it says nothing, and a stale verdict says nothing at all. */
    reset_state();
    publish_extra = ",\"button_reserved\":true";
    publish(false, "BUTTON", false, true, false, 0.0);
    verdict_read();
    CHECK(gfcool_button_reserved(), "button_reserved true: a prompt on the panel has the button");
    publish_extra = "";
    publish(false, "BUTTON", false, true, false, 0.0);
    verdict_read();
    CHECK(!gfcool_button_reserved(), "no button_reserved field reads as false");
    publish_extra = ",\"button_reserved\":true";
    publish(false, "COLD", true, false, false, 0.0);
    verdict_read();
    atomic_store(&v_fresh_until_ms, mono_ms64() - 1);
    CHECK(!gfcool_button_reserved(), "a stale verdict's button_reserved says nothing");
    publish_extra = "";
    /* And the held job is not resumed under it, whatever the name. */
    reset_state();
    hold_ours = true;
    cur_state = STATE_HOLD;
    sys.holding_state = Hold_Complete;
    publish_extra = ",\"ack_wait\":true";
    publish(false, "EXT", false, true, false, 0.0);
    gfcool_poll();
    CHECK(!enqueued(CMD_CYCLE_START) && hold_ours, "under ack_wait the held job is not resumed, whatever the name");
    publish_extra = "";

    /* A second episode says so again. */
    reset_state();
    armed_val = true;
    laser_on_window = true;
    cur_state = STATE_CYCLE;
    publish(false, "COLD", true, false, true, 0.0);
    gfcool_poll();
    CHECK(hold_ours && pause_said, "COLD is the pause tier");

    /* The fail tier, by name. */
    static const char *fail_names[] = { "FIRE", "CRASH", "EMISSION", "AIRFLOW", "CRITICAL" };
    for(int i = 0; i < 5; i++) {
        reset_state();
        armed_val = true;
        laser_on_window = true;
        cur_state = STATE_CYCLE;
        publish(false, fail_names[i], true, false, true, 0.0);
        gfcool_poll();
        char msg[64];
        snprintf(msg, sizeof(msg), "%s inside the window is the fail tier", fail_names[i]);
        CHECK(fail_calls == 1 && !strcmp(fail_name, fail_names[i]) && !pause_said, msg);
    }
    static const char *pause_names[] = { "FAULT", "SENSOR", "WARMUP", "BUMP", "FLAME" };
    for(int i = 0; i < 5; i++) {
        reset_state();
        armed_val = true;
        laser_on_window = true;
        cur_state = STATE_CYCLE;
        publish(false, pause_names[i], true, false, true, 0.0);
        gfcool_poll();
        char msg[64];
        snprintf(msg, sizeof(msg), "%s inside the window is the pause tier", pause_names[i]);
        CHECK(fail_calls == 0 && hold_ours && pause_said, msg);
    }

    /* The pause tier as a held job with its window closed meets it
       (gfcool_hold_stands): a fresh verdict that blocks firing short of
       the fail tier, a fault waiting for its Acknowledge included. The
       fail tier, a clean verdict and a stale one are not it. */
    reset_state();
    publish(false, "OVERTEMP", true, false, false, 0.0);
    verdict_read();
    CHECK(gfcool_hold_stands(), "OVERTEMP over a closed window is a standing hold");
    publish(false, "ACK", false, true, false, 0.0);
    verdict_read();
    CHECK(gfcool_hold_stands(), "so is a fault waiting for its Acknowledge");
    publish(false, "CRITICAL", true, false, false, 0.0);
    verdict_read();
    CHECK(!gfcool_hold_stands(), "the fail tier is not");
    publish(true, "OK", false, true, false, 0.0);
    verdict_read();
    CHECK(!gfcool_hold_stands(), "a verdict that lets the laser fire is not");
    publish(false, "OVERTEMP", true, false, false, 0.0);
    verdict_read();
    atomic_store(&v_fresh_until_ms, mono_ms64() - 1);     /* the same verdict, gone stale */
    CHECK(!gfcool_hold_stands(), "a stale verdict is not");

    /* A stale verdict inside the window is the pause tier, with the
       fallback airflow once. */
    reset_state();
    armed_val = true;
    laser_on_window = true;
    cur_state = STATE_CYCLE;
    publish(true, "OK", false, true, true, 3.0);
    gfcool_poll();
    CHECK(fail_calls == 0 && pause_said, "a stale verdict inside the window is the pause tier");
    CHECK(enqueued(CMD_FEED_HOLD), "a stale verdict holds the job");
    CHECK(wrote("thermal/exhaust_pwm=" FB_EXHAUST), "a stale verdict writes the fallback airflow");
    CHECK(!wrote("cnc/laser_latch=1"), "a stale verdict writes no latch");
    CHECK(!wrote_attr("thermal/heater_pwm"), "a stale verdict writes no heater duty");
    /* The engine returns clean: the job resumes. */
    cur_state = STATE_HOLD;
    sys.holding_state = Hold_Complete;
    ncmds = 0;
    publish(true, "OK", false, true, true, 0.0);
    gfcool_poll();
    CHECK(enqueued(CMD_CYCLE_START) && !hold_ours && !pause_said, "the restored engine resumes");

    /* A stale verdict vouches for nothing: its hold over a cut in
       progress runs dark, and a verdict that comes back fresh but
       blocking while the head still slows down does not relight it. */
    reset_state();
    armed_val = true;
    laser_on_window = true;
    cut_in_progress();
    publish(true, "OK", false, true, true, 3.0);
    gfcool_poll();
    CHECK(enqueued(CMD_FEED_HOLD) && !gfcool_decel_lit(), "a stale verdict's hold over a cut runs dark");
    cur_state = STATE_HOLD;
    sys.holding_state = Hold_Pending;
    publish(false, "OVERTEMP", true, false, true, 0.0);
    gfcool_poll();
    CHECK(!gfcool_decel_lit(), "a fresh pause verdict after it does not relight the deceleration");
    /* A lit deceleration whose verdict expired between two polls, with no
       reader in between (an M3 cut, whose segments send no update), stays
       dark when the next poll is the read that brings back a fresh, still
       blocking verdict: the poll ends it before it reads. */
    reset_state();
    armed_val = true;
    laser_on_window = true;
    cut_in_progress();
    publish(false, "OVERTEMP", true, false, true, 0.0);
    gfcool_poll();
    CHECK(gfcool_decel_lit(), "a fresh pause verdict over a cut decelerates lit");
    cur_state = STATE_HOLD;
    sys.holding_state = Hold_Pending;
    atomic_store(&v_fresh_until_ms, mono_ms64() - 1);  /* expired, and nothing reads it before the poll */
    publish(false, "OVERTEMP", true, false, true, 0.0);
    gfcool_poll();
    CHECK(!gfcool_decel_lit(), "and the read poll that brings a blocking verdict back fresh does not relight it");
    /* The cache expires inside the read poll itself, after its freshness
       check and before the read stores the new deadline: the producer sees
       the deceleration dark during the read, and the read that brings the
       blocking verdict back fresh does not relight it. */
    reset_state();
    armed_val = true;
    laser_on_window = true;
    cut_in_progress();
    publish(false, "OVERTEMP", true, false, true, 0.0);
    gfcool_poll();
    CHECK(gfcool_decel_lit(), "a fresh pause verdict over a cut decelerates lit again");
    cur_state = STATE_HOLD;
    sys.holding_state = Hold_Pending;
    atomic_store(&v_fresh_until_ms, mono_ms64() + 10);     /* fresh for 10 ms more */
    publish(false, "OVERTEMP", true, false, true, 0.0);
    slow_read = 1;
    gfcool_poll();
    CHECK(seen_during_read == 0, "the verdict gone stale ends the lit deceleration at once, mid-read");
    CHECK(!gfcool_decel_lit(), "a deceleration the producer saw dark during the read is not relit by that read");
    clock_offset_ms = 0;

    /* A verdict stamped ahead of the reader's clock is no verdict, as a
       stale one is: fire stays blocked and the job is held. The cache
       has expired before the read, so only an accepted document opens
       the gate. */
    static const double ahead_s[] = { 0.25, 5.0 };
    for(int i = 0; i < 2; i++) {
        reset_state();
        armed_val = true;
        laser_on_window = true;
        cur_state = STATE_CYCLE;
        atomic_store(&v_fresh_until_ms, mono_ms64() - 1);
        publish(true, "OK", false, true, true, -ahead_s[i]);
        gfcool_poll();
        char msg[96];
        snprintf(msg, sizeof(msg), "a stamp %g s ahead of the clock is no verdict: fire blocked, the job held",
                 ahead_s[i]);
        CHECK(!gfcool_verdict_fire_ok() && enqueued(CMD_FEED_HOLD), msg);
    }

    /* The enforcement runs on every poll from the cache, not only when
       the file is read: a cache that expires between two reads holds
       the job at once, in the tick the fire gate closes. */
    reset_state();
    armed_val = true;
    laser_on_window = true;
    cur_state = STATE_CYCLE;
    publish(true, "OK", false, true, true, 0.0);
    gfcool_poll();                      /* reads the file; the next read is 500 ms away */
    CHECK(!enqueued(CMD_FEED_HOLD) && !hold_ours, "a clean verdict holds nothing");
    atomic_store(&v_fresh_until_ms, mono_ms64() - 1);
    gfcool_poll();
    CHECK(enqueued(CMD_FEED_HOLD) && hold_ours,
          "a cache that expires between reads holds the job before the next read");
    CHECK(pause_said, "and says so");

    /* Outside the window a blocking verdict is neither tier. */
    reset_state();
    armed_val = false;
    cur_state = STATE_IDLE;
    publish(false, "AIRFLOW", true, false, false, 0.0);
    gfcool_poll();
    CHECK(fail_calls == 0 && !pause_said && !hold_ours, "a blocking verdict outside the window is neither tier");

    /* Inside the window a verdict that blocks fire holds the cycle
       whether or not it asks for the hold. */
    reset_state();
    armed_val = true;
    laser_on_window = true;
    cut_in_progress();
    ncmds = 0;
    publish(false, "SENSOR", false, false, true, 0.0);
    gfcool_poll();
    CHECK(enqueued(CMD_FEED_HOLD), "a verdict that blocks fire without asking for the hold holds the cycle");

    /* A jog under a holding verdict is canceled (grblHAL holds no jog),
       and said once. */
    reset_state();
    cur_state = STATE_JOG;
    publish(false, "SENSOR", true, false, false, 0.0);
    gfcool_poll();
    bool jog_canceled = enqueued(CMD_JOG_CANCEL);
    publish(false, "SENSOR", true, false, false, 0.0);
    gfcool_poll();
    const char *first = strstr(all_messages, "jog canceled on the cooling verdict");
    CHECK(jog_canceled && first != NULL && strstr(first + 1, "jog canceled on the cooling verdict") == NULL,
          "a jog under a holding verdict is canceled, and said once");

    /* So is a jog under a stale verdict, with the window open or M8 on:
       the cooling service is lost. */
    reset_state();
    laser_on_window = true;
    cur_state = STATE_JOG;
    publish(true, "OK", false, true, true, 3.0);
    gfcool_poll();
    CHECK(enqueued(CMD_JOG_CANCEL), "a jog under a stale verdict is canceled");
    reset_state();
    coolant_reported.flood = On;        /* M8 on, no window */
    cur_state = STATE_JOG;
    publish(true, "OK", false, true, true, 3.0);
    gfcool_poll();
    CHECK(enqueued(CMD_JOG_CANCEL), "a jog under a stale verdict with M8 on and no window is canceled");
    coolant_reported.flood = Off;

    printf("the freshness deadline at any distance and any uptime:\n");

    /* The client's clock stands at an uptime in [2^31, 2^32) ms (mod
       2^32), where a 32-bit deadline of 0 reads ahead of it. */
    struct timespec real;
    clock_gettime(CLOCK_MONOTONIC, &real);
    long long real_ms = (long long)real.tv_sec * 1000 + real.tv_nsec / 1000000 - clock_offset_ms;
    clock_offset_ms = 3000000000LL - (real_ms % 4294967296LL);

    /* A verdict that stopped refreshing 2^31 ms ago is as stale as one
       that stopped a second ago: the deadline never wraps into fresh. */
    reset_state();
    publish(true, "OK", false, true, true, 0.0);
    verdict_read();
    CHECK(gfcool_verdict_fire_ok(), "a fresh verdict permits fire");
    atomic_store(&v_fresh_until_ms, mono_ms64() - (1ull << 31));
    CHECK(!verdict_fresh() && !gfcool_verdict_fire_ok() && !gfcool_run_ack(),
          "a deadline 2^31 ms in the past is stale: fire blocked");

    /* Before any verdict there is no verdict at that uptime: the stale
       branch runs (the fallback for an open window). */
    reset_state();
    unlink(verdict_path);
    laser_on_window = true;
    armed_val = true;
    cur_state = STATE_CYCLE;
    uint64_t uptime = mono_ms64() % 4294967296ULL;
    gfcool_poll();
    CHECK(uptime >= 2147483648ULL && !verdict_fresh() && !gfcool_verdict_fire_ok() && stale_warned &&
          strstr(all_messages, "cooling service lost") != NULL,
          "at an uptime in [2^31, 2^32) ms no verdict is fresh before the first: fire blocked, the fallback runs");

    /* The clock itself is 64 bits wide: a verdict read a second before the
       millisecond count passes 2^32 is stale 4 s after it, never fresh
       again on a count that wrapped. */
    clock_offset_ms = 0;
    clock_gettime(CLOCK_MONOTONIC, &real);
    real_ms = (long long)real.tv_sec * 1000 + real.tv_nsec / 1000000;
    clock_offset_ms = (real_ms / 4294967296LL + 1) * 4294967296LL - 1000 - real_ms;
    reset_state();
    publish(true, "OK", false, true, true, 0.0);
    verdict_read();
    CHECK(gfcool_verdict_fire_ok(), "a verdict read just under 2^32 ms is fresh");
    clock_offset_ms += 5000;
    CHECK(!verdict_fresh() && !gfcool_verdict_fire_ok(), "past 2^32 ms, 5 s on, it is stale");
    clock_offset_ms = 0;

    printf("the acknowledgment is the window's own, and an unanswered reporter is seen:\n");

    /* The engine's answer is its 200; a refused connection answers only a
       harness that stands in for the engine. Off for the cases below, so
       the reporter thread's own sends (to a port that refuses) answer
       nothing while they run. */
    CHECK(report_answered(false, "HTTP/1.1 200 OK\r\n", 17) &&
          !report_answered(false, "HTTP/1.1 403 Forbidden\r\n", 24) &&
          !report_answered(false, "", -1), "only the engine's 200 answers a report");
    CHECK(report_answered(true, NULL, 0) == harness_engine && harness_engine,
          "a refused report answers the harness that publishes its own verdicts");
    harness_engine = false;
    CHECK(!report_answered(true, NULL, 0), "and nothing else");
    {
        /* An episode of unanswered reports is logged once at its start and
           once at its end. */
        bool unanswered = false;
        int l0 = main_logs;
        report_note(&unanswered, false, false, "HTTP/1.1 403 Forbidden\r\n", 24);
        report_note(&unanswered, false, true, NULL, 0);
        int during = main_logs - l0;
        report_note(&unanswered, true, false, "HTTP/1.1 200 OK\r\n", 17);
        report_note(&unanswered, true, false, "HTTP/1.1 200 OK\r\n", 17);
        CHECK(during == 1 && main_logs == l0 + 2,
              "unanswered reports are logged once at the episode's start and once at its end");
    }
    {
        struct timespec settle = { 0, 100 * 1000000L };
        nanosleep(&settle, NULL);       /* a send already under way ends */
    }
    {
        /* A send that stops before an answer could be read is an unanswered
           report too: each of the three stops starts an episode. (The
           reporter thread is idle here: nothing hands it a report.) */
        static const struct { int *stop; const char *what; } stops[] = {
            { &stop_socket, "a send with no socket is an unanswered report, and logged" },
            { &stop_connect, "a send whose connection does not open is an unanswered report, and logged" },
            { &stop_write, "a send whose request is not written is an unanswered report, and logged" },
        };
        bool was = report_unanswered;
        signal(SIGPIPE, SIG_IGN);       /* the write to a socket that never connected */
        for(int i = 0; i < 3; i++) {
            report_unanswered = false;
            int l0 = main_logs;
            *stops[i].stop = 1;
            bool sent = report_send("run", true);
            *stops[i].stop = 0;
            CHECK(!sent && report_unanswered && main_logs == l0 + 1, stops[i].what);
        }
        report_unanswered = was;
    }

    /* A window's change clears the acknowledgment read for the last one at
       once, and a read gives it again only once it began after the engine
       answered this window's report. */
    reset_state();
    publish(true, "OK", false, true, true, 0.0);
    atomic_store(&rep_answered_gen, win_gen);
    verdict_read();
    gfcool_laser_armed(true);
    CHECK(!gfcool_run_ack(), "a window that opens has no acknowledgment of the last");
    verdict_read();
    CHECK(!gfcool_run_ack(), "a read begun before its report was answered gives none");
    atomic_store(&rep_answered_gen, win_gen);
    verdict_read();
    CHECK(gfcool_run_ack() && gfcool_fire_ok(), "a read begun after it was answered gives it");
    gfcool_laser_armed(false);
    CHECK(!gfcool_run_ack(), "the close takes it off at once");

    /* No report answered for 3 s: the reporter reads stale. */
    atomic_store(&rep_answered_ms, mono_ms64() - REPORT_STALE_MS - 1);
    CHECK(gfcool_report_stale(), "no report answered for 3 s reads stale");
    atomic_store(&rep_answered_ms, mono_ms64());
    CHECK(!gfcool_report_stale(), "an answered report reads fresh");
    /* The reporter thread stamps its answer between the check's read of
       the clock and its read of the stamp: the answer is a millisecond
       newer than the clock's reading, and fresh. */
    answer_after_read = 1;
    CHECK(!gfcool_report_stale(), "an answer stamped after the check read its clock reads fresh");

    /* What the hold is logged with. The engine's last answer at T; polls
       at T, T + 400, T + 2900 and T + 3000, a report handed over at T and,
       its period up, at T + 2900 (the reports go unanswered: the harness
       answers none here). At T + 3600 the answer is 3600 ms old, the last
       report 700 ms, and the longest gap between two polls is 2500 ms, the
       100 ms gap after it notwithstanding. */
    reset_state();
    clock_gettime(CLOCK_MONOTONIC, &clock_base);
    clock_frozen = 1;
    poll_last_ms = poll_gap_ms = poll_gap_at_ms = 0;
    atomic_store(&rep_answered_ms, mono_ms64());
    next_report_ms = mono_ms();
    gfcool_poll();
    static const int poll_steps_ms[] = { 400, 2500, 100 };
    for(int i = 0; i < 3; i++) {
        clock_offset_ms += poll_steps_ms[i];
        gfcool_poll();
    }
    clock_offset_ms += 600;
    uint32_t age_answer, age_handed, gap;
    gfcool_report_ages(&age_answer, &age_handed, &gap);
    CHECK(age_answer == 3600 && age_handed == 700 && gap == 2500,
          "the hold's log gets the last answer's age, the last report's, and the longest poll gap");
    /* The gap is kept 5 s: polls a second apart after it leave it standing
       at T + 7600, 4.7 s after it ended, and the poll at T + 8600 puts its
       own gap in its place. */
    for(int i = 0; i < 4; i++) {
        clock_offset_ms += 1000;
        gfcool_poll();
    }
    gfcool_report_ages(&age_answer, &age_handed, &gap);
    bool kept = gap == 2500;
    clock_offset_ms += 1000;
    gfcool_poll();
    gfcool_report_ages(&age_answer, &age_handed, &gap);
    CHECK(kept && gap == 1000, "a poll gap is kept for 5 s, then the next poll's own takes its place");
    clock_frozen = 0;
    clock_offset_ms = 0;
    poll_last_ms = 0;                   /* the clock is moved back: the next poll measures no gap */
    {
        struct timespec settle = { 0, 100 * 1000000L };
        nanosleep(&settle, NULL);       /* the sends those polls handed over end */
    }
    harness_engine = true;

    printf("the engine's reason and its latest warning, relayed to the sender:\n");

    reset_state();
    publish_extra = ",\"warning\":\"head accelerometer not answering - crash watch off\",\"warning_seq\":1";
    publish(true, "OK", false, true, false, 0.0);
    gfcool_poll();
    CHECK(!strcmp(all_messages, "head accelerometer not answering - crash watch off\n") &&
          last_type == Message_Warning, "at the start, the warning standing on the file: one warning line");
    publish(true, "OK", false, true, false, 0.0);
    gfcool_poll();
    CHECK(message_lines() == 1, "the same number again relays nothing");
    publish_extra = ",\"warning\":\"laser supply power-good dropped\",\"warning_seq\":2";
    publish(true, "OK", false, true, false, 0.0);
    gfcool_poll();
    CHECK(message_lines() == 2 && !strcmp(last_message, "laser supply power-good dropped") &&
          last_type == Message_Warning, "a new number relays its warning, one line");
    publish(false, "OVERTEMP", true, false, false, 0.0);
    gfcool_poll();
    CHECK(message_lines() == 3 && !strcmp(last_message, "test: fire blocked") && last_type == Message_Warning,
          "a new reason is relayed as before, one line, and the unmoved number adds none");
    publish(false, "OVERTEMP", true, false, false, 0.0);
    gfcool_poll();
    CHECK(message_lines() == 3, "the same reason again relays nothing");
    publish(true, "OK", false, true, false, 0.0);
    gfcool_poll();
    publish_extra = ",\"warning\":\"thermal cooldown timed out\",\"warning_seq\":3";
    publish(false, "OVERTEMP", true, false, false, 0.0);
    gfcool_poll();
    size_t am = strlen(all_messages), tail = strlen("test: fire blocked\nthermal cooldown timed out\n");
    CHECK(message_lines() == 5 && am >= tail &&
          !strcmp(all_messages + am - tail, "test: fire blocked\nthermal cooldown timed out\n") &&
          last_type == Message_Warning,
          "a read that brings a new reason and a new number: two lines, the reason then the warning");

    /* A warning whose condition has cleared stands on the file with no
     * words under its number: a controller that starts then says nothing. */
    reset_state();
    publish_extra = ",\"warning\":\"\",\"warning_seq\":7";
    publish(true, "OK", false, true, false, 0.0);
    gfcool_poll();
    CHECK(message_lines() == 0, "at the start, a cleared warning's number with no words: nothing relayed");
    publish_extra = "";

    unlink(verdict_path);
    printf(failures ? "FAIL: %d check(s) failed\n"
                    : "PASS: the verdict's fail tier ends the job, its pause tier holds without a "
                      "latch write and resumes on the clean verdict, and every armed change is reported\n",
           failures);
    return failures ? 1 : 0;
}
