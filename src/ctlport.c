/*
  ctlport.c - the controller port: a local, non-displacing second channel

  Part of grblHAL-glowforge. The Grbl socket is one session, and a new
  connection takes it from an idle sender only. The port is how the machine daemon jogs
  and reads state while a sender stays connected: a Unix stream socket,
  mode 0600, one client, served from the protocol thread's poll set. It
  adds no thread and no lock.

  Requests and replies are single lines:

    state            {"state":"Idle","sender":true,"port_jog":false,"released":false,
                      "mpos":[x,y,z],"homed":3,"envelope_open":false,"mcode":null,
                      "sender_out":false,"tray":"in"}
                     mcode is the M-code a job waits at, while one does:
                     {"seq":n,"code":160,"words":{"P":1}} (glowforge_mcode.c)
    jog <words>      ok | error:<n> | busy:<why>     <words> is the tail of a $J= line;
                                                     busy:armed while the laser's window is
                                                     open or an arm waits (a job's next cut
                                                     would start where the jog left the head),
                                                     busy:sender while a line of the sender's
                                                     waits or runs, or for 0.3 s after its last
    cancel           ok

  and, for the machine daemon's own panel only (no package capability maps
  to them; the daemon decides which set a request may use before anything
  else sees it):

    release          ok | error:<n> | busy:<why>     $MD (glowforge_release.c)
    energize         ok | error:<n> | busy:<why>     $ME
    home             ok | error:<n> | busy:<why>     $H, only while homing_mode = manual:
                                                     it releases the motors for the home, or
                                                     with them released (or with
                                                     manual_home_release off) declares home:
                                                     that moves nothing, or only the jog to
                                                     the origin a manual home offset asks
                                                     for, and answers once the head has
                                                     stopped. Every other $H is a session
                                                     that belongs to the sender.
                     The three take the jog's sender checks (busy:sender), and
                     busy:mcode while a job waits at a package's M-code.
    envelope open|apply
                     ok | error:homed | busy:state   the bed check's: X's and Y's far edges
                                                     opened to the travel plus 30 mm, or set
                                                     from envelope_x_mm and _y again. An open
                                                     envelope is the port's jogs' alone: it is
                                                     opened under the jog's sender checks
                                                     (busy:sender), the
                                                     sender's lines wait while it is open, as
                                                     during a port jog, and the first one
                                                     closes it before the core reads it
    tray in|out      ok | error:saved | busy:state | busy:mcode | busy:sender
                                                     the crumb tray's mode: the port runs
                                                     M103 P0 or P1 (glowforge_tray.c), only
                                                     on an Idle machine and never while a job
                                                     waits at a package's M-code. It moves
                                                     nothing and answers once the Z frame has
                                                     changed; error:saved when the mode could
                                                     not be saved, and then did not change

  and for the machine daemon itself, the M-codes extension packages answer:

    mcodes <list>    ok | error:invalid              the numbers answered now: "-", or
                                                     160,161 (M160 to M179, each once)

  and the Grbl socket kept to this host while an extension package uses
  the machine:

    sender out       ok | busy:state | busy:sender   only on an idle machine: no program,
                                                     motion, jog, armed window, M-code wait
                                                     or open envelope, and the sender quiet
                                                     for 2 s with no line of its running.
                                                     The sender is dropped, after a message
                                                     line, and every sender from the network
                                                     is turned away until "sender in"; one
                                                     from this host (the daemon's own job
                                                     runner) connects as always. It holds
                                                     until "sender in" or a controller
                                                     restart, whatever happens to the port's
                                                     client: the daemon keeps it or ends it
    sender in        ok
    mcode_result <seq> ok|fail|move <z> [<words>]
                     ok | error:stale | error:invalid
                                                     the answer to the M-code state names

  The port's only motion is the core's jog, $J=. A jog ships dark whatever
  the modal spindle state is, on two counts: the core plans a laser jog at
  zero power, and the stream masks FIRE while the core is jogging. So the
  port's only motion line starts with $J=, and <words> is held to the
  characters a jog needs.
  The one g-code line it forms besides is the tray op's M103 P0 or P1,
  which moves nothing and carries no laser word.

  Each reply goes to the client that asked: a client that hangs up with a
  line outstanding gets none, a client that connects meanwhile gets none
  of it, and a jog the gone client asked for is canceled as it starts.

  The sender always wins, but for "sender out", which the daemon asks for
  only on an idle machine and only for an extension package the operator
  let keep the sender out. A port jog is refused while the sender is active,
  and a sender line that arrives while a port jog runs cancels the jog and
  waits, unread, until the core is idle again: the sender sees a short
  delay and its own status, never the error a line gets during a jog. The
  cancel is the motion-cancel flag, not the jog-cancel command: the core
  answers that command by flushing the input ring, which would discard the
  sender's waiting line without a status.

  An empty line is not the sender being active. LightBurn polls '?' with an
  end of line behind it about twice a second: the '?' is a realtime
  character, and the end of line is an empty line the core answers ok in
  any state. It neither refuses a port jog nor cancels one, and it is
  answered during a port jog like at any other time (serial.c).

  Copyright 2026 514 LLC d/b/a OpenGlow
  Written by Scott Wiederhold
  SPDX-License-Identifier: GPL-3.0-or-later
*/
#ifndef _GNU_SOURCE
#define _GNU_SOURCE     /* accept4 */
#endif

#include "ctlport.h"
#include "fflog.h"
#include "serial.h"
#include "glowforge_homing.h"
#include "glowforge_io.h"
#include "glowforge_laser.h"
#include "glowforge_mcode.h"
#include "glowforge_release.h"
#include "glowforge_tray.h"
#include "stepper_stream.h"

#include "grbl/hal.h"
#include "grbl/planner.h"
#include "grbl/protocol.h"
#include "grbl/state_machine.h"
#include "grbl/system.h"

#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/un.h>
#include <time.h>
#include <unistd.h>

#define STATE_DIR_DEFAULT "/run/forgefirm"
#define SOCK_NAME "grbl.ctl"

/* A port jog waits this long after the sender's last line. */
#define SENDER_QUIET_S 0.3

/* Keeping the sender out waits this long after the sender's last line:
 * a sender between two lines of its own program is not done with it. */
#define SENDER_OUT_QUIET_S 2.0

/* A line that found the sender's empty lines in the ring waits this long
 * for the core to read them, which takes it one pass of its loop. */
#define DEFER_S 0.1

static int port_listen_fd = -1;
static int port_fd = -1;
static char req[160];
static size_t req_len = 0;
static bool awaiting = false;       /* a line is injected, its status not yet back */
static bool awaiting_jog = false;   /* and that line is a jog */
static bool port_jog = false;       /* the jog in progress is the port's */
static bool cancel_sent = false;
static bool envelope_hold = false;  /* the sender is held for an open envelope */
static char deferred[sizeof(req) + 4];  /* a line waiting for the ring to empty, "" when none */
static bool deferred_jog;
static double deferred_until;
static int tray_want = -1;          /* the injected line is a tray switch to this mode (1 out), else -1 */
static bool asker_gone = false;     /* the client that asked for the outstanding line has gone */
static bool orphan_jog = false;     /* the port jog in progress is a gone client's: canceled */

static double now_s (void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (double)ts.tv_sec + ts.tv_nsec / 1e9;
}

static void cancel_port_jog (void)
{
    if(port_jog && !cancel_sent && state_get() == STATE_JOG) {
        system_set_exec_state_flag(EXEC_MOTION_CANCEL);
        cancel_sent = true;
    }
}

static void drop_port_client (void)
{
    if(port_fd >= 0) {
        close(port_fd);
        port_fd = -1;
        req_len = 0;
        deferred[0] = '\0';
        /* A line still outstanding was this client's: its reply goes to
         * no one, and a jog it asked for is canceled once it starts
         * (line_done), whoever connects meanwhile. */
        asker_gone = awaiting;
        cancel_port_jog();          /* the client is the dead-man */
        gfhome_envelope_close();    /* and the bed check's envelope is its own */
    }
}

bool ctlport_port_jog (void)
{
    return port_jog;
}

static void reply (const char *line)
{
    if(port_fd >= 0) {
        size_t len = strlen(line);
        if(write(port_fd, line, len) != (ssize_t)len)
            drop_port_client();     /* replies are one short line: a client that cannot take one is gone */
    }
}

/* The injected line's status, from the stream's status hook. */
static void line_done (int status)
{
    char buf[24];
    int tray = tray_want;

    awaiting = false;
    tray_want = -1;
    if(asker_gone) {
        /* The asker has gone: no reply, to it or to a client that came
         * since, and a jog it asked for is canceled, its dead-man gone. */
        asker_gone = false;
        if(status == Status_OK && awaiting_jog) {
            port_jog = orphan_jog = true;
            cancel_sent = false;
            serial_hold_sender(true);
            cancel_port_jog();
        }
        return;
    }
    if(status == Status_OK && tray >= 0)
        reply(gftray_out() == (tray == 1) ? "ok\n" : "error:saved\n");
    else if(status == Status_OK && !awaiting_jog)
        reply("ok\n");
    else if(status == Status_OK) {
        if(!port_jog)
            hal.stream.write("[MSG:Panel jog]" ASCII_EOL);
        port_jog = true;
        cancel_sent = false;
        serial_hold_sender(true);
        reply("ok\n");
    } else if(status < 0)
        reply("error:aborted\n");
    else {
        snprintf(buf, sizeof(buf), "error:%d\n", status);
        reply(buf);
    }
}

/* Hands a line to the multiplexer. The ring must be empty for that, and
 * the sender's empty lines, which the core is about to read, are no
 * reason to refuse: the line waits for them. */
static void inject (const char *line, bool jog)
{
    if(serial_inject_line(line)) {
        awaiting = true;
        awaiting_jog = jog;
    } else if(serial_sender_empty_lines_only()) {
        snprintf(deferred, sizeof(deferred), "%s", line);
        deferred_jog = jog;
        deferred_until = now_s() + DEFER_S;
    } else {
        tray_want = -1;
        reply("busy:sender\n");     /* the sender is in the middle of a line */
    }
}

static const char *state_name (void)
{
    switch(state_get()) {
        case STATE_IDLE:        return "Idle";
        case STATE_CYCLE:       return "Run";
        case STATE_HOLD:        return "Hold";
        case STATE_JOG:         return "Jog";
        case STATE_HOMING:      return "Home";
        case STATE_ALARM:       return "Alarm";
        case STATE_ESTOP:       return "Alarm";
        case STATE_CHECK_MODE:  return "Check";
        case STATE_SAFETY_DOOR: return "Door";
        case STATE_SLEEP:       return "Sleep";
        case STATE_TOOL_CHANGE: return "Tool";
        default:                return "Unknown";
    }
}

static void op_state (void)
{
    char buf[448], mcode[160];
    float mpos[3] = {0};

    for(int i = 0; i < 3 && i < N_AXIS; i++)
        mpos[i] = (float)sys.position[i] / settings.axis[i].steps_per_mm;

    gfmcode_state_json(mcode, sizeof(mcode));
    snprintf(buf, sizeof(buf),
             "{\"state\":\"%s\",\"sender\":%s,\"port_jog\":%s,\"released\":%s,"
             "\"mpos\":[%.3f,%.3f,%.3f],\"homed\":%u,\"envelope_open\":%s,\"mcode\":%s,"
             "\"sender_out\":%s,\"tray\":\"%s\"}\n",
             state_name(), serial_client_connected() ? "true" : "false",
             port_jog ? "true" : "false", gfrelease_active() ? "true" : "false",
             mpos[0], mpos[1], mpos[2], (unsigned)sys.homed.mask,
             gfhome_envelope_is_open() ? "true" : "false", mcode,
             serial_keeping_out() ? "true" : "false", gftray_out() ? "out" : "in");
    reply(buf);
}

/* mcode_result <seq> ok|fail|move <z> [<words>] */
static void op_mcode_result (const char *args)
{
    char *end;
    unsigned long seq = strtoul(args, &end, 10);
    bool ok, move = false;
    float z = 0.0f;
    const char *text;

    if(end == args || *end != ' ' || seq == 0 || seq > 0xffffffffUL) {
        reply("error:invalid\n");
        return;
    }
    end++;
    if(!strncmp(end, "ok", 2) && (end[2] == '\0' || end[2] == ' ')) {
        ok = true;
        text = end + 2;
    } else if(!strncmp(end, "fail", 4) && (end[4] == '\0' || end[4] == ' ')) {
        ok = false;
        text = end + 4;
    } else if(!strncmp(end, "move ", 5)) {
        /* The work was done, and the lens goes to machine Z <z> before
         * the job goes on. */
        char *after;
        z = strtof(end + 5, &after);
        if(after == end + 5 || !isfinite(z) || (*after != '\0' && *after != ' ')) {
            reply("error:invalid\n");
            return;
        }
        ok = move = true;
        text = after;
    } else {
        reply("error:invalid\n");
        return;
    }
    if(*text == ' ')
        text++;
    reply(gfmcode_answer((unsigned)seq, ok, move, z, text) == 0 ? "ok\n" : "error:stale\n");
}

/* The sender has the machine: a byte of its own waiting, a line of its
 * running (a dwell, a button wait, an M-code wait, a camera home), or its
 * last line less than SENDER_QUIET_S ago. Replies busy:sender then. */
static bool sender_busy (void)
{
    if(serial_sender_pending() || serial_sender_line_open() ||
       (serial_sender_last_line() > 0 && now_s() - serial_sender_last_line() < SENDER_QUIET_S)) {
        reply("busy:sender\n");
        return true;
    }
    return false;
}

static void op_jog (const char *words)
{
    char line[sizeof(req) + 4];

    if(*words == '\0') {
        reply("error:invalid\n");
        return;
    }
    for(const char *p = words; *p; p++) {
        if(!((*p >= 'A' && *p <= 'Z') || (*p >= '0' && *p <= '9') ||
             *p == '.' || *p == '-' || *p == '+' || *p == ' ')) {
            reply("error:invalid\n");
            return;
        }
    }

    if(gfrelease_active()) {
        reply("busy:released\n");   /* the core would refuse it too; this says why */
        return;
    }
    if(gfmcode_waiting()) {
        reply("busy:mcode\n");      /* the job is Idle at its M-code, and it is still the job */
        return;
    }

    sys_state_t state = state_get();
    if(!(state == STATE_IDLE || (state == STATE_JOG && port_jog))) {
        reply("busy:state\n");      /* a program, a hold, an alarm, or the sender's own jog */
        return;
    }
    /* A laser job can sit at Idle with its window open (a dwell, a stalled
     * sender, the grace after its last move), or wait for its press or its
     * acknowledgment: a jog there would move the head under the job's
     * next cut. */
    if(gflaser_armed() || gflaser_arming()) {
        reply("busy:armed\n");
        return;
    }
    if(sender_busy())
        return;

    snprintf(line, sizeof(line), "$J=%s", words);
    inject(line, true);
}

/* The panel-only operations: a $ command that moves nothing, but for a
 * manual home's jog to the origin, which ends before the command answers.
 * They take the jog's sender checks, and never run inside a job waiting
 * at a package's M-code: the injected line would wait out the job's hold
 * and run inside it. */
static void op_command (const char *line)
{
    sys_state_t state = state_get();

    if(gfmcode_waiting()) {
        reply("busy:mcode\n");
        return;
    }
    if(!(state == STATE_IDLE || state == STATE_ALARM)) {
        reply("busy:state\n");
        return;
    }
    if(sender_busy())
        return;
    inject(line, false);
}

/* sender out: the machine is idle in every sense a sender can see, and
 * the sender has nothing under way, or nothing changes. */
static void op_sender_out (void)
{
    if(serial_keeping_out()) {
        reply("ok\n");
        return;
    }
    if(state_get() != STATE_IDLE || plan_get_current_block() != NULL || port_jog ||
       gfmcode_waiting() || gflaser_armed() || gflaser_arming() ||
       gfhome_envelope_is_open() || !gf_stream_kernel_idle()) {
        reply("busy:state\n");
        return;
    }
    if(serial_sender_midline() || serial_sender_line_open() || serial_sender_pending() ||
       (serial_sender_last_line() > 0 && now_s() - serial_sender_last_line() < SENDER_OUT_QUIET_S)) {
        reply("busy:sender\n");
        return;
    }
    serial_keep_out(true);
    serial_drop_sender();
    reply("ok\n");
}

/* tray in|out: the sender's own M103, run for the panel. */
static void op_tray (const char *mode)
{
    int want = !strcmp(mode, "out") ? 1 : !strcmp(mode, "in") ? 0 : -1;

    if(want < 0) {
        reply("error:invalid\n");
        return;
    }
    if(gfmcode_waiting()) {
        reply("busy:mcode\n");      /* the job is Idle at its M-code, and it is still the job */
        return;
    }
    if(state_get() != STATE_IDLE || port_jog) {
        reply("busy:state\n");
        return;
    }
    if(sender_busy())
        return;
    tray_want = want;
    inject(want ? "M103 P1" : "M103 P0", false);
}

static void op_home (void)
{
    char mode[24] = "";

    gfio_conf_read("homing_mode", mode, sizeof(mode));
    if(strcmp(mode, "manual"))
        reply("error:mode\n");      /* a homing session is the sender's to start */
    else
        op_command("$H");
}

static void handle_request (char *line)
{
    if(!strcmp(line, "state"))
        op_state();
    else if(!strncmp(line, "jog ", 4))
        op_jog(line + 4);
    else if(!strcmp(line, "cancel")) {
        cancel_port_jog();
        reply("ok\n");
    } else if(!strcmp(line, "release"))
        op_command("$MD");
    else if(!strcmp(line, "energize"))
        op_command("$ME");
    else if(!strcmp(line, "home"))
        op_home();
    else if(!strcmp(line, "envelope open") || !strcmp(line, "envelope apply")) {
        bool open = line[9] == 'o';
        /* An open envelope is the port's jogs' alone: it takes the jog's
         * sender checks (the poll then holds the sender's lines while it
         * is open). */
        if(open && sender_busy())
            return;
        int rc = gfhome_envelope(open);
        reply(rc == 0 ? "ok\n" : rc == -1 ? "error:homed\n" : "busy:state\n");
    } else if(!strncmp(line, "tray ", 5))
        op_tray(line + 5);
    else if(!strncmp(line, "mcodes ", 7))
        reply(gfmcode_set_table(line + 7) == 0 ? "ok\n" : "error:invalid\n");
    else if(!strncmp(line, "mcode_result ", 13))
        op_mcode_result(line + 13);
    else if(!strcmp(line, "sender out"))
        op_sender_out();
    else if(!strcmp(line, "sender in")) {
        serial_keep_out(false);
        reply("ok\n");
    } else
        reply("error:unknown\n");
}

void ctlport_poll (void)
{
    if(port_listen_fd < 0)
        return;

    /* The port jog ends when the core leaves the jog state, and the
     * sender's held bytes go to the core then. A sender byte that arrives
     * before that cancels the jog: the sender always wins. */
    if(port_jog && !awaiting) {
        if(state_get() != STATE_JOG) {
            port_jog = orphan_jog = false;
            serial_hold_sender(false);
        } else if(serial_sender_pending() || orphan_jog)
            cancel_port_jog();
    }

    /* An open envelope (the bed check's) is the port's jogs' alone, so no
     * program runs in it. The sender's bytes wait while it is open, and
     * the first one closes it, once a port jog it cancels has ended, before
     * the core reads the line. */
    if(gfhome_envelope_is_open() && !awaiting) {
        if(!serial_sender_pending()) {
            serial_hold_sender(true);
            envelope_hold = true;
        } else if(port_jog)
            cancel_port_jog();
        else {
            gfhome_envelope_close();
            hal.stream.write("[MSG:Bed check envelope closed: a sender line]" ASCII_EOL);
            serial_hold_sender(false);
            envelope_hold = false;
        }
    } else if(envelope_hold && !gfhome_envelope_is_open()) {
        envelope_hold = false;              /* a home, a reset, or the port client closed it */
        if(!port_jog)
            serial_hold_sender(false);
    }

    /* One client. A second connection is refused, never displacing. A
     * client that closes and reconnects at once is not a second client,
     * though: its hang-up is looked for before the new connection is
     * judged, or the reconnect would lose to its own corpse. */
    int fd = accept4(port_listen_fd, NULL, NULL, SOCK_CLOEXEC | SOCK_NONBLOCK);
    if(fd >= 0) {
        char peek;
        if(port_fd >= 0 && recv(port_fd, &peek, 1, MSG_PEEK | MSG_DONTWAIT) == 0)
            drop_port_client();
        if(port_fd >= 0)
            close(fd);
        else
            port_fd = fd;
    }

    if(deferred[0]) {
        if(serial_inject_line(deferred)) {
            awaiting = true;
            awaiting_jog = deferred_jog;
            deferred[0] = '\0';
        } else if(serial_sender_pending() || now_s() > deferred_until) {
            deferred[0] = '\0';
            tray_want = -1;
            reply("busy:sender\n");
        }
    }

    /* One request at a time: nothing is read while a line's status is
     * outstanding or a line waits to be injected, so replies keep the
     * order of the requests. */
    while(port_fd >= 0 && !awaiting && !deferred[0]) {
        char c;
        ssize_t n = read(port_fd, &c, 1);
        if(n == 1) {
            if(c == '\n') {
                req[req_len] = '\0';
                req_len = 0;
                handle_request(req);
            } else if(c != '\r') {
                if(req_len < sizeof(req) - 1)
                    req[req_len++] = c;
                else {
                    drop_port_client();     /* no request is this long */
                }
            }
        } else if(n == 0 || (errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR)) {
            drop_port_client();
        } else
            break;
    }
}

unsigned ctlport_pollfds (struct pollfd *fds)
{
    unsigned n = 0;

    if(port_listen_fd >= 0) {
        fds[n].fd = port_listen_fd;
        fds[n].events = POLLIN;
        n++;
        if(port_fd >= 0 && !awaiting && !deferred[0]) {
            fds[n].fd = port_fd;
            fds[n].events = POLLIN;
            n++;
        }
    }

    return n;
}

/* A port that cannot be made leaves the panel's motion requests with no
 * controller to answer them: said once, with the step that failed. */
static void port_failed (const char *path, const char *step)
{
    fflog(LOG_ERR, "ctlport: no controller port at %s (%s: %s)", path, step, strerror(errno));
}

void ctlport_init (void)
{
    struct sockaddr_un sa = { .sun_family = AF_UNIX };
    const char *dir = gfio_test_hook("GF_STATE_DIR");

    if(snprintf(sa.sun_path, sizeof(sa.sun_path), "%s/" SOCK_NAME,
                dir && *dir ? dir : STATE_DIR_DEFAULT) >= (int)sizeof(sa.sun_path)) {
        errno = ENAMETOOLONG;
        port_failed(dir && *dir ? dir : STATE_DIR_DEFAULT, "the path");
        return;
    }

    int fd = socket(AF_UNIX, SOCK_STREAM | SOCK_CLOEXEC | SOCK_NONBLOCK, 0);
    if(fd < 0) {
        port_failed(sa.sun_path, "socket");
        return;
    }

    /* 0600 from the first instant: on Linux the bound name takes the mode
     * of the socket, so it is set before the bind and never through the
     * process-wide umask, which the stream threads share. */
    unlink(sa.sun_path);
    const char *step = fchmod(fd, 0600) != 0 ? "fchmod"
                     : bind(fd, (struct sockaddr *)&sa, sizeof(sa)) != 0 ? "bind"
                     : listen(fd, 1) != 0 ? "listen" : NULL;
    if(step) {
        port_failed(sa.sun_path, step);
        close(fd);
        return;
    }

    port_listen_fd = fd;
    serial_inject_init(line_done);
}
