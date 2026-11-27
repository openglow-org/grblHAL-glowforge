/*
  main.c - grblHAL-glowforge entry point

  Part of grblHAL-glowforge. Argument handling and the TCP listener are
  descended from the grblHAL Simulator's main.c (Copyright (c) 2012 Jens
  Geisler, 2014-2015 Adam Shelly, 2020 Terje Io). grbl_enter() runs on
  the main thread; the stepper stream owns its own threads
  (stepper_stream.c).

  Options: -p <port> (TCP listener, else stdio), -b <addr> (the listen
  address, an IPv6 or IPv4 literal, default :: for all interfaces;
  parsed by bind_addr.c), -e <file> (the settings file). The listener is
  one dual-stack socket, so an IPv4 literal binds in its v4-mapped form.
  print_usage() names the environment variables. The start notice names
  every variable of the list in ENV_OVERRIDES that is set, and every test
  hook of TEST_HOOKS that is set in a null-sink run, where the controller
  honors it.

  Grbl is free software: you can redistribute it and/or modify
  it under the terms of the GNU General Public License as published by
  the Free Software Foundation, either version 3 of the License, or
  (at your option) any later version.

  Copyright 2026 514 LLC d/b/a OpenGlow
  Written by Scott Wiederhold
  SPDX-License-Identifier: GPL-3.0-or-later
*/

// grbl headers first: glibc's <sys/stat.h> (via fcntl.h) defines st_mtime
// as a macro, which must not be in scope when the core's vfs.h declares
// its struct field of the same name.
#include "build_info.h"
#include "bind_addr.h"
#include "driver.h"
#include "eeprom.h"
#include "glowforge_io.h"
#include "platform.h"
#include "serial.h"

#include "grbl/grbllib.h"

#include "fflog.h"

#include <errno.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <sys/socket.h>
#include <unistd.h>

static const char *progname;

static void print_usage (const char *badarg)
{
    if(badarg)
        printf("Unrecognized option %s\n", badarg);

    printf("Usage:\n"
      "%s [options]\n"
      "  Options:\n"
      "    -p <port>        : TCP port for raw Grbl protocol (e.g. 23). Default: stdio.\n"
      "    -b <addr>        : listen address for -p, an IPv6 or IPv4 literal\n"
      "                       (::, ::1, 0.0.0.0, 127.0.0.1). Default: :: (all interfaces).\n"
      "    -e <EEPROM file> : file holding grblHAL settings. default = EEPROM.DAT\n"
      "    -h               : this help.\n"
      "    -v, --version    : print version and build information.\n"
      "\n"
      "  Environment:\n"
      "    GFSINK           : pulse device (/dev/glowforge). Unset = null-sink mode.\n"
      "    GFSINK_ATTR_LOG  : null-sink only: log the sysfs writes the hardware would get.\n"
      "    FFLOG_LEVEL      : log level override (off|error|warning|notice|info|debug);\n"
      "                       default from /data/forgefirm/forgefirm.conf (log_grblhal_*).\n"
      "    FFLOG_STDERR     : 1 = echo log lines to stderr (automatic on a terminal).\n"
      "    GF_PULSE_FD      : an inherited pulse-device fd (set by the forgectrl broker).\n"
      "    FORGECTRL_PORT   : the cooling engine's HTTP port (default 80).\n"
      "  Test hooks, honored only without GFSINK (a null-sink run):\n"
      "    GFSINK_RATE      : machine tick Hz override (default: the XY microstep mode's, 28160 at\n"
      "                       x8, 56320 at x16, 112640 at x32; xy_microsteps in the config file).\n"
      "    GFSINK_DEPTH_MS  : stream queue depth = feed-hold latency (default 200).\n"
      "    GFSINK_LEAD_MS   : producer lead over the ship cursor (2-10, default 10).\n"
      "    GFSINK_DUMP      : mirror the shipped pulse stream to this file (debug).\n"
      "    GFHOME_CONF      : config file (default /data/forgefirm/forgefirm.conf).\n"
      "    GF_SWITCH_DEV, GF_SWITCH_FILE, GF_VERDICT_FILE, GF_STATE_DIR (default\n"
      "    /run/forgefirm), and the config keys laser_power_model, laser_floor_analog,\n"
      "    gfcloud_home_cmd.\n"
      "\n"
      "  SIGINT/SIGTERM, and ^F on stdio (not over TCP), stop motion (controlled\n"
      "  deceleration, laser latch relocked) and then exit.\n"
      "\n",
      progname);
}

static void print_version (void)
{
    printf("grblHAL-glowforge\n"
      "  Build type : %s\n"
      "  Compiler   : %s\n"
      "  Target     : %s\n"
      "  C flags    : %s\n"
      "  Built      : %s %s\n",
      DRV_BUILD_TYPE,
      DRV_COMPILER,
      DRV_TARGET,
      DRV_C_FLAGS[0] ? DRV_C_FLAGS : "(none)",
      __DATE__, __TIME__);
}

/* Every environment variable the controller reads, in one place, but the
 * three the supervisor sets on every spawn (GFSINK, GF_PULSE_FD and
 * GF_REPORT_SECRET) and the test hooks below: the start notice names the
 * ones that are set (names only), and serial_test holds this list to the
 * sources. They are the null sink's harness knobs, the log's and the
 * cooling client's port; nothing on a machine sets one. */
static const char *const ENV_OVERRIDES[] = {
    "FFLOG_CONF", "FFLOG_LEVEL", "FFLOG_SOCK", "FFLOG_STDERR", "FORGECTRL_PORT",
    "GFSINK_ATTR_LOG", "GFSINK_DRAIN_MS", "GFSINK_STALL_MS", "GFSINK_WRITE_STALL_MS",
};

/* The test hooks, which the sources read only through gfio_test_hook. The
 * controller honors them only in a null-sink run, so the start notice
 * names the ones that are set there, and none with GFSINK set.
 * serial_test holds this list to the sources too. */
static const char *const TEST_HOOKS[] = {
    "GF_LED_ROOT", "GF_STATE_DIR", "GF_SWITCH_DEV", "GF_SWITCH_FILE", "GF_VERDICT_FILE",
    "GFHOME_CONF", "GFSINK_DEPTH_MS", "GFSINK_DUMP", "GFSINK_LATCH_LOG", "GFSINK_LEAD_MS",
    "GFSINK_PROTO_STALL_MS", "GFSINK_RATE",
};

/* Adds a name to the notice line: false when the line has no room. */
static bool notice_add (char *line, size_t len, size_t *off, const char *name)
{
    int n = snprintf(line + *off, len - *off, "%s%s", *off ? " " : "", name);
    if(n < 0 || (size_t)n >= len - *off)
        return false;
    *off += (size_t)n;
    return true;
}

/* One line at start naming the overrides in force, names only, never a
 * value: once the options are parsed, before any thread starts. Silent
 * when none is in force. */
static void say_env_overrides (void)
{
    char line[512];
    size_t off = 0;
    bool room = true;
    for(size_t i = 0; room && i < sizeof(ENV_OVERRIDES) / sizeof(*ENV_OVERRIDES); i++)
        if(getenv(ENV_OVERRIDES[i]))
            room = notice_add(line, sizeof(line), &off, ENV_OVERRIDES[i]);
    for(size_t i = 0; room && i < sizeof(TEST_HOOKS) / sizeof(*TEST_HOOKS); i++)
        if(gfio_test_hook(TEST_HOOKS[i]))
            room = notice_add(line, sizeof(line), &off, TEST_HOOKS[i]);
    if(off)
        fflog(LOG_NOTICE, "environment overrides in force: %s", line);
}

static void sig_handler (int signum)
{
    (void)signum;
    // Stop now, then exit: motion in flight is brought to a controlled
    // stop with the latch relocked before the process leaves. The handler
    // stays installed so a repeated signal is a no-op rather than a hard
    // kill mid-cleanup; the supervisor escalates to SIGKILL on its own
    // deadline, and the kernel dead man's switch backstops that.
    driver_request_exit();
}

int main (int argc, char *argv[])
{
    int port = 0;
    int listen_fd = -1;
    struct in6_addr bind_addr = in6addr_any;

    progname = argv[0];
    // Log through syslog under this program name (levels from the shared
    // machine config; echoed to a terminal or with FFLOG_STDERR=1).
    fflog_init("grblhal");
    set_eeprom_name("EEPROM.DAT");

    while(argc > 1) {
        argv++; argc--;
        if(argv[0][0] == '-') {

            if(!strcmp(argv[0], "--version")) {
                print_version();
                return EXIT_SUCCESS;
            }

            switch(argv[0][1]) {

                case 'e':
                    if(argc < 2 || !set_eeprom_name(argv[1])) {
                        printf("Option -e needs a settings file path (under 128 characters).\n");
                        print_usage(NULL);
                        return EXIT_FAILURE;
                    }
                    argv++; argc--;
                    break;

                case 'p':
                    if(argc < 2 || (port = atoi(argv[1])) <= 0 || port > 65535) {
                        printf("Option -p needs a TCP port (1-65535).\n");
                        print_usage(NULL);
                        return EXIT_FAILURE;
                    }
                    argv++; argc--;
                    break;

                case 'b':
                    if(argc < 2 || bind_addr_parse(argv[1], &bind_addr) != 0) {
                        printf("Option -b needs an IPv6 or IPv4 address literal (e.g. ::, ::1, 127.0.0.1).\n");
                        print_usage(NULL);
                        return EXIT_FAILURE;
                    }
                    argv++; argc--;
                    break;

                case 'v':
                    print_version();
                    return EXIT_SUCCESS;

                case 'h':
                    print_usage(NULL);
                    return EXIT_SUCCESS;

                default:
                    print_usage(*argv);
                    return EXIT_FAILURE;
            }
        } else {
            print_usage(*argv);
            return EXIT_FAILURE;
        }
    }

    say_env_overrides();

    // Lock text and data so the SCHED_FIFO shipper never takes a major
    // page fault mid-stream. Root only: CAP_IPC_LOCK exempts the memlock
    // limit there, while under a finite RLIMIT_MEMLOCK a successful
    // MCL_FUTURE makes every later thread-stack mmap count against the
    // limit and thread creation fails outright - strictly worse than
    // running unlocked.
    if(geteuid() == 0 && mlockall(MCL_CURRENT | MCL_FUTURE) != 0)
        fflog(LOG_ERR, "mlockall unavailable: %s (running unlocked)",
              strerror(errno));

    /* Stdin is the stream in stdio mode only: port mode never reads it, and
     * an inherited stdin's flags are not this process's to change. */
    if(!port)
        platform_init();

    if(port) {

        struct sockaddr_in6 server_addr = {0};

        // Close-on-exec: the homing runner is fork+exec'd from this
        // process and must not inherit the listen socket (a straggling
        // child would keep the port bound across a controller respawn).
        // One dual-stack socket serves IPv4 and IPv6 senders. IPV6_V6ONLY
        // stays off for every -b address: with an IPv4 or v4-mapped
        // address it is what makes the bind work, and with an IPv6
        // address it changes nothing.
        if((listen_fd = socket(AF_INET6, SOCK_STREAM | SOCK_CLOEXEC, 0)) < 0) {
            printf("Fatal: Unable to create socket.\n");
            exit(-5);
        }

        int reuse = 1, v6only = 0;
        setsockopt(listen_fd, SOL_SOCKET, SO_REUSEADDR, &reuse, sizeof(reuse));
        setsockopt(listen_fd, IPPROTO_IPV6, IPV6_V6ONLY, &v6only, sizeof(v6only));

        server_addr.sin6_family = AF_INET6;
        server_addr.sin6_addr = bind_addr;
        server_addr.sin6_port = htons(port);

        if(bind(listen_fd, (struct sockaddr *)&server_addr, sizeof(server_addr)) < 0) {
            printf("Fatal: Unable to bind socket: %s.\n", strerror(errno));
            exit(-5);
        }

        listen(listen_fd, 1);

        // Non-blocking so serial_poll()'s accept() never stalls the
        // protocol thread.
        int flags = fcntl(listen_fd, F_GETFL, 0);
        if(flags != -1)
            fcntl(listen_fd, F_SETFL, flags | O_NONBLOCK);
    }

    serial_set_listen_fd(listen_fd);

    // Do not leave the EEPROM file inconsistent on exit; the stepper
    // stream registers its own atexit shutdown (kernel halt + latch
    // relock).
    atexit(eeprom_close);
    signal(SIGINT, sig_handler);
    signal(SIGTERM, sig_handler);
    signal(SIGPIPE, SIG_IGN);   // client disconnects surface as write errors

    // The protocol loop runs here and never returns; exit happens via the
    // realtime hook (exit request + motion done) or a signal.
    grbl_enter();

    return EXIT_SUCCESS;
}
