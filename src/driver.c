/*
  driver.c - grblHAL driver for the Glowforge factory board (Linux userspace)

  Part of grblHAL-glowforge. HAL-vector shape descended from the grblHAL
  Simulator driver (Copyright (c) 2020-2026 Terje Io); every emulated-MCU
  backend is replaced with the real machine: steps stream into the
  glowforge.ko SDMA pulse ring (stepper_stream.c), IO goes through the
  kernel driver's sysfs (glowforge_io.c), settings persist to a file
  (eeprom.c), and the Grbl protocol runs over TCP/stdio (serial.c).

  Concurrency model: a single recursive "core" mutex stands in for
  interrupt masking. hal.irq_disable/enable map to it, the atomics
  helpers take it, the stepper producer thread holds it for every core
  stepper interrupt callback, and the hal.stepper entry points here take
  it so foreground calls (mc_reset's st_go_idle etc.) serialize against a
  callback in flight. The atomics MUST use this lock rather than
  C11 atomics: the core's ISR path does direct non-atomic RMW on
  sys.rt_exec_state, which only the shared lock serializes.

  grblHAL is free software: you can redistribute it and/or modify
  it under the terms of the GNU General Public License as published by
  the Free Software Foundation, either version 3 of the License, or
  (at your option) any later version.

  Copyright 2026 514 LLC d/b/a OpenGlow
  Written by Scott Wiederhold
  SPDX-License-Identifier: GPL-3.0-or-later
*/

#include <math.h>
#include <pthread.h>
#include <stdatomic.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#include "driver.h"
#include "glowforge_io.h"
#include "serial.h"
#include "ctlport.h"
#include "stepper_stream.h"
#include "build_info.h"
#include "glowforge_cooling.h"
#include "glowforge_homing.h"
#include "glowforge_release.h"
#include "glowforge_startup.h"
#include "glowforge_laser.h"
#include "glowforge_mcode.h"
#include "glowforge_status.h"
#include "glowforge_switches.h"
#include "glowforge_tray.h"
#include "eeprom.h"
#include "grbl_eeprom_extensions.h"
#include "fflog.h"

#include "grbl/gcode.h"
#include "grbl/hal.h"
#include "grbl/ngc_params.h"
#include "grbl/nuts_bolts.h"
#include "grbl/protocol.h"
#include "grbl/report.h"
#include "grbl/state_machine.h"
#include "grbl/system.h"

static pthread_mutex_t core_mx = PTHREAD_RECURSIVE_MUTEX_INITIALIZER_NP;

static on_execute_realtime_ptr on_execute_realtime;
static driver_reset_ptr driver_reset_chain;
static _Atomic bool exit_requested = false;
static bool exit_reset_sent = false;
static double exit_wait_until;

/* True once a reset issued for the exit has had its bounded time to
 * ramp the kernel down (the longest ramp is well under a second). */
static bool exit_wait_over (void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    double now = (double)ts.tv_sec + ts.tv_nsec / 1e9;
    if(exit_wait_until == 0.0)
        exit_wait_until = now + 2.0;
    return now >= exit_wait_until;
}

/* The stream's producer and shipper both hold this against the protocol
 * thread on a uniprocessor, and both run SCHED_FIFO: priority inheritance
 * is what bounds the inversion when a preempted normal-priority holder
 * would otherwise block them. Rebuilt while main is still the only
 * thread, so no user of the lock can be mid-acquire. */
void gf_core_lock_init (void)
{
    pthread_mutexattr_t ma;
    pthread_mutexattr_init(&ma);
    pthread_mutexattr_settype(&ma, PTHREAD_MUTEX_RECURSIVE);
    pthread_mutexattr_setprotocol(&ma, PTHREAD_PRIO_INHERIT);
    pthread_mutex_destroy(&core_mx);
    pthread_mutex_init(&core_mx, &ma);
    pthread_mutexattr_destroy(&ma);
}

void gf_core_lock (void)
{
    pthread_mutex_lock(&core_mx);
}

void gf_core_unlock (void)
{
    pthread_mutex_unlock(&core_mx);
}

void driver_request_exit (void)
{
    exit_requested = true;
}

static uint32_t millis (void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint32_t)((uint64_t)ts.tv_sec * 1000 + ts.tv_nsec / 1000000);
}

static uint64_t micros (void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000 + ts.tv_nsec / 1000;
}

/* hal.delay_ms: a blocking delay on the protocol thread. RX is polled, not
 * interrupt-driven, so it keeps polling, or a wait would blind real-time
 * commands for its whole span (serial_wait wakes early on traffic). The
 * core and this driver pass no callback; one given runs when the delay
 * ends. */
static void driver_delay_ms (uint32_t ms, void (*callback)(void))
{
    uint32_t until = millis() + ms;
    while((int32_t)(until - millis()) > 0 && !sys.abort) {
        serial_wait(1000);
        serial_poll();
    }
    if(callback)
        callback();
}

/* --- stepper: thin, core-locked wrappers over the stream engine ---------- */

static void stepperWakeUp (void)
{
    gf_core_lock();
    gf_stream_wakeup();
    gf_core_unlock();
}

/* The core's stepper state, as the HAL hands it to every pulse start. */
static stepper_t *core_stepper;

static void stepperGoIdle (bool clear_signals)
{
    /* clear_signals is st_wake_up's idle ahead of a run: pulse bytes have
     * no persistent pin state to reset, and no run ends there. */

    /* mc_reset sets EXEC_RESET before it kills the steppers during
     * motion: the stream that ends here is then the reset's, and the
     * reset stops the kernel with its ramp. The core counts a step in
     * sys.position one interrupt callback before the pulse start that
     * outputs it (step_out, while a block executes). The step is owed
     * only when this idle lands between callbacks, as mc_reset's does:
     * under the reset the callback that would output it never runs, so
     * it goes to the engine to be owed back. Between callbacks a block
     * that executes always has its segment, so exec_segment marks that
     * case. The callback's own end-of-buffer idle runs inside the
     * callback, after its pulse start has output step_out and after it
     * cleared exec_segment: that step played, and nothing is owed. Read
     * under the core lock, which the producer holds across every
     * callback. */
    gf_core_lock();
    bool reset = bit_istrue(sys.rt_exec_state, EXEC_RESET);
    uint8_t steps = 0, dirs = 0;
    if(reset && core_stepper && core_stepper->exec_block && core_stepper->exec_segment) {
        steps = (uint8_t)core_stepper->step_out.bits;
        dirs = (uint8_t)core_stepper->dir_out.bits;
    }
    gf_stream_go_idle(reset, steps, dirs);

    /* A run ends dark: the stream turns fire off at its last byte. A run
     * the core stopped from off the producer (st_reset: a canceled jog, a
     * stop) leaves the stream wanting nothing lit, as st_reset leaves the
     * core's power cache at zero. A run that ran out of segments on the
     * producer keeps the wanted fire, which the cache still matches, for
     * the rest of its block (gf_stream_run_end); a hold that ends a run
     * that way then turns the laser off with a push of its own. A reset's
     * own idle is gf_stream_reset's, which drops the wanted state itself. */
    if(!clear_signals && !reset)
        gf_stream_run_end();
    gf_core_unlock();
}

static void stepperCyclesPerTick (uint32_t cycles_per_tick)
{
    gf_core_lock();
    gf_stream_cycles_per_tick(cycles_per_tick);
    gf_core_unlock();
}

static void stepperPulseStart (stepper_t *stepper)
{
    core_stepper = stepper;

    if(stepper->dir_changed.bits)
        stepper->dir_changed.bits = 0;   /* direction rides in every pulse byte */

    if(stepper->step_out.bits)
        gf_stream_pulse((uint8_t)stepper->step_out.bits, (uint8_t)stepper->dir_out.bits);
    /* NOTE: $2/$3 step/dir invert masks are intentionally NOT applied: the
     * pulse-byte direction semantics are fixed by the kernel contract and
     * hardware-verified. Axis orientation is a homing-milestone concern. */
}

static void stepperEnable (axes_signals_t enable, bool hold)
{
    (void)enable; (void)hold;
    /* No-op toward the kernel: cnc stays enabled for the process lifetime
     * (cycling enable/disable would fight the kernel state machine) and
     * torque control is the PIC run/hold current scheme in the stream. */
}

/* --- signal backends ------------------------------------------------------ */

/* The machine has no limit or home switches. $H is dispatched by homing
 * mode (glowforge_homing.c): gfcloud runs the Glowforge web-service
 * homing session, manual declares the spot the operator put the head in,
 * and switches is refused, as no limit switch backend exists: the limit
 * signals are stubbed and core homing stays disabled (boards/glowforge.h).
 * Control inputs come from the machine's switch device
 * (glowforge_switches.c). */

static void limitsEnable (bool on, axes_signals_t homing_cycle)
{
    (void)on; (void)homing_cycle;
}

static limit_signals_t limitsGetState (void)
{
    limit_signals_t signals = {0};

    return signals;
}

static control_signals_t systemGetState (void)
{
    return gfsw_get_state();
}

static void coolantSetState (coolant_state_t mode)
{
    /* M8/M9 drive the fan profiles (LightBurn's per-layer air assist). */
    gfcool_coolant_set(mode);
}

static coolant_state_t coolantGetState (void)
{
    return gfcool_coolant_get();
}

/* --- atomics: serialized by the core lock (see file header) -------------- */

static void bitsSetAtomic (volatile uint_fast16_t *ptr, uint_fast16_t bits)
{
    gf_core_lock();
    *ptr |= bits;
    gf_core_unlock();
}

static uint_fast16_t bitsClearAtomic (volatile uint_fast16_t *ptr, uint_fast16_t bits)
{
    gf_core_lock();
    uint_fast16_t prev = *ptr;
    *ptr &= ~bits;
    gf_core_unlock();
    return prev;
}

static uint_fast16_t valueSetAtomic (volatile uint_fast16_t *ptr, uint_fast16_t value)
{
    gf_core_lock();
    uint_fast16_t prev = *ptr;
    *ptr = value;
    gf_core_unlock();
    return prev;
}

static void irqDisable (void)
{
    gf_core_lock();
}

static void irqEnable (void)
{
    gf_core_unlock();
}

/* ------------------------------------------------------------------------- */

static on_settings_changed_ptr settings_changed_chain;

/* The machine's pinned settings are never typed; gfio_apply_machine_pins
 * (glowforge_io.h) holds the list and the reason for each: the XY scale
 * and its rate ceiling, the lens screw, laser mode, the laser's hold and
 * off settings, $22's homing bits, the tool-change mode, the coolant
 * on-delay, the laser's on and off delays, the overrides' reset at a
 * program end, the laser output's enable, the X and Y travel and the
 * homing cycles. Re-asserted before the chain runs, so
 * everything the chain derives (the spindle's laser capability included)
 * sees the values in force, in RAM only like $35. */
static void apply_machine_pins (settings_t *settings)
{
    static bool pins_started;           /* the start's own pass says nothing */
    unsigned mode = gfio_xy_microsteps();
    settings_t was = *settings;
    uint8_t held = gfio_apply_machine_pins(settings, mode, gf_stream_rate());

    /* A write the pin put back answered ok: the sender is told, once per
     * write, which setting is the machine's. */
    if(pins_started) {
        const char *pinned = NULL;
        if(was.mode != settings->mode)
            pinned = "$32";
        else if(was.pwm_spindle.pwm_off_value != settings->pwm_spindle.pwm_off_value)
            pinned = "$34";
        else if(was.axis[X_AXIS].steps_per_mm != settings->axis[X_AXIS].steps_per_mm ||
                was.axis[Y_AXIS].steps_per_mm != settings->axis[Y_AXIS].steps_per_mm)
            pinned = "$100 and $101";
        else if(was.axis[Z_AXIS].steps_per_mm != settings->axis[Z_AXIS].steps_per_mm)
            pinned = "$102";
        else if(was.homing.flags.value != settings->homing.flags.value)
            pinned = "$22";
        else if(was.flags.disable_laser_during_hold != settings->flags.disable_laser_during_hold ||
                was.flags.restore_after_feed_hold != settings->flags.restore_after_feed_hold ||
                was.flags.set_rpm_0_during_hold != settings->flags.set_rpm_0_during_hold)
            pinned = "$63";
        else if(was.homing.cycle[0].mask != settings->homing.cycle[0].mask ||
                was.homing.cycle[1].mask != settings->homing.cycle[1].mask ||
                was.homing.cycle[2].mask != settings->homing.cycle[2].mask)
            pinned = "$44 to $46";
        else if(was.tool_change.mode != settings->tool_change.mode)
            pinned = "$341";
        else if(was.coolant.on_delay != settings->coolant.on_delay)
            pinned = "$673";
        else if(was.spindle.on_delay != settings->spindle.on_delay)
            pinned = "$394";
        else if(was.spindle.off_delay != settings->spindle.off_delay)
            pinned = "$539";
        else if(was.flags.restore_overrides != settings->flags.restore_overrides)
            pinned = "$60";
        else if(was.pwm_spindle.flags.pwm_disable != settings->pwm_spindle.flags.pwm_disable)
            pinned = "$9";
        if(pinned) {
            char msg[80];
            snprintf(msg, sizeof(msg), "%s %s set by the machine here: the write did not take", pinned,
                     strchr(pinned, ' ') ? "are" : "is");
            report_message(msg, Message_Warning);
        }
    }
    pins_started = true;

    for(uint_fast8_t axis = X_AXIS; axis <= Y_AXIS; axis++) {
        if(held & (1u << axis))
            fflog(LOG_WARNING, "$%u held at the ceiling: %.3f mm/min, what the %u Hz tick carries at %.3f steps/mm",
                  (unsigned)(110 + axis), settings->axis[axis].max_rate, gf_stream_rate(),
                  settings->axis[axis].steps_per_mm);
    }
}

/* A $110-$112 or $120-$122 write past its bound (gfio_motion_setting_refused)
 * is refused here, before the core stores it, with the core's setting
 * error and a line that names the bound; one inside it, and a read, are
 * the core's. A value that reaches the settings another way (such as
 * $0110= or $110.0005=, which the core stores as $110 and this list does
 * not match) is held at the bound by the dispatch above, on every write. */
static status_code_t motion_setting (unsigned id, char *args)
{
    uint_fast8_t idx = 0;
    float value;
    char msg[64];

    if(args == NULL)
        return Status_Unhandled;
    while(*args == ' ')
        args++;
    if(!read_float(args, &idx, &value) || !gfio_motion_setting_refused(id, value))
        return Status_Unhandled;

    if(id < 120)
        snprintf(msg, sizeof(msg), "$%u takes %.0f mm/min or less", id,
                 gfio_rate_cap((uint_fast8_t)(id - 110)));
    else
        snprintf(msg, sizeof(msg), "$%u takes %.0f mm/s^2 or more", id,
                 gfio_accel_floor((uint_fast8_t)(id - 120)));
    report_message(msg, Message_Warning);
    return Status_SettingValueOutOfRange;
}

static status_code_t set_110 (sys_state_t state, char *args) { (void)state; return motion_setting(110, args); }
static status_code_t set_111 (sys_state_t state, char *args) { (void)state; return motion_setting(111, args); }
static status_code_t set_112 (sys_state_t state, char *args) { (void)state; return motion_setting(112, args); }
static status_code_t set_120 (sys_state_t state, char *args) { (void)state; return motion_setting(120, args); }
static status_code_t set_121 (sys_state_t state, char *args) { (void)state; return motion_setting(121, args); }
static status_code_t set_122 (sys_state_t state, char *args) { (void)state; return motion_setting(122, args); }

static const sys_command_t motion_setting_list[] = {
    { "110", set_110, { .allow_blocking = On, .allow_redirect = On }, { .str = NULL } },
    { "111", set_111, { .allow_blocking = On, .allow_redirect = On }, { .str = NULL } },
    { "112", set_112, { .allow_blocking = On, .allow_redirect = On }, { .str = NULL } },
    { "120", set_120, { .allow_blocking = On, .allow_redirect = On }, { .str = NULL } },
    { "121", set_121, { .allow_blocking = On, .allow_redirect = On }, { .str = NULL } },
    { "122", set_122, { .allow_blocking = On, .allow_redirect = On }, { .str = NULL } }
};

static sys_commands_t motion_setting_commands = {
    .n_commands = sizeof(motion_setting_list) / sizeof(sys_command_t),
    .commands = motion_setting_list
};

/* A jog ($J=, the sender's and the controller port's) that would leave
 * the bed after a home stops at its edge: X and Y, once homed and with
 * their soft limits on, are held to the work envelope in the jog's own
 * target before the core checks it, each only while the head stands
 * inside the envelope on that axis. Inside is judged on the step grid:
 * the head's step position does not pass the edge's. A clamped jog's
 * target is the edge, which the planner rounds to a whole step, and a
 * reset or a jog cancel then re-reads the position from the steps, a
 * fraction of a step past the edge; that head is still inside. An axis
 * the jog does not name keeps its target, the position the head stands
 * at, so it never moves (one held at the edge from a fraction of a step
 * past it is held to the step it stands on); a head that stands outside
 * the envelope on an axis (left there by the bed check's open envelope)
 * is left to the core's check, which refuses a jog that does not bring
 * it back inside on that axis (error:15, no motion), a lens jog included.
 * Z keeps the core's check, so a lens jog past its range is refused
 * (error:15): one there is more likely a mistake than an intent. The jog
 * line runs as the core runs it (system.c jog), flagged so the check
 * knows it is a jog's; the core plans a jog from the parser's position
 * (gc_state.position, machine coordinates), so that is where the head
 * stands.
 *
 * Every X and Y target, a program move's included, is judged against
 * the bed on the step grid as well: one that lies past an edge and
 * rounds to the edge's own step asks for no step past the bed, so it is
 * the edge. A sender's relative moves, each rounded to its printed
 * digits, sum to such a target when a job starts at an edge. A program
 * move whose target rounds to a step past the edge raises ALARM:2. */
static travel_limits_ptr check_travel_chain;
static bool jog_line_runs;

static bool bed_travel_limits (float *target, axes_signals_t axes, bool is_cartesian,
                               work_envelope_t *envelope)
{
    if(is_cartesian) {
        for(uint_fast8_t idx = X_AXIS; idx <= Y_AXIS; idx++) {
            float at = gc_state.position[idx], spm = settings.axis[idx].steps_per_mm;
            float lo = envelope->min.values[idx], hi = envelope->max.values[idx];
            if(!(axes.mask & sys.homed.mask & bit(idx)))
                continue;
            if(jog_line_runs && lroundf(at * spm) >= lroundf(lo * spm) &&
                                lroundf(at * spm) <= lroundf(hi * spm)) {
                if(target[idx] > hi)
                    target[idx] = hi;
                else if(target[idx] < lo)
                    target[idx] = lo;
            }
            if(target[idx] > hi && lroundf(target[idx] * spm) == lroundf(hi * spm))
                target[idx] = hi;
            else if(target[idx] < lo && lroundf(target[idx] * spm) == lroundf(lo * spm))
                target[idx] = lo;
        }
    }

    return check_travel_chain(target, axes, is_cartesian, envelope);
}

static status_code_t jog_line (sys_state_t state, char *args)
{
    if(!(state == STATE_IDLE || (state & (STATE_JOG|STATE_TOOL_CHANGE))))
         return Status_IdleError;
    if(args == NULL)
        return Status_InvalidStatement;

    *(--args) = '=';
    args -= 2;
    jog_line_runs = true;
    status_code_t status = gc_execute_block(args);
    jog_line_runs = false;

    return status;
}

/* $RST=$ (the defaults) and $RST=* (everything) restore the power
 * settings ($30, $31, $33, $35 and $36) with the rest of the core's
 * settings, as a $ write of each would: they are refused while the armed
 * window is open, as power_setting_write (below) refuses those writes,
 * with the same error and a line that names the form. $RST=& restores the
 * plugins' settings and $RST=# the offsets, neither of which scales the
 * power. A bare $RST names no form, and the core's command reads one it
 * was not given: it answers error:3 here, in every state. Every other
 * case is the core's: its command runs after this one answers
 * Status_Unhandled. */
static status_code_t settings_restore_cmd (sys_state_t state, char *args)
{
    (void)state;

    if(args == NULL)
        return Status_InvalidStatement;

    /* The core reads the form from the first character alone. */
    if((args[0] == '$' || args[0] == '*') && gflaser_armed()) {
        char msg[96];
        snprintf(msg, sizeof(msg), "$RST=%c is not run while the laser's window is open: "
                 "run it after the job", args[0]);
        report_message(msg, Message_Warning);
        return Status_IdleError;
    }

    return Status_Unhandled;
}

/* Tried ahead of the core's own commands (system_register_commands puts a
 * list first); help text stays the core's. */
static const sys_command_t driver_command_list[] = {
    { "J", jog_line, {}, { .str = NULL } },
    { "RST", settings_restore_cmd, { .allow_blocking = On }, { .str = NULL } }
};

static sys_commands_t driver_commands = {
    .n_commands = sizeof(driver_command_list) / sizeof(sys_command_t),
    .commands = driver_command_list
};

/* G65 P1 reads a setting, and with an S word writes it: at parse time, in
 * any state but Alarm, E-stop and a jog, a hold and check mode included,
 * with no $ command pass. A job line could lower $30 before its cuts and
 * multiply their power, or change $130-$132 and clear that axis's homed
 * bit. The write is refused here, in every state; the read stays the
 * core's. A setting is written with a $ line, at Idle. */
static on_macro_execute_ptr macro_execute_chain;

static status_code_t macro_execute (macro_id_t macro, line_number_t line_number,
                                    parameter_words_t args, uint32_t repeats)
{
    if(macro == G65Macro_GetSetting && args.s) {
        report_message("G65 P1 does not write settings here: use a $ line", Message_Warning);
        return Status_GcodeUnsupportedCommand;
    }

    return macro_execute_chain(macro, line_number, args, repeats);
}

/* The power settings: $30 and $31 scale every S word to a power, $36 is
 * its ceiling, $35 its floor and $33 the PWM clock; the spindle's power
 * mapping reads all five when it is computed (spindleConfig, at the arm
 * and at an M102 key reload). The core takes a $ write at Idle, and a job
 * is at Idle at every sync point (a G4 P0, an M-code barrier): a job file
 * could lower $30 or raise $36 there, and an M102 behind the write would
 * put it in force for every later cut under the press the job already
 * has. A write of any of the five is refused, with the core's not-Idle
 * error and a line that names it, while the armed window is open (an
 * arm's wait runs inside the job's own line, where no $ line runs). $34
 * is pinned (glowforge_io.h). A read, and a write with no window, are the
 * core's. The id is read as the core reads it when it stores a setting
 * (system_execute_line): read_float, a whole number by isintf (within
 * 0.001 above one), then the id truncated, with no look at what follows
 * the number. So $030=, $30.0=, $30.0005= and $30x= are all $30 here as
 * they are there.
 *
 * The X and Y travel, $130 and $131, are pinned at the board's
 * (glowforge_io.h), and a write of another value is answered here, before
 * the core stores it, as a pinned setting's write is: ok, and a line that
 * names the setting. The core drops an axis's homed bit when its travel
 * changes, and the bed limit with it until the next home, so a write the
 * dispatch put back afterwards would still leave the head free past the
 * bed. Only where the core would store it (Idle, Alarm, E-stop, check
 * mode); elsewhere the core's own answer stands. A write of the board's
 * value, a negative one, and one whose value does not read go on to the
 * core, which stores the first and refuses the others. */
static on_unknown_sys_command_ptr unknown_sys_command_chain;

static status_code_t power_setting_write (sys_state_t state, char *line)
{
    uint_fast8_t idx = 0;
    float id;
    char *args = strchr(line, '=');

    if(args && read_float(line, &idx, &id) && isintf(id) &&
       ((setting_id_t)id == Setting_AxisMaxTravel || (setting_id_t)id == Setting_AxisMaxTravel + 1) &&
       (state == STATE_IDLE || (state & (STATE_ALARM|STATE_ESTOP|STATE_CHECK_MODE)))) {
        uint_fast8_t vidx = 0;
        float value;
        float board = (setting_id_t)id == Setting_AxisMaxTravel ? DEFAULT_X_MAX_TRAVEL : DEFAULT_Y_MAX_TRAVEL;
        char *v = args + 1;

        while(*v == ' ')
            v++;
        if(read_float(v, &vidx, &value) && value >= 0.0f && value != board) {
            char msg[80];
            snprintf(msg, sizeof(msg), "$%d is set by the machine here: the write did not take", (int)id);
            report_message(msg, Message_Warning);
            return Status_OK;
        }
    }

    idx = 0;
    if(args && gflaser_armed() &&
       read_float(line, &idx, &id) && id >= 0.0f && isintf(id)) {
        switch((setting_id_t)id) {
            case Setting_RpmMax:
            case Setting_RpmMin:
            case Setting_PWMFreq:
            case Setting_PWMMinValue:
            case Setting_PWMMaxValue: {
                char msg[96];
                snprintf(msg, sizeof(msg), "$%d is not written while the laser's window is open: "
                         "write it after the job", (int)id);
                report_message(msg, Message_Warning);
                return Status_IdleError;
            }
            default:
                break;
        }
    }

    return unknown_sys_command_chain ? unknown_sys_command_chain(state, line) : Status_Unhandled;
}

/* The core installs its own macro handler at its first gc_init, after
 * driver_init, and calls this hook at the end of every gc_init: the
 * wrapper goes in once, ahead of the core's handler. */
static on_parser_init_ptr parser_init_chain;

static void onParserInit (parser_state_t *gc_state)
{
    if(macro_execute_chain == NULL && grbl.on_macro_execute != NULL) {
        macro_execute_chain = grbl.on_macro_execute;
        grbl.on_macro_execute = macro_execute;
    }
    if(grbl.check_travel_limits != bed_travel_limits && grbl.check_travel_limits != NULL) {
        check_travel_chain = grbl.check_travel_limits;
        grbl.check_travel_limits = bed_travel_limits;
    }

    if(parser_init_chain)
        parser_init_chain(gc_state);
}

static void onSettingsChanged (settings_t *settings, settings_changed_flags_t changed)
{
    apply_machine_pins(settings);

    if(settings_changed_chain)
        settings_changed_chain(settings, changed);

    /* The Z soft limit is the driver's, whatever $20 says: the core's
     * own recomputation on a settings change would drop it. The chain
     * runs first, so this is the last write of the dispatch, but not
     * the last of a $44-$46 write: the core then recomputes its homing
     * mask from the cycles and keeps only the axes they name homed, so
     * the Z homed bit this sets survives because the cycles are pinned
     * with Z in their union (apply_machine_pins, above). */
    gfhome_apply_z_limit();
}

/* The longest wait for the kernel's ramp and the clear after it: the
 * ramp lasts well under a second at every tick (glowforge_io.h), and the
 * shipper clears on its 10 ms cadence. */
#define READBACK_WAIT_MS 1000

/* A reset during motion, or one at rest that stopped the tail of an
 * ended stream: the core counted steps that never played (the
 * step of the pulse start that never came, the backlog that the reset
 * dropped, and the residue that the kernel's ramp did not reach). The
 * stream engine reads them back, the residue from the kernel's step
 * counters, once the ramp has ended, and the position drops them, so it
 * says where the machine stopped. The core then keeps its reference
 * through the reset. A position that cannot be read back stays lost:
 * driverReset drops the reference and tells the sender. On the protocol
 * thread, before the core's
 * re-init syncs the planner and the parser to the position, so no job
 * that $X admits is planned from the old one. */
static void readback_position (void)
{
    int32_t unplayed[3];

    int rc = gf_stream_readback(unplayed, READBACK_WAIT_MS);
    if(rc > 0) {
        for(uint_fast8_t axis = X_AXIS; axis <= Z_AXIS; axis++)
            sys.position[axis] -= unplayed[axis];
        sys.position_lost = false;
        fflog(LOG_INFO, "soft reset: the kernel ramped the motion down; the position drops "
              "%d %d %d steps that never played", (int)unplayed[X_AXIS],
              (int)unplayed[Y_AXIS], (int)unplayed[Z_AXIS]);
    } else if(rc < 0 && sys.position_lost) {
        /* A reset during motion: driverReset drops the reference and
         * tells the sender. */
        fflog(LOG_WARNING, "soft reset: the position cannot be read back from the kernel");
    } else if(rc < 0) {
        /* A reset at rest that stopped a tail it cannot read back, or
         * that found the kernel in an underrun or a fault under a stream
         * the engine still owned: the core does not count its position
         * lost, and the stream engine has raised the stream fault, whose
         * alarm drops the reference on the next pass. The sender gets the
         * words here, as it does after a reset during motion. */
        fflog(LOG_WARNING, "soft reset at rest: the position cannot be read back from the "
              "kernel; the stream fault follows");
        report_message("Soft reset: the position cannot be read back. Home before the "
                       "coordinates are trusted.", Message_Warning);
    }
}

static void driverReset (void)
{
    /* Called for both EXEC_STOP and EXEC_RESET; only a real reset may kill
     * the stream (EXEC_STOP's controlled decel must play out normally).
     * Both close the armed window and relock the latch first: FIRE is
     * severed before the stop's deceleration or the stream teardown
     * begins, so a stop's deceleration and the kernel's queue play dark,
     * and the next job asks for its own press. A reset during motion
     * stops the kernel with its ramp, and the position is read back when
     * the ramp has ended. */
    gflaser_disarm();
    if(sys.reset_pending) {
        gf_stream_reset();
        gfhome_envelope_close();
        readback_position();
        gfhome_z_hold_reset();
        /* A position still lost (one that cannot be read back, or a reset
         * during the web-service homing session, where the device is the
         * session's and nothing is read back) is not trusted: X and Y
         * lose their reference, the homing anchor goes, and the lens is
         * pinned where it reads. The sender is told here, once, on every
         * path that drops the reference: the alarm alone does not say
         * that the coordinates are no longer trusted. position_lost then
         * clears, so the core's re-init keeps the homed mask and the work
         * envelope: left set, the re-init clears both, the lens hold with
         * them, and an unreferenced lens would move after $X. The X and Y
         * envelope it keeps is never checked while X and Y are unhomed. */
        if(sys.position_lost) {
            report_message("Soft reset: the position cannot be read back. Home before the "
                           "coordinates are trusted.", Message_Warning);
            gfhome_invalidate();
            sys.position_lost = false;
        }
    }

    driver_reset_chain();
}

/* True when the machine is parked waiting for the operator with motion
 * fully stopped: a completed feed hold, a safety door (ajar or closed,
 * awaiting cycle-start), or sleep. These carry the coarse idle pace -
 * the resume command wakes the poll instantly, so there is nothing to
 * gain from the tight segment-production pace. The motion sub-phases are
 * excluded so they keep the tight pace: a decelerating hold
 * (Hold_Pending) and a door retract or resume (Parking_Retracting /
 * Parking_Resuming) still run segments. */
static bool motion_parked (uint_fast16_t state)
{
    switch(state) {
        case STATE_HOLD:
            return sys.holding_state == Hold_Complete;
        case STATE_SAFETY_DOOR:
            return sys.parking_state == Parking_DoorClosed ||
                   sys.parking_state == Parking_DoorAjar;
        case STATE_SLEEP:
            return true;
        default:
            return false;
    }
}

/* The harness's protocol-thread stall, a test hook (GFSINK_PROTO_STALL_MS,
 * honored only in a null-sink run): once, a second into a cycle, the
 * protocol thread sleeps that many milliseconds (at most 2000), so the
 * producer runs out of prepared segments in the middle of a block. */
static void proto_stall (uint_fast16_t state)
{
    static int stall_ms = -1;
    static bool in_cycle;
    static uint32_t cycle_at;

    if(stall_ms < 0) {
        const char *v = gfio_test_hook("GFSINK_PROTO_STALL_MS");
        stall_ms = v ? atoi(v) : 0;
        if(stall_ms < 0 || stall_ms > 2000)
            stall_ms = 0;
    }
    if(stall_ms == 0)
        return;
    if(state != STATE_CYCLE) {
        in_cycle = false;
        return;
    }
    if(!in_cycle) {
        in_cycle = true;
        cycle_at = millis();
    } else if((int32_t)(millis() - cycle_at) >= 1000) {
        struct timespec ts = { .tv_sec = stall_ms / 1000, .tv_nsec = (stall_ms % 1000) * 1000000L };
        nanosleep(&ts, NULL);
        stall_ms = 0;
    }
}

/* Realtime hook, chained on grbl.on_execute_realtime: everything the
 * driver must do periodically on the protocol thread. Also paces the
 * loop - without a wait the protocol thread busy-spins and starves the
 * rest of the single-core i.MX6. */
static void glowforge_process_realtime (uint_fast16_t state)
{
    proto_stall(state);

    /* The lens reference forgectrl left before this controller started.
     * Taken here rather than at driver_init or the settings-changed hook:
     * the step scale it converts through is not loaded at the first, and
     * core init settles sys.position after the second, which would leave
     * the controller holding a Z it had already overwritten. One shot, so
     * nothing re-takes a reference the machine has since moved away
     * from. */
    static bool lens_referenced = false;
    if(!lens_referenced && state != STATE_ALARM) {
        lens_referenced = true;
        gfhome_startup_reference();
    }

    if(gf_stream_fault_take()) {
        /* The sender is told why, and that the reference went, before the
         * alarm: ALARM:17 alone is unknown to a Grbl 1.1 sender, and its
         * stock recovery would unlock an unreferenced machine. */
        const char *cause = gf_stream_fault_cause();
        char msg[128];
        snprintf(msg, sizeof(msg), "Stream fault: %s. Home before the coordinates are trusted.",
                 cause ? cause : "see the controller log");
        fflog(LOG_ERR, "gfstream: stream fault - raising alarm, re-home required");
        gflaser_disarm();
        gfhome_invalidate();
        report_message(msg, Message_Warning);
        system_raise_alarm(Alarm_MotorFault);
    }

    /* Late step events clamped outside an armed window that owed an axis a
     * full step: the move goes on, but that axis can have lost steps, so
     * its reference goes. X and Y go together (the home and the bed's
     * envelope are theirs together); the lens goes alone, and the sender
     * is told which. */
    uint8_t late = gf_stream_clamp_take();
    if(late & GF_LATE_XY) {
        fflog(LOG_WARNING, "gfstream: late step events dropped the X and Y reference");
        report_message("late step events: X and Y are no longer trusted - home again",
                       Message_Warning);
        gfhome_invalidate_xy();
    }
    if(late & GF_LATE_Z) {
        fflog(LOG_WARNING, "gfstream: late step events dropped the lens reference");
        report_message("late step events: Z is no longer trusted - the lens holds until it is "
                       "referenced again", Message_Warning);
        gfhome_invalidate_z();
    }
    gfhome_z_hold_poll(state);

    /* The hold currents once the kernel has played a stream out: written
     * here, on the thread that writes a start's run currents. */
    if(gf_stream_hold_take())
        gfio_currents_hold();

    /* The sender overran the RX ring: lines are missing from the job,
     * so the job stops the way an incoming ^X stops it (the latch
     * relocked, the kernel's ramp, the position read back, alarm), never
     * runs on with a hole in it, and the sender is told why. Inside an
     * arm's wait the overrun is the arm's refusal, with its own words
     * (gflaser_overrun_cancels_arm). */
    if(serial_rx_overflow_take() && !gflaser_overrun_cancels_arm()) {
        fflog(LOG_ERR, "serial: RX overrun - the sender ignored flow control; job aborted");
        report_message("RX overrun: the sender ignored flow control (Bf:); job aborted",
                       Message_Warning);
        protocol_enqueue_realtime_command(CMD_RESET);
    }

    gfcool_poll();
    gflaser_poll();
    gfsw_poll();
    gfrelease_poll();
    gfstatus_poll();

    if(exit_requested) {
        if(state == STATE_CYCLE || state == STATE_JOG || state == STATE_HOMING ||
           ((state & STATE_HOLD) && !gf_stream_kernel_idle())) {
            /* A termination request during motion is a stop, not a
             * "finish the job": the same path as an incoming ^X (the
             * latch relocked, the kernel's ramp, alarm), and the exit
             * follows once the kernel has ramped down. A hold whose
             * deceleration is still playing counts as motion. */
            if(!exit_reset_sent) {
                exit_reset_sent = true;
                protocol_enqueue_realtime_command(CMD_RESET);
            }
        } else if(exit_reset_sent && !gf_stream_kernel_idle() && !exit_wait_over()) {
            /* The reset's ramp is still playing: leave the kernel to it
             * (bounded), so the exit's halt does not cut it short. */
        } else {
            serial_poll();      /* flush the last reports (disarm, alarm) to the sender */
            exit(EXIT_SUCCESS);
        }
    }

    /* serial_wait blocks on the serial fds, waking instantly on traffic,
     * so the idle tick can be coarse without adding input latency. States
     * that are actively producing motion segments keep the tight pace
     * for the stream feeder's sake, while idle, alarm and parked
     * wait-for-operator states take the coarse pace. The wait comes
     * BEFORE serial_poll so bytes that wake it are serviced now - the
     * core then acts on them in the protocol pass that follows this hook
     * (a '?' answers in the next pass, not after another tick). */
    bool coarse = state == STATE_IDLE || state == STATE_ALARM || motion_parked(state);
    serial_wait(coarse ? 10000 : 200);

    serial_poll();

    on_execute_realtime(state);
}

bool driver_setup (settings_t *settings)
{
    settings_changed_flags_t changed_flags = {0};
    grbl.on_settings_changed(settings, changed_flags);
    hal.stepper.go_idle(true);
    hal.coolant.set_state((coolant_state_t){0});
    /* The settings are loaded and the protocol loop has not started yet:
     * the stored startup lines are checked before the core first runs
     * them. */
    gfstartup_check();

    return settings->version.id == 23;
}

bool driver_init (void)
{
    gfrelease_adopt();          /* before gf_stream_init writes its first hold current */
    gf_core_lock_init();        /* before gf_stream_init starts its threads */
    gf_stream_init();
    gfcool_init();
    gfstatus_init();
    gfhome_init();
    gfrelease_init();
    gfstartup_init();
    system_register_commands(&motion_setting_commands);
    system_register_commands(&driver_commands);
    gflaser_init();
    gfmcode_init();             /* after gflaser_init: M102 stays the laser's */
    gftray_init();              /* M103, and the mode the marker persisted */
    gfsw_init();
    ctlport_init();             /* after gfstatus_init: the socket lives in the state directory */

    hal.info = "Glowforge";
    hal.driver_version = DRV_VERSION;
    hal.driver_url = "https://github.com/openglow-org/grblHAL-glowforge";
    hal.board = "Glowforge factory control board (i.MX6)";
    hal.driver_setup = driver_setup;
    hal.rx_buffer_size = RX_BUFFER_SIZE;
    hal.f_step_timer = gf_stream_vclk();
    hal.step_us_min = 1000000.0f / (float)gf_stream_rate();
    hal.delay_ms = driver_delay_ms;
    settings_changed_chain = grbl.on_settings_changed;
    grbl.on_settings_changed = onSettingsChanged;

    parser_init_chain = grbl.on_parser_init;
    grbl.on_parser_init = onParserInit;

    unknown_sys_command_chain = grbl.on_unknown_sys_command;
    grbl.on_unknown_sys_command = power_setting_write;

    driver_reset_chain = hal.driver_reset;
    hal.driver_reset = driverReset;

    on_execute_realtime = grbl.on_execute_realtime;
    grbl.on_execute_realtime = glowforge_process_realtime;

    hal.stepper.wake_up = stepperWakeUp;
    hal.stepper.go_idle = stepperGoIdle;
    hal.stepper.enable = stepperEnable;
    hal.stepper.cycles_per_tick = stepperCyclesPerTick;
    hal.stepper.pulse_start = stepperPulseStart;

    hal.limits.enable = limitsEnable;
    hal.limits.get_state = limitsGetState;

    hal.coolant.set_state = coolantSetState;
    hal.coolant.get_state = coolantGetState;

    hal.control.get_state = systemGetState;

    memcpy(&hal.stream, serialInit(), sizeof(io_stream_t));

    hal.nvs.type = NVS_EEPROM;
    hal.nvs.get_byte = eeprom_get_char;
    hal.nvs.put_byte = eeprom_put_char;
    hal.nvs.memcpy_to_nvs = memcpy_to_eeprom;
    hal.nvs.memcpy_from_nvs = memcpy_from_eeprom;

    hal.set_bits_atomic = bitsSetAtomic;
    hal.clear_bits_atomic = bitsClearAtomic;
    hal.set_value_atomic = valueSetAtomic;
    hal.irq_disable = irqDisable;
    hal.irq_enable = irqEnable;
    hal.get_elapsed_ticks = millis;
    hal.get_micros = micros;

    /* Required for the hal to initialize properly (POST checks the bit
     * whether or not a pulse delay is configured). */
    hal.driver_cap.step_pulse_delay = On;

    return hal.version == 10;
}
