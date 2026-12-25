/* Drive layer (2026-12-24).
 *
 * Commands (same text protocol on both links, one per line):
 *     drive <v> <turn>   v = forward speed (m/s), turn = yaw rate (rad/s, left +)
 *     stop               same as "drive 0 0"
 *     status             one-line state report
 * A drive command lasts DRIVE_TIMEOUT_N ticks (0.5 s): the sender must repeat
 * it (e.g. at 10 Hz) or the robot stops. Commands are ignored unless the robot
 * is balancing, and for DRIVE_ARM_HOLD_N ticks (1 s) after it arms, so a stream
 * that is already running cannot drive it away the moment it is released.
 *
 * Speed goes to the moving target (controller.c, speed mode): its desired
 * speed becomes v/r instead of the trapezoid to ctrl_goal, still limited to
 * MT_A_REF of acceleration and held at 0 while the robot is recovering from a
 * push. When the command ends the target stops where it can (no snap back).
 * Turn rate goes to the heading hold (motor.c): the heading target moves at
 * the commanded rate, with a wheel-speed feed-forward.
 *
 * Limits: DRIVE_V_MAX 0.10 m/s (~3 rad/s of wheel). analysis/drive_sim.py:
 * cruising at 3 rad/s keeps ~2/3 of the push margin the robot has at rest
 * (push from behind 0.45 vs 0.67 of run 4-4's push 3). DRIVE_TURN_MAX 0.8
 * rad/s yaw = +/-2.4 rad/s of wheel-speed split. Turn rate is ramped. */
#include <stdio.h>
#include <math.h>
#include "drive.h"
#include "controller.h"
#include "motor.h"
#include "observer.h"

#define DRIVE_V_MAX       (0.10f)   /* m/s                                   */
#define DRIVE_TURN_MAX    (0.80f)   /* rad/s of yaw                          */
#define DRIVE_TURN_ACC    (2.0f)    /* rad/s^2 ramp on the turn rate         */
#define DRIVE_TIMEOUT_N   (100U)    /* ticks (0.5 s) a command lasts         */
#define DRIVE_ARM_HOLD_N  (200U)    /* ticks (1 s) after arming: ignore cmds */
#define DRIVE_T           (0.005f)

static volatile float    cmd_v    = 0.0f;
static volatile float    cmd_turn = 0.0f;
static volatile uint32_t cmd_seq  = 0;
static volatile uint8_t  cmd_src  = DRIVE_SRC_SERIAL;

static uint32_t seen_seq    = 0;
static uint32_t ticks_since = DRIVE_TIMEOUT_N;   /* start timed out */
static uint32_t ticks_armed = 0;
static float    turn_now    = 0.0f;              /* ramped turn rate applied */
static volatile uint8_t st_balancing = 0, st_driving = 0;

static float clampf(float x, float lim)
{
    if (x >  lim) return  lim;
    if (x < -lim) return -lim;
    return x;
}

void drive_command(float v_mps, float turn_rps, uint8_t src)
{
    if (!isfinite(v_mps))    v_mps = 0.0f;
    if (!isfinite(turn_rps)) turn_rps = 0.0f;
    cmd_v    = clampf(v_mps, DRIVE_V_MAX);
    cmd_turn = clampf(turn_rps, DRIVE_TURN_MAX);
    cmd_src  = src;
    cmd_seq++;                     /* written last: the tick sees a complete command */
}

void drive_stop(uint8_t src) { drive_command(0.0f, 0.0f, src); }

void drive_update(uint8_t balancing)
{
    st_balancing = balancing;
    if (!balancing)
    {
        ticks_armed = 0;
        ticks_since = DRIVE_TIMEOUT_N;
        seen_seq    = cmd_seq;
        turn_now    = 0.0f;
        st_driving  = 0;
        ctrl_set_drive(0, 0.0f);
        motor_set_turn_rate(0.0f);
        return;
    }
    if (ticks_armed < DRIVE_ARM_HOLD_N)
    {
        ticks_armed++;
        seen_seq = cmd_seq;        /* drop anything sent before or just after arming */
    }
    else if (cmd_seq != seen_seq)
    {
        seen_seq = cmd_seq;
        ticks_since = 0;
    }
    else if (ticks_since < DRIVE_TIMEOUT_N)
    {
        ticks_since++;
    }

    uint8_t live = ticks_since < DRIVE_TIMEOUT_N;
    float v    = live ? cmd_v    : 0.0f;
    float turn = live ? cmd_turn : 0.0f;
    st_driving = live && (v != 0.0f || turn != 0.0f);

    float dt = DRIVE_TURN_ACC * DRIVE_T;        /* ramp the turn rate */
    if (turn > turn_now + dt)      turn_now += dt;
    else if (turn < turn_now - dt) turn_now -= dt;
    else                           turn_now = turn;

    ctrl_set_drive(live && v != 0.0f, v / WHEEL_R);
    motor_set_turn_rate(turn_now);
}

uint8_t drive_is_driving(void) { return st_driving; }

int drive_status(char *buf, int n)
{
    float mt[5];
    ctrl_get_target(mt);
    return snprintf(buf, (size_t)n,
                    "status bal=%d drv=%d v=%.3f turn=%.2f src=%d x=%.3f psi=%.3f batt=%.2f"
                    " phi=%.2f pref=%.2f wref=%.2f z=%.2f busy=%.2f wc=%.2f\n",
                    (int)st_balancing, (int)st_driving, (double)cmd_v, (double)cmd_turn,
                    (int)cmd_src, (double)(phi * WHEEL_R), (double)motor_heading_psi(),
                    (double)motor_battery_voltage(), (double)phi, (double)mt[0],
                    (double)mt[1], (double)mt[2], (double)mt[3], (double)mt[4]);
}
