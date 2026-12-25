#include "observer_task.h"
#include "observer.h"
#include "controller.h"
#include <stdint.h>
#include <math.h>
#include "stm32f4xx_hal.h"
#include "cmsis_os2.h"
#include "uart.h"
#include "motor.h"
#include "IMU.h"
#include "drive.h"

static void observer_task_update(void *arg);
void observer_timer_callback(void *arg);

static osThreadId_t _observerTaskThreadID;
static osThreadAttr_t _observerTaskThreadAttr =
{
    .name = "observer",
    .priority = osPriorityIdle,
    .stack_size = 2048          /* enough for the post-run log dump's printf */
};

osTimerId_t _observerTimerID;

static uint8_t _is_running = 0;
static uint8_t _is_init = 0;
static uint8_t _ctrl_running = 0;
static uint8_t ctrl_active = 1;
static volatile uint8_t ctrl_armed = 0;   /* motors stay off until the observer settles */
extern volatile uint32_t TM_MPU6050_ReadErrors;  /* IMU I2C read failures */
extern volatile uint32_t IMU_reinit_count;        /* IMU auto-recovery count */
static uint32_t _ka_div = 0;                      /* keepalive divider */
extern volatile float observer_speed;             /* measured wheel A speed (rad/s) */
extern volatile float observer_speed_B;           /* measured wheel B speed (rad/s) */
volatile float    motor_hold_test_v = 0.0f;       /* HOLD_V_TEST voltage (setVoltage)  */
volatile uint32_t motor_hold_test_seq = 0;        /* bumped by each setVoltage         */

/* Open-loop motor characterization. Set to 1, build, flash, and hold the robot
 * with the WHEELS OFF THE GROUND (free to spin). The balance loop is bypassed;
 * instead a voltage staircase is applied and phi (wheel angle) is logged so we
 * can measure the real wheel velocity vs voltage. Leave 0 for normal balancing. */
#define MOTOR_CHAR_TEST 0

/* Inner velocity-loop bench test (Test A): command a wheel-speed staircase
   through motor_apply_speed() so the inner PI loop (motor.c) runs closed-loop,
   with the WHEELS OFF THE GROUND. See the VEL_STEP_TEST block in the timer
   callback below. Mutually exclusive with MOTOR_CHAR_TEST; set back to 0 for
   normal balancing. */
#define VEL_STEP_TEST 0

/* Hold-voltage bench test (2026-12-24, motor fault hunt): WHEELS OFF THE
   GROUND. Every tick applies motor_hold_test_v (set by `setVoltage V`,
   0 at boot) to both motors and prints both wheel speeds at 2 Hz. Cuts out
   by itself 60 s after the last setVoltage. The balance loop is bypassed.
   Leave 0 for normal balancing. */
#define HOLD_V_TEST 0

/* Model/estimator diagnostic tests (2026-12-22). Both reuse the RAM log and
 * dump below; both are ONE-SHOT per boot (send `reset` or power-cycle to rerun).
 * The balance controller is computed but NEVER applied in these modes.
 *
 *   DIAG_TEST 1 -- STATIONARY: motors off. Prop the robot still (any angle).
 *     Once theta_dot has been still for 0.3 s it records 10 s at 100 Hz
 *     (every 2nd tick). Shows gyro bias, the KF's theta_dot bias and the
 *     noise floor of theta / theta_dot / accel angle.
 *
 *   DIAG_TEST 2 -- REACTION: wheels on the ground. Steady it upright with
 *     fingertips; when upright+still for 0.3 s the motors BUZZ (0.1 s,
 *     zero-mean, no motion) = RELEASE NOW. Then:
 *       0.10-0.25 s  hold wheel speed 0 (inner loop)
 *       0.25-0.40 s  open-loop wheel-speed ramp up   at +20 rad/s^2 (0.14 g)
 *       0.40-0.55 s  ramp back down to 0             at -20 rad/s^2
 *       0.55 s+      motors off (wheels braked) -> free fall: gives the
 *                    pendulum growth rate sqrt(G/M22); logs until it falls
 *     Model prediction: the body's reaction is dtheta_dot = -(M21/M22)*dw
 *     = -0.234 * (wheel speed change), i.e. about -0.7 rad/s at the 3 rad/s
 *     peak. The raw accel angle vs the gyro shows whether wheel acceleration
 *     is misread as tilt.
 *   ucmd column = commanded wheel speed of the profile (0 when off). */
#define DIAG_TEST 0

/* Gyro-axis check (2026-12-23), for yaw control. Motors stay off. Every 0.1 s
 * prints the mean of all three gyro and accel axes over that 0.1 s, plus each
 * gyro axis integrated (bias = mean of the first 2 s, robot still). Upright,
 * gravity is along +X, so yaw should be gyro X: turn the robot by a known angle
 * and compare the integral. */
#define GYRO_AXIS_TEST 0

/* --- Post-run RAM logging -------------------------------------------------
 * A balance attempt is recorded into RAM at the full loop rate, then dumped
 * over UART only AFTER the robot falls (motors off -> no PWM noise), so the
 * trace is clean (live telemetry garbles under motor drive). State machine:
 *   LOG_IDLE : wait until armed and held near upright (|theta| < LOG_START_TH)
 *   LOG_RUN  : record every loop until it falls (|theta| > LOG_FALL_TH) or full
 *   LOG_DUMP : the observer thread prints the buffer, then returns to LOG_IDLE
 * So each time you stand it up and release, one attempt is captured and dumped. */
#define LOG_N          1000      /* samples (~5 s at 200 Hz) */
/* Balance mode (DIAG_TEST 0): the log is a RING buffer -- the drive keeps
   running past 5 s and, on the fall, the LAST 5 s are dumped (sample index =
   ticks since arming, so time = i/200 s is absolute). Diagnostic modes keep the
   one-shot linear buffer. The drive only stops on a fall (|theta| > 0.6 rad):
   to end a long run, tip it past ~35 deg or pick it up. */
#define LOG_RING       (DIAG_TEST == 0)
#define LOG_START_TH   0.05f     /* rad: |theta| below this counts as "upright"  */
#define ARM_RATE_TH    0.30f     /* rad/s: |theta_dot| below this counts as "still" */
#define ARM_HOLD_N     60U       /* ticks (0.3 s @ 200 Hz) held upright + still
                                    before drive engages. Motors are OFF until
                                    then, so the controller cannot run the wheels
                                    against the operator's grip and wind up
                                    phi / z / the M21*omega term (test 2026-12-22:
                                    1.9 s of held flat-out drive -> saturated at
                                    release). Release as soon as the wheels engage. */
#define LOG_FALL_TH    0.60f     /* rad: fell -> stop + dump (matches FALL_LIMIT) */
enum { LOG_IDLE = 0, LOG_RUN, LOG_DUMP };
static volatile uint8_t _log_state = LOG_IDLE;
static uint32_t _log_n = 0;
static uint32_t _arm_count = 0;  /* consecutive upright+still ticks while idle */
/* Log storage is int16 (half the RAM of float: 18 kB instead of 36 kB).
   Each column is stored as round(value / scale) and saturates at +/-32767;
   the dump multiplies back, so the printed format is unchanged.
     angle columns  1e-4 rad   (+/-3.27 rad, covers atan2's +/-pi)
     theta_kf       2e-4 rad   (+/-6.55; the old KF diverged to ~4 rad once)
     rate columns   2e-4 rad/s (+/-6.55; gyro full scale is 4.36 rad/s)
     ucmd           3e-4 rad/s (+/-9.83; U_MAX is 9)
     phi            one encoder count, 2*pi/1974 rad   (lossless, +/-104 rad)
     wmeasA/B       one count per 5 ms tick, 0.6366 rad/s (lossless) */
#define LS_ANG   1.0e-4f
#define LS_RATE  2.0e-4f
#define LS_U     3.0e-4f
#define LS_PHI   (6.28318531f / 1974.0f)
#define LS_W     (6.28318531f / 1974.0f / 0.005f)
#define LS_Z     2.0e-3f   /* z: +/-65.5, covers Z_MAX 40 */
static int16_t log_pack(float v, float scale)
{
    float q = v / scale;
    if (q >  32767.0f) return  32767;
    if (q < -32767.0f) return -32767;
    return (int16_t)lrintf(q);
}
#define LOG_UNPACK(arr, i, scale) ((double)((float)(arr)[i] * (scale)))
static int16_t _log_theta[LOG_N];
static int16_t _log_thetadot[LOG_N];
static int16_t _log_u[LOG_N];        /* u = commanded wheel speed omega_cmd (rad/s) */
static int16_t _log_phi[LOG_N];
static int16_t _log_wmeasA[LOG_N];   /* measured wheel A speed (rad/s) */
static int16_t _log_wmeasB[LOG_N];   /* measured wheel B speed (rad/s), sign-corrected */
static int16_t _log_acc[LOG_N];      /* raw accelerometer tilt angle (rad), KF input */
static int16_t _log_gyro[LOG_N];     /* raw gyro rate (rad/s), KF input              */
static int16_t _log_thkf[LOG_N];     /* old KF tilt estimate (comparison only)       */
static int16_t _log_psi[LOG_N];      /* gyro yaw since arming (rad, 2e-4 scale)      */
static int16_t _log_psienc[LOG_N];   /* encoder-implied yaw (rad, 2e-4 scale)        */
static int16_t _log_blpaid[LOG_N];   /* backlash-inversion travel (rad, 1e-4 scale)  */
static int16_t _log_pref[LOG_N];     /* moving-target position phi_ref (rad, LS_PHI) */
static int16_t _log_wref[LOG_N];     /* moving-target speed w_ref (rad/s, LS_U)      */
static int16_t _log_z[LOG_N];        /* position integrator z (rad*s, LS_Z)          */
static uint32_t _log_tick = 0;     /* ticks since recording started (200 Hz)       */
static uint8_t  _log_rate = 200;   /* samples/s actually recorded (for the header) */
/* Drive-log freeze (2026-12-25, drive test 5-5): the ring holds only the last
   5 s, and a hand tip a minute after a drive command dumped none of it. So
   once a drive command has ended, keep recording LOG_FREEZE_N more ticks and
   then stop writing: the next dump holds the drive, however late the tip. The
   robot keeps balancing as normal. Cleared on arming; one freeze per attempt. */
#define LOG_FREEZE_N   200U      /* ticks (1 s) recorded after the drive ends */
static uint32_t _log_freeze_in = 0;   /* countdown, armed while driving   */
static uint8_t  _log_frozen    = 0;
#if DIAG_TEST
static uint8_t  _diag_done = 0;    /* one-shot per boot */
#endif

static float HAL_tick;

void observer_task_init(void)
{
    if (!_is_init)
    {
        // CMSIS-RTOS API v2 Timer Documentation: https://www.keil.com/pack/doc/CMSIS/RTOS2/html/group__CMSIS__RTOS__TimerMgmt.html
        _observerTaskThreadID = osThreadNew(observer_task_update, NULL, &_observerTaskThreadAttr);   // Create the thread in the OS scheduler. 
        // Note: The thread starts automatically when osThreadNew is called
        _observerTimerID = osTimerNew(observer_timer_callback, osTimerPeriodic, (void *)5, NULL);

        _is_running = 1;
        _is_init = 1;
    }
}

void observer_task_start(void)
{
    if (!_is_running)
    {
        osThreadResume(_observerTaskThreadID);
        _is_running = 1;
    }
}

void observer_task_stop(void)
{
    if (_is_running)
    {
        osThreadSuspend(_observerTaskThreadID);
        _is_running = 0;
    }
}

uint8_t observer_task_is_running(void)
{
    return _is_running;
}

void observer_task_update(void *arg)
{
    UNUSED(arg);

    /* Bring up the IMU here, not in main(): the HAL tick needs the scheduler, so
       the I2C timeouts only work from a thread. Retry until it answers. */
    for (uint32_t tries = 1; IMU_init() != 0; tries++)
    {
        printf("IMU not responding (try %lu), retrying\n", (unsigned long)tries);
        osDelay(500);
    }

    HAL_tick = HAL_GetTick();

    /* Run update step at 200 Hz (5 ms) -- matches the MATLAB KF/LQR design. */
    osTimerStart(_observerTimerID, 5U);

    /* Delay Controller Starting so Observer has time to stabilize */
    osDelay(500);
    ctrl_armed = 1;   /* Kalman filter has converged: allow motor drive */

    uint8_t bias_reported = 0;
    while(1)
    {
        if (gyro_bias_valid && !bias_reported)
        {
            printf("GYRO_BIAS %.5f rad/s  yaw %.5f rad/s (ready to arm)  battery %.2f V\n",
                   (double)gyro_bias, (double)yaw_bias, (double)motor_battery_voltage());
            bias_reported = 1;
        }
        {   /* report low-battery transitions once each */
            static int batt_reported = 0;
            int bs = motor_battery_state();
            if (bs > batt_reported)
            {
                printf(bs == 2 ? "BATTERY CUTOFF %.2f V: drive disabled until reboot\n"
                               : "BATTERY LOW %.2f V: will not arm (charge the pack)\n",
                       (double)motor_battery_voltage());
                batt_reported = bs;
            }
        }
        /* After a recorded attempt has ended, dump the RAM log over UART.
           Runs here (not in the timer callback) so the long printf does not
           stall the 200 Hz loop; the robot has fallen so motors are off. */
        if (_log_state == LOG_DUMP)
        {
            uint32_t cnt   = (_log_n < LOG_N) ? _log_n : LOG_N;   /* samples held  */
            uint32_t first = _log_n - cnt;                        /* oldest sample */
            printf("LOG_BEGIN rate=%u n=%lu total=%lu balanced_s=%.2f diag=%d cols=i,theta,thetadot,ucmd,phi,wmeasA,wmeasB,acc,gyro,theta_kf,psi,psienc,blpaid,pref,wref,z gbias=%.5f batt=%.2f frozen=%d end_s=%.2f\n",
                   (unsigned)_log_rate, (unsigned long)cnt, (unsigned long)_log_n,
                   (double)_log_n / (double)_log_rate, (int)DIAG_TEST, (double)gyro_bias,
                   (double)motor_battery_voltage(), (int)_log_frozen,
                   (double)_log_tick / 200.0);
            for (uint32_t k = first; k < _log_n; k++)
            {
                uint32_t i = k % LOG_N;
                printf("%lu %.4f %.4f %.4f %.4f %.4f %.4f %.4f %.4f %.4f %.4f %.4f %.4f %.4f %.4f %.3f\n", (unsigned long)k,
                       LOG_UNPACK(_log_theta, i, LS_ANG), LOG_UNPACK(_log_thetadot, i, LS_RATE),
                       LOG_UNPACK(_log_u, i, LS_U), LOG_UNPACK(_log_phi, i, LS_PHI),
                       LOG_UNPACK(_log_wmeasA, i, LS_W), LOG_UNPACK(_log_wmeasB, i, LS_W),
                       LOG_UNPACK(_log_acc, i, LS_ANG), LOG_UNPACK(_log_gyro, i, LS_RATE),
                       LOG_UNPACK(_log_thkf, i, LS_RATE),
                       LOG_UNPACK(_log_psi, i, LS_RATE), LOG_UNPACK(_log_psienc, i, LS_RATE),
                       LOG_UNPACK(_log_blpaid, i, LS_ANG),
                       LOG_UNPACK(_log_pref, i, LS_PHI), LOG_UNPACK(_log_wref, i, LS_U),
                       LOG_UNPACK(_log_z, i, LS_Z));
            }
            printf("LOG_END\n");
            _log_state = LOG_IDLE;   /* ready to capture the next attempt */
        }
        osDelay(50);
    }
}

void observer_task_deinit(void)
{
    _is_init = 0;
    _is_running = 0;
}

#if DIAG_TEST == 2
#define DIAG_BUZZ_END   20U    /* 0.10 s */
#define DIAG_RAMP_START 50U    /* 0.25 s (was 0.50: robot had tipped / hand still on) */
#define DIAG_RAMP_PEAK  80U    /* 0.40 s */
#define DIAG_RAMP_END   110U   /* 0.55 s */
#define DIAG_OFF_TICK   110U
#define DIAG_ACCEL      20.0f  /* rad/s^2 wheel accel (r*a = 1.37 m/s^2 = 0.14 g) */
/* Commanded wheel speed for the reaction test at tick k since recording start. */
static float diag_reaction_profile(uint32_t k)
{
    if (k <= DIAG_RAMP_START) return 0.0f;
    if (k <= DIAG_RAMP_PEAK)  return DIAG_ACCEL * 0.005f * (float)(k - DIAG_RAMP_START);
    if (k <= DIAG_RAMP_END)   return DIAG_ACCEL * 0.005f * (float)(DIAG_RAMP_END - k);
    return 0.0f;
}
#endif

void observer_timer_callback(void *arg)
{
    UNUSED(arg);

    uint32_t HAL_tick_new = HAL_GetTick();
    uint32_t Ts_ms = HAL_tick_new-HAL_tick;

    /* Periodically make sure the IMU is awake (recovers from brownout/reset).
       At 200 Hz, every 40 loops ~= 5 Hz. */
    if (++_ka_div >= 40) { _ka_div = 0; IMU_keepalive(); }

    update_speed();
    motor_battery_update();   /* filtered pack voltage + low-battery state */

    /* phi = forward wheel travel = MEAN of the two wheels (2026-12-24). It was
       wheel A alone, so a spin on the spot (A forward, B back) looked like
       forward travel to the position loop (drive floor test 1). Encoder B is
       mirror-mounted, hence the minus sign (ENC_B_SIGN in observer.c). */
    int32_t enc_count_A = motor_encoder_getValue_A();
    int32_t enc_count_B = motor_encoder_getValue_B();
    get_phi(0.5f * ((float)enc_count_A - (float)enc_count_B), &phi);

#if MOTOR_CHAR_TEST
    {
        /* Voltage staircase, stepped on sample count n at the 200 Hz loop rate
           (dwell = n/200 s). Thresholds are scaled for 200 Hz so each voltage
           level holds ~1 s -- long enough to read a clean steady-state wheel
           speed and the rise (tau) for the inner-loop PI tuning. Wheels must be
           free to spin. */
        /* 2026-12-23: finer staircase (real volts since the battery fix):
           0.5 s settle, then 1 s at each of 1,2,3,4,6,8,10,12 V, then the same
           levels back down (friction hysteresis), then 0. One wheel-speed
           reading per level is the mean of its last 0.5 s. */
        static const float lv[] = { 1, 2, 3, 4, 6, 8, 10, 12, 10, 8, 6, 4, 3, 2, 1 };
        static uint32_t n = 0;
        float V = 0.0f;
        if (n >= 100U)
        {
            uint32_t idx = (n - 100U) / 200U;
            if (idx < sizeof(lv) / sizeof(lv[0])) V = lv[idx];
        }
        motor_A_apply_voltage(V);
        motor_B_apply_voltage(V);
        if ((n & 1) == 0)
            printf("n:%lu V:%.1f phi:%f ospeed:%f\n",
                   (unsigned long)n, (double)V, (double)phi, (double)observer_speed);
        n++;
        HAL_tick = HAL_tick_new;
        return;
    }
#endif

#if HOLD_V_TEST
    {
        static uint32_t n = 0, last_seq = 0, since = 0;
        if (motor_hold_test_seq != last_seq) { last_seq = motor_hold_test_seq; since = 0; }
        float v = (since < 12000U) ? motor_hold_test_v : 0.0f;   /* 60 s cut-out */
        since++;
        motor_A_apply_voltage(v);
        motor_B_apply_voltage(v);
        if ((n % 100U) == 0U)
            printf("hold v:%.2f wA:%.3f wB:%.3f encA:%ld encB:%ld batt:%.2f\n",
                   (double)v, (double)observer_speed, (double)observer_speed_B,
                   (long)motor_encoder_getValue_A(), (long)motor_encoder_getValue_B(),
                   (double)motor_battery_voltage());
        n++;
        HAL_tick = HAL_tick_new;
        return;
    }
#endif

#if VEL_STEP_TEST
    {
        /* Inner velocity-loop bench test (Test A). Hold the robot with the
           WHEELS OFF THE GROUND (free to spin). Bypasses the balance controller
           and instead commands a wheel-speed staircase through
           motor_apply_speed() EVERY tick, so the inner PI loop (motor.c,
           VEL_LOOP_ENABLE) is exercised closed-loop. Prints commanded speed wc
           vs measured speeds wA/wB so you can see tracking (wc vs wA) and any
           wheel mismatch (wA vs wB). Set back to 0 for normal balancing. */
        static uint32_t n = 0;
        if (n == 0)
        {   /* heading and speed loops start from zero (2026-12-23 per-wheel test) */
            motor_encoder_reset();
            observer_speed_reset();
            motor_vel_loop_reset();
        }
        float wc;
        if      (n <  100) wc =  0.0f;   /* 0.0-0.5 s  settle                 */
        else if (n <  300) wc =  1.0f;   /* 0.5-1.5 s  small step             */
        else if (n <  500) wc =  3.0f;   /* 1.5-2.5 s                         */
        else if (n <  700) wc =  5.0f;   /* 2.5-3.5 s                         */
        else if (n <  900) wc =  8.0f;   /* 3.5-4.5 s  near U_MAX 9           */
        else if (n < 1100) wc = -3.0f;   /* 4.5-5.5 s  reverse                */
        else              wc =  0.0f;   /* stop                              */
        if (n < 1300)
        {
            motor_apply_speed(wc);
            if ((n % 4) == 0)            /* print at 50 Hz (keep UART load low) */
                printf("n:%lu wc:%.2f wA:%.3f wB:%.3f hd:%.4f\n",
                       (unsigned long)n, (double)wc,
                       (double)observer_speed, (double)observer_speed_B,
                       (double)motor_heading_error());
        }
        else
        {
            motor_A_apply_voltage(0.0f);   /* test over: drive off */
            motor_B_apply_voltage(0.0f);
        }
        n++;
        HAL_tick = HAL_tick_new;
        return;
    }
#endif

#if GYRO_AXIS_TEST
    {
        static uint32_t n = 0;
        static float s[6], b[3], ang[3];
        IMU_read();
        float g[3] = { get_gyroX(), get_gyroY(), get_gyroZ() };
        float a[3] = { get_accX(),  get_accY(),  get_accZ()  };
        for (int k = 0; k < 3; k++) { s[k] += g[k]; s[3 + k] += a[k]; }
        if (n < 400) { for (int k = 0; k < 3; k++) b[k] += g[k] / 400.0f; }
        else         { for (int k = 0; k < 3; k++) ang[k] += (g[k] - b[k]) * 0.005f; }
        n++;
        if ((n % 20) == 0)
        {
            printf("t:%.1f g:%+.4f %+.4f %+.4f a:%+.2f %+.2f %+.2f int:%+.3f %+.3f %+.3f enc:%+.3f%s\n",
                   (double)(n * 0.005f),
                   (double)(s[0] / 20), (double)(s[1] / 20), (double)(s[2] / 20),
                   (double)(s[3] / 20), (double)(s[4] / 20), (double)(s[5] / 20),
                   (double)ang[0], (double)ang[1], (double)ang[2],
                   (double)motor_heading_enc_yaw(),
                   n == 400 ? "  (bias set)" : "");
            for (int k = 0; k < 6; k++) s[k] = 0.0f;
        }
        HAL_tick = HAL_tick_new;
        return;
    }
#endif

    float yi[2];
    IMU_read();
    yi[0] = get_acc_angleY();
    yi[1] = get_gyroY();
    float gx = get_gyroX();                           /* yaw rate (upright, left +) */
    gyro_bias_update(yi[1], gx, _log_state != LOG_RUN);   /* only re-estimated when truly still */
    update_SSKF(yi);

    float state[3];
    get_xhat_vel(&state);
    // float z = getIntegrator();
    ctrl_set_x1(state[0]);
    ctrl_set_x2(state[1]);
    ctrl_set_x3(state[2]);
    ctrl_set_omega(observer_speed);   /* p_theta needs M21*omega (controller.c) */
    drive_update(_log_state == LOG_RUN && DIAG_TEST == 0);   /* speed/turn commands */
    // ctrl_set_z(z);
    ctrl_update();
    float u;
    u = getControl();

    /* Record one sample into the RAM log (dumped later, see thread above). */
    switch (_log_state)
    {
    case LOG_IDLE:
        /* Begin a new recording once armed and held near upright. Zero the
           wheel-position reference HERE so the full-LQR position term and its
           integrator hold station about the release point (not the boot point),
           and so no free-spin wind-up carries into the attempt. */
#if DIAG_TEST == 1
        /* stationary test: any angle, just still */
        if (ctrl_armed && gyro_bias_valid && !_diag_done &&
            state[2] > -ARM_RATE_TH  && state[2] < ARM_RATE_TH)
#elif DIAG_TEST == 2
        if (ctrl_armed && gyro_bias_valid && !_diag_done && motor_battery_state() == 0 &&
            state[1] > -LOG_START_TH && state[1] < LOG_START_TH &&
            state[2] > -ARM_RATE_TH  && state[2] < ARM_RATE_TH)
#else
        /* also refuses to arm with a low pack (motor_battery_state, motor.c) */
        if (ctrl_armed && gyro_bias_valid && motor_battery_state() == 0 &&
            state[1] > -LOG_START_TH && state[1] < LOG_START_TH &&
            state[2] > -ARM_RATE_TH  && state[2] < ARM_RATE_TH)
#endif
        {
            if (_arm_count < ARM_HOLD_N) _arm_count++;
        }
        else
        {
            _arm_count = 0;
        }
        if (_arm_count >= ARM_HOLD_N)
        {
            _arm_count = 0;
            motor_encoder_reset();   /* phi -> 0 */
            observer_speed_reset();  /* else next speed sample spikes (count jump) */
            ctrl_reset();            /* clear integrator + speed command */
            motor_vel_loop_reset();  /* clear inner velocity-PI integrator */
            /* u above was computed from the pre-reset phi/z/omega: redo it
               from the cleared state so the first driven tick is clean. */
            phi = 0.0f;
            ctrl_set_x1(0.0f);
            ctrl_set_omega(0.0f);
            ctrl_update();
            u = getControl();
            _log_n = 0;
            _log_tick = 0;
            _log_rate = (DIAG_TEST == 1) ? 100 : 200;
            _log_freeze_in = 0;
            _log_frozen = 0;
#if DIAG_TEST
            _diag_done = 1;
#endif
            _log_state = LOG_RUN;
        }
        break;
    case LOG_RUN:
#if DIAG_TEST == 2
        u = diag_reaction_profile(_log_tick);  /* log the profile as ucmd */
#endif
        if (LOG_RING && !_log_frozen)
        {
            if (drive_is_driving())                     _log_freeze_in = LOG_FREEZE_N;
            else if (_log_freeze_in > 0U && --_log_freeze_in == 0U) _log_frozen = 1;
        }
        if ((LOG_RING || _log_n < LOG_N) && !_log_frozen &&
            (DIAG_TEST != 1 || (_log_tick & 1U) == 0U))
        {
            uint32_t j = _log_n % LOG_N;   /* == _log_n in the linear modes */
            _log_acc[j]      = log_pack(yi[0], LS_ANG);
            _log_gyro[j]     = log_pack(yi[1], LS_RATE);
            _log_thkf[j]     = log_pack(theta_kf, LS_RATE);  /* old KF can run to ~4 rad */
            _log_theta[j]    = log_pack(state[1], LS_ANG);
            _log_thetadot[j] = log_pack(state[2], LS_RATE);
            _log_u[j]        = log_pack(u, LS_U);                /* omega_cmd */
            _log_phi[j]      = log_pack(phi, LS_PHI);
            _log_wmeasA[j]   = log_pack(observer_speed, LS_W);   /* omega_meas, wheel A */
            _log_wmeasB[j]   = log_pack(observer_speed_B, LS_W); /* omega_meas, wheel B */
            _log_psi[j]      = log_pack(motor_heading_psi(), LS_RATE);
            _log_psienc[j]   = log_pack(motor_heading_enc_yaw(), LS_RATE);
            _log_blpaid[j]   = log_pack(getBacklashPaid(), LS_ANG);
            { float tg[5]; ctrl_get_target(tg);   /* pref, wref, z, busy_t, wc */
              _log_pref[j] = log_pack(tg[0], LS_PHI);
              _log_wref[j] = log_pack(tg[1], LS_U);
              _log_z[j]    = log_pack(tg[2], LS_Z); }
            _log_n++;
        }
        _log_tick++;
        if ((!LOG_RING && _log_n >= LOG_N) ||
            motor_battery_state() == 2 ||   /* 3S pack below 3.3 V/cell: stop */
            (DIAG_TEST != 1 &&   /* stationary test may be propped at any angle */
             (state[1] > LOG_FALL_TH || state[1] < -LOG_FALL_TH)))
        {
            _log_state = LOG_DUMP;   /* thread prints it, then -> LOG_IDLE */
        }
        break;
    default:                         /* LOG_DUMP: leave the buffer for the dump */
        break;
    }

    /* Drive ONLY during a recorded attempt (LOG_RUN). Idle (being picked up /
       held) and after a fall: motors off, inner-loop integrator cleared. */
#if DIAG_TEST == 1
    if (0)   /* stationary test: never drive */
    {
    }
#elif DIAG_TEST == 2
    if (ctrl_active && ctrl_armed && _log_state == LOG_RUN &&
        _log_tick <= DIAG_OFF_TICK)
    {
        if (_log_tick <= DIAG_BUZZ_END)
        {
            /* release cue: zero-mean +/-1.5 V square at 100 Hz -> audible, no motion */
            float vb = (_log_tick & 1U) ? 1.5f : -1.5f;
            motor_A_apply_voltage(vb);
            motor_B_apply_voltage(vb);
        }
        else
        {
            motor_apply_speed(u);   /* profile through the inner PI loop */
        }
    }
#else
    if (ctrl_active && ctrl_armed && _log_state == LOG_RUN)
    {
        motor_heading_gyro_update(gx - yaw_bias);   /* gyro heading (motor.c) */
        motor_apply_speed(u);
    }
#endif
    else
    {
        motor_vel_loop_reset();
        ctrl_reset();            /* drive off: no controller memory carries over */
        motor_A_apply_voltage(0.0f);
        motor_B_apply_voltage(0.0f);
    }

    HAL_tick = HAL_tick_new;
}
