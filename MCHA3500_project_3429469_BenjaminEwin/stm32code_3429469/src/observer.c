#include <stdint.h>
#include <stdlib.h>
#include <math.h>
#include "stm32f4xx_hal.h"
#include "cmsis_os2.h"
#include "observer.h"
#include "motor.h"

/* Must equal the actual observer loop period in ms (see observer_task.c timer).
 * Was 100.0 while the loop ran at 20 ms -> observer_speed read 5x low, which
 * corrupted the motor sysID. Loop is now 5 ms (200 Hz). */
#define OBSERVER_PERIOD 5.0f
#define REV_COUNT 1974.0f
#define OBS_N_STATE 3
#define OBS_N_OUTPUT 2
#define GYRO_SCALING_FACTOR 2.0f
#define JC_THETA 1.0f

#ifndef M_PI
    #define M_PI 3.14159265358979323846
#endif

static osThreadId_t _observerTaskThreadID;
static osThreadAttr_t _observerTaskThreadAttr = 
{
    .name = "Observer",
    .priority = osPriorityIdle,
    .stack_size = 128
};

static uint8_t _is_running = 0;
static uint8_t _is_init = 0;

int32_t last_enc_count = 0;
int32_t curr_enc_count = 0;
static int32_t last_enc_count_B = 0;

volatile float observer_speed   = 0.0f;   /* wheel A speed (rad/s) */
#define ENC_B_SIGN (-1.0f)   /* encoder B is mirror-mounted (see update_speed) */
volatile float observer_speed_B = 0.0f;   /* wheel B speed (rad/s) */

static float Ak[OBS_N_STATE*OBS_N_STATE] = {0.566796282450687f,  -0.015440427462562f,  -0.433126515412000f,
                                            0.004681614532783f,   0.822584385187810f,   0.000568692606844f,
                                            -0.566774128585327f,   0.017896738706282f,   0.433136387721141f};

static float Kb[OBS_N_STATE*OBS_N_OUTPUT] = {0.015440427462562f,   0.433126515412000f,
                                             0.177415614812190f,  -0.000568692606844f,
                                             -0.017896738706282f,   0.566863612278859f,};

volatile float xhat[OBS_N_STATE] = {0.0f, 0.0f, 0.0f};

static float xtemp[OBS_N_STATE] = {0.0f, 0.0f, 0.0f};

volatile float phi = 0.0f;
volatile float theta = 0.0f;
volatile float theta_dot = 0.0f;      /* used by the controller: gyro - gyro_bias */
volatile float theta_dot_kf = 0.0f;   /* old KF estimate xhat[0]*2, logged only   */
volatile float theta_kf = 0.0f;       /* old KF tilt xhat[1], logged only          */

/* --- Tilt: complementary filter (2026-12-22) ------------------------------
 * The SSKF corrects toward the accelerometer angle with a ~26 ms time
 * constant, but the accelerometer also senses the robot's own acceleration
 * (rolling, wheel drive): in the reaction test it read ~0 while the robot was
 * truly at -0.17 rad, and the KF tilt lagged the true tilt by up to 0.4 rad
 * while falling (fall cutoff tripped at a true 45 deg). The controller's tilt
 * is now
 *     theta = a*(theta + (gyro - gyro_bias)*T) + (1-a)*acc_angle,
 *     a = CF_TAU/(CF_TAU+T)
 * i.e. gyro-integrated, pulled slowly (CF_TAU) to the accelerometer to remove
 * drift. Offline on the logged test data, tau = 1 s tracked the gyro-
 * integrated truth to ~0.07 rad through the fall (KF: 0.4 rad). With the bias
 * frozen, the steady-state error is <= CF_TAU*bias_error ~ 0.005 rad. */
/* 2026-12-24 test, run 4-10 (logs/2026-12-24_0010_accelLQR-v2_cftau3_35s.txt):
   tau 3 s instead of 1 s, to see whether wheel acceleration leaking in through
   the accelerometer drives the 0.67 s sway (offline on run 4-3: estimate error
   at the sway frequency 0.0022 rad at tau 1, 0.0007 at tau 3). The sway did not
   shrink (gyro theta_dot std 0.14 vs 0.10, same period), so the leak is not the
   cause. Back to 1 s: validated, and less sensitive to gyro bias error. */
#define CF_TAU  1.0f
#define CF_T    0.005f
static uint8_t _cf_init = 0;

/* --- Gyro bias, frozen while handled (2026-12-22) --------------------------
 * The SSKF's bias state has a 10.7 s time constant and absorbs handling
 * transients: after the robot is picked up and stood upright its theta_dot was
 * off by ~0.1-0.25 rad/s for many seconds (x K_thetadot = several rad/s of
 * spurious wheel command). Its rate state also reads ~half the true rate, which
 * GYRO_SCALING_FACTOR = 2 was patching. So the controller now uses
 *     theta_dot = gyro - gyro_bias
 * with gyro_bias re-estimated only over 1 s windows in which the robot is
 * truly still (gyro peak-to-peak < GB_STILL_PP; sensor noise p-p ~0.004),
 * e.g. lying on the floor at boot or between runs. A hand-held robot does not
 * pass that test, so handling cannot corrupt it. Bias moves only ~0.005 rad/s
 * between boots, so a frozen value is plenty. */
#define GB_WIN       200U     /* 1 s at 200 Hz */
#define GB_STILL_PP  0.010f   /* rad/s */
/* The yaw gyro (X: along gravity when upright) gets its bias from the same
 * still windows; a window counts only if BOTH axes are still. Used by the gyro
 * heading hold (motor.c). Measured 2026-12-23: X bias -0.0139 rad/s. */
volatile float   gyro_bias = 0.0f;
volatile float   yaw_bias  = 0.0f;
volatile uint8_t gyro_bias_valid = 0;
static float    _gb_sum = 0.0f, _gb_min = 1e9f, _gb_max = -1e9f;
static float    _yb_sum = 0.0f, _yb_min = 1e9f, _yb_max = -1e9f;
static uint32_t _gb_n = 0;

static void gyro_bias_clear(void)
{
    _gb_n = 0; _gb_sum = 0.0f; _gb_min = 1e9f; _gb_max = -1e9f;
    _yb_sum = 0.0f; _yb_min = 1e9f; _yb_max = -1e9f;
}

void gyro_bias_update(float gyro, float yaw, uint8_t allow)
{
    if (!allow) { gyro_bias_clear(); return; }
    _gb_sum += gyro;
    if (gyro < _gb_min) _gb_min = gyro;
    if (gyro > _gb_max) _gb_max = gyro;
    _yb_sum += yaw;
    if (yaw < _yb_min) _yb_min = yaw;
    if (yaw > _yb_max) _yb_max = yaw;
    if (++_gb_n >= GB_WIN)
    {
        if ((_gb_max - _gb_min) < GB_STILL_PP && (_yb_max - _yb_min) < GB_STILL_PP)
        {
            gyro_bias = _gb_sum / (float)_gb_n;
            yaw_bias  = _yb_sum / (float)_gb_n;
            gyro_bias_valid = 1;
        }
        gyro_bias_clear();
    }
}

void update_speed(void)
{
    curr_enc_count = motor_encoder_getValue_A();
    float enc_counts_per_sec = ((float)curr_enc_count - (float)last_enc_count)/(0.001f*(float)OBSERVER_PERIOD);
    observer_speed = (enc_counts_per_sec/REV_COUNT) * 2 * M_PI;
    last_enc_count = curr_enc_count;
    // 1974 counts per rev

    /* Wheel B speed, same conversion. Encoder B is mounted mirror-image to A,
       so its raw count runs the opposite way: ENC_B_SIGN = -1 makes
       observer_speed_B positive when wheel B rolls the same way as a positive
       wheel A (sign-correct since 2026-12-23; earlier logs have wmeasB
       mirror-signed). Only logged for now -- needed once B is used, e.g. yaw. */
    int32_t curr_enc_count_B = motor_encoder_getValue_B();
    float enc_counts_per_sec_B = ((float)curr_enc_count_B - (float)last_enc_count_B)/(0.001f*(float)OBSERVER_PERIOD);
    observer_speed_B = ENC_B_SIGN * (enc_counts_per_sec_B/REV_COUNT) * 2 * M_PI;
    last_enc_count_B = curr_enc_count_B;
}

/* Call right after motor_encoder_reset(): re-baselines the speed differencer
   so the count jump to 0 is not read as a huge one-sample wheel speed. */
void observer_speed_reset(void)
{
    last_enc_count   = motor_encoder_getValue_A();
    last_enc_count_B = motor_encoder_getValue_B();
    observer_speed   = 0.0f;
    observer_speed_B = 0.0f;
}

void get_xhat_vel(float* xhat_)
{
    xhat_[0] = phi; //encoder values
    xhat_[1] = theta; //IMU angle (state_out 2)
    xhat_[2] = JC_THETA * theta_dot; //IMU angle (state_out 1)
}

void update_SSKF(float yi[2])
{
    //xhat = Ak*xhat + Kb*yi
    xtemp[0] = Ak[0]*xhat[0] + Ak[1]*xhat[1] + Ak[2]*xhat[2] + Kb[0]*yi[0] + Kb[1]*yi[1];
    xtemp[1] = Ak[3]*xhat[0] + Ak[4]*xhat[1] + Ak[5]*xhat[2] + Kb[2]*yi[0] + Kb[3]*yi[1];
    xtemp[2] = Ak[6]*xhat[0] + Ak[7]*xhat[1] + Ak[8]*xhat[2] + Kb[4]*yi[0] + Kb[5]*yi[1];

    xhat[0] = xtemp[0];
    xhat[1] = xtemp[1];
    xhat[2] = xtemp[2];

    // state_out[0] = xhat[0]*GYRO_SCALING_FACTOR;
    // state_out[1] = xhat[1];
    // state_out[2] = xhat[2];

    theta_kf     = xhat[1];                       /* old estimates, logged only */
    theta_dot_kf = xhat[0]*GYRO_SCALING_FACTOR;
    theta_dot = yi[1] - gyro_bias;                /* controller's tilt rate    */

    /* complementary filter -> controller's tilt */
    if (!_cf_init) { theta = yi[0]; _cf_init = 1; }
    else
    {
        const float a = CF_TAU / (CF_TAU + CF_T);
        theta = a * (theta + theta_dot * CF_T) + (1.0f - a) * yi[0];
    }
}