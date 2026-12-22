#include <stdint.h>
#include <stdlib.h>
#include <math.h>
#include "stm32f4xx_hal.h"
#include "cmsis_os2.h"
#include "observer.h"
#include "motor.h"

#define OBSERVER_PERIOD 100.0f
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

volatile float observer_speed = 0.0f;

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
volatile float theta_dot = 0.0f;

void update_speed(void)
{
    curr_enc_count = motor_encoder_getValue_A();
    float enc_counts_per_sec = ((float)curr_enc_count - (float)last_enc_count)/(0.001f*(float)OBSERVER_PERIOD);
    observer_speed = (enc_counts_per_sec/REV_COUNT) * 2 * M_PI;
    last_enc_count = curr_enc_count;
    // 1974 counts per rev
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

    theta = xhat[1];
    theta_dot = xhat[0]*GYRO_SCALING_FACTOR;
}