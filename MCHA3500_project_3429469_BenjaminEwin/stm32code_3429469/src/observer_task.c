#include "observer_task.h"
#include "observer.h"
#include "controller.h"
#include <stdint.h>
#include "stm32f4xx_hal.h"
#include "cmsis_os2.h"
#include "uart.h"
#include "motor.h"
#include "IMU.h"

static void observer_task_update(void *arg);
void observer_timer_callback(void *arg);

static osThreadId_t _observerTaskThreadID;
static osThreadAttr_t _observerTaskThreadAttr = 
{
    .name = "observer",
    .priority = osPriorityIdle,
    .stack_size = 128
};

osTimerId_t _observerTimerID;

static uint8_t _is_running = 0;
static uint8_t _is_init = 0;
static uint8_t _ctrl_running = 0;
static uint8_t ctrl_active = 1;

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

    HAL_tick = HAL_GetTick();

    /* Run Update Step at 50hz */
    osTimerStart(_observerTimerID, 20U);

    /* Delay Controller Starting so Observer has time to stabilize */
    osDelay(500);

    while(1)
    {
        /* Add other observer functions that occur less frequently */

        osDelay(1000);
    }
}

void observer_task_deinit(void)
{
    _is_init = 0;
    _is_running = 0;
}

void observer_timer_callback(void *arg)
{
    UNUSED(arg);

    uint32_t HAL_tick_new = HAL_GetTick();
    uint32_t Ts_ms = HAL_tick_new-HAL_tick;

    update_speed();

    int32_t enc_count_A = motor_encoder_getValue_A();
    get_phi((float)enc_count_A, &phi);

    float yi[2];
    IMU_read();
    yi[0] = get_acc_angleY();
    yi[1] = get_gyroY();
    update_SSKF(yi);

    float state[3];
    get_xhat_vel(&state);
    // float z = getIntegrator();
    ctrl_set_x1(state[0]);
    ctrl_set_x2(state[1]);
    ctrl_set_x3(state[2]);
    // ctrl_set_z(z);
    ctrl_update();
    float u;
    u = getControl();

    printf("u: %f\n", u);

    if (ctrl_active)
    {
        motor_apply_speed(u);
    }

    HAL_tick = HAL_tick_new;
}
