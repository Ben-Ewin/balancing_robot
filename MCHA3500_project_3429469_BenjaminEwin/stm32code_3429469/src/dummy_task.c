#include "dummy_task.h"
#include "pendulum.h"
#include "motor.h"
#include "observer.h"
#include "observer_task.h"

#include <stdint.h>

#include "stm32f4xx_hal.h"
#include "cmsis_os2.h"
#include "uart.h"
#include "IMU.h"

static void dummy_task_update(void *arg);

static osThreadId_t _dummyTaskThreadID;
static osThreadAttr_t _dummyTaskThreadAttr = 
{
    .name = "dummy task",
    .priority = osPriorityIdle,
    .stack_size = 128
};

static uint8_t _is_running = 0;
static uint8_t _is_init = 0;
static uint8_t task_active = 0;

static float pot_value = 0.0;
static int32_t enc_value = 0;

void dummy_task_init(void)
{
    if (!_is_init)
    {
        // CMSIS-RTOS API v2 Timer Documentation: https://www.keil.com/pack/doc/CMSIS/RTOS2/html/group__CMSIS__RTOS__TimerMgmt.html
        _dummyTaskThreadID = osThreadNew(dummy_task_update, NULL, &_dummyTaskThreadAttr);   // Create the thread in the OS scheduler. 
        // Note: The thread starts automatically when osThreadNew is called
        _is_running = 1;
        _is_init = 1;
    }
}

void dummy_task_start(void)
{
    if (!_is_running)
    {
        osThreadResume(_dummyTaskThreadID);
        _is_running = 1;
    }
}

void dummy_task_stop(void)
{
    if (_is_running)
    {
        osThreadSuspend(_dummyTaskThreadID);
        _is_running = 0;
    }
}

uint8_t dummy_task_is_running(void)
{
    return _is_running;
}

void dummy_task_update(void *arg)
{
    UNUSED(arg);
    while(1)
    {
        // pot_value = pendulum_read_voltage();
        // // printf("Potentiometer value: %f\n", pot_value);

        // enc_value = motor_encoder_getValue();
        // // printf("Encoder value: %ld\n\n", enc_value);
        // // Non-blocking delay to wait


        // IMU_read();
        // float GyroX = get_gyroX();
        // float GyroY = get_gyroY();
        // float GyroZ = get_gyroZ();
        // float AccX = get_accX();
        // float AccY = get_accY();
        // float AccZ = get_accZ();
        // double Theta_X = get_acc_angleX();
        // double Theta_Y = get_acc_angleY();
        // double Theta_Z = get_acc_angleZ();
        // // printf("GyroX: %lf\n", GyroX);
        // // printf("GyroY: %lf\n", GyroY);
        // // printf("GyroZ: %lf\n", GyroZ);
        // // printf("AccX: %lf\n", AccX);
        // // printf("AccY: %lf\n", AccY);
        // // printf("AccZ: %lf\n", AccZ);
        // printf("Theta X: %lf\n", Theta_X);
        // printf("Theta Y: %lf\n", Theta_Y);
        // printf("Theta Z: %lf\n\n", Theta_Z);

        // motor_A_apply_voltage(0.0f);
        // int32_t encoder_A = motor_encoder_getValue_A();
        // printf("Encoder A: %ld\n", encoder_A);

        // motor_B_apply_voltage(0.0f);
        // int32_t encoder_B = motor_encoder_getValue_B();
        // printf("Encoder B: %ld\n", encoder_B);

        // printf("EXTI0 count: %lu, EXTI1 count: %lu\n", exti0_count, exti1_count);
        // printf("EXTI2 count: %lu, EXTI3 count: %lu\n", exti2_count, exti3_count);

        // float CURR_1, CURR_2, BATTERY_V;
        // motor_poll_ADC(&CURR_1, &CURR_2, &BATTERY_V);
        // printf("Current sens 1 = %lf, Current sens 2 = %lf, Battery Voltage = %lf\n", CURR_1, CURR_2, BATTERY_V);

        // int32_t enc = motor_encoder_getValue_A();
        // printf("enc: %ld\n", enc);
        float state[3];
        get_xhat_vel(&state);
        if (task_active)
        {
        printf("phi: %f,  theta: %f,  theta_dot: %f \n", state[0], state[1], state[2]);
        osDelay(99);
        }
        osDelay(1);
    }
}

void dummy_task_deinit(void)
{
    _is_init = 0;
    _is_running = 0;
}
