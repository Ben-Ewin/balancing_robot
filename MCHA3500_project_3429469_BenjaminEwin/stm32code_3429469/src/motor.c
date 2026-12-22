#include <stdint.h>
#include <stdlib.h>
#include <math.h>
#include "stm32f4xx_hal.h"
#include "cmsis_os2.h"
#include "uart.h"
#include "motor.h"
#include "observer.h"   /* observer_speed: measured wheel speed (rad/s) */
#include <stdio.h>

#ifndef M_PI
    #define M_PI 3.14159265358979323846f
#endif

#define REV_COUNT 1974.0f
#define R_a 5.153716161787512f
/* Back-EMF / velocity constant: volts per rad/s of wheel speed.
 * The MATLAB electrical sysID fit K_w = 5.0575, but that fit used a 5x-low
 * reported velocity (observer_speed bug), so it over-drives ~3.7x. Direct
 * open-loop measurement (apply V, measure wheel speed from the encoder) gives
 * V ~= 1.38*omega + 2.9: real Ke ~= 1.38 V.s/rad, max ~6.6 rad/s at 12 V. */
#define K_w 1.38f
/* Coulomb friction / stiction: the wheels do not move until the terminal
 * voltage clears ~2.9 V. Added as a sign-dependent feed-forward so even small
 * velocity commands produce motion (removes the dead zone around upright). */
#define V_FRICTION 2.9f
#define BATTERY_V_NOMINAL 12.0f   /* fallback if the battery ADC reads invalid */
#define Vsen 0.3577f
#define Voffset 1.6337f

/* ===========================================================================
 * Inner wheel-velocity PI loop
 * ---------------------------------------------------------------------------
 * The velocity-input LQR is designed on the assumption that the commanded wheel
 * speed omega is actually achieved. motor_apply_speed() was pure open-loop
 * feed-forward (Vin = K_w*omega + friction), so load torque from the pendulum,
 * battery sag and any K_w error make the REAL wheel speed deviate from the
 * command -- i.e. the plant the LQR sees no longer matches the one it was
 * designed for. This closes a PI loop around the measured wheel speed
 * (observer_speed, rad/s, refreshed every loop by update_speed() in
 * observer.c, which runs just before this function each 200 Hz tick) on top of
 * the back-EMF feed-forward:
 *
 *     e   = omega_cmd - omega_meas
 *     Vin = K_w*omega_cmd                (feed-forward: nominal V for omega)
 *         + KP_V*e + KI_V*integral(e)    (PI trim -> drives tracking error ->0)
 *         + sign(omega_cmd)*V_FRICTION   (Coulomb friction feed-forward)
 *
 * With the loop closed the board delivers the omega the LQR asked for, so the
 * as-designed LQR gains become valid. Set VEL_LOOP_ENABLE 0 to fall back to the
 * previous pure feed-forward behaviour for an A/B comparison.
 *
 * TUNING the PI gains. The voltage->wheel-speed plant is ~first order,
 *     P(s) = G / (tau*s + 1),   G = 1/K_w ~= 0.72 (rad/s)/V,  tau ~= 20-60 ms
 *            (the "~60 ms to speed" open-loop measurement -- re-measure with the
 *             MOTOR_CHAR_TEST staircase in observer_task.c if you want tau exact).
 * IMC tuning for a target closed-loop time constant lambda (pick lambda a few x
 * smaller than the pendulum's ~100 ms, e.g. 20-30 ms, so the inner loop is well
 * inside the balance loop but not so fast it amplifies encoder quantisation):
 *     KP_V = tau / (G*lambda) = tau*K_w/lambda
 *     KI_V = 1   / (G*lambda) = K_w/lambda
 * The defaults below are a deliberately conservative starting point
 * (tau~=0.03, lambda~=0.03). Bench-test wheels-off first (command a step omega,
 * confirm omega_meas tracks it) before trusting them under balance. */
#define VEL_LOOP_ENABLE  1
#define KP_V    1.5f     /* P gain  [V per (rad/s) of speed error]            */
#define KI_V    15.0f    /* I gain  [V per (rad/s * s)]                       */
#define VEL_LOOP_DT  0.005f  /* inner-loop period (s) = 200 Hz observer tick  */
#define VI_MAX  12.0f    /* integral-term clamp (V): anti-windup              */
#define VIN_MAX 12.0f    /* terminal-voltage clamp (V) ~ battery              */

static float vel_integ = 0.0f;   /* PI integrator state (volts) */

/* Clear the inner-loop integrator. Call at the start of each balance attempt
 * (see observer_task.c) so wind-up from one attempt cannot carry into the next. */
void motor_vel_loop_reset(void)
{
    vel_integ = 0.0f;
}

static TIM_HandleTypeDef _htim3;
static TIM_OC_InitTypeDef _sConfigPWM;
int32_t enc_A_count;
int32_t enc_B_count;

volatile uint32_t exti0_count = 0;
volatile uint32_t exti1_count = 0;
volatile uint32_t exti2_count = 0;
volatile uint32_t exti3_count = 0;

/* ADC variables */
ADC_HandleTypeDef hadc1;
ADC_ChannelConfTypeDef sConfigADC;

static float V_ADC_max = 3.3f;
// static float R = 0.125f;
// static float CURR_min = 0.0f;
// static float CURR_max = 2500.0f;
// static float BATTERY_min = 0.0f;
// static float BATTERY_max = 100.0f;

uint32_t CURR_SENS_1_ADC = 0;
float V_CURR_SENS_1 = 0.0f;
float I_CURR_SENS_1 = 0.0f;
float MOTOR_A_CURRENT = 0.0f;

uint32_t CURR_SENS_2_ADC = 0;
float V_CURR_SENS_2 = 0.0f;
float I_CURR_SENS_2 = 0.0f;
float MOTOR_B_CURRENT = 0.0f;

uint32_t BATTERY_ADC = 0;
float V_BATTERY = 0.0f;

float V_Torque = 0.0f;

void motor_PWM_init(void)
{
    /* Enable TIM3 clock */
    /* Enable GPIOA clock */
    // __HAL_RCC_TIM3_CLK_ENABLE();
    // __HAL_RCC_GPIOA_CLK_ENABLE();
    // __HAL_RCC_GPIOB_CLK_ENABLE();

    __TIM3_CLK_ENABLE();
    __GPIOA_CLK_ENABLE();
    __GPIOB_CLK_ENABLE();

    /* Initialise PA6 with:
        - Pin 6
        - Alternate function push-pull mode
        - No pull
        - High frequency
        - Alternate function 2 - Timer 3*/
    GPIO_InitTypeDef  GPIO_InitStructure;
    GPIO_InitStructure.Pin = GPIO_PIN_6|GPIO_PIN_7;
    GPIO_InitStructure.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStructure.Pull = GPIO_NOPULL;
    GPIO_InitStructure.Speed = GPIO_SPEED_FREQ_HIGH;
    GPIO_InitStructure.Alternate = GPIO_AF2_TIM3;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStructure);

    GPIO_InitStructure.Pin = GPIO_PIN_0|GPIO_PIN_1;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStructure);

    /* Initialise timer 3 with:
        - Instance TIM3
        - Prescaler of 1
        - Counter mode up
        - Timer period to generate a 10kHz signal
        - Clock division of 0 */
    _htim3.Instance = TIM3;
    /* TIM3 clock = 100 MHz. Prescaler 38 (/39) + period 255 (/256) -> ~10 kHz
       PWM. The old 1/99 gave ~500 kHz, far above the L298's switching limit, so
       the bridge could not follow and drive was not proportional. Period 255
       also makes the 127-centre / 255-range duty convention correct (127 = 50%
       = motor stopped for the locked-antiphase IN1/IN2 drive). */
    _htim3.Init.Prescaler = 38;
    _htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
    _htim3.Init.Period = 255;
    _htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;

    /* Configure timer 3, channel 1 with:
        - Output compare mode PWM1
        - Pulse = 0
        - OC polarity high
        - Fast mode disabled */
    _sConfigPWM.OCMode = TIM_OCMODE_PWM1;
    _sConfigPWM.Pulse = 0;
    // _sConfigPWM.Pulse = (uint32_t)(99 * 0.25);
    _sConfigPWM.OCPolarity = TIM_OCPOLARITY_HIGH;
    _sConfigPWM.OCFastMode = TIM_OCFAST_DISABLE;

    /* Set initial Timer 3, channel 1 compare value */
    HAL_TIM_PWM_Init(&_htim3);
    HAL_TIM_PWM_ConfigChannel(&_htim3, &_sConfigPWM, TIM_CHANNEL_1);
    HAL_TIM_PWM_ConfigChannel(&_htim3, &_sConfigPWM, TIM_CHANNEL_2);
    HAL_TIM_PWM_ConfigChannel(&_htim3, &_sConfigPWM, TIM_CHANNEL_3);
    HAL_TIM_PWM_ConfigChannel(&_htim3, &_sConfigPWM, TIM_CHANNEL_4);
    /* Start Timer 3, channel 1 */
    HAL_TIM_PWM_Start(&_htim3, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&_htim3, TIM_CHANNEL_2);
    HAL_TIM_PWM_Start(&_htim3, TIM_CHANNEL_3);
    HAL_TIM_PWM_Start(&_htim3, TIM_CHANNEL_4);
}

void motor_A_run(int speed)
{
    speed = speed * 1.27;
    __HAL_TIM_SET_COMPARE(&_htim3, TIM_CHANNEL_1, 127 + speed);
    __HAL_TIM_SET_COMPARE(&_htim3, TIM_CHANNEL_2, 127 - speed);
}

void motor_B_run(int speed)
{
    speed = speed * 1.27;
    __HAL_TIM_SET_COMPARE(&_htim3, TIM_CHANNEL_3, 127 + speed);
    __HAL_TIM_SET_COMPARE(&_htim3, TIM_CHANNEL_4, 127 - speed);
}

/* Locked-antiphase drive on an L298 (period 255, centre 127):
 *   compare = 127 +/- duty,  duty in [-127, +127]
 * Average motor voltage = (2*duty/255)*Vbatt, so full Vbatt needs duty ~127.5.
 * (The old scale 255/Vbatt was 2x too large and saturated at half voltage.) */
static float motor_duty_from_voltage(float voltage)
{
    float vbat;
    { float c1,c2,torq; motor_poll_ADC(&c1,&c2,&vbat,&torq); }
    if (vbat < 1.0f) vbat = BATTERY_V_NOMINAL;   /* guard bad battery reading */
    float duty = voltage * (127.5f / vbat);
    if (duty >  127.0f) duty =  127.0f;
    if (duty < -127.0f) duty = -127.0f;
    return duty;
}

void motor_A_apply_voltage(float voltage)
{
    float duty = motor_duty_from_voltage(voltage);
    __HAL_TIM_SET_COMPARE(&_htim3, TIM_CHANNEL_1, (uint32_t)(127.0f + duty));
    __HAL_TIM_SET_COMPARE(&_htim3, TIM_CHANNEL_2, (uint32_t)(127.0f - duty));
}

void motor_B_apply_voltage(float voltage)
{
    float duty = motor_duty_from_voltage(voltage);
    __HAL_TIM_SET_COMPARE(&_htim3, TIM_CHANNEL_3, (uint32_t)(127.0f + duty));
    __HAL_TIM_SET_COMPARE(&_htim3, TIM_CHANNEL_4, (uint32_t)(127.0f - duty));
}

void motor_apply_speed(float omega)
{
    /* Commanded wheel angular velocity -> motor terminal voltage.
     *
     * Back-EMF feed-forward:  Vff = K_w * omega.
     *
     * The measured-current IR term (R_a * I_a) was removed. The current sensor
     * reads a small, noisy offset at zero current (its conversion sits just
     * below the 2.5 V zero-current bias), so R_a * I_a injected a phantom
     * terminal voltage of up to ~1.8 V even when omega = 0 -- the source of the
     * random motor jitter observed at rest. Pure back-EMF feed-forward gives
     * Vff = 0 at omega = 0. Re-introduce R_a * I_a only after the current
     * sensor's zero offset has been calibrated out. */
    float Vin = K_w * omega;

#if VEL_LOOP_ENABLE
    /* --- PI trim on the wheel-speed tracking error -----------------------
     * observer_speed is the measured wheel speed (rad/s) from encoder A,
     * refreshed by update_speed() at the top of the same 200 Hz tick, so it is
     * the speed produced by last tick's voltage -- a clean one-sample-delayed
     * discrete feedback measurement. */
    float err = omega - observer_speed;

    float Vp     = KP_V * err;
    float integ_next = vel_integ + KI_V * err * VEL_LOOP_DT;
    if (integ_next >  VI_MAX) integ_next =  VI_MAX;   /* clamp integral term */
    if (integ_next < -VI_MAX) integ_next = -VI_MAX;

    Vin += Vp + integ_next;
#endif

    /* Coulomb friction feed-forward: push past stiction in the command's
     * direction so small omega still moves the wheels. Dead band near zero
     * (|omega| < 0.02 rad/s) gets no kick, to avoid chatter at rest. */
    if (omega >  0.02f) Vin += V_FRICTION;
    else if (omega < -0.02f) Vin -= V_FRICTION;

#if VEL_LOOP_ENABLE
    /* Conditional integration (anti-windup): only commit the new integrator
     * value when the terminal voltage is not saturated, or when integrating
     * would pull Vin back out of saturation. Stops the integrator winding up
     * while the drive is pinned at the rail. */
    if (Vin > VIN_MAX)       { if (err < 0.0f) vel_integ = integ_next; }
    else if (Vin < -VIN_MAX) { if (err > 0.0f) vel_integ = integ_next; }
    else                     { vel_integ = integ_next; }

    if (Vin >  VIN_MAX) Vin =  VIN_MAX;
    if (Vin < -VIN_MAX) Vin = -VIN_MAX;
#endif

    motor_A_apply_voltage(Vin);
    motor_B_apply_voltage(Vin);
}

void motor_encoder_init(void)
{
    /* Enable GPIOC clock */
    __HAL_RCC_GPIOC_CLK_ENABLE();

    __HAL_RCC_SYSCFG_CLK_ENABLE();

    /* Initialise PC0, PC1 with:
        - Pin 0|1
        - Interrupt rising and falling edge
        - No pull
        - High frequency */
    GPIO_InitTypeDef  GPIO_InitStructure;
    GPIO_InitStructure.Pin = GPIO_PIN_0|GPIO_PIN_1|GPIO_PIN_2|GPIO_PIN_3;
    GPIO_InitStructure.Mode = GPIO_MODE_IT_RISING_FALLING;
    /* Internal pull-ups on the encoder lines. Diagnostic/mitigation for a
       floating PC3 (encoder B ch-B) that chattered (~3x spurious edges) after
       its connection was fixed -- a missing/weak external pull-up rings an
       open-collector output. The internal ~40k pull-up is weak but may quiet
       it; wheel A (clean external pull-ups) is unaffected. */
    GPIO_InitStructure.Pull = GPIO_PULLUP;
    GPIO_InitStructure.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOC, &GPIO_InitStructure);

    /* TODO: Set priority of external interrupt lines 0,1 to 0x0f, 0x0f
        To find the IRQn_Type definition see "MCHA3500 Windows Toolchain\workspace\STM32Cube_F4_FW\Drivers\
        CMSIS\Device\ST\STM32F4xx\Include\stm32f446xx.h" */

    /* TODO: Enable external interrupt for lines 0, 1 */

    /* Map EXTI lines to Port C - THIS IS WHAT'S MISSING */
    // SYSCFG->EXTICR[0] &= ~(SYSCFG_EXTICR1_EXTI0_Msk | SYSCFG_EXTICR1_EXTI1_Msk);
    // SYSCFG->EXTICR[0] |= (SYSCFG_EXTICR1_EXTI0_PC | SYSCFG_EXTICR1_EXTI1_PC);
    // SYSCFG->EXTICR[0] &= ~(SYSCFG_EXTICR1_EXTI2_Msk | SYSCFG_EXTICR1_EXTI3_Msk);
    // SYSCFG->EXTICR[0] |= (SYSCFG_EXTICR1_EXTI2_PC | SYSCFG_EXTICR1_EXTI3_PC);

    /* Set priority of external interrupt lines 0 and 1 */
    HAL_NVIC_SetPriority(EXTI0_IRQn, 0x0F, 0);
    HAL_NVIC_SetPriority(EXTI1_IRQn, 0x0F, 0);
    HAL_NVIC_SetPriority(EXTI2_IRQn, 0x0F, 0);
    HAL_NVIC_SetPriority(EXTI3_IRQn, 0x0F, 0);

    /* Enable external interrupts for lines 0 and 1 */
    HAL_NVIC_EnableIRQ(EXTI0_IRQn);
    HAL_NVIC_EnableIRQ(EXTI1_IRQn);
    HAL_NVIC_EnableIRQ(EXTI2_IRQn);
    HAL_NVIC_EnableIRQ(EXTI3_IRQn);
}

void motor_current_init(void)
{
    __HAL_RCC_ADC1_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();
    GPIO_InitTypeDef  GPIO_InitStructure;
    GPIO_InitStructure.Pin = GPIO_PIN_0|GPIO_PIN_1;
    GPIO_InitStructure.Mode = GPIO_MODE_ANALOG;
    GPIO_InitStructure.Pull = GPIO_NOPULL;
    GPIO_InitStructure.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStructure);

    GPIO_InitStructure.Pin = GPIO_PIN_4;
    HAL_GPIO_Init(GPIOC, &GPIO_InitStructure);



    hadc1.Instance = ADC1;
    hadc1.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV2; // page 89
    hadc1.Init.Resolution = ADC_RESOLUTION_12B;
    hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
    hadc1.Init.ContinuousConvMode = DISABLE;
    hadc1.Init.NbrOfConversion = 1;


    /* TODO: Configure the ADC to:
                use channel 0,
                sequence rank of 1,
                480 cycle sample time,
                offset of 0.                            */
    // sConfigADC.Channel = ???;
    sConfigADC.Channel = ADC_CHANNEL_0;
    sConfigADC.Rank = 1;
    sConfigADC.SamplingTime = ADC_SAMPLETIME_480CYCLES;
    sConfigADC.Offset = 0;

    /* TODO: Initialise ADC */  
    HAL_ADC_Init(&hadc1);

    /* TODO: Configure the ADC channel 0. Note: this should be sequence rank 1 */
    HAL_ADC_ConfigChannel(&hadc1, &sConfigADC);
    /* TODO: Configure the ADC channel 1. Note: this should be sequence rank 2 */  
    sConfigADC.Channel = ADC_CHANNEL_1;
    sConfigADC.Rank = 2;
    HAL_ADC_ConfigChannel(&hadc1, &sConfigADC);
    /* TODO: Configure the ADC channel 14. Note: this should be sequence rank 3 */
    sConfigADC.Channel = ADC_CHANNEL_14;
    sConfigADC.Rank = 3;
    HAL_ADC_ConfigChannel(&hadc1, &sConfigADC);
    /* TODO: Configure the ADC channel . Note: this should be sequence rank 4 */
    sConfigADC.Channel = ADC_CHANNEL_5;
    sConfigADC.Rank = 4;
    HAL_ADC_ConfigChannel(&hadc1, &sConfigADC);
    
    HAL_ADC_MspInit(&hadc1);
}

void motor_poll_ADC(float *CURR_1, float *CURR_2, float *BATTERY_V, float *TORQUE)
{
    sConfigADC.Rank = 1;
    sConfigADC.SamplingTime = ADC_SAMPLETIME_480CYCLES;
    sConfigADC.Offset = 0;

    sConfigADC.Channel = ADC_CHANNEL_0;
    HAL_ADC_ConfigChannel(&hadc1, &sConfigADC);
    HAL_ADC_Start(&hadc1);
    HAL_ADC_PollForConversion(&hadc1, 255);
    CURR_SENS_1_ADC = HAL_ADC_GetValue(&hadc1);
    /* Compute the 4-20mA current */
    V_CURR_SENS_1 = V_ADC_max*(float)CURR_SENS_1_ADC/4095.0f;
    I_CURR_SENS_1 = (V_CURR_SENS_1 - 2.5f)/0.4f;
    MOTOR_A_CURRENT = 0;
    HAL_ADC_Stop(&hadc1);


    sConfigADC.Channel = ADC_CHANNEL_1;
    HAL_ADC_ConfigChannel(&hadc1, &sConfigADC);
    HAL_ADC_Start(&hadc1);
    HAL_ADC_PollForConversion(&hadc1, 255);
    CURR_SENS_2_ADC = HAL_ADC_GetValue(&hadc1);
    /*  Compute the 4-20mA current */
    V_CURR_SENS_2 = V_ADC_max*(float)CURR_SENS_2_ADC/4095.0f;
    I_CURR_SENS_2 = (V_CURR_SENS_2 - 2.5f)/0.4f;
    MOTOR_B_CURRENT = 0;
    HAL_ADC_Stop(&hadc1);


    sConfigADC.Channel = ADC_CHANNEL_14;
    HAL_ADC_ConfigChannel(&hadc1, &sConfigADC);
    HAL_ADC_Start(&hadc1);
    HAL_ADC_PollForConversion(&hadc1, 255);
    BATTERY_ADC = HAL_ADC_GetValue(&hadc1);
    /*  Compute the 4-20mA current */
    V_BATTERY = (V_ADC_max*(float)BATTERY_ADC/4095.0f) * (10.0f + 3.9f/3.9f);
    HAL_ADC_Stop(&hadc1);


    sConfigADC.Channel = ADC_CHANNEL_5;
    HAL_ADC_ConfigChannel(&hadc1, &sConfigADC);
    HAL_ADC_Start(&hadc1);
    HAL_ADC_PollForConversion(&hadc1, 255);
    BATTERY_ADC = HAL_ADC_GetValue(&hadc1);
    /*  Compute the 4-20mA current */
    V_Torque = (V_ADC_max*(float)BATTERY_ADC/4095.0f) * (10.0f + 3.9f/3.9f);
    HAL_ADC_Stop(&hadc1);

    float Torque = Vsen*(V_Torque - Voffset);

    *CURR_1 = I_CURR_SENS_1;
    *CURR_2 = I_CURR_SENS_2;
    *BATTERY_V = V_BATTERY;
    *TORQUE = Torque;
}

void EXTI0_IRQHandler(void)
{
    exti0_count++;  // Debug counter

    /* TODO: Check if PC0 == PC1. Adjust encoder count accordingly. */
    uint8_t pc0_state = HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_0);
    uint8_t pc1_state = HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_1);
    if (pc0_state == pc1_state)
    {
        enc_A_count++;
    }
    else
    {
        enc_A_count--;
    }
    /* TODO: Reset interrupt */
    __HAL_GPIO_EXTI_CLEAR_IT(GPIO_PIN_0);
}

void EXTI1_IRQHandler(void)
{
    exti1_count++;  // Debug counter

    /* TODO: Check if PC0 == PC1. Adjust encoder count accordingly. */
    uint8_t pc0_state = HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_0);
    uint8_t pc1_state = HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_1);
    if (pc0_state == pc1_state)
    {
        enc_A_count--;
    }
    else
    {
        enc_A_count++;
    }
    /* TODO: Reset interrupt */
    __HAL_GPIO_EXTI_CLEAR_IT(GPIO_PIN_1);
}

void EXTI2_IRQHandler(void)
{
    exti2_count++;  // Debug counter

    /* TODO: Check if PC0 == PC1. Adjust encoder count accordingly. */
    uint8_t pc2_state = HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_2);
    uint8_t pc3_state = HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_3);
    if (pc2_state == pc3_state)
    {
        enc_B_count++;
    }
    else
    {
        enc_B_count--;
    }
    /* TODO: Reset interrupt */
    __HAL_GPIO_EXTI_CLEAR_IT(GPIO_PIN_2);
}

void EXTI3_IRQHandler(void)
{
    exti3_count++;  // Debug counter

    /* TODO: Check if PC0 == PC1. Adjust encoder count accordingly. */
    uint8_t pc2_state = HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_2);
    uint8_t pc3_state = HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_3);
    if (pc2_state == pc3_state)
    {
        enc_B_count--;
    }
    else
    {
        enc_B_count++;
    }
    /* TODO: Reset interrupt */
    __HAL_GPIO_EXTI_CLEAR_IT(GPIO_PIN_3);
}

int32_t motor_encoder_getValue_A(void)
{
    return enc_A_count;
}

/* Zero both wheel-angle counts (resets the phi = 0 position reference). */
void motor_encoder_reset(void)
{
    enc_A_count = 0;
    enc_B_count = 0;
}

int32_t motor_encoder_getValue_B(void)
{
    return enc_B_count;
}

void get_phi(float enc_count, float *phi_)
{
    float angle = 2.0f * M_PI * enc_count / REV_COUNT;
    *phi_ = angle;
}