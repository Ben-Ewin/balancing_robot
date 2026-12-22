#include <stdint.h>
#include <stdlib.h>
#include <math.h>
#include "stm32f4xx_hal.h"
#include "cmsis_os2.h"
#include "uart.h"
#include "motor.h"
#include <stdio.h>

#ifndef M_PI
    #define M_PI 3.14159265358979323846f
#endif

#define REV_COUNT 1974.0f
#define R_a 5.153716161787512f
#define K_w 5.057453392693721f
#define Vsen 0.3577f
#define Voffset 1.6337f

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
    _htim3.Init.Prescaler = 1;
    _htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
    // _htim3.Init.Period = TIMERPERIOD;
    _htim3.Init.Period = 99;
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

void motor_A_apply_voltage(float voltage)
{
    float CURR_1, CURR_2, BATTERY_V, TORQUE;
    motor_poll_ADC(&CURR_1, &CURR_2, &BATTERY_V, &TORQUE);
    float duty = voltage*(255.0f/BATTERY_V);
    __HAL_TIM_SET_COMPARE(&_htim3, TIM_CHANNEL_1, 127 + duty);
    __HAL_TIM_SET_COMPARE(&_htim3, TIM_CHANNEL_2, 127 - duty);
}

void motor_B_apply_voltage(float voltage)
{
    float CURR_1, CURR_2, BATTERY_V, TORQUE;
    motor_poll_ADC(&CURR_1, &CURR_2, &BATTERY_V, &TORQUE);
    float duty = voltage*(255.0f/BATTERY_V);
    __HAL_TIM_SET_COMPARE(&_htim3, TIM_CHANNEL_3, 127 + duty);
    __HAL_TIM_SET_COMPARE(&_htim3, TIM_CHANNEL_4, 127 - duty);
}

void motor_apply_speed(float omega)
{
    // Vin = Ra*Ia + Kw*omega
    float CURR_1, CURR_2, BATTERY_V, TORQUE;
    motor_poll_ADC(&CURR_1, &CURR_2, &BATTERY_V, &TORQUE);
    float I_a = (CURR_1 + CURR_2);
    float Vin = R_a * I_a + K_w * omega;
    printf("Vin calculated: %f V\n",Vin);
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
    GPIO_InitStructure.Pull = GPIO_NOPULL;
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

int32_t motor_encoder_getValue_B(void)
{
    return enc_B_count;
}

void get_phi(float enc_count, float *phi_)
{
    float angle = 2.0f * M_PI * enc_count / REV_COUNT;
    *phi_ = angle;
}