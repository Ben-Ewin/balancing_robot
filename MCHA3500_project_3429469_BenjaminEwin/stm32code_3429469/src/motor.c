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
/* 2026-12-23: the 1.38 / 2.9 V / KP_V 1.5 / KI_V 15 values were measured and
 * tuned while the "battery voltage" came from a floating pin (~21.2 V average
 * against a real 12.38 V; see the battery section below), so 1 commanded volt
 * gave ~0.584 real volts. Scaled by VOLT_SCALE_2026_12_23 they keep the drive
 * behaviour the robot balanced with. PROVISIONAL: re-measure with
 * MOTOR_CHAR_TEST (wheels off the ground) now that volts are real. */
#define VOLT_SCALE_2026_12_23 (12.38f / 21.2f)
/* MEASURED 2026-12-23 in real volts (MOTOR_CHAR_TEST, wheels off the ground,
 * 1-12 V up and down, logs/2026-12-23_1433_motorchar_realvolts.txt):
 * V = 0.848*w + 1.87, rms residual 0.03 V, no up/down hysteresis; wheels
 * stopped at 2 V, moving at 3 V; 12.0 rad/s at 12 V unloaded. The provisional
 * scaled values were 0.806 and 1.69 V. KP_V/KI_V stay scaled (tuned values). */
#define K_w 0.848f
/* Coulomb friction / stiction: the wheels do not move until the terminal
 * voltage clears ~2.9 V. Added as a sign-dependent feed-forward so even small
 * velocity commands produce motion (removes the dead zone around upright). */
#define V_FRICTION 1.87f
#define BATTERY_V_NOMINAL 11.1f   /* fallback if the battery ADC reads invalid (3S LiPo) */

/* ---------------------------------------------------------------------------
 * Battery voltage (fixed 2026-12-23)
 * PCB (MCHA3500_PCB.kicad_sch): battery -> D2 -> F1 -> +12V -> R1 10k -> BMS
 * -> R2 3.8k -> GND, with a 5 V zener D1 clamp. BMS goes to PA4 = ADC1 ch 4.
 * The firmware used to read ADC ch 14 (PC4, the PCB's unconnected GPIO8 line)
 * with the scale (10 + 3.9/3.9) = 11, so the "battery" was a floating pin that
 * read 19.6-22.9 V. Every duty cycle was scaled by that, so the motors got
 * ~0.55x the commanded volts, with ~8% random gain noise. The motor bridge
 * (J4) is fed from the raw battery, before D2, so add D2's drop back.
 * The battery is now sampled once per 200 Hz tick (motor_battery_update()) and
 * low-pass filtered; the duty cycle uses the fast filter, the low-battery
 * logic the slow one. */
#define BATT_R_TOP      10000.0f
#define BATT_R_BOT       3800.0f
#define BATT_V_D2           0.4f  /* D2 forward drop at idle current; unmarked SMA
                                     diode -- measure TP3 (12V_RAW) - TP5 (+12V) */
#define BATT_TAU_FAST       0.02f /* s: duty compensation follows sag */
#define BATT_TAU_SLOW       2.0f  /* s: low-battery decision ignores drive transients */
#define BATT_VALID_MIN      5.0f  /* below this the pack is off/absent (USB power) */
/* 3S LiPo 11.1 V, 5000 mAh. Resting 12.6 V full, ~11.1 V nominal. */
#define BATT_ARM_MIN       10.5f  /* 3.5 V/cell: refuse to arm below this     */
#define BATT_CUTOFF         9.9f  /* 3.3 V/cell sustained: stop driving        */
#define BATT_TICK_DT        0.005f

static float vbat_fast = BATTERY_V_NOMINAL;
static float vbat_slow = BATTERY_V_NOMINAL;
static uint8_t vbat_init = 0;
static uint8_t vbat_cut = 0;      /* latched until reboot once below BATT_CUTOFF */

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
#define KP_V    (1.5f * VOLT_SCALE_2026_12_23)   /* P gain [V per (rad/s) of speed error] */
#define KI_V    (15.0f * VOLT_SCALE_2026_12_23)  /* I gain [V per (rad/s * s)]            */
#define VEL_LOOP_DT  0.005f  /* inner-loop period (s) = 200 Hz observer tick  */
#define VI_MAX  12.0f    /* integral-term clamp (V): anti-windup              */
#define VIN_MAX 12.0f    /* terminal-voltage clamp (V) ~ battery              */

static float vel_integ   = 0.0f;   /* wheel A PI integrator state (volts) */
static float vel_integ_B = 0.0f;   /* wheel B PI integrator state (volts) */

/* Heading hold (2026-12-23). Until now one PI loop ran on encoder A and the
 * same voltage went to both motors, so wheel B was open-loop: it ran ~8-11%
 * faster than A (runs 4-4, 4-5) and the robot turned. Each wheel now has its
 * own PI loop, and the wheel-angle difference (A - B, in wheel rad; 0 at the
 * last encoder reset) is held at heading_ref by splitting the speed command:
 *     d = HEAD_KP * ((phiA - phiB) - heading_ref),  |d| <= HEAD_DMAX
 *     omega_A = omega - d,   omega_B = omega + d
 * The speed loops have integral action, so P on the angle difference settles
 * with no steady error; time constant 1/(2*HEAD_KP) = 0.25 s. Turning later =
 * moving heading_ref (wheel rad of A-B; robot yaw = r*(A-B)/track). */
#define HEAD_KP     (2.0f)    /* rad/s of speed split per rad of A-B difference */
#define HEAD_DMAX   (1.0f)    /* rad/s max split (keeps balance headroom)       */
#define ENC_B_SIGN_M (-1.0f)  /* encoder B is mirror-mounted (as in observer.c) */
static float heading_ref = 0.0f;
extern int32_t enc_A_count;   /* defined below; updated by the encoder ISRs */
extern int32_t enc_B_count;

void motor_set_heading_ref(float ref) { heading_ref = ref; }

/* Wheel-angle difference A - B (wheel rad), 0 at the last encoder reset. */
static float wheel_diff(void)
{
    float dA = 2.0f * (float)M_PI * (float)enc_A_count / REV_COUNT;
    float dB = ENC_B_SIGN_M * 2.0f * (float)M_PI * (float)enc_B_count / REV_COUNT;
    return dA - dB;
}

float motor_heading_error(void)
{
    return wheel_diff() - heading_ref;
}

/* Gyro heading hold (2026-12-23). The encoder hold above keeps A - B fixed, so
 * it cannot see a turn the wheels did not make (slip, a hand twist: run 4-7).
 * The yaw gyro measures the turn itself. Outer loop, slow, on top of the
 * encoder hold:
 *     psi         += T * (gyro_x - yaw_bias)           (0 at arming; left = +)
 *     heading_ref += T * clamp(-SIGN * K * (W/r) * psi, +/-RMAX)
 * With the encoder hold tracking heading_ref, yaw follows SIGN*(r/W)*heading_ref,
 * so psi decays as exp(-K t) -- the robot turns back to its arming heading.
 *   r = 0.03425 m: wheel DIAMETER is 68.5 mm (the MATLAB model's r = 0.0685 is
 *       the diameter by mistake; the balance gains use measured lambda and c,
 *       so they are unaffected). W = 0.230 m tyre centre to tyre centre.
 *   SIGN: yaw = SIGN * r * (A - B) / W, set from the roll test
 *       (GYRO_AXIS_TEST prints the gyro and encoder yaw side by side).
 *   RMAX 1.5 wheel-rad/s of A-B (0.22 rad/s, 13 deg/s of yaw) stays inside
 *       what the encoder hold can follow (split HEAD_DMAX = 1 -> 2 rad/s). */
/* WHEEL_R (0.03425 m) and TRACK_W (0.230 m) are in motor.h */
/* Turning (2026-12-24, drive.c): the heading target moves at turn_rate (yaw,
 * rad/s, left +). heading_ref and the wheel-speed split get a feed-forward so
 * the encoder hold does not lag; the gyro loop corrects psi to head_psi_ref.
 * The feed-forward uses the effective track from the roll test (encoder yaw
 * read 0.9x the gyro's: 0.9 x 230 mm). */
#define HEAD_FF_TRACK    (0.207f)    /* m */
static volatile float turn_rate = 0.0f;
static float head_psi_ref = 0.0f;
void motor_set_turn_rate(float r) { turn_rate = r; }
#define HEAD_GYRO_ENABLE 1
#define HEAD_GYRO_SIGN   (+1.0f)     /* roll test 2026-12-23: encoder yaw = +0.90 x gyro yaw */
#define HEAD_GYRO_K      (1.0f)      /* 1/s */
#define HEAD_GYRO_RMAX   (1.5f)      /* wheel rad/s of A-B */
static float head_psi = 0.0f;

void motor_heading_gyro_update(float yaw_rate)
{
    float r = turn_rate;
    head_psi     += yaw_rate * VEL_LOOP_DT;
    head_psi_ref += r * VEL_LOOP_DT;
    heading_ref  += HEAD_GYRO_SIGN * r * (HEAD_FF_TRACK / WHEEL_R) * VEL_LOOP_DT;
#if HEAD_GYRO_ENABLE
    float rate = -HEAD_GYRO_SIGN * HEAD_GYRO_K * (TRACK_W / WHEEL_R) * (head_psi - head_psi_ref);
    if (rate >  HEAD_GYRO_RMAX) rate =  HEAD_GYRO_RMAX;
    if (rate < -HEAD_GYRO_RMAX) rate = -HEAD_GYRO_RMAX;
    heading_ref += rate * VEL_LOOP_DT;
#endif
}

float motor_heading_psi(void) { return head_psi; }

/* Yaw implied by the encoders, same sign convention as the gyro once
 * HEAD_GYRO_SIGN is right. Differs from psi by wheel slip / hand twist. */
float motor_heading_enc_yaw(void)
{
    return HEAD_GYRO_SIGN * (WHEEL_R / TRACK_W) * wheel_diff();
}

/* Clear the inner-loop integrators. Call at the start of each balance attempt
 * (see observer_task.c) so wind-up from one attempt cannot carry into the next. */
void motor_vel_loop_reset(void)
{
    vel_integ   = 0.0f;
    vel_integ_B = 0.0f;
    heading_ref = 0.0f;
    head_psi    = 0.0f;
    head_psi_ref = 0.0f;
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
    float vbat = vbat_fast;
    if (vbat < BATT_VALID_MIN) vbat = BATTERY_V_NOMINAL;   /* no pack: nominal */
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

/* One wheel: back-EMF + PI + friction feed-forward, anti-windup, clamp.
 * Returns the terminal voltage to apply. */
static float wheel_speed_loop(float omega, float meas, float *integ)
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
    float err = omega - meas;

    float Vp     = KP_V * err;
    float integ_next = *integ + KI_V * err * VEL_LOOP_DT;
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
    if (Vin > VIN_MAX)       { if (err < 0.0f) *integ = integ_next; }
    else if (Vin < -VIN_MAX) { if (err > 0.0f) *integ = integ_next; }
    else                     { *integ = integ_next; }

    if (Vin >  VIN_MAX) Vin =  VIN_MAX;
    if (Vin < -VIN_MAX) Vin = -VIN_MAX;
#else
    (void)meas; (void)integ;
#endif
    return Vin;
}

/* Commanded forward wheel speed (rad/s) -> both motors, each on its own
 * encoder, with the heading-hold split (see HEAD_KP above). */
void motor_apply_speed(float omega)
{
    float d = HEAD_KP * motor_heading_error();
    if (d >  HEAD_DMAX) d =  HEAD_DMAX;
    if (d < -HEAD_DMAX) d = -HEAD_DMAX;
    /* turn feed-forward: d(A-B)/dt = -2d = SIGN * turn_rate * W_eff / r */
    d -= HEAD_GYRO_SIGN * turn_rate * HEAD_FF_TRACK / (2.0f * WHEEL_R);

    motor_A_apply_voltage(wheel_speed_loop(omega - d, observer_speed,   &vel_integ));
    motor_B_apply_voltage(wheel_speed_loop(omega + d, observer_speed_B, &vel_integ_B));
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

    GPIO_InitStructure.Pin = GPIO_PIN_4;      /* PA4 = BMS battery divider */
    HAL_GPIO_Init(GPIOA, &GPIO_InitStructure);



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
    /* Battery divider on PA4 = channel 4 (was channel 14 = PC4, unconnected) */
    sConfigADC.Channel = ADC_CHANNEL_4;
    sConfigADC.Rank = 3;
    HAL_ADC_ConfigChannel(&hadc1, &sConfigADC);
    /* TODO: Configure the ADC channel . Note: this should be sequence rank 4 */
    sConfigADC.Channel = ADC_CHANNEL_5;
    sConfigADC.Rank = 4;
    HAL_ADC_ConfigChannel(&hadc1, &sConfigADC);
    
    HAL_ADC_MspInit(&hadc1);

    motor_battery_update();   /* seed the filters with a real reading */
}

/* One battery conversion (PA4, ch 4) -> volts at the battery terminals. */
static float motor_battery_read(void)
{
    sConfigADC.Channel = ADC_CHANNEL_4;
    sConfigADC.Rank = 1;
    sConfigADC.SamplingTime = ADC_SAMPLETIME_480CYCLES;
    sConfigADC.Offset = 0;
    HAL_ADC_ConfigChannel(&hadc1, &sConfigADC);
    HAL_ADC_Start(&hadc1);
    HAL_ADC_PollForConversion(&hadc1, 255);
    uint32_t raw = HAL_ADC_GetValue(&hadc1);
    HAL_ADC_Stop(&hadc1);
    float v = (V_ADC_max * (float)raw / 4095.0f) * ((BATT_R_TOP + BATT_R_BOT) / BATT_R_BOT);
    return (v > 1.0f) ? v + BATT_V_D2 : v;   /* no diode drop if nothing is there */
}

/* Call once per 200 Hz tick (observer_timer_callback). */
void motor_battery_update(void)
{
    float v = motor_battery_read();
    if (!vbat_init) { vbat_fast = vbat_slow = v; vbat_init = 1; }
    vbat_fast += (BATT_TICK_DT / BATT_TAU_FAST) * (v - vbat_fast);
    vbat_slow += (BATT_TICK_DT / BATT_TAU_SLOW) * (v - vbat_slow);
    if (vbat_slow > BATT_VALID_MIN && vbat_slow < BATT_CUTOFF) vbat_cut = 1;
}

float motor_battery_voltage(void) { return vbat_slow; }

/* 0 = OK; 1 = too low to arm (below 3.5 V/cell); 2 = cut off (latched until
   reboot: below 3.3 V/cell sustained). A pack below BATT_VALID_MIN counts as
   absent (bench/USB power) and never blocks, so the board can still be
   debugged without a battery -- the motors cannot turn then anyway. */
int motor_battery_state(void)
{
    if (vbat_cut) return 2;
    if (vbat_slow > BATT_VALID_MIN && vbat_slow < BATT_ARM_MIN) return 1;
    return 0;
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


    /* Battery: the filtered value from motor_battery_update(). Not converted
       here, so only the 200 Hz tick touches the battery channel. */
    V_BATTERY = vbat_slow;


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