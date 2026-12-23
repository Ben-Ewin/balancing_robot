#include <stdint.h>

#ifndef MOTOR_H
#define MOTOR_H
/* Add function prototypes here */
void motor_PWM_init(void);
void motor_A_run(int speed);
void motor_B_run(int speed);
void motor_A_apply_voltage(float voltage);
void motor_B_apply_voltage(float voltage);
void motor_apply_speed(float omega);
void motor_vel_loop_reset(void);
void motor_set_heading_ref(float ref);   /* A-B wheel-angle target (rad) */
float motor_heading_error(void);          /* (phiA - phiB) - heading_ref (rad) */
void  motor_heading_gyro_update(float yaw_rate);  /* call each driven tick, rad/s */
float motor_heading_psi(void);            /* gyro yaw since arming (rad, left +) */
float motor_heading_enc_yaw(void);        /* yaw implied by the encoders (rad)   */
void  motor_set_turn_rate(float r);       /* commanded yaw rate (rad/s, left +)  */
#define WHEEL_R  (0.03425f)   /* m, wheel radius (68.5 mm diameter, measured)      */
#define TRACK_W  (0.230f)     /* m, tyre centre to tyre centre (measured)          */
void motor_encoder_init(void);
void motor_current_init(void);
void motor_poll_ADC(float *CURR_1, float *CURR_2, float *BATTERY_V, float *TORQUE);
void motor_battery_update(void);      /* once per 200 Hz tick */
float motor_battery_voltage(void);    /* filtered pack voltage (V), tau 2 s */
int motor_battery_state(void);        /* 0 ok, 1 too low to arm, 2 cut off */
void EXTI0_IRQHandler(void);
void EXTI1_IRQHandler(void);
void EXTI2_IRQHandler(void);
void EXTI3_IRQHandler(void);
int32_t motor_encoder_getValue_A(void);
int32_t motor_encoder_getValue_B(void);
void motor_encoder_reset(void);
void get_phi(float enc_count, float *phi_);
extern volatile uint32_t exti0_count;
extern volatile uint32_t exti1_count;
extern volatile uint32_t exti2_count;
extern volatile uint32_t exti3_count;

#endif