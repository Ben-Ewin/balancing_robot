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
void motor_encoder_init(void);
void motor_current_init(void);
void motor_poll_ADC(float *CURR_1, float *CURR_2, float *BATTERY_V, float *TORQUE);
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