#include <stdint.h>

#ifndef OBSERVER_H
#define OBSERVER_H
/* Add function prototypes here */
// void    observer_task_init(void);
// void    observer_task_deinit(void);
// void    observer_task_start(void);
// void    observer_task_stop(void);
// uint8_t observer_task_is_running(void);
void update_speed(void);
void observer_speed_reset(void);
void get_xhat_vel(float* xhat_);
void update_SSKF(float yi[2]);
void gyro_bias_update(float gyro, float yaw, uint8_t allow);
extern volatile float theta_dot_kf;
extern volatile float theta_kf;
extern volatile float gyro_bias;
extern volatile float yaw_bias;    /* yaw (gyro X) bias, same still windows */
extern volatile uint8_t gyro_bias_valid;
extern volatile float observer_speed;
extern volatile float observer_speed_B;
extern volatile float xhat[3];
extern volatile float phi;
extern volatile float theta;
extern volatile float theta_dot;

#endif