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
void get_xhat_vel(float* xhat_);
void update_SSKF(float yi[2]);
extern volatile float observer_speed;
extern volatile float xhat[3];
extern volatile float phi;
extern volatile float theta;
extern volatile float theta_dot;

#endif