#ifndef OBSERVER_TASK_H
#define OBSERVER_TASK_H

#include <stdint.h>

void    observer_task_init(void);
void    observer_task_deinit(void);
void    observer_task_start(void);
void    observer_task_stop(void);
uint8_t observer_task_is_running(void);

#endif