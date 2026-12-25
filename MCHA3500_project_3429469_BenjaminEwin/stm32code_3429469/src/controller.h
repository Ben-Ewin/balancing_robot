#ifndef CONTROLLER_H
#define CONTROLLER_H
#include <stdint.h>
/* Add function prototypes here */

void ctrl_init(void);

void ctrl_reset(void);

void ctrl_set_x1(float x1);

void ctrl_set_x2(float x2);

void ctrl_set_x3(float x3);

void ctrl_set_z(float z);

void ctrl_set_omega(float w);   /* measured wheel speed (rad/s) */

float getControl(void);

float getIntegrator(void);
float getTargetPhi(void);   /* moving target position (rad) */
float getBacklashPaid(void); /* backlash-inversion travel delivered (rad) */
void  ctrl_set_drive(uint8_t on, float w);  /* speed mode: target wheel speed (rad/s) */
void  ctrl_get_target(float out[5]);        /* pref, wref, z, busy_t, wc (diagnostics) */
void  ctrl_set_th_ff(float rad);            /* lean feed-forward while moving (|rad| <= 0.06) */
float ctrl_get_th_ff(void);

void ctrl_update(void);

#endif