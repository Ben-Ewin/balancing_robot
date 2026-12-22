#include <stddef.h>
#include "stm32f4xx_hal.h"
#include "controller.h"

/* PID Controller Configuration */
#define PID_KP 10.0f          /* Proportional gain - adjust for responsiveness */
#define PID_KI 5.0f           /* Integral gain - adjust for steady-state error */
#define PID_KD 2.5f           /* Derivative gain - adjust for damping */

#define PID_SAMPLE_TIME 0.01f /* Sample time in seconds (10ms typical) */

/* Anti-windup limits */
#define PID_INTEGRAL_MAX 50.0f
#define PID_INTEGRAL_MIN -50.0f

/* Output saturation limits for velocity reference */
#define PID_OUTPUT_MAX 100.0f
#define PID_OUTPUT_MIN -100.0f

/* Deadband to prevent integral windup near setpoint */
#define PID_ERROR_DEADBAND 0.5f

/* State variables */
static float ctrl_x1 = 0.0f;  /* Tilt angle (error signal) */
static float ctrl_x2 = 0.0f;  /* State variable 2 */
static float ctrl_x3 = 0.0f;  /* Angular velocity (can be used for D term) */
static float ctrl_z = 0.0f;   /* Integrator state */

/* PID internal variables */
static float pid_integral = 0.0f;      /* Accumulated integral term */
static float pid_prev_error = 0.0f;    /* Previous error for derivative */
static float pid_output = 0.0f;        /* Control output (velocity reference) */

/* PID gain variables (can be modified at runtime if needed) */
static float pid_kp = PID_KP;
static float pid_ki = PID_KI;
static float pid_kd = PID_KD;

/* Control functions */
void ctrl_init(void)
{
    /* Initialize state variables */
    ctrl_x1 = 0.0f;
    ctrl_x2 = 0.0f;
    ctrl_x3 = 0.0f;
    ctrl_z = 0.0f;
    
    /* Initialize PID variables */
    pid_integral = 0.0f;
    pid_prev_error = 0.0f;
    pid_output = 0.0f;
    
    /* Initialize PID gains */
    pid_kp = PID_KP;
    pid_ki = PID_KI;
    pid_kd = PID_KD;

}

/* Update state vector elements */
void ctrl_set_x1(float x1)
{
    ctrl_x1 = x1;  /* Tilt angle */
}

void ctrl_set_x2(float x2)
{
    ctrl_x2 = x2;
}

void ctrl_set_x3(float x3)
{
    ctrl_x3 = x3;  /* Angular velocity */
}

void ctrl_set_z(float z)
{
    ctrl_z = z;  /* Integrator state */
}

/* Get the current control output (velocity reference) */
float getControl(void)
{
    return pid_output;
}

float getIntegrator(void)
{
    return pid_integral;
}

/* Update control output using PID algorithm */
void ctrl_update(void)
{
    float error;
    float p_term, i_term, d_term;
    float derivative;
    
    /* Compute error (assuming x1 is tilt angle from vertical) */
    /* Setpoint is 0 (vertical position) */
    error = 0.0f - ctrl_x1;
    
    /* Proportional term */
    p_term = pid_kp * error;
    
    /* Integral term with deadband and anti-windup */
    if (error > PID_ERROR_DEADBAND || error < -PID_ERROR_DEADBAND) {
        /* Only accumulate integral outside deadband */
        pid_integral += error * PID_SAMPLE_TIME;
        
        /* Apply anti-windup saturation */
        if (pid_integral > PID_INTEGRAL_MAX) {
            pid_integral = PID_INTEGRAL_MAX;
        } else if (pid_integral < PID_INTEGRAL_MIN) {
            pid_integral = PID_INTEGRAL_MIN;
        }
    }
    i_term = pid_ki * pid_integral;
    
    /* Derivative term */
    /* Option 1: Use derivative of error */
    derivative = (error - pid_prev_error) / PID_SAMPLE_TIME;
    
    /* Option 2: Use angular velocity directly (better noise immunity) */
    /* Uncomment the line below if x3 represents angular velocity */
    /* derivative = -ctrl_x3;  // Negative because increasing velocity opposes error */
    
    d_term = pid_kd * derivative;
    
    /* Compute total PID output (velocity reference) */
    pid_output = p_term + i_term + d_term;
    
    /* Apply output saturation */
    if (pid_output > PID_OUTPUT_MAX) {
        pid_output = PID_OUTPUT_MAX;
    } else if (pid_output < PID_OUTPUT_MIN) {
        pid_output = PID_OUTPUT_MIN;
    }
    
    /* Update previous error for next iteration */
    pid_prev_error = error;
    
    /* Update integrator state variable (for compatibility) */
    ctrl_z = pid_integral;
}

/* Optional: Functions to modify PID gains at runtime */
void ctrl_set_gains(float kp, float ki, float kd)
{
    pid_kp = kp;
    pid_ki = ki;
    pid_kd = kd;
}

void ctrl_reset_integral(void)
{
    pid_integral = 0.0f;
}