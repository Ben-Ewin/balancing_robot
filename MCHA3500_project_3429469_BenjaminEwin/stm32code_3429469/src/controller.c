#include <stddef.h>
#include "controller.h"

/* ============================================================================
 * Discrete LQR-with-integrator balance controller
 * ----------------------------------------------------------------------------
 * Design source: MATLAB run_balancingRobot_sim.m / classDiscreteLQRcontrol
 *   Model : velocity-input wheeled inverted pendulum,
 *           state x = [phi; theta; p_theta], input omega (wheel speed cmd)
 *   Cost  : Q = diag([1, 1e4, 1, 1])  (last entry = integrator), R = 1
 *   Gain  : continuous LQR on the reference-integrator augmented system,
 *           K = [k_phi, k_theta, k_ptheta, k_z]
 *             = [-2.59080032, -124.13947918, -305.79276152, -1.00000000]
 *   Closed-loop poles: -24.28, -0.91, -0.66 +/- 0.69j  (all stable)
 *
 * The observer estimates theta_dot (rad/s), NOT the momentum p_theta. In the
 * velocity-input model (classBalancingRobotFlow, linearised at theta = 0)
 *     p_theta = M22 * theta_dot + M21 * omega
 *     M22 = Jw + Jc + r^2(mc+mw) + mc*l^2 + 2*mc*r*l = 0.0538089  (= D0)
 *     M21 = Jw + r^2(mc+mw) + mc*r*l                = 0.0126102
 * where omega = dphi is the wheel speed relative to the chassis, i.e. exactly
 * what encoder A measures. The M21*omega part is NOT negligible: k_ptheta*M21
 * = -3.86 per rad/s. Dropping it (p_theta = D0*theta_dot only, as an earlier
 * version did) leaves the linear closed loop UNSTABLE (pole ~ +0.63 s^-1);
 * with it, using the measured wheel speed, the design poles are recovered.
 *
 * Control law (regulation about the upright, reference = 0):
 *     p_theta = D0*theta_dot + M21*omega_meas
 *     u = -( k_phi*phi + k_theta*theta + k_ptheta*p_theta + k_z*z )
 *     z += T * phi                     (integral of wheel angle, T = 1/200 s)
 *
 * u is a commanded wheel angular velocity (rad/s), handed to motor_apply_speed().
 *
 * State inputs (set each loop from the observer, see observer_task.c):
 *     x1 = phi        wheel angle          (rad)
 *     x2 = theta      body tilt            (rad)
 *     x3 = theta_dot  body tilt rate       (rad/s)
 *     omega          measured wheel speed  (rad/s, encoder A, ctrl_set_omega)
 * ==========================================================================*/

/* LQR gains in the MATLAB sign convention (control law is u = -K*[x; z]). */
#define K_PHI       (-2.59080032f)    /* gain on phi       (wheel angle, rad)  */
#define K_THETA     (-124.13947918f)  /* gain on theta     (body tilt, rad)    */
#define K_PTHETA    (-305.79276152f)  /* gain on p_theta   (tilt momentum)     */
#define K_Z         (-1.0f)           /* gain on z         (integral of phi)   */

#define D0          (0.053808933276f) /* M22: p_theta coefficient on theta_dot */
#define M21         (0.01261024994f)  /* p_theta coefficient on omega (wheel)  */

#define CTRL_T      (0.005f)          /* control period, 200 Hz (matches design) */

/* Overall drive-direction switch. If the bench test (wheels off the ground)
 * shows the wheels spinning the WRONG way for a given tilt, flip this to -1.0f
 * -- that is the only change needed to correct the hardware sign convention. */
#define U_SIGN      (+1.0f)

/* Bring-up mode. 0 = angle-only: use only theta and theta_dot (ignore the
 * wheel-angle phi and the integrator). Off the ground the wheels spin freely so
 * phi and the integrator wind up and saturate u regardless of tilt; angle-only
 * removes that, giving a testable, safer first balance loop. Set to 1 to enable
 * the full state feedback + integral position-hold once it balances on the ground. */
#define CTRL_USE_POSITION  1

/* Acceleration-input LQR (2026-12-22). 1 = use it (overrides CTRL_USE_POSITION);
 * 0 = the velocity-input law above.
 *
 * Why: the velocity-input law needs the M21*omega term (p_theta), a +3.86
 * positive feedback on measured wheel speed that is only cancelled by the
 * body's instantaneous reaction. On the robot (carpet slip, estimator lag) the
 * cancellation failed: the command ran to the speed limit in 15 ms from rest.
 * Here the controller commands wheel ACCELERATION a and integrates it into the
 * wheel-speed command wc (tracked by the inner PI loop in motor.c):
 *     a  = -( KA_PHI*phi + KA_W*wc + KA_TH*theta + KA_THD*theta_dot + KA_Z*z )
 *     wc += a*T  (clamped to +/-U_MAX),   z += T*phi,   u = wc
 * Every state is measured or known exactly (wc is our own command), and wc
 * is smooth (no step commands -> no wheel slip).
 *
 * Design model: theta_dd = lambda^2*theta - c*a, phi_d = wc, with the tipping
 * rate lambda = 6.0 1/s (wheels-locked free fall measured 5.7-7.3; the MATLAB
 * M22 double-counts mc*l^2 -- SysID_chassis fits Jc about the pivot) and
 * c = M21/M22 = M21*lambda^2/G = 0.422. Continuous LQR, Q = diag(1,1,1e3,1,1),
 * R = 1. Poles -6.11+/-1.09j, -0.97, -0.69+/-0.71j. Stable in the linear model
 * for true lambda 4.5..10 with a 30 ms wheel-speed lag; discrete 200 Hz sim
 * with a one-tick delay recovers from 0.1 rad using |wc| <= 3.5 rad/s. */
#define CTRL_ACCEL_INPUT   1
/* v2 gains (2026-12-22): redesigned for the MEASURED coupling. Balance tests
 * with the v1 gains (designed for c = 0.42, lambda = 6:
 * K = [-2.768166, -3.331373, -256.117989, -42.371513, -1]) showed growing
 * ~1 s swings; the hands-off parts of those logs give c = M21/M22 ~ 0.15-0.23
 * (half the model value), for which v1 is unstable in the model. v2 is designed
 * at lambda = 6.5, c = 0.18 (same Q, R). Poles -6.52+/-0.43j, -0.70+/-0.71j,
 * -1.0. Stable in the model (30 ms wheel lag) for c 0.12-0.30 x lambda 5-7.5.
 * Needs the full 6 rad/s to recover from 0.1 rad: keep starts within 0.05. */
#define KA_PHI   (-2.724801f)
#define KA_W     (-3.212271f)
#define KA_TH    (-674.112661f)
#define KA_THD   (-103.600294f)
#define KA_Z     (-1.000000f)

/* Angle-only bench-tuning gains (used when CTRL_USE_POSITION == 0).
 *
 * These are scaled WAY down from the raw LQR values (theta -124.14,
 * theta_dot -16.45). The LQR assumes an ideal velocity source that can reach
 * tens of rad/s; this geared motor tops out at ~6.6 rad/s (measured, 12 V with
 * K_w = 1.38 + friction). With KT_THETA = -124 the command hits that ceiling at
 * only ~0.05 rad (~3 deg) of tilt, so beyond that the drive is effectively
 * bang-bang with NO proportional band -- hence the buzzing/limit-cycle.
 * NOTE: these angle-only gains predate the inner velocity-PI loop (motor.c);
 * with that loop closed the commanded omega is actually tracked, so prefer
 * retuning from the as-designed LQR gains rather than this scaled-down set.
 *
 * KT_THETA = -15 puts the ~6.6 rad/s ceiling at theta ~= 0.44 rad (~25 deg), so
 * the whole recoverable tilt range maps to a genuine proportional drive band.
 * KT_THETADOT gives rate damping. These are the knobs to turn while tuning on
 * the ground. */
#define KT_THETA      (-30.0f)  /* proportional on tilt. Bumped 15->30 for more
                                   restoring authority; inner loop delivers cmd omega
                                   so full ~6.6 rad/s now reached at ~0.22 rad (~13 deg),
                                   still a real proportional band. */
#define KT_THETADOT   (-12.0f)  /* damping on tilt rate. Bumped 7->12 to kill the
                                   backward run-off seen hands-off. */

#define Z_MAX       (20.0f)  /* integrator anti-windup clamp on z (rad.s)      */
#define U_MAX       (6.0f)   /* wheel-speed command saturation (rad/s). Was 50;
                                motor tops out ~6.6 rad/s at 12 V, so commands
                                beyond ~6 are unreachable and only wind things up. */
#define FALL_LIMIT  (0.6f)   /* |theta| past this (rad ~34 deg): robot fell -> stop */

/* Estimated states, refreshed every loop from the observer. */
static float ctrl_x1 = 0.0f;  /* phi       */
static float ctrl_x2 = 0.0f;  /* theta     */
static float ctrl_x3 = 0.0f;  /* theta_dot */
static float ctrl_z  = 0.0f;  /* z : integral of phi */
static float ctrl_w  = 0.0f;  /* omega : measured wheel speed (rad/s) */
static float ctrl_wc = 0.0f;  /* accel-input mode: integrated wheel-speed command */

static float u_output = 0.0f; /* control output (wheel-speed command, rad/s) */

void ctrl_init(void)
{
    ctrl_x1  = 0.0f;
    ctrl_x2  = 0.0f;
    ctrl_x3  = 0.0f;
    ctrl_z   = 0.0f;
    ctrl_w   = 0.0f;
    ctrl_wc  = 0.0f;
    u_output = 0.0f;
}

/* Clear all controller memory (integrator, speed command, output): call at the
   start of every attempt and whenever the drive is off. */
void ctrl_reset(void)
{
    ctrl_z   = 0.0f;
    ctrl_wc  = 0.0f;
    u_output = 0.0f;
}

void ctrl_set_x1(float x1) { ctrl_x1 = x1; }  /* phi       */
void ctrl_set_x2(float x2) { ctrl_x2 = x2; }  /* theta     */
void ctrl_set_x3(float x3) { ctrl_x3 = x3; }  /* theta_dot */
void ctrl_set_z(float z)   { ctrl_z  = z;  }
void ctrl_set_omega(float w) { ctrl_w = w; }  /* measured wheel speed */

float getControl(void)    { return u_output; }
float getIntegrator(void) { return ctrl_z; }

void ctrl_update(void)
{
    /* Safety: if the robot has tipped past the recoverable range, cut the
     * drive and dump the integrator so it cannot wind up while fallen. */
    if (ctrl_x2 > FALL_LIMIT || ctrl_x2 < -FALL_LIMIT)
    {
        ctrl_z   = 0.0f;
        ctrl_wc  = 0.0f;
        u_output = 0.0f;
        return;
    }

#if CTRL_ACCEL_INPUT
    ctrl_z += CTRL_T * ctrl_x1;                 /* integrate wheel angle */
    if (ctrl_z >  Z_MAX) ctrl_z =  Z_MAX;
    if (ctrl_z < -Z_MAX) ctrl_z = -Z_MAX;
    float a = -( KA_PHI * ctrl_x1
               + KA_W   * ctrl_wc
               + KA_TH  * ctrl_x2
               + KA_THD * ctrl_x3
               + KA_Z   * ctrl_z );
    ctrl_wc += a * CTRL_T;                      /* integrate accel -> speed cmd */
    if (ctrl_wc >  U_MAX) ctrl_wc =  U_MAX;     /* clamp = anti-windup on wc   */
    if (ctrl_wc < -U_MAX) ctrl_wc = -U_MAX;
    float u = ctrl_wc;                          /* U_SIGN + clamp applied below */
#elif CTRL_USE_POSITION
    /* Full-state feedback + integral action: u = -K*[phi; theta; p_theta; z] */
    ctrl_z += CTRL_T * ctrl_x1;                 /* integrate wheel angle */
    if (ctrl_z >  Z_MAX) ctrl_z =  Z_MAX;
    if (ctrl_z < -Z_MAX) ctrl_z = -Z_MAX;
    float p_theta = D0 * ctrl_x3 + M21 * ctrl_w; /* tilt momentum, see header */
    float u = -( K_PHI    * ctrl_x1
               + K_THETA  * ctrl_x2
               + K_PTHETA * p_theta
               + K_Z      * ctrl_z );
#else
    /* Bring-up: angle-only stabilization (no phi, no integrator), tunable gains. */
    ctrl_z = 0.0f;
    float u = -( KT_THETA    * ctrl_x2
               + KT_THETADOT * ctrl_x3 );
#endif

    u *= U_SIGN;

    /* Saturate the wheel-speed command. */
    if (u >  U_MAX) u =  U_MAX;
    if (u < -U_MAX) u = -U_MAX;

    u_output = u;
}
