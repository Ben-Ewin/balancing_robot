#include <stddef.h>
#include <math.h>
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

#define Z_MAX       (40.0f)  /* integrator anti-windup clamp on z (rad.s). 20 -> 40
                                (2026-12-23): 20 only cancels ~0.03 rad of lean and
                                the battery shifts that much between runs. Safe now
                                that the moving target pauses z while busy. */
#define U_MAX       (9.0f)   /* wheel-speed command saturation (rad/s). Was 50, then 6
                                (when the battery mis-read made the motor top out
                                ~6.6 rad/s). With real volts it reaches 12 rad/s
                                unloaded; 9 needs ~9.5 V and leaves PI headroom. The
                                model: 6 survives tilt-rate kicks <=0.75 rad/s, 9 ~1.2. */
#define FALL_LIMIT  (0.6f)   /* |theta| past this (rad ~34 deg): robot fell -> stop */

/* Moving target (2026-12-23, accel-input mode). The position terms track a
 * target (phi_ref, w_ref) instead of the fixed point phi = 0:
 *   - the target slides with the robot so |phi - phi_ref| <= MT_E_MAX, so the
 *     position terms can never demand a large return speed (run 4-4 fell
 *     driving back from 53 cm at the -9 rad/s limit);
 *   - while the robot is busy recovering (|theta_dot| > MT_THD_BUSY or
 *     |wc - w_ref| > MT_W_BUSY, held MT_HOLD s) the target is brought to rest;
 *   - otherwise it moves to ctrl_goal (0 = where the attempt started) with a
 *     trapezoidal profile, |w_ref| <= MT_V_REF and |a_ref| <= MT_A_REF;
 *   - z integrates phi - phi_ref only when not busy (sliding included, since drive test 5-3);
 *   - the law tracks the target with feed-forward:
 *       a = a_ref - K (x - x_ref),  x_ref = [phi_ref, w_ref, c*a_ref/lam^2, 0]
 * Driving later = moving ctrl_goal (or setting w_ref directly). Sim:
 * analysis/moving_target_sim.py (same push capacity as fixed, survives the
 * run-back, 50 cm moves with <= 4 cm overshoot, normal sway unchanged). */
#define MT_E_MAX     (2.0f)    /* rad (~14 cm at the tyre)                     */
#define MT_V_REF     (1.5f)    /* rad/s (~10 cm/s) target speed limit          */
#define MT_A_REF     (1.5f)    /* rad/s^2 target accel limit                   */
#define MT_THD_BUSY  (0.5f)    /* rad/s; calm balancing peaks ~0.25            */
#define MT_W_BUSY    (4.0f)    /* rad/s; calm balancing peaks ~2.2             */
#define MT_HOLD      (0.5f)    /* s the busy flag is held after the last trip  */
#define MT_C_LAM2    (0.18f / (6.5f * 6.5f))   /* c / lambda^2 (design model)  */

/* --- Backlash inversion (2026-12-23) ---------------------------------------
 * The gearbox has free play between the motor (where the encoder is) and the
 * wheel: ~3 mm at the tread, b ~ 0.019 rad half-width, and probably more under
 * load. On each reversal of wc the motor crosses that dead zone before the
 * wheel pushes again, which feeds the 0.65 s sway. So on each change of side
 * of wc (hysteresis +/-BL_HYS) the motor is owed an extra 2*BL_B of travel in
 * the new direction (BL_B on the first engagement), paid at up to BL_RATE
 * rad/s on top of wc. That travel shows up on the encoder although the wheel
 * does not move, so the controller sees phi - bl_paid (an estimate of the
 * wheel angle). Sim (analysis/backlash_comp_sim.py): helps whenever
 * BL_B <= the true b; overestimating makes the sway 2-3x worse. Start low.
 * BL_B = 0 disables it.
 * RESULT (run 4-9, 2026-12-23, logs/2026-12-23_2355_..._backlash015_41s.txt):
 * BL_B 0.015 DOUBLED the sway (theta p-p 0.057 vs 0.025-0.028, theta_dot std
 * 0.23 vs 0.10, wc reversals 6.5/s vs 2.5-2.8). Each kick jolts the body,
 * which reverses wc again: the overcompensation signature. So the effective
 * dead zone at a reversal is < ~0.01 rad, too small to cause the sway.
 * Disabled; kept for reference. */
#define BL_B         (0.0f)     /* rad, compensated half-width; 0 = off (see above) */
#define BL_RATE      (3.0f)     /* rad/s, max extra speed while crossing the gap */
#define BL_HYS       (0.05f)    /* rad/s, wc must pass +/-this to change side    */
/* --- Drive speed mode (2026-12-24, drive.c) ---
 * While on, the target's desired speed is the commanded wheel speed (clamped to
 * MT_V_DRIVE) instead of the trapezoid to ctrl_goal. When it turns off, ctrl_goal
 * is set to where the target can stop at MT_A_REF, so it does not snap back. */
#define MT_V_DRIVE   (3.0f)     /* rad/s, safety clamp (drive.c limits to 0.10 m/s) */
/* --- Lean feed-forward while moving (2026-12-25, drive tests 5-5 to 5-9) ---
 * Driving either way, the robot held 1-1.5 deg of extra lean (accelerometer
 * agrees) while barely moving, and rocked in place backwards. Steady motion on
 * flat ground needs no extra lean unless an outside force resists it, so there
 * is a resistance at the ground (rolling resistance or tyre scrub) in both
 * directions. The drive command alone can ask for ~0.85 deg (K_PHI*MT_E_MAX
 * 5.45 + K_W*1.46 4.7 = 10 rad/s^2, / K_TH 674), so the robot pinned 2 rad
 * behind the target and z had to wind up over seconds. So the lean reference
 * gets ctrl_th_ff in the direction the target moves, ramped in over
 * |w_ref| < FF_W_FULL. What z still adds during a drive is the resistance
 * this misses. Set at run time with `leanff <deg>` (0 = off).
 * RESULT: with a loose wheel screw (found 2026-12-25) 1.2-1.8 deg only partly
 * helped; with it tightened, 0.8 deg made 1.5 s forward stick presses work
 * (6 of 7.5 cm, was 1.6) and halved the spin-induced shift; backward is still
 * weaker (2.5-3 of 7.5 cm). Joystick tests, logs/2026-12-25_standz_repeat. */
#define TH_FF_DEFAULT (0.8f * 0.01745329f)   /* rad (0.8 deg)              */
#define FF_W_FULL     (0.5f)                  /* rad/s of w_ref for full ff */
static volatile float ctrl_th_ff = TH_FF_DEFAULT;
static volatile uint8_t ctrl_drive_on = 0;
static volatile float   ctrl_drive_w  = 0.0f;
static uint8_t ctrl_drive_was_on = 0;
static int   bl_side  = 0;      /* -1 / 0 (not yet engaged) / +1                 */
static float bl_owed  = 0.0f;   /* rad of extra motor travel still to deliver    */
static float bl_paid  = 0.0f;   /* rad delivered since reset (phi correction)    */

/* Estimated states, refreshed every loop from the observer. */
static float ctrl_x1 = 0.0f;  /* phi       */
static float ctrl_x2 = 0.0f;  /* theta     */
static float ctrl_x3 = 0.0f;  /* theta_dot */
static float ctrl_z  = 0.0f;  /* z : integral of phi */
static float ctrl_w  = 0.0f;  /* omega : measured wheel speed (rad/s) */
static float ctrl_wc = 0.0f;  /* accel-input mode: integrated wheel-speed command */
static float ctrl_pref = 0.0f;  /* moving target: position (rad)                 */
static float ctrl_wref = 0.0f;  /* moving target: speed (rad/s)                  */
static float ctrl_goal = 0.0f;  /* where the target heads (0 = attempt start)    */
static float ctrl_busy_t = 0.0f;  /* s left on the busy hold                       */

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
    ctrl_pref = 0.0f;
    ctrl_wref = 0.0f;
    ctrl_goal = 0.0f;
    ctrl_busy_t = 0.0f;
    bl_side = 0;
    bl_owed = 0.0f;
    bl_paid = 0.0f;
    ctrl_drive_was_on = 0;
}

float getTargetPhi(void) { return ctrl_pref; }
float getBacklashPaid(void) { return bl_paid; }
void  ctrl_set_th_ff(float rad) { if (isfinite(rad) && fabsf(rad) <= 0.06f) ctrl_th_ff = rad; }
float ctrl_get_th_ff(void) { return ctrl_th_ff; }
void  ctrl_set_drive(uint8_t on, float w) { ctrl_drive_w = w; ctrl_drive_on = on; }
void  ctrl_get_target(float out[5])
{
    out[0] = ctrl_pref; out[1] = ctrl_wref; out[2] = ctrl_z;
    out[3] = ctrl_busy_t; out[4] = ctrl_wc;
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
        ctrl_reset();
        return;
    }

#if CTRL_ACCEL_INPUT
    /* --- moving target (see MT_* above) --- */
    int busy_now = (fabsf(ctrl_x3) > MT_THD_BUSY) || (fabsf(ctrl_wc - ctrl_wref) > MT_W_BUSY);
    if (busy_now)                 ctrl_busy_t = MT_HOLD;
    else if (ctrl_busy_t > 0.0f)  ctrl_busy_t -= CTRL_T;
    int busy = ctrl_busy_t > 0.0f;

    uint8_t drive_on = ctrl_drive_on;
    if (ctrl_drive_was_on && !drive_on)         /* drive ended: stop where we can */
        ctrl_goal = ctrl_pref + ctrl_wref * fabsf(ctrl_wref) / (2.0f * MT_A_REF);
    ctrl_drive_was_on = drive_on;

    float v_des = 0.0f;
    if (!busy && drive_on)
    {
        v_des = ctrl_drive_w;
        if (v_des >  MT_V_DRIVE) v_des =  MT_V_DRIVE;
        if (v_des < -MT_V_DRIVE) v_des = -MT_V_DRIVE;
    }
    else if (!busy)
    {
        float d = ctrl_goal - ctrl_pref;
        float v_stop = sqrtf(2.0f * MT_A_REF * fabsf(d));   /* can still stop at the goal */
        v_des = (v_stop < MT_V_REF) ? v_stop : MT_V_REF;
        if (d < 0.0f) v_des = -v_des;
    }
    float a_ref = (v_des - ctrl_wref) / CTRL_T;
    if (a_ref >  MT_A_REF) a_ref =  MT_A_REF;
    if (a_ref < -MT_A_REF) a_ref = -MT_A_REF;
    ctrl_wref += a_ref * CTRL_T;
    ctrl_pref += ctrl_wref * CTRL_T;

    float phi_w = ctrl_x1 - bl_paid;            /* wheel angle (backlash travel removed) */
    float e = phi_w - ctrl_pref;
    int sliding = 0;
    if (e > MT_E_MAX)       { ctrl_pref = phi_w - MT_E_MAX; sliding = 1; }
    else if (e < -MT_E_MAX) { ctrl_pref = phi_w + MT_E_MAX; sliding = 1; }
    e = phi_w - ctrl_pref;

    /* z integrates while sliding too (drive test 2, 2026-12-24): a lean offset
     * of ~0.03 rad (x K_TH 674 = 20 rad/s^2) beats the position authority
     * K_PHI*MT_E_MAX = 5.4, so the robot sat 2 rad ahead of a sliding target
     * with z frozen and could not drive backwards.  A push still freezes z
     * through the busy hold. */
    if (!busy)
    {
        ctrl_z += CTRL_T * e;                   /* integrate the position error */
        if (ctrl_z >  Z_MAX) ctrl_z =  Z_MAX;
        if (ctrl_z < -Z_MAX) ctrl_z = -Z_MAX;
    }
    float ff = ctrl_wref / FF_W_FULL;           /* lean feed-forward, see TH_FF */
    if (ff >  1.0f) ff =  1.0f;
    if (ff < -1.0f) ff = -1.0f;
    float th_ref = MT_C_LAM2 * a_ref            /* lean needed for a_ref */
                 + ctrl_th_ff * ff;             /* + lean to beat the resistance */
    float a = a_ref
            - ( KA_PHI * e
              + KA_W   * (ctrl_wc - ctrl_wref)
              + KA_TH  * (ctrl_x2 - th_ref)
              + KA_THD * ctrl_x3
              + KA_Z   * ctrl_z );
    ctrl_wc += a * CTRL_T;                      /* integrate accel -> speed cmd */
    if (ctrl_wc >  U_MAX) ctrl_wc =  U_MAX;     /* clamp = anti-windup on wc   */
    if (ctrl_wc < -U_MAX) ctrl_wc = -U_MAX;
    float u = ctrl_wc;                          /* U_SIGN + clamp applied below */

    /* --- backlash inversion (see BL_* above) --- */
    if (BL_B > 0.0f)
    {
        int side = bl_side;
        if (ctrl_wc >  BL_HYS) side =  1;
        if (ctrl_wc < -BL_HYS) side = -1;
        if (side != bl_side)
        {
            bl_owed += (float)side * ((bl_side == 0) ? BL_B : 2.0f * BL_B);
            bl_side = side;
        }
        float extra = bl_owed / CTRL_T;
        if (extra >  BL_RATE) extra =  BL_RATE;
        if (extra < -BL_RATE) extra = -BL_RATE;
        bl_owed -= extra * CTRL_T;
        bl_paid += extra * CTRL_T;
        u += extra;
    }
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
