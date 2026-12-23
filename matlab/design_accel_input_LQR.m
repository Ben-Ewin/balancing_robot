%% design_accel_input_LQR.m
% Acceleration-input LQR for the balancing robot -- the controller that is
% running in the firmware (controller.c, CTRL_ACCEL_INPUT = 1) since 2026-12-22,
% when the robot first balanced (250 s, hands off).
%
% WHY THIS REPLACES THE ORIGINAL VELOCITY-INPUT DESIGN
%   The original design (run_balancingRobot_sim.m / classDiscreteLQRcontrol.m)
%   uses states x = [phi; theta; p_theta] with wheel SPEED omega as the input.
%   Written in measured signals, that law needs a POSITIVE-feedback term on the
%   measured wheel speed (K_ptheta*M21*omega ~ +3.9*omega), because
%   p_theta = M22*thetadot + M21*omega. On the hardware that term ran away within
%   tens of ms (encoder speed quantum 0.64 rad/s, wheel slip, estimator lag).
%   Making the wheel speed a STATE and its rate of change (wheel acceleration)
%   the input removes that loop: the controller integrates its own acceleration
%   command, so it never feeds back the noisy measured speed.
%
% MODEL (linearised about upright, wheels as an ideal velocity source):
%   phi_dot   = wc                      wheel angle rel. chassis (what the encoder measures)
%   wc_dot    = a                       a = commanded wheel acceleration (the input)
%   theta_ddot= lambda^2*theta - c*a    lambda = free-fall tipping rate (1/s)
%                                       c      = M21/M22 (reaction coupling)
%   z_dot     = phi                     integral of wheel angle (position hold)
%
%   lambda and c are the MEASURED values from the 2026-12-22 tests, not the
%   model values -- see "Parameter values" below.
%
% FIRMWARE IMPLEMENTATION (controller.c, every 5 ms):
%   z  += T*phi                (clamped +/-Z_MAX)
%   a   = -K*[phi; wc; theta; thetadot; z]
%   wc += a*T,  clamped +/-6 rad/s      (U_MAX)
%   u   = wc   -> motor_apply_speed() -> inner wheel-speed PI loop (motor.c)
%
% NOTE: MATLAB was not available on the bring-up machine. The gains below were
% computed with an equivalent numpy CARE solver (Hamiltonian eigenvectors) and
% this script was written to reproduce them; it has not itself been run.
% Expected output for lambda = 6.5, c = 0.18:
%   K = [-2.724801  -3.212271  -674.112661  -103.600294  -1.000000]
%   closed-loop poles ~ -6.52+/-0.43j, -0.70+/-0.71j, -1.00

clear; clc;

%% Parameter values
% Model values (run_balancingRobot_sim.m)
mc = 1.0076; Jc = 0.021733; mw = 0.078; Jw = 0; l = 0.1089; g = 9.8;
% !! Wheel radius (2026-12-23) !!  The submitted model used r = 0.0685 m, but
% 68.5 mm is the wheel DIAMETER (measured on the robot). r is half that.
r_sub = 0.0685;     % as submitted (wrong: the diameter)
r     = 0.03425;    % m, measured

% !! Jc double count !!  SysID_chassis.m fits the swing test with
%    theta_ddot = -(m*g*L*sin(theta) + c*theta_dot)/Jc
% i.e. Jc is the inertia about the PIVOT (wheel axle) and already contains
% mc*l^2.  M22 below adds mc*l^2 again.  Corrected centre-of-mass inertia:
Jc_cm = Jc - mc*l^2;                                    % ~0.00978 kg m^2

% As submitted: Jc double-counted and r = diameter
M22_model = Jw + Jc    + r_sub^2*(mc+mw) + mc*l^2 + 2*mc*r_sub*l;   % 0.0538
M21_model = Jw + r_sub^2*(mc+mw) + mc*r_sub*l;                       % 0.01261
% Both fixed: centre-of-mass Jc and the true radius
M22_corr  = Jw + Jc_cm + r^2*(mc+mw) + mc*l^2 + 2*mc*r*l;           % 0.0305
M21_corr  = Jw + r^2*(mc+mw) + mc*r*l;                               % 0.00503
lambda_model = sqrt(g*mc*l/M22_model);                               % 4.47 /s
lambda_corr  = sqrt(g*mc*l/M22_corr);                                % 5.94 /s
fprintf('As submitted: M22=%.4f  lambda=%.2f /s  c=M21/M22=%.3f\n', M22_model, lambda_model, M21_model/M22_model);
fprintf('Corrected:    M22=%.4f  lambda=%.2f /s  c=M21/M22=%.3f\n', M22_corr,  lambda_corr,  M21_corr/M22_corr);

% Measured on the robot (2026-12-22):
%   lambda: free-fall with wheels locked (DIAG_TEST 2 reaction test, after the
%           buzz) gave exponential growth rates 5.7 - 7.3 /s.
%   c:      ratio of tilt acceleration to wheel acceleration in hands-off
%           segments of balance traces: 0.15 - 0.23, best fit ~0.18.
% With both fixes the model is close: lambda 5.94 vs 6.5 measured (CoM height /
% mass may have changed since the swing test), c 0.165 vs 0.18. As submitted it
% gave 4.47 and 0.234 (0.301 with only the Jc fix). The design keeps the
% MEASURED values, so these fixes do not change K.
lambda = 6.5;
c      = 0.18;

%% Design
A = [0 1 0        0 0;     % phi
     0 0 0        0 0;     % wc
     0 0 0        1 0;     % theta
     0 0 lambda^2 0 0;     % thetadot
     1 0 0        0 0];    % z = int(phi)
B = [0; 1; 0; -c; 0];

Q = diag([1 1 1e3 1 1]);   % weight on theta dominates
R = 1;

K = lqr(A, B, Q, R);       % continuous-time (sample-rate independent)
fprintf('\nK = [phi wc theta thetadot z] =\n'); disp(K);
fprintf('Firmware: KA_PHI KA_W KA_TH KA_THD KA_Z (controller.c)\n');
disp('Closed-loop poles (continuous):'); disp(eig(A - B*K));

%% Discrete check at the 200 Hz firmware rate
T  = 0.005;
sysd = c2d(ss(A, B, eye(5), 0), T, 'zoh');
pz = eig(sysd.A - sysd.B*K);
fprintf('Max |z| at T=%.3f s: %.4f (must be < 1)\n', T, max(abs(pz)));

%% Robustness: fixed K against the plant's uncertain lambda and c
% v1 gains (designed for lambda=6, c=0.42) oscillated on the robot with a ~1 s
% growing mode because the true c is smaller. This grid shows how much margin
% the v2 gains have.
lam_grid = 4.5:0.5:8.5;
c_grid   = 0.10:0.04:0.42;
maxRe = zeros(numel(c_grid), numel(lam_grid));
for i = 1:numel(c_grid)
    for j = 1:numel(lam_grid)
        Ap = A; Ap(4,3) = lam_grid(j)^2;
        Bp = B; Bp(4)   = -c_grid(i);
        maxRe(i,j) = max(real(eig(Ap - Bp*K)));
    end
end
figure; imagesc(lam_grid, c_grid, maxRe); axis xy; colorbar;
xlabel('\lambda (1/s)'); ylabel('c = M_{21}/M_{22}');
title('max Re(closed-loop pole), K fixed (positive = unstable)');
hold on; plot(lambda, c, 'w+', 'MarkerSize', 12, 'LineWidth', 2);

%% Previous (v1) gains for reference -- designed with lambda = 6, c = 0.422
K_v1 = [-2.768166 -3.331373 -256.117989 -42.371513 -1];
Ap = A; Bp = B;   % true plant ~ (6.5, 0.18)
fprintf('\nv1 gains on the measured plant: max Re = %.3f\n', max(real(eig(Ap - Bp*K_v1))));
