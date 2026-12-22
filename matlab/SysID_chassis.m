%% sysID_chassisPendulum.m  — fixed & physically constrained
clear; clc; close all;

%% --- Load data ---
load('chassisSwingData.mat');   % Contains chassis.time and chassis.angle
time  = chassis.time(:);
theta = chassis.angle(:);
time_all  = chassis.time(:);
theta_all = chassis.angle(:);

%% --- Trim to free-swing region (3–6 s) ---
t_start = 3.0; t_end = 10.0;
idx = (time >= t_start & time <= t_end);
time  = time(idx) - t_start;
theta = theta(idx);

%% --- Constants ---
g = 9.81;         % [m/s^2]
m = 1.175;        % [kg]
Jc_ref = 0.001;  % [kg·m²]
L_ref  = 0.07;         % [m]
% Jc_ref = 0.04683177904;  % [kg·m²]
% L_ref  = 0.1195;         % [m]
c_ref  = 0.01;           % [N·m·s/rad]

%% --- Initial parameter guesses (log-space) ---
dtheta0 = mean(diff(theta(1:10))) / mean(diff(time(1:10)));
params0 = [log(Jc_ref); log(L_ref); log(c_ref); dtheta0];

%% --- Cost function (mean squared error) ---
cost = @(p) mean((theta - simulatePendulum(time, theta(1), p(4), p(1:3), m, g)).^2);

%% --- Optimization ---
opts = optimset('Display','iter','TolX',1e-8,'TolFun',1e-8);
p_opt = fminsearch(cost, params0, opts);

Jc = exp(p_opt(1));
% NOTE (2026-12-22): the swing model below is theta_ddot = -(m*g*L*sin + c*thd)/Jc,
% so this Jc is the inertia about the PIVOT (axle) and already includes m*L^2.
% The robot model's M22 = Jw + Jc + ... + mc*l^2 adds mc*l^2 a second time.
% Use Jc_cm = Jc - m*L^2 (~0.0098) as the centre-of-mass inertia in the model.
% See design_accel_input_LQR.m.
L  = exp(p_opt(2));
c  = exp(p_opt(3));
dtheta0 = p_opt(4);

fprintf('\nEstimated chassis parameters:\n');
fprintf('  Jc = %.6f kg·m²\n', Jc);
fprintf('  L  = %.4f m\n',     L);
fprintf('  c  = %.6f N·m·s/rad\n', c);
fprintf('  dθ₀ = %.4f rad/s\n', dtheta0);

%% --- Simulate result ---
theta_hat = simulatePendulum(time, theta(1), dtheta0, [p_opt(1:3)], m, g);

%% --- Plot ---
figure(1); clf;
plot(time, theta, 'b', 'LineWidth', 1.8);
hold on;
plot(time, theta_hat, 'r--', 'LineWidth', 1.8);
grid on;
xlabel('Time [s]');
ylabel('\theta [rad]');
title('Chassis Pendulum Identification (3–6 s)');
legend('Measured','Simulated','Location','Best');

% --- Extract new validation window ---
t_val_start = 2.5; t_val_end = 8.0;
idx_val = (time_all >= t_val_start & time_all <= t_val_end);
time_val  = time_all(idx_val) - t_val_start;
theta_val = theta_all(idx_val);

% --- Fix physical parameters, optimise only for initial conditions ---
init_guess = [theta_val(1); mean(diff(theta_val(1:10))) / mean(diff(time_val(1:10)))];
cost_val = @(ic) mean((theta_val - simulatePendulum(time_val, ic(1), ic(2), p_opt(1:3), m, g)).^2);

ic_opt = fminsearch(cost_val, init_guess, opts);
theta0_val   = ic_opt(1);
dtheta0_val  = ic_opt(2);

fprintf('\n=== VALIDATION RESULTS (2.5–8 s) ===\n');
fprintf('  θ₀     = %.4f rad\n',   theta0_val);
fprintf('  dθ₀    = %.4f rad/s\n', dtheta0_val);

% --- Simulate validation result ---
theta_val_hat = simulatePendulum(time_val, theta0_val, dtheta0_val, p_opt(1:3), m, g);

% --- Plot validation fit ---
figure(2); clf;
plot(time_val, theta_val, 'b', 'LineWidth', 1.6); hold on;
plot(time_val, theta_val_hat, 'r--', 'LineWidth', 1.6);
grid on; box on;
xlabel('Time [s]');
ylabel('\theta [rad]');
title('Validation Fit (2.5–8 s)');
legend('Measured', 'Simulated (Fixed Params)', 'Location','Best');

%% ============================================================
%  FUNCTION DEFINITIONS
% ============================================================
function theta_sim = simulatePendulum(t, theta0, dtheta0, p, m, g)
    Jc = exp(p(1)); L = exp(p(2)); c = exp(p(3));
    pend_ode = @(~, x) [x(2);
                        -(m*g*L*sin(x(1)) + c*x(2)) / Jc];
    [~, x] = ode45(pend_ode, t, [theta0; dtheta0]);
    theta_sim = x(:,1);
end

