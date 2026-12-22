clear;
clc;

%% Load and prepare data
load('IMU_data_1.mat');

% Unpack data
time = imuData.time;
accAngle = imuData.angle;
gyroVelocity = imuData.velocity;
botAngle = imuData.botAngle;
N = length(time);

fprintf('Loaded %d samples for Kalman filter implementation\n', N);

% Correct angle offset using first 200 samples (first second)
pot_angle_init = mean(botAngle(1:200));
acc_angle_init = mean(accAngle(1:200));
offset = pot_angle_init - acc_angle_init;
botAngle = botAngle - offset;

fprintf('Applied offset correction: %.4f rad\n', offset);

%% Run initial Kalman filter with basic process noise
fprintf('\n--- Running initial Kalman filter ---\n');

% Run Kalman filter with initial parameters
params_initial = [1e-3; 0; 1e-3; 0; 0; 1e-3];  % Initial Cholesky parameters
[x_KF_initial, P_KF_initial, K1_1, K1_2, K2_1, K2_2, K3_1, K3_2] = runKF(accAngle, gyroVelocity, N, params_initial);

% Plot initial results
figure(1);
clf;

% subplot(2,1,1);
plot(time, botAngle, 'b-', 'LineWidth', 2, 'DisplayName', 'Potentiometer angle');
hold on;
plot(time, x_KF_initial(:,2), 'r-', 'LineWidth', 1.5, 'DisplayName', 'Kalman filter angle');
plot(time, accAngle, '-', 'LineWidth', 1, 'DisplayName', 'Accelerometer angle');
xlabel('Time (s)');
ylabel('Angle (rad)');
title('Initial Kalman Filter Results (Before Optimization)');
legend('Location', 'best');
grid on;

%% Set up optimization for process noise tuning
fprintf('\n--- Setting up optimization ---\n');

% Define cost function components
get_angle = @(x) x(:,2);  % Extract angle estimate (2nd state)
get_velocity = @(x) x(:,1);  % Extract velocity estimate (1st state)  
get_bias = @(x) x(:,3);  % Extract bias estimate (3rd state)
get_gyro_plus_bias = @(x) x(:,1) + x(:,3);  % Velocity + bias should match gyro measurement

% Cost function: minimize angle error and gyro measurement error
cost = @(params) norm(botAngle - get_angle(runKF(accAngle, gyroVelocity, N, params))) + ...
                norm(gyroVelocity - get_gyro_plus_bias(runKF(accAngle, gyroVelocity, N, params)));

% Initial parameters for Cholesky decomposition of Q
params0 = [1e-4; 0; 1e-4; 0; 0; 1e-4];

fprintf('Starting optimization with initial cost: %.4f\n', cost(params0));

% Run optimization
options = optimoptions('fminunc', 'Display', 'iter', 'MaxIterations', 100, 'TolFun', 1e-6);
params_opt = fminunc(cost, params0, options);

% Compute optimized process noise matrix
L_opt = [params_opt(1) 0 0; params_opt(2) params_opt(3) 0; params_opt(4) params_opt(5) params_opt(6)];
Q_opt = L_opt * L_opt';

fprintf('\nOptimized Cholesky factor L:\n');
disp(L_opt);
fprintf('Optimized process noise covariance Q:\n');
disp(Q_opt);

%% Run optimized Kalman filter
fprintf('--- Running optimized Kalman filter ---\n');

[x_KF_opt, P_KF_opt, K1_1, K1_2, K2_1, K2_2, K3_1, K3_2] = runSSKF(accAngle, gyroVelocity, N, params_opt);

% Calculate final cost
final_cost = cost(params_opt);
fprintf('Final optimized cost: %.4f\n', final_cost);

%% Plot optimized results
figure(2);
clf;

subplot(2,1,1);
plot(time, botAngle, 'b-', 'LineWidth', 2, 'DisplayName', 'Potentiometer angle');
hold on;
plot(time, x_KF_opt(:,2), 'r-', 'LineWidth', 1.5, 'DisplayName', 'Kalman filter angle');
plot(time, accAngle, '-', 'LineWidth', 1, 'DisplayName', 'Accelerometer angle');
xlabel('Time (s)');
ylabel('Angle (rad)');
title('Optimized Kalman Filter Results');
legend('Location', 'best');
grid on;
ylim([-1, 1]);

subplot(2,1,2);
plot(time, gyroVelocity, 'b-', 'LineWidth', 1.5, 'DisplayName', 'Gyro velocity');
hold on;
plot(time, x_KF_opt(:,1)*2.0, 'r-', 'LineWidth', 1.5, 'DisplayName', 'Kalman filter velocity'); % don't forget scaling factor #######################
xlabel('Time (s)');
ylabel('Angular Velocity (rad/s)');
title('Optimized Velocity Estimates');
legend('Location', 'best');
grid on;
ylim([-2, 2]);

% Calculate and display performance metrics
angle_error_rms = sqrt(mean((botAngle - x_KF_opt(:,2)).^2));
velocity_error_rms = sqrt(mean((gyroVelocity - x_KF_opt(:,1)).^2));

fprintf('\nPerformance Metrics:\n');
fprintf('RMS angle error: %.4f rad (%.2f degrees)\n', angle_error_rms, angle_error_rms*180/pi);
fprintf('RMS velocity error: %.4f rad/s\n', velocity_error_rms);


% figure(3);
% clf;
% 
% hold on;
% plot(time, K1_1, 'b-', 'LineWidth', 2, 'DisplayName', 'Kalman gain (1, 1)');
% plot(time, K1_2, 'g-', 'LineWidth', 2, 'DisplayName', 'Kalman gain (1, 2)');
% plot(time, K2_1, 'b-', 'LineWidth', 2, 'DisplayName', 'Kalman gain (2, 1)');
% plot(time, K2_2, 'c-', 'LineWidth', 2, 'DisplayName', 'Kalman gain (2, 2)');
% plot(time, K3_1, 'm-', 'LineWidth', 2, 'DisplayName', 'Kalman gain (3, 1)');
% plot(time, K3_2, 'y-', 'LineWidth', 2, 'DisplayName', 'Kalman gain (3, 2)');
% xlabel('Time (s)');
% ylabel('Gain Values');
% title('Kalman Filter Gains');
% legend('K1_1', 'K1_2', 'K2_1', 'K2_2', 'K3_1', 'K3_2')
% grid on;

%% Validate on second dataset
fprintf('\n--- Validating on second dataset ---\n');

try
    load('IMU_data_2.mat');
    
    % Unpack validation data
    time_val = imuData.time;
    accAngle_val = imuData.angle;
    gyroVelocity_val = imuData.velocity;
    voltage_val = imuData.voltage;
    botAngle_val = (voltage_val-2.125)*(240/3.3)*(pi/180);
    N_val = length(time_val);
    
    % Apply same offset correction
    pot_angle_init_val = mean(botAngle_val(1:200));
    acc_angle_init_val = mean(accAngle_val(1:200));
    offset_val = pot_angle_init_val - acc_angle_init_val;
    botAngle_val = botAngle_val - offset_val;
    
    % Run Kalman filter on validation data
    [x_KF_val, ~] = runKF(accAngle_val, gyroVelocity_val, N_val, params_opt);
    
    % Validation performance metrics
    angle_error_rms_val = sqrt(mean((botAngle_val - x_KF_val(:,2)).^2));
    velocity_error_rms_val = sqrt(mean((gyroVelocity_val - x_KF_val(:,1)).^2));
    
    fprintf('Validation Performance Metrics:\n');
    fprintf('RMS angle error: %.4f rad (%.2f degrees)\n', angle_error_rms_val, angle_error_rms_val*180/pi);
    fprintf('RMS velocity error: %.4f rad/s\n', velocity_error_rms_val);
    
catch
    fprintf('Validation dataset imuData_moving2 not found. Skipping validation.\n');
end

%% Test on stationary data
fprintf('\n--- Testing on stationary data ---\n');

try
    load('imuData_still');
    
    % Unpack stationary data
    time_still = imuData.time;
    accAngle_still = imuData.angle;
    gyroVelocity_still = imuData.velocity;
    voltage_still = imuData.voltage;
    N_still = length(time_still);
    
    % Run Kalman filter on stationary data
    [x_KF_still, ~] = runKF(accAngle_still, gyroVelocity_still, N_still, params_opt);
    
catch
    fprintf('Stationary dataset imuData_still not found. Skipping stationary analysis.\n');
end

%% Functions
function [x_KF, P_KF, K1_1, K1_2, K2_1, K2_2, K3_1, K3_2] = runKF(angle_accel, velocity_gyro, N, params)
    % Inputs:
    %   angle_accel - accelerometer angle measurements [rad]
    %   velocity_gyro - gyroscope angular velocity measurements [rad/s]  
    %   N - number of samples
    %   params - 6-element vector for Cholesky decomposition of process noise Q
    %
    % Outputs:
    %   x_KF - state estimates [velocity, angle, bias] for each time step
    %   P_KF - covariance matrices for each time step

    % Unpack params into Cholesky decomposition of Q
    % This ensures Q is positive semi-definite
    L = [params(1) 0 0; 
         params(2) params(3) 0; 
         params(4) params(5) params(6)];
    
    % Compute process noise covariance Q from Cholesky factor
    Q = L * L';
    
    % Define continuous-time state space model
    % States: [angular_velocity; angle; bias]
    % Dynamics: d/dt[w; θ; b] = [0 0 0; 1 0 0; 0 0 0] * [w; θ; b]
    Ac = [0 0 0;    % angular acceleration = 0 (no external torques)
          1 0 0;    % angle derivative = angular velocity  
          0 0 0];   % bias is slowly varying (derivative ≈ 0)
    
    % Measurement model: y = [accelerometer_angle; gyro_velocity]
    C = [0 1 0;     % accelerometer measures angle directly
         1 0 1];    % gyroscope measures velocity + bias
    
    % Discretize model using Euler method with T = 0.005s (200Hz sampling)
    T = 0.005;  % Sampling period
    
    % Forward Euler discretization: x[k+1] = (I + T*Ac)*x[k]
    Ad = eye(3) + T * Ac;
    
    % Define Kalman filter initial conditions
    xm = [0; 0; 0];        % Initial state estimate [vel; angle; bias]
    Pm = 1 * eye(3);       % Initial estimate error covariance
    
    % Measurement noise covariance (from noise characterization)
    % These values should come from your noise analysis
    % R = [0.0502 0;         % Accelerometer angle noise variance
    %      0 3.4546e-6];     % Gyroscope velocity noise variance

    R = [0.275201, 0;
         0, 1.188655e+00];
    
    % Allocate space to save results
    x_KF = zeros(N, 3);
    P_KF = zeros(3, 3, N);
    K1_1 = zeros(1, N);
    K1_2 = zeros(1, N);
    K2_1 = zeros(1, N);
    K2_2 = zeros(1, N);
    K3_1 = zeros(1, N);
    K3_2 = zeros(1, N);
    
    % Run Kalman Filter
    for i = 1:N
        % Pack measurement vector
        yi = [angle_accel(i); velocity_gyro(i)];
        
        % Compute Kalman gain: K = P_m * C' * (C * P_m * C' + R)^(-1)
        S = C * Pm * C' + R;  % Innovation covariance
        Kk = Pm * C' / S;     % Kalman gain (using matrix division for efficiency)
        
        % Compute corrected state estimate: x_p = x_m + K * (y - C * x_m)
        innovation = yi - C * xm;  % Innovation (measurement residual)
        xp = xm + Kk * innovation;
        
        % Compute corrected error covariance: P_p = (I - K * C) * P_m
        Pp = (eye(3) - Kk * C) * Pm;
        
        % Predict next state: x_m = Ad * x_p
        xm = Ad * xp;
        
        % Compute prediction error covariance: P_m = Ad * P_p * Ad' + Q
        Pm = Ad * Pp * Ad' + Q;
        
        % Store results (we store the corrected estimates)
        x_KF(i, :) = xp';
        P_KF(:, :, i) = Pp;
        K1_1(i) = Kk(1, 1);
        K1_2(i) = Kk(1, 2);
        K2_1(i) = Kk(2, 1);
        K2_2(i) = Kk(2, 2);
        K3_1(i) = Kk(3, 1);
        K3_2(i) = Kk(3, 2);
    end
end

function [x_KF, P_KF, K1_1, K1_2, K2_1, K2_2, K3_1, K3_2] = runSSKF(angle_accel, velocity_gyro, N, params)
    % Inputs:
    %   angle_accel - accelerometer angle measurements [rad]
    %   velocity_gyro - gyroscope angular velocity measurements [rad/s]  
    %   N - number of samples
    %   params - 6-element vector for Cholesky decomposition of process noise Q
    %
    % Outputs:
    %   x_KF - state estimates [velocity, angle, bias] for each time step
    %   P_KF - covariance matrices for each time step

    % Unpack params into Cholesky decomposition of Q
    % This ensures Q is positive semi-definite
    L = [params(1) 0 0; 
         params(2) params(3) 0; 
         params(4) params(5) params(6)];
    
    % Compute process noise covariance Q from Cholesky factor
    Q = L * L';
    
    % Define continuous-time state space model
    % States: [angular_velocity; angle; bias]
    % Dynamics: d/dt[w; θ; b] = [0 0 0; 1 0 0; 0 0 0] * [w; θ; b]
    Ac = [0 0 0;    % angular acceleration = 0 (no external torques)
          1 0 0;    % angle derivative = angular velocity  
          0 0 0];   % bias is slowly varying (derivative ≈ 0)
    
    % Measurement model: y = [accelerometer_angle; gyro_velocity]
    C = [0 1 0;     % accelerometer measures angle directly
         1 0 1];    % gyroscope measures velocity + bias
    
    % Discretize model using Euler method with T = 0.005s (200Hz sampling)
    T = 0.005;  % Sampling period
    
    % Forward Euler discretization: x[k+1] = (I + T*Ac)*x[k]
    Ad = eye(3) + T * Ac;
    
    % Measurement noise covariance (from noise characterization)
    % These values should come from your noise analysis
    % R = [0.0502 0;         % Accelerometer angle noise variance
    %      0 3.4546e-6];     % Gyroscope velocity noise variance
    
    % Allocate space to save results
    x_KF = zeros(N, 3);
    P_KF = zeros(3, 3, N);
    K1_1 = zeros(1, N);
    K1_2 = zeros(1, N);
    K2_1 = zeros(1, N);
    K2_2 = zeros(1, N);
    K3_1 = zeros(1, N);
    K3_2 = zeros(1, N);
    
    xh = [0;0;0];
    Kk = [0.015440427462562, 0.433126515412000;
          0.177415614812190, -5.686926068441785e-04;
          -0.017896738706282, 0.566863612278859];

    Ak = (eye(3) - Kk*C)*Ad;

    % Run Kalman Filter
    for i = 1:N
        % Pack measurement vector
        yi = [angle_accel(i); velocity_gyro(i)];
        
        %Kk = Kb
        xh = Ak*xh + Kk*yi;
        % xh
        % Ak
        % xh
        % Kk
        % yi
        
        % Store results (we store the corrected estimates)
        x_KF(i, :) = xh';
        P_KF(:, :, i) = [0, 0, 0;
                         0, 0, 0;
                         0, 0, 0;];
        K1_1(i) = Kk(1, 1);
        K1_2(i) = Kk(1, 2);
        K2_1(i) = Kk(2, 1);
        K2_2(i) = Kk(2, 2);
        K3_1(i) = Kk(3, 1);
        K3_2(i) = Kk(3, 2);
    end
end