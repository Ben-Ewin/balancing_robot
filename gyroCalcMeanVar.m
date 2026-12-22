clear
clc

%% Load stationary IMU data for gyroscope noise characterization
load('IMU_data_1.mat');

% Unpack data
time = imuData.time;
accAngle = imuData.angle;
gyroVelocity = imuData.velocity;
botAngle = imuData.botAngle;
N = length(time);

% fprintf('Analyzing gyroscope data from %d samples...\n', N);

%% Compute gyroscope velocity sample mean and variance

% Compute sample mean using the standard formula: mean = sum(x_i)/n
sum_gyro = 0.0;
for i = 1:N
    sum_gyro = sum_gyro + gyroVelocity(i);
end
gyro_mean = sum_gyro / N;

% fprintf('Gyroscope sample mean: %.6f rad/s\n', gyro_mean);

% Compute gyroscope velocity sample variance using Bessel's correction
% 
% BESSEL'S CORRECTION EXPLANATION:
% ================================
% 1. MATHEMATICAL REASON: When we calculate sample variance, we use the sample mean
%    instead of the true population mean. This introduces a bias because the sample
%    mean is "too close" to our sample points (it's the value that minimizes the
%    sum of squared deviations for our specific sample).
%
% 2. BIAS REDUCTION: The population variance formula uses division by n, but for
%    sample variance we divide by (n-1) to compensate for this bias. This is called
%    Bessel's correction.
%
% 3. DEGREES OF FREEDOM: We lose one degree of freedom when estimating the mean
%    from our sample, so we have (n-1) degrees of freedom for variance estimation.

% First, calculate the sum of squared deviations from the sample mean
sum_squared_deviations = 0.0;
for i = 1:N
    deviation = gyroVelocity(i) - gyro_mean;
    sum_squared_deviations = sum_squared_deviations + deviation^2;
end

% Apply Bessel's correction: divide by (N-1) instead of N
% This line implements Bessel's correction - the key difference from population variance
gyro_variance = sum_squared_deviations / (N - 1);  % <-- BESSEL'S CORRECTION APPLIED HERE

% Standard deviation is the square root of variance
gyro_std = sqrt(gyro_variance);

% fprintf('Gyroscope sample variance (with Bessel''s correction): %.6e\n', gyro_variance);
% fprintf('Gyroscope standard deviation: %.6f rad/s\n', gyro_std);

% Verification using MATLAB's built-in functions (which use Bessel's correction by default)
gyro_mean_builtin = mean(gyroVelocity);
gyro_variance_builtin = var(gyroVelocity);  % MATLAB's var() uses Bessel's correction
gyro_std_builtin = std(gyroVelocity);

% fprintf('\nVerification with MATLAB built-in functions:\n');
% fprintf('Built-in mean: %.6f rad/s\n', gyro_mean_builtin);
% fprintf('Built-in variance: %.6e\n', gyro_variance_builtin);
% fprintf('Built-in std: %.6f rad/s\n', gyro_std_builtin);

% % Check if our manual calculations match MATLAB's built-in functions
% if abs(gyro_mean - gyro_mean_builtin) < 1e-10 && abs(gyro_variance - gyro_variance_builtin) < 1e-12
%     fprintf('✓ Manual calculations match built-in functions!\n');
% else
%     fprintf('✗ Discrepancy detected in calculations\n');
% end

%% Load moving IMU data for accelerometer noise characterization
load('IMU_data_2.mat');

% Unpack data
time = imuData.time;
accAngle = imuData.angle;
gyroVelocity = imuData.velocity;
botAngle = imuData.botAngle;
N = length(time);

% fprintf('\n--- Processing moving IMU data ---\n');
% fprintf('Loaded %d samples of moving IMU data\n', N);

% Correct angle offset using first 200 samples (first second at 200Hz)
% This alignment is necessary because the potentiometer and accelerometer
% may have different zero references
pot_angle_init = mean(botAngle(1:200));
acc_angle_init = mean(accAngle(1:200));

% fprintf('Initial potentiometer angle mean: %.4f rad\n', pot_angle_init);
% fprintf('Initial accelerometer angle mean: %.4f rad\n', acc_angle_init);

% Apply offset correction to align potentiometer with accelerometer reference
% The corrected potentiometer angle should have the same initial mean as accelerometer
offset = pot_angle_init - acc_angle_init;
botAngle = botAngle - offset;

% fprintf('Applied offset correction: %.4f rad\n', offset);
% fprintf('Corrected potentiometer initial mean: %.4f rad\n', mean(botAngle(1:200)));

% Plot the aligned data to verify correction
figure(1);
clf;
plot(time, accAngle, 'b-', 'LineWidth', 1.5, 'DisplayName', 'Accelerometer Angle');
hold on;
plot(time, botAngle, 'r-', 'LineWidth', 1.5, 'DisplayName', 'Corrected Potentiometer Angle');
xlabel('Time (s)');
ylabel('Angle (rad)');
title('IMU Angle Data and Potentiometer Data After Offset Correction');
legend('Location', 'best');
grid on;

% Calculate accelerometer angle measurement noise and its statistics
% The "noise" is the difference between accelerometer and potentiometer measurements
angle_noise = accAngle - botAngle;

% Calculate sample mean of angle measurement noise
angle_noise_sum = 0.0;
for i = 1:N
    angle_noise_sum = angle_noise_sum + angle_noise(i);
end
angle_noise_mean = angle_noise_sum / N;

% Calculate sample variance of angle measurement noise using Bessel's correction
angle_noise_sum_sq_dev = 0.0;
for i = 1:N
    deviation = angle_noise(i) - angle_noise_mean;
    angle_noise_sum_sq_dev = angle_noise_sum_sq_dev + deviation^2;
end

% Apply Bessel's correction for accelerometer angle noise variance
% Again, we divide by (N-1) instead of N to get an unbiased estimate
angle_noise_variance = angle_noise_sum_sq_dev / (N - 1);  % <-- BESSEL'S CORRECTION APPLIED HERE

angle_noise_std = sqrt(angle_noise_variance);

% fprintf('\nAccelerometer angle measurement noise statistics:\n');
% fprintf('Noise mean: %.6f rad\n', angle_noise_mean);
% fprintf('Noise variance (with Bessel''s correction): %.6f\n', angle_noise_variance);
% fprintf('Noise standard deviation: %.6f rad\n', angle_noise_std);

% Verification with built-in functions
angle_noise_mean_builtin = mean(angle_noise);
angle_noise_variance_builtin = var(angle_noise);

% fprintf('\nVerification with MATLAB built-in functions:\n');
% fprintf('Built-in noise mean: %.6f rad\n', angle_noise_mean_builtin);
% fprintf('Built-in noise variance: %.6f\n', angle_noise_variance_builtin);

% if abs(angle_noise_variance - angle_noise_variance_builtin) < 1e-12
%     fprintf('✓ Accelerometer noise variance calculation verified!\n');
% end

%% Summary of noise characteristics for Kalman filter
fprintf('\n=== NOISE CHARACTERISTICS SUMMARY ===\n');
fprintf('For Kalman filter measurement noise covariance matrix R:\n');
fprintf('R(1,1) - Accelerometer angle variance: %.6f\n', angle_noise_variance);
fprintf('R(2,2) - Gyroscope velocity variance: %.6e\n', gyro_variance);
fprintf('R = [%.6f, 0; 0, %.6e]\n', angle_noise_variance, gyro_variance);