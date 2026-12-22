clear;
clc;
close all;
% Load motor data
% load('SYS_ID_motor_2Hz.mat')
load('SYS_ID_motor_2Hz_5001.mat')

% Unpack data
time = data.time;
voltage = data.voltage;
current = data.current;
velocity = data.velocity;

Y = voltage;
phi = [current velocity];
theta = (phi.'*phi)\phi.'*Y;

format long
Ra = theta(1)
Kw = theta(2)

figure(1)
hold on
grid on
title('Electrical System Identification: Estimated vs Measured Voltage for 2Hz Data')
% Plot the input voltage
plot(time,voltage)
% Plot the recovered voltage
plot(time,Ra*current + Kw*velocity,'+')
ylabel('Voltage (V)');
xlabel('Time (Sec)');
legend('Input Voltage', 'Estimated Voltage');


% Load motor data
% load('SYS_ID_motor_1Hz.mat')
load('SYS_ID_motor_1Hz_5001.mat')
% Unpack data
time = data.time;
voltage = data.voltage;
current = data.current;
velocity = data.velocity;

figure(2)
hold on
grid on
title('Electrical System Identification: Estimated vs Measured Voltage for 1Hz Data')
% Plot the input voltage
plot(time,voltage)
% Plot the recovered voltage
plot(time,Ra*current + Kw*velocity,'+')
ylabel('Voltage (V)');
xlabel('Time (Sec)');
legend('Input Voltage', 'Estimated Voltage');