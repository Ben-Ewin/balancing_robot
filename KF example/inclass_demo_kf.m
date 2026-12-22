%% Initialise Workspace

clc
clear 
close all 

%% Load in Data
load kf_eg_data.mat

x_true = x(2,:);
p_true = x(1,:);
n = length(u);
T = 0.1;

% plot
figure(1)
plot(y_measure,'.')
hold on
plot(x_true)
legend({'measurement','true position'})
hold off

%% Implement model

param.m = 2;
param.b = 0.5;
param.c = 1;

% linear model 
A = [0 1/param.m;...
    -1/param.c -param.b/param.m];
B = [0;1];
C = [1,0];
D = 0;
Q = diag([0,0.1]);
R = 0.1^2;

% discrete time model
[Ad,Bd,Qd] = sample_c2d(A,B,Q,T);

sys.A = Ad;
sys.B = Bd;
sys.C = C;
sys.D = D;
sys.Q = Qd;
sys.R = R;

%% Kalman Filter 

% initialise 
mu = NaN(2,n);
P = NaN(2,2,n);

% Initial values
mu(:,1) = [1;1];
P(:,:,1) = 5*eye(2);

% Run
for k = 2:n
    % time update
    [mu(:,k),P(:,:,k)] = timeUpdate(sys,mu(:,k-1),P(:,:,k-1),u(k-1));
    % measurement update
    [mu(:,k),P(:,:,k)] = measurementUpdate(sys,mu(:,k),P(:,:,k),u(k),y_measure(k));
end

%% Plot

time = 0:T:(n-1)*T;

figure(2)
subplot(2,1,1)
plot(time,x_true(1:n),time,y_measure,'.',time,mu(1,:))
legend('true','measurement','estimated')
xlabel('time')
title('displacement')
subplot(2,1,2)
plot(time,p_true(1:n),time,mu(2,:))
legend('true','estimated')
xlabel('time')
title('momentum')

%% Functions
function [mu_kgkm1,P_kgkm1] = timeUpdate(sys,mu_km1gkm1,P_km1gkm1,u_k)
    % mean of mu(k|k-1)
    mu_kgkm1 = sys.A*mu_km1gkm1 + sys.B*u_k;
    % covariance of P(k|k-1)
    P_kgkm1 = sys.A*P_km1gkm1*sys.A.' + sys.Q;
end

function [mu_kgk,P_kgk] = measurementUpdate(sys,mu_kgkm1,P_kgkm1,u_k,y_k)
    % Kalman gain
    K_k = P_kgkm1*sys.C.'/(sys.C*P_kgkm1*sys.C.'+sys.R);
    % mean of mu(k|k)
    mu_kgk = mu_kgkm1 + K_k*(y_k-sys.C*mu_kgkm1-sys.D*u_k);
    % covariance of P(k|k)
    P_kgk = P_kgkm1 - P_kgkm1*sys.C.'*((sys.C*P_kgkm1*sys.C.'+sys.R)\(sys.C*P_kgkm1));
end

