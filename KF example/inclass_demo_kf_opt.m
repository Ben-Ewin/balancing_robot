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
csys.A = [0 1/param.m;...
    -1/param.c -param.b/param.m];
csys.B = [0;1];
csys.C = [1,0];
csys.D = 0;
Q = @(q) diag([0,q]);
csys.R = 0.1^2;

mu0 = [1;1];
P0 = 5*eye(2);

cost = @(q) norm(csys.C*x(:,1:n) - csys.C*kalmanFilter(csys,T,u,y_measure,Q,q,mu0,P0));

q0 = 1;
q_opt = fminsearch(cost,q0);

[mu,P] = kalmanFilter(csys,T,u,y_measure,Q,q_opt,mu0,P0);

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

% Kalman time update
function [mu_kgkm1,P_kgkm1] = timeUpdate(sys,mu_km1gkm1,P_km1gkm1,u_k)
    % mean
    mu_kgkm1 = sys.A*mu_km1gkm1 + sys.B*u_k;
    % covraiance
    P_kgkm1 = sys.A*P_km1gkm1*sys.A.' + sys.Q;
end

% Kalman measurement update
function [mu_kgk,P_kgk] = measurementUpdate(sys,mu_kgkm1,P_kgkm1,u_k,y_k)
    % Kalman gain
    K_k = P_kgkm1*sys.C.'/(sys.C*P_kgkm1*sys.C.'+sys.R);
    % mean
    mu_kgk = mu_kgkm1 + K_k*(y_k-sys.C*mu_kgkm1-sys.D*u_k);
    % covariance
    P_kgk = P_kgkm1 - P_kgkm1*sys.C.'*((sys.C*P_kgkm1*sys.C.'+sys.R)\(sys.C*P_kgkm1));
end

% system discreteisation and kalman filter
function [mu,P] = kalmanFilter(cont_sys,T,u,y,Q,q,mu0,P0)

    n = length(u);

    % discrete time model
    [Ad,Bd,Qd] = sample_c2d(cont_sys.A,cont_sys.B,Q(q),T);
    sys.A = Ad;
    sys.B = Bd;
    sys.C = cont_sys.C;
    sys.D = cont_sys.D;
    sys.Q = Qd;
    sys.R = cont_sys.R;

    % Initialise 
    mu = NaN(2,n);
    P = NaN(2,2,n);
    
    % Initial conditions
    mu(:,1) = mu0;
    P(:,:,1) = P0;
    
    Kb = [0.9649; 0.2877];
    xhp = [0;0];
    Ak = (eye(2) - Kb*sys.C)*Ad;

    % Run
    for k = 2:n
        % % time update
        % [mu(:,k),P(:,:,k)] = timeUpdate(sys,mu(:,k-1),P(:,:,k-1),u(k-1));
        % % measurement update
        % [mu(:,k),P(:,:,k)] = measurementUpdate(sys,mu(:,k),P(:,:,k),u(k-1),y(k-1));
        xhp = Ak*xhp + Kb*y(k);
        mu(:,k) = xhp(1);
        P(:,:,k) = xhp(2);
    end

end

