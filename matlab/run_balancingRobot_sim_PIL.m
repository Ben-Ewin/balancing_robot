clc;
clear;

% Create connections to STM32 with 115200 baud rate and 0.5 second timeout
stm_device = serialport('/dev/ttyACM0', 115200, 'Timeout', 0.5);

%%
syms mc Jc mw Jw l r g b_phi b_theta omega alpha phi theta P_theta

%% Physical parameters (corrected 2026-12-23)
% r:  the submitted 0.0685 m is the wheel DIAMETER (68.5 mm, measured); r = 0.03425 m.
% Jc: 0.021733 from SysID_chassis.m is the inertia about the PIVOT (wheel axle) and
%     already includes mc*l^2, which the model adds again. Use the centre-of-mass value.
% With both fixes the model gives lambda = 5.94 /s and c = M21/M22 = 0.165, against
% 6.5 and 0.18 measured on the robot (as submitted: 4.47 and 0.234).
% NOTE: this script still simulates the original velocity-input LQR. The controller
% on the robot is the acceleration-input LQR in design_accel_input_LQR.m.
p_mc = 1.0076; p_mw = 0.078; p_Jw = 0; p_l = 0.1089; p_r = 0.03425; p_g = 9.8;
p_Jc = 0.021733 - p_mc*p_l^2;    % ~0.00978 kg m^2 about the centre of mass

x1 = omega;

x2 = P_theta/(Jw + Jc + (r^2)*(mc + mw) + mc*(l^2) + 2*mc*r*l*cos(alpha + theta)) - (((r^2)*(mc + mw) + Jw + mc*r*l*cos(alpha + theta)) * omega)/(Jw + Jc + (r^2)*(mc + mw) + mc*(l^2) + 2*mc*r*l*cos(alpha + theta));

x3 = -sin(alpha + theta)*mc*r*l*(x2)*(omega + x2) + g*(sin(theta)*mc*l - mc*r*sin(alpha) - mw*r*sin(alpha)) - b_theta*x2;

f = [x1; x2; x3;];

A = jacobian(f, [phi; theta; P_theta;]);
B = jacobian(f, omega);
A = subs(A, [mc Jc mw Jw l r g b_phi b_theta omega alpha phi theta P_theta], [p_mc, p_Jc, p_mw, p_Jw, p_l, p_r, p_g, 0, 0, 0, 0, 0, 0, 0]);
B = subs(B, [mc Jc mw Jw l r g b_phi b_theta omega alpha phi theta P_theta], [p_mc, p_Jc, p_mw, p_Jw, p_l, p_r, p_g, 0, 0, 0, 0, 0, 0, 0]);
A = double(A)
B = double(B)

writeline(stm_device, "reset");
rxStr = readline(stm_device);
rxStr = readline(stm_device);

%% Create cart-pole robot object
balancingRobot = classBalancingRobotFlow;
% Define parameters
balancingRobot.mc = p_mc;
balancingRobot.Jc = p_Jc;
balancingRobot.mw = p_mw;
balancingRobot.Jw = p_Jw;
balancingRobot.r = p_r;
balancingRobot.l = p_l;
balancingRobot.g = p_g;
balancingRobot.b_phi = 0.3;
balancingRobot.b_theta = 0.1;

%% Create linearised balancing robot object
% balancingRobotLinearised = classBalancingRobotLinear;
% % Define parameters
% balancingRobotLinearised.mc = 1.0076;
% balancingRobotLinearised.Jc = 0;
% balancingRobotLinearised.mw = 0.078;
% balancingRobotLinearised.Jw = 0;
% balancingRobotLinearised.r = 0.03425;
% balancingRobotLinearised.l = 0.1085;
% balancingRobotLinearised.g = 9.8;
% balancingRobotLinearised.b_phi = 0;
% balancingRobotLinearised.b_theta = 0;

%% Create cart-pole control object
controllerBalancingRobot = classDiscreteLQRcontrol;
% Control period
T = 1/200;
% LQR cost
% Q = diag([10 1 1 1]);
% R = 0.1;
% N = zeros(4,1);

Q = diag([1 10000 1 1]);
R = 1;
N = zeros(4,1);
% A = balancingRobotLinearised.A()
% B = balancingRobotLinearised.B()
% A = balancingRobotLinearised.A_vel()
% B = balancingRobotLinearised.B_vel()
C_r = [1 0 0];
D_r = 0;
y_ref = 1;
% Initalise controller
% controllerBalancingRobot.controlInit_regulation(A, B, Q, R, N, T);
% controllerBalancingRobot.controlInit_reference(A, B, C_r, D_r, Q, R, N, T, y_ref);
controllerBalancingRobot.controlInit_reference_integrator(A, B, C_r, D_r, Q, R, N, T, y_ref);

%% Inputs
alpha = 5*pi/180;
Tau = @(x) controllerBalancingRobot.control(x);

%% Solve ODE
sim_x0 = [0; 3*pi/180; 0;]; % [s; theta; ds; dtheta]

t_sim = 0:T:5;
options = odeset('RelTol', 1e-6);
% [res.t, res.x] = ode45(sys_wrap, t_sim, sim_x0, options);

res.t = 0;
res.x = sim_x0.';
res.u = 0;

for i=1:length(t_sim)-1
    x_last = res.x(end,:).';

    
    command_str = strcat("getControl ",num2str(x_last(1))," ",num2str(x_last(2))," ",num2str(x_last(3)));
    writeline(stm_device, command_str);

    % Read return control action
    rxStr = readline(stm_device);
    u_ctrl = str2double(rxStr);
    

    % u_ctrl = Tau(x_last);
    tspan = [t_sim(i) t_sim(i+1)];
    ode = @(t,x) balancingRobot.state_derivative(x, u_ctrl, alpha);

    [t, x] = ode45(ode, tspan, x_last, options);

    res.t = [res.t; t];
    res.x = [res.x; x];
    res.u = [res.u; u_ctrl*ones(size(t))];
end

%% CLOSE SERIAL CONNECTION
clear stm_device
disp('\nSerial connection closed.\n');

%% Plot solution

figure(1)
subplot(4,1,1)
plot(res.t, res.x(:,1), 'LineWidth', 2)
legend('\phi');
grid on

subplot(4,1,2)
plot(res.t, res.x(:,2), 'LineWidth', 2)
legend('\theta');
grid on

subplot(4,1,3)
plot(res.t, res.x(:,3), 'LineWidth', 2)
legend('d\phi');
grid on

subplot(4,1,4)
plot(res.t, res.u(:,1), 'LineWidth', 2)
legend('u');
grid on