clc;
clear;

syms mc Jc mw Jw l r g b_phi b_theta
%% Create cart-pole robot object
balancingRobot = classBalancingRobotFlow;
% Define parameters
balancingRobot.mc = mc;
balancingRobot.Jc = Jc;
balancingRobot.mw = mw;
balancingRobot.Jw = Jw;
balancingRobot.r = r;
balancingRobot.l = l;
balancingRobot.g = g;
balancingRobot.b_phi = b_phi;
balancingRobot.b_theta = b_theta;

syms phi theta ptheta w

x = [phi; theta; ptheta;];
u = w;

xbar = [0; 0; 0;];
ubar = 0;

f = balancingRobot.state_derivative(x, u, 0);

A = jacobian(f, x);
B = jacobian(f, u);

subs(A, [x; u], [xbar; ubar])
subs(B, [x; u], [xbar; ubar])
