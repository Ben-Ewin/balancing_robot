% Balancing Robot class With Velocity Input
%
% States are assumed to be:
% x = [phi; theta; ptheta]
% phi is the angle of the chassis
% theta is the angle of the wheels
%
% Inputs are:
% Torque on the wheels
classdef classBalancingRobotFlow
    % Properties contains all of the parameters for the DC motor class
    properties
        mc      % 1.0076 Kg
        Jc      % about the centre of mass (0.021733 pivot - mc*l^2 = 0.00978)
        mw      % ?
        Jw      % ?
        l       % 0.1085 m
        r       % 0.03425 m (wheel diameter 68.5 mm)
        g       % 9.81 m/s^2
        b_phi   % 
        b_theta % 
        
    end

    methods

        % Computes state derivatives given current states and inputs
        function dx = state_derivative(obj,x,omega,alpha)
            % Unpack states
            q = [x(1); x(2);];
            ptheta = x(3);
            dx = [omega; dtheta(obj, q, ptheta, omega, alpha); dptheta(obj, q, ptheta, omega, alpha);];
        end

        function thetaDot = dtheta(obj, q, ptheta, omega, alpha)
            thetaDot = ptheta/(obj.Jw + obj.Jc + (obj.r^2)*(obj.mc + obj.mw) + obj.mc*(obj.l^2) + 2*obj.mc*obj.r*obj.l*cos(alpha + q(2))) - (((obj.r^2)*(obj.mc + obj.mw) + obj.Jw + obj.mc*obj.r*obj.l*cos(alpha + q(2))) * omega)/(obj.Jw + obj.Jc + (obj.r^2)*(obj.mc + obj.mw) + obj.mc*(obj.l^2) + 2*obj.mc*obj.r*obj.l*cos(alpha + q(2)));
        end

        function pDot = dptheta(obj, q, ptheta, omega, alpha)
            pDot = -sin(alpha + q(2))*obj.mc*obj.r*obj.l*(dtheta(obj, q, ptheta, omega, alpha))*(omega + dtheta(obj, q, ptheta, omega, alpha)) + obj.g*(sin(q(2))*obj.mc*obj.l - obj.mc*obj.r*sin(alpha) - obj.mw*obj.r*sin(alpha)) - obj.b_theta*dtheta(obj, q, ptheta, omega, alpha);
        end
    end
end