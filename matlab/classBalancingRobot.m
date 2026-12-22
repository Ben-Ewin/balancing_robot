% Balancing Robot class
%
% States are assumed to be:
% x = [phi; theta; dphi; dtheta]
% phi is the angle of the chassis
% theta is the angle of the wheels
%
% Inputs are:
% Torque on the wheels
classdef classBalancingRobot
    % Properties contains all of the parameters for the DC motor class
    properties
        mc
        Jc
        mw
        Jw
        l
        r
        g
        b_phi
        b_theta
        
    end

    methods

        % Computes state derivatives given current states and inputs
        function dx = state_derivative(obj,x,T,alpha)
            % Unpack states
            q = [x(1); x(2);];
            dq = [x(3); x(4);];

            d2x = (obj.M(q, alpha))\([T; 0] - obj.grav(q, alpha) - obj.D()*dq - obj.C(q, dq, alpha)*dq);
            % Pack state derivative
            dx = [x(3); x(4); d2x(1); d2x(2)];
        end
        
        function massMat = M(obj, q, alpha)
            massMat = [(obj.Jw + (obj.r^2)*(obj.mc + obj.mw)) (obj.Jw + (obj.r^2)*(obj.mc + obj.mw) + obj.mc*obj.r*obj.l*cos(alpha + q(2)));
                       (obj.Jw + (obj.r^2)*(obj.mc + obj.mw) + obj.mc*obj.r*obj.l*cos(alpha + q(2))) (obj.Jw + obj.Jc + (obj.r^2)*(obj.mc + obj.mw) + obj.mc*(obj.l^2) + 2*obj.mc*obj.r*obj.l*cos(alpha + q(2)))];
        end

        function corMat = C(obj, q, dq, alpha)
            corMat = [0, -obj.mc*obj.r*obj.l*sin(alpha + q(2))*(dq(2));
                      0, -obj.mc*obj.r*obj.l*sin(alpha + q(2))*(dq(2))];
        end

        function potentialGrad = grav(obj, q, alpha)
            potentialGrad = [(obj.mc + obj.mw)*obj.g*obj.r*sin(alpha);
                             (obj.mc + obj.mw)*obj.g*obj.r*sin(alpha) - obj.mc*obj.g*obj.l*sin(q(2))];
        end

        function dampingMat = D(obj)
            dampingMat = [obj.b_phi 0;
                          0 obj.b_theta];
        end

        function kineticCoEng = T(obj, q, dq, alpha)
            kineticCoEng = 0.5*((obj.Jw + (obj.r^2)*(obj.mc + obj.mw)))*(dq(1)^2) + (obj.Jw + obj.mc*obj.r*obj.l*cos(alpha + q(2)) + (obj.r^2)*(obj.mc + obj.mw))*dq(1)*dq(2) + 0.5*(obj.Jw + obj.Jc + obj.mc*(obj.l^2) + (obj.r^2)*(obj.mc + obj.mw) + 2*obj.mc*obj.r*obj.l*cos(alpha + q(2)))*(dq(2)^2);
        end

        function potentialEng = V(obj, q, alpha)
            potentialEng = obj.mc*obj.g*(obj.r*(q(1) + q(2))*sin(alpha) + obj.l*cos(q(2))) + obj.mw*obj.g*obj.r*(q(1) + q(2))*sin(alpha);
        end
    end
end