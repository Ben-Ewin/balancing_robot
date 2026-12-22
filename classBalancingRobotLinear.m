classdef classBalancingRobotLinear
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

    % Methods contain functions related to the DC motor
    methods

        % Computes state derivatives given current states and inputs
        function dx = state_derivative(obj,x,T)
            dx = A(obj)*x + B(obj)*T;
        end
        
        function massMatLin = M(obj)
            m11 = obj.Jw + (obj.r^2)*(obj.mw + obj.mc);
            m12 = m11 + obj.mc*obj.r*obj.l;
            m22 = m11 + obj.Jc + obj.mc*(obj.l^2) + 2*obj.mc*obj.r*obj.l;
            massMatLin = [m11 m12;
                          m12 m22];
        end

        function potGradLin = K(obj)
            potGradLin = [0 0;
                          0 -obj.mc*obj.g*obj.l];
        end

        function dampingMatLin = D(obj)
            dampingMatLin = [obj.b_phi 0;
                                0 obj.b_theta];
        end

        function inputMatLin = G(~)
            inputMatLin = [1; 0];
        end

        function A_Lin = A(obj)
            % intermediates
            A_int_1 = -(M(obj)\K(obj));
            A_int_2 = -(M(obj)\D(obj));
            A_Lin = [zeros(2,2) eye(2);
                     A_int_1 A_int_2];
        end

        function B_Lin = B(obj)
            % intermediate
            B_int = M(obj)\obj.G;
            B_Lin = [zeros(2,1); B_int];
        end

        function A_vel_Lin = A_vel(obj)
            % array(down, across)
            A_lin = obj.A();
            A_vel_Lin = [A_lin(2:4,1:3)];
        end

        function B_vel_Lin = B_vel(obj)
            B_lin = obj.B();
            B_vel_Lin = [B_lin(2);
                         B_lin(3);
                         B_lin(4);];
        end

    end
end