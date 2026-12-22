classdef classDiscreteLQRcontrol < handle
    % Properties contains all of the parameters for the DC motor class
    properties
        controlMode
        T
        A
        B
        C_r
        D_r
        A_int
        B_int
        Q
        R
        N
        K
        N_x
        N_u
        y_ref
        A_z
        B_z
        z
    end

    % Methods contain functions related to the DC motor
    methods
        
        function status = controlInit_regulation(obj, A, B, Q, R, N, T)
            obj.A = A;
            obj.B = B;
            obj.Q = Q;
            obj.R = R;
            obj.N = N;
            obj.T = T;
            obj.controlMode = 'Regulation';
            status = 0;

            [obj.K,~,~] = lqrd(A, B, Q, R, N, T);
        end

        function u = control(obj, x)
            switch obj.controlMode
                % Regulation only control
                case 'Regulation'
                    % disp('x')
                    % disp(x)
                    % disp('K')
                    % disp(obj.K)
                    u = -obj.K*x;
                % Integral control
                case 'Integrator'
                    % Concatenate state vector with integrator state
                    state = [x; obj.z];
                    % Compute control signal
                    u = -obj.K*state;
                    % Update integrator state for next iteration
                    obj.z = obj.z + obj.T*obj.C_r*x + obj.T*obj.D_r*u;
                % Reference feed-forward control
                case 'Reference'
                    % Compute feed-forward terms u_star and x_star
                    uStar = obj.N_u*obj.y_ref;
                    xStar = obj.N_x*obj.y_ref;
                    % Compute control value
                    u = uStar - obj.K*(x-xStar);
                case 'Reference_integrator'
                    % Compute feed-forward terms u_star and x_star
                    uStar = obj.N_u*obj.y_ref;
                    xStar = obj.N_x*obj.y_ref;
                    % Compute control value
                    u = uStar - obj.K*[(x-xStar); obj.z];
                % Default case if control is un-initialised
                otherwise
                    u = 0;
            end
        end

        function controlInit_integrator(obj,A,B,C_r,D_r,Q,R,N,T)
            % Store properties
            obj.A = A;
            obj.B = B;
            obj.C_r = C_r;
            obj.D_r = D_r;
            obj.Q = Q;
            obj.R = R;
            obj.N = N;
            obj.T = T;

            % Construct continuous-time augmented A B matrices with integrator
            obj.A_int = [A zeros(4,1);
                         C_r 0];
            obj.B_int = [B; D_r];

            % Define the descrete-time integrator update matricies using an Euler
            % discretisation. ie. Matrices that satisfy:
            % z_(k+1) = A_z*[x_k-x_star; z_k] + B_z*u_k

            obj.A_z = [T*C_r 1];
            obj.B_z = T*D_r;
            % Compute optimal control gain
            [obj.K,~,~] = lqrd(obj.A_int, obj.B_int, Q, R, N, T);

            disp(obj.A_z)
            disp(obj.K)

            % Initialise integrator
            obj.z = 0;
            % Update indicator
            obj.controlMode = 'Integrator';
        end

        function controlInit_reference(obj,A,B,C_r,D_r,Q,R,N,T,y_ref)
            % Store properties
            obj.A = A;
            obj.B = B;
            obj.C_r = C_r;
            obj.D_r = D_r;
            obj.Q = Q;
            obj.R = R;
            obj.N = N;
            obj.T = T;
            obj.y_ref = y_ref;

            % Construct N vector and extract feed-forward gains Nx, Nu
            N_feedforward = [A B;
                             C_r D_r]\[zeros(4,1); 1];
            obj.N_x = N_feedforward(1:4);
            obj.N_u = N_feedforward(5);

            % Compute optimal control gain
            obj.K = lqr(A,B,Q,R);

            % Update indicator
            obj.controlMode = 'Reference';
        end

        function controlInit_reference_integrator(obj,A,B,C_r,D_r,Q,R,N,T,y_ref)
            % Store properties
            obj.A = A;
            obj.B = B;
            obj.C_r = C_r;
            obj.D_r = D_r;
            obj.Q = Q;
            obj.R = R;
            obj.N = N;
            obj.T = T;
            obj.y_ref = y_ref;

            % Construct Nff vector and extract feed-forward gains Nx, Nu
            N_feedforward = [A B;
                             C_r D_r]\[zeros(3,1); 1];
            obj.N_x = N_feedforward(1:3);
            obj.N_u = N_feedforward(4);

            % Construct continuous-time augmented A B matrices with integrator
            obj.A_int = [A zeros(3,1);
                         C_r 0];
            obj.B_int = [B; D_r];

            % Define the descrete-time integrator update matricies using an Euler
            % discretisation. ie. Matrices that satisfy:
            % z_(k+1) = A_z*[x_k-x_star; z_k] + B_z*u_k
            obj.A_z = [T*C_r 1];
            obj.B_z = T*D_r;

            % Compute optimal control gain
            obj.K = lqr(obj.A_int,obj.B_int,Q,R);
            
            format long
            disp(obj.A_z)
            disp(obj.K)

            % Initialise integrator
            obj.z = 0;

            % Update indicator
            obj.controlMode = 'Reference_integrator';
        end
    end
end