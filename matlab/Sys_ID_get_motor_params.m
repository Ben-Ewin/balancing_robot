clear;
clc;

% % Remove any persistent serial connections
% if ~isempty(instrfind('Status', 'open'))
%     fclose(instrfind);
% end

% Create connections to STM32 with 115200 baud rate and 0.5 second timeout
stm_device = serialport('/dev/ttyACM0', 115200, 'Timeout', 0.5);

%% TIMING CONFIGURATION
% Define sampling parameters
sample_frequency = 200;
t_span = 10;              % Total duration (seconds)
N = sample_frequency*t_span + 1;                 % Number of samples
T_period = 1/sample_frequency; % Desired sampling period (seconds)

fprintf('Sampling Configuration:\n');
fprintf('  Total duration: %.2f seconds\n', t_span);
fprintf('  Number of samples: %d\n', N);
fprintf('  Target sampling period: %.4f seconds (%.2f Hz)\n', T_period, sample_frequency);
fprintf('Starting data acquisition...\n\n');

writeline(stm_device, "reset");
rxStr = readline(stm_device);

%% INITIALIZE DATA STRUCTURES
time = zeros(N,1);       % Actual timestamps
current = zeros(N,1);
velocity = zeros(N,1);
voltage_frequency = 1; % Hz
voltage_cmd = 12*sin(((2*pi)*voltage_frequency)*linspace(0, t_span, N)); % Pre-calculate voltage commands

% plot(linspace(0, t_span, N), voltage_cmd, 'b+-', 'LineWidth', 1.2, 'MarkerSize', 4)
% grid on
% xlabel('Time (s)')
% ylabel('Voltage (V)')

% Timing tracking variables
execution_times = zeros(N,1);  % Track execution time per iteration
timing_warnings = 0;            % Count timing violations

%% TIMED DATA ACQUISITION LOOP
start_time = tic;  % Start overall timer

for i = 1:N
    % Calculate target time for this iteration
    target_time = (i-1) * T_period;

    % Record actual start time for this iteration
    iter_start = toc(start_time);
    time(i) = iter_start;

    % Start timing this iteration's execution
    iter_tic = tic;

    % Send voltage command and read data
    volt_str = num2str(voltage_cmd(i));
    writeline(stm_device, "getMotorData " + volt_str);

    % Read in data from serial connection
    rxStr = readline(stm_device);

    % Separate string into parts
    separatedString = split(rxStr, ',');

    % Convert data to numbers and store in data structure
    current(i) = str2double(separatedString{1});
    velocity(i) = str2double(separatedString{2});

    % Record execution time for this iteration
    execution_times(i) = toc(iter_tic);

    % Calculate required delay to maintain timing
    elapsed = toc(start_time);
    next_target_time = i * T_period;
    delay_needed = next_target_time - elapsed;

    % Apply timing control (only if not the last iteration)
    if i < N
        if delay_needed > 0
            % Wait until next scheduled time
            pause(delay_needed);
        else
            % Execution took longer than sampling period
            timing_warnings = timing_warnings + 1;
            if timing_warnings <= 5  % Only show first 5 warnings
                fprintf('Warning: Iteration %d exceeded sampling period by %.4f seconds\n', ...
                        i, -delay_needed);
            end
        end
    end
end

writeline(stm_device, "getMotorData 0.0");

total_time = toc(start_time);

%% TIMING ANALYSIS
fprintf('\nData Acquisition Complete!\n');
fprintf('Timing Statistics:\n');
fprintf('  Total elapsed time: %.4f seconds\n', total_time);
fprintf('  Target total time: %.4f seconds\n', t_span);
fprintf('  Timing error: %.4f seconds (%.2f%%)\n', ...
        total_time - t_span, 100*(total_time - t_span)/t_span);
fprintf('  Average execution time per iteration: %.4f seconds\n', mean(execution_times));
fprintf('  Max execution time: %.4f seconds\n', max(execution_times));
fprintf('  Min execution time: %.4f seconds\n', min(execution_times));
fprintf('  Timing violations: %d out of %d iterations\n', timing_warnings, N);

% Calculate actual sampling periods
actual_periods = diff(time);
if ~isempty(actual_periods)
    fprintf('  Mean actual sampling period: %.4f seconds\n', mean(actual_periods));
    fprintf('  Std dev of sampling period: %.4f seconds\n', std(actual_periods));
end

%% PLOT RESULTS
figure('Name', 'STM32 Motor Data Acquisition', 'Position', [100, 100, 900, 700]);

subplot(4,1,1)
plot(time, voltage_cmd, 'b+-', 'LineWidth', 1.2, 'MarkerSize', 4)
grid on
xlabel('Time (s)')
ylabel('Voltage (V)')
title('Commanded Voltage')

subplot(4,1,2)
plot(time, current, 'r+-', 'LineWidth', 1.2, 'MarkerSize', 4)
grid on
xlabel('Time (s)')
ylabel('Current (A)')
title('Measured Current')

subplot(4,1,3)
plot(time, velocity, 'g+-', 'LineWidth', 1.2, 'MarkerSize', 4)
grid on
xlabel('Time (s)')
ylabel('Velocity (rad/s)')
title('Measured Velocity')

subplot(4,1,4)
if length(time) > 1
    plot(time(1:end-1), actual_periods*1000, 'k.-', 'LineWidth', 1, 'MarkerSize', 6)
    hold on
    yline(T_period*1000, 'r--', 'LineWidth', 1.5, 'Label', 'Target Period')
    hold off
    grid on
    xlabel('Time (s)')
    ylabel('Sampling Period (ms)')
    title('Actual Sampling Period vs Target')
    ylim([0, max(T_period*1.5*1000, max(actual_periods)*1000*1.1)])
end

data.time = time;
data.voltage = voltage_cmd';
data.current = current;
data.velocity = velocity;

if voltage_frequency == 1
    save('SYS_ID_motor_1Hz.mat', 'data');
elseif voltage_frequency == 2
    save('SYS_ID_motor_2Hz.mat', 'data');
end


%% CLOSE SERIAL CONNECTION
clear stm_device
disp('\nSerial connection closed.\n');
