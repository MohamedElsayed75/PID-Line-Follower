%% SIMPLE PID TUNER
clc; clear; close all;

%% 1. Define your plant (example: mass-spring-damper)
G = tf([0 -0.0086 -0.0216], [1 1.6953e-10 1.6601]);  % Replace with your plant

%% 2. Ziegler-Nichols Tuning
Ku = 0;
Tu = 0;

for K_test = 0.1:0.1:10
    C_test = pid(K_test, 0, 0);
    sys_test = feedback(C_test*G, 1);
    t = 0:0.01:20;
    y = step(sys_test, t);
    
    % Check for oscillations
    if max(y) > 1.5 && min(y) < 0.5
        Ku = K_test;
        [pks, locs] = findpeaks(y);
        if length(locs) > 2
            Tu = mean(diff(t(locs)));
            break;
        end
    end
end

fprintf('Ultimate Gain Ku = %.2f\n', Ku);
fprintf('Oscillation Period Tu = %.2f\n', Tu);

%% 3. Calculate PID gains
if Ku > 0
    Kp = 0.6 * Ku;
    Ti = Tu / 2;
    Td = Tu / 8;
    Ki = Kp / Ti;
    Kd = Kp * Td;
    
    fprintf('\nZiegler-Nichols PID:\n');
    fprintf('Kp = %.2f\n', Kp);
    fprintf('Ki = %.2f\n', Ki);
    fprintf('Kd = %.2f\n', Kd);
else
    fprintf('No oscillations found. Using conservative gains.\n');
    Kp = 1;
    Ki = 0.5;
    Kd = 0.1;
end

%% 4. Create PID controller
C = pid(Kp, Ki, Kd);
sys_cl = feedback(C*G, 1);

%% 5. Calculate Transient Stats
[y, t] = step(sys_cl, 10);
info = stepinfo(sys_cl);

% Steady-state error (for unit step)
ss_val = y(end);
SSE = abs(1 - ss_val) * 100;  % Percentage

% Rise time (10% to 90%)
t10 = interp1(y, t, 0.1);
t90 = interp1(y, t, 0.9);
rise_time = t90 - t10;

% Settling time (within 2% of final)
final_val = ss_val;
idx = find(abs(y - final_val) > 0.02 * final_val, 1, 'last');
if isempty(idx)
    settling_time = 0;
else
    settling_time = t(idx);
end

%% 6. Display Results
fprintf('\n======= TRANSIENT RESPONSE STATS =======\n');
fprintf('Overshoot        : %.1f %%\n', info.Overshoot);
fprintf('Rise Time        : %.3f s\n', rise_time);
fprintf('Settling Time    : %.3f s (2%%)\n', settling_time);
fprintf('Steady-State Error: %.2f %%\n', SSE);
fprintf('Peak Value       : %.3f\n', max(y));
fprintf('Peak Time        : %.3f s\n', info.PeakTime);
fprintf('=========================================\n');

%% 7. Simple Plots
figure('Position', [100 100 900 350]);

% Step response with markers
subplot(1,2,1);
plot(t, y, 'b-', 'LineWidth', 2);
hold on;

% Mark key points
plot(t10, 0.1, 'ro', 'MarkerSize', 8, 'MarkerFaceColor', 'r');
plot(t90, 0.9, 'ro', 'MarkerSize', 8, 'MarkerFaceColor', 'r');
if info.Overshoot > 0
    plot(info.PeakTime, max(y), 'go', 'MarkerSize', 8, 'MarkerFaceColor', 'g');
end
plot([settling_time, settling_time], [0, max(y)], 'r--', 'LineWidth', 1);
plot([0, t(end)], [ss_val, ss_val], 'k--', 'LineWidth', 1);

grid on; xlabel('Time (s)'); ylabel('Output');
title(sprintf('Step Response (Kp=%.2f, Ki=%.2f, Kd=%.2f)', Kp, Ki, Kd));
legend('Response', 'Rise Time Points', 'Peak', 'Settling', 'Steady-State', 'Location', 'best');


%% 8. Show margins
figure('Position', [100 500 400 300]);
margin(C*G);
title('Open-loop Stability Margins');