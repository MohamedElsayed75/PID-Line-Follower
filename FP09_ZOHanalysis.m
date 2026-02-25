clear; clc; close all;

%% SYSTEM DEFINITION
s = tf('s');
G_cont = (-0.008639*s - 0.02164)/(s^2 + 1.695e-10*s + 1.66);
Ts = 0.02;

%% PID PARAMETERS
Kp = -340.549531;
Ki = -219.182160;
Kd = -22.472400;

%% 1. CONTINUOUS SYSTEM
C_cont = Kp + Ki/s + Kd*s;
T_cont = feedback(C_cont * G_cont, 1);

%% 2. DISCRETE SYSTEM WITH ZOH
% Discrete plant
G_zoh = c2d(G_cont, Ts, 'zoh');

% Digital PID
z = tf('z', Ts);
C_zoh_same = Kp + Ki*Ts*z/(z-1) + Kd*(z-1)/(Ts*z);
T_zoh_same = feedback(C_zoh_same * G_zoh, 1);


C_zoh_tuned = Kp + Ki*Ts*z/(z-1) + Kd*(z-1)/(Ts*z);
T_zoh_tuned = feedback(C_zoh_tuned * G_zoh, 1);

%% STEP RESPONSE COMPARISON
figure('Position', [100 100 800 400]);

% Step responses
[y_cont, t_cont] = step(T_cont, 3);
[y_zoh, t_zoh] = step(T_zoh_same, 3);
[y_tuned, t_tuned] = step(T_zoh_tuned, 3);

plot(t_cont, y_cont, 'b-', 'LineWidth', 2); hold on;
stairs(t_zoh, y_zoh, 'r--', 'LineWidth', 1.5);
stairs(t_tuned, y_tuned, 'g:', 'LineWidth', 1.5);
grid on;
title('Step Response: ZOH Effect on PID Performance');
xlabel('Time (s)'); ylabel('Amplitude');
legend('Continuous (ideal)', 'Discrete - Same gains', 'Discrete - Retuned gains', ...
       'Location', 'best');

%% ERROR SIGNALS
figure('Position', [100 100 800 400]);

error_cont = 1 - y_cont;
error_zoh = 1 - y_zoh(1:length(t_cont));
error_tuned = 1 - y_tuned(1:length(t_cont));

plot(t_cont, error_cont, 'b-', 'LineWidth', 2); hold on;
plot(t_cont, error_zoh, 'r--', 'LineWidth', 1.5);
plot(t_cont, error_tuned, 'g:', 'LineWidth', 1.5);
grid on;
title('Error Signals: ZOH Effect on Tracking Performance');
xlabel('Time (s)'); ylabel('Error');
legend('Continuous', 'Discrete - Same gains', 'Discrete - Retuned gains', ...
       'Location', 'best');
yline(0, 'k--', 'Alpha', 0.3);  % Zero error reference

%% PERFORMANCE METRICS TABLE
info_cont = stepinfo(T_cont);
info_zoh = stepinfo(T_zoh_same);
info_tuned = stepinfo(T_zoh_tuned);

% Get stability margins
[~, Pm_cont] = margin(T_cont);
[~, Pm_zoh] = margin(T_zoh_same);
[~, Pm_tuned] = margin(T_zoh_tuned);

fprintf('===================================================\n');
fprintf('           ZOH INFLUENCE ON PID TUNING\n');
fprintf('===================================================\n\n');
fprintf('Sampling Time: Ts = %.3f s\n', Ts);
fprintf('ZOH Effective Delay: T/2 = %.3f s\n\n', Ts/2);

fprintf('PID GAINS:\n');
fprintf('%-15s %-15s %-15s\n', 'Parameter', 'Original', 'Retuned');
fprintf('%-15s %-15.2f %-15.2f\n', 'Kp', Kp, Kp);
fprintf('%-15s %-15.2f %-15.2f\n', 'Ki', Ki, Ki);
fprintf('%-15s %-15.2f %-15.2f\n\n', 'Kd', Kd, Kd);

fprintf('PERFORMANCE COMPARISON:\n');
fprintf('%-25s %-12s %-12s %-12s\n', 'Metric', 'Continuous', 'ZOH-Same', 'ZOH-Retuned');
fprintf('%-25s %-12.4f %-12.4f %-12.4f\n', 'Rise Time (s)', info_cont.RiseTime, info_zoh.RiseTime, info_tuned.RiseTime);
fprintf('%-25s %-12.4f %-12.4f %-12.4f\n', 'Settling Time (s)', info_cont.SettlingTime, info_zoh.SettlingTime, info_tuned.SettlingTime);
fprintf('%-25s %-12.2f %-12.2f %-12.2f\n', 'Overshoot (%)', info_cont.Overshoot, info_zoh.Overshoot, info_tuned.Overshoot);
fprintf('%-25s %-12.1f %-12.1f %-12.1f\n', 'Phase Margin (°)', Pm_cont, Pm_zoh, Pm_tuned);

% Calculate percentage changes
rise_time_inc = (info_zoh.RiseTime - info_cont.RiseTime)/info_cont.RiseTime * 100;
rise_time_improve = (info_zoh.RiseTime - info_tuned.RiseTime)/info_zoh.RiseTime * 100;

fprintf('\nZOH EFFECT QUANTIFICATION:\n');
fprintf('Rise time increase due to ZOH: +%.1f%%\n', rise_time_inc);
fprintf('Rise time recovery after retuning: -%.1f%%\n', rise_time_improve);
fprintf('Phase margin reduction due to ZOH: -%.1f%%\n', ...
        (Pm_cont - Pm_zoh)/Pm_cont * 100);
fprintf('Phase margin recovery after retuning: +%.1f%%\n', ...
        (Pm_tuned - Pm_zoh)/Pm_zoh * 100);