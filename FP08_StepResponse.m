clear; clc; close all;

% System and PID
Kp = -340.549531;
Ki = -219.182160;
Kd = -22.472400;
Ts = 0.02;

% Z-domain plant
s = tf('s');
G_s = (-0.008639*s - 0.02164)/(s^2 + 1.695e-10*s + 1.66);
z = tf('z', Ts);
G_z = c2d(G_s, Ts, 'zoh');

% Before PID (open-loop in Z-domain)
fprintf('=== Open-loop Step Response (Z-domain) ===\n');
stepinfo(G_z)

% After PID (closed-loop in Z-domain)
C_z = Kp + Ki*Ts/(1 - z^-1) + Kd*(1 - z^-1)/Ts;
T_z = C_z * G_z / (1 + C_z * G_z);

fprintf('\n=== Closed-loop Step Response (Z-domain) ===\n');
stepinfo(T_z)

% 1. Plot step responses
figure;
subplot(2,1,1);
step(G_z, 'r--', T_z, 'b-', 10);
legend('Open-loop (no PID)', 'Closed-loop (with PID)');
grid on;
title('Step Response in Z-domain');
ylabel('Amplitude');

% 2. Plot error signal
subplot(2,1,2);
% Error = Reference - Output
[y_open, t_open] = step(G_z, 10);
[y_closed, t_closed] = step(T_z, 10);

error_open = 1 - y_open;      % Reference = 1
error_closed = 1 - y_closed;  % Reference = 1

stairs(t_open, error_open, 'r--', 'LineWidth', 1.5);
hold on;
stairs(t_closed, error_closed, 'b-', 'LineWidth', 1.5);
grid on;
title('Error Signal (Reference - Output)');
xlabel('Time (s)');
ylabel('Error');
legend('Open-loop error', 'Closed-loop error');