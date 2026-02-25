clear; clc;

% System and PID
Kp = -340.549531;
Ki = -219.182160;
Kd = -22.472400;
Ts = 0.02;

% Plant
s = tf('s');
G_s = (-0.008639*s - 0.02164)/(s^2 + 1.695e-10*s + 1.66);

% Before PID (open-loop)
SSE_openloop = 1 - dcgain(G_s);  % For step input

% After PID (closed-loop)
C_s = Kp + Ki/s + Kd*s;
T_s = C_s * G_s / (1 + C_s * G_s);
SSE_closedloop = 1 - dcgain(T_s);

fprintf('=== Steady-State Error for Step Input ===\n');
fprintf('Open-loop (no PID):  %.4f (%.2f%%)\n', SSE_openloop, SSE_openloop*100);
fprintf('Closed-loop (with PID): %.6f (%.4f%%)\n', SSE_closedloop, SSE_closedloop*100);