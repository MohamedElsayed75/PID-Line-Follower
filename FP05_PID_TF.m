clear; clc;

Kp = -340.549531;
Ki = -219.182160;
Kd = -22.472400;
Ts = 0.02;

s = tf('s');
C_s = Kp + Ki/s + Kd*s;

fprintf('S-domain PID:\n');
C_s


% Create discrete-time variable
z = tf('z', Ts);

% Digital PID transfer function (standard form)
C_z = Kp + Ki*Ts/(1 - z^-1) + Kd*(1 - z^-1)/Ts;

fprintf('Digital PID Transfer Function (Z-domain):\n');
C_z