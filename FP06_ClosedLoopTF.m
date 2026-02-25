clear; clc;

Kp = -340.549531;
Ki = -219.182160;
Kd = -22.472400;
Ts = 0.02;

% 1. Continuous (S-domain)
s = tf('s');
G_s = (-0.008639*s - 0.02164)/(s^2 + 1.695e-10*s + 1.66);
C_s = Kp + Ki/s + Kd*s;
T_s = C_s * G_s / (1 + C_s * G_s);

fprintf('T(s) = ');
T_s

% 2. Discrete (Z-domain)
z = tf('z', Ts);
G_z = c2d(G_s, Ts, 'zoh');
C_z = Kp + Ki*Ts/(1 - z^-1) + Kd*(1 - z^-1)/Ts;
T_z = C_z * G_z / (1 + C_z * G_z);

fprintf('T(z) = ');
T_z