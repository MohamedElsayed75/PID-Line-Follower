%% Verify and Clean up G(z)
clear; clc;

% Your discrete transfer function from ZOH
num = [0 -1.7630e-04 1.6766e-04];
den = [1 -1.9993 1.0000];
Gz = tf(num, den, 0.02);  % Ts = 0.02

fprintf('Your G(z):\n');
Gz

% Check poles
poles = pole(Gz);
fprintf('\nPoles of G(z):\n');
disp(poles);