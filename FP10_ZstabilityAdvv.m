clear; clc; close all;

% System
Ts = 0.02;
s = tf('s');
G_s = (-0.008639*s - 0.02164)/(s^2 + 1.695e-10*s + 1.66);

% Discrete plant
G_z = c2d(G_s, Ts, 'zoh');

% PID controller
Kp = -340.549531;
Ki = -219.182160;
Kd = -22.472400;

% discrete PID formula
z = tf('z', Ts);
C_z = Kp + Ki*Ts/(1 - z^-1) + Kd*(1 - z^-1)/Ts;


% Force Ts for safety
G_z.Ts = Ts;
C_z.Ts = Ts;

% Verify sampling times match
fprintf('Sampling times:\n');
fprintf('G_z Ts: %.4f\n', G_z.Ts);
fprintf('C_z Ts: %.4f\n', C_z.Ts);

% Open-loop and closed-loop
OL_z = C_z * G_z;
CL_z = feedback(OL_z, 1);

%% 1. Stability check with isstable()
fprintf('\n=== STABILITY ANALYSIS ===\n\n');
fprintf('1. Stability Check:\n');
fprintf('   Plant G(z):             %s\n', string(isstable(G_z)));
fprintf('   Controller C(z):        %s\n', string(isstable(C_z)));
fprintf('   Open-loop C(z)G(z):    %s\n', string(isstable(OL_z)));
fprintf('   Closed-loop T(z):      %s\n', string(isstable(CL_z)));

%% 2. Pole-zero analysis
fprintf('\n2. Pole-Zero Analysis:\n');

% Get poles and zeros
[p_G, z_G] = pzmap(G_z);
[p_C, z_C] = pzmap(C_z);
[p_CL, z_CL] = pzmap(CL_z);

fprintf('   Plant G(z):\n');
fprintf('     Poles:  '); 
for i = 1:length(p_G)
    fprintf('%.4f %+.4fi  ', real(p_G(i)), imag(p_G(i)));
end
fprintf('\n     Zeros:  ');
for i = 1:length(z_G)
    fprintf('%.4f %+.4fi  ', real(z_G(i)), imag(z_G(i)));
end
fprintf('\n     All poles inside unit circle? %s\n', string(all(abs(p_G) < 1)));

fprintf('\n   Controller C(z):\n');
fprintf('     Poles:  '); 
for i = 1:length(p_C)
    fprintf('%.4f %+.4fi  ', real(p_C(i)), imag(p_C(i)));
end
fprintf('\n     Zeros:  ');
for i = 1:length(z_C)
    fprintf('%.4f %+.4fi  ', real(z_C(i)), imag(z_C(i)));
end
fprintf('\n     All poles inside unit circle? %s\n', string(all(abs(p_C) < 1)));

fprintf('\n   Closed-loop T(z):\n');
fprintf('     Poles:  '); 
for i = 1:min(8, length(p_CL))
    fprintf('%.4f %+.4fi\n               ', real(p_CL(i)), imag(p_CL(i)));
end
if length(p_CL) > 8
    fprintf('... and %d more poles', length(p_CL)-8);
end
stability_margin = min(1 - abs(p_CL));
fprintf('\n     Stability margin = %.6f (min distance from unit circle)\n', stability_margin);

%% 3. Simple pole-zero plot (combined)
figure('Position', [100 100 800 800]);

% Unit circle
theta = 0:0.01:2*pi;
plot(cos(theta), sin(theta), 'k--', 'LineWidth', 0.5);
hold on;
grid on;

% Plot poles and zeros
plot(real(p_G), imag(p_G), 'bo', 'MarkerSize', 10, 'LineWidth', 2, 'DisplayName', 'Plant poles');
plot(real(z_G), imag(z_G), 'bx', 'MarkerSize', 10, 'LineWidth', 2, 'DisplayName', 'Plant zeros');
plot(real(p_C), imag(p_C), 'ro', 'MarkerSize', 10, 'LineWidth', 2, 'DisplayName', 'Controller poles');
plot(real(z_C), imag(z_C), 'rx', 'MarkerSize', 10, 'LineWidth', 2, 'DisplayName', 'Controller zeros');
plot(real(p_CL), imag(p_CL), 'g*', 'MarkerSize', 12, 'LineWidth', 2, 'DisplayName', 'Closed-loop poles');

xlim([-1.2 1.2]); ylim([-1.2 1.2]);
xlabel('Real'); ylabel('Imaginary');
title('Pole-Zero Map (Z-domain)');
legend('Location', 'best');

%% 4. Root Locus for Open-loop Plant (G(z) only)
figure;
rlocus(G_z);
hold on;
plot(cos(theta), sin(theta), 'k--', 'LineWidth', 2);
title('Root Locus of G(z) (Plant Only)');
grid on;

%% 5. Root Locus for Open-loop System C(z)G(z) (simplified)
figure;
rlocus(OL_z);
hold on;
plot(cos(theta), sin(theta), 'k--', 'LineWidth', 2);
title('Root Locus of C(z)G(z) (Open-loop System)');
grid on;

%% 6. Step response to see stability
figure;
step(CL_z, 5);
title('Closed-loop Step Response');
grid on;

%% 7. Stability summary
fprintf('\n=== STABILITY SUMMARY ===\n');
fprintf('Closed-loop stable: %s\n', string(isstable(CL_z)));
fprintf('All poles inside unit circle: %s\n', string(all(abs(p_CL) < 1)));
fprintf('Number of poles: %d\n', length(p_CL));
fprintf('Stable poles: %d\n', sum(abs(p_CL) < 1));
fprintf('Unstable poles: %d\n', sum(abs(p_CL) >= 1));
fprintf('Dominant pole magnitude: %.4f\n', max(abs(p_CL)));

if isstable(CL_z)
    fprintf('\n✓ SYSTEM IS STABLE ✓\n');
else
    fprintf('\n✗ SYSTEM IS UNSTABLE ✗\n');
    fprintf('Unstable poles:\n');
    for i = 1:length(p_CL)
        if abs(p_CL(i)) >= 1
            fprintf('  z = %.4f %+.4fi (|z| = %.4f)\n', real(p_CL(i)), imag(p_CL(i)), abs(p_CL(i)));
        end
    end
end