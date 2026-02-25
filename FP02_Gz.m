% Your continuous-time system
num = [0 -0.0086 -0.0216];
den = [1 1.6953e-10 1.6601];
G_continuous = tf(num, den);

% Discretize with ZOH, Ts = 0.02s
Ts = 0.02;
G_discrete_zoh = c2d(G_continuous, Ts, 'zoh');

% Display
fprintf('Discrete TF (ZOH):\n');
G_discrete_zoh

% TODO: Z transfrorm by hand

