clear; clc; close all;

%% --- Plant Definition (discrete) ---
Ts = 0.02;
num = [-0.0001763 0.0001677];
den = [1 -1.999 1];
G = tf(num, den, Ts);

%% --- Center of Search ---
Kp_center = -421.5213;
Ki_center = -182.6518;
Kd_center = -18.727;

% Search window (+-20%)
pct = 0.20;
Kp_range = Kp_center * [1-pct, 1+pct];
Ki_range = Ki_center * [1-pct, 1+pct];
Kd_range = Kd_center * [1-pct, 1+pct];

%% --- Optimization settings ---
episodes = 6000; 
w_rise = 1.0;     w_settle = 2.0;
w_over = 10.0;    w_sse = 50.0;

rng(0); 
best_cost = Inf;
best_params = [Kp_center, Ki_center, Kd_center];

%% --- Run search ---
for ep = 1:episodes
    Kp = rand_range(Kp_range);
    Ki = rand_range(Ki_range);
    Kd = rand_range(Kd_range);
    
    cost = pid_cost_weighted(Kp, Ki, Kd, G, Ts, w_rise, w_settle, w_over, w_sse);
    
    if cost < best_cost
        best_cost = cost;
        best_params = [Kp, Ki, Kd];
    end
end

%% --- Local refinement ---
refined = coordinate_descent_refine(best_params, G, Ts, ...
            w_rise, w_settle, w_over, w_sse, ...
            Kp_range, Ki_range, Kd_range);
        
Kp = refined(1); Ki = refined(2); Kd = refined(3);

%% --- Final evaluation and print results ---
C = pid(Kp, Ki, Kd, 'Ts', Ts, 'IFormula','Trapezoidal','DFormula','BackwardEuler');
T = feedback(C * G, 1);

% Get performance metrics
info = stepinfo(T);
final_value = dcgain(T);
SSE_perc = abs(1 - final_value) * 100;

% Print final results
fprintf('\n=========================================\n');
fprintf('           FINAL PID PARAMETERS          \n');
fprintf('=========================================\n');
fprintf('Kp = %.6f\n', Kp);
fprintf('Ki = %.6f\n', Ki);
fprintf('Kd = %.6f\n', Kd);
fprintf('\n');
fprintf('=========================================\n');
fprintf('          PERFORMANCE METRICS            \n');
fprintf('=========================================\n');
fprintf('Rise Time:        %.4f s\n', info.RiseTime);
fprintf('Settling Time:    %.4f s\n', info.SettlingTime);
fprintf('Overshoot:        %.2f %%\n', info.Overshoot);
fprintf('Steady-State Err: %.4f %%\n', SSE_perc);

%% --- Helper functions ---
function r = rand_range(R)
    r = R(1) + rand()*(R(2) - R(1));
end

function cost = pid_cost_weighted(Kp, Ki, Kd, G, Ts, w_rise, w_settle, w_over, w_sse)
    try
        C = pid(Kp, Ki, Kd, 'Ts', Ts, 'IFormula','Trapezoidal','DFormula','BackwardEuler');
        T = feedback(C * G, 1);
        [y, t] = step(T, 5);
        info = stepinfo(y, t);
        
        % Check stability
        p = pole(T);
        if any(abs(p) >= 1)
            cost = 1e6;
            return;
        end
        
        % Calculate weighted cost
        rise = info.RiseTime;
        settling = info.SettlingTime;
        overshoot = info.Overshoot;
        sse = abs(1 - y(end));
        
        cost = w_rise*normalize_val(rise, 0.001, 5) + ...
               w_settle*normalize_val(settling, 0.001, 10) + ...
               w_over*(overshoot/100) + w_sse*sse;
    catch
        cost = 1e6;
    end
end

function z = normalize_val(x, xmin, xmax)
    if x <= xmin
        z = 0;
    elseif x >= xmax
        z = 1;
    else
        z = (x - xmin) / (xmax - xmin);
    end
end

function best = coordinate_descent_refine(start_params, G, Ts, w_rise, w_settle, w_over, w_sse, Kp_bounds, Ki_bounds, Kd_bounds)
    cand = start_params;
    best_cost = pid_cost_weighted(cand(1), cand(2), cand(3), G, Ts, w_rise, w_settle, w_over, w_sse);
    step0 = [abs(cand(1))*0.05, abs(cand(2))*0.05, abs(cand(3))*0.05];
    
    for iter = 1:50
        step = step0 * (0.95^(iter-1));
        for i = 1:3
            for sign = [+1, -1]
                trial = cand;
                trial(i) = trial(i) + sign*step(i);
                
                if i == 1
                    trial(i) = min(max(trial(i), Kp_bounds(1)), Kp_bounds(2));
                elseif i == 2
                    trial(i) = min(max(trial(i), Ki_bounds(1)), Ki_bounds(2));
                else % i == 3
                    trial(i) = min(max(trial(i), Kd_bounds(1)), Kd_bounds(2));
                end
                
                c = pid_cost_weighted(trial(1), trial(2), trial(3), G, Ts, w_rise, w_settle, w_over, w_sse);
                if c < best_cost
                    best_cost = c;
                    cand = trial;
                end
            end
        end
    end
    best = cand;
end