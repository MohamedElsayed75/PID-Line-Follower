% Load both experiments
d1 = readtable("data.csv");
d2 = readtable("data2.csv");

% Convert from ms to seconds
t1 = d1.time_ms / 1000;
t2 = d2.time_ms / 1000;

u1 = d1.u;
y1 = d1.y;

u2 = d2.u;
y2 = d2.y;

Ts1 = mean(diff(t1));
Ts2 = mean(diff(t2));

data1 = iddata(y1, u1, Ts1);
data2 = iddata(y2, u2, Ts2);
data1 = detrend(data1);
data2 = detrend(data2);
data = merge(data1, data2);

sys = tfest(data, 2);
tf(sys)
