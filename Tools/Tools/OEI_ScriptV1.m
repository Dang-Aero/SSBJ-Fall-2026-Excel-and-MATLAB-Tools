clc; clear; close all;

% Aero Characteristics
airDensity = 0.001850; % slug/ft^3 at sea level
gravity = 32.174;        % ft/s^2
S = 1220;          % ft^2
b = 46.45;                 % ft
V_TO = 347;         % ft/s
c_bar = 32.36;               % ft
q = 0.5 * airDensity * V_TO^2;
b_v = 20;                     % ft
S_v = 260;                     % ft
r_1 = 14;   % Check this value
l_v = 15.39;                    % ft
l_eng = 4;
W_TO = 151000;                   % lb
Mu = 0.02;

% Calculate dynamic lift at takeoff
CL_Max = 1.6;
liftForce = q * S * CL_Max;

% OEI Characteristics
T_eng = 88000 / 4;  % lb
D_eng = 1000;          % lb


% Vertical-tail directional stability parameters

bv_2r1 = b_v / (2 * r_1);
k = 0.7;
n_v = 1;
V_2 = l_v * S_v / (S * c_bar);
a_v = 4.5;
tau_2 = 0.5;
cn_delta_r = -k*n_v*V_2*a_v*tau_2;

delta_r = -l_eng * (T_eng+D_eng) / (q*S*b) / cn_delta_r * 180 / pi;

% Different distances where the engine goes out
s = 3400;
x0 = s * 3 / 4;
x1 = s / 2; 
x2 = s / 3;
x3 = s / 4;
x4 = s / 5;
x = [s x0 x1 x2 x3 x4];

% Go or no Go calculation ft/s
V_EF_double = 1;   % Engine Failure Speed
V_1_double = 200;    % Speed Which the pilot decide to continue
V_R = 1;    % Rotation Speed
V_TO_OEI = 1;   % Speed at liftoff with one engine inoperative
V_TO = 347;   % Takeoff speed
V_OBS = 1;  % Speed over the obstacle
D = 5606;

stoppingdistance = 15000;


% Takeoff Distance
syms s
L_TO = CL_Max * 0.5 * airDensity * V_TO.^2*S;
F_1 = T_eng * 4 - D;
F_0 = T_eng * 4 - Mu * W_TO;
eq1 = s == W_TO / (2 * gravity) * V_TO.^2 / (F_0 - F_1) * log(F_0 / F_1);
vpasolve(eq1, s)


syms V_EF positive real
for i = 1:length(x)
L_EF = CL_Max * 0.5 * airDensity * V_EF.^2*S;
F_EF = T_eng * 3 - D - Mu * (W_TO - L_EF);
F_0 = T_eng * 4 - Mu * W_TO;
eq1 = x(i) == W_TO / (2 * gravity) * V_EF.^2 / (F_EF-F_0) * log(F_EF / F_0);
V_EF_double(i) = -vpasolve(eq1, V_EF);
end

% Decision to brake or go before v_1 is reached
if V_EF_double < V_1_double
    disp("Brake")
else
    disp("Hit The Gas!")
end

plot(x, V_EF_double)
xlabel('Engine-out distance, x (ft)');
ylabel('Engine failure speed, V_{EF} (ft/s)');
title('Engine Failure Speed vs. Failure Distance');
grid on;