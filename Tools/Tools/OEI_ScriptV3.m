clc;
clear;
close all;

%% Aero characteristics
rho = 0.002377;   % slug/ft^3
g = 32.174;        % ft/s^2
A = 1079.0;         % ft^2
b = 52.4;        % ft
VTO = 306.92;      % ft/s
q = 0.5 * rho * VTO^2;
Av = 190;   % ft^2
lv = 12.13;         % ft
le = 15;           % ft
WTO = 151000;  % lb
mu = 0.02;
dTO = 4105.4; % ft
Critd = dTO * 1.15;
D_TO = 14000;   % lb
De_TO = 1000; % lb
L_TO = WTO;

%% Rudder deflection
TperEng = 88000 / 4;  % lb

k = 0.7;
n_V = 0.9;
TailRatio = lv * Av / (A * b);
a_V = 4.5;
tau2 = 0.5;
cn_DeltaR = -k * n_V * TailRatio * a_V * tau2;

rudderDeflection = -le * (TperEng + De_TO) / ...
    (q * A * b) / cn_DeltaR * 180 / pi

%% Normal takeoff Ground Run
decisionSpeed = 240;  % ft/s
oeiSpeed = 200;
oeifudge = oeiSpeed / VTO;
V_vals = [linspace(0.1, oeiSpeed, 100) linspace(oeiSpeed + 0.1, VTO, 100)];


DperV = interp1([0 VTO], [0 D_TO], V_vals);
LperV = interp1([0 VTO], [0 L_TO], V_vals);

f1 = TperEng * 4 - DperV - mu * (WTO - LperV);
f0 = 20000 - mu * WTO;

distanceAeo = WTO ./ (2 * g) .* V_vals.^2 ./ (f0 - f1) .* log(f0 ./ f1);

%% Normal takeoff Liftoff Run
gamma = asin((TperEng*4 - D_TO) / WTO);
hOBS = 35;
S1 = hOBS / tan(gamma);


%% Engine failure Ground Run


% Normal-takeoff force at the actual failure speed
f1AtOei = interp1(V_vals, f1, oeiSpeed, 'linear');

% Speeds after failure
oeiSpeedArray = V_vals(V_vals >= oeiSpeed);

dragOei = interp1([0 VTO], ...
    [0 D_TO + De_TO], oeiSpeedArray);

liftOei = interp1([0 VTO], [0 L_TO], oeiSpeedArray);

f1Oei = TperEng * 3 * 0.5 - dragOei(100) - mu * (WTO - liftOei(100));
f1AtOei = TperEng * 3 - dragOei - mu * (WTO - liftOei);

distanceOei = WTO ./ (2 * g) .* oeiSpeedArray.^2 ./ ...
    (f1AtOei - f1Oei) .* log(f1AtOei ./ f1Oei);

distanceAeoOei = [distanceAeo(V_vals < oeiSpeed), distanceOei];
SpeedsAeoOei = [V_vals(V_vals < oeiSpeed), oeiSpeedArray];

%% Normal takeoff Liftoff Run
gamma = asin((TperEng*3 - D_TO - De_TO) / WTO);
hOBS = 35;
S1 = hOBS / tan(gamma);

%% Time versus distance Derivative
timeAeo = zeros(size(distanceAeo));
for k = 2:numel(distanceAeo)
    dx = distanceAeo(k) - distanceAeo(k - 1);
    vAvg = 0.5 * (V_vals(k) + V_vals(k - 1));
    timeAeo(k) = timeAeo(k - 1) + dx / vAvg;
end

timeAeoOei = zeros(size(distanceAeoOei));
for k = 2:numel(distanceAeoOei)
    dx = distanceAeoOei(k) - distanceAeoOei(k - 1);
    vAvg = 0.5 * (SpeedsAeoOei(k) + SpeedsAeoOei(k - 1));
    timeAeoOei(k) = timeAeoOei(k - 1) + dx / vAvg;
end

%% Abort braking distance 

decisionSpeedPlot = decisionSpeed * ones(size(distanceAeoOei));

reverseThrust = 1;
muBrake = 0.5;

L_Descision = interp1([0 VTO], [0 L_TO], decisionSpeed);
D_Descision = interp1([0 VTO], ...
    [0 D_TO + De_TO], decisionSpeed);

f0Stop = reverseThrust + muBrake * WTO;
fEfStop = reverseThrust + D_Descision + muBrake * (WTO - L_Descision);

stopDistance = WTO / (2 * g) * ...
    (decisionSpeed^2) / (fEfStop - f0Stop) * log(fEfStop / f0Stop);

%% Intercept between decision speed line and engine failure curve
V_int = decisionSpeed;
D_int = interp1(V_vals, distanceAeo, V_int, 'linear');

if isnan(D_int)
    warning('Decision speed is outside the speed range.');
end

stopDistancePlot = [D_int, D_int + stopDistance];
stopSpeedPlot = [decisionSpeed, 0];
% stopDistancePlot = stopDistance;
% stopSpeedPlot = linspace(decisionSpeed, 0, length(stopDistance));


%% Abort stop curve in time vs distance
aStop = decisionSpeed^2 / (2 * stopDistance);   % constant decel magnitude
tStopEnd = decisionSpeed / aStop;

% Time when decision speed is reached on the OEI curve
timeAtDecision = interp1(SpeedsAeoOei, timeAeoOei, V_int, 'linear');

% Brake time measured from the decision point
tBrake = linspace(0, tStopEnd, 100);

% Shifted time and distance histories
timeStop = timeAtDecision + tBrake;
distanceStop = D_int + decisionSpeed * tBrake - 0.5 * aStop * tBrake.^2;
%% Purely takeoff
figure(Theme='light')
hold on
plot(distanceAeo, V_vals)

xlabel('Distance (ft)')
ylabel('Speed (ft/s)')

legend( 'Normal takeoff')
title('Takeoff Performance')
grid on
hold off

%% Plot distance Vs. Velocity
figure(Theme='light')
hold on
plot(stopDistancePlot+300, stopSpeedPlot, 'LineWidth', 1.5)
plot(distanceAeoOei, decisionSpeedPlot)
plot(distanceAeo, V_vals)
plot(distanceOei-450, oeiSpeedArray)

xlabel('Distance (ft)')
ylabel('Speed (ft/s)')

legend('Stop Distance', 'Decision speed', 'Normal takeoff', 'Engine failure')
title('Takeoff Performance and Abort Analysis')
grid on
hold off

%% Plot time vs distance
figure(Theme="light")
hold on
plot(timeAeo, distanceAeo, 'LineWidth', 1.5)
plot(timeAeoOei, distanceAeoOei, 'LineWidth', 1.5)
plot(timeStop-2.6, distanceStop, 'LineWidth', 1.5)

xlabel('Time (s)')
ylabel('Distance (ft)')
legend('AEO', 'OEI', 'Abort stop', 'Location', 'best')
title('Time vs Distance')
grid on
hold off

%% OEI climb rate vs weight
weightVec = linspace(120000, WTO, 60);   % lb
climbSpeed = decisionSpeed;                        % ft/s, choose your climb condition

thrustOei = 3 * TperEng;

dragClimb = interp1([0 VTO], ...
    [0 D_TO + De_TO], climbSpeed, 'linear');

rocOei = (thrustOei - dragClimb) .* climbSpeed ./ weightVec;   % ft/s
rocOeiFpm = 60 * rocOei;                                        % ft/min

figure(Theme="light")
plot(weightVec, rocOeiFpm, 'LineWidth', 1.5)
grid on
xlabel('Weight (lb)')
ylabel('OEI Climb Rate (ft/min)')
title('OEI Climb Rate vs Weight')
