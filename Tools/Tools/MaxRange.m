clc; clear; close all;

W0 = 151000 * .8; % lb
W1 = 73831; % lb
S = 1000; % ft^2
c = 1.2 / 3600; % 1/s
E = 7; 


% Velocity at 50,000ft at Mach 2
a50000 = 968.1; % ft/s, speed of sound at 50,000 ft
machNumber = 2;
VR = machNumber * a50000;

Rmax = VR / c * E * log(W0/W1) % ft
% Compute maximum endurance range using the specified weight change
RmaxMiles = Rmax / 5280;
fprintf('Maximum range: %.2f ft (%.2f miles)\n', Rmax, RmaxMiles);