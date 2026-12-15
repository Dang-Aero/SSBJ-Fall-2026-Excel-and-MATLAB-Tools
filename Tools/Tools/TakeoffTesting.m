clear; clc;

%% Takeoff Analysis
CLmax = 1.2;
S = 1510*0.0929; %m^2
wTO = 151000*4.44822; %N
T = 56000 * 4.44822; %N

mu = 0.035;
CD0 = 0.008;
k = 0.08;

V1 = V1Calc(wTO,S,CLmax);
s1 = groundrun(mu,k,V1,S,wTO,T,CD0);

s1_ft = s1 * 3.2808399; % in Feet (imperial units)

% -----------------------------------------------

%% Landing Analysis
j = 10;
V1_array = zeros(1, j);

w_emp = 65555 * 4.44822;
wL = linspace(w_emp, wTO, j);




for i = 1:j
approachspeed = V1approachcalc(wL(i),S,CLmax);
V1_array(i) = approachspeed * 1.94384;
end

%% Landing weight vs. landing speed
figure(Theme='light')
bar(wL, V1_array, 'DisplayName', 'Approach Speed')
hold on
xline(w_emp, '--', 'Empty Weight', 'LabelVerticalAlignment', 'bottom');
xline(wTO, '--', 'Full Weight', 'LabelVerticalAlignment', 'bottom');
hold off

xlabel('Aircraft Weight (N)');
ylabel('Approach Speed (knots)');
title('Approach Speed vs. Aircraft Weight');
legend('Location', 'best')
grid on

%%




function s1 = groundrun(mu,k,V1,S,w,T,CD0)


CLstar = mu / (2 * k);
g = 9.81;
rho = 1.225;

q = 1/2 * rho * V1^2;
D = q * S * (CD0 + k * CLstar^2);
F1 = T - D;
F0 = T - mu * w;

s1 =  w / (2*g) * (V1^2 / (F0-F1))*log(F0 / F1);
end

function V1 = V1Calc(w,S,CLmax)
rho = 1.225;
Vstall = sqrt(2*w/rho/S/CLmax);
V1 = 1.2*Vstall;
end

function V1approach = V1approachcalc(w,S,CLmax)
rho = 1.225;
Vstall = sqrt(2*w/rho/S/CLmax);
V1approach = 1.3*Vstall;
end
