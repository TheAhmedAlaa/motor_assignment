function motor2
clc

global Ka;
global Kb;
global Ra;
global La;
global b;
global Tf;
global Ea;
global R;
global Kp;
global Td;

Ka = 1e-2;
Kb = 1e-1;
Ra = 1e-1;
La = 1e-2;
b = 5e-3;

Ea = 10;
Tf = 0.2;

% Km & Tm calculated in phase 1
Km = 6.6521;
Tm = 0.0334;

zeta = 0.5; ts = 4*Tm; wn = 4/(zetats);
Kp = (wn^2)(Tm/Km);
Td = (2*wn*zetaTm - 1)/Km;

tend = 20*Tm;
R = pi/2;

res1 = sim('Motor_p2', 'StopTime', num2str(tend));
c_t1 = res1.simout;
t1 = res1.tout;
f1 = figure;
plot(t1, c_t1, 'b --');grid
hold on

wd =  wnsqrt(1-zeta^2);
phi = acos(zeta)(180/pi);
sys_out = 1-(1/sqrt(1-zeta^2)).exp(-zetawnt1).sin(wdt1+phi);
plot(t1,sys_out,'Color', 'r');
legend('Exact', 'Simplified');

res2 = sim('Motor_p2_2', 'StopTime', num2str(tend));
c_t2 = res2.simout;
t2 = res2.tout;
f2 = figure;
plot(t2, c_t2, 'r');
grid
hold on
plot(t1, c_t1, 'b --')
legend('Exact', 'ExactSat')