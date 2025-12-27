function motor_test
clc

global Ka;
global Kb;
global Ra;
global La;
global b;
global Tf;
global Ea;

Ka = 1e-2;
Kb = 1e-1;
Ra = 1e-1;
La = 1e-2;
b  = 5e-3;

Ea = 10;
Tf = 0.2;

res = sim("motor_1.slx");
c_t = res.simout;
t   = res.tout;

%Km = output at time = inf
%Tm is the time constant
Km = (c_t(end))/10;%GAIN
[~, idx] = min(abs(c_t - 0.632*c_t(end)));
Tm = t(idx);  %Tm value
disp(['Tm = ', num2str(Tm)]);
disp(['Km = ', num2str(Km)]);
%DISPLAY TM KM
%NOW WE COMPARE BUT FIRST MAKE THE TF
num_simp=[Km];
dem_simp=[Tm 1];
simp_tf=tf(num_simp,dem_simp); %%SIMP TF
%now compare 
[c_t_simp,t_simp]=step(Ea*simp_tf);
disp(['ss_c_t = ', num2str(c_t(end))]);
disp(['ss_c_t_simp = ', num2str(c_t_simp(end))]);
figure(1);
plot(t, c_t, 'b', 'LineWidth', 2);       
hold on;
plot(t_simp, c_t_simp, 'r--', 'LineWidth', 2);  
grid on;
legend('Simulink', 'Simplified');
xlabel('Time');
ylabel('c(t)');
%%%%%%%%%%%%%%%%%%%%%%%%%%%
% PART 1
%%%%%%%%%%%%%%%%%%%%%%%%%%%


