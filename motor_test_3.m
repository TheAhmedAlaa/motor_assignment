function Motor_1PART_2
clc
close all
global Ka;
global Kb;
global Ra;
global La;
global b;
global Tf;
global Ea;
global R;
global Td;
global Kp;
global Tm;
global T;
global ts;
Ka = 1e-2;
Kb = 1e-1;
Ra = 1e-1;
La = 1e-2;
b  = 5e-3;
R=pi/2;
Ea = 10;
Tf = 0.2;
zeta=0.5;
Kp = 17.5122;
Td = 0.15034;
%%SIMOUT 1
Tm=0.034339;
Km=6.6517;
ts=4*Tm;
T=20*ts;
Wn=4/(zeta*ts);
Kp=(Wn^2*Tm)/Km;
Td=(2*zeta*Wn*Tm-1)/Km;
set_param("Motor_1_PART_2", "StopTime", num2str(T));
res_PART2 = sim("Motor_1_PART_2.slx");
c_t_sec_order = res_PART2.simout;
t_sec_order   = res_PART2.tout;
disp(['Kp = ', num2str(Kp)]);
disp(['Td = ', num2str(Td)]);

%NOW TO COMPARE BETWEEN 
%%Calcute MAX OVERSHOOT Time from simplified 
num_simp_sec_order=Km*Kp/Tm;

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

Kp_range = 1:2:40;
Td_range = 0.5:0.3:2;
IAE_matrix = zeros(length(Kp_range), length(Td_range));

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%COST FUNCTION%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%two cascaded loops%
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%intialize J_min 
assignin('base', 'Tm', Tm);
res_PART3_SAT= sim("Motor_1_PART_2_SAT.slx");
J_min=10000000000000;
for i = 1:length(Kp_range)
    Kp = Kp_range(i);
    for j = 1:length(Td_range)
        Td = Td_range(j);
        res_loop = sim("Motor_1_PART_2_SAT.slx");
        e_loop = res_loop.simout1.Data; 
        u_loop = res_loop.simout2.Data; 
        t_loop = res_loop.tout;
        delta_t_loop = diff(t_loop);
        N_loop = length(e_loop);
        IAE = sum(abs(e_loop(1:N_loop-1)) .* delta_t_loop);
        IAU = sum(abs(u_loop(1:N_loop-1)) .* delta_t_loop);
        J = IAE + 0.5 * IAU;
        % Compute IAE
        IAE_matrix(i,j) = sum(abs(e_loop(1:N_loop-1)) .* delta_t_loop);
        %%IF NEW J IS BETTER THEN WE STORE OLD VALUE
        assignin('base','Kp',Kp);
        assignin('base','Td',Td);
        if J < J_min
        J_min = J;
        Kp_opt = Kp;
        Td_opt = Td;
        end
    end
end

disp(['Kp_opt = ', num2str(Kp_opt)]);
disp(['Td_opt = ', num2str(Td_opt)]);
disp(['J_min = ', num2str(J_min)]); 
% 3D surface plot
[Kp_grid, Td_grid] = meshgrid(Kp_range, Td_range);
figure(7);
surf(Kp_grid, Td_grid, IAE_matrix.');
xlabel('Kp');
ylabel('Td');
zlabel('IAE');
title('3D Performance Surface: IAE vs Kp and Td');
shading interp;
colorbar;
grid on;

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%%%%%%%%%%%%%%%%%%%%%%%%SIMULATE USING OPTIMAL VALUES and input square wave %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
Kp=Kp_opt;
Td=Td_opt;
res_optimal = sim("Motor_1_PART_3_SAT_INPUT_SQUARE.slx");
c_t_sec_order_optimal = res_optimal.simout; 
t_optimal = res_optimal.tout;
figure(8);
plot(t_optimal, c_t_sec_order_optimal, 'b', 'LineWidth', 2);  
grid on;
legend('Simulink sec order input square wave optimized');
xlabel('Time');
ylabel('c(t)');
