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
%%SIMOUT 1
res = sim("motor_1.slx");
c_t = res.simout;
t   = res.tout;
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
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
                 %PART 2%
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
ts=4*Tm;
T=20*ts;
%WE KNOW THAT ts=4/zeta*omegan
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
dem_simp_sec_order = [1, 2*zeta*Wn, Wn^2];
simp_tf_sec_order=tf(num_simp_sec_order,dem_simp_sec_order); %%SIMP TF_SEC_ORDER
[c_t_simp_sec_order,t_simp_sec_Order]=step(R*simp_tf_sec_order,T);
disp(['ss_c_t_sec_order = ', num2str(c_t_sec_order(end))]);
disp(['ss_c_t_simp_sec_order = ', num2str(c_t_simp_sec_order(end))]);
figure(2);
plot(t_sec_order, c_t_sec_order, 'b', 'LineWidth', 2);       
hold on;
plot(t_simp_sec_Order, c_t_simp_sec_order, 'r--', 'LineWidth', 2);  
grid on;
legend('Simulink sec order', 'Simplified sec order');
xlabel('Time');
ylabel('c(t)');
[~, idx_sec_order] = max(c_t_sec_order); 
tp_simulink_sec_order = t_sec_order(idx_sec_order);

[~, idx_sec_order_simp] = max(c_t_simp_sec_order); 
tp_simplified_sec_order = t_simp_sec_Order(idx_sec_order_simp);

disp(['tp Simulink = ', num2str(tp_simulink_sec_order)]);
disp(['tp simplified = ', num2str(tp_simplified_sec_order)]);


%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%%%FOR U(t)
num_simp_sec_order_u=[Kp,Kp/Tm,0];
dem_simp_sec_order_u = [1,(1+Td*Km)/Tm,Kp*Km/Tm];
simp_tf_sec_order_u=tf(num_simp_sec_order_u,dem_simp_sec_order_u); %%SIMP TF_SEC_ORDER_U
[c_t_simp_sec_order_u,t_simp_sec_Order_u]=step(R*simp_tf_sec_order_u,T);
c_t_sec_order_u=res_PART2.simout2.Data;
t_sec_order_u=res_PART2.simout2.Time;
figure(3);
plot(t_sec_order_u, c_t_sec_order_u, 'b', 'LineWidth', 2);       
hold on;
plot(t_simp_sec_Order_u, c_t_simp_sec_order_u, 'r--', 'LineWidth', 2);  
grid on;
legend('Simulink sec order u', 'Simplified sec order u');
xlabel('Time');
ylabel('c(t)');
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
                 %PART 2% With saturation
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%WE KNOW THAT ts=4/zeta*omegan
set_param("Motor_1_PART_2_SAT", "StopTime", num2str(T));
res_PART2_SAT = sim("Motor_1_PART_2_SAT.slx");
c_t_sec_order_SAT = res_PART2_SAT.simout;
t_sec_order_SAT   = res_PART2_SAT.tout;
figure(4);
plot(t_sec_order, c_t_sec_order, 'b', 'LineWidth', 2);  
hold on;
plot(t_sec_order_SAT, c_t_sec_order_SAT, 'r--', 'LineWidth', 2);  
grid on;
legend('NON SAT', 'SAT');  
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%IAE%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
e_SAT = res_PART2_SAT.simout1.Data;
delta_t_SAT = diff(t_sec_order_SAT);
N_SAT = length(e_SAT);
IAE_SAT = sum(abs(e_SAT(1:N_SAT-1)) .* delta_t_SAT);
disp(['IAE_SAT = ', num2str(IAE_SAT)]);
e = res_PART2.simout1.Data;
delta_t = diff(t_sec_order);
N = length(e);
IAE = sum(abs(e(1:N-1)) .* delta_t);
disp(['IAE = ', num2str(IAE)]);
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

Kp_range = 1:0.5:40;
Td_range = 0.5:0.1:2;
IAE_matrix = zeros(length(Kp_range), length(Td_range));

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%COST FUNCTION%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%two cascaded loops%
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%intialize J_min 
assignin('base', 'Tm', Tm);
J_min = 10000000000000;

for i = 1:length(Kp_range)
    Kp = Kp_range(i);
    
    for j = 1:length(Td_range)
        Td = Td_range(j);

        assignin('base','Kp', Kp);
        assignin('base','Td', Td);
        res_loop = sim("Motor_1_PART_3_SAT_INPUT_R.slx");
        e_loop = res_loop.simout1.Data;
        u_loop = res_loop.simout2.Data;
        t_loop = res_loop.tout;
        delta_t_loop = diff(t_loop);
        N_loop = length(e_loop);
        IAE = sum(abs(e_loop(1:end-1)) .* delta_t_loop);
        IAU = sum(abs(u_loop(1:end-1)) .* delta_t_loop);
        J = IAE + 0.5 * IAU;
        IAE_matrix(i,j) = IAE;
        if J < J_min
            J_min = J;
            Kp_opt = Kp;
            Td_opt = Td;
        end
        disp(['J=',num2str(J)]);
    end
end
disp(['Kp_opt = ', num2str(Kp_opt)]);
disp(['Td_opt = ', num2str(Td_opt)]);
disp(['J_min = ', num2str(J_min)]);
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
