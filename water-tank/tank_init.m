%% Proiect SCPC
% Standul FESTO

clear; close all


%% 
% Date personalizate



u0 =4.5000; % referinta de baza


A = 332.5;         % Suprafața bazinului [cm^2]
k = 0.025;         % Coeficient pierderi de sarcină
k1 = 0.624;        % Coeficient 1 pompă
k2 = -0.015;       % Coeficient 2 pompă
k3 = -0.0006;      % Coeficient 3 pompă
C = 5.7500;           % Coeficient evacuare robinet V112
 S = 332.5;

% Punctul de funcționare la u_a = 5V
h0 = 14.33;         % Nivel inițial [cm]
q0 = 21.77;         % Debit inițial [cm^3/s]

% Coeficienții pentru blocul Pompă (Ecuația 2.11)
k11 = k2^2 + 4*(k - k3)*k1;    % k11 = 0.08908
k12 = 8*(k - k3);              % k12 = 0.2848 (Gain-ul care se înmulțește cu h în Simulink)
k13 = 2*(k - k3);              % k13 = 0.0712

% Coeficient randament
keta = 8e-5;
%% 
% Identificarea sistemului

load('date_identificare_PI.mat');

t = time_PI;
u = id_command_data_PI;
y = h_tank_data_PI;

i1 = 1;      
i2 = 100;   
i3 = 967;   
i4 = 1000;  

u_0 = mean(u(i1:i2));
y_0 = mean(y(i1:i2));

u_st = mean(u(i3:i4));
y_st = mean(y(i3:i4));

K = (y_st - y_0) / (u_st - u_0)

y63 = 0.63 * (y_st - y_0) + y_0;
line63 = y63 * ones(size(t));

i5 = 100;  
i6 = 258;  

Ts = t(2) - t(1);
T = (i6 - i5) * Ts

Hp = tf(K, [T 1])

delta_u = u_st - u_0; 
u_sim = u_0 + delta_u * (t >= t(i5));

y_sim = lsim(Hp, u_sim - u_0, t) + y_0;

figure 
plot(t, u, 'b', 'LineWidth', 1.2);
hold on;
plot(t, y, 'r', 'LineWidth', 1.2);
plot(t, y_sim, '--g', 'LineWidth', 1.5);
plot(t, line63, ':k', 'LineWidth', 1);

plot(t(i5), u(i5), 'go', 'MarkerSize', 8, 'LineWidth', 2);
plot(t(i6), y(i6), 'ro', 'MarkerSize', 8, 'LineWidth', 2);

hold off;
legend('u', 'y', 'y\_sim', '63%');
xlabel('Timp [s]');
ylabel('Amplitudine');
title('Identificarea sistemului de ordin 1');
grid on;
%%

%% 
% testare

K_ech = K / 3; 

T_cl = T/ 4; % 40 secunde

P = T / (K_ech * T_cl);
I = 1 / (K_ech * T_cl);
Ti = P / I;
%% 
% Compensare


delta_h = (h0+2.5) - h0;          
delta_u = 5 - 4.5;             
delta_qi = 31.79 - q0; 

kp = delta_h / delta_u;                   
kpFF = delta_h / delta_qi;


k_compensare = kpFF / kp             

k_compensare = kpFF / kp
%% 
% Raspunsul cascada

t = time_PI;
q_flow =q_debit_data_PI;
i7 = 104; %stabilizare debit mic
i8 = 100; %start treapta
plot (t(i8:i7),q_flow(i8:i7))

K_1 = (q_flow(i7) - q_flow(i8)) / (u(i7) - u0)
q_1_63 = q_flow(i8)+ 0.63 * (q_flow(i7) - q_flow(i8))
t_1_63 = 100.847- 100;

H_p_cascada_mic = K_1*tf(1,[t_1_63 1])

tr1 = 4;     %timp impus                   
TO2 = tr1 / 4;                  


P2 = t_1_63 / (K_1 * TO2)          
I2 = 1 / (K_1 * TO2)          
%% 
% Idenitficare cascada mare

load('date_identificare_PI.mat');

t = time_cascada;
u = cascada_cmd_data;
y = cascada_y_data;

u_0 = q0;
u_st = u(end);

y_0 = y(1);
y_st = y(end);

delta_u = u_st - u_0;
delta_y = y_st - y_0;

K_cascada = delta_y / delta_u

y63 = 0.63 * (y_st - y_0) + y_0
i6 =440
T_cascada = t(i6) - t(1);

H_cascada = tf(K_cascada, [T_cascada 1])
y_sim = lsim(H_cascada, u - u_0, t) + y_0;

figure 
plot(t, y, 'r', 'LineWidth', 1.2);
hold on;
plot(t, y_sim, '--g', 'LineWidth', 1.5);
plot(t(i6), y(i6), 'ro', 'MarkerSize', 8, 'LineWidth', 2);
hold off;

legend('y\_cascadă', 'y\_sim', '63%');
xlabel('Timp [s]');
ylabel('Amplitudine');
title('Identificare buclă cascadă');
grid on;
%%

% 2. Proiectare regulator PI cascadă (cu compensare traductor 1/3)
T_cl = 40% T_cascada / 15 % ts = 116 -- confomr
K_ech_cascada = K_cascada/3 ;

P3 = T_cascada / (K_ech_cascada * T_cl);
I3 = 1 / (K_ech_cascada * T_cl);

Hr_cascada = minreal(tf([P3 I3], [1 0]))
%% 
% Idenitficare cu ARX 

load('date_identificare_PI.mat');

t = time_PI(:);
Ts = t(2) - t(1);
y0 = h0; % 

u = id_command_data_PI(:) - u0;
y = h_tank_data_PI(:) - y0;

data = iddata(y, u, Ts, 'Name', 'Bazin Festo');
data.InputName = {'Tensiune Pompa u'};
data.InputUnit = {'V'};
data.OutputName = {'Nivel Bazin h'};
data.OutputUnit = {'cm'};


na = 2; % 2 poli
nb = 1; % 1 sau 2
nk = 2;

model_arx = arx(data, [na nb nk]);

% 4. Validare vizuală
figure;
compare(data, model_arx);
grid on;
% Identificăm un model de proces cu 2 poli reali
model_proc = procest(data, 'P2D');

% Extragere funcție de transfer continuă
sys_c = tf(model_proc);
disp('Funcția de transfer cu poli reali:');
sys_c
step(sys_c)


% Afișare poli (vor fi garantați reali)

-1./pole(sys_c)

%% Model predictive control
Ts_mpc = 1;
mpcobj = mpc(sys_c, Ts_mpc);

% 3. Refaci configurările pe obiectul MPC
mpcobj.Model.Nominal.U = u0;   
mpcobj.Model.Nominal.Y = h0; 

mpcobj.PredictionHorizon = 40;  
mpcobj.ControlHorizon = 10;      

mpcobj.MV(1).Min = 0;
mpcobj.MV(1).Max = 10;
% MV.RateMin = -2; % Limitare rampă scădere (opțional)
% MV.RateMax = 2;  % Limitare rampă creștere (opțional)

mpcobj.Weights.ManipulatedVariables = 1;      
mpcobj.Weights.ManipulatedVariablesRate = 1;
mpcobj.Weights.OutputVariables = 20;     
mpcobj.Weights.ECR = 30;



 setoutdist(mpcobj, 'integrators');