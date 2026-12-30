%% Exothermic CSTR with cooling: operating point and linear model
% Run this before opening the Simulink models in this folder.
clear

rcp = 2093;  V = 10;                            % [kJ/(m^3 K)], [m^3]
k0  = 34930800;  EdR = 49584/8.32;              % kinetics [1/h], [K]
mdH = 24953;                                    % heat of reaction [kJ/kmol]
d   = (4*V/pi)^(1/3);  At = pi*(d^2/4 + d^2);   % cooled area [m^2]
kT  = 3*293;  hA = kT*At;                       % heat transfer [kJ/(h K)]
q   = 10;  ci = 10;  Ti = 38 + 273;  Tri = Ti;  % feed and coolant

%% Steady states: heat removed = heat generated
k   = @(T) k0*exp(-EdR./T);
css = @(T) q*ci./(q + V*k(T));
gap = @(T) rcp*q*(T - Ti) + hA*(T - Tri) - mdH*V*k(T).*css(T);
Tv  = 270:0.1:450;  g = gap(Tv);
idx = find(g(1:end-1).*g(2:end) < 0);
Tss = arrayfun(@(i) fzero(gap, Tv([i i+1])), idx);
T0  = Tss(ceil(end/2));                         % middle one if there are three
c0  = css(T0);
fprintf('%d steady state(s); T0 = %.3f K, c0 = %.4f kmol/m^3\n', numel(Tss), T0, c0)

%% Linear model: states [c T], inputs [q ci Ti Tr]
kk = k(T0);  dk = kk*EdR*c0/T0^2;
A = [-q/V - kk,     -dk;
     mdH/rcp*kk,    -q/V - hA/(rcp*V) + mdH/rcp*dk];
B = [(ci - c0)/V, q/V, 0,   0;
     (Ti - T0)/V, 0,   q/V, hA/(rcp*V)];
C = eye(2);  D = zeros(2, 4);
G = ss(A, B, C, D, 'InputName', {'q','ci','Ti','Tr'}, 'OutputName', {'c','T'});
disp('Poles [1/h]:'), disp(pole(G))

%% PI tuning for an 80 deg phase margin: Tr -> T and q -> c
[kp_T, taui_T] = piPhaseMargin(G('T','Tr'), 80);
[kp_c, taui_c] = piPhaseMargin(G('c','q'),  80);
fprintf('PI temperature:   Kp = %.2f, Ti = %.2f h\n', kp_T, taui_T)
fprintf('PI concentration: Kp = %.2f, Ti = %.2f h\n', kp_c, taui_c)

%% Relay test results (Ziegler-Nichols), used in RCCA_neliniar_releu
ku  = 4*4/(pi*0.35);  tu  = 0.8;                % concentration loop
tku = 4*10/(pi*4);    ttu = 1.6;                % temperature loop
kreg  = 0.6*ku;   tireg  = 0.5*tu;   tdreg  = 0.125*tu;
tkreg = 0.6*tku;  ttireg = 0.5*ttu;  ttdreg = 0.125*ttu;

%% Decoupling between the two loops
Gt  = tf(G);
D12 = minreal(-Gt('c','Tr')/Gt('c','q'), 1e-4); % removes Tr -> c
D21 = minreal(-Gt('T','q')/Gt('T','Tr'), 1e-4); % removes q -> T

%% Remaining constants used by the models
Tr = Tri;  Tr0 = 25 + 273;  Vm = 3;  ror = 1000;  cpr = 3.8;
c_stab = c0;  T_stab = T0;

function [kp, ti] = piPhaseMargin(H, pm)
    w  = logspace(-2, 2, 10000);
    h  = squeeze(freqresp(H, w)).';
    [~, i] = min(abs(rad2deg(angle(h)) - (-180 + pm + 15)));
    kp = 1/abs(h(i));  ti = 4/w(i);
end
