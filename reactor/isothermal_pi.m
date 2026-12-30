%% Isothermal CSTR: PI control of the reactant concentration
% The controller is designed on the linear model and tested on the
% nonlinear one, with and without anti-windup.
clear

k0 = 34930800;  EdR = 49584/8.32;  T = 298;     % kinetics [1/h], [K], [K]
V  = 100;  q0 = 10;  ci0 = 10;                  % [m^3], [m^3/h], [kmol/m^3]
k  = k0*exp(-EdR/T);
c0 = q0*ci0/(q0 + V*k);                         % steady state

%% Linear model q -> c and PI tuning
Tp = V/(q0 + V*k);                              % time constant [h]
Kp_plant = (ci0 - c0)/(q0 + V*k);               % gain
fprintf('c0 = %.2f kmol/m^3, conversion = %.3f\n', c0, (ci0-c0)/ci0)
fprintf('H(s) = %.3f/(%.2f s + 1)\n', Kp_plant, Tp)

T0 = 0.1;                                       % closed-loop time constant [h]
Kc = Tp/(Kp_plant*T0);  Ti = Tp;
fprintf('PI: Kp = %.1f, Ti = %.2f h\n', Kc, Ti)

%% Nonlinear simulation: +30 % setpoint, then a +10 % feed disturbance
dt = 1e-3;  t = 0:dt:12;  uMin = 0;  uMax = 30; % feed flow limits [m^3/h]
ref = 1.3*c0*(t >= 0.5);  ref(t < 0.5) = c0;
ci  = ci0*(1 + 0.1*(t >= 8));
names = {'no anti-windup', 'clamping'};
c = zeros(2, numel(t));  q = c;
for m = 1:2
    x = c0;  I = 0;
    for n = 1:numel(t)
        e = ref(n) - x;
        v = q0 + Kc*e + I;
        u = min(max(v, uMin), uMax);
        saturating = (v ~= u) && sign(e) == sign(v - u);
        if m == 1 || ~saturating
            I = I + Kc/Ti*e*dt;
        end
        c(m,n) = x;  q(m,n) = u;
        x = x + dt*(u*(ci(n) - x)/V - k*x);
    end
    fprintf('%-15s overshoot %.1f %%\n', names{m}, 100*max(0, max(c(m,t<8) - ref(end)))/(ref(end)-c0))
end

f = figure('Color', 'w', 'Position', [100 100 1000 620]);
subplot(2,1,1); plot(t, ref, 'k--', t, c, 'LineWidth', 1.5); grid on
ylabel('c [kmol/m^3]'); legend(['setpoint', names], 'Location', 'southeast')
title('Isothermal reactor, nonlinear model')
subplot(2,1,2); set(gca, 'ColorOrderIndex', 2, 'NextPlot', 'add'); plot(t, q, 'LineWidth', 1.5); grid on; box on
xlabel('time [h]'); ylabel('feed flow [m^3/h]')
if isfolder('../images'), exportgraphics(f, '../images/isothermal-pi.png', 'Resolution', 130); end
