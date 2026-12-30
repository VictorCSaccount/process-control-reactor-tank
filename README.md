# Process Control: Chemical Reactor and Water Tank

Modelling, identification and controller design for two processes, in MATLAB and Simulink. Course work at the Technical University of Cluj-Napoca, 2026.

## Tools

MATLAB, Simulink, Control System Toolbox, System Identification Toolbox, Model Predictive Control Toolbox

## Chemical reactor

A stirred tank reactor where the feed flow controls the concentration and the coolant controls the temperature.

- **Constant temperature:** PI control designed on the linear model and tested on the nonlinear one. When the feed valve saturates, the plain PI overshoots by 17.6 %. With anti-windup there is no overshoot.
- **Exothermic:** the script finds the operating point (339.4 K, 5.47 kmol/m³), linearises the model there and tunes both PI loops for an 80° phase margin.
- **Two loops at once:** relay tuning, and a decoupler that keeps the concentration and temperature loops from disturbing each other.

![Effect of anti-windup](images/isothermal-pi.png)

![Reactor control with and without decoupling](images/reactor-decoupling.png)

## Water tank

Level control on a simulated FESTO stand. A first-order model reproduces the simulated step response with a 98.9 % fit. It is the basis for the PI, cascade, disturbance compensation and predictive control designs.

![Identified model against the process](images/tank-identification.png)

## Run it

| File | What it does |
|---|---|
| `reactor/isothermal_pi.m` | Constant-temperature design and simulation |
| `reactor/exothermic_init.m` | Operating point, tuning and decoupling. Run it before opening the two reactor models |
| `water-tank/tank_init.m` | Tank identification and controller design. Comments are in Romanian |

**Victor-Samuel Cîmpean**
