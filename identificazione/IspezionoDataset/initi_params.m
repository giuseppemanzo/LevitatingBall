%% Parametri del Digital Twin - Levitating Ball
clear; clc;

% 1. Temporizzazione e geometria (dal firmware STM32)
Ts       = 0.0266;    % Periodo di campionamento TIM6 [s]
H_tube   = 0.50;      % Altezza totale del tubo [m] (500 mm)

% 2. Guadagni PID attuali (da main.c / pid.c)
Kp       = 0.0013;
Ki       = 0.000160;
Kd       = 0.00070;

% 3. Parametri fisici della pallina e dell'aria
m        = 0.00075;    % Massa pallina da ping-pong (0.01) polisti (0.00075)[kg]
g        = 9.81;      % Gravità [m/s^2]
%bv       = 9.202e-3;  % Coefficiente attrito aerodinamico 0.5*rho*Cd*A [kg/m]
%b        = 0.0;       % Attrito viscoso addizionale [N*s/m]

% 4. Parametri ventola e flusso
%tau_q    = 0.40;      % Costante di tempo ventola [s]
tau_a    = 0.04;      % Ritardo puro di attuazione [s]
%Kv_norm  = 4.50;      % Guadagno velocità aria [m/s]
Cv       = 0.0;     % Offset velocità aria [m/s]


% Parametri fisici calibrati dal dataset APRBS reale
% Parametri fisici calibrati su tubo a 6 fori (DATI5)
Kv_norm = 16.3250;   % Guadagno statico ventola [m/s]
tau_q   = 0.5898;    % Costante di tempo colonna d'aria + ventola [s]
bv      = 0.0018;    % Coefficiente drag aerodinamico (0.5 * rho * Cd * A) [N*s^2/m^2]
b      = 0.006;    % Smorzamento viscoso / attrito pareti tubo [N*s/m]

disp('Parametri caricati nel Workspace!');