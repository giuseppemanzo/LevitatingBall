%% CALIBRAZIONE DIGITAL TWIN CON IDNLGREY / NLGREYEST (STEP 1: MECCANICA)
clear; clc; close all;

% 1. Costanti fisiche misurate sul banco
m      = 0.00045;  % Massa pallina: 0.45 g -> kg
D_tube = 0.0420;   % Diametro interno tubo: 42 mm -> m
d_ball = 0.0356;   % Diametro pallina: 35.6 mm -> m
H_tube = 0.580;    % Distanza sensore VL53L1X -> griglia fondo [m]
g      = 9.81;     % Gravità [m/s^2]

% Calcolo coefficiente aerodinamico equivalente con effetto bloccaggio tubo
rho_air = 1.225;
A_tube  = pi * (D_tube / 2)^2;
A_ball  = pi * (d_ball / 2)^2;
beta    = A_ball / A_tube;
Cd_eff  = 0.47 / ((1 - beta)^2);
bv      = 0.5 * rho_air * A_ball * Cd_eff; % ~0.0036 N*s^2/m^2

% Stime iniziali per i 3 parametri da identificare (coerenti con i test INA219)
Kv_init  = 8.0;    % Guadagno statico flusso [m/s] (equilibrio atteso a ~14% duty)
tau_init = 0.40;   % Costante di tempo ventola + colonna d'aria [s]
cv_init  = 0.005;  % Smorzamento viscoso / pareti [N*s/m]

% 2. Carica e prepara ID_TRAIN e ID_VAL (formato a 6 colonne con INA219)
file_train = 'ID_TRAIN100.log';
file_val   = 'ID_VAL100.log';
t_cut      = 4.0;  % Scarta il transitorio iniziale di decollo

[z_train, Ts] = carica_log_iddata(file_train, t_cut, []);
[z_val,   ~ ] = carica_log_iddata(file_val,   t_cut, Ts);

% 3. Costruisci il modello Grey-Box (3 stati, 3 parametri liberi, 4 costanti)
Order = [1 1 3]; % [Ny Nu Nx]
Parameters = { ...
    double(Kv_init), ...
    double(tau_init), ...
    double(cv_init), ...
    double(bv), ...
    double(m), ...
    double(g), ...
    double(H_tube) ...
};

v_eq_guess    = sqrt((m * g) / bv);
h0_guess      = H_tube - (z_train.OutputData(1) / 1000.0);
InitialStates = [v_eq_guess; h0_guess; 0.0];

nlgr = idnlgrey('tube_ode', Order, Parameters, InitialStates, 0);
setpar(nlgr, 'Name', {'Kv_norm', 'tau_q', 'cv', 'bv', 'm', 'g', 'H_tube'});

% Libera i 3 parametri da stimare
nlgr.Parameters(1).Fixed = false; nlgr.Parameters(1).Minimum = 0.5;   % Kv_norm
nlgr.Parameters(2).Fixed = false; nlgr.Parameters(2).Minimum = 0.02;  % tau_q
nlgr.Parameters(3).Fixed = false; nlgr.Parameters(3).Minimum = 0.0;   % cv

% Blocca le costanti fisiche note
nlgr.Parameters(4).Fixed = true; % bv
nlgr.Parameters(5).Fixed = true; % m
nlgr.Parameters(6).Fixed = true; % g
nlgr.Parameters(7).Fixed = true; % H_tube

% Stati iniziali liberi al momento del taglio
nlgr.InitialStates(1).Fixed = false; nlgr.InitialStates(1).Minimum = 0;
nlgr.InitialStates(2).Fixed = false;
nlgr.InitialStates(3).Fixed = false;

nlgr.SimulationOptions.Solver    = 'ode4';
nlgr.SimulationOptions.FixedStep = Ts;

% 4. Esegui la stima parametrica su ID_TRAIN
opt = nlgreyestOptions('Display', 'on', 'SearchMethod', 'lsqnonlin');
opt.SearchOptions.MaxIterations = 80;

fprintf('Avvio identificazione nlgreyest su %s (%d campioni, Ts = %.4f s)...\n', ...
    file_train, length(z_train.OutputData), Ts);
sys_est = nlgreyest(z_train, nlgr, opt);

% 5. Stampa e salva i parametri calibrati
Kv_cal  = sys_est.Parameters(1).Value;
tau_cal = sys_est.Parameters(2).Value;
cv_cal  = sys_est.Parameters(3).Value;

fprintf('\n================ PARAMETRI CALIBRATI ================\n');
fprintf('Kv_norm = %.5f  (iniziale: %.5f)\n', Kv_cal, Kv_init);
fprintf('tau_q   = %.5f  (iniziale: %.5f)\n', tau_cal, tau_init);
fprintf('cv      = %.5f  (iniziale: %.5f)\n', cv_cal, cv_init);
fprintf('bv      = %.6f  (fisso da geometria)\n', bv);
fprintf('m       = %.6f  [kg]\n', m);
fprintf('H_tube  = %.4f  [m]\n', H_tube);
fprintf('=====================================================\n\n');

save('parametri_identificati.mat', 'Kv_cal', 'tau_cal', 'cv_cal', 'bv', 'm', 'g', 'H_tube', 'Ts', 'sys_est');

% 6. Confronto su Training e su Validation (dati mai visti)
figure('Name', 'Step 1: Training vs Validation Grey-Box', 'Color', 'w', 'Position', [100 80 1150 720]);
subplot(2,1,1);
compare(z_train, sys_est);
grid on;
title('Fit su Dataset di Training (ID\_TRAIN100)');

subplot(2,1,2);
compare(z_val, sys_est);
grid on;
title('Generalizzazione su Dataset di Validazione (ID\_VAL100)');

%% --- Funzione locale di caricamento log a 6 colonne ---
function [z_out, Ts_out] = carica_log_iddata(filename, t_cut, Ts_ref)
    opts = detectImportOptions(filename, 'FileType', 'text', 'Delimiter', ',');
    opts.DataLines = [1 Inf];
    raw = readmatrix(filename, opts);

    valid_rows = all(~isnan(raw(:, 1:6)), 2);
    data = raw(valid_rows, 1:6);

    reset_idx = find(diff(data(:, 1)) < 0, 1, 'last');
    if ~isempty(reset_idx)
        data = data(reset_idx + 1 : end, :);
    end

    t_full    = (data(:, 1) - data(1, 1)) / 1000.0; % [s]
    dist_full = data(:, 3);                          % [mm]
    duty_full = data(:, 4) / 420000.0;               % [0 .. 1]

    idx  = t_full >= t_cut;
    t_id = t_full(idx) - t_full(find(idx, 1));
    u_id = duty_full(idx);
    y_id = dist_full(idx);

    if isempty(Ts_ref)
        Ts_out = round(mean(diff(t_id)), 4);
    else
        Ts_out = Ts_ref;
    end

    z_out = iddata(y_id, u_id, Ts_out, ...
        'InputName', 'Duty Cycle', 'InputUnit', '-', ...
        'OutputName', 'Distanza Sensore', 'OutputUnit', 'mm');
end