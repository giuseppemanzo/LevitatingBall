%% valida_mil_chiuso.m
% Validazione Model-in-the-Loop (MIL) ad anello chiuso su ID_VAL100.log
% Coerente con Proposta di Tesi (Sez. 4, 9, 10) e modello identificato

clear; clc; close all;

model_name = 'DigitalTwin';
log_file   = 'ID_VAL100.log';

%% 1. Caricamento e pre-processing dataset di validazione
opts = detectImportOptions(log_file, 'FileType', 'text');
raw  = readmatrix(log_file, opts);

% Considera solo le 6 colonne valide ed elimina eventuali righe sporche/NaN
raw = raw(:, 1:6);
raw = raw(all(~isnan(raw), 2), :);

% Gestione reset del timestamp: mantieni il segmento monotono più lungo
resets = [0; find(diff(raw(:,1)) < 0); size(raw, 1)];
[~, best_seg] = max(diff(resets));
raw = raw(resets(best_seg)+1 : resets(best_seg+1), :);

t_real = (raw(:,1) - raw(1,1)) / 1000.0;     % [s]

% Garantisci timestamp strettamente crescenti per interp1
[t_real, idx_uniq] = unique(t_real, 'stable');
raw = raw(idx_uniq, :);

fprintf('Campioni validi caricati da %s: %d (durata: %.2f s)\n', ...
        log_file, length(t_real), t_real(end));

sp_real  = raw(:,2);                         % Setpoint [mm]
y_real   = raw(:,3);                         % Distanza misurata VL53L1X [mm]
u_real   = raw(:,4) / 420000.0;              % Duty cycle normalizzato [0, 1]
v_real   = raw(:,5) / 1000.0;                % Tensione bus INA219 [V]
i_real   = raw(:,6) / 1000.0;                % Corrente INA219 [A]
P_real   = v_real .* i_real;                 % Potenza elettrica reale [W]
%% 2. Parametri fisici, calibrati e del controllore (Base Workspace)
Ts       = 0.0266;        % Periodo di campionamento medio [s]
g        = 9.81;          % Accelerazione di gravità [m/s^2]

% Costanti geometriche e fisiche
m        = 0.000450;      % Massa pallina [kg]
H_tube   = 0.5800;        % Altezza tubo [m]
bv       = 0.003615;      % Coefficiente drag aerodinamico [N*s^2/m^2]

% Parametri identificati con nlgreyest
Kv_norm  = 8.29503;       % Guadagno velocità aria [m/s]
tau_q    = 0.39985;       % Costante di tempo ventola [s]0.39985
b        = 0.03415;       % Smorzamento viscoso lineare (cv_cal) [N*s/m] oppure 0.0045,0.03415
Cv       = 0.0;           % Offset velocità aria [m/s]
tau_a    = 1e-6;           % Ritardo attuazione nominale [s]

% Guadagni PID Embedded (STM32)
Kp       = 0.0013;
Ki       = 0.00016;
Kd       = 0.00070;
out_max  = 1.000;

% Condizione iniziale altezza pallina coerente con il primo campione reale
y0 = y_real(find(y_real > 50, 1, 'first'));
h0 = min(max(H_tube - y0/1000.0, 0.0), 0.48);
% Regressori modello energetico INA219: Phi = [1, u(k-1), u(k-1)*q(k), q(k)^3]
theta_P  = [-0.24170; 8.50051; -2.38496; -15.59058];

% Ingresso From Workspace per Simulink: [tempo, valore]
sp_sim   = [t_real, sp_real];
T_sim    = t_real(end);

%% 3. Esecuzione simulazione Simulink ad anello chiuso
load_system(model_name);
set_param(model_name, 'StopTime', num2str(T_sim));
simOut = sim(model_name);

% Recupero segnali simulati (gestisce sia out.y_sim che variabili dirette)
if isprop(simOut, 'y_sim')
    y_sim = simOut.y_sim(:);
else
    y_sim = evalin('base', 'y_sim');
end

has_u_q = false;
if isprop(simOut, 'duty_output') && isprop(simOut, 'q_flow')
    u_sim = simOut.duty_output(:);
    q_sim = simOut.q_flow(:);
    has_u_q = true;
elseif evalin('base', 'exist(''duty_output'', ''var'') && exist(''q_flow'', ''var'')')
    u_sim = evalin('base', 'duty_output'); u_sim = u_sim(:);
    q_sim = evalin('base', 'q_flow');      q_sim = q_sim(:);
    has_u_q = true;
end
% Allineamento temporale (griglia uniforme Ts)
t_grid  = (0:length(y_sim)-1)' * Ts;
y_ref_g = interp1(t_real, y_real,  t_grid, 'previous', 'extrap');
sp_g    = interp1(t_real, sp_real, t_grid, 'previous', 'extrap');
u_ref_g = interp1(t_real, u_real,  t_grid, 'previous', 'extrap');
P_ref_g = interp1(t_real, P_real,  t_grid, 'previous', 'extrap');

%% 4. Calcolo KPI di Validazione (Proposta Tesi Sez. 9)
err_pos   = y_ref_g - y_sim;
RMSE_h    = sqrt(mean(err_pos.^2));
IAE_h     = Ts * sum(abs(err_pos));
fit_NRMSE = 100 * (1 - norm(y_ref_g - y_sim) / norm(y_ref_g - mean(y_ref_g)));

% Calcolo solo a regime (escludendo transitorio iniziale 0-4 s)
idx_ss    = t_grid >= 4.0;
RMSE_ss   = sqrt(mean(err_pos(idx_ss).^2));
fit_ss    = 100 * (1 - norm(y_ref_g(idx_ss) - y_sim(idx_ss)) / ...
                       norm(y_ref_g(idx_ss) - mean(y_ref_g(idx_ss))));

fprintf('\n================ VALIDAZIONE MIL ANELLO CHIUSO ================\n');
fprintf('Fit NRMSE (intero esperimento 0-%.1f s) : %.2f %%\n', T_sim, fit_NRMSE);
fprintf('Fit NRMSE (escluso avvio > 4 s)          : %.2f %%\n', fit_ss);
fprintf('RMSE Posizione (totale / > 4 s)          : %.2f mm / %.2f mm\n', RMSE_h, RMSE_ss);
fprintf('IAE Posizione                            : %.2f mm*s\n', IAE_h);

if has_u_q
    u_sim = u_sim(:);
    q_sim = q_sim(:);
    u_prev = [u_sim(1); u_sim(1:end-1)];
    Phi_sim = [ones(size(u_sim)), u_prev, u_prev .* q_sim, q_sim.^3];
    P_sim   = max(Phi_sim * theta_P, 0);   % Potenza istantanea stimata [W]

    E_real  = Ts * sum(P_ref_g);           % Energia reale INA219 [J]
    E_sim   = Ts * sum(P_sim);             % Energia simulata MIL [J]
    err_E   = 100 * (E_sim - E_real) / E_real;
    Ru_real = sum(diff(u_ref_g).^2);
    Ru_sim  = sum(diff(u_sim).^2);

    fprintf('Energia Reale vs Simulata                : %.2f J vs %.2f J (err: %+.2f %%)\n', ...
            E_real, E_sim, err_E);
    fprintf('Sforzo di controllo R_u (Reale / Sim)    : %.4f / %.4f\n', Ru_real, Ru_sim);
end
fprintf('===============================================================\n');

%% 5. Grafici di confronto
figure('Name', 'Validazione MIL Anello Chiuso - ID_VAL100', 'Color', 'w', 'Position', [100 100 1100 750]);

subplot(3,1,1);
plot(t_grid, sp_g, 'k--', 'LineWidth', 1.1); hold on;
plot(t_grid, y_ref_g, 'Color', [0.35 0.35 0.35], 'LineWidth', 1.2);
plot(t_grid, y_sim, 'b', 'LineWidth', 1.4);
grid on; ylabel('Distanza [mm]');
title(sprintf('Tracking Posizione Anello Chiuso (Fit NRMSE = %.1f%% | RMSE = %.1f mm)', fit_NRMSE, RMSE_h));
legend('Setpoint', 'Reale (VL53L1X)', 'Simulato (Digital Twin)', 'Location', 'best');

subplot(3,1,2);
if has_u_q
    plot(t_grid, u_ref_g, 'Color', [0.35 0.35 0.35], 'LineWidth', 1.1); hold on;
    plot(t_grid, u_sim, 'r', 'LineWidth', 1.2);
    legend('Duty Reale (STM32)', 'Duty Simulato (PID\_Embedded)', 'Location', 'best');
else
    plot(t_grid, u_ref_g, 'Color', [0.35 0.35 0.35], 'LineWidth', 1.1);
    legend('Duty Reale (STM32)', 'Location', 'best');
end
grid on; ylabel('Duty Cycle [-]'); ylim([0 1.05]);
title('Confronto Comando PWM Normalizzato');

subplot(3,1,3);
if has_u_q
    plot(t_grid, cumsum(P_ref_g)*Ts, 'k', 'LineWidth', 1.4); hold on;
    plot(t_grid, cumsum(P_sim)*Ts, 'm--', 'LineWidth', 1.4);
    grid on; ylabel('Energia [J]'); xlabel('Tempo [s]');
    title(sprintf('Energia Cumulata Ventola (Reale: %.2f J vs MIL: %.2f J, Errore: %+.2f%%)', ...
                  E_real, E_sim, err_E));
    legend('Energia Reale (INA219)', 'Energia Stimata MIL', 'Location', 'best');
else
    plot(t_grid, err_pos, 'k', 'LineWidth', 1.1);
    grid on; ylabel('Errore [mm]'); xlabel('Tempo [s]');
    title('Errore di Posizione (y_{real} - y_{sim})');
end