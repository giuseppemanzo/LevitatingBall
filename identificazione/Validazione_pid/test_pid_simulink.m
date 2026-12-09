%% VALIDAZIONE PID AD ANELLO APERTO (STM32 vs SIMULINK)
clear; clc; close all;

% 1. Parametri del PID identici al main.c dell'STM32
Kp = 0.0013;
Ki = 0.00016;
Kd = 0.00070;
Ts = 0.0266;

% 2. Carica il log reale
opts = detectImportOptions('ID_VAL100.log', 'FileType', 'text', 'Delimiter', ',');
opts.DataLines = [1 Inf];
raw = readmatrix('ID_VAL100.log', opts);

valid_rows = all(~isnan(raw(:, 1:6)), 2);
data = raw(valid_rows, 1:6);

reset_idx = find(diff(data(:, 1)) < 0, 1, 'last');
if ~isempty(reset_idx)
    data = data(reset_idx + 1 : end, :);
end

N = size(data, 1);
t_sim         = (0 : N-1)' * Ts;
setpoint_real = data(:, 2);
distance_real = data(:, 3);
duty_real     = data(:, 4) / 420000.0;

sim_setpoint = [t_sim, setpoint_real];
sim_distance = [t_sim, distance_real];
T_stop       = t_sim(end);

% 3. Avvia automaticamente il modello Simulink 'ValidazionePid'
out = sim('ValidazionePid');

% 4. Estrai duty_sim (gestisce sia oggetto 'out' sia formato Timeseries/Array)
if isprop(out, 'duty_sim') || isfield(out, 'duty_sim')
    raw_sim = out.duty_sim;
elseif exist('duty_sim', 'var')
    raw_sim = duty_sim;
else
    error('Controlla che il blocco To Workspace abbia Variable name = "duty_sim".');
end

if isa(raw_sim, 'timeseries')
    duty_sim = squeeze(raw_sim.Data);
else
    duty_sim = squeeze(raw_sim);
end

% 5. Allinea la lunghezza e calcola l'errore
M = min(length(duty_real), length(duty_sim));
t_sim     = t_sim(1:M);
duty_real = duty_real(1:M);
duty_sim  = duty_sim(1:M);

err_pid = duty_real - duty_sim;
fprintf('Errore massimo assoluto PID: %.2e\n', max(abs(err_pid)));
fprintf('RMSE PID (STM32 vs Simulink): %.2e\n', sqrt(mean(err_pid.^2)));

% 6. Grafico di confronto
figure('Name', 'Validazione PID Embedded (STM32 vs Simulink)', 'Color', 'w', 'Position', [100 100 1100 550]);
subplot(2,1,1);
plot(t_sim, duty_real, 'k', 'LineWidth', 1.4, 'DisplayName', 'Duty Reale (STM32)'); hold on;
plot(t_sim, duty_sim, '--r', 'LineWidth', 1.2, 'DisplayName', 'Duty Simulink (PID\_Embedded)');
ylabel('Duty Cycle [0..1]'); title('Confronto Diretto Controllore PID'); legend; grid on;

subplot(2,1,2);
plot(t_sim, err_pid, 'b', 'LineWidth', 1.1);
ylabel('Errore (Real - Sim)'); xlabel('Tempo [s]');
title('Scarto Campione per Campione'); grid on;