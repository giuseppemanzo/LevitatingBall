%% ISPEZIONE DATASET SPERIMENTALE (PuTTY .log -> MATLAB con INA219 separato)
clear; clc; close all;

% 1. Inserisci qui il nome esatto del tuo file .log
filename = 'ID_TRAIN100.log'; 

% 2. Lettura robusta: scarta l'intestazione di PuTTY e righe spezzate
opts = detectImportOptions(filename, 'FileType', 'text', 'Delimiter', ',');
opts.DataLines = [1 Inf];
raw = readmatrix(filename, opts);

if size(raw, 2) < 6
    error('Il file contiene meno di 6 colonne: verifica il formato del log UART.');
end
valid_rows = all(~isnan(raw(:, 1:6)), 2);
data = raw(valid_rows, 1:6);

% Se hai premuto RESET a PuTTY già aperto, tieni solo i dati dopo l'ultimo reset
reset_idx = find(diff(data(:, 1)) < 0, 1, 'last');
if ~isempty(reset_idx)
    data = data(reset_idx + 1 : end, :);
end

% 3. Estrazione variabili fisiche ed elettriche
t_s      = (data(:, 1) - data(1, 1)) / 1000.0; % Tempo relativo [s]
sp_mm    = data(:, 2);                          % Setpoint [mm]
dist_mm  = data(:, 3);                          % Distanza sensore VL53L1X [mm]
duty_pct = (data(:, 4) / 420000.0) * 100.0;     % Duty cycle applicato [%]
v_V      = data(:, 5) / 1000.0;                 % Tensione bus INA219 [V]
i_mA     = data(:, 6);                          % Corrente ventola INA219 [mA]
p_W      = v_V .* (i_mA / 1000.0);              % Potenza elettrica istantanea [W]

dt_ms    = diff(data(:, 1));                    % Periodo di campionamento [ms]
dt_s     = [dt_ms / 1000.0; mean(dt_ms)/1000.0];
E_tot_J  = sum(p_W .* dt_s);                    % Energia elettrica totale [J]

% 4. Panoramica grafica a 5 pannelli separati
figure('Name', 'Telemetria Completa + INA219 (Grafici Separati)', 'Color', 'w', 'Position', [60 40 1200 950]);
tiledlayout(5, 1, 'TileSpacing', 'compact', 'Padding', 'compact');

% --- Grafico 1: Quota della pallina vs Setpoint ---
ax1 = nexttile;
plot(t_s, dist_mm, 'b', 'LineWidth', 1.2, 'DisplayName', 'Distanza (VL53L1X)');
hold on;
stairs(t_s, sp_mm, 'r--', 'LineWidth', 1.4, 'DisplayName', 'Setpoint');
ylabel('Distanza [mm]');
title(sprintf('Dataset — Durata: %.1f s | Campioni: %d | Energia: %.2f J | \\Delta t medio: %.2f ms', ...
    t_s(end), length(t_s), E_tot_J, mean(dt_ms)));
legend('Location', 'best');
grid on;

% --- Grafico 2: Comando PWM alla ventola ---
ax2 = nexttile;
plot(t_s, duty_pct, 'Color', [0.85 0.33 0.10], 'LineWidth', 1.2);
ylabel('Duty [%]');
ylim([0 105]);
title('Comando PWM (ccr\_applied / 420000)');
grid on;

% --- Grafico 3: Tensione Bus (INA219) ---
ax3 = nexttile;
plot(t_s, v_V, 'Color', [0.00 0.55 0.30], 'LineWidth', 1.2);
ylabel('Tensione [V]');
ylim([0 max(14, max(v_V)*1.1)]);
title(sprintf('Tensione Bus INA219 — Media: %.2f V | Min: %.2f V | Max: %.2f V', ...
    mean(v_V), min(v_V), max(v_V)));
grid on;

% --- Grafico 4: Corrente Ventola (INA219) ---
ax4 = nexttile;
plot(t_s, i_mA, 'Color', [0.00 0.45 0.74], 'LineWidth', 1.2);
ylabel('Corrente [mA]');
ylim([min(0, min(i_mA)*1.1) max(100, max(i_mA)*1.15)]);
title(sprintf('Corrente INA219 — Media: %.1f mA | Picco: %.1f mA', ...
    mean(i_mA), max(i_mA)));
grid on;

% --- Grafico 5: Potenza Elettrica Istantanea ---
ax5 = nexttile;
plot(t_s, p_W, 'Color', [0.49 0.18 0.56], 'LineWidth', 1.2);
ylabel('Potenza [W]');
xlabel('Tempo [s]');
ylim([0 max(1, max(p_W)*1.15)]);
title(sprintf('Potenza Elettrica (V \\times I) — Media: %.2f W | Picco: %.2f W', ...
    mean(p_W), max(p_W)));
grid on;

% Collega lo zoom orizzontale tra tutti i 5 grafici
linkaxes([ax1, ax2, ax3, ax4, ax5], 'x');