%% STEP 2: IDENTIFICAZIONE MODELLO ENERGETICO VENTOLA (INA219)
clear; clc; close all;

% 1. Parametri meccanici calibrati (dal run completo ID_TRAIN100)
Kv_cal  = 8.29503;
tau_cal = 0.39985;
cv_cal  = 0.03415;
bv      = 0.003615;
m       = 0.000450;
g       = 9.81;
H_tube  = 0.5800;

% 2. Carica dati elettrici da Training e Validation
[t_tr, u_tr, P_tr, Ts] = carica_potenza_ina219('ID_TRAIN100.log');
[t_va, u_va, P_va, ~ ] = carica_potenza_ina219('ID_VAL100.log');

% 3. Ricostruisci stato interno ventola q(t) e ritardi di misura INA219 (u(k-1), u(k-2))
q_tr = simula_stato_ventola(u_tr, tau_cal, Ts);
q_va = simula_stato_ventola(u_va, tau_cal, Ts);

[Phi_tr] = costruisci_regressori_energia(u_tr, q_tr);
[Phi_va] = costruisci_regressori_energia(u_va, q_va);

% Regressione non negativa (potenza fisicamente >= 0)
% Regressione ai minimi quadrati con termine di Back-EMF (- u * q)
theta_P = Phi_tr \ P_tr;

P_tr_hat = max(0, Phi_tr * theta_P);
P_va_hat = max(0, Phi_va * theta_P);

% 4. Metriche di accuratezza energetica
rmse_tr = sqrt(mean((P_tr - P_tr_hat).^2));
rmse_va = sqrt(mean((P_va - P_va_hat).^2));
R2_tr   = 1 - sum((P_tr - P_tr_hat).^2) / sum((P_tr - mean(P_tr)).^2);
R2_va   = 1 - sum((P_va - P_va_hat).^2) / sum((P_va - mean(P_va)).^2);

E_va_real = sum(P_va) * Ts;
E_va_hat  = sum(P_va_hat) * Ts;
err_E_pct = 100 * (E_va_hat - E_va_real) / E_va_real;

fprintf('\n================ PARAMETRI ENERGETICI (theta_P) ================\n');
fprintf('theta_P0 (bias idle)        = %.5f W\n', theta_P(1));
fprintf('theta_P1 (spunto u(k-1))    = %.5f W\n', theta_P(2));
fprintf('theta_P2 (Back-EMF u*q)     = %.5f W\n', theta_P(3));
fprintf('theta_P3 (carico aero q^3)  = %.5f W\n', theta_P(4));
fprintf('----------------------------------------------------------------\n');
fprintf('TRAIN -> RMSE: %.3f W | R^2: %.4f\n', rmse_tr, R2_tr);
fprintf('VAL   -> RMSE: %.3f W | R^2: %.4f\n', rmse_va, R2_va);
fprintf('Energia VAL Reale: %.2f J | Stimata: %.2f J (Errore: %+.2f%%)\n', ...
    E_va_real, E_va_hat, err_E_pct);
fprintf('================================================================\n\n');

save('digital_twin_params.mat', 'Kv_cal', 'tau_cal', 'cv_cal', 'bv', ...
    'm', 'g', 'H_tube', 'Ts', 'theta_P');

% 5. Grafico di validazione su ID_VAL100
fig = figure('Name', 'Step 2: Validazione Modello Energetico INA219', 'Color', 'w', 'Position', [100 100 1150 650]);
subplot(2,1,1);
plot(t_va, P_va, 'Color', [0.2 0.2 0.2], 'LineWidth', 1.1, 'DisplayName', 'Potenza Misurata (INA219)');
hold on;
plot(t_va, P_va_hat, 'Color', [0.85 0.33 0.10], 'LineWidth', 1.3, 'DisplayName', 'Potenza Stimata Digital Twin');
ylabel('Potenza [W]');
title(sprintf('Validazione Potenza Istantanea su ID\\_VAL100 (R^2 = %.3f | RMSE = %.2f W)', R2_va, rmse_va));
legend('Location', 'best');
grid on;

subplot(2,1,2);
plot(t_va, cumsum(P_va)*Ts, 'Color', [0.2 0.2 0.2], 'LineWidth', 1.3, 'DisplayName', 'Energia Cumulata Reale [J]');
hold on;
plot(t_va, cumsum(P_va_hat)*Ts, '--', 'Color', [0.00 0.45 0.74], 'LineWidth', 1.5, 'DisplayName', 'Energia Cumulata Digital Twin [J]');
ylabel('Energia [J]');
xlabel('Tempo [s]');
title(sprintf('Confronto Energia Totale su ID\\_VAL100 (Errore finale: %+.2f%%)', err_E_pct));
legend('Location', 'best');
grid on;
drawnow;

%% --- Funzioni locali ---
function Phi = costruisci_regressori_energia(u, q)
    u_k1 = [u(1); u(1:end-1)];
    Phi  = [ones(size(u)), u_k1, u_k1 .* q, q.^3];
end

function [t_s, u, P_W, Ts_out] = carica_potenza_ina219(filename)
    opts = detectImportOptions(filename, 'FileType', 'text', 'Delimiter', ',');
    opts.DataLines = [1 Inf];
    raw = readmatrix(filename, opts);

    valid_rows = all(~isnan(raw(:, 1:6)), 2);
    data = raw(valid_rows, 1:6);

    reset_idx = find(diff(data(:, 1)) < 0, 1, 'last');
    if ~isempty(reset_idx)
        data = data(reset_idx + 1 : end, :);
    end

    t_s = (data(:, 1) - data(1, 1)) / 1000.0;
    u   = data(:, 4) / 420000.0;
    v_V = data(:, 5) / 1000.0;
    i_A = data(:, 6) / 1000.0;
    P_W = max(0, v_V .* i_A);
    Ts_out = round(mean(diff(t_s)), 4);
end

function q = simula_stato_ventola(u, tau_q, Ts)
    N = length(u);
    q = zeros(N, 1);
    q(1) = u(1);
    alpha = Ts / tau_q;
    for k = 1:N-1
        q(k+1) = q(k) + alpha * (u(k) - q(k));
    end
end