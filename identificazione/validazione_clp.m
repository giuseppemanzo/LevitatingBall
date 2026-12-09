%% valida_closed_loop.m — Validazione Finale MIL su ID_VAL100.log
clear; clc; close all;

model_name = 'DigitalTwin';
log_file   = 'ID_VAL100.log';

load('parametri_identificati.mat');

% Parametri PID embedded STM32
Kp = 0.0013;  Ki = 0.00016;  Kd = 0.00070;  out_max = 1.000;  Cv = 0.0;
alpha_h = alpha_h_cal;  fc = fc_cal;
Kv_norm = Kv_cal;  tau_up = tau_up_cal;  tau_down = tau_down_cal;
b = cv_cal;  tau_a = tau_a_cal;

% Caricamento log di validazione
opts = detectImportOptions(log_file, 'FileType', 'text');
raw  = readmatrix(log_file, opts);
raw  = raw(all(~isnan(raw(:,1:6)), 2), 1:6);

resets = [0; find(diff(raw(:,1)) < 0); size(raw, 1)];
[~, best_seg] = max(diff(resets));
raw = raw(resets(best_seg)+1 : resets(best_seg+1), :);

t_real = (raw(:,1) - raw(1,1)) / 1000.0;
[t_real, idx_u] = unique(t_real, 'stable');
raw = raw(idx_u, :);

sp_real = raw(:,2);
y_real  = raw(:,3);
u_real  = raw(:,4) / 420000.0;
P_raw   = max(0, (raw(:,5)/1000.0) .* (raw(:,6)/1000.0));

k_sens_m = k_sens / 1000.0;
q0     = u_real(1);
y0     = y_real(find(y_real > 50, 1, 'first'));
h0     = min(max((H_tube - y0/1000.0) / k_sens_m, 0.0), h_max);
sp_sim = [t_real, sp_real];
T_sim  = t_real(end);

load_system(model_name);
set_param(model_name, 'StopTime', num2str(T_sim));
simOut = sim(model_name);

t_grid = (0:floor(T_sim/Ts))' * Ts;
y_ref_g = interp1(t_real, y_real,  t_grid, 'linear',   'extrap');
u_ref_g = interp1(t_real, u_real,  t_grid, 'previous', 'extrap');
sp_g    = interp1(t_real, sp_real, t_grid, 'previous', 'extrap');
P_ref_g = interp1(t_real, P_raw,   t_grid, 'linear',   'extrap');

y_sim = simOut.y_sim(:);
u_sim = simOut.duty_output(:);
n     = min([length(t_grid), length(y_sim), length(u_sim)]);

t_g  = t_grid(1:n);
y_r  = y_ref_g(1:n);
y_s  = y_sim(1:n);
u_r  = u_ref_g(1:n);
u_s  = u_sim(1:n);
sp_v = sp_g(1:n);
P_r  = P_ref_g(1:n);

% Calcolo identico delle metriche su ID_VAL100
idx_4s   = t_g > 4.0;
rmse_tot = sqrt(mean((y_r - y_s).^2));
rmse_4s  = sqrt(mean((y_r(idx_4s) - y_s(idx_4s)).^2));
fit_4s   = 100 * (1 - norm(y_r(idx_4s) - y_s(idx_4s)) / norm(y_r(idx_4s) - mean(y_r(idx_4s))));

[tr_r, tr_r_std, os_r, os_r_std] = metriche_gradini(t_g, sp_v, y_r);
[tr_s, tr_s_std, os_s, os_s_std] = metriche_gradini(t_g, sp_v, y_s);
[E_real, E_sim, err_E]           = metriche_energia(u_s, P_r, tau_up, tau_down, Ts, theta_P);

fprintf('\n================ RISULTATI VALIDAZIONE (ID_VAL100) =================\n');
fprintf('RMSE Posizione (0-end / >4 s) : %.2f mm / %.2f mm\n', rmse_tot, rmse_4s);
fprintf('Fit NRMSE (> 4 s)             : %.2f %%\n', fit_4s);
fprintf('Tempo Risposta t90 (Reale/Sim): %.2f ± %.2f s  vs  %.2f ± %.2f s\n', tr_r, tr_r_std, tr_s, tr_s_std);
fprintf('Sovraelongazione S%% (Reale/Sim): %.2f ± %.2f %%  vs  %.2f ± %.2f %%\n', os_r, os_r_std, os_s, os_s_std);
fprintf('Energia Cumulata (Reale/Sim)  : %.2f J vs %.2f J (Errore: %+.2f %%)\n', E_real, E_sim, err_E);
fprintf('======================================================================\n');

% Grafico a 3 pannelli
q_s = zeros(n, 1); q_s(1) = u_s(1);
for k = 1:n-1
    w_up = 0.5 * (1 + tanh(20 * (u_s(k) - q_s(k))));
    tau_eff = w_up * tau_up + (1 - w_up) * tau_down;
    q_s(k+1) = q_s(k) + (Ts / tau_eff) * (u_s(k) - q_s(k));
end
P_s = max(0, [ones(n,1), [u_s(1); u_s(1:end-1)], [u_s(1); u_s(1:end-1)].*q_s, q_s.^3] * theta_P);

figure('Name', 'Validazione MIL Anello Chiuso - ID_VAL100', 'Color', 'w', 'Position', [80 80 1100 720]);
subplot(3,1,1);
plot(t_g, sp_v, 'k--', 'LineWidth', 1.0); hold on;
plot(t_g, y_r, 'Color', [0.35 0.35 0.35], 'LineWidth', 1.2);
plot(t_g, y_s, 'b', 'LineWidth', 1.4);
grid on; ylabel('Distanza [mm]');
legend('Setpoint', 'Reale (VL53L1X)', 'Simulato (Digital Twin)', 'Location', 'best');
title(sprintf('Validazione ID\\_VAL100 | RMSE (>4s) = %.1f mm | Fit (>4s) = %.1f%%', rmse_4s, fit_4s));

subplot(3,1,2);
plot(t_g, u_r, 'Color', [0.35 0.35 0.35], 'LineWidth', 1.0); hold on;
plot(t_g, u_s, 'r', 'LineWidth', 1.1);
grid on; ylabel('Duty Cycle [-]'); ylim([0 1.05]);
legend('Duty Reale (STM32)', 'Duty Simulato', 'Location', 'best');

subplot(3,1,3);
plot(t_g, cumsum(P_r)*Ts, 'k', 'LineWidth', 1.3); hold on;
plot(t_g, cumsum(P_s)*Ts, 'm--', 'LineWidth', 1.5);
grid on; ylabel('Energia [J]'); xlabel('Tempo [s]');
legend('Energia Reale (INA219)', 'Energia Stimata MIL', 'Location', 'best');
title(sprintf('Energia Cumulata: Reale %.2f J vs MIL %.2f J (Errore: %+.2f%%)', E_real, E_sim, err_E));

%% --- Funzioni locali condivise (copiare in fondo anche a cal_cp_affinato.m) ---
function [tr_m, tr_s, os_m, os_s] = metriche_gradini(t, sp, y)
    step_idx = find(abs(diff(sp)) > 30) + 1;
    step_idx = step_idx(t(step_idx) > 4.0);
    tr_list = []; os_list = [];
    for i = 1:length(step_idx)
        k0 = step_idx(i);
        if i < length(step_idx)
            k1 = step_idx(i+1) - 1;
        else
            k1 = length(t);
        end
        sp_old = sp(k0 - 1); sp_new = sp(k0);
        amp = sp_new - sp_old; dir = sign(amp);
        seg_t = t(k0:k1) - t(k0); seg_y = y(k0:k1);

        idx_90 = find(dir * (seg_y - (sp_old + 0.9 * amp)) >= 0, 1, 'first');
        if ~isempty(idx_90), tr_list(end+1) = seg_t(idx_90); end %#ok<AGROW>

        overshoot = max(0, max(dir * (seg_y - sp_new)));
        os_list(end+1) = 100 * overshoot / abs(amp); %#ok<AGROW>
    end
    tr_m = mean(tr_list); tr_s = std(tr_list);
    os_m = mean(os_list); os_s = std(os_list);
end

function [E_real, E_sim, err_E] = metriche_energia(u_s, P_r, tau_up, tau_down, Ts, theta_P)
    n = length(u_s);
    q_s = zeros(n, 1); q_s(1) = u_s(1);
    for k = 1:n-1
        w_up = 0.5 * (1 + tanh(20 * (u_s(k) - q_s(k))));
        tau_eff = w_up * tau_up + (1 - w_up) * tau_down;
        q_s(k+1) = q_s(k) + (Ts / tau_eff) * (u_s(k) - q_s(k));
    end
    u_k1 = [u_s(1); u_s(1:end-1)];
    P_s  = max(0, [ones(n,1), u_k1, u_k1 .* q_s, q_s.^3] * theta_P);
    E_real = sum(P_r) * Ts;
    E_sim  = sum(P_s) * Ts;
    err_E  = 100 * (E_sim - E_real) / E_real;
end