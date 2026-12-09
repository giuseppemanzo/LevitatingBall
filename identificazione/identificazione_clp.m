%% calibra_closed_loop.m — Calibrazione a 4 parametri [Kv, tau_up, tau_down, b]
clear; clc; close all;

model_name = 'DigitalTwin';
log_file   = 'ID_TRAIN100.log';

%% 1. Costanti fisiche del banco
m        = 0.00045;          % Massa pallina [kg]
D_tube   = 0.0420;           % Diametro interno tubo [m]
d_ball   = 0.0356;           % Diametro pallina [m]
g        = 9.81;             % Gravità [m/s^2]
y_bottom = 503.2;            % Lettura VL53L1X sul fondo [mm]
h_max    = 0.5032;           % Corsa utile [m]
H_tube   = h_max;
k_sens   = y_bottom / h_max;
k_sens_m = k_sens / 1000.0;

rho_air  = 1.225;
beta     = (d_ball / D_tube)^2;
Cd_eff   = 0.47 / ((1 - beta)^2);
bv       = 0.5 * rho_air * (pi * (d_ball / 2)^2) * Cd_eff;

%% 2. Caricamento log di training closed-loop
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
Ts      = round(mean(diff(t_real)), 4);

%% 3. Inizializzazione variabili workspace richieste da DigitalTwin.slx
alpha_h_cal = 0.0;  alpha_h = 0.0;
fc_cal      = 0.0;  fc      = 0.0;
Cv          = 0.0;

Kp      = 0.0013;
Ki      = 0.00016;
Kd      = 0.00070;
out_max = 1.000;

q0     = u_real(1);
y0     = y_real(find(y_real > 50, 1, 'first'));
h0     = min(max((H_tube - y0/1000.0) / k_sens_m, 0.0), h_max);
sp_sim = [t_real, sp_real];
T_sim  = t_real(end);

t_grid  = (0:floor(T_sim/Ts))' * Ts;
y_ref_g = interp1(t_real, y_real,  t_grid, 'linear',   'extrap');
u_ref_g = interp1(t_real, u_real,  t_grid, 'previous', 'extrap');
sp_g    = interp1(t_real, sp_real, t_grid, 'previous', 'extrap');

load_system(model_name);
set_param(model_name, 'StopTime', num2str(T_sim));

%% 4. Ottimizzazione [Kv_norm, tau_up, tau_down, b] con costo H1 (posizione + velocità)
v_eq_th = sqrt((m * g) / bv);
Kv_init = v_eq_th / 0.142;

p0 = [Kv_init, 0.16, 1.20, 0.0010];
lb = [7.00,    0.04, 0.40, 0.0000];
ub = [10.0,    0.45, 3.00, 0.0025];   % b vincolato a valori fisicamente coerenti

tau_a_cal = 2 * Ts;                   % Ritardo d = 2 già identificato
assignin('base', 'tau_a', tau_a_cal);

opts_opt = optimset('Display', 'iter', 'MaxIter', 80, 'TolX', 1e-3, 'TolFun', 0.5);
[best_p, ~] = fminsearch(@(p) costo_cl_yu(p, lb, ub, model_name, y_ref_g, u_ref_g), p0, opts_opt);
best_p = min(max(best_p, lb), ub);
best_d = 2;

Kv_cal       = best_p(1);
tau_up_cal   = best_p(2);
tau_down_cal = best_p(3);
cv_cal       = best_p(4);
tau_a_cal    = best_d * Ts;

%% 5. Simulazione finale, salvataggio e grafico
assignin('base', 'Kv_norm',  Kv_cal);
assignin('base', 'tau_up',   tau_up_cal);
assignin('base', 'tau_down', tau_down_cal);
assignin('base', 'b',        cv_cal);
assignin('base', 'tau_a',    tau_a_cal);

simOut = sim(model_name);
y_sim  = simOut.y_sim(:);
u_sim  = simOut.duty_output(:);
n      = min(length(y_sim), length(y_ref_g));

rmse_tr = sqrt(mean((y_ref_g(1:n) - y_sim(1:n)).^2));
fit_tr  = 100 * (1 - norm(y_ref_g(1:n) - y_sim(1:n)) / norm(y_ref_g(1:n) - mean(y_ref_g(1:n))));

save('parametri_identificati.mat', 'Kv_cal', 'tau_up_cal', 'tau_down_cal', ...
     'cv_cal', 'alpha_h_cal', 'fc_cal', 'tau_a_cal', 'bv', 'm', 'g', ...
     'y_bottom', 'H_tube', 'h_max', 'k_sens', 'Ts');

fprintf('\n=== CALIBRAZIONE CLOSED-LOOP COMPLETATA ===\n');
fprintf('Kv = %.4f m/s | tau_up = %.4f s | tau_down = %.4f s | b = %.5f | d = %d\n', ...
        Kv_cal, tau_up_cal, tau_down_cal, cv_cal, best_d);
fprintf('Train RMSE = %.2f mm | Train FIT = %.2f %%\n', rmse_tr, fit_tr);

figure('Name', 'Calibrazione Closed-Loop - ID_TRAIN100', 'Color', 'w');
subplot(2,1,1);
plot(t_grid(1:n), sp_g(1:n), 'k--', 'LineWidth', 1.0); hold on;
plot(t_grid(1:n), y_ref_g(1:n), 'Color', [0.35 0.35 0.35], 'LineWidth', 1.2);
plot(t_grid(1:n), y_sim(1:n), 'b', 'LineWidth', 1.4);
grid on; ylabel('Distanza [mm]');
legend('Setpoint', 'Reale (VL53L1X)', 'Simulato (Calibrato)', 'Location', 'best');
title(sprintf('Calibrazione ID\\_TRAIN100: FIT = %.1f%% | RMSE = %.1f mm', fit_tr, rmse_tr));

subplot(2,1,2);
plot(t_grid(1:n), u_ref_g(1:n), 'Color', [0.35 0.35 0.35], 'LineWidth', 1.0); hold on;
plot(t_grid(1:n), u_sim(1:n), 'r', 'LineWidth', 1.1);
grid on; ylabel('Duty Cycle [-]'); xlabel('Tempo [s]'); ylim([0 1.05]);
legend('Duty Reale', 'Duty Simulato', 'Location', 'best');


%% 5. Simulazione finale, salvataggio e metriche complete di Training
assignin('base', 'Kv_norm',  Kv_cal);
assignin('base', 'tau_up',   tau_up_cal);
assignin('base', 'tau_down', tau_down_cal);
assignin('base', 'b',        cv_cal);
assignin('base', 'tau_a',    tau_a_cal);

theta_P = [-0.24170; 8.50051; -2.38496; -15.59058];

simOut = sim(model_name);
y_sim  = simOut.y_sim(:);
u_sim  = simOut.duty_output(:);
n      = min([length(y_sim), length(y_ref_g), length(u_sim)]);

t_g  = t_grid(1:n);
y_r  = y_ref_g(1:n);
y_s  = y_sim(1:n);
u_r  = u_ref_g(1:n);
u_s  = u_sim(1:n);
sp_v = sp_g(1:n);

P_raw   = max(0, (raw(:,5)/1000.0) .* (raw(:,6)/1000.0));
P_r     = interp1(t_real, P_raw, t_g, 'linear', 'extrap');

% Metriche posizione, gradini ed energia su ID_TRAIN100
idx_4s   = t_g > 4.0;
rmse_tot = sqrt(mean((y_r - y_s).^2));
rmse_4s  = sqrt(mean((y_r(idx_4s) - y_s(idx_4s)).^2));
fit_4s   = 100 * (1 - norm(y_r(idx_4s) - y_s(idx_4s)) / norm(y_r(idx_4s) - mean(y_r(idx_4s))));

[tr_r, tr_r_std, os_r, os_r_std] = metriche_gradini(t_g, sp_v, y_r);
[tr_s, tr_s_std, os_s, os_s_std] = metriche_gradini(t_g, sp_v, y_s);
[E_real, E_sim, err_E]           = metriche_energia(u_s, P_r, tau_up_cal, tau_down_cal, Ts, theta_P);

save('parametri_identificati.mat', 'Kv_cal', 'tau_up_cal', 'tau_down_cal', ...
    'cv_cal', 'alpha_h_cal', 'fc_cal', 'tau_a_cal', 'bv', 'm', 'g', ...
    'y_bottom', 'H_tube', 'h_max', 'k_sens', 'Ts', 'theta_P');

fprintf('\n================ RISULTATI CALIBRAZIONE (ID_TRAIN100) ================\n');
fprintf('Parametri: Kv=%.4f | tau_up=%.4f s | tau_down=%.4f s | b=%.5f | d=%d\n', ...
    Kv_cal, tau_up_cal, tau_down_cal, cv_cal, best_d);
fprintf('RMSE Posizione (0-end / >4 s) : %.2f mm / %.2f mm\n', rmse_tot, rmse_4s);
fprintf('Fit NRMSE (> 4 s)             : %.2f %%\n', fit_4s);
fprintf('Tempo Risposta t90 (Reale/Sim): %.2f ± %.2f s  vs  %.2f ± %.2f s\n', tr_r, tr_r_std, tr_s, tr_s_std);
fprintf('Sovraelongazione S%% (Reale/Sim): %.2f ± %.2f %%  vs  %.2f ± %.2f %%\n', os_r, os_r_std, os_s, os_s_std);
fprintf('Energia Cumulata (Reale/Sim)  : %.2f J vs %.2f J (Errore: %+.2f %%)\n', E_real, E_sim, err_E);
fprintf('======================================================================\n');

figure('Name', 'Calibrazione Closed-Loop - ID_TRAIN100', 'Color', 'w');
subplot(2,1,1);
plot(t_g, sp_v, 'k--', 'LineWidth', 1.0); hold on;
plot(t_g, y_r, 'Color', [0.35 0.35 0.35], 'LineWidth', 1.2);
plot(t_g, y_s, 'b', 'LineWidth', 1.4);
grid on; ylabel('Distanza [mm]');
legend('Setpoint', 'Reale (VL53L1X)', 'Simulato (Calibrato)', 'Location', 'best');
title(sprintf('Calibrazione ID\\_TRAIN100: FIT (>4s) = %.1f%% | RMSE (>4s) = %.1f mm', fit_4s, rmse_4s));

subplot(2,1,2);
plot(t_g, u_r, 'Color', [0.35 0.35 0.35], 'LineWidth', 1.0); hold on;
plot(t_g, u_s, 'r', 'LineWidth', 1.1);
grid on; ylabel('Duty Cycle [-]'); xlabel('Tempo [s]'); ylim([0 1.05]);
legend('Duty Reale', 'Duty Simulato', 'Location', 'best');

%% Funzione costo H1: posizione (y) + pendenza/transitori (dy) + comando (u)
function J = costo_cl_yu(p, lb, ub, mdl, y_ref_g, u_ref_g)
    if any(p < lb) || any(p > ub)
        J = 1e9 + sum(max(0, lb - p).^2 + max(0, p - ub).^2) * 1e6;
        return;
    end
    assignin('base', 'Kv_norm',  p(1));
    assignin('base', 'tau_up',   p(2));
    assignin('base', 'tau_down', p(3));
    assignin('base', 'b',        p(4));
    try
        simOut = sim(mdl);
        y_s = simOut.y_sim(:);
        u_s = simOut.duty_output(:);
        n = min([length(y_s), length(y_ref_g), length(u_s)]);

        err_y  = mean((y_ref_g(1:n) - y_s(1:n)).^2);
        err_dy = mean((diff(y_ref_g(1:n)) - diff(y_s(1:n))).^2);
        err_u  = mean((u_ref_g(1:n) - u_s(1:n)).^2);

        % Pesi bilanciati: posizione [mm^2] + transitori [mm^2/campione^2] + duty [-]
        J = err_y + 15.0 * err_dy + 250000 * err_u;
    catch
        J = 1e9;
    end
end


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