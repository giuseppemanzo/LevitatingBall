%% calibra_closed_loop_v3.m — Calibrazione [Kv, tau_up, tau_down, b] con fmincon e metriche direzionali
clear; clc; close all;

model_name   = 'DigitalTwin';
log_file     = 'ID_TRAIN100.log';
use_fmincon  = true;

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

sp_real = raw(:,2);          % Setpoint espresso in distanza VL53L1X [mm]
y_real  = raw(:,3);          % Distanza misurata dal sensore [mm] (diminuisce salendo)
u_real  = raw(:,4) / 420000.0;
Ts      = round(mean(diff(t_real)), 4);

%% 3. Griglia temporale e condizioni iniziali (q0, y0, h0, v0)
alpha_h_cal = 0.0;  alpha_h = 0.0;
fc_cal      = 0.0;  fc      = 0.0;
Cv          = 0.0;

Kp      = 0.0013;
Ki      = 0.00016;
Kd      = 0.00070;
out_max = 1.000;

T_sim   = t_real(end);
t_grid  = (0:floor(T_sim/Ts))' * Ts;
y_ref_g = interp1(t_real, y_real,  t_grid, 'linear',   'extrap');
u_ref_g = interp1(t_real, u_real,  t_grid, 'previous', 'extrap');
sp_g    = interp1(t_real, sp_real, t_grid, 'previous', 'extrap');

% Nota: q0 = u_ref_g(1) e stati PID a zero in Simulink sono approssimazioni
% all'istante t=0 se il log non parte da stato fermo noto.
q0     = u_ref_g(1);
idx_y0 = find(y_ref_g > 50, 1, 'first');
y0     = y_ref_g(idx_y0);
h0     = min(max((H_tube - y0/1000.0) / k_sens_m, 0.0), h_max);

if y0 >= (y_bottom - 10.0)
    v0 = 0.0;
else
    k_end = min(idx_y0 + 4, length(y_ref_g));
    h_seg = (H_tube - y_ref_g(idx_y0:k_end)/1000.0) / k_sens_m;
    t_seg = t_grid(idx_y0:k_end);
    p_lin = polyfit(t_seg, h_seg, 1);
    v0    = p_lin(1);
end

sp_sim = [t_real, sp_real];

load_system(model_name);
set_param(model_name, 'StopTime', num2str(T_sim));

%% 4. Ottimizzazione [Kv_norm, tau_up, tau_down, b] con costo normalizzato
v_eq_th = sqrt((m * g) / bv);
Kv_init = v_eq_th / 0.142;

p0 = [Kv_init, 0.16, 1.20, 0.0010];
lb = [6.50,    0.04, 0.30, 0.0000];
ub = [10.0,    0.85, 4.50, 0.0025];

% Scale fisiche caratteristiche (adimensionalizzazione dei contributi)
cost_cfg = struct( ...
    'Ts',       Ts, ...
    'scale_y',  25.0, ...    % [mm] scala caratteristica errore posizione
    'scale_vy', 100.0, ...   % [mm/s] scala caratteristica errore velocità fisica
    'scale_u',  0.10, ...    % [-] scala caratteristica scostamento duty cycle
    'w_y',      1.0, ...
    'w_vy',     0.5, ...
    'w_u',      0.5 ...
);

best_d    = 2;
tau_a_cal = best_d * Ts;
assignin('base', 'tau_a', tau_a_cal);

obj_fun = @(p) costo_cl_normalizzato(p, model_name, y_ref_g, u_ref_g, cost_cfg);

if use_fmincon && exist('fmincon', 'file') == 2
    opts_opt = optimoptions('fmincon', ...
        'Algorithm', 'interior-point', ...
        'Display', 'iter', ...
        'MaxIterations', 100, ...
        'StepTolerance', 1e-4, ...
        'FunctionTolerance', 1e-4, ...
        'TypicalX', [8.5, 0.3, 1.5, 0.001], ...
        'FiniteDifferenceStepSize', [2e-2, 1e-2, 5e-2, 2e-4]);
    [best_p, ~] = fmincon(obj_fun, p0, [], [], [], [], lb, ub, [], opts_opt);
else
    opts_opt = optimset('Display', 'iter', 'MaxIter', 100, 'TolX', 1e-3, 'TolFun', 1e-3);
    [best_p, ~] = fminsearch(@(p) penalizza_limiti(p, lb, ub, obj_fun), p0, opts_opt);
end
best_p = min(max(best_p, lb), ub);

Kv_cal       = best_p(1);
tau_up_cal   = best_p(2);
tau_down_cal = best_p(3);
cv_cal       = best_p(4);

%% 5. Simulazione finale, salvataggio e metriche per direzione
assignin('base', 'Kv_norm',  Kv_cal);
assignin('base', 'tau_up',   tau_up_cal);
assignin('base', 'tau_down', tau_down_cal);
assignin('base', 'b',        cv_cal);
assignin('base', 'tau_a',    tau_a_cal);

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

idx_4s   = t_g > 4.0;
rmse_tot = sqrt(mean((y_r - y_s).^2));
rmse_4s  = sqrt(mean((y_r(idx_4s) - y_s(idx_4s)).^2));
fit_tot  = 100 * (1 - norm(y_r - y_s) / norm(y_r - mean(y_r)));
fit_4s   = 100 * (1 - norm(y_r(idx_4s) - y_s(idx_4s)) / norm(y_r(idx_4s) - mean(y_r(idx_4s))));

% Transitori separati per segno di delta_SP:
% delta_SP < 0 -> y diminuisce -> pallina SALE (h aumenta)
% delta_SP > 0 -> y aumenta -> pallina SCENDE (h diminuisce)
step_idx = find(abs(diff(sp_v)) > 20) + 1;
step_idx = step_idx(t_g(step_idx) > 4.0);

stats_salita = analizza_transitori(t_g, sp_v, y_r, u_r, step_idx, 'salita');
stats_discesa = analizza_transitori(t_g, sp_v, y_r, u_r, step_idx, 'discesa');
sim_salita   = analizza_transitori(t_g, sp_v, y_s, u_s, step_idx, 'salita');
sim_discesa  = analizza_transitori(t_g, sp_v, y_s, u_s, step_idx, 'discesa');

save('parametri_identificati.mat', 'Kv_cal', 'tau_up_cal', 'tau_down_cal', ...
     'cv_cal', 'alpha_h_cal', 'fc_cal', 'tau_a_cal', 'bv', 'm', 'g', ...
     'y_bottom', 'H_tube', 'h_max', 'k_sens', 'Ts', 'cost_cfg', ...
     'stats_salita', 'stats_discesa', 'sim_salita', 'sim_discesa');

fprintf('\n================ RISULTATI CALIBRAZIONE v3 (ID_TRAIN100) ================\n');
fprintf('Parametri: Kv=%.4f m/s | tau_up=%.4f s | tau_down=%.4f s | b=%.5f\n', ...
        Kv_cal, tau_up_cal, tau_down_cal, cv_cal);
fprintf('Condizioni iniziali: q0=%.3f | y0=%.1f mm | h0=%.4f m | v0=%.4f m/s\n', q0, y0, h0, v0);
fprintf('RMSE Posizione (0-end / >4 s) : %.2f mm / %.2f mm\n', rmse_tot, rmse_4s);
fprintf('Fit NRMSE (0-end / >4 s)      : %.2f %% / %.2f %%\n', fit_tot, fit_4s);
stampa_dir('SALITA (dSP < 0, y cala)', stats_salita, sim_salita);
stampa_dir('DISCESA (dSP > 0, y sale)', stats_discesa, sim_discesa);
fprintf('=========================================================================\n');

figure('Name', 'Calibrazione Closed-Loop v3 - ID_TRAIN100', 'Color', 'w', 'Position', [80 80 1050 620]);
subplot(2,1,1);
plot(t_g, sp_v, 'k--', 'LineWidth', 1.0); hold on;
plot(t_g, y_r, 'Color', [0.35 0.35 0.35], 'LineWidth', 1.2);
plot(t_g, y_s, 'b', 'LineWidth', 1.4);
grid on; ylabel('Distanza VL53L1X [mm]');
legend('Setpoint [mm]', 'Reale', 'Simulato', 'Location', 'best');
title(sprintf('ID\\_TRAIN100 | FIT (>4s) = %.1f%% | RMSE (>4s) = %.1f mm', fit_4s, rmse_4s));

subplot(2,1,2);
plot(t_g, u_r, 'Color', [0.35 0.35 0.35], 'LineWidth', 1.0); hold on;
plot(t_g, u_s, 'r', 'LineWidth', 1.1);
grid on; ylabel('Duty Cycle [-]'); xlabel('Tempo [s]'); ylim([0 1.05]);
legend('Duty Reale', 'Duty Simulato', 'Location', 'best');

%% --- Funzioni locali ---
function J = penalizza_limiti(p, lb, ub, fun)
    if any(p < lb) || any(p > ub)
        J = 1e9 + sum(max(0, lb - p).^2 + max(0, p - ub).^2) * 1e6;
    else
        J = fun(p);
    end
end

function J = costo_cl_normalizzato(p, mdl, y_ref_g, u_ref_g, cfg)
    assignin('base', 'Kv_norm',  p(1));
    assignin('base', 'tau_up',   p(2));
    assignin('base', 'tau_down', p(3));
    assignin('base', 'b',        p(4));
    try
        simOut = sim(mdl);
        y_s = simOut.y_sim(:);
        u_s = simOut.duty_output(:);
        n = min([length(y_s), length(y_ref_g), length(u_s)]);
        if n < 5, J = 1e9; return; end

        yr = y_ref_g(1:n); ys = y_s(1:n);
        ur = u_ref_g(1:n); us = u_s(1:n);

        % Velocità fisica [mm/s]
        vy_r = diff(yr) / cfg.Ts;
        vy_s = diff(ys) / cfg.Ts;

        term_y  = mean(((yr - ys) / cfg.scale_y).^2);
        term_vy = mean(((vy_r - vy_s) / cfg.scale_vy).^2);
        term_u  = mean(((ur - us) / cfg.scale_u).^2); % aderenza a u_real (non energia)

        J = cfg.w_y * term_y + cfg.w_vy * term_vy + cfg.w_u * term_u;
        if ~isfinite(J), J = 1e9; end
    catch
        J = 1e9;
    end
end

function st = analizza_transitori(t, sp, y, u, step_idx, dir_mode)
    t90 = []; os_pct = []; t_set = []; err_trk = []; sat_cnt = 0; n_tot = 0;

    for i = 1:length(step_idx)
        k0 = step_idx(i);
        if i < length(step_idx)
            k1 = step_idx(i+1) - 1;
        else
            k1 = length(t);
        end
        if k1 <= k0 + 2 || k0 < 2, continue; end

        sp_prev = sp(k0 - 1);
        sp_new  = sp(k0);
        d_sp    = sp_new - sp_prev;

        is_salita  = (d_sp < 0); % distanza y diminuisce -> salita fisica
        is_discesa = (d_sp > 0); % distanza y aumenta -> discesa fisica
        if strcmp(dir_mode, 'salita') && ~is_salita, continue; end
        if strcmp(dir_mode, 'discesa') && ~is_discesa, continue; end

        y_init = mean(y(max(1, k0-2):k0-1));
        amp_eff = sp_new - y_init; % variazione richiesta rispetto a y misurata prima del gradino
        if abs(amp_eff) < 5.0, continue; end

        n_tot = n_tot + 1;
        sgn = sign(amp_eff);
        seg_t = t(k0:k1) - t(k0);
        seg_y = y(k0:k1);
        seg_u = u(k0:k1);

        % Errore medio di tracking sul transitorio [mm]
        err_trk(end+1) = mean(abs(seg_y - sp_new)); %#ok<AGROW>

        % Saturazione PWM sul transitorio
        if any(seg_u <= 0.01) || any(seg_u >= 0.99)
            sat_cnt = sat_cnt + 1;
        end

        % Tempo al 90% della variazione effettiva
        target_90 = y_init + 0.90 * amp_eff;
        idx90 = find(sgn * (seg_y - target_90) >= 0, 1, 'first');
        if ~isempty(idx90)
            t90(end+1) = seg_t(idx90); %#ok<AGROW>
        end

        % Sovraelongazione massima [%] rispetto ad ampiezza effettiva
        over_mm = max(0, max(sgn * (seg_y - sp_new)));
        os_pct(end+1) = 100.0 * over_mm / abs(amp_eff); %#ok<AGROW>

        % Tempo di assestamento (banda +-5% di |amp_eff| mantenuta fino a fine finestra)
        tol = 0.05 * abs(amp_eff);
        fuori = find(abs(seg_y - sp_new) > tol);
        if isempty(fuori)
            t_set(end+1) = 0.0; %#ok<AGROW>
        elseif fuori(end) < length(seg_y)
            t_set(end+1) = seg_t(fuori(end) + 1); %#ok<AGROW>
        end
    end

    st = struct( ...
        'N', n_tot, ...
        't90_m', mean_or_nan(t90), 't90_s', std_or_nan(t90), 'n_t90', numel(t90), ...
        'os_m',  mean_or_nan(os_pct), 'os_s', std_or_nan(os_pct), 'n_os', numel(os_pct), ...
        'tset_m', mean_or_nan(t_set), 'tset_s', std_or_nan(t_set), 'n_tset', numel(t_set), ...
        'err_m', mean_or_nan(err_trk), 'err_s', std_or_nan(err_trk), ...
        'sat_n', sat_cnt ...
    );
end

function stampa_dir(titolo, r, s)
    fprintf('--- %s ---\n', titolo);
    fprintf('  Reale (N=%d, sat=%d): t90=%.2f±%.2f s (n=%d) | OS=%.1f±%.1f%% (n=%d) | t_ass=%.2f±%.2f s (n=%d) | |e|=%.1f±%.1f mm\n', ...
            r.N, r.sat_n, r.t90_m, r.t90_s, r.n_t90, r.os_m, r.os_s, r.n_os, r.tset_m, r.tset_s, r.n_tset, r.err_m, r.err_s);
    fprintf('  Simul (N=%d, sat=%d): t90=%.2f±%.2f s (n=%d) | OS=%.1f±%.1f%% (n=%d) | t_ass=%.2f±%.2f s (n=%d) | |e|=%.1f±%.1f mm\n', ...
            s.N, s.sat_n, s.t90_m, s.t90_s, s.n_t90, s.os_m, s.os_s, s.n_os, s.tset_m, s.tset_s, s.n_tset, s.err_m, s.err_s);
end

function v = mean_or_nan(x)
    if isempty(x), v = NaN; else, v = mean(x); end
end

function v = std_or_nan(x)
    if numel(x) < 2, v = NaN; else, v = std(x); end
end