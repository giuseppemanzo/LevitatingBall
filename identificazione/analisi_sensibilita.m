%% analisi_sensibilita_v3.m — Multi-Start (Identificabilità) e Sensibilità Locale OAT
clear; clc; close all;

model_name = 'DigitalTwin';
train_file = 'ID_TRAIN100.log';
val_file   = 'ID_VAL100.log';

load('parametri_identificati.mat');

% Variabili base richieste da DigitalTwin.slx
alpha_h = alpha_h_cal;  fc = fc_cal;  Cv = 0.0;
Kp = 0.0013;  Ki = 0.00016;  Kd = 0.00070;  out_max = 1.000;
tau_a = tau_a_cal;

% Caricamento dataset di Training e Validazione
tr = carica_log(train_file, Ts, H_tube, h_max, k_sens, y_bottom);
va = carica_log(val_file,   Ts, H_tube, h_max, k_sens, y_bottom);

% Scale fisiche caratteristiche coerenti con calibra_closed_loop_v3.m
cost_cfg = struct( ...
    'Ts',       Ts, ...
    'scale_y',  25.0, ...    % [mm]
    'scale_vy', 100.0, ...   % [mm/s] (velocità fisica = diff(y)/Ts)
    'scale_u',  0.10, ...    % [-] (aderenza al duty reale, non energia)
    'w_y',      1.0, ...
    'w_vy',     0.5, ...
    'w_u',      0.5 ...
);

load_system(model_name);

%% ========================================================================
%  PARTE 1: MULTI-START & COSTO NORMALIZZATO (Identificabilità parametri)
%  ========================================================================
fprintf('Avvio Parte 1 (v3): Ottimizzazione Multi-Start da 5 punti iniziali...\n');

lb = [6.50, 0.04, 0.30, 0.0000];
ub = [10.0, 0.85, 4.50, 0.0025];

P0_list = [
    7.80, 0.16, 1.20, 0.0010;   % 1. Baseline fisica nominale
    6.80, 0.10, 0.80, 0.0003;   % 2. Ventola reattiva, basso attrito
    8.80, 0.35, 2.20, 0.0018;   % 3. Ventola lenta, alto attrito
    7.40, 0.40, 0.50, 0.0005;   % 4. Quasi simmetrica (tau_up ~ tau_down)
    7.10, 0.12, 2.50, 0.0001;   % 5. Forte asimmetria, attrito quasi nullo
];

n_starts    = size(P0_list, 1);
res_ms      = zeros(n_starts, 8); % [Kv, tau_up, tau_down, b, J_norm, fit_tr, fit_va, rmse_va]
has_fmincon = exist('fmincon', 'file') == 2;

for s = 1:n_starts
    p_init = P0_list(s, :);
    imposta_sim(model_name, tr);

    obj_fun = @(p) costo_normalizzato_v3(p, lb, ub, model_name, tr.y_r, tr.u_r, cost_cfg);

    if has_fmincon
        opts_con = optimoptions('fmincon', 'Display', 'off', 'MaxIterations', 120, ...
                                'StepTolerance', 1e-4, 'FunctionTolerance', 1e-4, ...
                                'FiniteDifferenceType', 'central', ...
                                'TypicalX', [8.5, 0.3, 1.5, 0.001], ...
                                'FiniteDifferenceStepSize', [2e-2, 1e-2, 5e-2, 2e-4]);
        [p_opt, J_opt] = fmincon(obj_fun, p_init, [], [], [], [], lb, ub, [], opts_con);
    else
        opts_fms = optimset('Display', 'off', 'MaxIter', 200, 'TolX', 1e-3, 'TolFun', 1e-3);
        [p_opt, J_opt] = fminsearch(obj_fun, p_init, opts_fms);
        p_opt = min(max(p_opt, lb), ub);
        J_opt = obj_fun(p_opt);
    end

    [~, fit_tr]       = valuta_modello(model_name, tr, p_opt);
    [rmse_va, fit_va] = valuta_modello(model_name, va, p_opt);

    res_ms(s, :) = [p_opt, J_opt, fit_tr, fit_va, rmse_va];
    fprintf('  Run %d/%d -> Kv=%.3f, tau_up=%.3f, tau_down=%.3f, b=%.5f | J=%.3f | Fit Val=%.1f%%\n', ...
            s, n_starts, p_opt(1), p_opt(2), p_opt(3), p_opt(4), J_opt, fit_va);
end

fprintf('\n================= TABELLA MULTI-START v3 (IDENTIFICABILITÀ) =================\n');
fprintf('Run |  Kv [m/s] | tau_up [s] | tau_dn [s] |  b [N*s/m] | J_norm | Fit_TR | Fit_VAL | RMSE_VAL\n');
fprintf('--------------------------------------------------------------------------------------------\n');
for s = 1:n_starts
    fprintf(' %d  |   %6.3f  |   %6.4f   |   %6.4f   |  %8.5f  | %6.3f | %5.1f%% |  %5.1f%% | %5.1f mm\n', ...
            s, res_ms(s,1), res_ms(s,2), res_ms(s,3), res_ms(s,4), ...
            res_ms(s,5), res_ms(s,6), res_ms(s,7), res_ms(s,8));
end
fprintf('--------------------------------------------------------------------------------------------\n');
fprintf('Media ± Std:\n');
fprintf('  Kv       = %.4f ± %.4f m/s\n', mean(res_ms(:,1)), std(res_ms(:,1)));
fprintf('  tau_up   = %.4f ± %.4f s\n',   mean(res_ms(:,2)), std(res_ms(:,2)));
fprintf('  tau_down = %.4f ± %.4f s\n',   mean(res_ms(:,3)), std(res_ms(:,3)));
fprintf('  b        = %.5f ± %.5f N*s/m\n', mean(res_ms(:,4)), std(res_ms(:,4)));
fprintf('============================================================================================\n');

%% ========================================================================
%  PARTE 2: ANALISI DI SENSIBILITÀ LOCALE OAT (su ID_VAL100 attorno al best)
%  ========================================================================
[~, best_idx] = min(res_ms(:, 5));
p_base        = res_ms(best_idx, 1:4);
param_names   = {'K_v', '\tau_{up}', '\tau_{down}', 'b'};
deltas        = [-0.20, -0.10, 0.0, 0.10, 0.20];

[rmse_base, fit_base] = valuta_modello(model_name, va, p_base);

rmse_oat = zeros(4, length(deltas));
fit_oat  = zeros(4, length(deltas));

for i = 1:4
    for j = 1:length(deltas)
        if deltas(j) == 0.0
            rmse_oat(i, j) = rmse_base;
            fit_oat(i, j)  = fit_base;
        else
            p_pert    = p_base;
            p_pert(i) = p_base(i) * (1 + deltas(j));
            [rmse_oat(i, j), fit_oat(i, j)] = valuta_modello(model_name, va, p_pert);
        end
    end
end

% Pendenza normalizzata locale nell'intorno +-10%: |RMSE(+10%) - RMSE(-10%)| / (0.20 * RMSE_base)
sens_idx = zeros(4, 1);
for i = 1:4
    sens_idx(i) = abs(rmse_oat(i, 4) - rmse_oat(i, 2)) / (0.20 * rmse_base);
end

fprintf('\n=== SENSIBILITÀ LOCALE OAT v3 SU ID_VAL100 (Best Run %d, RMSE=%.2f mm) ===\n', best_idx, rmse_base);
fprintf('Parametro |  -20%% [mm] |  -10%% [mm] |  Base [mm] |  +10%% [mm] |  +20%% [mm] | Indice S_i\n');
fprintf('--------------------------------------------------------------------------------------------\n');
names_plain = {'Kv', 'tau_up', 'tau_down', 'b'};
for i = 1:4
    fprintf('%-9s |   %6.2f   |   %6.2f   |   %6.2f   |   %6.2f   |   %6.2f   |   %6.3f\n', ...
            names_plain{i}, rmse_oat(i,1), rmse_oat(i,2), rmse_oat(i,3), rmse_oat(i,4), rmse_oat(i,5), sens_idx(i));
end
fprintf('============================================================================================\n');

save('risultati_sensibilita_v3.mat', 'P0_list', 'res_ms', 'p_base', 'best_idx', 'deltas', 'rmse_oat', 'fit_oat', 'sens_idx', 'cost_cfg');

%% Grafico riassuntivo per il report / tesi
figure('Name', 'Analisi di Sensibilità Parametrica v3 - Digital Twin', 'Color', 'w', 'Position', [80 80 1000 650]);

subplot(2,1,1);
hold on; grid on;
markers = {'-o', '-s', '-^', '-d'};
for i = 1:4
    plot(deltas * 100, rmse_oat(i, :), markers{i}, 'LineWidth', 1.6, 'MarkerSize', 6);
end
xlabel('Variazione percentuale del parametro [%]');
ylabel('RMSE Validazione (>4s) [mm]');
legend(param_names, 'Location', 'best');
title(sprintf('Sensibilità Locale OAT v3 attorno all''Ottimo (Run %d | RMSE = %.1f mm)', best_idx, rmse_base));

subplot(2,1,2);
barh(1:4, sens_idx, 'FaceColor', [0.2 0.45 0.75]);
set(gca, 'YTick', 1:4, 'YTickLabel', param_names, 'YDir', 'reverse');
grid on; xlabel('Indice di Sensibilità Normalizzato S_i [-]');
title('Classifica di Sensibilità Parametrica (pendenza normalizzata su ±10%)');

%% ========================================================================
%  FUNZIONI LOCALI
%  ========================================================================
function d = carica_log(filename, Ts, H_tube, h_max, k_sens, y_bottom)
    opts = detectImportOptions(filename, 'FileType', 'text');
    raw  = readmatrix(filename, opts);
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

    T_sim  = t_real(end);
    t_grid = (0:floor(T_sim/Ts))' * Ts;

    d.T_sim  = T_sim;
    d.t_grid = t_grid;
    d.y_r    = interp1(t_real, y_real,  t_grid, 'linear',   'extrap');
    d.u_r    = interp1(t_real, u_real,  t_grid, 'previous', 'extrap');
    d.sp_sim = [t_real, sp_real];

    k_sens_m = k_sens / 1000.0;
    d.q0     = d.u_r(1);
    idx_y0   = find(d.y_r > 50, 1, 'first');
    if isempty(idx_y0), idx_y0 = 1; end
    d.y0     = d.y_r(idx_y0);
    d.h0     = min(max((H_tube - d.y0/1000.0) / k_sens_m, 0.0), h_max);
    if d.y0 >= (y_bottom - 10.0)
        d.v0 = 0.0;
    else
        k_end = min(idx_y0 + 4, length(d.y_r));
        h_seg = (H_tube - d.y_r(idx_y0:k_end)/1000.0) / k_sens_m;
        p_lin = polyfit(t_grid(idx_y0:k_end), h_seg, 1);
        d.v0  = p_lin(1);
    end
end

function imposta_sim(mdl, d)
    assignin('base', 'q0',     d.q0);
    assignin('base', 'y0',     d.y0);
    assignin('base', 'h0',     d.h0);
    assignin('base', 'v0',     d.v0);
    assignin('base', 'sp_sim', d.sp_sim);
    set_param(mdl, 'StopTime', num2str(d.T_sim));
end

function J = costo_normalizzato_v3(p, lb, ub, mdl, y_ref, u_ref, cfg)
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
        n   = min([length(y_s), length(y_ref), length(u_s)]);
        if n < 5, J = 1e9; return; end

        yr = y_ref(1:n); ys = y_s(1:n);
        ur = u_ref(1:n); us = u_s(1:n);

        vy_r = diff(yr) / cfg.Ts;
        vy_s = diff(ys) / cfg.Ts;

        term_y  = mean(((yr - ys) / cfg.scale_y).^2);
        term_vy = mean(((vy_r - vy_s) / cfg.scale_vy).^2);
        term_u  = mean(((ur - us) / cfg.scale_u).^2);

        J = cfg.w_y * term_y + cfg.w_vy * term_vy + cfg.w_u * term_u;
        if ~isfinite(J), J = 1e9; end
    catch
        J = 1e9;
    end
end

function [rmse_4s, fit_4s] = valuta_modello(mdl, d, p)
    imposta_sim(mdl, d);
    assignin('base', 'Kv_norm',  p(1));
    assignin('base', 'tau_up',   p(2));
    assignin('base', 'tau_down', p(3));
    assignin('base', 'b',        p(4));

    simOut = sim(mdl);
    y_s    = simOut.y_sim(:);
    n      = min(length(d.t_grid), length(y_s));
    t_g    = d.t_grid(1:n);
    y_r    = d.y_r(1:n);
    y_s    = y_s(1:n);

    idx_4s  = t_g > 4.0;
    rmse_4s = sqrt(mean((y_r(idx_4s) - y_s(idx_4s)).^2));
    fit_4s  = 100 * (1 - norm(y_r(idx_4s) - y_s(idx_4s)) / norm(y_r(idx_4s) - mean(y_r(idx_4s))));
end