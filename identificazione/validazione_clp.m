%% valida_closed_loop_v3.m — Validazione MIL Closed-Loop su ID_VAL100.log (parametri v3)
clear; clc; close all;

model_name = 'DigitalTwin';
log_file   = 'ID_VAL100.log';

load('parametri_identificati.mat');

% Parametri PID embedded STM32 e parametri fisici/modello v3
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

T_sim   = t_real(end);
t_grid  = (0:floor(T_sim/Ts))' * Ts;
y_ref_g = interp1(t_real, y_real,  t_grid, 'linear',   'extrap');
u_ref_g = interp1(t_real, u_real,  t_grid, 'previous', 'extrap');
sp_g    = interp1(t_real, sp_real, t_grid, 'previous', 'extrap');

% Condizioni iniziali fisiche (q0, y0, h0, v0)
k_sens_m = k_sens / 1000.0;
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
simOut = sim(model_name);

y_sim = simOut.y_sim(:);
u_sim = simOut.duty_output(:);
n     = min([length(t_grid), length(y_sim), length(u_sim)]);

t_g  = t_grid(1:n);
y_r  = y_ref_g(1:n);
y_s  = y_sim(1:n);
u_r  = u_ref_g(1:n);
u_s  = u_sim(1:n);
sp_v = sp_g(1:n);

% Metriche globali su ID_VAL100 (0-end e > 4 s)
idx_4s   = t_g > 4.0;
rmse_tot = sqrt(mean((y_r - y_s).^2));
rmse_4s  = sqrt(mean((y_r(idx_4s) - y_s(idx_4s)).^2));
fit_tot  = 100 * (1 - norm(y_r - y_s) / norm(y_r - mean(y_r)));
fit_4s   = 100 * (1 - norm(y_r(idx_4s) - y_s(idx_4s)) / norm(y_r(idx_4s) - mean(y_r(idx_4s))));

% Metriche direzionali (salita dSP < 0, discesa dSP > 0)
step_idx = find(abs(diff(sp_v)) > 20) + 1;
step_idx = step_idx(t_g(step_idx) > 4.0);

r_salita  = analizza_transitori(t_g, sp_v, y_r, u_r, step_idx, 'salita');
r_discesa = analizza_transitori(t_g, sp_v, y_r, u_r, step_idx, 'discesa');
s_salita  = analizza_transitori(t_g, sp_v, y_s, u_s, step_idx, 'salita');
s_discesa = analizza_transitori(t_g, sp_v, y_s, u_s, step_idx, 'discesa');

save('validazione_cl_val100_v3.mat', ...
     't_g', 'sp_v', 'y_r', 'y_s', 'u_r', 'u_s', ...
     'rmse_tot', 'rmse_4s', 'fit_tot', 'fit_4s', ...
     'r_salita', 'r_discesa', 's_salita', 's_discesa', 'q0', 'y0', 'h0', 'v0');

fprintf('\n================ RISULTATI VALIDAZIONE v3 (ID_VAL100) ================\n');
fprintf('Condizioni iniziali: q0=%.3f | y0=%.1f mm | h0=%.4f m | v0=%.4f m/s\n', q0, y0, h0, v0);
fprintf('RMSE Posizione (0-end / >4 s) : %.2f mm / %.2f mm\n', rmse_tot, rmse_4s);
fprintf('Fit NRMSE (0-end / >4 s)      : %.2f %% / %.2f %%\n', fit_tot, fit_4s);
stampa_dir('SALITA (dSP < 0, y cala)', r_salita, s_salita);
stampa_dir('DISCESA (dSP > 0, y sale)', r_discesa, s_discesa);
fprintf('=========================================================================\n');

figure('Name', 'Validazione MIL Anello Chiuso v3 - ID_VAL100', 'Color', 'w', 'Position', [80 80 1050 620]);
subplot(2,1,1);
plot(t_g, sp_v, 'k--', 'LineWidth', 1.0); hold on;
plot(t_g, y_r, 'Color', [0.35 0.35 0.35], 'LineWidth', 1.2);
plot(t_g, y_s, 'b', 'LineWidth', 1.4);
grid on; ylabel('Distanza VL53L1X [mm]');
legend('Setpoint [mm]', 'Reale', 'Simulato', 'Location', 'best');
title(sprintf('Validazione ID\\_VAL100 | FIT (>4s) = %.1f%% | RMSE (>4s) = %.1f mm', fit_4s, rmse_4s));

subplot(2,1,2);
plot(t_g, u_r, 'Color', [0.35 0.35 0.35], 'LineWidth', 1.0); hold on;
plot(t_g, u_s, 'r', 'LineWidth', 1.1);
grid on; ylabel('Duty Cycle [-]'); xlabel('Tempo [s]'); ylim([0 1.05]);
legend('Duty Reale', 'Duty Simulato', 'Location', 'best');

%% --- Funzioni locali ---
function st = analizza_transitori(t, sp, y, u, step_idx, dir_mode)
    t90 = []; os_pct = []; t_set = []; err_trk = [];
    sat_any = []; sat_high = []; sat_low = [];
    sat_cnt = 0; sat_high_cnt = 0; sat_low_cnt = 0; n_tot = 0;

    for i = 1:length(step_idx)
        k0 = step_idx(i);
        if i < length(step_idx)
            k1 = step_idx(i+1) - 1;
        else
            k1 = length(t);
        end
        if k1 <= k0 + 2 || k0 < 2, continue; end

        d_sp = sp(k0) - sp(k0 - 1);
        if strcmp(dir_mode, 'salita')  && ~(d_sp < 0), continue; end
        if strcmp(dir_mode, 'discesa') && ~(d_sp > 0), continue; end

        y_init  = mean(y(max(1, k0-2):k0-1));
        sp_new  = sp(k0);
        amp_eff = sp_new - y_init;
        if abs(amp_eff) < 5.0, continue; end

        n_tot = n_tot + 1;
        sgn   = sign(amp_eff);
        seg_t = t(k0:k1) - t(k0);
        seg_y = y(k0:k1);
        seg_u = u(k0:k1);

        is_hi = any(seg_u >= 0.99);
        is_lo = any(seg_u <= 0.01);
        is_any = is_hi || is_lo;

        sat_high(end+1) = is_hi; %#ok<AGROW>
        sat_low(end+1)  = is_lo; %#ok<AGROW>
        sat_any(end+1)  = is_any; %#ok<AGROW>

        sat_high_cnt = sat_high_cnt + double(is_hi);
        sat_low_cnt  = sat_low_cnt  + double(is_lo);
        sat_cnt      = sat_cnt      + double(is_any);

        err_trk(end+1) = mean(abs(seg_y - sp_new)); %#ok<AGROW>

        target_90 = y_init + 0.90 * amp_eff;
        idx90 = find(sgn * (seg_y - target_90) >= 0, 1, 'first');
        if ~isempty(idx90), t90(end+1) = seg_t(idx90); end %#ok<AGROW>

        over_mm = max(0, max(sgn * (seg_y - sp_new)));
        os_pct(end+1) = 100.0 * over_mm / abs(amp_eff); %#ok<AGROW>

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
        'sat_n', sat_cnt, 'sat_high_n', sat_high_cnt, 'sat_low_n', sat_low_cnt, ...
        'flag_sat_any', sat_any, 'flag_sat_high', sat_high, 'flag_sat_low', sat_low ...
    );
end

function stampa_dir(titolo, r, s)
    fprintf('--- %s ---\n', titolo);
    fprintf('  Reale (N=%d, sat=%d [hi=%d, lo=%d]): t90=%.2f±%.2f s (n=%d) | OS=%.1f±%.1f%% (n=%d) | t_ass=%.2f±%.2f s (n=%d) | |e|=%.1f±%.1f mm\n', ...
            r.N, r.sat_n, r.sat_high_n, r.sat_low_n, r.t90_m, r.t90_s, r.n_t90, r.os_m, r.os_s, r.n_os, r.tset_m, r.tset_s, r.n_tset, r.err_m, r.err_s);
    fprintf('  Simul (N=%d, sat=%d [hi=%d, lo=%d]): t90=%.2f±%.2f s (n=%d) | OS=%.1f±%.1f%% (n=%d) | t_ass=%.2f±%.2f s (n=%d) | |e|=%.1f±%.1f mm\n', ...
            s.N, s.sat_n, s.sat_high_n, s.sat_low_n, s.t90_m, s.t90_s, s.n_t90, s.os_m, s.os_s, s.n_os, s.tset_m, s.tset_s, s.n_tset, s.err_m, s.err_s);
end

function v = mean_or_nan(x)
    if isempty(x), v = NaN; else, v = mean(x); end
end

function v = std_or_nan(x)
    if numel(x) < 2, v = NaN; else, v = std(x); end
end