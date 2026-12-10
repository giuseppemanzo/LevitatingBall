%% 
%% valida_open_loop_v3.m — Validazione Plant-Only (Open-Loop) con parametri v3
clear; clc; close all;

model_name = 'PlantOnly_OpenLoop';
log_file   = 'ID_VAL100.log';

load('parametri_identificati.mat');

Kv_norm  = Kv_cal;
tau_up   = tau_up_cal;
tau_down = tau_down_cal;
b        = cv_cal;
alpha_h  = alpha_h_cal;
fc       = fc_cal;
Cv       = 0.0;
if exist('tau_a_cal', 'var'), tau_a = tau_a_cal; end

% 1. Caricamento log con timestamp reali (niente ricampionamento su u_real)
opts = detectImportOptions(log_file, 'FileType', 'text');
raw  = readmatrix(log_file, opts);
raw  = raw(all(~isnan(raw(:,1:6)), 2), 1:6);

resets = [0; find(diff(raw(:,1)) < 0); size(raw, 1)];
[~, best_seg] = max(diff(resets));
raw = raw(resets(best_seg)+1 : resets(best_seg+1), :);

t_real = (raw(:,1) - raw(1,1)) / 1000.0;
[t_real, idx_u] = unique(t_real, 'stable');
raw = raw(idx_u, :);

y_r = raw(:,3);
u_r = raw(:,4) / 420000.0;
n   = length(t_real);

% 2. Ricostruzione stati continui sui passi reali dt_k
k_sens_m = k_sens / 1000.0;
h_est    = min(max((H_tube - y_r/1000.0) / k_sens_m, 0.0), h_max);
h_smooth = movmean(h_est, 7);
v_est    = gradient(h_smooth, t_real);

q_est    = zeros(n, 1);
q_est(1) = u_r(1);
for k = 1:n-1
    dt_k     = t_real(k+1) - t_real(k);
    w_up     = 0.5 * (1 + tanh(20 * (u_r(k) - q_est(k))));
    tau_eff  = w_up * tau_up + (1 - w_up) * tau_down;
    q_est(k+1) = q_est(k) + (dt_k / tau_eff) * (u_r(k) - q_est(k));
end

load_system(model_name);

%% TEST A: Intero tracciato (0 - end) con u_real nativo
q0       = q_est(1);
idx_y0   = find(y_r > 50, 1, 'first');
if isempty(idx_y0), idx_y0 = 1; end
y0       = y_r(idx_y0);
h0       = min(max((H_tube - y0/1000.0) / k_sens_m, 0.0), h_max);
v0       = 0.0;
u_in     = [t_real, u_r];

set_param(model_name, 'StopTime', num2str(t_real(end)));
simOut    = sim(model_name);
y_sim_f   = simOut.y_sim(:);
t_sim_f   = (0:length(y_sim_f)-1)' * Ts;
y_full_ol = interp1(t_sim_f, y_sim_f, t_real, 'linear', 'extrap');

rmse_full_tot = sqrt(mean((y_r - y_full_ol).^2));
fit_full_tot  = 100 * (1 - norm(y_r - y_full_ol) / norm(y_r - mean(y_r)));

idx_4s       = t_real > 4.0;
rmse_full_4s = sqrt(mean((y_r(idx_4s) - y_full_ol(idx_4s)).^2));
fit_full_4s  = 100 * (1 - norm(y_r(idx_4s) - y_full_ol(idx_4s)) / ...
                           norm(y_r(idx_4s) - mean(y_r(idx_4s))));

%% TEST B: Finestre brevi da 1 s, 3 s e 5 s (con reset di q0, h0, v0 e y0)
win_durations = [1.0, 3.0, 5.0];
win_summary   = table();
win_plot_data = struct('t', {{}}, 'y', {{}});

fprintf('\n=========== VALIDAZIONE OPEN-LOOP v3 (%s) ===========\n', log_file);
fprintf('Parametri v3 : Kv=%.4f | tau_up=%.4f s | tau_down=%.4f s | b=%.5f\n', ...
        Kv_norm, tau_up, tau_down, b);
fprintf('Intero (0-end) : RMSE = %.2f mm | Fit = %.2f %%\n', rmse_full_tot, fit_full_tot);
fprintf('Intero (>4 s) : RMSE = %.2f mm | Fit = %.2f %%\n', rmse_full_4s,  fit_full_4s);
fprintf('--------------------------------------------------------------------------------\n');
fprintf('Finestra | N_win | RMSE Mean ± Std [mm] | Mediana | Fit Mean ± Std [%%] (N_fit)\n');

for w = 1:length(win_durations)
    T_w      = win_durations(w);
    starts_t = 4.0 : T_w : (t_real(end) - T_w);
    
    rmse_list = zeros(length(starts_t), 1);
    fit_list  = nan(length(starts_t), 1);
    
    for i = 1:length(starts_t)
        t0 = starts_t(i);
        t1 = t0 + T_w;
        idx_w = find(t_real >= t0 & t_real <= t1);
        k0 = idx_w(1);
        
        q0 = q_est(k0);
        h0 = h_est(k0);
        v0 = v_est(k0);
        y0 = y_r(k0);
        
        t_w  = t_real(idx_w) - t_real(k0);
        u_in = [t_w, u_r(idx_w)];
        
        set_param(model_name, 'StopTime', num2str(t_w(end)));
        out_w   = sim(model_name);
        y_raw_w = out_w.y_sim(:);
        t_raw_w = (0:length(y_raw_w)-1)' * Ts;
        y_w_s   = interp1(t_raw_w, y_raw_w, t_w, 'linear', 'extrap');
        y_w_r   = y_r(idx_w);
        
        rmse_list(i) = sqrt(mean((y_w_r - y_w_s).^2));
        denom = norm(y_w_r - mean(y_w_r));
        if denom > 15.0
            fit_list(i) = 100 * (1 - norm(y_w_r - y_w_s) / denom);
        end
        
        if T_w == 3.0
            win_plot_data.t{end+1} = t_real(idx_w); %#ok<SAGROW>
            win_plot_data.y{end+1} = y_w_s;         %#ok<SAGROW>
        end
    end
    
    n_fit = sum(~isnan(fit_list));
    fprintf('  %.1f s  |  %3d  |   %6.2f ± %5.2f     | %6.2f  |   %6.2f ± %5.2f %% (%d)\n', ...
            T_w, length(starts_t), mean(rmse_list), std(rmse_list), median(rmse_list), ...
            mean(fit_list, 'omitnan'), std(fit_list, 'omitnan'), n_fit);
    
    row_t = table(T_w, length(starts_t), mean(rmse_list), std(rmse_list), median(rmse_list), ...
                  mean(fit_list, 'omitnan'), std(fit_list, 'omitnan'), n_fit, ...
                  'VariableNames', {'Finestra_s','N_win','RMSE_mean','RMSE_std','RMSE_med','Fit_mean','Fit_std','N_fit'});
    win_summary = [win_summary; row_t]; %#ok<AGROW>
end
fprintf('================================================================================\n');

save('validazione_ol_v3.mat', 'log_file', 't_real', 'y_r', 'u_r', 'y_full_ol', ...
     'rmse_full_tot', 'fit_full_tot', 'rmse_full_4s', 'fit_full_4s', 'win_summary', 'win_plot_data');

%% Grafico riassuntivo
figure('Name', 'Validazione Open-Loop v3 - Timestamp Nativi', 'Color', 'w', 'Position', [80 80 1100 680]);
subplot(2,1,1);
plot(t_real, y_r, 'Color', [0.3 0.3 0.3], 'LineWidth', 1.2); hold on;
plot(t_real, y_full_ol, 'r', 'LineWidth', 1.3);
grid on; ylabel('Distanza [mm]'); ylim([0 530]);
legend('Reale (VL53L1X)', 'Simulato Open-Loop (0-end)', 'Location', 'best');
title(sprintf('Open-Loop Intero (%s) | RMSE (>4s) = %.1f mm | Fit (>4s) = %.1f%%', ...
              strrep(log_file,'_','\_'), rmse_full_4s, fit_full_4s));

subplot(2,1,2);
plot(t_real, y_r, 'Color', [0.3 0.3 0.3], 'LineWidth', 1.3); hold on;
p_w = [];
for i = 1:length(win_plot_data.t)
    p_w = plot(win_plot_data.t{i}, win_plot_data.y{i}, 'b', 'LineWidth', 1.4);
    plot(win_plot_data.t{i}(1), win_plot_data.y{i}(1), 'ko', 'MarkerSize', 4, 'MarkerFaceColor', 'y');
end
grid on; ylabel('Distanza [mm]'); xlabel('Tempo [s]'); ylim([0 530]);
if ~isempty(p_w)
    legend([findobj(gca,'Color',[0.3 0.3 0.3]), p_w], {'Reale (VL53L1X)', 'Predizioni Open-Loop (finestre 3 s)'}, 'Location', 'best');
end
title('Dinamica Locale: Predizioni Open-Loop su Finestre da 3 s (reset stati incluso y0)');