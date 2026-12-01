
function log = run_identification(dv_step, t_hold, t_step, cfg)
% RUN_IDENTIFICATION Open-loop step test for system identification.
%
% Example:
%   log = run_identification(0.02);
%
% For dv_step = 0.02, calculates:
%   - Average yaw rate over the last second
%   - Experimental steady-state gain K
%   - Theoretical gain (1/b)
%   - Percentage difference

if nargin < 2 || isempty(t_hold), t_hold = 1; end
if nargin < 3 || isempty(t_step), t_step = 4; end
if nargin < 4 || isempty(cfg), cfg = lf_config(); end

rob = lf_open(cfg);

N = round((t_hold + t_step)/rob.dt);

log.t = zeros(N, 1);
log.dv = log.t;
log.wz = log.t;
log.x = log.t;
log.y = log.t;

try
    for k = 1:N
        m = lf_read(rob);
        tk = (k - 1)*rob.dt;

        if tk < t_hold
            dv = 0;
        else
            dv = dv_step;
        end

        [rob, dva] = lf_drive(rob, cfg.v0, dv);

        log.t(k) = tk;
        log.dv(k) = dva;
        log.wz(k) = m.wz;
        log.x(k) = m.x;
        log.y(k) = m.y;

        rob = lf_next(rob);
    end

catch err
    lf_close(rob);
    rethrow(err);
end

lf_close(rob);

log.dt = rob.dt;
log.cfg = cfg;
log.dv_step = dv_step;
log.t_hold = t_hold;

% ============================================================
% STEADY-STATE GAIN CALCULATION (0.02 m/s TEST)
% ============================================================

if abs(dv_step - 0.02) < 1e-6

    % Select samples from the last second of the experiment
    t_ss_start = t_hold + t_step - 1;

    idx = log.t >= t_ss_start & ...
          log.t <= (t_hold + t_step);

    % Average yaw rate over the selected samples
    log.wz_ss = mean(log.wz(idx));

    % Experimental steady-state gain
    log.K_exp = log.wz_ss / dv_step;

    % Theoretical kinematic gain
    log.K_theoretical = 8.40;

    % Percentage difference
    log.error_percent = ...
        abs(log.K_exp - log.K_theoretical) / ...
        log.K_theoretical * 100;

    % Display results
    fprintf('\n===== SYSTEM IDENTIFICATION RESULTS =====\n');
    fprintf('Input difference:       %.4f m/s\n', dv_step);
    fprintf('Average yaw rate:       %.6f rad/s\n', log.wz_ss);
    fprintf('Experimental gain:      %.6f rad/s/(m/s)\n', log.K_exp);
    fprintf('Theoretical gain:       %.6f rad/s/(m/s)\n', ...
            log.K_theoretical);
    fprintf('Percentage difference:  %.2f %%\n', ...
            log.error_percent);
    fprintf('=========================================\n');

end

% Save experiment
fname = sprintf('id_dv%03d.mat', round(1000*abs(dv_step)));
save(fname, 'log');

fprintf('Saved %s (%d samples)\n', fname, N);

% Plot results
figure('Name', fname);

subplot(2, 1, 1);
stairs(log.t, log.dv, 'LineWidth', 1.2);
grid on;
ylabel('dv = v_R - v_L [m/s]');
title('Open-loop step test');

subplot(2, 1, 2);
plot(log.t, log.wz, '.-');
grid on;
xlabel('t [s]');
ylabel('Yaw rate \omega_z [rad/s]');

if abs(dv_step - 0.02) < 1e-6
    hold on;
    yline(log.wz_ss, '--r', 'Average steady-state yaw rate');
end

end
