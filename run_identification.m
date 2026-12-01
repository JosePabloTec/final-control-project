
function log = run_identification(dv_step, t_hold, t_step, cfg)
% RUN_IDENTIFICATION Open-loop step test for system identification.
%
% Usage:
%   log = run_identification(0.02);
%   log = run_identification(0.04);
%
% Defaults:
%   t_hold = 1 s
%   t_step = 4 s
%   cfg = lf_config()
%
% For the 0.02 m/s test, calculates the experimental
% static gain and percentage difference from theory.

if nargin < 2 || isempty(t_hold), t_hold = 1; end
if nargin < 3 || isempty(t_step), t_step = 4; end
if nargin < 4 || isempty(cfg), cfg = lf_config(); end

% Initialize rover
rob = lf_open(cfg);

% Calculate number of samples
N = round((t_hold + t_step)/rob.dt);

% Initialize data vectors
log.t = zeros(N, 1);
log.dv = zeros(N, 1);
log.wz = zeros(N, 1);
log.x = zeros(N, 1);
log.y = zeros(N, 1);

try
    for k = 1:N

        % Read rover measurements
        m = lf_read(rob);

        % Calculate elapsed time
        tk = (k - 1)*rob.dt;

        % Apply step input after initial hold
        if tk < t_hold
            dv = 0;
        else
            dv = dv_step;
        end

        % Command rover
        [rob, dva] = lf_drive(rob, cfg.v0, dv);

        % Store measurements
        log.t(k) = tk;
        log.dv(k) = dva;
        log.wz(k) = m.wz;
        log.x(k) = m.x;
        log.y(k) = m.y;

        % Advance simulation
        rob = lf_next(rob);
    end

catch err
    lf_close(rob);
    rethrow(err);
end

% Close rover
lf_close(rob);

% Store experiment parameters
log.dt = rob.dt;
log.cfg = cfg;
log.dv_step = dv_step;
log.t_hold = t_hold;
log.t_step = t_step;

% ============================================================
% STATIC GAIN CALCULATION FOR THE 0.02 m/s TEST
% ============================================================

if abs(dv_step - 0.02) < 1e-6

    % Select last second of experiment
    t_ss_start = t_hold + t_step - 1;
    t_ss_end = t_hold + t_step;

    idx = log.t >= t_ss_start & log.t < t_ss_end;

    % Average steady-state yaw rate
    log.wz_ss = mean(log.wz(idx));

    % Experimental static gain
    log.K_exp = log.wz_ss / dv_step;

    % Theoretical static gain
    log.K_theoretical = 8.40;

    % Percentage difference
    log.error_percent = ...
        abs(log.K_exp - log.K_theoretical) / ...
        log.K_theoretical * 100;

    % Display results
    fprintf('\n========== STATIC GAIN RESULTS ==========\n');
    fprintf('Input difference:       %.4f m/s\n', dv_step);
    fprintf('Average yaw rate:       %.6f rad/s\n', log.wz_ss);
    fprintf('Experimental gain:      %.6f rad/s/(m/s)\n', ...
        log.K_exp);
    fprintf('Theoretical gain:       %.6f rad/s/(m/s)\n', ...
        log.K_theoretical);
    fprintf('Percentage difference:  %.2f %%\n', ...
        log.error_percent);
    fprintf('=========================================\n');

end

% ============================================================
% SAVE EXPERIMENT DATA
% ============================================================

fname = sprintf('id_dv%03d.mat', round(1000*abs(dv_step)));

save(fname, 'log');

fprintf('Saved %s (%d samples)\n', fname, N);

% ============================================================
% PLOT RESULTS
% ============================================================

figure('Name', fname);

% Applied input
subplot(2, 1, 1);

stairs(log.t, log.dv, 'LineWidth', 1.2);
grid on;

ylabel('dv = v_R - v_L [m/s]');
title('Open-Loop Step Test');

% Yaw-rate response
subplot(2, 1, 2);

plot(log.t, log.wz, '.-');
grid on;

xlabel('Time [s]');
ylabel('Yaw rate \omega_z [rad/s]');

if abs(dv_step - 0.02) < 1e-6

    hold on;

    yline(log.wz_ss, '--r', 'Average');

    title(sprintf( ...
        'Yaw Rate Response (Average = %.4f rad/s)', ...
        log.wz_ss));

else

    title('Yaw Rate Response');

end

end
