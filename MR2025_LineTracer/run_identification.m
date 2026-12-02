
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
% For dv_step = 0.02:
%   - Calculates average steady-state yaw rate
%   - Calculates experimental static gain
%   - Calculates percentage difference from theory
%   - Estimates time constant using the 63.2% criterion

if nargin < 2 || isempty(t_hold), t_hold = 1; end
if nargin < 3 || isempty(t_step), t_step = 4; end
if nargin < 4 || isempty(cfg), cfg = lf_config(); end

% Initialize rover
rob = lf_open(cfg);

% Number of samples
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
% STATIC GAIN AND TIME CONSTANT CALCULATION
% ============================================================

if abs(dv_step - 0.02) < 1e-6

    % --------------------------------------------------------
    % 1. STEADY-STATE YAW RATE
    % --------------------------------------------------------

    % Last 3 seconds of experiment
    t_ss_start = t_hold + t_step - 3;
    t_ss_end = t_hold + t_step;

    idx_ss = log.t >= t_ss_start & log.t < t_ss_end;

    % Average steady-state yaw rate
    log.wz_ss = mean(log.wz(idx_ss));

    % --------------------------------------------------------
    % 2. EXPERIMENTAL STATIC GAIN
    % --------------------------------------------------------

    log.K_exp = log.wz_ss / dv_step;

    % Theoretical gain
    log.K_theoretical = 8.40;

    % Percentage difference
    log.error_percent = ...
        abs(log.K_exp - log.K_theoretical) / ...
        log.K_theoretical * 100;

    % --------------------------------------------------------
    % 3. TIME CONSTANT (63.2% CRITERION)
    % --------------------------------------------------------

    % Calculate 63.2% of steady-state yaw rate
    log.wz_63 = 0.632 * log.wz_ss;

    % Search only after the step is applied
    idx_step = find(log.t >= t_hold);

    % Determine crossing direction
    if log.wz_ss >= 0
        idx_cross = idx_step( ...
            log.wz(idx_step) >= log.wz_63);
    else
        idx_cross = idx_step( ...
            log.wz(idx_step) <= log.wz_63);
    end

    % Check whether threshold was reached
    if ~isempty(idx_cross)

        % First sample reaching 63.2%
        k_tau = idx_cross(1);

        % Time constant measured from step application
        log.tau = log.t(k_tau) - t_hold;

        % Sampling uncertainty (50 ms / 2)
        log.tau_uncertainty = log.dt / 2;

        % Store actual crossing measurement
        log.tau_cross_time = log.t(k_tau);
        log.wz_tau = log.wz(k_tau);

    else

        log.tau = NaN;
        log.tau_uncertainty = log.dt / 2;

        warning('The yaw rate did not reach the 63.2%% threshold.');

    end

    % --------------------------------------------------------
    % 4. DISPLAY RESULTS
    % --------------------------------------------------------

    fprintf('\n========== IDENTIFICATION RESULTS ==========\n');

    fprintf('Input difference:       %.4f m/s\n', dv_step);

    fprintf('Average yaw rate:       %.6f rad/s\n', ...
        log.wz_ss);

    fprintf('Experimental gain:      %.6f rad/m\n', ...
        log.K_exp);

    fprintf('Theoretical gain:       %.6f rad/m\n', ...
        log.K_theoretical);

    fprintf('Percentage difference:  %.2f %%\n', ...
        log.error_percent);

    if ~isnan(log.tau)

        fprintf('63.2%% threshold:        %.6f rad/s\n', ...
            log.wz_63);

        fprintf('Time constant:          %.3f +/- %.3f s\n', ...
            log.tau, log.tau_uncertainty);

    end

    fprintf('============================================\n');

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
hold on;

xlabel('Time [s]');
ylabel('Yaw rate \omega_z [rad/s]');

if abs(dv_step - 0.02) < 1e-6

    % Average steady-state yaw rate
    yline(log.wz_ss, '--r', 'Steady-state average');

    % 63.2% threshold
    yline(log.wz_63, '--g', '63.2% threshold');

    if ~isnan(log.tau)

        % Time constant marker
        xline(log.tau_cross_time, '--k', ...
            sprintf('\\tau = %.3f s', log.tau));

        title(sprintf( ...
            'Yaw Rate (Average = %.4f rad/s, \\tau = %.3f s)', ...
            log.wz_ss, log.tau));

    else

        title(sprintf( ...
            'Yaw Rate (Average = %.4f rad/s)', log.wz_ss));

    end

else

    title('Yaw Rate Response');

end

hold off;

end
