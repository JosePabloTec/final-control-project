function log = run_closed_loop(Cs, name, opts, cfg)
%RUN_CLOSED_LOOP  Run the rover around the track with your lateral controller.
%
%   log = run_closed_loop(Cs, name)
%   log = run_closed_loop(Cs, name, opts, cfg)
%
%   Cs    your continuous controller (tf object, proper), designed for the
%         plant  dv = vR - vL  ->  e (lateral error)
%   name  short label used in the file name and the plots, e.g. 'PID_rlocus'
%
%   opts (all optional)
%     opts.laps     number of laps to drive                       (default 2)
%     opts.Tmax     maximum duration [s]                          (default 60)
%     opts.ref      lateral reference r(t) [m] as a function handle,
%                   e.g. @(t) 0.02*(t >= 5 & t < 15) for a 2 cm step
%                                                       (default @(t) 0)
%     opts.ff       curvature feed-forward gain (0 = off)        (default 0)
%                   dv_ff = opts.ff * v0 * kappa / K   (Strategy 2)
%     opts.K        identified yaw-rate gain, used only by the feed-forward
%
%   Control law (negative feedback):  dv = C(z) [ r - e ]  (+ feed-forward)
%   e > 0 means the rover is LEFT of the path; dv > 0 turns LEFT.
%
%   The log is saved to run_<name>.mat. Metrics: lf_metrics(log).

if nargin < 2 || isempty(name), name = 'run'; end
if nargin < 3, opts = struct(); end
if nargin < 4 || isempty(cfg), cfg = lf_config(); end
if ~isfield(opts, 'laps'), opts.laps = 2; end
if ~isfield(opts, 'Tmax'), opts.Tmax = 60; end
if ~isfield(opts, 'ref'),  opts.ref = @(t) 0; end
if ~isfield(opts, 'ff'),   opts.ff = 0; end
if ~isfield(opts, 'K'),    opts.K = 1/cfg.b; end

path = lf_path_load(cfg.track);
rob  = lf_open(cfg);
T    = rob.dt;
c    = dctrl_create(Cs, T);
Nmax = ceil(opts.Tmax/T) + 1;
z    = nan(Nmax, 1);
log  = struct('t', z, 'x', z, 'y', z, 'e', z, 'r', z, 'dv', z, 's', z, ...
              'kappa', z, 'sens', nan(Nmax, 3));
try
    % ---- 1) roll-out: 0.5 s straight to find the direction of travel ----
    m = lf_read(rob);
    [~, s0, kk] = lf_lateral_error(path, m.x, m.y);
    nroll = max(1, round(0.5/T));
    for i = 1:nroll
        rob = lf_drive(rob, cfg.v0, 0);
        rob = lf_next(rob);
    end
    m = lf_read(rob);
    [~, s1, kk] = lf_lateral_error(path, m.x, m.y, kk);
    ds = mod(s1 - s0 + path.L/2, path.L) - path.L/2;
    path.dir = sign(ds) + (ds == 0);
    fprintf('Direction of travel: %s the order of %s\n', ...
        ternary(path.dir > 0, 'along', 'against'), cfg.track);
    [~, s_prev, kk] = lf_lateral_error(path, m.x, m.y, kk);

    % ---- 2) closed loop ----
    progress = 0;
    t0 = rob.k*T;
    n = 0;
    while n < Nmax
        m = lf_read(rob);
        t = rob.k*T - t0;
        [e, s, kk, ~, kap] = lf_lateral_error(path, m.x, m.y, kk);
        progress = progress + mod(s - s_prev + path.L/2, path.L) - path.L/2;
        s_prev = s;
        r = opts.ref(t);
        [dv, c] = dctrl_update(c, r - e, -cfg.dv_max, cfg.dv_max);
        dv_ff = opts.ff*cfg.v0*kap/opts.K;
        [rob, dva] = lf_drive(rob, cfg.v0, dv + dv_ff);
        n = n + 1;
        log.t(n) = t; log.x(n) = m.x; log.y(n) = m.y; log.e(n) = e;
        log.r(n) = r; log.dv(n) = dva; log.s(n) = progress; log.kappa(n) = kap;
        log.sens(n, :) = m.sens;
        if progress >= opts.laps*path.L
            break
        end
        rob = lf_next(rob);
    end
catch err
    lf_close(rob);
    rethrow(err);
end
lf_close(rob);

fn = fieldnames(log);
for i = 1:numel(fn)
    v = log.(fn{i});
    log.(fn{i}) = v(1:n, :);
end
log.name = name; log.dt = T; log.cfg = cfg; log.opts = opts; log.path = path;
log.Cs = Cs; log.Cd = c.Cd; log.L = path.L; log.laps = progress/path.L;
save(sprintf('run_%s.mat', name), 'log');
fprintf('Saved run_%s.mat: %.2f laps in %.1f s\n', name, log.laps, log.t(end));
lf_metrics(log, true);
lf_plot_run(log);
end

function out = ternary(c, a, b)
if c, out = a; else, out = b; end
end
