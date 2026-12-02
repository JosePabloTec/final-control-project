function rob = lf_open(cfg)
%LF_OPEN  Connect to the rover (CoppeliaSim or offline model).
%
%   rob = lf_open(cfg)
%
%   rob.dt is the sample time of the loop [s]. Always close with lf_close.

rob.cfg = cfg;
rob.k   = 0;                       % number of completed steps
rob.cmd = [cfg.v0, cfg.v0];        % last wheel command [vL vR] (m/s)

switch lower(cfg.backend)
    % =====================================================================
    case 'coppelia'
        sim = remApi('remoteApi');     % remApi.m, remoteApiProto.m, library
        sim.simxFinish(-1);            % close old connections
        if cfg.sync
            port = cfg.port_sync;
        else
            port = cfg.port_async;
        end
        id = sim.simxStart('127.0.0.1', port, true, true, 5000, 5);
        if id < 0
            sim.delete();
            if cfg.sync
                error('lf_open:connect', ['Cannot connect on port %d. Open the ' ...
                    'scene in CoppeliaSim 4.1 (do not press Play) and try again.'], port);
            else
                error('lf_open:connect', ['Cannot connect on port %d. Press Play ' ...
                    'in CoppeliaSim first.'], port);
            end
        end
        rob.sim = sim;
        rob.id  = id;
        rob.h   = lf_handles(sim, id);
        if cfg.sync
            sim.simxSynchronous(id, true);
            sim.simxStartSimulation(id, sim.simx_opmode_blocking);
            [rc, dt] = sim.simxGetFloatingParameter(id, ...
                sim.sim_floatparam_simulation_time_step, sim.simx_opmode_blocking);
            if rc ~= sim.simx_return_ok
                dt = 0.05;
            end
            rob.dt = double(dt);
        else
            rob.dt = cfg.dt_async;
        end
        rob.clock = tic;
        lf_stream(rob, sim.simx_opmode_streaming);    % start data streaming
        % step until the streamed data are available
        valid = false;
        for i = 1:40
            rob = lf_next(rob);
            m = lf_read(rob);
            if m.valid
                valid = true;
                break
            end
        end
        if ~valid
            lf_close(rob);
            error('lf_open:data', 'No data received from CoppeliaSim.');
        end
        rob.k = 0;                     % the experiment starts now
        rob.clock = tic;
        fprintf('Connected to CoppeliaSim (%s mode), dt = %.3f s\n', ...
            ternary(cfg.sync, 'synchronous', 'asynchronous'), rob.dt);

    % =====================================================================
    case 'model'
        rob.dt   = cfg.model.dt;
        path     = lf_path_load(cfg.track);
        p0       = path.P(1, :);
        t0       = path.T(1, :);
        n0       = [-t0(2), t0(1)];             % left normal
        p0       = p0 + cfg.model.offset*n0;
        rob.x    = [p0(1); p0(2); atan2(t0(2), t0(1))];   % [x; y; psi]
        rob.w    = [cfg.v0; cfg.v0];             % actual wheel speeds (m/s)
        rob.queue = repmat([cfg.v0; cfg.v0], 1, cfg.model.delay + 1);
        fprintf('Offline model: K = %.3f, tau = %.3f s, dt = %.3f s\n', ...
            cfg.model.K, cfg.model.tau, rob.dt);
    otherwise
        error('lf_open:backend', 'Unknown backend "%s".', cfg.backend);
end
end

% -------------------------------------------------------------------------
function h = lf_handles(sim, id)
names = {'DynamicLeftJoint', 'DynamicRightJoint', 'LeftSensor', ...
         'MiddleSensor', 'RightSensor', 'LineTracerBase'};
hv = zeros(1, numel(names));
for i = 1:numel(names)
    [rc, hv(i)] = sim.simxGetObjectHandle(id, names{i}, sim.simx_opmode_blocking);
    if rc ~= sim.simx_return_ok
        error('lf_open:handle', 'Object "%s" not found in the scene.', names{i});
    end
end
h.left = hv(1); h.right = hv(2); h.sens = hv(3:5); h.base = hv(6);
end

function lf_stream(rob, mode)
sim = rob.sim; id = rob.id; h = rob.h;
sim.simxGetObjectPosition(id, h.base, -1, mode);
sim.simxGetObjectVelocity(id, h.base, mode);
for i = 1:3
    sim.simxReadVisionSensor(id, h.sens(i), mode);
end
end

function out = ternary(c, a, b)
if c, out = a; else, out = b; end
end
