function rob = lf_next(rob)
%LF_NEXT  Advance the experiment by one sample time.
%
%   rob = lf_next(rob)
%
%   CoppeliaSim, synchronous mode: triggers one simulation step and waits
%   until it is finished. Asynchronous mode: waits for the next multiple of
%   dt of the computer clock. Offline model: integrates the kinematics.

switch lower(rob.cfg.backend)
    case 'coppelia'
        if rob.cfg.sync
            rob.sim.simxSynchronousTrigger(rob.id);
            rob.sim.simxGetPingTime(rob.id);       % wait for the step to finish
        else
            tnext = (rob.k + 1)*rob.dt;
            while toc(rob.clock) < tnext
                pause(0.001);
            end
        end
    case 'model'
        P  = rob.cfg.model;
        % transport delay (in samples) of the wheel commands
        rob.queue = [rob.queue(:, 2:end), rob.cmd(:)];
        wcmd = rob.queue(:, 1);
        wcmd = min(max(wcmd, -P.v_lim), P.v_lim);
        nsub = 10; h = rob.dt/nsub;
        a = exp(-h/max(P.tau, 1e-6));
        for i = 1:nsub
            rob.w = a*rob.w + (1 - a)*wcmd;          % first-order drive
            v   = 0.5*(rob.w(1) + rob.w(2));
            wz  = P.K*(rob.w(2) - rob.w(1));
            rob.x = rob.x + h*[v*cos(rob.x(3)); v*sin(rob.x(3)); wz];
        end
end
rob.k = rob.k + 1;
end
