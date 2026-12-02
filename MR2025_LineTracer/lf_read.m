function m = lf_read(rob)
%LF_READ  Read the measurements of the current sample.
%
%   m = lf_read(rob)
%
%   m.t      time since the start of the experiment [s]
%   m.x, m.y position of the rover base in the world frame [m]
%   m.wz     yaw rate (angular velocity about the vertical axis) [rad/s]
%   m.sens   the three line sensors [left middle right] (1 = floor, 0 = line);
%            NaN in the offline model
%   m.valid  true if all the data were received

m.t = rob.k*rob.dt;
switch lower(rob.cfg.backend)
    case 'coppelia'
        sim = rob.sim; id = rob.id; h = rob.h; buf = sim.simx_opmode_buffer;
        if ~rob.cfg.sync
            m.t = toc(rob.clock);
        end
        [rc1, p] = sim.simxGetObjectPosition(id, h.base, -1, buf);
        [rc2, ~, w] = sim.simxGetObjectVelocity(id, h.base, buf);
        s = nan(1, 3); rc3 = zeros(1, 3);
        for i = 1:3
            [rc3(i), s(i)] = sim.simxReadVisionSensor(id, h.sens(i), buf);
        end
        ok = sim.simx_return_ok;
        m.valid = (rc1 == ok) && (rc2 == ok) && all(rc3 == ok);
        p = double(p); w = double(w);
        if numel(p) < 2, p = [NaN NaN]; end
        if numel(w) < 3, w = [NaN NaN NaN]; end
        m.x = p(1); m.y = p(2); m.wz = w(3);
        m.sens = double(s);
    case 'model'
        m.x = rob.x(1); m.y = rob.x(2);
        m.wz = rob.cfg.model.K*(rob.w(2) - rob.w(1));
        m.sens = nan(1, 3);
        m.valid = true;
end
end
