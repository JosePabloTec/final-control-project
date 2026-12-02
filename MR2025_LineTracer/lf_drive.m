function [rob, dv] = lf_drive(rob, v, dv)
%LF_DRIVE  Command the forward speed and the speed difference of the wheels.
%
%   [rob, dv_applied] = lf_drive(rob, v, dv)
%
%   v    forward speed (vL + vR)/2 [m/s]
%   dv   speed difference vR - vL [m/s]; dv > 0 turns LEFT (counter-clockwise)
%
%   dv is limited to +/- cfg.dv_max; the limited value is returned. The
%   command is applied during the next call to lf_next.

dv = min(max(dv, -rob.cfg.dv_max), rob.cfg.dv_max);
vL = v - dv/2;
vR = v + dv/2;
rob.cmd = [vL, vR];
switch lower(rob.cfg.backend)
    case 'coppelia'
        sim = rob.sim; id = rob.id; r = rob.cfg.r;
        sim.simxPauseCommunication(id, 1);     % send both in the same packet
        sim.simxSetJointTargetVelocity(id, rob.h.left,  vL/r, sim.simx_opmode_oneshot);
        sim.simxSetJointTargetVelocity(id, rob.h.right, vR/r, sim.simx_opmode_oneshot);
        sim.simxPauseCommunication(id, 0);
    case 'model'
        % nothing to send: lf_next applies rob.cmd
end
end
