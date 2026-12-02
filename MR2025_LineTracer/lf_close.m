function rob = lf_close(rob)
%LF_CLOSE  Stop the rover and close the connection.
%
%   rob = lf_close(rob)

switch lower(rob.cfg.backend)
    case 'coppelia'
        sim = rob.sim; id = rob.id;
        sim.simxPauseCommunication(id, 1);
        sim.simxSetJointTargetVelocity(id, rob.h.left,  0, sim.simx_opmode_oneshot);
        sim.simxSetJointTargetVelocity(id, rob.h.right, 0, sim.simx_opmode_oneshot);
        sim.simxPauseCommunication(id, 0);
        if rob.cfg.sync
            sim.simxSynchronousTrigger(id);
            sim.simxGetPingTime(id);
            sim.simxStopSimulation(id, sim.simx_opmode_blocking);
        else
            sim.simxGetPingTime(id);
        end
        sim.simxFinish(id);
        sim.delete();
        fprintf('Connection closed.\n');
    case 'model'
        % nothing to do
end
end
