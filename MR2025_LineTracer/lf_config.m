function cfg = lf_config()
%LF_CONFIG  Parameters of the line-follower rover and of the experiments.
%
%   cfg = lf_config()
%
%   Edit the values in this file (or overwrite fields of cfg in your scripts).
%
%   MR2025 Control Systems Design -- Final project starter kit.

% ---------------------------------------------------------------- backend
% 'coppelia' : CoppeliaSim 4.1.0 through the legacy remote API (remApi.m,
%              remoteApiProto.m and remoteApi.dll / .dylib in this folder).
% 'model'    : offline kinematic model of the rover (no CoppeliaSim needed).
%              Use it to test your scripts and your controllers before
%              going to the simulator.
cfg.backend    = 'coppelia';

% ---------------------------------------------------------------- CoppeliaSim
% Synchronous mode (recommended): MATLAB triggers every simulation step, so
% the sample time is exactly the scene time step (50 ms by default) and two
% runs with the same controller give the same result.
%   * Open the scene in CoppeliaSim but do NOT press Play: the script starts
%     and stops the simulation itself through port 19997.
% Asynchronous mode (fallback, cfg.sync = false): press Play in CoppeliaSim
% first; the scene script opens port 19999 and MATLAB paces the loop with
% the computer clock (sample time not guaranteed).
cfg.sync       = true;
cfg.port_sync  = 19997;
cfg.port_async = 19999;
cfg.dt_async   = 0.05;        % sample time used in asynchronous mode [s]

% ---------------------------------------------------------------- rover
cfg.r      = 0.027;           % wheel radius [m]
cfg.b      = 0.119;           % distance between the wheels [m]
cfg.v0     = 0.10;            % forward speed (vL + vR)/2 [m/s]
cfg.dv_max = 0.20;            % limit of dv = vR - vL [m/s] (keeps both wheels >= 0)

% ---------------------------------------------------------------- track
cfg.track  = 'path_bezier.csv';   % reference path of the scene you use

% ---------------------------------------------------------------- offline model
% Replace K, tau and delay by YOUR identified values before using the model
% to predict the behaviour of a controller.
cfg.model.K      = 1/cfg.b;   % yaw-rate gain  [ (rad/s) / (m/s) ]
cfg.model.tau    = 0.10;      % drive time constant [s]
cfg.model.delay  = 0;         % extra transport delay [samples]
cfg.model.dt     = 0.05;      % sample time [s]
cfg.model.offset = 0;         % initial lateral offset from the path [m] (left > 0)
cfg.model.v_lim  = 0.30;      % wheel speed limit [m/s]
end
