%% ID_TEMPLATE  System identification of the rover (Part A of the project).
%
%  Complete every block marked TODO. Run the step tests first, e.g.
%     run_identification(0.02);      % creates id_dv020.mat
%     run_identification(0.04);      % creates id_dv040.mat (validation)
%
%  Model to identify (yaw rate per unit of speed difference):
%        Wz(s)       K
%       ------ = ---------- e^{-theta s}
%       DV(s)    tau s + 1
%
%  MR2025 Control Systems Design -- Final project.

clear; close all;
cfg = lf_config();

%% 1) Load the estimation data set
D = load('id_dv020.mat'); est = D.log;
t = est.t; dv = est.dv; wz = est.wz;
t_step = est.t_hold;                       % instant of the step [s]

figure; plot(t, wz, '.-'); grid on;
xlabel('t [s]'); ylabel('\omega_z [rad/s]'); title('Estimation data');

%% 2) Static gain K  (TODO)
%  Average the yaw rate over the last second of the test and divide by the
%  amplitude of the step. Compare with the kinematic value 1/b.
wz_ss = 0.1677;      % TODO
K     = wz_ss / 0.02;      % TODO
fprintf('K = %.3f (rad/s)/(m/s)   kinematic 1/b = %.3f\n', K, 1/cfg.b);

%% 3) Time constant tau and delay theta  (TODO)
%  Find the time at which wz reaches 63.2 %% of wz_ss (measured from the
%  step), and decide whether a dead time theta is needed. Remember that the
%  data are sampled every est.dt seconds: state the resolution of your
%  estimate.
tau   = 0.025;      % TODO
theta = 0;        % TODO (multiple of est.dt, or 0)

%% 4) Compare model and data (estimation set)
s = tf('s');
Gw = K/(tau*s + 1);
if theta > 0
    Gw = Gw*exp(-theta*s);
end
wz_model = lsim(Gw, dv, t);
figure; plot(t, wz, '.', t, wz_model, '-'); grid on;
legend('data', 'model'); xlabel('t [s]'); ylabel('\omega_z [rad/s]');
title('Model vs estimation data');

%% 5) Validation on the second data set  (TODO: comment on the fit)
V = load('id_dv040.mat'); val = V.log;
wz_val = lsim(Gw, val.dv, val.t);
fit_pct = 100*(1 - norm(val.wz - wz_val)/norm(val.wz - mean(val.wz)));
figure; plot(val.t, val.wz, '.', val.t, wz_val, '-'); grid on;
legend('data', 'model'); title(sprintf('Validation: fit = %.1f %%', fit_pct));

%% 6) Lateral model used for the design
%  For small angles,  de/dt = v0 * (psi - psi_path)  and  dpsi/dt = wz,
%  so the plant from dv to the lateral error e is
%        G(s) = v0*K / ( s^2 (tau s + 1) )   (times e^{-theta s})
G = cfg.v0*K/(s^2*(tau*s + 1));
save('identified_model.mat', 'K', 'tau', 'theta', 'G');
