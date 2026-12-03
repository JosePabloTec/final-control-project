%% DESIGN_TEMPLATE  Controller design and checks (Part B of the project).
%
%  Uses identified_model.mat produced by id_template.m.
%  Complete every block marked TODO.
%
%  MR2025 Control Systems Design -- Final project.

clear; close all;
cfg = lf_config();
load('identified_model.mat', 'K', 'tau', 'theta', 'G');
s = tf('s');
T = cfg.model.dt;          % sample time of the loop (= scene time step)

%% 1) Why a proportional controller is not enough
figure; rlocus(G); title('Root locus of the plant with a P controller');
% TODO: explain the shape of this locus in the report.

%% 2) Strategy 1 -- PID with derivative filter, Kc chosen on the ROOT LOCUS
a  = 0.3;  p = 10;                       % given in the project brief
L1 = (s + a)^2/(s*(s + p))*G;            % open loop with Kc = 1
figure; rlocus(L1); title('Strategy 1: root locus');
%% 

% TODO (B3): choose Kc at the break-in point, where ALL closed-loop poles
%            are real (data cursor, rlocfind, or sweep Kc = 15:0.5:30 and
%            test pole(feedback(Kc*L1,1))). Expected: Kc ~ 20 to 22.
Kc1 = 21;                 % TODO
C1  = Kc1*(s + a)^2/(s*(s + p));
% TODO (B4): verify Kc1 with the magnitude condition at the slowest pole.

%% 3) Strategy 2 -- LEAD compensator by BODE + curvature feed-forward
wgc = 1.75;  PM_target = 50;             % given in the project brief
% TODO (B7): fill the lead-design steps, writing every number in the report
phG   = -185.012;               % TODO (a) phase of G at wgc, incl. ZOH  [deg]
phim  = 58.012               % TODO (b) phase to add (+3 deg margin)  [deg]
alpha = 12.172;               % TODO (c)
tl    = 0.1638;               % TODO (c)
Cl    = (1 + alpha*tl*s)/(1 + tl*s);
Kc2   =  1.048;               % TODO (d) |Kc2*Cl*G| = 1 at wgc
C2    = Kc2*Cl;
% figure; margin(C2*G);    % (e) confirm wgc and PM in continuous time
%  Feed-forward (B8): run_closed_loop applies dv_ff = v0*kappa/K when called
%  with opts.ff = 1 and opts.K = K.

%% 4) Checks on the sampled loop (S1-S3) and difference-equation coefficients
R1 = lf_check_design(G, C1, T, 'Strategy 1');
R2 = lf_check_design(G, C2, T, 'Strategy 2 (feedback part)');
c1 = dctrl_create(C1, T); c2 = dctrl_create(C2, T);   % coefficients for B9
disp('C1(z): b ='); disp(c1.b); disp('       a ='); disp(c1.a);
disp('C2(z): b ='); disp(c2.b); disp('       a ='); disp(c2.a);

%% 5) Prediction with the offline model before going to CoppeliaSim
%  The offline model uses YOUR identified K and tau:
cfgm = cfg; cfgm.backend = 'model';
cfgm.model.K = K; cfgm.model.tau = tau; cfgm.model.delay = round(theta/T);
% log1 = run_closed_loop(C1, 'S1_model', struct('laps', 2), cfgm);
% log2 = run_closed_loop(C2, 'S2_model', struct('laps', 2, 'ff', 1, 'K', K), cfgm);
% C3: feed-forward with a wrong gain
% log3 = run_closed_loop(C2, 'S2_wrongK', struct('laps', 2, 'ff', 1, 'K', 1.2*K), cfgm);

save('controllers.mat', 'C1', 'C2');
