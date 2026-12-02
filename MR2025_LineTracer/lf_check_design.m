function R = lf_check_design(G, Cs, T, name)
%LF_CHECK_DESIGN  Check a lateral controller against specifications S1-S5.
%
%   R = lf_check_design(G, Cs, T)
%   R = lf_check_design(G, Cs, T, name)
%
%   G    continuous plant  dv -> e  built from YOUR identified model,
%        e.g.  G = v0*K/(s^2*(tau*s + 1))
%   Cs   continuous controller (proper tf)
%   T    sample time [s]
%
%   The check is done on the SAMPLED loop: G is discretized with a zero-order
%   hold (what the simulator does between samples) and Cs with Tustin (what
%   dctrl_create does). It prints and returns:
%     R.PM, R.wgc     phase margin [deg] and gain crossover [rad/s]      (S1)
%     R.GM            smallest gain margin [dB]                          (S2)
%     R.Mp, R.ts      overshoot [%] and 2% settling time [s] for a step
%                     of the lateral reference                           (S3)
%     R.dv_max        peak |dv| [m/s] for a 1 cm reference step          (S4)
%     R.e_curve       steady lateral error for a constant input
%                     disturbance of 1 m/s (curvature), [m per m/s]       (S5)
%     R.stable        true if the sampled closed loop is stable
%
%   These numbers do NOT replace your own analysis: in the report you must
%   also derive them (or estimate them) with the root locus / Bode tools.

if nargin < 4, name = 'design'; end
Gd = c2d(G, T, 'zoh');
Cd = c2d(Cs, T, 'tustin');
L  = Cd*Gd;

% ---- closed-loop stability
[nL, dL] = tfdata(L, 'v');
nL = [zeros(1, numel(dL) - numel(nL)), nL];
pcl = roots(dL + nL);
R.stable = all(abs(pcl) < 1);

% ---- frequency response of the sampled loop
w  = logspace(-2, log10(0.999*pi/T), 20000);
Lw = squeeze(freqresp(L, w)); Lw = Lw(:).';
mag = abs(Lw); ang = angle(Lw);
i = find(diff(sign(mag - 1)) ~= 0);
if isempty(i)
    R.wgc = NaN; R.PM = NaN;
else
    i = i(end);
    R.wgc = w(i);
    R.PM  = mod(180 + ang(i)*180/pi + 180, 360) - 180;
end
j = find(diff(sign(ang)) ~= 0 & abs(ang(1:end-1)) > 2.5 & mag(1:end-1) < 1);
if isempty(j)
    R.GM = Inf;
else
    R.GM = min(-20*log10(mag(j)));
end

% ---- reference step (time responses)
t   = (0:T:30)';
Tcl = feedback(L, 1);
y   = step(Tcl, t);
R.Mp = 100*(max(y) - 1);
k = find(abs(y - 1) > 0.02);
if isempty(k) || k(end) == numel(t)
    R.ts = NaN;
else
    R.ts = t(k(end) + 1);
end
U = feedback(Cd, Gd);                      % r -> dv
u = 0.01*step(U, t);
R.dv_max = max(abs(u));

% ---- constant input disturbance (curvature): d -> e = -Gd/(1+L)
S = feedback(Gd, Cd);
yd = step(S, (0:T:120)');
R.e_curve = yd(end);
if abs(yd(end) - yd(end - round(10/T))) > 1e-3*max(abs(yd))
    R.e_curve = NaN;                       % not settled
end

fprintf('\n%s  (T = %.3f s, sampled loop)\n', name, T);
fprintf('  stable: %d\n', R.stable);
fprintf('  S1  PM = %6.1f deg at wgc = %.2f rad/s\n', R.PM, R.wgc);
fprintf('  S2  GM = %6.1f dB\n', R.GM);
fprintf('  S3  Mp = %6.1f %%,  ts(2%%) = %.2f s\n', R.Mp, R.ts);
fprintf('  S4  max |dv| for a 1 cm step = %.3f m/s\n', R.dv_max);
fprintf('  S5  steady error per 1 m/s of curvature disturbance = %.4g m\n\n', R.e_curve);
end
