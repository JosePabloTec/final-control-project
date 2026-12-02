function M = lf_metrics(log, show)
%LF_METRICS  Performance indices of a closed-loop run.
%
%   M = lf_metrics(log)
%   M = lf_metrics(log, true)      % also prints them
%
%   M.e_rms    RMS lateral error over the run [mm]
%   M.e_max    maximum absolute lateral error [mm]
%   M.lap_time time per lap [s]
%   M.dv_rms   RMS of the speed difference [m/s]
%   M.sat_pct  percentage of samples with the actuator at its limit [%]
%   M.dv_tv    total variation of dv per second (smoothness of the command) [m/s^2]
%
%   If a reference r(t) was used, the indices use the tracking error r - e.

err = log.r - log.e;
M.e_rms    = 1000*sqrt(mean(err.^2));
M.e_max    = 1000*max(abs(err));
M.lap_time = log.t(end)/max(log.laps, eps);
M.dv_rms   = sqrt(mean(log.dv.^2));
M.sat_pct  = 100*mean(abs(log.dv) >= 0.999*log.cfg.dv_max);
M.dv_tv    = sum(abs(diff(log.dv)))/max(log.t(end), eps);
if nargin > 1 && show
    fprintf('\n%-12s  e_rms = %6.2f mm   e_max = %6.2f mm   lap = %5.2f s\n', ...
        log.name, M.e_rms, M.e_max, M.lap_time);
    fprintf('%-12s  dv_rms = %.4f m/s   saturated %4.1f %%   TV(dv) = %.3f m/s^2\n\n', ...
        '', M.dv_rms, M.sat_pct, M.dv_tv);
end
end
