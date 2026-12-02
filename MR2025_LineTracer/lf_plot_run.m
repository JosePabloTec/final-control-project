function lf_plot_run(log)
%LF_PLOT_RUN  Plot the trajectory, the lateral error and the control signal.
%
%   lf_plot_run(log)

figure('Name', ['Run ' log.name]);
subplot(2, 2, [1 3]);
plot(log.path.P(:, 1), log.path.P(:, 2), 'k-', 'LineWidth', 2); hold on;
plot(log.x, log.y, 'b-', 'LineWidth', 1);
axis equal; grid on; xlabel('x [m]'); ylabel('y [m]');
legend('path', 'rover', 'Location', 'best'); title(log.name, 'Interpreter', 'none');
subplot(2, 2, 2);
plot(log.t, 1000*log.e, 'b-', log.t, 1000*log.r, 'k--'); grid on;
ylabel('lateral error e [mm]'); legend('e', 'r', 'Location', 'best');
subplot(2, 2, 4);
stairs(log.t, log.dv, 'b-'); grid on; hold on;
plot(log.t([1 end]),  log.cfg.dv_max*[1 1], 'k:', ...
     log.t([1 end]), -log.cfg.dv_max*[1 1], 'k:');
xlabel('t [s]'); ylabel('dv = v_R - v_L [m/s]');
end
