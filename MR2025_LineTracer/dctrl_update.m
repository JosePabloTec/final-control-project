function [u, c] = dctrl_update(c, e, umin, umax)
%DCTRL_UPDATE  One step of the discretized controller.
%
%   [u, c] = dctrl_update(c, e)
%   [u, c] = dctrl_update(c, e, umin, umax)
%
%   e      error of the current sample
%   u      control signal of the current sample
%
%   With umin/umax the output is limited, and the LIMITED value is stored as
%   the past output. This simple measure prevents integrator windup when the
%   actuator saturates.

c.e = [e, c.e(1:end-1)];
u = c.b*c.e(:) - c.a(2:end)*c.u(:);
if nargin >= 4
    u = min(max(u, umin), umax);
end
if c.n > 0
    c.u = [u, c.u(1:end-1)];
end
end
