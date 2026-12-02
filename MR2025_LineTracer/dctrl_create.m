function c = dctrl_create(Cs, T)
%DCTRL_CREATE  Discretize a continuous controller C(s) for the control loop.
%
%   c = dctrl_create(Cs, T)
%
%   Cs  continuous controller (tf object). It must be PROPER: a PD must be
%       written with a derivative filter, Kp*(1 + Td*s/((Td/N)*s + 1)).
%   T   sample time [s] (use rob.dt)
%
%   The controller is discretized with the Tustin (bilinear) transformation
%   and implemented as the difference equation
%       u(k) = b0 e(k) + b1 e(k-1) + ... - a1 u(k-1) - a2 u(k-2) - ...
%   by dctrl_update.

[n0, d0] = tfdata(Cs, 'v');
n0 = n0(find(abs(n0) > 0, 1):end);
if numel(n0) > numel(d0)
    error('dctrl_create: C(s) is improper (more zeros than poles). Add a derivative filter.');
end
Cd = c2d(Cs, T, 'tustin');
[num, den] = tfdata(Cd, 'v');
num = num(:).'; den = den(:).';
num = [zeros(1, numel(den) - numel(num)), num];   % same length
c.b = num/den(1);
c.a = den/den(1);
c.n = numel(c.a) - 1;              % order
c.e = zeros(1, c.n + 1);           % [e(k) e(k-1) ... e(k-n)]
c.u = zeros(1, c.n);               % [u(k-1) ... u(k-n)]
c.T = T;
c.Cs = Cs;
c.Cd = Cd;
end
