function [e, s, k, psi_p, kappa] = lf_lateral_error(path, x, y, kprev)
%LF_LATERAL_ERROR  Signed lateral distance from the rover to the reference path.
%
%   [e, s, k, psi_p, kappa] = lf_lateral_error(path, x, y)
%   [e, s, k, psi_p, kappa] = lf_lateral_error(path, x, y, kprev)
%
%   e      lateral error [m]: POSITIVE when the rover is to the LEFT of the
%          path (looking in the direction of travel), negative to the right
%   s      arc length of the closest point, in the direction of travel [m]
%   k      index of the closest segment (pass it back as kprev next time)
%   psi_p  heading of the path at the closest point, direction of travel [rad]
%   kappa  curvature of the path there [1/m] (> 0 for a left turn)
%
%   With kprev, only the segments near kprev are searched, which avoids
%   jumping to another part of the track.

N = size(path.P, 1) - 1;          % number of segments
if nargin < 4 || isempty(kprev)
    cand = 1:N;
else
    cand = mod(kprev - 1 + (-15:15), N) + 1;
end
A  = path.P(cand, :);
AB = path.P(cand + 1, :) - A;
AP = [x - A(:, 1), y - A(:, 2)];
lam = sum(AP .* AB, 2) ./ sum(AB.^2, 2);
lam = min(max(lam, 0), 1);
Q  = A + lam .* AB;
d2 = (x - Q(:, 1)).^2 + (y - Q(:, 2)).^2;
[~, j] = min(d2);
k  = cand(j);
q  = Q(j, :);
t  = path.T(k, :);
% signed distance: z-component of t x (p - q), left of the file direction > 0
e  = t(1)*(y - q(2)) - t(2)*(x - q(1));
s  = path.s(k) + lam(j)*(path.s(k + 1) - path.s(k));
psi_p = path.psi(k);
kappa = path.kappa(k);
if path.dir < 0                    % rover travels against the file order
    e     = -e;
    s     = path.L - s;
    psi_p = psi_p + pi;
    kappa = -kappa;
end
end
