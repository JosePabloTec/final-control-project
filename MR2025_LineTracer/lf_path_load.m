function path = lf_path_load(file)
%LF_PATH_LOAD  Load a closed reference path exported from CoppeliaSim.
%
%   path = lf_path_load('path_bezier.csv')
%
%   The CSV file has one header line and the columns x, y, z, ... (only x and
%   y are used). The path is treated as a closed loop.
%
%   Fields of path:
%     P      N x 2 vertices [m] (the first vertex is repeated at the end)
%     s      cumulative arc length at each vertex [m]
%     L      total length of the loop [m]
%     T      unit tangent of each segment (N-1 x 2)
%     psi    heading of each segment [rad]
%     kappa  curvature at each segment [1/m] (smoothed)
%     dir    +1: the rover travels in the order of the file, -1: opposite

data = dlmread(file, ',', 1, 0);
P = data(:, 1:2);
P = P(all(isfinite(P), 2), :);
% remove repeated consecutive points
d = sqrt(sum(diff(P).^2, 2));
P = P([true; d > 1e-9], :);
% close the loop
if norm(P(end, :) - P(1, :)) > 1e-9
    P = [P; P(1, :)];
end
seg = diff(P);
len = sqrt(sum(seg.^2, 2));
path.P   = P;
path.s   = [0; cumsum(len)];
path.L   = path.s(end);
path.T   = seg ./ len;
path.psi = atan2(path.T(:, 2), path.T(:, 1));
% curvature: change of heading between consecutive segments / mean length
dpsi = angle(exp(1i*(path.psi([2:end 1]) - path.psi)));
ds   = 0.5*(len + len([2:end 1]));
kap  = dpsi ./ ds;
% light smoothing (moving average over 5 segments, circular)
n = numel(kap);
idx = mod((-2:2)' + (0:n-1), n) + 1;
path.kappa = mean(kap(idx), 1)';
path.dir = 1;
end
