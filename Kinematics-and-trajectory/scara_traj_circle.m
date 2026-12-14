function [t, pose, q, ok] = scara_traj_circle(c, R, T, Ts, p, elbow, z, psi)
%SCARA_TRAJ_CIRCLE  Circular end-effector path (tracking reference), rest-to-rest.
%   The angle follows a quintic profile, so the path starts and stops at rest.
%   [t, pose, q, ok] = scara_traj_circle(c, R, T, Ts, p, elbow, z, psi)
%   c : [cx cy] center [m]    R : radius [m]    T : duration [s]    Ts : step [s]
%   z : constant height [m]   psi : constant tool orientation [rad]
%   ok: true if every sample is reachable and inside the limits

t   = (0:Ts:T).';
tau = t / T;
s   = 10*tau.^3 - 15*tau.^4 + 6*tau.^5;
phi = 2*pi*s;

pose = [c(1) + R*cos(phi), c(2) + R*sin(phi), z*ones(size(t)), psi*ones(size(t))];
q    = zeros(numel(t), 4);
ok   = true;
for k = 1:numel(t)
    [q(k,:), okk] = scara_ik(pose(k,:), p, elbow);
    ok = ok && okk;
end
end
