function [t, q, qd, qdd, T] = scara_traj_ptp(q0, q1, p, Ts)
%SCARA_TRAJ_PTP  Point-to-point joint trajectory, synchronized, rest-to-rest.
%   Uses a quintic (minimum-jerk) profile s(tau) = 10 tau^3 - 15 tau^4 + 6 tau^5.
%   For a displacement D over duration T:  peak speed = 1.875*|D|/T,
%   peak acceleration = 5.7735*|D|/T^2.  T is chosen so that every joint
%   respects p.vmax and p.amax, then rounded up to a multiple of Ts.
%   [t, q, qd, qdd, T] = scara_traj_ptp(q0, q1, p, Ts)

if nargin < 4, Ts = 1e-3; end
q0 = q0(:).';  q1 = q1(:).';
dq = q1 - q0;

Tj = max(1.875*abs(dq) ./ p.vmax, sqrt(5.7735*abs(dq) ./ p.amax));
N  = max(ceil(max(Tj)/Ts), 2);
T  = N*Ts;

t   = (0:N).' * Ts;
tau = t / T;
s   = 10*tau.^3 - 15*tau.^4 + 6*tau.^5;
ds  = (30*tau.^2 - 60*tau.^3 + 30*tau.^4) / T;
dds = (60*tau - 180*tau.^2 + 120*tau.^3) / T^2;

q   = q0 + s   * dq;
qd  =      ds  * dq;
qdd =      dds * dq;
end
