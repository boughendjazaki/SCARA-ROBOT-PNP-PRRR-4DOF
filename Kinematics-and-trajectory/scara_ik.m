function [q, ok] = scara_ik(pose, p, elbow)
%SCARA_IK  Analytic inverse kinematics of the PRRR SCARA (one pose).
%   [q, ok] = scara_ik(pose, p, elbow)
%   pose  : 1 x 4 [x y z psi]
%   elbow : +1 (th3 > 0) or -1 (th3 < 0); default +1
%   q     : 1 x 4 [d th2 th3 th4]; NaN if the point is geometrically unreachable
%   ok    : true only if reachable AND inside joint limits AND r <= p.r_max

if nargin < 3, elbow = 1; end
x = pose(1);  y = pose(2);  z = pose(3);  psi = pose(4);

r2 = x^2 + y^2;
c3 = (r2 - p.l1^2 - p.l2^2) / (2*p.l1*p.l2);
if abs(c3) > 1 + 1e-12            % outside the geometric workspace
    q  = nan(1, 4);
    ok = false;
    return
end
c3  = max(-1, min(1, c3));

th3 = elbow * acos(c3);
th2 = atan2(y, x) - atan2(p.l2*sin(th3), p.l1 + p.l2*cos(th3));
th2 = atan2(sin(th2), cos(th2));  % wrap to (-pi, pi] (the difference above can exceed pi)
th4 = psi - th2 - th3;
th4 = atan2(sin(th4), cos(th4));  % wrap to (-pi, pi]
d   = z - p.z0;

q  = [d, th2, th3, th4];
ok = all(q >= p.lim.q_min - 1e-12) && all(q <= p.lim.q_max + 1e-12) ...
     && sqrt(r2) <= p.r_max;
end
