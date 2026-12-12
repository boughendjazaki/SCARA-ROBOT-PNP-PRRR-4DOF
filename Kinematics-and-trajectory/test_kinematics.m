function ok = test_kinematics()
%TEST_KINEMATICS  Test 1: forward/inverse kinematics consistency.
%   1a  FK -> IK round trip on random joint vectors   (tol 1e-9)
%   1b  IK -> FK round trip on a polar grid, 2 elbows (tol 1e-9 m)
%   1c  Boundary and error cases (no crash, correct flags)
%   Returns true if everything passes.

p = params('sim');
if exist('rng', 'file') || exist('rng', 'builtin'), rng(1); else, rand('state', 1); end
tol = 1e-9;
res = [];

% ---- 1a: FK -> IK round trip ---------------------------------------------
n = 5000;
q = zeros(n, 4);
q(:,1) = p.lim.q_min(1) + rand(n,1)*(p.lim.q_max(1) - p.lim.q_min(1));
q(:,2) = p.lim.q_min(2) + rand(n,1)*(p.lim.q_max(2) - p.lim.q_min(2));
sg     = sign(rand(n,1) - 0.5);  sg(sg == 0) = 1;
q(:,3) = sg .* (30 + rand(n,1)*115) * pi/180;        % |th3| in [30, 145] deg
q(:,4) = p.lim.q_min(4) + rand(n,1)*(p.lim.q_max(4) - p.lim.q_min(4));
pose = scara_fk(q, p);
emax = 0;  nbad = 0;
for k = 1:n
    [qr, okk] = scara_ik(pose(k,:), p, sign(q(k,3)));
    e = abs(qr - q(k,:));
    e(2:4) = abs(atan2(sin(qr(2:4) - q(k,2:4)), cos(qr(2:4) - q(k,2:4))));  % angle wrap
    emax = max(emax, max(e));
    nbad = nbad + ~okk;
end
res(end+1) = report('1a FK->IK round trip', emax < tol && nbad == 0, ...
    sprintf('max error %.2e, flagged not ok: %d / %d', emax, nbad, n));

% ---- 1b: IK -> FK round trip on a polar grid -----------------------------
rg = linspace(p.r_min + 1e-3, p.r_max - 1e-3, 40);
fg = linspace(-pi, pi, 90);
emax = 0;  nreach = 0;  ntot = 0;
for el = [1, -1]
    for r = rg
        for f = fg
            ntot = ntot + 1;
            tgt  = [r*cos(f), r*sin(f), 0.05, 0.3];
            [qi, okk] = scara_ik(tgt, p, el);
            if okk
                nreach = nreach + 1;
                pf = scara_fk(qi, p);
                e  = max(abs(pf(1:3) - tgt(1:3)));
                e  = max(e, abs(atan2(sin(pf(4) - tgt(4)), cos(pf(4) - tgt(4)))));
                emax = max(emax, e);
            end
        end
    end
end
res(end+1) = report('1b IK->FK round trip', emax < tol && nreach > 0, ...
    sprintf('max error %.2e, reachable within limits: %.0f %% of %d grid points', ...
            emax, 100*nreach/ntot, ntot));

% ---- 1c: boundary and error cases ----------------------------------------
[q1, ok1] = scara_ik([p.l1 + p.l2 + 1e-3, 0, 0.05, 0], p, 1);   % beyond geometric reach
[q2, ok2] = scara_ik([p.r_max + 1e-3,     0, 0.05, 0], p, 1);   % inside reach, past usable radius
[q3, ok3] = scara_ik([p.r_min - 1e-3,     0, 0.05, 0], p, 1);   % elbow past its limit
[q4, ok4] = scara_ik([0, 0, 0.05, 0], p, 1);                    % origin (no crash)
[q5, ok5] = scara_ik([0.30, 0, 0.05, 0], p, 1);                 % normal point
[q6, ok6] = scara_ik([0.30, 0, -0.01, 0], p, 1);                % Z below stroke
c = all(isnan(q1)) && ~ok1 ...
    && all(isfinite(q2)) && ~ok2 ...
    && all(isfinite(q3)) && ~ok3 ...
    && ~ok4 ...
    && ok5 ...
    && ~ok6;
res(end+1) = report('1c boundary cases', c, ...
    sprintf('flags: %d %d %d %d %d %d (expected 0 0 0 0 1 0)', ok1, ok2, ok3, ok4, ok5, ok6));

ok = all(res);
end

function r = report(name, passed, info)
if passed, tag = 'PASS'; else, tag = 'FAIL'; end
fprintf('[%s] %s  (%s)\n', tag, name, info);
r = passed;
end
