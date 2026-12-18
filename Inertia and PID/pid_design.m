function g = pid_design(J, b, umax, step, wn_cap, ki_ratio)
%PID_DESIGN  PD(I) gains for the plant  J*x'' + b*x' = u  (critically damped).
%   wn is chosen so that the initial command demand Kp*step is 70 % of umax
%   (avoids saturating on the step), capped at wn_cap.
%   Kp = J wn^2,  Kd = 2 wn J - b,  Ki = ki_ratio * Kp * wn.
wn   = min(wn_cap, 0.7*sqrt(umax/(J*step)));
g.wn = wn;
g.Kp = J*wn^2;
g.Kd = max(0, 2*wn*J - b);
g.Ki = ki_ratio * g.Kp * wn;
end
