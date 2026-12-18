function p = params(variant)
%PARAMS  Parameters of the PRRR SCARA robot (SI units: m, rad, kg, s).
%   p = params('sim')    simulation preset (400 mm reach, 500 g payload)
%   p = params('proto')  prototype preset  (300 mm reach, 250 g payload)
%   params('sim')        with no output: prints a summary
%
% Joint vector convention everywhere:  q = [d th2 th3 th4]
%   d   : vertical prismatic axis (Z)      [m]
%   th2 : shoulder rotation                [rad]
%   th3 : elbow rotation                   [rad]
%   th4 : wrist rotation                   [rad]
% Pose convention:  pose = [x y z psi],  psi = th2 + th3 + th4
%
% Values marked (PLACEHOLDER) are estimates to be refined in the journal.

if nargin < 1, variant = 'sim'; end
deg = pi/180;

switch variant
    case 'sim'
        p.l1 = 0.200;  p.l2 = 0.200;   % link lengths [m]  -> 400 mm reach
        p.payload = 0.500;             % [kg]
    case 'proto'
        p.l1 = 0.150;  p.l2 = 0.150;   % [m]               -> 300 mm reach
        p.payload = 0.250;             % [kg]
    otherwise
        error('params:variant', 'Unknown variant "%s" (use ''sim'' or ''proto'').', variant);
end
p.variant = variant;

% --- Geometry and joint limits ------------------------------------------
p.z0       = 0;                        % constant Z offset [m]
p.z_stroke = 0.100;                    % Z stroke [m]
p.lim.q_min = [0,          -120*deg, -145*deg, -180*deg];
p.lim.q_max = [p.z_stroke,  120*deg,  145*deg,  180*deg];

% Usable planar radius: keep away from the fully stretched singularity
p.reach_margin = 0.98;                                   % fraction of l1+l2
p.r_max = p.reach_margin * (p.l1 + p.l2);
p.r_min = sqrt(p.l1^2 + p.l2^2 + 2*p.l1*p.l2*cos(p.lim.q_max(3)));  % elbow at its limit

% --- Masses (PLACEHOLDER) -----------------------------------------------
p.m_link  = 0.080;    % printed hollow link [kg]
p.m_nema  = 0.220;    % NEMA 17 42HS34-1334 (datasheet) [kg]
p.m_wrist = 0.050;    % 28BYJ-48 + coupling [kg]
p.m_grip  = 0.060;    % servo + printed jaws [kg]
m_tip = p.m_wrist + p.m_grip + p.payload;

% --- Actuators ----------------------------------------------------------
p.tau_hold = 0.26;    % NEMA 17 holding torque [N.m] (datasheet)
p.derate   = 0.50;    % usable fraction of holding torque while moving (PLACEHOLDER)
p.N        = 3;       % belt reduction ratio on planar joints (Jalon 2, standard variant)
p.eta      = 0.90;    % transmission efficiency (PLACEHOLDER)
tau_avail  = p.derate * p.tau_hold * p.N * p.eta;        % joint torque available [N.m]

% --- Worst-case inertias about vertical axes (arm fully stretched) -------
p.I_sh = p.m_link*p.l1^2/3 + p.m_nema*p.l1^2 ...
       + p.m_link*(p.l1^2 + p.l1*p.l2 + p.l2^2/3) + m_tip*(p.l1 + p.l2)^2;
p.I_el = p.m_link*p.l2^2/3 + m_tip*p.l2^2;

p.tau_avail = tau_avail;

% --- Extra data for the single-joint step tests (all PLACEHOLDERS) ---------
p.I_wr       = 0.0010;   % wrist inertia with max payload [kg.m^2]
p.I_wr_empty = 0.0003;   % wrist inertia without payload  [kg.m^2]
p.tau_wr     = 0.030;    % 28BYJ-48 output torque [N.m] (typical value)
p.tau_wr_avail = p.derate * p.tau_wr;
p.b_ratio    = 1.0;      % viscous friction / inertia on rotary joints [1/s]
p.b_z        = 10;       % viscous friction on Z [N.s/m]
p.lead       = 0.008;    % T8 screw lead [m/rev]
p.eta_screw  = 0.40;     % screw efficiency
p.F_max      = p.derate * p.tau_hold * 2*pi * p.eta_screw / p.lead;   % Z force available [N]

% Mass lifted by the Z axis (both NEMA 17 + both links + tip)
p.m_z = 2*p.m_nema + 2*p.m_link + m_tip;

% --- Motion limits used by the trajectory generator ----------------------
%            Z [m/s]  th2 [rad/s]  th3 [rad/s]  th4 [rad/s]
p.vmax = [   0.060,    3.0,         3.0,         6.0 ];
%            Z [m/s^2] th2             th3             th4 [rad/s^2]
p.amax = [   1.0,      tau_avail/p.I_sh, tau_avail/p.I_el, 10.0 ];

if nargout == 0
    fprintf('Variant            : %s\n', p.variant);
    fprintf('Reach l1+l2        : %.0f mm (usable %.0f mm, inner %.0f mm)\n', ...
            1e3*(p.l1+p.l2), 1e3*p.r_max, 1e3*p.r_min);
    fprintf('Limits th2/th3/th4 : +-%.0f / +-%.0f / +-%.0f deg, Z 0..%.0f mm\n', ...
            p.lim.q_max(2)/deg, p.lim.q_max(3)/deg, p.lim.q_max(4)/deg, 1e3*p.z_stroke);
    fprintf('Inertia shoulder   : %.4f kg.m^2   elbow: %.4f kg.m^2\n', p.I_sh, p.I_el);
    fprintf('Joint torque avail.: %.3f N.m\n', tau_avail);
    fprintf('amax th2 / th3     : %.2f / %.2f rad/s^2\n', p.amax(2), p.amax(3));
    fprintf('Mass lifted by Z   : %.2f kg\n', p.m_z);
    clear p
end
end
