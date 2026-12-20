%SMC_INIT  Workspace variables for robot_smc.slx (SMC on the NONLINEAR plant).
%   Runs automatically before each simulation (model InitFcn).
%   Edit the design / test case HERE.

% ---------------- nominal model (what the controller knows) ----------------
pn     = robot_params();
[A, B] = robot_linear(pn);

% ---------------- true plant (parametric uncertainty) ----------------
unc_m = 1.0;          % true body mass   = unc_m * nominal  (try 1.3)
unc_l = 1.0;          % true CoM length  = unc_l * nominal  (try 1.2)
p     = pn;
p.m   = pn.m*unc_m;
p.l   = pn.l*unc_l;
p.a   = p.M + p.m + p.J/p.R^2;
p.Ip  = p.I + p.m*p.l^2;

% ---------------- Step 1: integral sliding surface ----------------
% s = l0*z + l3*(x - x_d) + l2*xdot + l1*theta + thetadot,  z = int(x - x_d)dt
% Designed on the augmented linear model  Xa = [z; x; xdot; theta; thetadot]
Aa = [0 1 0 0 0; zeros(4,1) A];
Ba = [0; B];
% Poles of the sliding motion (behaviour once s = 0):
z_slide = [-1.5 -2 -3 -4];
[Cs, CB] = smc_surface(Aa, Ba, z_slide);       % Cs = [l0 l3 l2 l1 1]

% ---------------- Step 3: switching gain K = rho + eta ----------------
% rho = upper bound of the uncertainty in sdot.  Here: a push Fd up to Fd_max
% enters sdot with gain |l2*h1 + h2|, h = M(0)^-1 * [1; 0].
Fd_max = 1;                                     % assumed max push [N]
ml  = pn.m*pn.l;  D0 = pn.a*pn.Ip - ml^2;
h   = [pn.Ip; -ml]/D0;
rho = abs(Cs(3)*h(1) + h(2))*Fd_max;
eta = 2.5;                                      % reaching rate: t_reach <= |s(0)|/eta
Ksm = rho + eta;

% ---------------- chattering ----------------
use_sign = 0;         % 1 = sign(s) (chattering), 0 = sat(s/phi) (boundary layer)
phi      = 0.05;      % boundary-layer thickness

Tmax = 2;             % motor torque limit [N m]

% ---------------- test case ----------------
X0     = [0; 0; deg2rad(5); 0];  % initial state [x; xdot; theta; thetadot]
x_step = 0.2;   t_xstep = 2;      % position setpoint step [m] at [s]
Fd_amp = 1;     t_Fd    = 6;      % constant push on the base [N] from [s]
t_stop = 15;
th_max = pi/2;                    % stop if the robot falls
