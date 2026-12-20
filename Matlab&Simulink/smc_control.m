function [T, s] = smc_control(X, x_d, z, Cs, Ksm, phi, use_sign, pn)
%SMC_CONTROL  Sliding mode controller (integral sliding surface) for the robot.
%#codegen
%
%   Tutorial procedure applied to the robot:
%   Step 1  sliding variable
%           s = l0*z + l3*(x-x_d) + l2*xdot + l1*theta + thetadot,  z = int(x - x_d)dt
%           (the integral term removes the steady position error under a push)
%   Step 2  Lyapunov  V = 1/2 s^2 ,  Vdot = s*sdot
%   Step 3  sdot = F(X) + G(X)*T + Delta
%           T = ( -F_hat - K*sat(s/phi) ) / G_hat
%           => sdot = -K*sat(s/phi) + Delta,  K = rho + eta (|Delta| <= rho)
%           => Vdot <= -eta*|s|  (outside the boundary layer)
%
%   F_hat, G_hat use the NOMINAL model pn (controller does not know the
%   true parameters or the disturbance).
%
%   X = [x; xdot; theta; thetadot],  Cs = [l0 l3 l2 l1 1]

l0 = Cs(1);  l3 = Cs(2);  l2 = Cs(3);  l1 = Cs(4);

ex  = X(1) - x_d;
xd  = X(2);
th  = X(3);
thd = X(4);

% ---- Step 1: sliding variable ----
s = l0*z + l3*ex + l2*xd + l1*th + thd;

% ---- nominal dynamics:  [xdd; thdd] = f(X) + g(X)*T ----
sn = sin(th);  cn = cos(th);
ml = pn.m*pn.l;
Mq = [pn.a,  ml*cn;
      ml*cn, pn.Ip];
f  = Mq \ [-pn.b*xd + ml*thd^2*sn;  ml*pn.g*sn];
g  = Mq \ [1/pn.R; -1];

% ---- sdot = F + G*T   (zdot = x - x_d) ----
F = l0*ex + l3*xd + l2*f(1) + l1*thd + f(2);
G = l2*g(1) + g(2);

% ---- Step 3: switching term (sign -> chattering, sat -> boundary layer) ----
if use_sign
    sw = sign(s);
else
    sw = min(max(s/phi, -1), 1);
end

T = (-F - Ksm*sw) / G;
end
