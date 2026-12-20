function [Cs, CB] = smc_surface(A, B, z)
%SMC_SURFACE  Sliding-surface coefficients so the sliding motion has poles z.
%
%   For an n-state single-input system, s = Cs*X with Cs = [c1 ... c_{n-1} 1].
%   On the surface (s = 0) the remaining (n-1)-order motion is governed by
%   the transmission zeros of Cs*(sI - A)^-1*B. This picks Cs so those zeros
%   are exactly z (length n-1, all negative => states slide to the target).
%
%   Uses det(sI - A + B*C) - det(sI - A) = C*adj(sI - A)*B  (no toolbox needed).
%   CB = Cs*B is the control gain of sdot on the linear model (must be ~= 0).

n  = size(A, 1);
if numel(z) ~= n-1, error('Need %d sliding poles for a %d-state system.', n-1, n); end

pA = poly(A);
N  = zeros(n, n);                       % row i: numerator coeffs (s^(n-1)..s^0) for C = e_i
for i = 1:n
    e  = zeros(1, n);  e(i) = 1;
    q  = poly(A - B*e) - pA;
    N(i, :) = q(2:end);
end

target = poly(z);                       % [1 a_{n-2} ... a_0]
% Solve  sum_{i<n} c_i*N(i,:) + N(n,:) = c0*target   for c_1..c_{n-1}, c0
M   = [N(1:n-1, :); -target].';
sol = M \ (-N(n, :).');
Cs  = [sol(1:n-1).' 1];
CB  = Cs*B;
if abs(CB) < 1e-9, error('Surface gives Cs*B = 0: choose other poles.'); end
end
