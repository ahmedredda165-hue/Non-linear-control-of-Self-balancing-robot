%RUN_SMC  Simulate robot_smc.slx and plot (states, torque, s, phase portrait).
%   Edit design / test case in smc_init.m first.

mdl = 'robot_smc';
if ~exist([mdl '.slx'], 'file'), build_smc_model; end

out = sim(mdl);
smc_init;

[t,  X ] = ts2mat(out.X_log);
[tT, T ] = ts2mat(out.T_log);
[ts, s ] = ts2mat(out.s_log);
[td, xd] = ts2mat(out.xd_log);

fprintf('Sliding surface: s = %.4f z + %.4f(x-x_d) + %.4f xdot + %.4f theta + thetadot\n', Cs(1:4));
fprintf('Sliding-mode poles: [%s]\n', num2str(z_slide));
fprintf('rho = %.3f,  eta = %.3f,  K = %.3f,  phi = %.3f,  use_sign = %d\n', ...
        rho, eta, Ksm, phi, use_sign);
fprintf('Uncertainty: m x %.2f, l x %.2f\n', unc_m, unc_l);
if t(end) < t_stop - 1e-6
    fprintf(2, 'Robot FELL at t = %.2f s\n', t(end));
end

figure('Name', 'SMC - nonlinear plant', 'Position', [100 100 900 750]);
subplot(4,1,1);
plot(t, rad2deg(X(:,3)), 'LineWidth', 1.5); grid on; ylabel('\theta [deg]');
title(sprintf('SMC: \\theta_0 = %g^\\circ, x_d = %g m @ %g s, F_d = %g N @ %g s, K = %.2f', ...
      rad2deg(X0(3)), x_step, t_xstep, Fd_amp, t_Fd, Ksm));
subplot(4,1,2);
plot(t, X(:,1), 'LineWidth', 1.5); hold on; plot(td, xd, '--'); grid on;
ylabel('x [m]'); legend('x', 'x_d', 'Location', 'best');
subplot(4,1,3);
plot(tT, T, 'LineWidth', 1.2); grid on; hold on; yline([Tmax -Tmax], ':r');
ylabel('T [N m]');
subplot(4,1,4);
plot(ts, s, 'LineWidth', 1.2); grid on; hold on;
if ~use_sign, yline([phi -phi], ':k'); end
ylabel('s'); xlabel('t [s]');

% phase portrait of the balance states (as in the tutorial)
figure('Name', 'Phase portrait');
plot(rad2deg(X(:,3)), rad2deg(X(:,4)), 'LineWidth', 1.2); grid on; hold on;
plot(rad2deg(X(1,3)), rad2deg(X(1,4)), 'go', 'MarkerFaceColor', 'g');
plot(rad2deg(X(end,3)), rad2deg(X(end,4)), 'rs', 'MarkerFaceColor', 'r');
xlabel('\theta [deg]'); ylabel('d\theta/dt [deg/s]');
title('Phase portrait (\theta, d\theta/dt)'); legend('trajectory', 'start', 'end');

fprintf('max |theta| = %.2f deg,  max |T| = %.3f N m,  final x = %.4f m\n', ...
        max(abs(rad2deg(X(:,3)))), max(abs(T)), X(end,1));

function [t, Y] = ts2mat(ts)
t = ts.Time;
Y = squeeze(ts.Data);
if size(Y, 1) ~= numel(t), Y = Y.'; end
end
