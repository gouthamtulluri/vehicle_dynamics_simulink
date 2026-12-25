clear; clc;
script_dir = fileparts(mfilename('fullpath'));
addpath(fullfile(script_dir, '..', 'models'));

run(fullfile(script_dir, 'init_params.m'));
run(fullfile(script_dir, 'init_controller.m'));

% Dropping road friction after controller calibration
veh.mu  = 0.45;
veh.D_f = veh.mu * veh.F_zf;
veh.D_r = veh.mu * veh.F_zr;

v_x0      = 25.0;
sim_t_end = 6.0;
t         = (0:sim_dt:sim_t_end)';

f_swd = 0.7;                  % 0.7 Hz (FMVSS 126 standard)
T     = 1 / f_swd;            % approx. 1.429 s period
t0    = 0.5;                  % Start delay [s]
dwell = 0.5;                  % Dwell duration at second peak [s]
amp   = 0.08;                 % Peak road-wheel steering angle [rad]

delta = zeros(size(t));
idx1  = (t >= t0) & (t < t0 + 0.75*T);
idx2  = (t >= t0 + 0.75*T) & (t < t0 + 0.75*T + dwell);
idx3  = (t >= t0 + 0.75*T + dwell) & (t < t0 + T + dwell);

delta(idx1) = amp * sin(2*pi*f_swd * (t(idx1) - t0));
delta(idx2) = -amp;
delta(idx3) = amp * sin(2*pi*f_swd * (t(idx3) - t0 - dwell));

delta_in = [t, delta];

%Open-Loop Simulation
ysc_enable = 0;
out_ol = sim('vehicle_ysc_closed_loop');
bus_vals_ol = out_ol.logsout.getElement('VehStateBus').Values;

vy_ol = bus_vals_ol.v_y.Data;
r_ol = bus_vals_ol.r.Data;
X_ol = bus_vals_ol.X.Data;
Y_ol = bus_vals_ol.Y.Data;
Mz_ol = out_ol.logsout.getElement('M_z').Values.Data;
r_ref_ol = out_ol.logsout.getElement('r_ref').Values.Data;
beta_ol = rad2deg(atan2(vy_ol, v_x0));
peak_beta_ol = max(abs(beta_ol));
rms_ol = sqrt(mean((r_ol - r_ref_ol).^2));

%Closed-Loop Simulation
ysc_enable = 1;
out_cl = sim('vehicle_ysc_closed_loop');
bus_vals_cl = out_cl.logsout.getElement('VehStateBus').Values;
vy_cl = bus_vals_cl.v_y.Data;
r_cl = bus_vals_cl.r.Data;
X_cl = bus_vals_cl.X.Data;
Y_cl = bus_vals_cl.Y.Data;
Mz_cl = out_cl.logsout.getElement('M_z').Values.Data;
r_ref_cl = out_cl.logsout.getElement('r_ref').Values.Data;
beta_cl = rad2deg(atan2(vy_cl, v_x0));
peak_beta_cl = max(abs(beta_cl));
rms_cl = sqrt(mean((r_cl - r_ref_cl).^2));

%Assertions
signal_cl = [vy_cl, r_cl, X_cl, Y_cl, Mz_cl, r_ref_cl];
for signal = signal_cl
    assert(all(isfinite(signal)));
end

assert(max(abs(Mz_cl)) <= ctrl.Mz_max + 1e-6);
assert(rms_cl < rms_ol);
assert(peak_beta_cl < 5.0);

peak_Mz_cl = max(abs(Mz_cl));
fprintf('\n=== Low-Mu Sine-with-Dwell Verification (mu = %.2f, v_x = %.0f m/s) ===\n', veh.mu, v_x0);
fprintf('Yaw-rate RMS error : OL = %.4f rad/s -> CL = %.4f rad/s\n', rms_ol, rms_cl);
fprintf('Peak sideslip |b|  : OL = %.2f deg   -> CL = %.2f deg\n', peak_beta_ol, peak_beta_cl);
fprintf('Peak applied |M_z| : %.1f Nm (limit = %.0f Nm)\n', peak_Mz_cl, ctrl.Mz_max);

%% Friction-Bounded Reference Trajectory (r_ref, beta = 0)
psi_ref = cumtrapz(t, r_ref_cl);
X_ref   = cumtrapz(t, v_x0 * cos(psi_ref));
Y_ref   = cumtrapz(t, v_x0 * sin(psi_ref));
t_cos   = t0 + T + dwell;   % Completion of Steer [s]

%% Low-Mu Closed-Loop Verification Figure (3x2 with wide trajectory)
fig = figure('Color', 'w', 'Position', [100, 80, 1200, 960]);
tl = tiledlayout(3, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
title(tl, sprintf('Yaw Stability Control (DYC) Verification: Sine-with-Dwell on Low-\\mu (\\mu = %.2f, v_x = %.0f m/s)', veh.mu, v_x0));

% 1. Steering Input
nexttile; hold on; grid on;
plot(t, rad2deg(delta), 'k-', 'LineWidth', 1.7);
xline(t_cos, '--', 'COS', 'Color', [0.4 0.4 0.4], 'LabelVerticalAlignment', 'bottom');
xlabel('Time [s]'); ylabel('\delta_f [deg]');
title('Road-Wheel Steering Input (0.7 Hz Sine-with-Dwell)');

% 2. Yaw Rate Tracking
nexttile; hold on; grid on;
plot(t, r_ref_cl, 'k:',  'LineWidth', 1.8, 'DisplayName', 'r_{ref} (friction-bounded)');
plot(t, r_ol,     'b--', 'LineWidth', 1.5, 'DisplayName', 'Open-Loop (ESC Off)');
plot(t, r_cl,     'r-',  'LineWidth', 1.8, 'DisplayName', 'Closed-Loop (ESC On)');
xline(t_cos, '--', 'Color', [0.4 0.4 0.4], 'HandleVisibility', 'off');
xlabel('Time [s]'); ylabel('r [rad/s]');
title('Yaw Rate Tracking'); legend('Location', 'best');

% 3. Vehicle Sideslip Angle
nexttile; hold on; grid on;
plot(t, beta_ol, 'b--', 'LineWidth', 1.5, 'DisplayName', sprintf('Open-Loop (peak %.2f^\\circ)', peak_beta_ol));
plot(t, beta_cl, 'r-',  'LineWidth', 1.8, 'DisplayName', sprintf('Closed-Loop (peak %.2f^\\circ)', peak_beta_cl));
xline(t_cos, '--', 'Color', [0.4 0.4 0.4], 'HandleVisibility', 'off');
xlabel('Time [s]'); ylabel('\beta [deg]');
title('Vehicle Sideslip Angle'); legend('Location', 'best');

% 4. Applied Direct Yaw Moment
nexttile; hold on; grid on;
plot(t, Mz_cl, 'r-', 'LineWidth', 1.6, 'DisplayName', 'Applied M_z');
yline( ctrl.Mz_max, 'k--', 'LineWidth', 1.0, 'DisplayName', '\pm M_{z,max}');
yline(-ctrl.Mz_max, 'k--', 'LineWidth', 1.0, 'HandleVisibility', 'off');
xline(t_cos, '--', 'Color', [0.4 0.4 0.4], 'HandleVisibility', 'off');
xlabel('Time [s]'); ylabel('M_z [Nm]');
title('Direct Yaw Moment Actuator Output'); legend('Location', 'best');

% 5. Global Trajectory (full bottom row)
nexttile([1, 2]); hold on; grid on;
plot(X_ref, Y_ref, 'k:',  'LineWidth', 1.8, 'DisplayName', 'Reference Path (r_{ref}, \beta = 0)');
plot(X_ol,  Y_ol,  'b--', 'LineWidth', 1.5, 'DisplayName', 'Open-Loop (ESC Off)');
plot(X_cl,  Y_cl,  'r-',  'LineWidth', 1.8, 'DisplayName', 'Closed-Loop (ESC On)');
xlabel('X [m]'); ylabel('Y [m]');
title('Global Trajectory'); legend('Location', 'southwest');

out_fig_path = fullfile(script_dir, '..', 'figures', 'ysc_low_mu.png');
exportgraphics(fig, out_fig_path, 'Resolution', 200);
fprintf('Saved low-mu verification figure to %s\n', out_fig_path);