clear; clc;

%%Reproducible Run
script_dir = fileparts(mfilename('fullpath'));
run(fullfile(script_dir,'init_params.m'));
addpath(fullfile(script_dir, '..', 'models'));

out = sim('vehicle_2dof_plant.slx');
bus_vals = out.logsout.getElement('VehStateBus').Values;

%%Time-grid check
t_sim = bus_vals.v_y.Time;
assert(length(t_sim) == length(ref.t));
assert(max(abs(t_sim - ref.t)) < 1e-12);

%%6-channel error audit
channels = ["v_y", "r", "psi", "X", "Y", "a_y"];
for ch = channels
    d_sim = bus_vals.(ch).Data;
    err = ref.(ch) - d_sim;
    max_abs_err = max(abs(err));
    rmse = sqrt(mean(err.^2));

    %Pass/Fail gate
    assert(max_abs_err < 1e-10)
    fprintf('For %s (Max Abs Error = %.3e, RMSE = %.3e )\n', ...
        ch, max_abs_err, rmse);
end

%% Parity Proof Figure
r_sim  = bus_vals.r.Data;
ay_sim = bus_vals.a_y.Data;
vy_sim = bus_vals.v_y.Data;
X_sim  = bus_vals.X.Data;
Y_sim  = bus_vals.Y.Data;

fig = figure('Color', 'w', 'Position', [100, 100, 1100, 800]);
tl = tiledlayout(3, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
title(tl, '2-DOF Pacejka Plant Parity: Python Golden Ref vs. Simulink (ode4, dt = 0.01 s)');

% 1. Yaw rate
nexttile;
plot(ref.t, ref.r, 'b-', 'LineWidth', 1.8); hold on;
plot(ref.t, r_sim, 'r--', 'LineWidth', 1.5);
ylabel('r [rad/s]'); title('Yaw Rate'); grid on;
legend('Python', 'Simulink', 'Location', 'best');

% 2. Lateral acceleration
nexttile;
plot(ref.t, ref.a_y, 'b-', 'LineWidth', 1.8); hold on;
plot(ref.t, ay_sim, 'r--', 'LineWidth', 1.5);
ylabel('a_y [m/s^2]'); title('Lateral Acceleration'); grid on;

% 3. Lateral velocity
nexttile;
plot(ref.t, ref.v_y, 'b-', 'LineWidth', 1.8); hold on;
plot(ref.t, vy_sim, 'r--', 'LineWidth', 1.5);
xlabel('Time [s]'); ylabel('v_y [m/s]'); title('Lateral Velocity'); grid on;

% 4. Global trajectory
nexttile;
plot(ref.X, ref.Y, 'b-', 'LineWidth', 1.8); hold on;
plot(X_sim, Y_sim, 'r--', 'LineWidth', 1.5);
xlabel('X [m]'); ylabel('Y [m]'); title('Global Trajectory');
axis equal; grid on;

% 5. Residuals (spanning bottom row)
nexttile([1, 2]);
plot(ref.t, ref.r - r_sim, 'LineWidth', 1.2); hold on;
plot(ref.t, ref.v_y - vy_sim, 'LineWidth', 1.2);
plot(ref.t, ref.a_y - ay_sim, 'LineWidth', 1.2);
xlabel('Time [s]'); ylabel('Residual (Py - SL)');
title('State & Output Residuals (Scale: Machine Precision)'); grid on;
legend('r [rad/s]', 'v_y [m/s]', 'a_y [m/s^2]', 'Location', 'best');

out_fig_path = fullfile(script_dir, '..', 'figures', 'plant_parity.png');
exportgraphics(fig, out_fig_path, 'Resolution', 200);
fprintf('Saved parity figure to %s\n', out_fig_path);


