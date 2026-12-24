clear; clc;

script_dir = fileparts(mfilename('fullpath'));
run(fullfile(script_dir,'init_params.m'));
delta_in = [0, 0; 1, 0];
addpath(fullfile(script_dir, '..', 'models'));
mdl = 'vehicle_2dof_plant';
v_x = [15, 25, 35];

load_system(mdl);

io(1) = linio([mdl '/Steering Input'], 1, 'input'); 
io(2) = linio([mdl '/External Yaw'], 1, 'input');
io(3) = linio([mdl '/Vehicle_2DOF_Plant/Chassis_Dynamics'], 1, 'output');        %v_y
io(4) = linio([mdl '/Vehicle_2DOF_Plant/Chassis_Dynamics'], 2, 'output');        %r
io(5) = linio([mdl '/Vehicle_2DOF_Plant/Chassis_Dynamics'], 3, 'output');        %a_y

%Understeer Gradient
k_us = veh.m * (veh.l_r * veh.C_ar - veh.l_f * veh.C_af) / ((veh.l_f + veh.l_r) * veh.C_af * veh.C_ar);
assert(k_us > 0);
fprintf('\nUndersteer Gradient: %.3e\n', k_us);
poles = zeros(2, length(v_x));
zeta = zeros(1, length(v_x));
r_gain_sl = zeros(1, length(v_x));

for k = 1:length(v_x)
    v_x0 = v_x(k);
    sys   = linearize(mdl, io);
    assert(sys.Ts == 0);
    idx = [find(strcmp(sys.StateName, 'v_y')), ...
    find(strcmp(sys.StateName, 'r'))];
    assert(numel(idx) == 2, 'State Name missing')
    sys_2dof = ss(sys.A(idx, idx), sys.B(idx, :), sys.C(:, idx), sys.D);

    %Analytical State-Space Matrices
    A_an = [ -(veh.C_af + veh.C_ar)/(veh.m * v_x0), (veh.l_r * veh.C_ar - veh.l_f * veh.C_af)/(veh.m * v_x0) - v_x0;
             (veh.l_r * veh.C_ar - veh.l_f * veh.C_af)/(veh.I_z * v_x0), -(veh.l_f * veh.l_f * veh.C_af + veh.l_r * veh.l_r * veh.C_ar)/(veh.I_z * v_x0)];
    B_an = [veh.C_af / veh.m, 0;
        veh.l_f * veh.C_af / veh.I_z, 1/veh.I_z];
    C_an_ay = [-(veh.C_af + veh.C_ar)/(veh.m * v_x0), (veh.C_ar * veh.l_r - veh.C_af * veh.l_f)/(veh.m * v_x0)];  %Only for a_y
    C_an = [eye(2); C_an_ay];
    D_an_ay = [veh.C_af / veh.m, 0]; %Only for a_y
    D_an = [zeros(2,2); D_an_ay];

    %Error between Analytical and Model based State-Space matrices
    err_A    = max(abs(sys_2dof.A - A_an), [], 'all');
    err_B   = max(abs(sys_2dof.B - B_an), [], 'all');
    err_C    = max(abs(sys_2dof.C - C_an), [], 'all');
    err_D    = max(abs(sys_2dof.D - D_an), [], 'all');
    
    fprintf('\n================================\n');
    fprintf('\nFor vx = %.3f\n', v_x0)

    assert(err_A < 1e-5);
    fprintf('Max error in A: %.3e\n', err_A);
    assert(err_B < 1e-5);
    fprintf('Max error in B: %.3e\n', err_B);
    assert(err_C < 1e-5);
    fprintf('Max error in C: %.3e\n', err_C);
    assert(err_D < 1e-5);
    fprintf('Max error in D: %.3e\n', err_D);

    %Steady-State Yaw Rate gain
    r_gain_an = v_x0 / (veh.l_f + veh.l_r + k_us * v_x0 * v_x0);
    fprintf('Steady State Yaw Rate gain: %.3e\n', r_gain_an);

    %Metrics per speed
    poles(:, k) = eig(sys_2dof.A);
    assert(all(real(poles(:,k)) < 0));
    p = poles(:, k);
    [~, z]      = damp(sys_2dof);
    zeta(k)     = z(1);
    fprintf('Damping ratio (zeta): %.4f | Poles: %.3f %+.3fj, %.3f %+.3fj\n', ...
        zeta(k), real(p(1)), imag(p(1)), real(p(2)), imag(p(2)));
    G_dc        = dcgain(sys_2dof);
    r_gain_sl(k)    = G_dc(2, 1); 
    err_r_gain = (abs(r_gain_an - r_gain_sl(k)));
    assert(err_r_gain < 1e-5);
    fprintf('Abs error in Steady State Yaw Rate gain: %.3e\n', err_r_gain);
end

assert(all(diff(zeta) < 0));

%% Linear Analysis Proof Figure
fig = figure('Color', 'w', 'Position', [100, 100, 1300, 420]);
tl = tiledlayout(1, 3, 'TileSpacing', 'compact', 'Padding', 'compact');
title(tl, sprintf('2-DOF Linearized Plant Analysis (K_{us} = %.4f rad/(m/s^2))', k_us));

% 1. s-Plane Pole Migration
nexttile; hold on; grid on;
markers = {'o', 's', '^'};
for k = 1:length(v_x)
    plot(real(poles(:, k)), imag(poles(:, k)), markers{k}, ...
        'MarkerSize', 8, 'LineWidth', 1.6, ...
        'DisplayName', sprintf('v_x = %d m/s', v_x(k)));
end
xline(0, '--k', 'HandleVisibility', 'off');
yline(0, ':k', 'HandleVisibility', 'off');
xlabel('Real [1/s]'); ylabel('Imag [rad/s]');
title('Pole Migration'); legend('Location', 'best');

% 2. Damping Ratio vs. Speed
nexttile;
plot(v_x, zeta, '-o', 'LineWidth', 1.6, 'MarkerSize', 7);
grid on;
xlabel('v_x [m/s]'); ylabel('Damping Ratio \zeta [-]');
title('Lateral-Yaw Damping vs. Speed');

% 3. Steady-State Yaw-Rate Gain Overlay
nexttile;
vx_grid = linspace(5, 45, 200);
r_gain_curve = vx_grid ./ ((veh.l_f + veh.l_r) + k_us * vx_grid.^2);
plot(vx_grid, r_gain_curve, 'b-', 'LineWidth', 1.6); hold on;
plot(v_x, r_gain_sl, 'ro', 'MarkerSize', 7, 'LineWidth', 1.5);
grid on;
xlabel('v_x [m/s]'); ylabel('G_r = r_{ss} / \delta_f [1/s]');
title('Steady-State Yaw-Rate Gain');
legend('Analytical 2-DOF', 'Simulink Linearized', 'Location', 'southeast');

out_fig_path = fullfile(script_dir, '..', 'figures', 'linear_analysis.png');
exportgraphics(fig, out_fig_path, 'Resolution', 200);
fprintf('Saved linear analysis figure to %s\n', out_fig_path);