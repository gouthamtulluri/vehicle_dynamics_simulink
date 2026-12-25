if ~exist('veh', 'var')
    run(fullfile(fileparts(mfilename('fullpath')), 'init_params.m'));
end

%Open/Closed-Loop toggle
ysc_enable = 1;
v_x_nom = 25.0;
ctrl = struct();
ctrl.k_us = veh.m * (veh.l_r * veh.C_ar - veh.l_f * veh.C_af) / ((veh.l_f + veh.l_r) * veh.C_af * veh.C_ar);
ctrl.eta = 0.85;
ctrl.tau = 0.04;
ctrl.Mz_max = 4000;
ctrl.Mz_rate = 40000;

A_nom = [ -(veh.C_af + veh.C_ar)/(veh.m * v_x_nom), (veh.l_r * veh.C_ar - veh.l_f * veh.C_af)/(veh.m * v_x_nom) - v_x_nom;
    (veh.l_r * veh.C_ar - veh.l_f * veh.C_af)/(veh.I_z * v_x_nom), -(veh.l_f * veh.l_f * veh.C_af + veh.l_r * veh.l_r * veh.C_ar)/(veh.I_z * v_x_nom)];
B_Mz = [0; 1 / veh.I_z];
Q    = diag([1e3, 1e6]);    % Tune state weights: [v_y, r]
R    = 1e-3;                % Tune actuator effort penalty on M_z
K    = lqr(A_nom, B_Mz, Q, R);   % Returns 1x2 vector: [k_vy, k_r]

ctrl.k_vy = K(1);
ctrl.k_r = K(2);

A_cl = A_nom - B_Mz * K;
poles = eig(A_cl);
assert(all(real(poles) < 0));
[~, z_ol] = damp(ss(A_nom, B_Mz, eye(2), 0));
[~, z_cl] = damp(ss(A_cl,  B_Mz, eye(2), 0));
fprintf('LQR Gains: k_vy = %.1f Nm/(m/s), k_r = %.1f Nm/(rad/s)\n', ctrl.k_vy, ctrl.k_r);
fprintf('Damping ratio at %.0f m/s: OL = %.3f -> CL = %.3f\n', v_x_nom, z_ol(1), z_cl(1));