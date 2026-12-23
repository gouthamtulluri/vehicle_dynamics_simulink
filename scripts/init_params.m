%% Vehicle Parameters (1:1 match with veh-dyn-sysid/src/params.py)
veh = struct();
veh.m   = 1500.0;   % Mass [kg]
veh.I_z = 2500.0;   % Yaw moment of inertia [kg*m^2]
veh.l_f = 1.2;      % CG to front axle [m]
veh.l_r = 1.6;      % CG to rear axle [m]
veh.g   = 9.81;     % Gravity [m/s^2]
veh.mu  = 0.85;     % Tire-road friction coefficient [-]
veh.B_f = 8.0;      % Pacejka front stiffness factor [-]
veh.B_r = 9.0;      % Pacejka rear stiffness factor [-]
veh.C   = 1.3;      % Pacejka shape factor [-]
veh.E   = 0.0;      % Pacejka curvature factor [-]

% Derived axle loads and Pacejka peak factors
L        = veh.l_f + veh.l_r;
veh.F_zf = veh.m * veh.g * veh.l_r / L;
veh.F_zr = veh.m * veh.g * veh.l_f / L;
veh.D_f  = veh.mu * veh.F_zf;
veh.D_r  = veh.mu * veh.F_zr;
veh.C_af = veh.B_f * veh.C * veh.D_f;
veh.C_ar = veh.B_r * veh.C * veh.D_r;

%% Load Python Golden Reference & Configure Simulation Inputs
script_dir = fileparts(mfilename('fullpath'));
ref_path   = fullfile(script_dir, '..', 'data', 'golden_ref_ramp.csv');
ref        = readtable(ref_path);

sim_dt    = round(ref.t(2) - ref.t(1), 6);   % 0.01 s
sim_t_end = ref.t(end);                      % 4.0 s
v_x0      = ref.v_x(1);                      % 25.0 m/s
delta_in  = [ref.t, ref.delta];              % [time, steering_rad] for From Workspace

fprintf('Loaded params & golden ref (%d samples, dt=%.3f s, v_x=%.1f m/s)\n', ...
    height(ref), sim_dt, v_x0);

run(fullfile(script_dir,'init_buses.m'));