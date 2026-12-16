function [simu, dke, sw] = defaultInit1Dof(database)

db = database();

%% ### Simulation ###

simu.Ts     = 1e-4; % [s] Simulation sample time
simu.tEnd   = 20; % [s] Simulation final time
simu.tVec   = 0:simu.Ts:simu.tEnd; % [s] Simulation time vector

simu.isUnstable = true; 

simu.ctrl = 'none';

sw.Ts       = 1e-2; % [s] Software sample time



%% ### Initial conditions ###

dke.initState.theta          = 0; % [rad]
dke.initState.theta_dot      = 0; % [rad/s]
dke.initState.omega          = 0; % [rad/s]


%% ### Bodies ###
dke.rod         = db.rod;
dke.motorA      = db.motorA;
dke.motorB      = db.motorB;
dke.rwA         = db.rwA;
dke.rwB         = db.rwB;
dke.imuMount    = db.imuMount;
dke.plateform   = db.plateform;

%% ### Bodies inertias ###

dke.rod.I_G             = inertiaMatrix(dke.rod.MOI_G, dke.rod.POI_G);
dke.motorA.I_G          = inertiaMatrix(dke.motorA.MOI_G, dke.motorA.POI_G);
dke.motorB.I_G          = inertiaMatrix(dke.motorB.MOI_G, dke.motorB.POI_G);
dke.imuMount.I_G        = inertiaMatrix(dke.imuMount.MOI_G, dke.imuMount.POI_G);
dke.plateform.I_G       = inertiaMatrix(dke.plateform.MOI_G, dke.plateform.POI_G);
dke.rwA.I_G             = inertiaMatrix(dke.rwA.MOI_G, dke.motorA.POI_G);
dke.rwB.I_G             = inertiaMatrix(dke.rwB.MOI_G, dke.motorB.POI_G);

%% IMU

dke.imu = db.imu;

%% ### Environnement ###

dke.g = 9.80665; % [m/s²]

%% ### KF Observer ###
sw.kf.S     = diag([0.0015^2 0.003^2 100^2 0.2*2]);
sw.kf.G     = eye(4); % Process noise input matrix
sw.kf.P0    = diag([(0.5*pi/180)^2 (2*pi/180)^2 (100*pi/180)^2 (1*pi/180)^2]); % Initial state covariance matrix
sw.kf.R     = diag([dke.imu.std_theta^2 dke.imu.std_theta_dot^2 dke.motorA.std_omega^2]);

%% ### LQR ###
sw.lqr.Q = diag([1 2 5]); 
sw.lqr.R = 10;

% control input filter
sw.lqr.wc = 2*pi/0.1;
sw.lqr.xi = 1;
sw.lqr.Ks = 1;

end

