function [simu, dke, sw] = defaultInit3Dof(database)

db = database();


%% ### Simulation ###

simu.dt = 1e-4; % [s] Simulation sample time
simu.tEnd = 10; % [s] Simulation final time
simu.tVec = 0:simu.dt:simu.tEnd; % [s] Simulation time vector

sw.Ts = 1e-2; % [s] Software sample time

%% ### Initial conditions ###

dke.initState.w_body = [0 0 0]'; % [rad/s] initial body rates
dke.initState.w_rw = [0 0]'; % [rad/s] initial RWs rates

%% ### Bodies ###
dke.rod         = db.rod;
dke.motorA      = db.motorA;
dke.motorB      = db.motorB;
dke.rwA         = db.rwA;
dke.rwB         = db.rwB;
dke.imuMount    = db.imuMount;
dke.plateform   = db.plateform;

%% Bodies inertias

dke.rod.I_G             = inertiaMatrix(dke.rod.MOI_G, dke.rod.POI_G);
dke.motorA.I_G          = inertiaMatrix(dke.motorA.MOI_G, dke.motorA.POI_G);
dke.motorB.I_G          = inertiaMatrix(dke.motorB.MOI_G, dke.motorB.POI_G);
dke.imuMount.I_G        = inertiaMatrix(dke.imuMount.MOI_G, dke.imuMount.POI_G);
dke.plateform.I_G       = inertiaMatrix(dke.plateform.MOI_G, dke.plateform.POI_G);
dke.rwA.I_G             = inertiaMatrix(dke.rwA.MOI_G, dke.motorA.POI_G);
dke.rwB.I_G             = inertiaMatrix(dke.rwB.MOI_G, dke.motorB.POI_G);

end

