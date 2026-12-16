function dke = preprocDke1Dof(sw, dke, simu)

%% Rigid bodies inertias at point O

dke.rod.I_O = shiftInertia(dke.rod.I_G, dke.rod.COM, dke.rod.mass);
dke.motorA.I_O = shiftInertia(dke.motorA.I_G, dke.motorA.COM, dke.motorA.mass);
dke.motorB.I_O = shiftInertia(dke.motorB.I_G, dke.motorB.COM, dke.motorB.mass);
dke.imuMount.I_O = shiftInertia(dke.imuMount.I_G, dke.imuMount.COM, dke.imuMount.mass);
dke.plateform.I_O = shiftInertia(dke.plateform.I_G, dke.plateform.COM, dke.plateform.mass);
dke.rwA.I_O = shiftInertia(dke.rwA.I_G, dke.rwA.COM, dke.rwA.mass);
dke.rwB.I_O = shiftInertia(dke.rwB.I_G, dke.rwB.COM, dke.rwB.mass);

%% Rigid bodies assembly

dke.assembly.mass = dke.rod.mass ...
                    + dke.motorA.mass ...
                    + dke.motorB.mass ...
                    + dke.rwA.mass ...
                    + dke.rwB.mass ...
                    + dke.imuMount.mass ...
                    + dke.plateform.mass;
                    
dke.assembly.COM =  (dke.rod.mass * dke.rod.COM ...
                    + dke.motorA.mass * dke.motorA.COM ...
                    + dke.motorB.mass * dke.motorB.COM ...
                    + dke.rwA.mass * dke.rwA.COM ...
                    + dke.rwB.mass * dke.rwB.COM ...
                    + dke.imuMount.mass * dke.imuMount.COM ...
                    + dke.plateform.mass * dke.plateform.COM)...
                    / dke.assembly.mass;
                
dke.assembly.theta_COM_offset = atan(dke.assembly.COM(2)/dke.assembly.COM(3));                
                
dke.assembly.I_O = 	dke.rod.I_O ...
     	+ dke.motorA.I_O...
       	+ dke.motorB.I_O ...
        + dke.rwA.I_O ...
        + dke.rwB.I_O ...
       	+ dke.imuMount.I_O ...
       	+ dke.plateform.I_O;
    
[dke.assembly.MOI_O, dke.assembly.POI_O] = inertiaMatrixToVectors(dke.assembly.I_O);    
                
%% Check that inertias are physical

checkInertiaProperties(dke.rod.I_O);
checkInertiaProperties(dke.motorA.I_O);
checkInertiaProperties(dke.motorB.I_O);
checkInertiaProperties(dke.rwA.I_O);
checkInertiaProperties(dke.rwB.I_O);
checkInertiaProperties(dke.imuMount.I_O);
checkInertiaProperties(dke.plateform.I_O);
checkInertiaProperties(dke.assembly.I_O);


%% Initial state

dke.initState.x0             = [dke.initState.theta dke.initState.theta_dot dke.initState.omega]';

%% Motor model
dke.motorA.cst1         = dke.rwA.I_G(1,1)/dke.motorA.Tw;
dke.motorA.cst2         = dke.motorA.Kw*dke.motorA.cst1;
dke.motorA.k            = dke.motorA.cst2*dke.motorA.R;
dke.motorA.f            = dke.motorA.cst1 - dke.motorA.k^2/dke.motorA.R;
dke.motorA.psd_omega    = dke.motorA.std_omega^2*sw.Ts; % [(rad/s)²/Hz]

%% IMU
dke.imu.psd_theta    	= dke.imu.std_theta^2*sw.Ts; % [rad²/Hz]
dke.imu.psd_bias     	= dke.imu.std_bias^2*sw.Ts; % [(rad)²/Hz]
dke.imu.psd_theta_dot   = dke.imu.std_theta_dot^2*sw.Ts; % [(rad/s)²/Hz]
dke.imu.psd_rrw     	= dke.imu.std_rrw^2*sw.Ts; % [(rad/s)²/Hz]



%% Dynamics
if simu.isUnstable
    dke.stability_factor    = 1;
    dke.stability_offset 	= pi/2;
else
    dke.stability_factor    = -1;
    dke.stability_offset 	= -pi/2;    
end

    