function db = database_invertedPendulum()
% The Body frame origine O is located at the interface between the world surface and
% the inverted pendulum. 
% +X_body: points in the same direction as the motor A
% +X_body: points in the same direction as the motor B
% +Z_body: points from the Body frame origine to the direction of the rod
% COM

%% ### Rod parameters ###
rod.mass        = 18.944e-3; % [kg]
rod.MOI_G       = [98859.818 98859.818 388.348]' * 1e-9; % [kgm²] Moment of Inertia at COM
rod.POI_G      	= [0 0 0]' * 1e-9; % [kgm²] Product of Inertia at COM
rod.COM      	= [0 0 125]' * 1e-3; % [m] COM position in Body frame

db.rod = rod;

%% ### Plateform parameters ###
plateform.mass     	= 15.197e-3; % [kg]
plateform.MOI_G   	= [2307.119 2307.121 2897.142]' * 1e-9; % [kgm²] Moment of Inertia at COM
plateform.POI_G    	= [524.662 -1.747 -1.734]' * 1e-9; % [kgm²] Product of Inertia at COM
plateform.COM       = [-3.477 -3.461 212.555]' * 1e-3; % [m] COM position in Body frame

db.plateform         = plateform;

%% ### Reaction wheels parameters ###


rwA.mass      	= 61.946 * 1e-3; % [kg]
rwA.MOI_G     	= [40688.606 20646.928 20632.768]' * 1e-9; %; % [kgm²] Moment of Inertia at COM
rwA.POI_G     	= [-0.094 -0.007 0.993]' * 1e-9; % [kgm²] Product of Inertia at COM
rwA.COM         = [24.987 -17.977 212.502]' * 1e-3; % [m] COM position in Body frame
rwA.axis        = [1 0 0]'; % [-] direction of rotation axis
db.rwA = rwA;

rwB.mass       	= 61.946 * 1e-3; % [kg]
rwB.MOI_G      	= [20634.134 40688.606 20645.562]' * 1e-9; %; % [kgm²] Moment of Inertia at COM
rwB.POI_G     	= [-0.03 4.297 -0.089]' * 1e-9; % [kgm²] Product of Inertia at COM
rwB.COM         = [-17.993 24.987 212.522]' * 1e-3; % [m] COM position in Body frame
rwB.axis       	= [0 1 0]'; % [-] direction of rotation axis
db.rwB = rwB;

%% ### Motors parameters ###

motorA.omega_max                    = 96; % [rad/s]
motorA.torque_max                   = 0.016; % [Nm]
motorA.voltage_setpoint_max         = 12; % [V]
motorA.voltage_deadzone             = 0.1; % [V];
motorA.Tw                           = 0.0384; % [s]
motorA.Kw                           = 2.3971; % [rad/s/V]
motorA.R                            = 12.7; % [Ohm]
motorA.lsb_omega                    = 0.9060; % [rad/s]
motorA.std_omega                    = motorA.lsb_omega/2; % [rad/s]
motorA.omega_seed                   = 947634;
motorA.Ts                           = 1e-2; % [s]

motorA.mass     = 21.735e-3; % [kg]
motorA.MOI_G    = [400.204 1934.965 1881.667]' * 1e-9;
motorA.POI_G    = [-37.979 -6.967 6.573]' * 1e-9;
motorA.COM      = [2.461 -18.143 212.523]' * 1e-3; % [m] COM position in Body frame
db.motorA       = motorA;

motorB.omega_max                    = 96; % [rad/s]
motorB.torque_max                   = 0.016; % [Nm]
motorB.voltage_setpoint_max         = 12; % [V]
motorB.voltage_deadzone           	= 0.1; % [V];
motorB.Tw                           = 0.0384; % [s]
motorB.Kw                           = 2.3971; % [rad/s/V]
motorB.R                            = 12.2; % [Ohm]
motorB.lsb_omega                    = 0.9060; % [rad/s]
motorB.std_omega                    = motorB.lsb_omega/2; % [rad/s]
motorB.omega_seed                   = 267894;
motorB.Ts                           = 1e-2; % [s]

motorB.mass     = 21.735e-3; % [kg]
motorB.MOI_G    = [1934.965 400.204 1881.667]' * 1e-9;
motorB.POI_G    = [-37.979 -6.573 6.967]' * 1e-9;
motorB.COM      = [-18.143 2.461 212.477]' * 1e-3; % [m] COM position in Body frame
db.motorB       = motorB;

%% ### IMU mount parameters ###
imuMount.mass     	= 61.663e-3; % [kg]
imuMount.MOI_G    	= [8384.989 8466.201 3682.903]' * 1e-9; % [kgm²] Moment of Inertia at COM
imuMount.POI_G     	= [2.274 -4.335 -8.078]' * 1e-9; % [kgm²] Product of Inertia at COM
imuMount.COM        = [-0.088 -0.007 262.369]' * 1e-3; % [m] COM position in Body frame

db.imuMount         = imuMount;



%% ### IMU ###

imu.std_theta     	= 0.0102; % [rad]
imu.lsb_theta       = 0.001; % [rad]
imu.theta_seed      = 134522;
imu.std_bias        = 0.0349; % [rad] bias du to CoM offset

imu.std_theta_dot  	= 0.0171; % [rad/s]
imu.lsb_theta_dot  	= 0.004; % [rad/s]
imu.theta_dot_bias  = 0.0033; % [rad/s]
imu.theta_dot_seed  = 139722;
imu.std_rrw         = 0; % [rad/s]
imu.rrw_seed        = 104042;

db.imu = imu;