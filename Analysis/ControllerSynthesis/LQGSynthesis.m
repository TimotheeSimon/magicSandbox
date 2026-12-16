clear all

%% Load data
db = @database_invertedPendulum;
[simu, dke, sw] = defaultInit1Dof(db);

%% Preprocessing

simu.ctrl       = 'lqr';
simu.tEnd       = 20; % [s] Simulation final time
simu.sf_tau_d   = 0;
dke.initState.theta                     = 0.5*pi/180; % [rad]
dke.motorA.voltage_setpoint_max         = 12; % [V]
dke.motorA.voltage_deadzone             = 0; % [V]
dke.motorA.omega_max                    = 40/5*dke.motorA.voltage_setpoint_max; % [rad/s]

sw.lqr.Q = diag([1 2 5]); 
sw.lqr.R = 10;

% modify CoM pos to match current real HW implementation
sf_CoM = 0.8;
dke.rwA.COM(3)              = dke.rwA.COM(3) * sf_CoM;
dke.rwB.COM(3)              = dke.rwB.COM(3) * sf_CoM;
dke.imuMount.COM(3)         = dke.imuMount.COM(3) * sf_CoM;
dke.plateform.COM(3)        = dke.plateform.COM(3) * sf_CoM;
dke.motorA.COM(3)           = dke.motorA.COM(3) * sf_CoM;
dke.motorB.COM(3)           = dke.motorB.COM(3) * sf_CoM;
dke.rod.COM(3)              = dke.rod.COM(3) * sf_CoM;

sf_sig = 1;
dke.imu.std_theta     	= 0.0102*sf_sig; % [rad]
dke.imu.std_theta_dot  	= 0.0171*sf_sig; % [rad/s]
dke.imu.theta_dot_bias  = 0.0033; % [rad/s]

dke     = preprocDke1Dof(sw, dke, simu);

% Patch CoM offset to a worst case
dke.assembly.theta_COM_offset   = 1.5*pi/180;

sw      = preprocSw1Dof(sw, dke);

%% Simulation initialisation
simIn = Simulink.SimulationInput('SIMULATOR_1DOF');
simIn.setVariable('dke',dke);
simIn.setVariable('sw',sw);
simIn.setVariable('simu',simu);
%% Simulation run

tic
simOut = sim(simIn);
toc

%% Data logging
theta_meas      = simOut.logsout.get('theta_meas').Values;
theta_dot_meas  = simOut.logsout.get('theta_dot_meas').Values;
omega_meas      = simOut.logsout.get('omega_meas').Values;
theta_est_err       = simOut.logsout.get('theta_est_err').Values;
theta_dot_est_err   = simOut.logsout.get('theta_dot_est_err').Values;
omega_est_err       = simOut.logsout.get('omega_est_err').Values;
bias_est_err        = simOut.logsout.get('bias_est_err').Values;
sigma               = simOut.logsout.get('sigma').Values;

%% Plotting

nSigma = 3;

figure('Color', [1 1 1]);
subplot(411)
stairs(theta_est_err.Time, theta_est_err.Data, 'b'); hold on; grid on;
stairs(sigma.Time, nSigma*sigma.Data(:,1), 'r');
stairs(sigma.Time, -nSigma*sigma.Data(:,1), 'r');
legend('$\epsilon_{\theta}$','$3\sigma$', 'Interpreter', 'latex');
subplot(412)
stairs(theta_dot_est_err.Time, theta_dot_est_err.Data, 'b'); hold on; grid on;
stairs(sigma.Time, nSigma*sigma.Data(:,2), 'r');
stairs(sigma.Time, -nSigma*sigma.Data(:,2), 'r');
legend('$\epsilon_{\dot{\theta}}$','$3\sigma$', 'Interpreter', 'latex'); 
subplot(413)
stairs(omega_est_err.Time, omega_est_err.Data, 'b'); hold on; grid on;
stairs(sigma.Time, nSigma*sigma.Data(:,3), 'r');
stairs(sigma.Time, -nSigma*sigma.Data(:,3), 'r');
legend('$\epsilon_{\omega}$','$3\sigma$', 'Interpreter', 'latex'); 
subplot(414)
stairs(bias_est_err.Time, bias_est_err.Data, 'b'); hold on; grid on;
stairs(sigma.Time, nSigma*sigma.Data(:,4), 'r');
stairs(sigma.Time, -nSigma*sigma.Data(:,4), 'r');
legend('$\epsilon_{b}$','$3\sigma$', 'Interpreter', 'latex'); 

%% Recording data
saveSensorData = false;
if saveSensorData
    save('simulatedSensors.mat', 'theta_meas', 'theta_dot_meas', 'omega_meas');
end
