clear all;
close all;

%% User inputs

% Initial guess
Ks  = 2;
tau = 1e-1;

% Axis to estimate
axis = 2; % 1:X, 2:Y

% Plotting flags
isPlotMeasurements = 0;
isPlotInitialGuess = 0;


%% Load Data

data    = readtable('motor_step_acquisition.csv');

Ts      = 5e-3;
n       = length(data.timestamp);
time    = 0:Ts:(n-1)*Ts;
r2d     = 180/pi;
rps2rpm = 60/(2*pi); 

%% Preprocessing 

idxStep = find(time==3.4):find(time==4.4);
time_step               = time(idxStep) - time(idxStep(1));

if axis==1
	motorRateData = data.rate_motor_x;
elseif axis==2
	motorRateData = data.rate_motor_y;
end
rate_step             = motorRateData(idxStep);

u_step                  = zeros(length(idxStep),1);
u_step(rate_step>0)	= 5;

if isPlotMeasurements
    figure;
    subplot(211)
    stairs(time_step, rate_step * rps2rpm)
    xlabel('time [s]')
    ylabel('motor rates [RPM]')
    subplot(212)
    stairs(time_step, u_step);
    xlabel('time [s]')
    ylabel('input voltage [V]')
end



%% Experiment definition

mdl = 'dc_motor_order_1';
exp = sdo.Experiment(mdl);

rateSignal                  = Simulink.SimulationData.Signal;
rateSignal.Name             = 'rate';
rateSignal.BlockPath        = [mdl '/1st order DC motor'];
rateSignal.PortType         = 'outport';
rateSignal.PortIndex        = 1;
rateSignal.Values           = timeseries(rate_step, time_step);

exp.OutputData          = rateSignal;
exp.InputData           = timeseries(u_step, time_step);

Simulator    = createSimulator(exp);

    
if isPlotInitialGuess
    Simulator    = sim(Simulator);
    
    SimLog          = find(Simulator.LoggedData,get_param(mdl,'SignalLoggingName'));
    rate            = find(SimLog,'rate');
    
    figure;
    plot(time_step, rate_step, rate.Values.Time, rate.Values.Data); grid on
end

open(mdl)
p = sdo.getParameterFromModel(mdl,{'Ks','tau'});
p(1).Value = Ks;    p(1).Minimum = 1/2;     	p(1).Maximum =  3;
p(2).Value = tau;   p(2).Minimum = 1e-3;        p(2).Maximum = 0.4;


s = getValuesToEstimate(exp);
v = [p;s];

estFcn = @(v) dcMotorIdentification_Objective(v,Simulator,exp);

%% Run optimization

opt = sdo.OptimizeOptions;
opt.Method = 'lsqnonlin';
vOpt = sdo.optimize(estFcn,v,opt)


Ks      = vOpt(1).Value
tau     = vOpt(2).Value

exp = setEstimatedValues(exp,vOpt);

%% Plot final result

Simulator    = createSimulator(exp);
Simulator    = sim(Simulator);

SimLog          = find(Simulator.LoggedData,get_param(mdl,'SignalLoggingName'));
rate            = find(SimLog,'rate');
voltage         = find(SimLog,'voltage');

figure;
plot(time_step, rate_step, rate.Values.Time, rate.Values.Data); grid on
xlabel('time [s]')
ylabel('motor rates [rad/s]')
legend('measured', 'simulated', 'location', 'southeast')
