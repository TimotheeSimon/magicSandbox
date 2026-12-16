clear all;
close all;

%% User input

isPlotTheta         = 0;
isPlotThetaDot      = 0;
isPlotMotorRate     = 1;

%% Load Data

load('simulatedSensors.mat');
Ts_sim = theta_meas.Time(2) - theta_meas.Time(1);

data    = readtable('sensor_measurements.csv');
% data    = readtable('sensor_measurements_50.csv');
% data    = readtable('sensor_measurement_no_RPM.csv');
% data    = readtable('sensor_measurements_strong_filtering.csv');

Ts      = 5e-3;
n       = length(data.timestamp);
time    = 0:Ts:(n-1)*Ts;
r2d     = 180/pi;
rps2rpm = 60/(2*pi); 

%% Preprocessing

data.theta_meas_x = data.theta_meas_x - mean(data.theta_meas_x);
data.theta_meas_y = data.theta_meas_y - mean(data.theta_meas_y);

% fc = 20; % [Hz]
% alpha = Ts/(1/fc+Ts);
% 
% tmp_x = data.theta_meas_x;
% tmp_y = data.theta_meas_y;
% for i = 2:n
%     data.theta_meas_x(i) = alpha * tmp_x(i) + (1-alpha) *  data.theta_meas_x(i-1);
%     data.theta_meas_y(i) = alpha * tmp_y(i) + (1-alpha) *  data.theta_meas_y(i-1);
% end



%% Theta measurement

if isPlotTheta
    figure;
    stairs(time, data.theta_meas_x * r2d); hold on
    stairs(time, data.theta_meas_y * r2d);
    stairs(theta_meas.Time, theta_meas.Data * r2d);
    title('Attitude measurements');
    ylabel('theta\_meas [deg]');
    legend('x', 'y', 'sim');

    std_theta_meas_x    = std(data.theta_meas_x) 
    std_theta_meas_y    = std(data.theta_meas_y)
    avg_theta_meas_x    = mean(data.theta_meas_x) 
    avg_theta_meas_y    = mean(data.theta_meas_y) 

    theta_model_x   = randn(n,1) * std_theta_meas_x;
    theta_model_y   = randn(n,1) * std_theta_meas_y;

    [psdSs_theta_meas_x, freq]  = pwelch(data.theta_meas_x, [], [], [], 1/Ts, "onesided");
    [psdSs_theta_meas_y, freq]  = pwelch(data.theta_meas_y, [], [], [], 1/Ts, "onesided");
    [psdSs_theta_model_x, freq] = pwelch(theta_model_x, [], [], [], 1/Ts, "onesided");
    [psdSs_theta_model_y, freq] = pwelch(theta_model_y, [], [], [], 1/Ts, "onesided");
    [psdSs_theta_sim, freqSim] 	= pwelch(theta_meas.Data, [], [], [], 1/Ts_sim, "onesided");

    figure;
    subplot(211)
    loglog(freq,psdSs_theta_meas_x); grid on; hold on
    loglog(freq,psdSs_theta_model_x); grid on; hold on
    loglog(freqSim,psdSs_theta_sim); grid on; hold on
    title('Single-Sided PSD X');
    subplot(212)
    loglog(freq,psdSs_theta_meas_y); grid on; hold on
    loglog(freq,psdSs_theta_model_y); grid on; hold on
    loglog(freqSim,psdSs_theta_sim); grid on; hold on
    title('Single-Sided PSD Y');
    xlabel('Frequency [Hz]');
    ylabel('[(rad)^2/Hz]');
    legend('measure','model', 'simulated')

    cumSumPwSpec_x      = cumSumPwSpec_psdSs(psdSs_theta_meas_x, freq);
    cumSumPwSpec_y      = cumSumPwSpec_psdSs(psdSs_theta_meas_y, freq);
    cumSumPwSpec_sim    = cumSumPwSpec_psdSs(psdSs_theta_sim, freqSim);

    figure;
    loglog(freq(1:end-1),cumSumPwSpec_x); grid on; hold on
    loglog(freq(1:end-1),cumSumPwSpec_y);
    loglog(freqSim(1:end-1),cumSumPwSpec_sim);
end


%% Theta dot measurement

if isPlotThetaDot
    figure;
    stairs(time, data.theta_dot_meas_x * r2d); hold on
    stairs(time, data.theta_dot_meas_y * r2d);
    stairs(theta_dot_meas.Time, theta_dot_meas.Data * r2d);
    title('Rates measurements');
    ylabel('theta\_dot\_meas [deg/s]');
    legend('x', 'y', 'sim');

    std_theta_dot_meas_x    = std(data.theta_dot_meas_x) 
    std_theta_dot_meas_y    = std(data.theta_dot_meas_y) 
    avg_theta_dot_meas_x    = mean(data.theta_dot_meas_x) 
    avg_theta_dot_meas_y    = mean(data.theta_dot_meas_y) 

    theta_dot_model_x   = cumsum(randn(n,1) * std_theta_dot_meas_x)*Ts + randn(n,1) * std_theta_dot_meas_x + avg_theta_dot_meas_x; 
    theta_dot_model_y   = cumsum(randn(n,1) * std_theta_dot_meas_x)*Ts + randn(n,1) * std_theta_dot_meas_y + avg_theta_dot_meas_y ;

    [psdSs_theta_dot_meas_x, freq] = pwelch(data.theta_dot_meas_x, [], [], [], 1/Ts, "onesided");
    [psdSs_theta_dot_meas_y, freq] = pwelch(data.theta_dot_meas_y, [], [], [], 1/Ts, "onesided");
    [psdSs_theta_dot_model_x, freq] = pwelch(theta_dot_model_x, [], [], [], 1/Ts, "onesided");
    [psdSs_theta_dot_model_y, freq] = pwelch(theta_dot_model_y, [], [], [], 1/Ts, "onesided");
    [psdSs_theta_dot_sim, freqSim] = pwelch(theta_dot_meas.Data, [], [], [], 1/Ts_sim, "onesided");
    
    figure;
    subplot(211)
    loglog(freq,psdSs_theta_dot_meas_x); grid on; hold on
    loglog(freq,psdSs_theta_dot_model_x);
    loglog(freqSim,psdSs_theta_dot_sim);
    title('Single-Sided PSD');
    subplot(212)
    loglog(freq,psdSs_theta_dot_meas_y); grid on; hold on
    loglog(freq,psdSs_theta_dot_model_y);
    loglog(freqSim,psdSs_theta_dot_sim);
    xlabel('Frequency [Hz]');
    ylabel('[(rad/s)^2/Hz]');
    legend('measure','model', 'simulated')

    cumSumPwSpec_x = cumSumPwSpec_psdSs(psdSs_theta_dot_meas_x, freq);
    cumSumPwSpec_y = cumSumPwSpec_psdSs(psdSs_theta_dot_meas_y, freq);
    cumSumPwSpec_sim    = cumSumPwSpec_psdSs(psdSs_theta_dot_sim, freqSim);

    figure;
    loglog(freq(1:end-1),cumSumPwSpec_x); grid on; hold on
    loglog(freq(1:end-1),cumSumPwSpec_y);
    loglog(freqSim(1:end-1),cumSumPwSpec_sim);
end

%% Motor rates measurements

if isPlotMotorRate

    figure;
    stairs(time, data.rate_motor_x * rps2rpm); hold on
    stairs(time, data.rate_motor_y * rps2rpm);
    stairs(omega_meas.Time, omega_meas.Data * rps2rpm);
    title('Motor rates measurements');
    ylabel('rates\_motor\_meas [RPM]');
    legend('x', 'y', 'sim');

    std_rate_motor_x    = std(data.rate_motor_x) * rps2rpm
    std_rate_motor_y    = std(data.rate_motor_y) * rps2rpm

    [psdSs_rate_motor_x, freq] = pwelch(data.rate_motor_x, [], [], [], 1/Ts, "onesided");
    [psdSs_rate_motor_y, freq] = pwelch(data.rate_motor_y, [], [], [], 1/Ts, "onesided");
    [psdSs_rate_motor_sim, freqSim] = pwelch(omega_meas.Data, [], [], [], 1/Ts_sim, "onesided");

    figure;
    loglog(freq,psdSs_rate_motor_x); grid on; hold on
    loglog(freq,psdSs_rate_motor_y);
    loglog(freqSim,psdSs_rate_motor_sim);
    title('Single-Sided PSD');
    xlabel('Frequency [Hz]');
    ylabel('[(rad/s)^2/Hz]');

    cumSumPwSpec_x      = cumSumPwSpec_psdSs(psdSs_rate_motor_x, freq);
    cumSumPwSpec_y      = cumSumPwSpec_psdSs(psdSs_rate_motor_y, freq);
    cumSumPwSpec_sim    = cumSumPwSpec_psdSs(psdSs_rate_motor_sim, freqSim);
    figure;
    subplot(311)
    loglog(freq(1:end-1),cumSumPwSpec_x); grid on; hold on
    subplot(312)
    loglog(freq(1:end-1),cumSumPwSpec_y); grid on; hold on
    subplot(313)
    loglog(freqSim(1:end-1),cumSumPwSpec_sim); grid on; hold on




    Y = fft(data.rate_motor_x);
    P2 = abs(Y/n);
    P1_x = P2(1:n/2+1);
    P1_x(2:end-1) = 2*P1_x(2:end-1);

    Y = fft(data.rate_motor_y);
    P2 = abs(Y/n);
    P1_y = P2(1:n/2+1);
    P1_y(2:end-1) = 2*P1_y(2:end-1);
    
    Y = fft(omega_meas.Data);
    P2 = abs(Y/n);
    P1_sim = P2(1:n/2+1);
    P1_sim(2:end-1) = 2*P1_sim(2:end-1);

    f = 1/(n*Ts)*(0:(n/2));
    figure;
    subplot(311)
    stairs(f(500:end),P1_x(500:end)) 
    ylabel("|P1_x(f)|")
    subplot(312)
    stairs(f(500:end),P1_y(500:end)) 
    ylabel("|P1_y(f)|")
    subplot(313)
    stairs(f(500:end),P1_sim(500:end)) 
    title("Single-Sided Amplitude Spectrum of X(t)")
    xlabel("f (Hz)")
    ylabel("|P1_{sim}(f)|")
end

