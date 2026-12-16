
mdlName = 'dynamicsValidationSimulator';
db = @database_invertedPendulum;

[simu, dke, fsw] = defaultInit(db);

dke.initState.w_body = [0 0 0]'; % [rad/s] initial body rates
dke.initState.w_rw = [0 0]'; % [rad/s] initial RWs rates

trq_rwA = [simu.tVec>3]*0.001;
trq_rwB = -[simu.tVec>6]*0.001;
% trq_rwA = simu.tVec*0;
% trq_rwB = simu.tVec*0;
sigIn.trq_rw = timeseries([trq_rwA; trq_rwB], simu.tVec,'Name', 'trq_rw');

trq_ext = [(simu.tVec<1) * 0.001; and(simu.tVec>1, simu.tVec<2) * 0.001; -and(simu.tVec>2, simu.tVec<3)*0.0001];
sigIn.trq_ext = timeseries(trq_ext, simu.tVec,'Name', 'trq_ext');

dke = preprocDke(dke);

simIn = Simulink.SimulationInput(mdlName);

simIn.setVariable('simu', simu);
simIn.setVariable('dke', dke);
simIn.setVariable('fsw', fsw);

simOut = sim(simIn);

w_rw = simOut.logsout.get('w_rw').Values;
w_b = simOut.logsout.get('w_b').Values;
wd_b = simOut.logsout.get('wd_b').Values;

figure;
subplot(311);
plot(w_rw.Time, squeeze(w_rw.Data));
ylabel('RW rates [rad/s]')
legend('RWA','RWB')
subplot(312);
plot(w_rw.Time, squeeze(sigIn.trq_rw.Data));
ylabel('RW torques [Nm]')
subplot(313);
plot(w_rw.Time, squeeze(w_b.Data));
ylabel('Body rates [rad/s]')
legend('wx','wy', 'wz')
xlabel('time[s]')