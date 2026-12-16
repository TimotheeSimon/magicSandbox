function vals = dcMotorIdentification_Objective(v,Simulator,Exp) 
    r           = sdo.requirements.SignalTracking;
    r.Type      = '==';
    r.Method    = 'Residuals';
    r.Normalize = 'off';

    Exp         = setEstimatedValues(Exp,v);

    Simulator   = createSimulator(Exp,Simulator);
    Simulator   = sim(Simulator);

    SimLog  	= find(Simulator.LoggedData,get_param(Simulator.ModelName,'SignalLoggingName'));
    rate      	= find(SimLog,'rate');

    rateError   = evalRequirement(r,rate.Values,Exp.OutputData(1).Values);

    vals.F      = [rateError(:)];
end