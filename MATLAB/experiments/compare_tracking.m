main

Kaw_roll_angle = 4;

models = ["Quadcopter_PID", ...
          "Quadcopter_PIPI", ...
          "Quadcopter_PIPI_AW", ...
          "Quadcopter_EnhancedSF"];

names = ["PID","PIPI","PIPI_AW","SF"];

axisNames = ["roll","pitch","yaw"];
rates = ["p","q","r"];
ref = [0.5 0.3 0.2];

Tracking = table();

for k = 1:numel(models)

    mdl = char(models(k));
    load_system(mdl);

    job = Simulink.SimulationInput(mdl);

    job = job.setModelParameter(...
        'StopTime','8',...
        'MaxStep','0.001',...
        'SignalLogging','on');

    for a = 1:3
        job = job.setVariable(char(axisNames(a)+"_des"),ref(a));
        job = job.setVariable(char("dist_"+axisNames(a)),0);
    end

    out = sim(job);
    L = out.logsout;

    for a = 1:3

        ang = L.getElement(char(axisNames(a))).Values;
        rate = L.getElement(char(rates(a))).Values;

        t = ang.Time(:);
        y = ang.Data(:);
        v = rate.Data(:);

        S = stepinfo(y,t,ref(a),0,...
            'SettlingTimeThreshold',0.02);

        IAE = trapz(t,abs(ref(a)-y));
        PeakRate = max(abs(v));
        FinalError = abs(ref(a)-y(end));

        row = table(names(k),axisNames(a),...
            S.RiseTime,S.SettlingTime,S.Overshoot,...
            IAE,PeakRate,FinalError,...
            'VariableNames',{'Controller','Axis',...
            'Rise_s','Settling_s','OS_pct',...
            'IAE','PeakRate','FinalError_rad'});

        Tracking = [Tracking;row];

    end
end

disp(Tracking)