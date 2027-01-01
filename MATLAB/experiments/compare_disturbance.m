%% Experiment 6 - Disturbance Rejection
main

models = ["Quadcopter_PID", ...
          "Quadcopter_PIPI", ...
          "Quadcopter_PIPI_AW", ...
          "Quadcopter_EnhancedSF"];

names = ["PID","PIPI","PIPI_AW","SF"];

axisNames = ["roll","pitch","yaw"];
rates = ["p","q","r"];

ref = [0.5 0.3 0.2];

data = load(fullfile(project_root,'RESULTS', ...
    'Optimized_Controllers.mat'),'R');

tau = data.R.settings.tau;
td = data.R.settings.dist_time;

Disturbance = table();

for k = 1:numel(models)

    mdl = char(models(k));
    load_system(mdl);

    fprintf('Running %s\n',names(k));

    for j = 1:2

        job = Simulink.SimulationInput(mdl);

        job = job.setModelParameter(...
            'StopTime','8',...
            'MaxStep','0.001',...
            'SignalLogging','on');

        for a = 1:3

            job = job.setVariable(...
                char(axisNames(a)+"_des"),ref(a));

            job = job.setVariable(...
                char("dist_"+axisNames(a)),...
                tau(a)*(j==2));

        end

        out = sim(job);

        if j == 1
            Clean = out.logsout;
        else
            Disturbed = out.logsout;
        end
    end

    for a = 1:3

        ang = Disturbed.getElement(...
            char(axisNames(a))).Values;

        baseline = Clean.getElement(...
            char(axisNames(a))).Values;

        rate = Disturbed.getElement(...
            char(rates(a))).Values;

        t = ang.Time(:);
        y = ang.Data(:);

        [tc,idx] = unique(baseline.Time(:),'last');
        yc = baseline.Data(:);

        yClean = interp1(tc,yc(idx),t,'linear');

        post = t >= td;

        tp = t(post);
        error = abs(ref(a)-y(post));

        deviation = abs(y(post)-yClean(post));

        PeakError = max(error);
        DisturbanceEffect = max(deviation);

        IAE = trapz(tp,error);

        FinalError = error(end);

        PeakRate = max(abs(...
            rate.Data(rate.Time >= td)));

        tolerance = 0.02*abs(ref(a));

        lastOutside = find(error > tolerance,1,'last');

        if isempty(lastOutside)
            Recovery = 0;
        elseif lastOutside == numel(tp)
            Recovery = NaN;
        else
            Recovery = tp(lastOutside+1)-td;
        end

        row = table(names(k),axisNames(a),...
            rad2deg(PeakError),...
            rad2deg(DisturbanceEffect),...
            Recovery,IAE,PeakRate,...
            rad2deg(FinalError),...
            'VariableNames',{'Controller','Axis',...
            'PeakError_deg','DistEffect_deg',...
            'Recovery_s','IAE_rad_s',...
            'PeakRate_rad_s','FinalError_deg'});

        Disturbance = [Disturbance;row];

    end
end

fprintf('\n===== DISTURBANCE REJECTION =====\n');
disp(Disturbance)

fprintf('\n===== ROLL COMPARISON =====\n');
disp(Disturbance(Disturbance.Axis=="roll",:))