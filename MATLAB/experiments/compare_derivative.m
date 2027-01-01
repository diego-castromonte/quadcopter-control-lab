%% Experiment 8 - Derivative Gain Sweep
main

mdl = 'Quadcopter_PIDPI_AW';
load_system(mdl);

Kd_values = [0 0.05 0.1 0.25 0.5 1 2];

Ki_roll_angle = 4;
Kaw_roll_angle = 4;
Tf_roll_angle = 0.02;

ref = 0.5;

data = load(fullfile(project_root,'RESULTS', ...
    'Optimized_Controllers.mat'),'R');

tau = data.R.settings.tau(1);
td = data.R.settings.dist_time;

Results = table();

for k = 1:numel(Kd_values)

    Kd = Kd_values(k);

    fprintf('Testing Kd = %.3f\n',Kd);

    for j = 1:2

        job = Simulink.SimulationInput(mdl);

        job = job.setModelParameter(...
            'StopTime','8',...
            'MaxStep','0.001',...
            'SignalLogging','on');

        job = job.setVariable('Kd_roll_angle',Kd);
        job = job.setVariable('Tf_roll_angle',Tf_roll_angle);
        job = job.setVariable('Ki_roll_angle',Ki_roll_angle);
        job = job.setVariable('Kaw_roll_angle',Kaw_roll_angle);

        job = job.setVariable('roll_des',ref);
        job = job.setVariable('pitch_des',0);
        job = job.setVariable('yaw_des',0);

        job = job.setVariable('dist_roll',tau*(j==2));
        job = job.setVariable('dist_pitch',0);
        job = job.setVariable('dist_yaw',0);

        out = sim(job);
        L = out.logsout;

        ang = L.getElement('roll').Values;
        rate = L.getElement('p').Values;

        t = ang.Time(:);
        y = ang.Data(:);
        v = rate.Data(:);

        if j == 1

            S = stepinfo(y,t,ref,0,...
                'SettlingTimeThreshold',0.02);

            Rise = S.RiseTime;
            Settling = S.SettlingTime;
            OS = S.Overshoot;

            IAE = trapz(t,abs(ref-y));
            PeakRate = max(abs(v));

            [tc,idx] = unique(t,'last');
            yc = y(idx);

        else

            clean = interp1(tc,yc,t,'linear');

            post = t >= td;

            tp = t(post);
            error = abs(ref-y(post));

            DistPeak = rad2deg(max(...
                abs(y(post)-clean(post))));

            DistIAE = trapz(tp,error);

            tolerance = 0.02*abs(ref);

            lastOutside = find(...
                error > tolerance,1,'last');

            if isempty(lastOutside)

                Recovery = 0;

            elseif lastOutside == numel(tp)

                Recovery = NaN;

            else

                Recovery = tp(lastOutside+1)-td;

            end

        end
    end

    row = table(Kd,Rise,Settling,OS,IAE,...
        PeakRate,DistPeak,Recovery,DistIAE,...
        'VariableNames',{'Kd','Rise_s',...
        'Settling_s','OS_pct','IAE',...
        'PeakRate','DistPeak_deg',...
        'Recovery_s','DistIAE'});

    Results = [Results;row];

end

fprintf('\n===== DERIVATIVE GAIN SWEEP =====\n');
disp(Results)