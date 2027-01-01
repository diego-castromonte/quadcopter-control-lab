function [Summary, Trials] = compare_sensor_noise
% Experiment 9. Save Quadcopter_PIDPI_AW.slx, run main, then run
% [NoiseSummary, NoiseTrials] = compare_sensor_noise;
% Level hold, no bias or external torque. Noise levels are test settings.
% Each noisy row averages five matched trials. Clean runs once per gain.
root = evalin('base','project_root');
source = 'Quadcopter_PIDPI_AW';
file = fullfile(root,'SIMULINK',[source '.slx']);
assert(isfile(file),'Missing model: %s',file);
if bdIsLoaded(source)
    assert(strcmp(get_param(source,'Dirty'),'off'),'Save the derivative model before testing.');
end
mdl = 'QuadSensorNoiseTrial';
assert(~bdIsLoaded(mdl),'Close QuadSensorNoiseTrial before running.');
folder = tempname;
mkdir(folder);
guard = onCleanup(@() finishTrial(mdl,folder)); %#ok<NASGU>
addpath(folder);
tmp = fullfile(folder,[mdl '.slx']);
copyfile(file,tmp);
load_system(tmp);
attachNoise(mdl,'Attitude Kinematics','Attitude Controller',2,'Angle');
attachNoise(mdl,'Rotational Dynamics','Rate Control',1,'Gyro');

gains = [0 0.1 0.25];
seeds = 27:31;
labels = ["Clean","Gyro","Angle","Both"];
gyroSD = 0.5;   % deg/s
angleSD = 0.1;  % deg, illustrative independent angle measurement noise
ts = (0:0.01:5)';
t = (0:0.001:5)';
ix = 6:10:4996; % halfway through each 10 ms hold
Trials = table();
job = Simulink.SimulationInput(mdl);
job = job.setModelParameter('StopTime','5','MaxStep','0.001',...
    'SignalLogging','on','SignalLoggingName','logsout');
for a = ["roll","pitch","yaw"]
    job = job.setVariable(char(a+"_des"),0);
    job = job.setVariable(char("dist_"+a),0);
end
job = job.setVariable('Ki_roll_angle',4);
job = job.setVariable('Kaw_roll_angle',4);
job = job.setVariable('Tf_roll_angle',0.02);
for seed = seeds
    stream = RandStream('mt19937ar','Seed',seed);
    g = deg2rad(gyroSD*randn(stream,size(ts)));
    b = deg2rad(angleSD*randn(stream,size(ts)));
    for j = 1:4
        if j == 1 && seed ~= seeds(1), continue; end
        gyro = g * (j==2 || j==4);
        angle = b * (j==3 || j==4);
        job = job.setVariable('trialGyro',[ts gyro]);
        job = job.setVariable('trialAngle',[ts angle]);
        fprintf('Seed %d | %s | testing all three gains\n',seed,labels(j));
        for kd = gains
            job = job.setVariable('Kd_roll_angle',kd);
            out = sim(job);
            L = out.logsout;
            phi = trace(L,'trueAngle',t);
            p = trace(L,'trueGyro',t);
            y = trace(L,'measuredAngle',t);
            w = trace(L,'measuredGyro',t);
            assert(max(abs(y(ix)-phi(ix)-angle(1:end-1))) < 1e-5,...
                'Angle injection check failed.');
            assert(max(abs(w(ix)-p(ix)-gyro(1:end-1))) < 1e-5,...
                'Gyro injection check failed.');
            U = zeros(numel(t),4);
            for m = 1:4
                U(:,m) = trace(L,sprintf('F%d_cmd',m),t);
            end
            % Requested motor thrust variation about each motor's own mean.
            jitter = sqrt(mean((U-mean(U,1)).^2,'all'));
            row = table(labels(j),kd,seed,rad2deg(sqrt(mean(phi.^2))),...
                rad2deg(max(abs(phi))),rad2deg(sqrt(mean(p.^2))),jitter,...
                'VariableNames',{'Test','Kd','Seed','RollRMS_deg',...
                'PeakRoll_deg','RateRMS_deg_s','CmdRipple_N'});
            Trials = [Trials;row]; %#ok<AGROW>
        end
    end
end
Summary = groupsummary(Trials,{'Test','Kd'},'mean',...
    {'RollRMS_deg','PeakRoll_deg','RateRMS_deg_s','CmdRipple_N'});
Summary.Properties.VariableNames = {'Test','Kd','Runs','RollRMS_deg',...
    'AvgPeak_deg','RateRMS_deg_s','CmdRipple_N'};
disp(Summary)
end

function attachNoise(mdl,src,dst,port,tag)
% Replace only the measurement branch. Preserve the plant's own feedback.
ph = get_param([mdl '/' dst],'PortHandles');
sh = get_param([mdl '/' src],'PortHandles');
line = get_param(ph.Inport(port),'Line');
assert(get_param(line,'SrcPortHandle')==sh.Outport(1),...
    'Unexpected wiring at %s input %d.',dst,port);
from = [src '/1'];
to = sprintf('%s/%d',dst,port);
noise = [tag 'Noise'];
sumBlock = [tag 'Measurement'];
delete_line(mdl,from,to);
add_block('simulink/Sources/From Workspace',[mdl '/' noise],...
    'VariableName',['trial' tag],'Interpolate','off','SampleTime','0.01',...
    'OutputAfterFinalValue','Holding final value');
add_block('simulink/Math Operations/Sum',[mdl '/' sumBlock],'Inputs','++');
add_line(mdl,from,[sumBlock '/1'],'autorouting','on');
add_line(mdl,[noise '/1'],[sumBlock '/2'],'autorouting','on');
add_line(mdl,[sumBlock '/1'],to,'autorouting','on');
mh = get_param([mdl '/' sumBlock],'PortHandles');
set_param(sh.Outport(1),'DataLogging','on','DataLoggingNameMode','Custom',...
    'DataLoggingName',['true' tag]);
set_param(mh.Outport(1),'DataLogging','on','DataLoggingNameMode','Custom',...
    'DataLoggingName',['measured' tag]);
end

function v = trace(L,key,t)
s = L.getElement(key).Values;
[time,i] = unique(s.Time(:),'last');
values = s.Data(:);
v = interp1(time,values(i),t,'linear');
assert(all(isfinite(v)),'Incomplete signal: %s',key);
end

function finishTrial(mdl,folder)
if bdIsLoaded(mdl), close_system(mdl,0); end
rmpath(folder);
rmdir(folder,'s');
end
