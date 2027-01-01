function R = derivative_ablation
budget = 0;
% Run main first. Zero budget checks the two local finalists in Simulink.
% A budget >= 10 additionally runs MATLAB bayesopt on three training cases.
% No base-workspace gains or original models are changed.
if nargin==0, budget=0; end
assert(isscalar(budget) && (budget==0 || (budget>=10 && fix(budget)==budget)));
root=evalin('base','project_root');
source='Quadcopter_PIDPI_AW';
file=fullfile(root,'SIMULINK',[source '.slx']);
assert(isfile(file),'Missing %s',file);
if bdIsLoaded(source)
    assert(strcmp(get_param(source,'Dirty'),'off'),'Save the model first.');
end
mdl='BalancedRollTrial';
assert(~bdIsLoaded(mdl),'Close BalancedRollTrial before running.');
folder=tempname; mkdir(folder);
guard=onCleanup(@() finishTrial(mdl,folder)); %#ok<NASGU>
addpath(folder);
tmp=fullfile(folder,[mdl '.slx']);
copyfile(file,tmp); load_system(tmp);
attachNoise(mdl,'Attitude Kinematics','Attitude Controller',2,'Angle');
attachNoise(mdl,'Rotational Dynamics','Rate Control',1,'Gyro');
keys={'Kp_roll_angle','Ki_roll_angle','Kd_roll_angle','Kaw_roll_angle',...
    'Tf_roll_angle','Kp_roll_rate','Ki_roll_rate','Kaw_roll'};
data = load(fullfile(root,'RESULTS',...
    'Optimized_Roll_Gains.mat'));

base = data.OptimizedGains{'Candidate',keys};

candidate = base;
candidate(3) = 0;
% target rad, stress cap N, disturbance N m, first seed, count
cases=[.50 5.85 -.010 27 2; -.35 5.82 .013 71 2; .22 5.85 .010 33 2;...
      -.42 5.84 -.012 101 5; .29 6 .008 111 5];
job=Simulink.SimulationInput(mdl);
job=job.setModelParameter('StopTime','8','MaxStep','0.001',...
    'SignalLogging','on','SignalLoggingName','logsout');
for key={'pitch_des','yaw_des','dist_pitch','dist_yaw'}
    job=job.setVariable(key{1},0);
end
job=job.setVariable('dist_time',2);
outDir=fullfile(root,'RESULTS',['balanced_' datestr(now,'yyyymmdd_HHMMSS_FFF')]);
mkdir(outDir);
fprintf('Results: %s\n',outDir);
R=struct;
if budget>0
    state=rng; restore=onCleanup(@() rng(state)); %#ok<NASGU>
    rng(57,'twister');
    lo=[2.8 2 0 1.5 .01 .16 .18 .9];
    hi=[5 6 .35 6 .06 .32 .45 3];
    for j=1:8
        vars(j)=optimizableVariable(keys{j},[lo(j) hi(j)]); %#ok<AGROW>
    end
    initial=array2table([base;candidate],'VariableNames',keys);
    f=@(x) training(x{1,keys},job,keys,cases);
    search=bayesopt(f,vars,'InitialX',initial,'MaxObjectiveEvaluations',budget,...
        'IsObjectiveDeterministic',true,'UseParallel',false,'PlotFcn',[],...
        'AcquisitionFunctionName','expected-improvement-plus','Verbose',1);
    R.search=[search.XTrace table(search.ObjectiveTrace,'VariableNames',{'Score'})];
    writetable(R.search,fullfile(outDir,'training.csv'));
    candidate=search.XAtMinObjective{1,keys};
end
R.gains=array2table([base;candidate],'VariableNames',keys,'RowNames',{'Baseline','Candidate'});
R.metrics=table();
for j=4:5
    for k=1:2
        tag=string(R.gains.Properties.RowNames{k});
        fprintf('%s | target %.2f rad | 9 runs\n',tag,cases(j,1));
        [score,v]=evaluate(R.gains{k,:},job,keys,cases(j,:));
        row=array2table([cases(j,1) score v],'VariableNames',{'Target_rad','Score',...
            'Rise_s','Settling_s','OS_pct','IAE','DistPeak_deg','DistGap_rad_s',...
            'BiasTail_deg','NoiseRMS_deg','Ripple_N','Effort_N','StressIAE','SatMotor_s','PeakRate'});
        row.Controller=tag;
        R.metrics=[R.metrics;row]; %#ok<AGROW>
    end
end
M=R.metrics;
R.improvement_pct=100*(1-M.Score(2:2:end)./M.Score(1:2:end));
disp(M(:,{'Controller','Target_rad','Score','Settling_s','OS_pct','NoiseRMS_deg','Ripple_N'}))
disp(R.improvement_pct)
writetable(M,fullfile(outDir,'validation.csv'));
writetable(R.gains,fullfile(outDir,'gains.csv'),'WriteRowNames',true);
save(fullfile(outDir,'balanced.mat'),'R','cases');
end

function cost=training(g,job,keys,cases)
scores=zeros(3,1);
for i=1:3
    scores(i)=evaluate(g,job,keys,cases(i,:));
end
cost=mean(scores);
end

function [score,v]=evaluate(g,job,keys,c)
for j=1:8, job=job.setVariable(keys{j},g(j)); end
ref = c(1);

t = (0:8000)' * 0.001;
ts = (0:800)' * 0.01;

% Prevent floating-point boundary mismatches
ts(2:end) = ts(2:end) - 1e-9;Z=zeros(size(ts));
[a,p,u]=trial(job,t,ts,ref,11.497,0,Z,Z);
d=trial(job,t,ts,ref,11.497,c(3),Z,Z);
b=trial(job,t,ts,0,11.497,0,Z,deg2rad(Z+1));
[h,~,~,sat]=trial(job,t,ts,ref,c(2),c(3),Z,Z);
noise=zeros(c(5),1); ripple=noise;
for i=1:c(5)
    stream=RandStream('mt19937ar','Seed',c(4)+i-1);
    na=deg2rad(.1*randn(stream,size(ts)));
    ng=deg2rad(.5*randn(stream,size(ts)));
    [y,~,cmd]=trial(job,t,ts,0,11.497,0,na,ng);
    noise(i)=rad2deg(sqrt(mean(y.^2)));
    ripple(i)=sqrt(mean((cmd-mean(cmd,1)).^2,'all'));
end
x=a/ref; i10=find(x>=.1,1); i90=find(x>=.9,1);
if isempty(i90), rise=8; else, rise=t(i90)-t(i10); end
last=find(abs(x-1)>.02,1,'last');
if isempty(last), settle=0; else, settle=last*.001; end
gap=abs(d-a); post=t>=2;
v=[rise settle max(0,max(x)-1)*100 trapz(t,abs(a-ref)) ...
    rad2deg(max(gap)) trapz(t(post),gap(post)) rad2deg(max(abs(b(t>=4)))) ...
    mean(noise) mean(ripple) sqrt(mean((u-2.344*9.81/4).^2,'all')) ...
    trapz(t,abs(h-ref)) sat max(abs(p))];
z=v./[1 2 2 .33 .5 .01 .01 .025 .005 .02 .35 .2 .6];
score=.25*mean(z(1:4))+.25*mean(z(5:7))+.2*z(8)+.15*mean(z(9:10))...
    +.15*mean(z(11:12))+3*max(0,z(13)-1);
assert(isfinite(score),'Invalid score.');
end

function [a,p,u,sat]=trial(job,t,ts,ref,cap,tau,na,ng)
job=job.setVariable('trialAngle',[ts na]);
job=job.setVariable('trialGyro',[ts ng]);
job=job.setVariable('roll_des',ref);
job=job.setVariable('dist_roll',tau);
job=job.setVariable('F_max',cap);
out=sim(job); L=out.logsout;
a=trace(L,'trueAngle',t); p=trace(L,'trueGyro',t);
idx=6:10:7996;
am=trace(L,'measuredAngle',t); pm=trace(L,'measuredGyro',t);
angleCheck = max(abs(am(idx)-a(idx)-na(1:end-1)));
gyroCheck = max(abs(pm(idx)-p(idx)-ng(1:end-1)));

if angleCheck >= 1e-5 || gyroCheck >= 1e-5

    fprintf('\n===== NOISE DIAGNOSTICS =====\n');
    fprintf('Angle mismatch: %.10f rad\n',angleCheck);
    fprintf('Gyro mismatch: %.10f rad/s\n',gyroCheck);
    fprintf('Angle mismatch: %.10f deg\n',rad2deg(angleCheck));
    fprintf('Gyro mismatch: %.10f deg/s\n',rad2deg(gyroCheck));

    error('Sensor injection verification failed.');
    angleDiff = am(idx)-a(idx)-na(1:end-1);
    gyroDiff = pm(idx)-p(idx)-ng(1:end-1);
    
    bad = find(abs(angleDiff)>1e-5 | abs(gyroDiff)>1e-5);
    
    fprintf('Failed samples: %d / %d\n',numel(bad),numel(idx));
    
    if ~isempty(bad)
    
        fprintf('First failure: %.4f s\n',t(idx(bad(1))));
        fprintf('Last failure: %.4f s\n',t(idx(bad(end))));
    
        ii = bad(1:min(10,numel(bad)));
    
        disp(table(t(idx(ii)), ...
            rad2deg(na(ii)), ...
            rad2deg(am(idx(ii))-a(idx(ii))), ...
            rad2deg(ng(ii)), ...
            rad2deg(pm(idx(ii))-p(idx(ii))), ...
            'VariableNames',{'Time','ExpectedAngle',...
            'ActualAngle','ExpectedGyro','ActualGyro'}));
    
    end

end
dist=trace(L,'dist_roll',t);
assert(abs(dist(1001))<1e-7 && abs(dist(3001)-tau)<1e-7,'Check torque step.');
u=zeros(numel(t),4);
for m=1:4
    u(:,m)=trace(L,sprintf('F%d_cmd',m),t);
    limited=trace(L,sprintf('F%d_sat',m),t);
    assert(max(limited)<=cap+1e-6 && min(limited)>=-1e-6,'Check motor limits.');
end
sat=trapz(t,sum(u>cap+1e-8 | u< -1e-8,2));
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
