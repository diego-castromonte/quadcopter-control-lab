function R = tune_roll19(B)
% Run main, then R19 = tune_roll19(R18); or omit the argument to load
% the latest saved Experiment 18. Neither the model nor gain file is edited.
root=evalin('base','project_root');
if nargin==0
    files=dir(fullfile(root,'RESULTS','roll18_*','experiment18.mat'));
    assert(~isempty(files),'Run Experiment 18 first.');
    [~,k]=max([files.datenum]);
    tmp=load(fullfile(files(k).folder,files(k).name),'R'); B=tmp.R;
end
assert(B.seed==18 && height(B.random)==500 && height(B.corners)==12 && ...
    B.extraLimit_deg==2 && B.timeLimit_s==3,'Expected Experiment 18 settings.');
b=evalin('base','b_roll'); lim=evalin('base','p_max');
assert(abs(b-.015)<1e-8 && abs(lim-.5)<1e-8,'Check b_roll and p_max.');
t=(0:8000)'*.001;
g0=B.gains; g0.Kd_roll_angle=0; g0.Kd_roll_rate=0;
fixed=[B.nominal{:,1:3}; B.corners{:,1:3}];
train=[fixed; B.random{:,1:3}];
% First row is the original controller. Keep integrators and AW fixed.
[a,r]=ndgrid([1 .95 .90 .85 .80],[1 1.10 .90]);
S=table((1:numel(a))',a(:),r(:),'VariableNames',{'ID','AngleScale','RateScale'});
S.KpAngle=g0.Kp_roll_angle*S.AngleScale;
S.KpRate=g0.Kp_roll_rate*S.RateScale;
for k=1:height(S)
    fprintf('Gain pair %d/%d\n',k,height(S));
    g=g0; g.Kp_roll_angle=S.KpAngle(k); g.Kp_roll_rate=S.KpRate(k);
    T=score19(train,t,g,b,lim);
    if k==1
        assert(isequal(T.Pass(16:end),B.random.Pass) && isequal(T.Pass(4:15),B.corners.Pass) ...
            && max(abs(T.Extra_deg(16:end)-B.random.Extra_deg))<1e-6 && ...
            isequal(T.Settling_s(16:end),B.random.Settling_s),'Baseline replay differs from Experiment 18.');
    end
    M=summary19(T);
    if k==1, metrics=M; else, metrics=[metrics;M]; end %#ok<AGROW>
end
S=[S metrics];
% Require nominal passes, no drop in corner pass count, and <=10% increase
% in median random 10-90% rise time. Use count first, then corners and speed.
S.Eligible=S.Nominal==3 & S.Corners>=S.Corners(1) & ...
    S.MedianRise_s<=1.10*S.MedianRise_s(1)+1e-10 & S.Passed>S.Passed(1);
ranked=sortrows(S(S.Eligible,:),{'Passed','Corners','MedianRise_s','MaxExtra_deg'},...
    {'descend','descend','ascend','ascend'});
if isempty(ranked)
    id=1; fprintf('No qualifying improvement. Retaining baseline.\n');
else
    id=ranked.ID(1);
end
g=g0; g.Kp_roll_angle=S.KpAngle(id); g.Kp_roll_rate=S.KpRate(id);
R.sweep=S; R.selectedID=id; R.baseline=g0; R.candidate=g;
R.training=score19(train,t,g,b,lim);
R.recovered=sum(~B.random.Pass & R.training.Pass(16:end));
R.lost=sum(B.random.Pass & ~R.training.Pass(16:end));
% Lock choice before generating holdout. Never re-rank on validation.
R.seed=19; stream=RandStream('mt19937ar','Seed',R.seed);
fresh=[.016 .025 1]+rand(stream,500,3).*[.008 .075 14];
cases=[fixed;fresh];
V=score19(cases,t,g0,b,lim);
[T,Y]=score19(cases,t,g,b,lim);
R.validation=[summary19(V);summary19(T)];
R.validation.Properties.RowNames={'Baseline','Selected'};
R.validation.Above92=R.validation.Pass_pct>92;
R.paired=T(16:end,:); R.paired.BasePass=V.Pass(16:end);
R.paired.BaseExtra_deg=V.Extra_deg(16:end);
R.paired.BaseSettling_s=V.Settling_s(16:end);
R.paired.BaseRise_s=V.Rise_s(16:end);
R.fixed=T(1:15,:); R.fixed.BasePass=V.Pass(1:15);
disp(S(unique([1 id]),:)); disp('Fresh draws, seed 19'); disp(R.validation)
fprintf('Training recovered %d, lost %d. Fresh recovered %d, lost %d.\n',...
    R.recovered,R.lost,sum(~R.paired.BasePass & R.paired.Pass),sum(R.paired.BasePass & ~R.paired.Pass));
D=R.paired; target=T.Target_deg;
[~,ix]=max(D.Extra_deg); [~,io]=max(D.OS_pct); [~,it]=max(D.Settling_s);
mdl='Quadcopter_PIDPI_AW';
file=fullfile(root,'SIMULINK',[mdl '.slx']);
load_system(file);
assert(strcmpi(get_param(mdl,'FileName'),file),'Check which project is open.');
assert(strcmp(get_param(mdl,'Dirty'),'off'),'Save your Simulink edits first.');
job=Simulink.SimulationInput(mdl);
job=job.setModelParameter('StopTime','8','MaxStep','0.001','SignalLogging','on','SignalLoggingName','logsout');
for f=g.Properties.VariableNames
    job=job.setVariable(f{1},g.(f{1}));
end
for f={'pitch_des','yaw_des','dist_roll','dist_pitch','dist_yaw','Kd_roll_rate'}
    job=job.setVariable(f{1},0);
end
job=job.setVariable('p_max',lim);
check=unique([1:15 15+ix 15+io 15+it],'stable');
gap=zeros(numel(check),1); clip=gap;
for k=1:numel(check)
    i=check(k); ref=deg2rad(target(i));
    fprintf('Simulink %02d/%02d | Jx %.5f | tau %.5f | %.3f deg\n',k,numel(check),cases(i,:));
    job=job.setVariable('Jx',cases(i,1));
    job=job.setVariable('tau_m',cases(i,2));
    job=job.setVariable('roll_des',ref);
    out=sim(job); L=out.logsout;
    command=L.getElement('roll_des').Values;
    assert(~isempty(command.Data) && all(abs(command.Data(:)-ref)<1e-8),'Check roll_des.');
    gap(k)=max(abs(rad2deg(read19(L,'roll',t))-Y(:,i)));
    for motor=1:4
        u=read19(L,sprintf('F%d_cmd',motor),t);
        v=read19(L,sprintf('F%d_sat',motor),t);
        clip(k)=max(clip(k),max(abs(u-v)));
    end
    assert(gap(k)<.005 && clip(k)<1e-7,...
        'Check case %d. Trace gap %.6g deg, motor clipping %.6g N. Verify Jx, tau_m, limits and gains.',i,gap(k),clip(k));
end
checks=T(check,1:3); checks.Gap_deg=gap; checks.MotorClip_N=clip;

R.checks=checks;
folder=fullfile(root,'RESULTS',['roll19_' char(datetime('now','Format','yyyyMMdd_HHmmss_SSS'))]);
mkdir(folder); R.folder=folder;
save(fullfile(folder,'experiment19.mat'),'R');
writetable(S,fullfile(folder,'sweep.csv'));
writetable(R.paired,fullfile(folder,'validation.csv'));
writetable(R.fixed,fullfile(folder,'fixed.csv'));
writetable(R.validation,fullfile(folder,'summary.csv'),'WriteRowNames',true);
fprintf('Max Simulink gap %.6g deg. Saved to %s\n',max(gap),folder);
end

function M=summary19(T)
D=T(16:end,:);
M=table(sum(D.Pass),100*mean(D.Pass),sum(T.Pass(4:15)),sum(T.Pass(1:3)),...
    median(D.Rise_s),median(D.Settling_s),max(D.Extra_deg),sum(D.Extra_deg>2),sum(D.Settling_s>3),...
    'VariableNames',{'Passed','Pass_pct','Corners','Nominal','MedianRise_s','MedianSettle_s','MaxExtra_deg','ExtraMiss','TimeMiss'});
end

function [T,Y]=score19(cases,t,g,b,lim)
extraLimit=2; timeLimit=3;
Y=rollBatch(cases,t,g,b,lim);
target=cases(:,3);
peak=max(Y,[],1)';
extra=max(peak-target,0);
settle=inf(size(target));
for i=1:numel(target)
    last=find(abs(Y(:,i)-target(i))>.02*target(i),1,'last');
    if isempty(last)
        settle(i)=0;
    elseif last<numel(t)
        settle(i)=t(last+1);
    end
end
os=100*extra./target;
pass=extra<=extraLimit & settle<=timeLimit;
T=table(cases(:,1),cases(:,2),target,peak,extra,os,settle,Y(end,:)',pass,...
 'VariableNames',{'Jx','Tau_s','Target_deg','Peak_deg','Extra_deg','OS_pct','Settling_s','Final_deg','Pass'});

T.Rise_s=inf(height(T),1);
for i=1:height(T)
    lo=find(Y(:,i)>=.1*target(i),1);
    hi=find(Y(:,i)>=.9*target(i),1);
    if ~isempty(hi), T.Rise_s(i)=t(hi)-t(lo); end
end
end

function Y=rollBatch(cases,t,g,b,lim)
J=cases(:,1)'; tau=cases(:,2)'; ref=deg2rad(cases(:,3)');
dt=t(2)-t(1); Y=zeros(numel(t),numel(ref)); x=zeros(5,numel(ref));
P=g.Kp_roll_angle; I=g.Ki_roll_angle; W=g.Kaw_roll_angle;
K=g.Kp_roll_rate; H=g.Ki_roll_rate;
% Nominal symmetric X mixer from the lab. Abort if the unsaturated motor
% approximation is invalid. Rate limiting and outer anti-windup are active.
hover=2.344*9.81/4; torqueLimit=4*(.25/sqrt(2))*min(hover,11.497-hover);
for n=2:numel(t)
    k1=rhs(x); k2=rhs(x+dt/2*k1); k3=rhs(x+dt/2*k2); k4=rhs(x+dt*k3);
    x=x+(dt/6)*(k1+2*k2+2*k3+k4);
    Y(n,:)=rad2deg(x(1,:));
end
assert(all(isfinite(Y(:))),'Nonfinite trajectory. Do not score this batch.');
    function d=rhs(z)
        e=ref-z(1,:); raw=P*e+z(5,:);
        req=min(lim,max(-lim,raw)); rateError=req-z(2,:);
        torque=K*rateError+z(4,:);
        if any(abs(torque)>torqueLimit)
            error('Motor clipping predicted. Use the full motor model for this batch.');
        end
        d=[z(2,:); (z(3,:)-b*z(2,:))./J; (torque-z(3,:))./tau; ...
            H*rateError; I*e+W*(req-raw)];
    end
end

function v=read19(L,name,t)
s=L.getElement(name).Values;
[time,idx]=unique(s.Time(:),'last'); data=s.Data(:);
assert(numel(data)==numel(s.Time) && time(1)<=1e-8 && time(end)>=t(end)-1e-8,...
    'Check scalar log for %s.',name);
v=interp1(time,data(idx),min(max(t,time(1)),time(end)),'linear');
assert(all(isfinite(v)),'Incomplete data for %s.',name);
end
