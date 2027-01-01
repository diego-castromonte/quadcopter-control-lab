function R = monte_carlo_roll
% Experiment 18. From the project root run main, then R18 = monte_carlo_roll;
% Roll only, from rest, D off. Fixed gains. No noise or external torque.
% Independent uniform inputs are a test design, not measured probabilities.
root=evalin('base','project_root');
s=load(fullfile(root,'RESULTS','Optimized_Roll_Gains.mat'),'OptimizedGains');
g=s.OptimizedGains('Candidate',:);
g.Kd_roll_angle=0;
b=evalin('base','b_roll'); lim=evalin('base','p_max');
assert(abs(b-.015)<1e-8 && abs(lim-.5)<1e-8,'Check b_roll and p_max against Experiment 17.');
% Provisional lab screens. Edit here if the project requirements change.
extraLimit=2; % degrees beyond target
timeLimit=3; % seconds to enter and stay in a +/-2 percent band
N=500; seed=18; dt=.001; t=(0:8000)'*dt;
stream=RandStream('mt19937ar','Seed',seed);
draws=[.016 .025 1]+rand(stream,N,3).*[.008 .075 14];
[j,m,a]=ndgrid([.016 .024],[.025 .100],[1 6 15]);
corners=[j(:) m(:) a(:)];
nominal=[.020 .050 1;.020 .050 6;.020 .050 15];
cases=[nominal;corners;draws];
% Each column is a separate run. Simultaneous RK4 integration, 1 ms steps.
fprintf('Simulating %d random, 12 corner and 3 nominal cases.\n',N);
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
R.nominal=T(1:3,:); R.corners=T(4:15,:); D=T(16:end,:); R.random=D;
R.gains=g; R.seed=seed; R.extraLimit_deg=extraLimit; R.timeLimit_s=timeLimit;
[~,ix]=max(D.Extra_deg); [~,io]=max(D.OS_pct); [~,it]=max(D.Settling_s);
R.worst=D([ix io it],:);
R.worst.Metric=["Extra angle";"Overshoot percent";"Settling time"];
% Cross-check full trajectories for all fixed tests and unique worst draws.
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
    gap(k)=max(abs(rad2deg(read18(L,'roll',t))-Y(:,i)));
    for motor=1:4
        u=read18(L,sprintf('F%d_cmd',motor),t);
        v=read18(L,sprintf('F%d_sat',motor),t);
        clip(k)=max(clip(k),max(abs(u-v)));
    end
    assert(gap(k)<.005 && clip(k)<1e-7,...
        'Check case %d. Trace gap %.6g deg, motor clipping %.6g N. Verify Jx, tau_m, limits and gains.',i,gap(k),clip(k));
end
R.checks=T(check,1:3); R.checks.Gap_deg=gap; R.checks.MotorClip_N=clip;
R.summary=table(N,sum(D.Pass),100*mean(D.Pass),sum(D.Extra_deg>extraLimit),...
 sum(D.Settling_s>timeLimit),sum(~isfinite(D.Settling_s)),sum(R.corners.Pass),max(gap),...
 'VariableNames',{'Draws','Passed','Pass_pct','ExtraMiss','TimeMiss','Unsettled','CornersPassedOf12','MaxCheckGap_deg'});
% Mean absolute matched differences across the four corners at each target.
% These span the selected ranges and are not global importance rankings.
v=zeros(3,4);
for k=1:3
    c=R.corners(4*k-3:4*k,:);
    X=[c.Extra_deg c.Settling_s];
    v(k,:)=[mean(abs(X([2 4],:)-X([1 3],:)),1) mean(abs(X([3 4],:)-X([1 2],:)),1)];
end
R.effects=table([1;6;15],v(:,1),v(:,2),v(:,3),v(:,4),...
 'VariableNames',{'Target_deg','JxExtra_deg','JxTime_s','TauExtra_deg','TauTime_s'});
folder=fullfile(root,'RESULTS',['roll18_' char(datetime('now','Format','yyyyMMdd_HHmmss_SSS'))]);
mkdir(folder); R.folder=folder;
save(fullfile(folder,'experiment18.mat'),'R');
writetable(D,fullfile(folder,'random.csv'));
writetable(R.corners,fullfile(folder,'corners.csv'));
fprintf('\nRandom draws only. Provisional limits %.1f deg extra and %.1f s settling.\n',extraLimit,timeLimit);
disp(R.summary); disp('Worst sampled cases'); disp(R.worst)
disp('Mean absolute change across matched corner cases'); disp(R.effects)
disp('Corner cases outside the provisional limits'); disp(R.corners(~R.corners.Pass,:))
fprintf('Saved to %s\n',folder);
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

function v=read18(L,name,t)
s=L.getElement(name).Values;
[time,idx]=unique(s.Time(:),'last'); data=s.Data(:);
assert(numel(data)==numel(s.Time) && time(1)<=1e-8 && time(end)>=t(end)-1e-8,...
    'Check scalar log for %s.',name);
v=interp1(time,data(idx),min(max(t,time(1)),time(end)),'linear');
assert(all(isfinite(v)),'Incomplete data for %s.',name);
end
