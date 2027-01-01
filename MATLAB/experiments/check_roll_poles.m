function R = check_roll_poles
% Experiment 14. Run main, then R14 = check_roll_poles;
% Roll only, derivative disabled. The reference is a signed one-degree step.
root=evalin('base','project_root');
s=load(fullfile(root,'RESULTS','Optimized_Roll_Gains.mat'),'OptimizedGains');
g=s.OptimizedGains('Candidate',:);
g.Kd_roll_angle=0;
J=evalin('base','Jx'); b=evalin('base','b_roll');
T=evalin('base','tau_m'); limit=evalin('base','p_max');
P=g.Kp_roll_angle; I=g.Ki_roll_angle;
K=g.Kp_roll_rate; H=g.Ki_roll_rate;
assert(all(isfinite([J,b,T,limit,P,I,K,H])) && min([J,T,limit])>0,'Check main parameters.');

% State order: roll, roll rate, delivered torque, rate PI memory, angle PI memory.
% Both memories are weighted integrator outputs, with gains already applied.
A=[0       1      0     0    0
   0      -b/J    1/J   0    0
  -K*P/T  -K/T   -1/T   1/T  K/T
  -H*P    -H      0     0    H
  -I       0      0     0    0];
B=[0;0;K*P/T;H*P;I];
poles=eig(A);
R=struct('A',A,'B',B,'poles',poles,'stable',all(real(poles)<0),'gains',g);
disp('Reduced roll poles (1/s)'); disp(poles)
fprintf('Stable roll approximation: %d\n',R.stable);
assert(R.stable,'Stop and check the gains before running the time response.');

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
t=(0:8000)'*.001;
% Exact zero-order hold for a constant input. No numerical differentiation.
E=expm([A B;zeros(1,6)]*.001);
R.summary=table();
for sign=[0.5 1 2 3 5 6 8 10 15 20 25 30]
    ref=deg2rad(sign);
    x=zeros(5,numel(t));
    for n=2:numel(t)
        x(:,n)=E(1:5,:)*[x(:,n-1);ref];
    end
    raw=P*(ref-x(1,:))+x(5,:);
    job=job.setVariable('roll_des',ref);
    out=sim(job); L=out.logsout;
    target=L.getElement('roll_des').Values;
    assert(all(abs(target.Data(:)-ref)<1e-8),'Check roll_des.');
    phi=read14(L,'roll',t); p=read14(L,'p',t);
    PeakAngle = max(rad2deg(phi));
    
    Overshoot = max(0,...
        (PeakAngle-sign)/sign*100);
    clip=0;
    for m=1:4
        u=read14(L,sprintf('F%d_cmd',m),t);
        v=read14(L,sprintf('F%d_sat',m),t);
        clip=max(clip,max(abs(u-v)));
    end
    gap=rad2deg(phi-x(1,:).');
    row=table(sign,rad2deg(phi(end)),max(abs(gap)),sqrt(mean(gap.^2)),...
        max(abs(rad2deg(p-x(2,:).'))),max(abs(raw)),clip,...
        'VariableNames',{'Target_deg','Final_deg','PeakGap_deg','RMSGap_deg',...
        'RateGap_deg_s','PredictedPeakRequest_rad_s','MaxMotorClip_N'});
    row.PeakAngle_deg = PeakAngle;
    row.Overshoot_pct = Overshoot;
    R.summary=[R.summary;row]; %#ok<AGROW>
    if max(abs(raw))>=limit || clip>1e-7
        warning('Check limits before interpreting the comparison.');
    end
end
disp(R.summary)
end

function v=read14(L,name,t)
s=L.getElement(name).Values;
[time,idx]=unique(s.Time(:),'last');
data=s.Data(:);
assert(numel(data)==numel(s.Time) && time(1)<=1e-8 && time(end)>=t(end)-1e-8,...
    'Check scalar log for %s.',name);
v=interp1(time,data(idx),min(max(t,time(1)),time(end)),'linear');
assert(all(isfinite(v)),'Incomplete data for %s.',name);
end
