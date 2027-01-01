function R = compare_roll_inertia
% Experiment 16. Run main first. All overrides are local to each simulation.
root=evalin('base','project_root');
s=load(fullfile(root,'RESULTS','Optimized_Roll_Gains.mat'),'OptimizedGains');
g=s.OptimizedGains('Candidate',:);
g.Kd_roll_angle=0;
J=evalin('base','Jx'); b=evalin('base','b_roll');
T=evalin('base','tau_m'); limit=evalin('base','p_max');
P=g.Kp_roll_angle; I=g.Ki_roll_angle;
K=g.Kp_roll_rate; H=g.Ki_roll_rate;
assert(all(isfinite([J,b,T,limit,P,I,K,H])) && min([J,T,limit])>0,'Check main parameters.');


assert(abs(J-.020)<1e-9,'Expected nominal Jx = 0.020. Check main.');
R=struct(); R.gains=g; R.summary=table();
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

job=job.setVariable('p_max',limit);
for scale=[.8 1 1.2]
    Jtest=J*scale;
    job=job.setVariable('Jx',Jtest);
    % Independent small-step check at each inertia, with both integrators.
    A=[0 1 0 0 0
       0 -b/Jtest 1/Jtest 0 0
       -K*P/T -K/T -1/T 1/T K/T
       -H*P -H 0 0 H
       -I 0 0 0 0];
    assert(all(real(eig(A))<0),'Unstable reduced model at Jx=%g.',Jtest);
    E=expm(A*.001);
    x=[-1;0;0;0;0]; % angle relative to 1 degree equilibrium
    prediction=zeros(size(t));
    for n=1:numel(t)
        prediction(n)=1+x(1);
        x=E*x;
    end
    for targetDeg=[1 6 15]
        fprintf('Jx = %.3f | %g deg\n',Jtest,targetDeg);
        ref=deg2rad(targetDeg);
        job=job.setVariable('roll_des',ref);
        out=sim(job); L=out.logsout;
        target=L.getElement('roll_des').Values;
        assert(all(abs(target.Data(:)-ref)<1e-8),'Check roll_des.');
        phi=read16(L,'roll',t); p=read16(L,'p',t);
        clip=0;
        for m=1:4
            u=read16(L,sprintf('F%d_cmd',m),t);
            v=read16(L,sprintf('F%d_sat',m),t);
            clip=max(clip,max(abs(u-v)));
        end
        y=rad2deg(phi);
        gap=NaN;
        if targetDeg==1
            gap=max(abs(y-prediction));
            assert(gap<.005 && clip<1e-7, ...
                '1 degree check failed for Jx=%g (gap %.5g deg). Check Jx in Rotational Dynamics, gains and limits.',Jtest,gap);
        end
        extra=max(0,max(y)-targetDeg);
        last=find(abs(y-targetDeg)>.02*targetDeg,1,'last');
        settle=NaN;
        if isempty(last)
            settle=0;
        elseif last<numel(t)
            settle=t(last+1);
        end
        row=table(Jtest,targetDeg,max(y),extra,100*extra/targetDeg,settle,...
            y(end),max(abs(p)),clip,gap,'VariableNames', ...
            {'Jx','Target_deg','Peak_deg','Extra_deg','OS_pct','Settling_s',...
            'Final_deg','PeakRate_rad_s','MaxMotorClip_N','Check1deg_deg'});
        R.summary=[R.summary;row]; %#ok<AGROW>
    end
end
disp(R.summary(:,1:7))
disp('1 degree verification against the reduced model')
disp(R.summary(R.summary.Target_deg==1,{'Jx','Check1deg_deg'}))
end

function v=read16(L,name,t)
s=L.getElement(name).Values;
[time,idx]=unique(s.Time(:),'last');
data=s.Data(:);
assert(numel(data)==numel(s.Time) && time(1)<=1e-8 && time(end)>=t(end)-1e-8,...
    'Check scalar log for %s.',name);
v=interp1(time,data(idx),min(max(t,time(1)),time(end)),'linear');
assert(all(isfinite(v)),'Incomplete data for %s.',name);
end
