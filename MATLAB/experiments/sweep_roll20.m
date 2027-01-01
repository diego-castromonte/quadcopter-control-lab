function R = sweep_roll20(B)
% From the project root run main, then R20 = sweep_roll20;
% Optional input is R19. This never changes the saved project gains.
root=evalin('base','project_root');
if nargin==0
 files=dir(fullfile(root,'RESULTS','roll19_*','experiment19.mat'));
 assert(~isempty(files),'Extract RESULTS from Experiment 19 or pass R19.');
 [~,i]=max([files.datenum]); tmp=load(fullfile(files(i).folder,files(i).name),'R'); B=tmp.R;
end
assert(B.selectedID==8 && abs(B.candidate.Kp_roll_rate-.279533662382924)<1e-10);
b=evalin('base','b_roll'); lim=evalin('base','p_max');
assert(abs(b-.015)<1e-8 && abs(lim-.5)<1e-8);
t=(0:8000)'*.001;
g=B.candidate; K0=B.baseline.Kp_roll_rate;
train=B.training{:,1:3}; fixed=train(1:15,:);
scale=[1 1.1 1.15 1.2 1.25 1.3 1.4 1.5 1.6 1.8 2 2.5 3 4 5 6 8 10];
R.scale=scale; R.seed=20; R.reference=B.candidate;
for k=1:numel(scale)
 fprintf('Rate sweep %d/%d, scale %.2f relative to Exp 18\n',k,numel(scale),scale(k));
 g.Kp_roll_rate=scale(k)*K0;
 [T,~,E]=score20(train,t,g,b,lim);
 if k==2
  assert(isequal(T.Pass,B.training.Pass) && max(abs(T.Extra_deg-B.training.Extra_deg))<1e-6,'Candidate 8 replay failed.');
 end
 R.poles(:,:,k)=E;
 R.cases{k}=T;
 rows{k}=stats20(T,scale(k),g); %#ok<AGROW>
end
S=vertcat(rows{:}); R.sweep=S; disp(S)
% Smallest tested gain meeting all screens, with a 10 percent rise allowance.
id=find(S.Passed==500 & S.Corners==12 & S.Nominal==3 & S.MaxReal<0 & ...
 S.MedianRise_s<=1.10*S.MedianRise_s(2),1);
if isempty(id), id=2; warning('No qualifying gain. Keeping Candidate 8.'); end
R.id=id; g.Kp_roll_rate=scale(id)*K0; R.candidate=g;
stream=RandStream('mt19937ar','Seed',20);
fresh=[.016 .025 1]+rand(stream,500,3).*[.008 .075 14];
cases=[fixed;fresh];
V=score20(cases,t,B.candidate,b,lim);
[T,Y]=score20(cases,t,g,b,lim);
R.referenceCases=V; R.selectedCases=T;
R.validation=[stats20(V,1.1,B.candidate);stats20(T,scale(id),g)];
R.validation.Properties.RowNames={'Candidate8','Selected'};
disp(R.validation)
angles=(1:.05:15)';
[R.boundary,Z]=score20([repmat([.024 .1],numel(angles),1) angles],t,g,b,lim);
[~,ib]=max(R.boundary.Extra_deg); disp(R.boundary(ib,:))
[~,ix]=max(T.Extra_deg(16:end)); [~,it]=max(T.Settling_s(16:end)); [~,iu]=max(T.PeakTorque_Nm);
T=[T;R.boundary(ib,:)]; cases=T{:,1:3}; target=T.Target_deg; Y=[Y Z(:,ib)];
check=unique([1:15 15+ix 15+it iu height(T)],'stable');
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
    gap(k)=max(abs(rad2deg(read20(L,'roll',t))-Y(:,i)));
    for motor=1:4
        u=read20(L,sprintf('F%d_cmd',motor),t);
        v=read20(L,sprintf('F%d_sat',motor),t);
        clip(k)=max(clip(k),max(abs(u-v)));
    end
    assert(gap(k)<.005 && clip(k)<1e-7,...
        'Check case %d. Trace gap %.6g deg, motor clipping %.6g N. Verify Jx, tau_m, limits and gains.',i,gap(k),clip(k));
end
checks=T(check,1:3); checks.Gap_deg=gap; checks.MotorClip_N=clip;

R.checks=checks;

folder=fullfile(root,'RESULTS',['roll20_' char(datetime('now','Format','yyyyMMdd_HHmmss_SSS'))]);
mkdir(folder); R.folder=folder;
save(fullfile(folder,'experiment20.mat'),'R');
for name={'sweep','validation','referenceCases','selectedCases','boundary','checks'}
 writetable(R.(name{1}),fullfile(folder,[name{1} '.csv']),'WriteRowNames',strcmp(name{1},'validation'));
end
fprintf('Maximum Simulink gap %.6g deg. Saved to %s\n',max(gap),folder);
figure('Name','Experiment 20'); tiledlayout(2,2)
nexttile; plot(scale,S.Passed/5,'o-'); yline(92,'--'); ylabel('Pass (%)')
nexttile; plot(scale,S.PeakTorque_Nm,'o-'); ylabel('Peak command (N m)')
nexttile; plot(scale,S.MaxReal,'o-'); yline(0,'--'); ylabel('Rightmost real part (1/s)'); xlabel('Rate gain / Exp 18')
nexttile; plot(angles,R.boundary.Extra_deg); yline(2,'--'); ylabel('Extra roll (deg)'); xlabel('Step (deg) at high inertia and lag')
exportgraphics(gcf,fullfile(folder,'sensitivity.png'));
end

function M=stats20(T,scale,g)
D=T(16:end,:);
M=table(scale,g.Kp_roll_rate,sum(D.Pass),sum(T.Pass(4:15)),sum(T.Pass(1:3)),...
 median(D.Rise_s),median(D.Settling_s),max(D.Extra_deg),T.Extra_deg(11),max(T.PeakTorque_Nm),...
 median(D.RMS_Nm),max(T.MaxReal),min(T.MinZeta),sum(T.RateLimit_s>0),...
 'VariableNames',{'Scale','KpRate','Passed','Corners','Nominal','MedianRise_s','MedianSettle_s',...
 'MaxExtra_deg','HardCornerExtra_deg','PeakTorque_Nm','MedianRMS_Nm','MaxReal','MinZeta','RateLimitedOf515'});
end

function [T,Y,E]=score20(cases,t,g,b,lim)
extraLimit=2; timeLimit=3;
[Y,pk,rmsT,dur]=rollBatch(cases,t,g,b,lim);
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
T.PeakTorque_Nm=pk'; T.RMS_Nm=rmsT'; T.RateLimit_s=dur';
% Local unsaturated Jacobian. State order is angle, rate, torque,
% rate integrator output, angle integrator output.
P=g.Kp_roll_angle; I=g.Ki_roll_angle; K=g.Kp_roll_rate; H=g.Ki_roll_rate;
E=zeros(5,height(T));
for i=1:height(T)
 J=cases(i,1); m=cases(i,2);
 A=[0 1 0 0 0;0 -b/J 1/J 0 0;-K*P/m -K/m -1/m 1/m K/m;...
    -H*P -H 0 0 H;-I 0 0 0 0];
 E(:,i)=eig(A);
end
T.MaxReal=max(real(E),[],1)'; T.MinZeta=min(-real(E)./abs(E),[],1)';
end

function [Y,pk,rmsT,dur]=rollBatch(cases,t,g,b,lim)
J=cases(:,1)'; tau=cases(:,2)'; ref=deg2rad(cases(:,3)');
dt=t(2)-t(1); Y=zeros(numel(t),numel(ref)); x=zeros(5,numel(ref));
P=g.Kp_roll_angle; I=g.Ki_roll_angle; W=g.Kaw_roll_angle;
K=g.Kp_roll_rate; H=g.Ki_roll_rate;
% Nominal symmetric X mixer from the lab. Abort if the unsaturated motor
% approximation is invalid. Rate limiting and outer anti-windup are active.
hover=2.344*9.81/4; torqueLimit=4*(.25/sqrt(2))*min(hover,11.497-hover);
pk=zeros(size(J)); sq=pk; dur=pk;
for n=2:numel(t)
    raw0=P*(ref-x(1,:))+x(5,:);
    u0=K*(min(lim,max(-lim,raw0))-x(2,:))+x(4,:);
    sq=sq+u0.^2; dur=dur+dt*(abs(raw0)>lim);
    k1=rhs(x); k2=rhs(x+dt/2*k1); k3=rhs(x+dt/2*k2); k4=rhs(x+dt*k3);
    x=x+(dt/6)*(k1+2*k2+2*k3+k4);
    Y(n,:)=rad2deg(x(1,:));
end
rmsT=sqrt(sq/(numel(t)-1));
assert(all(isfinite(Y(:))),'Nonfinite trajectory. Do not score this batch.');
    function d=rhs(z)
        e=ref-z(1,:); raw=P*e+z(5,:);
        req=min(lim,max(-lim,raw)); rateError=req-z(2,:);
        torque=K*rateError+z(4,:);
        pk=max(pk,abs(torque));
        if any(abs(torque)>torqueLimit)
            error('Motor clipping predicted. Use the full motor model for this batch.');
        end
        d=[z(2,:); (z(3,:)-b*z(2,:))./J; (torque-z(3,:))./tau; ...
            H*rateError; I*e+W*(req-raw)];
    end
end

function v=read20(L,name,t)
s=L.getElement(name).Values;
[time,idx]=unique(s.Time(:),'last'); data=s.Data(:);
assert(numel(data)==numel(s.Time) && time(1)<=1e-8 && time(end)>=t(end)-1e-8,...
    'Check scalar log for %s.',name);
v=interp1(time,data(idx),min(max(t,time(1)),time(end)),'linear');
assert(all(isfinite(v)),'Incomplete data for %s.',name);
end
