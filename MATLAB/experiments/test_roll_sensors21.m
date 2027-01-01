function R = test_roll_sensors21(B)
% Experiment 21: main; R21 = test_roll_sensors21;
% Uses the frozen Experiment 20 gains. Original Simulink model is untouched.
root=evalin('base','project_root');
if nargin==0
 f=dir(fullfile(root,'RESULTS','roll20_*','experiment20.mat'));
 assert(~isempty(f),'Run Experiment 20 first or pass R20.');
 [~,i]=max([f.datenum]); tmp=load(fullfile(f(i).folder,f(i).name),'R'); B=tmp.R;
end
g=B.candidate;
assert(abs(g.Kp_roll_angle-4.34614918422926)<1e-8 && ...
 abs(g.Kp_roll_rate-.381182266885805)<1e-8 && ...
 g.Kd_roll_angle==0 && g.Kd_roll_rate==0,'Check saved Experiment 20 gains.');
b=evalin('base','b_roll'); lim=evalin('base','p_max');
assert(abs(b-.015)<1e-8 && abs(lim-.5)<1e-8,'Check b_roll and p_max.');
t=(0:8000)'*.001; ts=(0:800)'*.01;
C=B.selectedCases;
Q=batch21(C{:,1:3},t,g,b,lim,zeros(801,1),zeros(801,1));
assert(isequal(C.Pass,Q.Pass) && max(abs(C.Extra_deg-Q.Extra_deg))<1e-6 && ...
 isequal(C.Settling_s,Q.Settling_s),'Clean baseline replay differs from Experiment 20.');
% Fresh matched physical draws and original fixed tests; two identical
% 6.3 degree boundary commands allow positive and negative bias directions.
seed=21; stream=RandStream('mt19937ar','Seed',seed);
draws=[.016 .025 1]+rand(stream,500,3).*[.008 .075 14];
cases=[C{1:15,1:3}; .024 .1 6.3; .024 .1 6.3; draws];
n=size(cases,1);
ZA=randn(stream,801,n); ZG=randn(stream,801,n);
sa=2*(rand(stream,1,n)>.5)-1; sg=2*(rand(stream,1,n)>.5)-1;
sa(16:17)=[1 -1]; sg(16:17)=[1 -1];
labels=["Clean";"Gyro noise";"Angle noise";"Both noise";"Gyro bias";"Angle bias";"Noise + both biases"];
% 100 Hz held additive errors. Std dev and bias magnitudes, degrees and deg/s.
levels=[0 0 0 0;0 .5 0 0;.1 0 0 0;.1 .5 0 0;0 0 0 1;0 0 .1 0;.1 .5 .1 1];
R.seed=seed; R.gains=g; R.cases=cases;
R.scenarios=table(labels,levels(:,1),levels(:,2),levels(:,3),levels(:,4),...
 'VariableNames',{'Condition','AngleStd_deg','GyroStd_deg_s','AngleBiasMag_deg','GyroBiasMag_deg_s'});
R.angleNoiseStandard=ZA; R.gyroNoiseStandard=ZG; R.angleBiasSigns=sa; R.gyroBiasSigns=sg;
R.t=t; R.sensorTime=ts; R.extraLimit_deg=2; R.timeLimit_s=3;
selected=[2 16 17]; R.exampleIDs=selected;
rows=cell(7,1); summaries=rows; E=zeros(numel(t),3,7); U=E; M=E;
for k=1:7
 fprintf('Sensor test %d/7: %s\n',k,labels(k));
 na=deg2rad(levels(k,1)*ZA+levels(k,3)*sa);
 ng=deg2rad(levels(k,2)*ZG+levels(k,4)*sg);
 [T,y,u,m]=batch21(cases,t,g,b,lim,na,ng);
 if k==1, clean=T; end
 T.Condition=repmat(labels(k),n,1); T.CaseID=(1:n)';
 T.AngleBias_deg=(levels(k,3)*sa)'; T.GyroBias_deg_s=(levels(k,4)*sg)';
 T.BasePass=clean.Pass; T.ExtraChange_deg=T.Extra_deg-clean.Extra_deg;
 D=T(18:end,:);
 summaries{k}=table(labels(k),sum(D.Pass),100*mean(D.Pass),sum(D.Extra_deg>2),...
  sum(D.Settling_s>3),sum(~isfinite(D.Settling_s)),sum(D.BasePass & ~D.Pass),...
  sum(T.Pass(4:15)),sum(T.Pass(1:3)),sum(T.Pass(16:17)),max(D.Extra_deg),...
  median(abs(D.TailBias_deg)),max(abs(D.TailBias_deg)),median(D.TailJitter_deg),...
  median(D.TailTorqueRipple_Nm),max(T.PeakTorque_Nm),...
  'VariableNames',{'Condition','PassedOf500','Pass_pct','ExtraMiss','TimeMiss','Unsettled',...
  'LostCleanPass','CornersOf12','NominalOf3','BoundaryOf2','WorstRandomExtra_deg',...
  'MedianAbsTailBias_deg','MaxAbsTailBias_deg','MedianTailJitter_deg','MedianTorqueRipple_Nm','PeakTorque_Nm'});
 rows{k}=T; E(:,:,k)=y(:,selected); U(:,:,k)=u(:,selected); M(:,:,k)=m(:,selected);
end
R.summary=vertcat(summaries{:}); R.summary.Above92=R.summary.Pass_pct>92;
R.results=vertcat(rows{:});
R.examples=R.results(ismember(R.results.CaseID,selected),:);
R.exampleTrue_deg=E; R.exampleTorque_Nm=U; R.exampleMeasured_deg=M;
disp(R.summary);
disp('Boundary cases');
disp(R.results(ismember(R.results.CaseID,[16 17]),{'Condition','CaseID','AngleBias_deg',...
 'GyroBias_deg_s','Extra_deg','Settling_s','TailBias_deg','MeasuredTailBias_deg','Pass'}))
folder=fullfile(root,'RESULTS',['roll21_' char(datetime('now','Format','yyyyMMdd_HHmmss_SSS'))]);
mkdir(folder); R.folder=folder; R.verificationStatus="PENDING";
save(fullfile(folder,'experiment21.mat'),'R');
writetable(R.summary,fullfile(folder,'summary.csv'));
writetable(R.results,fullfile(folder,'cases.csv'));
writetable(R.examples,fullfile(folder,'examples.csv'));
fig=figure('Name','Experiment 21'); tiledlayout(2,2);
cat=categorical(labels,labels); 
nexttile; bar(cat,R.summary.Pass_pct); yline(92,'--'); ylim([0 105]); ylabel('Random passes (%)'); xtickangle(30)
nexttile; bar(cat,R.summary.MedianAbsTailBias_deg); ylabel('Median abs true tail bias (deg)'); xtickangle(30)
nexttile; bar(cat,R.summary.MedianTorqueRipple_Nm); ylabel('Median tail torque ripple (N m)'); xtickangle(30)
nexttile; plot(t,E(:,3,1),t,E(:,3,7)); yline(6.3); yline(8.3,'--'); xlim([0 4]); ylabel('True roll (deg)'); xlabel('Time (s)'); legend('Clean','Noise + biases')
exportgraphics(fig,fullfile(folder,'sensor_results.png'));
fprintf('Reduced-model outputs saved to %s\n',folder);
try
 R.checks=verify21(root,g,lim,t,ts,cases,E,levels,ZA,ZG,sa,sg,labels);
 R.verificationStatus="PASSED"; writetable(R.checks,fullfile(folder,'checks.csv'));
 fprintf('Maximum Simulink gap %.6g deg\n',max(R.checks.Gap_deg));
catch ME
 R.verificationStatus="FAILED: "+string(ME.message);
 warning('Experiment21:Verification','%s',char(R.verificationStatus));
end
save(fullfile(folder,'experiment21.mat'),'R');
fprintf('Verification: %s\nSaved to %s\n',R.verificationStatus,folder);
end

function [T,Y,U,M]=batch21(cases,t,g,b,lim,na,ng)
J=cases(:,1)'; tau=cases(:,2)'; target=cases(:,3); ref=deg2rad(target');
n=size(cases,1); dt=t(2)-t(1); x=zeros(5,n); Y=zeros(numel(t),n); U=Y; M=Y;
P=g.Kp_roll_angle; I=g.Ki_roll_angle; W=g.Kaw_roll_angle;
K=g.Kp_roll_rate; H=g.Ki_roll_rate;
hover=2.344*9.81/4; torqueLimit=4*(.25/sqrt(2))*min(hover,11.497-hover);
peakU=zeros(1,n);
% Additive errors held constant through each RK4 step.
for k=1:numel(t)
 j=floor((k-1)/10)+1; a=na(j,:); p=ng(j,:);
 Y(k,:)=rad2deg(x(1,:)); M(k,:)=rad2deg(x(1,:)+a);
 [k1,u]=rhs(x); U(k,:)=u;
 if k==numel(t), break; end
 k2=rhs(x+dt/2*k1); k3=rhs(x+dt/2*k2); k4=rhs(x+dt*k3);
 x=x+(dt/6)*(k1+2*k2+2*k3+k4);
end
assert(all(isfinite(Y(:))) && all(isfinite(U(:))),'Nonfinite response.');
peak=max(Y,[],1)'; extra=max(0,peak-target); settle=inf(n,1);
for i=1:n
 last=find(abs(Y(:,i)-target(i))>.02*target(i),1,'last');
 if isempty(last), settle(i)=0;
 elseif last<numel(t), settle(i)=t(last+1); end
end
tail=t>=6; err=Y(tail,:)-target'; meas=M(tail,:)-target';
T=table(cases(:,1),cases(:,2),target,peak,extra,settle,extra<=2 & settle<=3,...
 mean(err,1)',mean(meas,1)',std(err,1,1)',sqrt(mean(err.^2,1))',...
 std(U(tail,:),1,1)',peakU',Y(end,:)',...
 'VariableNames',{'Jx','Tau_s','Target_deg','Peak_deg','Extra_deg','Settling_s','Pass',...
 'TailBias_deg','MeasuredTailBias_deg','TailJitter_deg','TailRMS_deg','TailTorqueRipple_Nm','PeakTorque_Nm','Final_deg'});
 function [d,u]=rhs(z)
  e=ref-(z(1,:)+a); raw=P*e+z(5,:);
  req=min(lim,max(-lim,raw)); rateError=req-(z(2,:)+p); u=K*rateError+z(4,:);
  peakU=max(peakU,abs(u));
  assert(all(abs(u)<=torqueLimit),'Predicted motor clipping. Reduced model invalid.');
  d=[z(2,:); (z(3,:)-b*z(2,:))./J; (u-z(3,:))./tau; H*rateError; I*e+W*(req-raw)];
 end
end

function T=verify21(root,g,lim,t,ts,cases,Y,levels,ZA,ZG,sa,sg,labels)
source='Quadcopter_PIDPI_AW'; file=fullfile(root,'SIMULINK',[source '.slx']);
assert(isfile(file),'Missing original model.');
if bdIsLoaded(source)
 assert(strcmp(get_param(source,'Dirty'),'off'),'Save original model edits first.');
end
mdl='RollSensorTrial21'; assert(~bdIsLoaded(mdl),'Close RollSensorTrial21 first.');
folder=tempname; mkdir(folder); guard=onCleanup(@()finishTrial(mdl,folder)); %#ok<NASGU>
addpath(folder); tmp=fullfile(folder,[mdl '.slx']); copyfile(file,tmp); load_system(tmp);
attachNoise(mdl,'Attitude Kinematics','Attitude Controller',2,'Angle');
attachNoise(mdl,'Rotational Dynamics','Rate Control',1,'Gyro');
job=Simulink.SimulationInput(mdl);
job=job.setModelParameter('StopTime','8','MaxStep','0.001','RelTol','1e-7',...
 'AbsTol','1e-9','SignalLogging','on','SignalLoggingName','logsout');
for f=g.Properties.VariableNames
 job=job.setVariable(f{1},g.(f{1}));
end
for f={'pitch_des','yaw_des','dist_roll','dist_pitch','dist_yaw','Kd_roll_rate'}
 job=job.setVariable(f{1},0);
end
job=job.setVariable('p_max',lim);
% Shift positive time stamps 1 ns earlier (as in Experiment 10A).
stamp=ts; stamp(2:end)=stamp(2:end)-1e-9; mid=(6:10:7996)';
rows=cell(14,1); j=0;
for k=1:7
 for i=16:17
  j=j+1; q=i-14;
  na=deg2rad(levels(k,1)*ZA(:,i)+levels(k,3)*sa(i));
  ng=deg2rad(levels(k,2)*ZG(:,i)+levels(k,4)*sg(i));
  job=job.setVariable('trialAngle',[stamp na]); job=job.setVariable('trialGyro',[stamp ng]);
  job=job.setVariable('Jx',cases(i,1)); job=job.setVariable('tau_m',cases(i,2));
  job=job.setVariable('roll_des',deg2rad(cases(i,3)));
  fprintf('Simulink %d/14: %s | boundary %d\n',j,labels(k),i);
  out=sim(job); L=out.logsout;
  a=trace(L,'trueAngle',t); p=trace(L,'trueGyro',t);
  am=trace(L,'measuredAngle',t); pm=trace(L,'measuredGyro',t);
  ga=max(abs(am(mid)-a(mid)-na(1:end-1))); gg=max(abs(pm(mid)-p(mid)-ng(1:end-1)));
  gap=max(abs(rad2deg(a)-Y(:,q,k))); clip=0;
  for m=1:4
   u=trace(L,sprintf('F%d_cmd',m),t); v=trace(L,sprintf('F%d_sat',m),t);
   clip=max(clip,max(abs(u-v)));
  end
  assert(ga<1e-5 && gg<1e-5,'Noise schedule mismatch.');
  assert(gap<.005 && clip<1e-7,'Trace gap %.6g deg, clipping %.6g N.',gap,clip);
  rows{j}=table(labels(k),i,gap,ga,gg,clip,'VariableNames',{'Condition','CaseID',...
   'Gap_deg','AngleScheduleGap_rad','GyroScheduleGap_rad_s','MotorClip_N'});
 end
end
T=vertcat(rows{:});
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
