function R=build_roll24d_fixed(B)
% Experiment 24D. From project root: main; R24D=build_roll24d_fixed;
% Optional argument R21. Run on MATLAB R2025a with Simulink.
% Builds a separate inspectable model. No change to the original SLX.
root=evalin('base','project_root');
if nargin==0
 f=dir(fullfile(root,'RESULTS','roll21_*','experiment21.mat'));
 assert(~isempty(f),'Need the original experiment21.mat or pass R21.');
 [~,i]=max([f.datenum]); tmp=load(fullfile(f(i).folder,f(i).name),'R'); B=tmp.R;
end
g=B.gains; assert(abs(g.Kp_roll_rate-.381182266885805)<1e-8 && abs(g.Kp_roll_angle-4.34614918422926)<1e-8);
assert(abs(evalin('base','b_roll')-.015)<1e-8 && isequal(B.scenarios{7,2:5},[.1 .5 .1 1]));
src='Quadcopter_PIDPI_AW'; file=fullfile(root,'SIMULINK',[src '.slx']);
assert(isfile(file),'Missing %s',file);
if bdIsLoaded(src), assert(strcmp(get_param(src,'Dirty'),'off'),'Save source edits before copying.'); end
stamp=char(datetime('now','Format','yyyyMMdd_HHmmss_SSS'));
mdl=['RollKF_' stamp]; folder=fullfile(root,'RESULTS',['roll24d_' stamp]);
assert(~isfolder(folder) && ~bdIsLoaded(mdl)); mkdir(folder);
dest=fullfile(folder,[mdl '.slx']); copyfile(file,dest); load_system(dest);
fprintf('Building %s\n',dest);
% Nominal estimator stays fixed even when the simulated inertia and lag change.
h=.01; A=[0 1 0 0;0 -.75 50 0;0 0 -20 0;0 0 0 0];
M=expm([A [0;0;20;0];zeros(1,5)]*h); F=M(1:4,1:4); G=M(1:4,5);
C=[1 0 0 0;0 1 0 1];
P0=diag([deg2rad(.1) deg2rad(.5) .01 deg2rad(.5/sqrt(1000))].^2);
Q=diag([deg2rad(.001) deg2rad(.05) .002 deg2rad(.0001)].^2);
V=diag(deg2rad([.1 .5]).^2);
% Use real plant signals only as simulated measurement sources and for scoring.
checkWire(mdl,'Rate Control',1,'Propulsion System',2);
attachNoise(mdl,'Attitude Kinematics','Attitude Controller',2,'Angle');
attachNoise(mdl,'Rotational Dynamics','Rate Control',1,'Gyro');
delete_line(mdl,'AngleMeasurement/1','Attitude Controller/2');
delete_line(mdl,'GyroMeasurement/1','Rate Control/1');
delete_line(mdl,'Rate Control/1','Propulsion System/2');
for name={'AngleSample','GyroSample','TorqueHold'}
 add_block('simulink/Discrete/Zero-Order Hold',[mdl '/' name{1}],'SampleTime','0.01');
end
add_block('simulink/Discrete/Unit Delay',[mdl '/PreviousTorque'],'SampleTime','0.01','InitialCondition','0');
add_block('simulink/Sources/Constant',[mdl '/UseKF'],'Value','useKF24','SampleTime','0.01');
block=[mdl '/RollEstimator'];
add_block('simulink/User-Defined Functions/MATLAB Function',block);
rt=sfroot; chart=rt.find('-isa','Stateflow.EMChart','Path',block);
assert(numel(chart)==1,'Cannot locate RollEstimator chart.');
code={'function [angle,rate,tau,bias,hatAngle,hatRate]=observer(y1,y2,uPrev,enabled)'
 'persistent x P'
 ['F=' mat2str(F,17) ';']
 ['G=' mat2str(G,17) ';']
 ['C=' mat2str(C,17) ';']
 ['Q=' mat2str(Q,17) ';']
 ['V=' mat2str(V,17) ';']
 'if isempty(x)'
 ' x=zeros(4,1);'
 [' P=' mat2str(P0,17) ';']
 'else'
 ' xp=F*x+G*uPrev;'
 ' Pm=F*P*F''+Q;'
 ' L=(Pm*C'')/(C*Pm*C''+V);'
 ' x=xp+L*([y1;y2]-C*xp);'
 ' D=eye(4)-L*C;'
 ' PP=D*Pm*D''+L*V*L'';'
 ' P=(PP+PP'')/2;'
 'end'
 'hatAngle=x(1); hatRate=x(2); tau=x(3); bias=x(4);'
 'if enabled>0.5'
 ' angle=hatAngle; rate=hatRate;'
 'else'
 ' angle=y1; rate=y2;'
 'end'
 'end'};
chart.Script=strjoin(code,newline);
wire(mdl,'AngleMeasurement/1','AngleSample/1'); wire(mdl,'GyroMeasurement/1','GyroSample/1');
wire(mdl,'AngleSample/1','RollEstimator/1');wire(mdl,'GyroSample/1','RollEstimator/2');
wire(mdl,'Rate Control/1','TorqueHold/1'); wire(mdl,'TorqueHold/1','Propulsion System/2');
wire(mdl,'TorqueHold/1','PreviousTorque/1'); wire(mdl,'PreviousTorque/1','RollEstimator/3');
wire(mdl,'UseKF/1','RollEstimator/4');
wire(mdl,'RollEstimator/1','Attitude Controller/2'); wire(mdl,'RollEstimator/2','Rate Control/1');
keys={'FeedbackAngle','FeedbackRate','HatTorque','HatBias','HatAngle','HatRate'};
for k=1:6
 logport(mdl,'RollEstimator',k,keys{k});
 if k>2
  add_block('simulink/Sinks/Terminator',[mdl '/Log' keys{k}]);
  wire(mdl,sprintf('RollEstimator/%d',k),['Log' keys{k} '/1']);
 end
end
logport(mdl,'TorqueHold',1,'HeldTorque');logport(mdl,'PreviousTorque',1,'LastTorque');
logport(mdl,'AngleSample',1,'SampleAngle');logport(mdl,'GyroSample',1,'SampleRate');
set_param(mdl,'StopTime','8','MaxStep','0.001','RelTol','1e-7','AbsTol','1e-9',...
 'SignalLogging','on','SignalLoggingName','logsout');
% Model-workspace defaults allow a clean 6 degree run after main.
ws=get_param(mdl,'ModelWorkspace'); ts=(0:800)'*.01; tick=ts; tick(2:end)=tick(2:end)-1e-9;
for f=g.Properties.VariableNames, assignin(ws,f{1},g.(f{1})); end
for f={'pitch_des','yaw_des','dist_roll','dist_pitch','dist_yaw','Kd_roll_rate'}
 assignin(ws,f{1},0);
end
assignin(ws,'p_max',.5); assignin(ws,'useKF24',1);
assignin(ws,'Jx',.020); assignin(ws,'tau_m',.05); assignin(ws,'roll_des',deg2rad(6));
assignin(ws,'trialAngle',[tick zeros(801,1)]); assignin(ws,'trialGyro',[tick zeros(801,1)]);
try, Simulink.BlockDiagram.arrangeSystem(mdl); catch err, warning('%s',err.message); end
save_system(mdl);
% Reconstruct calibration exactly as in experiment 22.
n=size(B.cases,1); st=RandStream('mt19937ar','Seed',2201);
ba=.1*B.angleBiasSigns; bg=B.gyroBiasSigns;
na=deg2rad(.1*B.angleNoiseStandard+ba)-deg2rad(mean(.1*randn(st,1000,n)+ba,1));
ng=deg2rad(.5*B.gyroNoiseStandard+bg)-deg2rad(mean(.5*randn(st,1000,n)+bg,1));
ids=[1 2 3 16 17]; t=(0:8000)'*.001; rows=cell(20,1); j=0;
R.folder=folder; R.model=dest; R.gains=g; R.F=F; R.G=G; R.P0=P0; R.Q=Q; R.V=V;
for stress=0:1
 for i=ids
  c=B.cases(i,:); ref=c(3);
  assignin(ws,'Jx',c(1)); assignin(ws,'tau_m',c(2)); assignin(ws,'roll_des',deg2rad(ref));
  assignin(ws,'trialAngle',[tick stress*na(:,i)]); assignin(ws,'trialGyro',[tick stress*ng(:,i)]);
  for enabled=0:1
   j=j+1; fprintf('%d/20 | Case %d | Stress %d | KF %d\n',j,i,stress,enabled);
   assignin(ws,'useKF24',enabled);
   out=sim(mdl,'ReturnWorkspaceOutputs','on'); L=out.logsout;
   y=rad2deg(trace(L,'trueAngle',t)); rate=trace(L,'trueGyro',ts);
   a=trace(L,'SampleAngle',ts); p=trace(L,'SampleRate',ts);
   u=trace(L,'HeldTorque',ts); prev=trace(L,'LastTorque',ts);
   assert(max(abs(prev-[0;u(1:end-1)]))<1e-8,'Torque delay mismatch.');
   sel=1:800; y0=deg2rad(y(1:10:end));
   assert(max(abs(a(sel)-y0(sel)-stress*na(sel,i)))<1e-5 && ...
    max(abs(p(sel)-rate(sel)-stress*ng(sel,i)))<1e-5,'Sensor schedule mismatch.');
   hat=zeros(801,4);
   % Match x=[roll; rate; motor torque; gyro bias], independent of port order.
   stateKeys={'HatAngle','HatRate','HatTorque','HatBias'};
   for k=1:4, hat(:,k)=trace(L,stateKeys{k},ts); end
   % Independent replay of the estimator with the logged measurements.
   X=zeros(4,801); P=P0;
   for k=2:801
    xp=F*X(:,k-1)+G*u(k-1); pm=F*P*F'+Q;
    gain=(pm*C')/(C*pm*C'+V); D=eye(4)-gain*C;
    X(:,k)=xp+gain*([a(k);p(k)]-C*xp);
    P=D*pm*D'+gain*V*gain'; P=(P+P')/2;
   end
   err=abs(hat-X'); [gap,idx]=max(err(:)); [sample,col]=ind2sub(size(err),idx);
   fprintf('Replay max gap %.3g (%s at %.3f s)\n',gap,stateKeys{col},ts(sample));
   assert(gap<1e-7,'KF mismatch for %s at %.3f s: logged %.12g, replay %.12g, gap %.3g.',...
    stateKeys{col},ts(sample),hat(sample,col),X(col,sample),gap);
   fb=[trace(L,'FeedbackAngle',ts) trace(L,'FeedbackRate',ts)];
   expected=[a p]; if enabled, expected=hat(:,1:2); end
   assert(max(abs(fb-expected),[],'all')<1e-8,'Feedback switch mismatch.');
   clip=0;
   for motor=1:4
    cmd=trace(L,sprintf('F%d_cmd',motor),t); sat=trace(L,sprintf('F%d_sat',motor),t);
    clip=max(clip,max(abs(cmd-sat)));
   end
   extra=max(0,max(y)-ref); last=find(abs(y-ref)>.02*ref,1,'last');
   settle=Inf; if isempty(last), settle=0; elseif last<numel(t), settle=t(last+1); end
   rmsTail=sqrt(mean((y(t>=6)-ref).^2));
   rows{j}=table(i,stress,enabled,ref,extra,settle,extra<=2 && settle<=3,rmsTail,...
    sqrt(mean(rad2deg(hat(:,1)-y0).^2)),sqrt(mean(rad2deg(hat(:,2)-rate).^2)),...
    max(abs(u)),clip,gap,'VariableNames',{'CaseID','Stress','KF','Target_deg','Extra_deg',...
    'Settling_s','Pass','TailRMS_deg','AngleEstRMSE_deg','RateEstRMSE_dps','PeakTorque_Nm','Clip_N','ReplayGap'});
   R.traces(j)=struct('roll_deg',y,'hatSI',hat,'angle_rad',a,'gyro_rad_s',p,'torque_Nm',u);
  end
 end
end
R.t=t; R.ts=ts; R.summary=vertcat(rows{:});
disp(R.summary(:,{'CaseID','Stress','KF','Extra_deg','Settling_s','Pass','TailRMS_deg','Clip_N'}))
if any(R.summary.Clip_N>1e-7), warning('Clipped commands. Check torque model before validation.'); end
save(fullfile(folder,'roll24d.mat'),'R'); writetable(R.summary,fullfile(folder,'summary.csv'));
% Reload the saved clean defaults. Only the newly generated copy is closed.
close_system(mdl,0); open_system(dest);
fprintf('Saved model and outputs in %s\n',folder)
fig=figure('Name','24D | Matched sensor stress'); tiledlayout(2,1)
for k=[11 19]
 nexttile; target=R.summary.Target_deg(k);
 plot(t,R.traces(k).roll_deg-target,t,R.traces(k+1).roll_deg-target);
 yline(.02*target,'--'); yline(-.02*target,'--'); xline(3,':'); grid on
 title(sprintf('Case %d | %.1f deg command',R.summary.CaseID(k),target))
 xlabel('Time (s)'); ylabel('True error (deg)'); legend('Calibration','Calibration + KF')
end
exportgraphics(fig,fullfile(folder,'comparison.png'));
end
function wire(m,a,b)
add_line(m,a,b,'autorouting','on');
end
function logport(m,name,k,key)
p=get_param([m '/' name],'PortHandles');
set_param(p.Outport(k),'DataLogging','on','DataLoggingNameMode','Custom','DataLoggingName',key);
end
function checkWire(m,a,i,b,j)
p=get_param([m '/' a],'PortHandles'); q=get_param([m '/' b],'PortHandles');
assert(get_param(get_param(q.Inport(j),'Line'),'SrcPortHandle')==p.Outport(i),'Check roll torque connection.');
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
assert(time(1)<=1e-8 && time(end)>=t(end)-1e-8,'Incomplete time span for %s',key);
v = interp1(time,values(i),min(max(t,time(1)),time(end)),'linear');
assert(all(isfinite(v)),'Incomplete signal: %s',key);
end

