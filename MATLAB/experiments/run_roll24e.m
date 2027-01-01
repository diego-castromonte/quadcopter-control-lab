function R=run_roll24e
% From project root after main. Clean roll timing test, no observer.
root=evalin('base','project_root');
d=dir(fullfile(root,'RESULTS','roll24d_*','roll24d.mat'));
assert(~isempty(d),'Need completed 24D results in RESULTS.');
[~,k]=max([d.datenum]); prior=fullfile(d(k).folder,d(k).name);
s=load(prior,'R'); g=s.R.gains; D=s.R.summary;
assert(abs(evalin('base','b_roll')-.015)<1e-8,'Check b_roll.');
src='Quadcopter_PIDPI_AW';
if bdIsLoaded(src), assert(strcmp(get_param(src,'Dirty'),'off'),'Save source edits first.'); end
stamp=char(datetime('now','Format','yyyyMMdd_HHmmss_SSS'));
folder=fullfile(root,'RESULTS',['roll24e_' stamp]); mkdir(folder);
mdl=['RollTiming_' stamp]; dest=fullfile(folder,[mdl '.slx']);
copyfile(fullfile(root,'SIMULINK',[src '.slx']),dest);
load_system(dest); cleanup=onCleanup(@()close_system(mdl,0));
ws=get_param(mdl,'ModelWorkspace');
for f=g.Properties.VariableNames, assignin(ws,f{1},g.(f{1})); end
for f={'pitch_des','yaw_des','dist_roll','dist_pitch','dist_yaw','Kd_roll_rate'}
 assignin(ws,f{1},0);
end
assignin(ws,'p_max',.5);
set_param(mdl,'StopTime','8','MaxStep','0.001','RelTol','1e-7','AbsTol','1e-9',...
 'SignalLogging','on','SignalLoggingName','logsout');
logport(mdl,'Attitude Kinematics',1,'trueAngle');
logport(mdl,'Rate Control',1,'Requested24E');
% Inf denotes the original wiring. Only the roll sensor and command paths change.
freq=[Inf 100 50 200 500 1000]; ids=[1 2 3 17];
cases=[.020 .05 1;.020 .05 6;.020 .05 15;.024 .10 6.3];
paths={'Attitude Kinematics','Attitude Controller',2,'AngleSample';...
 'Rotational Dynamics','Rate Control',1,'GyroSample';...
 'Rate Control','Propulsion System',2,'TorqueHold'};
t=(0:8000)'*.001; Y=zeros(numel(t),24); rows=cell(24,1); j=0;
for hz=freq
 if hz==100
  for b=1:3
   [a,z,p,name]=deal(paths{b,:});
   checkWire(mdl,a,1,z,p);
   to=sprintf('%s/%d',z,p); from=[a '/1'];
   delete_line(mdl,from,to);
   add_block('simulink/Discrete/Zero-Order Hold',[mdl '/' name],'SampleTime','Ts24E');
   wire(mdl,from,[name '/1']); wire(mdl,[name '/1'],to);
   logport(mdl,name,1,name);
  end
  assignin(ws,'Ts24E',.01);
  try, Simulink.BlockDiagram.arrangeSystem(mdl); catch err, warning('%s',err.message); end
  save_system(mdl);
 end
 if isfinite(hz), assignin(ws,'Ts24E',1/hz); end
 for k=1:4
  j=j+1; id=ids(k); ref=cases(k,3);
  assignin(ws,'Jx',cases(k,1)); assignin(ws,'tau_m',cases(k,2));
  assignin(ws,'roll_des',deg2rad(ref));
  fprintf('%d/24 | Case %d | %g Hz (Inf = original wiring)\n',j,id,hz);
  out=sim(mdl,'ReturnWorkspaceOutputs','on'); L=out.logsout;
  y=rad2deg(trace(L,'trueAngle',t)); Y(:,j)=y;
  if isfinite(hz)
   for b=1:3
    sig=L.getElement(paths{b,4}).Values;
    ticks=unique(sig.Time(:));
    assert(numel(ticks)==8*hz+1 && max(abs(ticks-(0:8*hz)'/hz))<1e-8,...
      'Unexpected timing for %s',paths{b,4});
   end
   torque=max(abs(sig.Data(:)));
  else
   torque=max(abs(trace(L,'Requested24E',t)));
  end
  clip=0;
  for m=1:4
   clip=max(clip,max(abs(trace(L,sprintf('F%d_cmd',m),t)-trace(L,sprintf('F%d_sat',m),t))));
  end
  extra=max(0,max(y)-ref); last=find(abs(y-ref)>.02*ref,1,'last');
  settle=Inf; if isempty(last), settle=0; elseif last<numel(t), settle=t(last+1); end
  rows{j}=table(id,hz,1000/hz,ref,extra,settle,extra<=2 && settle<=3,torque,clip,...
   'VariableNames',{'CaseID','Hz','Period_ms','Target_deg','Extra_deg','Settling_s','Pass','PeakTorque_Nm','Clip_N'});
 end
end
T=vertcat(rows{:}); H=sortrows(T(T.CaseID==17,:),'Hz'); disp(H)
old=sortrows(D(D.Stress==0 & D.KF==0 & ismember(D.CaseID,ids),:),'CaseID');
new=T(T.Hz==100,:);
assert(isequal(old.CaseID,new.CaseID),'Unexpected 24D cases.');
delta=[new.Extra_deg-old.Extra_deg new.Settling_s-old.Settling_s];
R=struct('summary',T,'boundary',H,'t',t,'roll_deg',Y,'gains',g,'folder',folder,...
 'prior',prior,'delta100',delta,'cases',cases,'model',dest);
writetable(T,fullfile(folder,'summary.csv')); save(fullfile(folder,'roll24e.mat'),'R');
fprintf('Saved in %s\n',folder);
if any(~isfinite(delta),'all') || any(abs(delta) > [.001 .002],'all') || any(old.Pass~=new.Pass)
 warning('100 Hz disagrees with 24D. Check R.delta100 before interpreting.');
else
 disp('100 Hz matches clean 24D within 0.001 deg and 2 ms.');
end
if any(T.Clip_N>1e-7), warning('Motor clipping detected.'); end
fig=figure('Name','24E | Clean roll, KF off'); tiledlayout(2,1)
nexttile; plot(t,Y(:,T.CaseID==17)-6.3); grid on; xlim([0 1.5])
legend('Original','100 Hz','50 Hz','200 Hz','500 Hz','1000 Hz')
yline(2,'--','HandleVisibility','off'); ylabel('True error (deg)'); xlabel('Time (s)')
title('6.3 degree command at high inertia and motor lag')
nexttile; semilogx(H.Hz(1:5),H.Extra_deg(1:5),'o-'); grid on
xticks(H.Hz(1:5)); yline(2,'--','Limit'); yline(H.Extra_deg(end),':','Original');
xlabel('Sampling frequency (Hz)'); ylabel('Extra angle (deg)')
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
function v = trace(L,key,t)
s = L.getElement(key).Values;
[time,i] = unique(s.Time(:),'last');
values = s.Data(:);
v = interp1(time,values(i),t,'linear');
assert(all(isfinite(v)),'Incomplete signal: %s',key);
end

