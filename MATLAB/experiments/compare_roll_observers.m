function R=compare_roll_observers(B)
% Roll estimation study 1. Run main, then E1=compare_roll_observers;
% Optional input R21. No Simulink or base workspace edits.
root=evalin('base','project_root');
if nargin==0
 f=dir(fullfile(root,'RESULTS','roll21_*','experiment21.mat'));
 assert(~isempty(f),'Keep experiment21.mat in its original RESULTS/roll21_* folder or pass R21.');
 [~,i]=max([f.datenum]); tmp=load(fullfile(f(i).folder,f(i).name),'R'); B=tmp.R;
end
g=B.gains; c=B.cases; t=B.t(:); n=size(c,1);
assert(n==517 && numel(t)==8001 && abs(g.Kp_roll_rate-.381182266885805)<1e-8);
assert(g.Kd_roll_rate==0 && g.Kd_roll_angle==0 && B.extraLimit_deg==2 && B.timeLimit_s==3);
if ~strcmp(string(B.verificationStatus),"PASSED"), warning('Source Simulink verification was incomplete.'); end
% Assume 10 s stationary on an independently known level surface, same
% constant biases before and during flight, 100 independent samples/s.
stream=RandStream('mt19937ar','Seed',2201); N=1000;
za=randn(stream,N,n); zg=randn(stream,N,n);
names=["Raw";"Kalman only";"Calibration only";"Calibration + fixed observer";"Calibration + Kalman"];
R.gains=g; R.calibrationSeed=2201; R.calibrationSamples=N; R.sourceSeed=B.seed;
R.sourceFolder=B.folder; R.time=t; R.methods=names;
R.fixedPoles=[.94 .99]; R.noiseStd_deg_degps=[.1 .5];
j=0; rows=cell(35,1); stats=rows;
for s=[7 1 4 2 3 5 6]
 q=B.scenarios{s,2:5}; label=string(B.scenarios.Condition(s));
 % Only the sensor simulator sees the injected offsets.
 ba=q(3)*B.angleBiasSigns; bg=q(4)*B.gyroBiasSigns;
 a=deg2rad(q(1)*B.angleNoiseStandard+ba);
 p=deg2rad(q(2)*B.gyroNoiseStandard+bg);
 ca=deg2rad(mean(q(1)*za+ba,1)); cg=deg2rad(mean(q(2)*zg+bg,1));
 R.calibration(s).angle_rad=ca; R.calibration(s).gyro_rad_s=cg;
 prev=B.results(string(B.results.Condition)==label,:);
 assert(isequal(prev.CaseID,(1:n)'),'Unexpected saved case order.');
 for m=1:5
  j=j+1; fprintf('%02d/35  %s | %s\n',j,label,names(m));
  if m>=3, an=a-ca; gn=p-cg; else, an=a; gn=p; end
  [T,trace]=runBatch(c,t,g,an,gn,m,R.fixedPoles);
  if m==1
   assert(isequal(T.Pass,prev.Pass) && max(abs(T.Extra_deg-prev.Extra_deg))<1e-6 && ...
    isequal(T.Settling_s,prev.Settling_s),'Raw replay failed for %s.',label);
  end
  T.CaseID=(1:n)'; T.Condition=repmat(label,n,1); T.Method=repmat(names(m),n,1);
  T.RawPass=prev.Pass; rows{j}=T; D=T(18:end,:);
  stats{j}=table(label,names(m),sum(D.Pass),100*mean(D.Pass),sum(~D.RawPass & D.Pass),...
   sum(D.RawPass & ~D.Pass),sum(D.Settling_s>3),sum(D.Extra_deg>2),...
   sum(T.Pass(4:15)),sum(T.Pass(16:17)),median(D.TailRMS_deg),...
   median(D.EstimationRMS_deg),median(D.Ripple_Nm),max(T.PeakTorque_Nm),...
   'VariableNames',{'Condition','Method','Passed','Pass_pct','Recovered','Lost',...
   'TimeMiss','ExtraMiss','CornersOf12','BoundaryOf2','TrueTailRMS_deg',...
   'AngleEstRMS_deg','TorqueRipple_Nm','PeakTorque_Nm'});
  if s==7, R.boundary17(m)=trace; end
 end
end
R.summary=vertcat(stats{:}); R.summary.Above92=R.summary.Pass_pct>92;
R.results=vertcat(rows{:}); R.combined=R.summary(1:5,:);
disp('Combined noise and biases, matched 500 draws'); disp(R.combined)
disp('Median true roll RMS over 6-8 s in degrees. Lower is better.');
disp(R.summary(:,{'Condition','Method','Pass_pct','TrueTailRMS_deg'}))
folder=fullfile(root,'RESULTS',['roll_estimation_' char(datetime('now','Format','yyyyMMdd_HHmmss_SSS'))]);
mkdir(folder); R.folder=folder;
save(fullfile(folder,'estimation.mat'),'R');
writetable(R.summary,fullfile(folder,'summary.csv'));
writetable(R.results,fullfile(folder,'cases.csv'));
fprintf('Saved to %s\n',folder);
fig=figure('Name','Roll estimation - matched combined stress'); tiledlayout(2,2)
nexttile; bar(R.combined.Pass_pct); yline(92,'--'); ylim([0 105]); ylabel('Pass (%)');
xticks(1:5); xticklabels(names); xtickangle(25)
nexttile; bar(R.combined.TrueTailRMS_deg); ylabel('Median true RMS error, 6-8 s (deg)');
xticks(1:5); xticklabels(names); xtickangle(25)
nexttile; hold on
for m=[1 3 5], plot(t,R.boundary17(m).true_deg-6.3); end
xlim([2 8]); yline(.126,'--'); yline(-.126,'--'); ylabel('Case 17 tracking error (deg)'); xlabel('Time (s)'); legend(names([1 3 5]))
nexttile; hold on
for m=[2 4 5], plot(t,R.boundary17(m).estimate_deg-R.boundary17(m).true_deg); end
ylabel('Case 17 estimate minus truth (deg)'); xlabel('Time (s)'); legend(names([2 4 5]))
exportgraphics(fig,fullfile(folder,'comparison.png'));
end

function [T,trace]=runBatch(c,t,g,na,ng,mode,poles)
% Physical plant and PI-PI controller from Experiment 21. The observer
% receives only measured angle and gyro. True state is used for scoring.
J=c(:,1)'; tau=c(:,2)'; target=c(:,3); ref=deg2rad(target');
n=size(c,1); dt=.001; h=.01; b=.015; lim=.5;
P=g.Kp_roll_angle; I=g.Ki_roll_angle; W=g.Kaw_roll_angle;
K=g.Kp_roll_rate; H=g.Ki_roll_rate;
hover=2.344*9.81/4; torqueLimit=4*(.25/sqrt(2))*min(hover,11.497-hover);
useObserver=ismember(mode,[2 4 5]);
% States 6,7: roll estimate and residual gyro bias. Integrate measured
% gyro continuously as in Exp 21. Correct once per 10 ms sensor interval.
x=zeros(7,n); peakU=zeros(1,n); Y=zeros(numel(t),n); U=Y; Est=Y;
F=[1 -h;0 1]; C=[1 0]; V=deg2rad(.1)^2;
Q=diag([(h*deg2rad(.5))^2 0]); % one held gyro noise sample; constant bias
covar=diag([deg2rad(10)^2 deg2rad(1)^2]);
if mode==5, covar(2,2)=deg2rad(.5)^2/1000; end
% Posterior error transition (I-L*C)*F has the assigned discrete poles.
Lfixed=[1-prod(poles);-prod(1-poles)/h];
for k=1:numel(t)
 j=floor((k-1)/10)+1; a=na(j,:); p=ng(j,:);
 if useObserver && mod(k-1,10)==0
  if mode==4
   L=Lfixed;
  else
   if k>1, covar=F*covar*F'+Q; end
   L=covar*C'/(C*covar*C'+V);
   A=eye(2)-L*C; covar=A*covar*A'+L*V*L';
  end
  yAngle=x(1,:)+a;
  x(6:7,:)=x(6:7,:)+L*(yAngle-x(6,:));
 end
 Y(k,:)=rad2deg(x(1,:));
 if useObserver, Est(k,:)=rad2deg(x(6,:)); else, Est(k,:)=rad2deg(x(1,:)+a); end
 [k1,u]=rhs(x); U(k,:)=u;
 if k==numel(t), break; end
 k2=rhs(x+dt/2*k1); k3=rhs(x+dt/2*k2); k4=rhs(x+dt*k3);
 x=x+(dt/6)*(k1+2*k2+2*k3+k4);
end
assert(all(isfinite(Y(:))) && all(isfinite(U(:))),'Invalid trajectory.');
extra=max(0,max(Y,[],1)'-target); settle=inf(n,1);
for i=1:n
 last=find(abs(Y(:,i)-target(i))>.02*target(i),1,'last');
 if isempty(last), settle(i)=0; elseif last<numel(t), settle(i)=t(last+1); end
end
tail=t>=6;
T=table(c(:,1),c(:,2),target,extra,settle,extra<=2 & settle<=3,...
 sqrt(mean((Y(tail,:)-target').^2,1))',sqrt(mean((Est(tail,:)-Y(tail,:)).^2,1))',...
 std(U(tail,:),1,1)',peakU','VariableNames',{'Jx','Tau_s','Target_deg','Extra_deg',...
 'Settling_s','Pass','TailRMS_deg','EstimationRMS_deg','Ripple_Nm','PeakTorque_Nm'});
trace.true_deg=Y(:,17); trace.estimate_deg=Est(:,17);
 function [d,u]=rhs(z)
  rate=z(2,:)+p-z(7,:);
  if useObserver, angle=z(6,:); else, angle=z(1,:)+a; end
  e=ref-angle; raw=P*e+z(5,:); req=min(lim,max(-lim,raw));
  rateError=req-rate; u=K*rateError+z(4,:);
  peakU=max(peakU,abs(u));
  assert(all(abs(u)<=torqueLimit),'Motor clipping invalidates reduced model.');
  d=[z(2,:);(z(3,:)-b*z(2,:))./J;(u-z(3,:))./tau;H*rateError;...
     I*e+W*(req-raw);rate;zeros(1,n)];
 end
end
