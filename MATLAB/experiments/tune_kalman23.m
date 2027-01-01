function R=tune_kalman23(B)
% Run main; R23=tune_kalman23;  Optional argument R21.
% Embedded Experiment 22 reduced plant. No saved gains or SLX edits.
root=evalin('base','project_root');
if nargin==0
 f=dir(fullfile(root,'RESULTS','roll21_*','experiment21.mat'));
 assert(~isempty(f),'Need original experiment21.mat or pass R21.');
 [~,i]=max([f.datenum]); tmp=load(fullfile(f(i).folder,f(i).name),'R'); B=tmp.R;
end
assert(exist('bayesopt','file')~=0,'Statistics and Machine Learning Toolbox required.');
g=B.gains; t=B.t(:); c=B.cases; n=size(c,1);
assert(n==517 && numel(t)==8001 && abs(g.Kp_roll_rate-.381182266885805)<1e-8);
assert(g.Kd_roll_rate==0 && g.Kd_roll_angle==0 && B.extraLimit_deg==2 && B.timeLimit_s==3);
assert(isequal(B.scenarios{7,2:5},[.1 .5 .1 1]));
s=RandStream('mt19937ar','Seed',2201);
ba=.1*B.angleBiasSigns; bg=B.gyroBiasSigns;
a=deg2rad(.1*B.angleNoiseStandard+ba)-deg2rad(mean(.1*randn(s,1000,n)+ba,1));
p=deg2rad(.5*B.gyroNoiseStandard+bg)-deg2rad(mean(.5*randn(s,1000,n)+bg,1));
base=[.5 .1 10 .5/sqrt(1000)];
T=runBatch(c,t,g,a,p,5,base);
U=runBatch(c,t,g,a,p,3,base);
assert(sum(T.Pass(18:end))==380 && sum(U.Pass(18:end))==399,'Experiment 22 replay differs. Check data.');
% Optimize on original combined stress draws. Hold bias dynamics constant.
% Four assumed std devs in deg/s, deg, deg and deg/s. No noise edits.
vars=[optimizableVariable('Gyro',[.02 3],'Transform','log'),...
 optimizableVariable('Angle',[.01 1],'Transform','log'),...
 optimizableVariable('InitialAngle',[.001 10],'Transform','log'),...
 optimizableVariable('InitialBias',[.0001 .3],'Transform','log')];
old=rng; guard=onCleanup(@()rng(old)); rng(2301,'twister');
cost=@(v) loss23(runBatch(c,t,g,a,p,5,table2array(v)));
bo=bayesopt(cost,vars,'MaxObjectiveEvaluations',30,'IsObjectiveDeterministic',true,...
 'AcquisitionFunctionName','expected-improvement-plus','UseParallel',false,'PlotFcn',{},'Verbose',1);
R.history=bo.XTrace; R.history.Loss=bo.ObjectiveTrace;
[best,id]=min(bo.ObjectiveTrace); tuned=table2array(bo.XTrace(id,:));
if best>=loss23(T), tuned=base; end
R.parameters=array2table([base;tuned],'VariableNames',{'Gyro','Angle','InitialAngle','InitialBias'},...
 'RowNames',{'Original','Selected'});
R.gains=g; R.trainSeed=B.seed; R.validationSeed=2302;
R.training=compare23(c,t,g,a,p,base,tuned);
% Lock parameters before testing on independent plant, calibration and error draws.
s=RandStream('mt19937ar','Seed',R.validationSeed);
v=[c(1:17,:);[.016 .025 1]+rand(s,500,3).*[.008 .075 14]];
ba=.1*(2*(rand(s,1,n)>.5)-1); bg=2*(rand(s,1,n)>.5)-1;
ba(16:17)=[.1 -.1]; bg(16:17)=[1 -1];
a=deg2rad(.1*randn(s,801,n)+ba)-deg2rad(mean(.1*randn(s,1000,n)+ba,1));
p=deg2rad(.5*randn(s,801,n)+bg)-deg2rad(mean(.5*randn(s,1000,n)+bg,1));
[R.validation,R.cases]=compare23(v,t,g,a,p,base,tuned);
disp(R.parameters); disp('Experiment 22 cases');disp(R.training)
disp('Fresh matched combined stress cases');disp(R.validation)
folder=fullfile(root,'RESULTS',['roll23_' char(datetime('now','Format','yyyyMMdd_HHmmss_SSS'))]);
mkdir(folder); R.folder=folder; save(fullfile(folder,'experiment23.mat'),'R');
for name={'parameters','training','validation','history','cases'}
 writetable(R.(name{1}),fullfile(folder,[name{1} '.csv']),'WriteRowNames',strcmp(name{1},'parameters'));
end
fprintf('Saved to %s\n',folder);
end

function z=loss23(T)
% Priority: pass fraction, then true error, angle estimation, effort and corners.
D=T(18:end,:);
z=mean(~D.Pass)+.05*median(D.TailRMS_deg)/.03+.02*median(D.EstimationRMS_deg)/.025+...
 .01*median(D.Ripple_Nm)/.004+.03*mean(~T.Pass(1:17));
end

function [S,A]=compare23(c,t,g,a,p,base,tuned)
names=["Calibration only";"Original KF";"Selected KF"];
for j=1:3
 param=base; if j==3, param=tuned; end
 T=runBatch(c,t,g,a,p,3+2*(j>1),param);
 T.Method=repmat(names(j),height(T),1); T.CaseID=(1:height(T))';
 allCases{j}=T; D=T(18:end,:);
 rows{j}=table(names(j),sum(D.Pass),100*mean(D.Pass),sum(D.Settling_s>3),sum(D.Extra_deg>2),...
 sum(T.Pass(4:15)),sum(T.Pass(16:17)),median(D.TailRMS_deg),median(D.EstimationRMS_deg),...
 median(D.Ripple_Nm),'VariableNames',{'Method','Passed','Pass_pct','TimeMiss','ExtraMiss',...
 'CornersOf12','BoundaryOf2','TrueRMS_deg','EstimateRMS_deg','Ripple_Nm'});
end
S=vertcat(rows{:}); S.Above92=S.Pass_pct>92; A=vertcat(allCases{:});
end
function [T,trace]=runBatch(c,t,g,na,ng,mode,param)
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
F=[1 -h;0 1]; C=[1 0]; V=deg2rad(param(2))^2;
Q=diag([(h*deg2rad(param(1)))^2 0]);
covar=diag(deg2rad(param(3:4)).^2);
for k=1:numel(t)
 j=floor((k-1)/10)+1; a=na(j,:); p=ng(j,:);
 if useObserver && mod(k-1,10)==0
  if k>1, covar=F*covar*F'+Q; end
  Pminus=covar;
  L=Pminus*C'/(C*Pminus*C'+V);
  A=eye(2)-L*C;
  Pplus=A*Pminus*A'+L*V*L';
  covar=Pplus;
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
