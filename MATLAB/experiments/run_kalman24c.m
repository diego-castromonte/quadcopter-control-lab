function R = run_kalman24c()
% 24C: standalone, open-loop roll estimator. Run R24C = run_kalman24c;
% Exactly 800 predictions and corrections. Initial prior at t=0.
% State order: angle (rad), rate (rad/s), motor torque (Nm), bias (rad/s).
h=.01; N=800; t=(0:N)'*h;
A=[0 1 0 0;0 -.75 50 0;0 0 -20 0;0 0 0 0];
B=[0;0;20;0]; C=[1 0 0 0;0 1 0 1];
M=expm([A B;zeros(1,5)]*h); F=M(1:4,1:4); G=M(1:4,5);
P0=diag([deg2rad(.1) deg2rad(.5) .01 deg2rad(.5/sqrt(1000))].^2);
Q=diag([deg2rad(.001) deg2rad(.05) .002 deg2rad(.0001)].^2);
V=diag(deg2rad([.1 .5]).^2); % measurement covariance R in the notes
% Replay the hand-worked example separately from simulated measurements.
[x1,P1,L1,prior]=step(zeros(4,1),P0,.1,deg2rad([.05;.4]),F,G,C,Q,V);
reduction=100*(1-diag(P1)./diag(prior));
assert(max(abs(reduction-[50.104;55.805;11.155;.044208]))<.002,'Check manual example.');
R.manual=struct('xUpdated',x1,'Pupdated',P1,'K',L1,'varianceReduction_pct',reduction);
disp('Manual example: variance reductions (%)'); disp(reduction')
% Opposing torque pulses limit accumulated roll. u(k) acts from t(k) to t(k+1).
u=zeros(N,1); u(1:15)=.1; u(16:30)=-.1;
u(301:315)=-.1; u(316:330)=.1;
s=RandStream('mt19937ar','Seed',2403);
noise=diag(deg2rad([.1 .5]))*randn(s,2,N);
X=zeros(4,N+1); X(4,1)=deg2rad(.5/sqrt(1000)); % one residual bias std
H=zeros(4,N+1); Y=zeros(2,N); P=zeros(4,4,N+1); P(:,:,1)=P0;
K=zeros(4,2,N); sd=zeros(4,N+1); sd(:,1)=sqrt(diag(P0));
% Truth uses nominal dynamics and constant residual bias. Q describes
% filter assumptions only. Only u and the two readings enter the filter.
for k=1:N
 X(:,k+1)=F*X(:,k)+G*u(k);
 Y(:,k)=C*X(:,k+1)+noise(:,k);
 [H(:,k+1),P(:,:,k+1),K(:,:,k)]=step(H(:,k),P(:,:,k),u(k),Y(:,k),F,G,C,Q,V);
 sd(:,k+1)=sqrt(diag(P(:,:,k+1)));
end
assert(all(isfinite(H(:))) && all(isfinite(sd(:))) && isreal(sd));
scale=[180/pi;180/pi;1;180/pi];
truth=X.*scale; estimate=H.*scale; sensor=rad2deg(Y);
err=estimate(:,2:end)-truth(:,2:end);
rmsEst=sqrt(mean(err.^2,2));
rmsRaw=[sqrt(mean((sensor-truth(1:2,2:end)).^2,2));NaN;NaN];
names=["Roll (deg)";"Rate (deg/s)";"Torque (N m)";"Gyro bias (deg/s)"];
R.summary=table(names,rmsRaw,rmsEst,'VariableNames',{'State','SensorRMSE','EstimateRMSE'});
disp(R.summary); disp('NaN means no direct sensor. Rate errors include residual gyro bias.')
R.t=t; R.u=u; R.xTrue=X; R.xHat=H; R.y=Y; R.K=K; R.P=P;
R.Ad=F; R.Bd=G; R.Cd=C; R.Q=Q; R.R=V; R.seed=2403;
if evalin('base','exist(''project_root'',''var'')'), root=evalin('base','project_root'); else, root=pwd; end
folder=fullfile(root,'RESULTS',['roll24c_' char(datetime('now','Format','yyyyMMdd_HHmmss_SSS'))]);
mkdir(folder); R.folder=folder;
save(fullfile(folder,'kalman24c.mat'),'R');
writetable(R.summary,fullfile(folder,'summary.csv'));
fprintf('Saved to %s\n',folder)
f=figure('Name','24C | Roll estimation','Position',[100 100 1050 680]);
tiledlayout(2,2)
for i=1:4
 nexttile; hold on
 if i<=2
  plot(t(2:end),sensor(i,:),'.','Color',[.6 .65 .7],'DisplayName','Sensor');
 elseif i==3
  stairs(t,[u;0],':','DisplayName','Requested');
 end
 plot(t,truth(i,:),'LineWidth',1.8,'DisplayName','True');
 plot(t,estimate(i,:),'--','LineWidth',1.3,'DisplayName','Estimated');
 grid on; xlabel('Time (s)'); ylabel(names(i)); legend('Location','best')
end
exportgraphics(f,fullfile(folder,'states.png'));
f=figure('Name','24C | Gain and uncertainty','Position',[100 60 1060 850]);
tiledlayout(4,3,'TileSpacing','compact')
for i=1:4
 for j=1:2
  nexttile; plot(t(2:end),squeeze(K(i,j,:))); grid on
  title(sprintf('K(%d,%d)',i,j)); if i==4, xlabel('Time (s)'); end
 end
 nexttile; plot(t,sd(i,:)*scale(i)); grid on; title("1 sigma | "+names(i));
 if i==4, xlabel('Time (s)'); end
end
exportgraphics(f,fullfile(folder,'gain_uncertainty.png'));
end

function [x,P,L,Pminus]=step(x,P,u,y,F,G,C,Q,V)
xminus=F*x+G*u;
Pminus=F*P*F'+Q;
S=C*Pminus*C'+V;
L=(Pminus*C')/S;
x=xminus+L*(y-C*xminus);
D=eye(4)-L*C;
P=D*Pminus*D'+L*V*L';
P=(P+P')/2;
end
