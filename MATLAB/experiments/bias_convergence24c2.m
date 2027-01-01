function R=bias_convergence24c2()
% R24C2=bias_convergence24c2;  Standalone open-loop Experiment 24C.2
% Matched 120 s trajectories, independent seeds, same pulses as 24C.
h=.01; N=12000; t=(0:N)'*h;
A=[0 1 0 0;0 -.75 50 0;0 0 -20 0;0 0 0 0];
B=[0;0;20;0]; C=[1 0 0 0;0 1 0 1];
M=expm([A B;zeros(1,5)]*h); F=M(1:4,1:4); G=M(1:4,5);
P0=diag([deg2rad(.1) deg2rad(.5) .01 deg2rad(.5/sqrt(1000))].^2);
Q=diag([deg2rad(.001) deg2rad(.05) .002 deg2rad(.0001)].^2);
V=diag(deg2rad([.1 .5]).^2); % measurement covariance R in the notes
u=zeros(N,1); u(1:15)=.1; u(16:30)=-.1;
u(301:315)=-.1; u(316:330)=.1;
b=.5/sqrt(1000); seeds=2403:2502; ns=numel(seeds);
levels=[b 0 -b .05 -.05]; nb=numel(levels); ix=[800 3000 6000 12000];
% First eight seconds generated with the original array dimensions.
noise=zeros(2,ns,N);
for i=1:ns
 st=RandStream('mt19937ar','Seed',seeds(i));
 z=[randn(st,2,800) randn(st,2,N-800)];
 noise(:,i,:)=reshape(diag(deg2rad([.1 .5]))*z,2,1,N);
end
% Each block of ns columns has identical noise and a different true bias.
truth=deg2rad(repelem(levels,ns)); X=zeros(4,numel(truth)); X(4,:)=truth;
H=zeros(size(X)); P=P0; sig=zeros(N+1,1); sig(1)=b;
est=zeros(N+1,ns*nb); theory=zeros(N+1,nb); theory(1,:)=abs(levels);
mu=zeros(4,nb); mu(4,:)=-deg2rad(levels); W=zeros(4);
for k=1:N
 X=F*X+G*u(k);
 y=C*X+repmat(noise(:,:,k),1,nb);
 prior=F*H+G*u(k); M=F*P*F'+Q;
 L=(M*C')/(C*M*C'+V); D=eye(4)-L*C;
 H=prior+L*(y-C*prior);
 P=D*M*D'+L*V*L'; P=(P+P')/2;
 sig(k+1)=rad2deg(sqrt(P(4,4))); est(k+1,:)=rad2deg(H(4,:));
 % Actual error moments under fixed truth and measurement noise only.
 % Q is an estimator assumption as in 24C, not injected into the plant.
 mu=D*F*mu; W=D*F*W*F'*D'+L*V*L';
 theory(k+1,:)=rad2deg(sqrt(W(4,4)+mu(4,:).^2));
end
replay=sqrt(mean((est(2:801,1)-b).^2));
fprintf('Seed 2403 first 8 s RMSE %.9f deg/s (24C: 0.016600114)\n',replay);
if abs(replay-.0166001138701082)>1e-8
 warning('Original seed replay differs. Check MATLAB random stream settings.');
end
assert(all(isfinite(est(:))) && all(isfinite(sig)))
for j=1:nb
 Z=est(:,(j-1)*ns+(1:ns)); err=Z-levels(j);
 rmse(:,j)=sqrt(mean(err.^2,2)); %#ok<AGROW>
 avg(:,j)=mean(Z,2); %#ok<AGROW>
 q=ix(:)+1;
 rows{j}=table(t(q),repmat(levels(j),4,1),Z(q,1),avg(q,j),rmse(q,j),theory(q,j),sig(q),...
 'VariableNames',{'Time_s','True_dps','Seed2403_dps','MeanEstimate_dps','AcrossSeedRMSE_dps','ExpectedRMSE_dps','FilterSigma_dps'}); %#ok<AGROW>
end
R.summary=vertcat(rows{:}); R.baseline=rows{1}; R.t=t; R.seeds=seeds;
R.biasLevels_dps=levels; R.estimates_dps=est; R.rmse_dps=rmse; R.sigma_dps=sig;
R.expectedRMSE_dps=theory; R.replayRMSE_dps=replay; R.Q=Q; R.P0=P0; R.R=V;
disp('Original positive residual bias, endpoint comparisons in deg/s'); disp(R.baseline)
if evalin('base','exist(''project_root'',''var'')'), root=evalin('base','project_root'); else, root=pwd; end
folder=fullfile(root,'RESULTS',['bias24c2_' char(datetime('now','Format','yyyyMMdd_HHmmss_SSS'))]);
mkdir(folder); R.folder=folder;
save(fullfile(folder,'bias24c2.mat'),'R'); writetable(R.summary,fullfile(folder,'summary.csv'));
fig=figure('Name','24C.2 | Gyro bias convergence'); tiledlayout(2,1)
nexttile; plot(t,est(:,1),t,avg(:,1),'LineWidth',1.3); yline(b,'--'); grid on
ylabel('Bias (deg/s)'); legend('Original seed','100-seed mean','True bias','Location','best')
nexttile; plot(t,rmse(:,1),t,theory(:,1),'--',t,sig,':','LineWidth',1.5); grid on
xlabel('Time (s)'); ylabel('Error or uncertainty (deg/s)');
legend('Across-seed RMSE','Expected RMSE','Filter 1 sigma','Location','best')
exportgraphics(fig,fullfile(folder,'bias.png')); fprintf('Saved to %s\n',folder)
end
