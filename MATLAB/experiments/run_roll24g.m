function R=run_roll24g
% Run main first. Re-run this command to resume the same 24F study.
root=evalin('base','project_root');
d=dir(fullfile(root,'RESULTS','roll24f_*','roll24f.mat'));
[~,ord]=sort([d.datenum],'descend');
found=false;
for n=ord(:)'
 prior=fullfile(d(n).folder,d(n).name);
 s=load(prior,'R'); E=s.R;
 if height(E.summary)==64 && numel(E.config)==4, found=true; break; end
end
assert(found,'Need the completed roll24f.mat and its saved models.');
assert(abs(evalin('base','b_roll')-.015)<1e-8,'Check b_roll.');
[base,tag]=fileparts(fileparts(prior));
folder=fullfile(base,strrep(tag,'roll24f_','roll24g_v1_'));
if ~isfolder(folder), mkdir(folder); end
fprintf('24G output and checkpoints in %s\n',folder)
st=RandStream('mt19937ar','Seed',2407);
[J,T,A]=ndgrid([.016 .024],[.025 .1],[1 6 15]);
cases=[.024 .1 6.3; J(:) T(:) A(:); [.016 .025 1]+rand(st,500,3).*[.008 .075 14]];
% Reproduce the original 24F case 17 sensor history for the diagnostic.
st=RandStream('mt19937ar','Seed',2406);
ba=[.1 -.1 .1 -.1]; bg=[1 -1 1 -1];
na=deg2rad(.1*randn(st,8001,4)+ba-mean(.1*randn(st,1000,4)+ba,1));
ng=deg2rad(.5*randn(st,8001,4)+bg-mean(.5*randn(st,1000,4)+bg,1));
t=(0:8000)'*.001; rates=[500 1000]; rows=cell(2060,1); j=0;
cp=fullfile(folder,'checkpoint.mat');
if isfile(cp)
 old=load(cp); assert(isequal(old.cases,cases) && strcmp(old.prior,prior));
 rows=old.rows;
end
for hz=rates
 cfg=E.config([E.config.Hz]==hz);
 [~,name]=fileparts(cfg.model); src=fullfile(fileparts(prior),[name '.slx']);
 assert(isfile(src),'Missing %s',src);
 step=1000/hz; ts=t(1:step:end); N=numel(ts); tick=ts;
 tick(2:end)=tick(2:end)-1e-9;
 for matched=[1 0]
  % Matched observer gets exact plant parameters ONLY for the diagnostic.
  if matched, count=1; modes=1; else, count=513; modes=0:1; end
  nj=2+(count-1)*numel(modes); if ~matched, nj=nj+2; end
  if ~isempty(rows{j+nj}), j=j+nj; continue; end
  [~,uniqueName]=fileparts(tempname);
  mdl=['G24_' uniqueName]; dest=fullfile(folder,[mdl '.slx']);
  copyfile(src,dest); load_system(dest);
  guard=onCleanup(@()close_system(mdl,0));
  ws=get_param(mdl,'ModelWorkspace');
  F=cfg.F; G=cfg.G; Q=cfg.Q; V=cfg.V; P0=cfg.P0;
  C=[1 0 0 0;0 1 0 1];
  if matched
   B=[0 1 0 0 0;0 -.015/.024 1/.024 0 0;0 0 -10 0 10;zeros(2,5)];
   M=expm(B/hz); F=M(1:4,1:4); G=M(1:4,5);
   rt=sfroot; ch=rt.find('-isa','Stateflow.EMChart','Path',[mdl '/RollEstimator']);
   assert(numel(ch)==1); code=ch.Script;
   for key={'F','G'}
    if strcmp(key{1},'F'), val=F; else, val=G; end
    pat=['(?m)^' key{1} '=[^\r\n]*'];
    assert(numel(regexp(code,pat))==1,'Unexpected estimator script');
    code=regexprep(code,pat,[key{1} '=' mat2str(val,17) ';']);
   end
   ch.Script=code;
  end
  for ic=1:count
   c=cases(ic,:); ref=c(3);
   if ic==1
    group="Boundary"; stressList=0:1; noise=[na(:,4) ng(:,4)];
   else
    if ic<=13, group="Corner"; else, group="Random"; end
    stressList=1;
    st=RandStream('mt19937ar','Seed',240700+ic);
    % Constant offsets cancel during calibration. Retain finite calibration error.
    noise=deg2rad((randn(st,8001,2)-mean(randn(st,1000,2),1)).*[.1 .5]);
   end
   for stress=stressList
    ea=stress*noise(1:step:end,1); ep=stress*noise(1:step:end,2);
    for enabled=modes
     j=j+1; if ~isempty(rows{j}), continue; end
     if ic==1 || mod(j,10)==0
      fprintf('%d/2060 | %d Hz | %s | KF %d | matched %d\n',j,hz,char(group),enabled,matched);
     end
     assignin(ws,'Jx',c(1)); assignin(ws,'tau_m',c(2)); assignin(ws,'roll_des',deg2rad(ref));
     assignin(ws,'trialAngle',[tick ea]); assignin(ws,'trialGyro',[tick ep]);
   assignin(ws,'useKF24',enabled);
   out=sim(mdl,'ReturnWorkspaceOutputs','on'); L=out.logsout;
   y=rad2deg(trace(L,'trueAngle',t)); rate=trace(L,'trueGyro',ts);
   % Read discrete signals directly at their logged ticks.
   a=sampled(L,'SampleAngle',ts); p=sampled(L,'SampleRate',ts);
   u=sampled(L,'HeldTorque',ts); prev=sampled(L,'LastTorque',ts);
   assert(max(abs(prev-[0;u(1:end-1)]))<1e-8,'Torque delay mismatch.');
   y0=deg2rad(y(1:step:end));
   assert(max(abs(a-y0-ea))<1e-5 && max(abs(p-rate-ep))<1e-5,'Sensor schedule mismatch.');
   hat=zeros(N,4);
   % Match x=[roll; rate; motor torque; gyro bias], independent of port order.
   stateKeys={'HatAngle','HatRate','HatTorque','HatBias'};
   for k=1:4, hat(:,k)=sampled(L,stateKeys{k},ts); end
   % Independent replay of the estimator with the logged measurements.
   X=zeros(4,N); P=P0;
   for k=2:N
    xp=F*X(:,k-1)+G*u(k-1); pm=F*P*F'+Q;
    gain=(pm*C')/(C*pm*C'+V); D=eye(4)-gain*C;
    X(:,k)=xp+gain*([a(k);p(k)]-C*xp);
    P=D*pm*D'+gain*V*gain'; P=(P+P')/2;
   end
   err=abs(hat-X'); [gap,gapIndex]=max(err(:)); [sample,col]=ind2sub(size(err),gapIndex);
   assert(gap<1e-7,'KF mismatch for %s at %.3f s: logged %.12g, replay %.12g, gap %.3g.',...
    stateKeys{col},ts(sample),hat(sample,col),X(col,sample),gap);
   fb=[sampled(L,'FeedbackAngle',ts) sampled(L,'FeedbackRate',ts)];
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
   rows{j}=table(hz,ic,stress,enabled,ref,extra,settle,extra<=2 && settle<=3,rmsTail,...
    sqrt(mean(rad2deg(hat(:,1)-y0).^2)),sqrt(mean(rad2deg(hat(:,2)-rate).^2)),...
    max(abs(u)),clip,gap,'VariableNames',{'Hz','CaseID','Stress','KF','Target_deg','Extra_deg',...
    'Settling_s','Pass','TailRMS_deg','AngleEstRMSE_deg','RateEstRMSE_dps','PeakTorque_Nm','Clip_N','ReplayGap'});
   rows{j}.Group=group; rows{j}.Matched=matched;
   rows{j}.Jx=c(1); rows{j}.Tau_s=c(2);
   if ic==1 && ~matched
    H=E.summary; oldRow=H(H.Hz==hz & H.CaseID==17 & H.Stress==stress & H.KF==enabled,:);
    assert(height(oldRow)==1 && abs(extra-oldRow.Extra_deg)<.001 && ...
      abs(settle-oldRow.Settling_s)<.0021,'Case 17 differs from 24F.');
   end
   if mod(j,20)==0 || ic==1 || j==2060
    tmp=fullfile(folder,'pending.mat'); save(tmp,'rows','cases','prior'); movefile(tmp,cp,'f');
   end
    end
   end
  end
  clear guard
  delete(dest); % Only the temporary copy created for this batch
 end
end
assert(j==2060 && ~any(cellfun(@isempty,rows)));
D=vertcat(rows{:}); S=cell(4,1); k=0;
for hz=rates
 for on=0:1
  k=k+1; mask=D.Hz==hz & D.KF==on & D.Matched==0;
  x=D(mask & D.Group=="Random",:); corners=D(mask & D.Group=="Corner",:);
  assert(height(x)==500 && height(corners)==12);
  wins=sum(x.Pass); p=wins/500; z=1.96;
  center=(p+z^2/1000)/(1+z^2/500);
  half=z*sqrt(p*(1-p)/500+z^2/(4*500^2))/(1+z^2/500);
  S{k}=table(hz,on,wins,100*p,wins>460,100*(center-half),100*(center+half),...
    sum(corners.Pass),sum(x.Extra_deg>2),sum(x.Settling_s>3),sum(~isfinite(x.Settling_s)),...
    'VariableNames',{'Hz','KF','Passed','Pass_pct','Above92','Low95_pct','High95_pct',...
    'CornersOf12','ExtraMiss','TimeMiss','Unsettled'});
 end
end
R.folder=folder; R.trials=D; R.summary=vertcat(S{:});
R.boundary=D(D.Group=="Boundary",{'Hz','Stress','KF','Matched','Extra_deg','Settling_s','Pass','AngleEstRMSE_deg'});
R.prior=prior;
save(fullfile(folder,'roll24g.mat'),'R');
writetable(D,fullfile(folder,'trials.csv'));
writetable(R.summary,fullfile(folder,'summary.csv'));
writetable(R.boundary,fullfile(folder,'boundary.csv'));
disp(R.summary); disp(R.boundary)
fprintf('Max replay gap %g | Max clipping %g N\nSaved in %s\n',max(D.ReplayGap),max(D.Clip_N),folder)
end
function v=sampled(L,key,t)
sig=L.getElement(key).Values;
[tt,ii]=unique(sig.Time(:),'last');
assert(numel(tt)==numel(t) && max(abs(tt-t))<1e-8,'Timing mismatch for %s',key);
v=sig.Data(:); v=v(ii);
end
function v = trace(L,key,t)
s = L.getElement(key).Values;
[time,i] = unique(s.Time(:),'last');
values = s.Data(:);
assert(time(1)<=1e-8 && time(end)>=t(end)-1e-8,'Incomplete time span for %s',key);
t=min(max(t,time(1)),time(end));
v = interp1(time,values(i),t,'linear');
assert(all(isfinite(v)),'Incomplete signal: %s',key);
end

