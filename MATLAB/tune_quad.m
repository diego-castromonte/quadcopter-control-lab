function R = tune_quad(budget,whichModel)
% Run main, then R = tune_quad(20). Optional second input "SF" or "PID".
% Budget is per controller. Zero runs only baseline checks.
% SimulationInput overrides expire after each simulation. No model edits.
if nargin<1, budget=20; end
if nargin<2, whichModel="both"; end
validateattributes(budget,{'numeric'},{'scalar','integer','finite','nonnegative'});
assert(budget==0 || budget>=5,'Use 0 or at least 5 evaluations.');
if budget>0, assert(exist('bayesopt','file')~=0,'Requires Statistics and Machine Learning Toolbox.'); end
tags=["SF","PID"];
if ~strcmpi(whichModel,"both"), tags=tags(strcmpi(tags,whichModel)); end
assert(~isempty(tags),'Use SF, PID or both.');
for key=["project_root","sim_time","dist_time","F_hover","F_min","F_max",...
        "roll_des","pitch_des","yaw_des","dist_roll","dist_pitch","dist_yaw"]
    c.(key)=evalin('base',char(key));
end
c.ref=[c.roll_des c.pitch_des c.yaw_des];
c.tau=[c.dist_roll c.dist_pitch c.dist_yaw];
assert(all(abs(c.ref)>1e-5) && any(c.tau~=0) && c.F_hover<6 && c.F_max>6);
assert(c.sim_time>c.dist_time+1 && c.dist_time>0);
R.folder=fullfile(c.project_root,'RESULTS',['quad_' char(datetime('now','Format','yyyyMMdd_HHmmss_SSS'))]);
mkdir(R.folder);
fprintf('Results folder: %s\n',R.folder);
old=rng; cleanup=onCleanup(@()rng(old)); %#ok<NASGU>
R.settings=c;
for tag=tags
    rng(27,'twister');
    R.(tag)=searchOne(tag,c,budget,R.folder);
    save(fullfile(R.folder,'tuning.mat'),'R');
end
if numel(tags)==2
    R.comparison=[R.SF.selectedMetrics;R.PID.selectedMetrics];
    writetable(R.comparison,fullfile(R.folder,'comparison.csv'));
    disp(R.comparison(:,{'Model','Test','Axis','Rise_s','Settling_s','OS_pct','IAE','PeakRate','Final_rad'}))
end
save(fullfile(R.folder,'tuning.mat'),'R');
end

function out=searchOne(tag,c,budget,folder)
sf=tag=="SF";
if sf
    mdl='Quadcopter_EnhancedSF';
    A=evalin('base','A_int'); B=evalin('base','B_int');
    for key=["Kx_int","Ki_int","Kaw_sf","ref_rate_limit","N"]
        base.(key)=evalin('base',char(key));
    end
    keys=["Damping","NaturalFrequency","FastPoleMagnitude","IntegralPoleMagnitude","AWgain","Slew"];
    bounds=[.70 .995;4.5 8.5;16 32;1.2 4;.25 4;.4 .95];
    originalPoles=eig(A-B*[base.Kx_int base.Ki_int]);
    assert(all(real(originalPoles)<0),'Baseline augmented poles are unstable.');
else
    mdl='Quadcopter_PID';
    keys=["AngleRP","AngleYaw","RateP_RP","RateP_Yaw","RateI","AWgain"];
    bounds=[.7 1.6;.7 1.6;.65 1.6;.65 1.6;.5 2;.25 4];
    originalPoles=[];
end
load_system(mdl);
if sf
    usage=Simulink.findVars(mdl);
    missing=setdiff(string(fieldnames(base)),string({usage.Name}));
    if ~isempty(missing), error('Check enhanced model variables: %s',strjoin(missing,', ')); end
else
    % Match common gain naming orders, e.g. Kp_roll_angle or Kp_angle_roll.
    usage=Simulink.findVars(mdl);
    names=unique(string({usage.Name}));
    groups=repmat({strings(0,1)},1,6);
    for key=names(:).'
        s=lower(erase(key,"_"));
        if ~any(contains(s,["roll","pitch","yaw"])), continue; end
        if startsWith(s,"kaw"), g=6;
        elseif startsWith(s,"kp") && contains(s,"angle"), g=1+contains(s,"yaw");
        elseif startsWith(s,"kp") && contains(s,"rate"), g=3+contains(s,"yaw");
        elseif startsWith(s,"ki") && contains(s,"rate"), g=5;
        else, continue
        end
        if ~isvarname(char(key)) || ~evalin('base',sprintf('exist(''%s'',''var'')',key)), continue; end
        v=evalin('base',char(key));
        if ~isnumeric(v) || ~isscalar(v) || ~isfinite(v) || v==0, continue; end
        groups{g}(end+1,1)=key;
        base.(key)=v;
    end
    for j=1:6
        fprintf('%s scales %s\n',keys(j),strjoin(string(groups{j}),', '));
    end
    assert(all(cellfun(@numel,groups)==[2 1 2 1 3 3]),...
        'PID gain mapping incomplete. Check the listed variables against your PID blocks. SF results are saved separately.');
end
fprintf('\n%s baseline checks\n',tag);
[bscore,bmetrics]=assess(mdl,c,base,1:3);
assert(any(bmetrics.SatMotor_s(bmetrics.Test=="Stress")>0),'No clipping in 6 N baseline. Check F_max.');
disp(bmetrics(:,{'Test','Axis','Rise_s','Settling_s','OS_pct','PeakRate','SatMotor_s'}))
best=bscore; winner=base; point=table(); winMetrics=bmetrics;
desired=[]; actual=originalPoles; hist=table(); count=0; valid=0;
if budget>0
    vars=optimizableVariable(char(keys(1)),bounds(1,:));
    for j=2:6
        vars(j)=optimizableVariable(char(keys(j)),bounds(j,:)); %#ok<AGROW>
    end
    search=bayesopt(@trial,vars,'MaxObjectiveEvaluations',budget,...
        'IsObjectiveDeterministic',true,'UseParallel',false,'PlotFcn',[],...
        'Verbose',0,'AcquisitionFunctionName','expected-improvement-plus'); %#ok<NASGU>
    assert(valid>0,'All trials failed. See trials CSV.');
end
% Freeze winner before testing the reversed maneuver and alternate thrust cap.
[~,btest,bc]=assess(mdl,c,base,4:5);
wtest=btest; wc=bc;
if best<bscore
    try
        [~,wtest,wc]=assess(mdl,c,winner,4:5);
    catch ex
        warning('Validation failed: %s',ex.message);
        wc=[Inf;Inf]; wtest=btest([],:);
    end
end
passed=best<bscore && all(wc<=bc+1e-9);
scores=table(["Training";"Reversed";"Alternate cap"],[bscore;bc],[best;wc],...
    'VariableNames',{'Test','Original','Candidate'});
scores.Improvement_pct=100*(scores.Original-scores.Candidate)./max(scores.Original,eps);
out=struct;
out.baseline=base; out.candidate=point; out.candidateGains=winner;
out.originalPoles=originalPoles; out.candidateDesiredPoles=desired;
out.candidateActualPoles=actual; out.passed=passed; out.scores=scores;
out.trials=hist; out.baselineMetrics=[bmetrics;btest]; out.candidateMetrics=[winMetrics;wtest];
out.selected=base; out.selectedMetrics=out.baselineMetrics; out.selectedPoles=originalPoles;
if passed
    out.selected=winner; out.selectedMetrics=out.candidateMetrics; out.selectedPoles=actual;
end
disp(scores)
if ~isempty(point), disp(point); end
if sf, disp('Selected augmented poles'); disp(out.selectedPoles); end
fprintf('%s candidate accepted: %d\n',tag,passed);
writetable(scores,fullfile(folder,tag+"_scores.csv"));
writetable(out.selectedMetrics,fullfile(folder,tag+"_selected.csv"));
save(fullfile(folder,tag+"_results.mat"),'out');

    function cost=trial(x)
        count=count+1; status="OK";
        try
            gains=base; poles=[]; lambda=[];
            if sf
                z=x.Damping; w=x.NaturalFrequency;
                p=w*(-z+1i*sqrt(1-z^2));
                poles=[repmat([p conj(p)],1,3),-x.FastPoleMagnitude*ones(1,4),...
                    -x.IntegralPoleMagnitude*ones(1,3)];
                fullK=place(A,B,poles);
                lambda=eig(A-B*fullK);
                assert(all(real(lambda)<0),'Unstable augmented poles.');
                gains.Kx_int=fullK(:,1:10);
                gains.Ki_int=fullK(:,11:13);
                gains.Kaw_sf=-x.AWgain*pinv(gains.Ki_int);
                gains.ref_rate_limit=x.Slew;
                % Keep the existing reference feedforward N and observer fixed.
            else
                for ii=1:6
                    for nm=groups{ii}(:).'
                        gains.(nm)=base.(nm)*x{1,ii};
                    end
                end
            end
            [cost,m]=assess(mdl,c,gains,1:3);
            valid=valid+1;
            if cost<best
                best=cost; point=x; winner=gains; winMetrics=m;
                desired=poles; actual=lambda;
            end
        catch err
            status=string(err.message); cost=1e6;
            fprintf('Rejected: %s\n',status);
        end
        row=[x table(cost,status,'VariableNames',{'Score','Status'})];
        if count==1, hist=row; else, hist=[hist;row]; end
        writetable(hist,fullfile(folder,tag+"_trials.csv"));
        fprintf('%s %d/%d score %.4f best %.4f\n',tag,count,budget,cost,best);
    end
end

function [score,M,costs]=assess(mdl,c,gains,indices)
labels=["Clean","Nominal","Stress","Reversed","Alternate cap"];
caps=[c.F_max c.F_max 6 c.F_max 6.25];
ax=["roll","pitch","yaw"]; rates=["p","q","r"];
sf=strcmp(mdl,'Quadcopter_EnhancedSF');
costs=zeros(numel(indices),1); M=table();
for h=1:numel(indices)
    id=indices(h); lim=caps(id); ref=c.ref; tau=c.tau;
    if id==1, tau=zeros(1,3); end
    if id==4, ref=ref.*[-.7 .8 -1]; tau=tau.*[-1 0 -1]; end
    if id==5, ref=ref.*[.8 -1 .9]; tau=-tau; end
    job=Simulink.SimulationInput(mdl);
    job=job.setModelParameter('MaxStep','0.001','StopTime',num2str(c.sim_time,16));
    job=job.setVariable('F_max',lim);
    for key=string(fieldnames(gains)).'
        job=job.setVariable(char(key),gains.(key));
    end
    for j=1:3
        job=job.setVariable(char(ax(j)+"_des"),ref(j));
        job=job.setVariable(char("dist_"+ax(j)),tau(j));
    end
    simout=sim(job); logs=simout.logsout;
    if sf
        [tm,u]=trace(logs,'u_cmd',4);
        [to,obs]=trace(logs,'delta_u_sat',4);
        assert(isequal(tm,to),'Check observer time grid.');
    end
    satsec=0; energy=0; clip=0;
    for k=1:4
        if sf, cmd=u(:,k);
        else, [tm,cmd]=trace(logs,sprintf('F%d_cmd',k),1); end
        [ts,sat]=trace(logs,sprintf('F%d_sat',k),1);
        assert(isequal(tm,ts) && max(abs(sat-min(lim,max(c.F_min,cmd))))<1e-6,'Check motor saturation limits.');
        if sf, assert(max(abs(obs(:,k)+c.F_hover-sat))<1e-6,'Check observer input saturation.'); end
        satsec=satsec+trapz(tm,double(abs(cmd-sat)>1e-8));
        energy=energy+trapz(tm,(cmd-c.F_hover).^2);
        clip=clip+trapz(tm,abs(cmd-sat));
    end
    rmsN=sqrt(energy/(4*c.sim_time));
    V=nan(3,8); loss=zeros(3,1);
    for j=1:3
        [t,y]=trace(logs,ax(j),1);
        [~,r]=trace(logs,ax(j)+"_des",1);
        [td,d]=trace(logs,"dist_"+ax(j),1);
        [~,v]=trace(logs,rates(j),1);
        assert(t(end)>=c.sim_time-1e-6 && max(abs(r-ref(j)))<1e-7,'Check duration or desired angles.');
        assert(any(td>c.dist_time+1e-7) && all(abs(d(td<c.dist_time-1e-7))<1e-7) && ...
            all(abs(d(td>c.dist_time+1e-7)-tau(j))<1e-7),'Check disturbance timing and magnitude.');
        f=y/ref(j); e=abs(y-ref(j)); a=abs(ref(j)); peak=max(abs(v));
        iae=trapz(t,e); final=e(end);
        % Engineering preferences, adjustable. Peak rate is a soft target.
        L=iae/a + 2*max(0,peak/.5-1)^2 + 5*final/a;
        V(j,4:6)=[iae peak final];
        if id==1
            i10=find(f>=.1,1); i90=find(f>=.9,1);
            rise=NaN; settle=NaN;
            if ~isempty(i90), rise=t(i90)-t(i10); end
            last=find(abs(1-f)>.02,1,'last');
            if isempty(last), settle=0;
            elseif last<numel(t), settle=t(last+1); end
            os=100*max(0,max(f)-1);
            V(j,1:3)=[rise settle os];
            if isnan(rise), rise=c.sim_time+1; end
            if isnan(settle), settle=c.sim_time+1; end
            L=L+.3*rise+.2*settle+os/20;
        else
            post=t>=c.dist_time; postpeak=max(e(post));
            os=100*max(0,max(f(~post))-1);
            V(j,3)=os; V(j,7)=postpeak;
            L=L+2*postpeak/a+os/20;
        end
        V(j,8)=L; loss(j)=L;
    end
    costs(h)=mean(loss)+.25*max(loss)+.25*rmsN/c.F_hover+...
        .5*satsec/(4*c.sim_time)+clip/(4*c.sim_time*c.F_hover);
    T=array2table(V,'VariableNames',{'Rise_s','Settling_s','OS_pct','IAE','PeakRate','Final_rad','PostPeak_rad','Loss'});
    T.Model=repmat(string(mdl),3,1); T.Test=repmat(labels(id),3,1); T.Axis=ax(:);
    T.SatMotor_s=repmat(satsec,3,1); T.CmdRMS_N=repmat(rmsN,3,1);
    if h==1, M=T; else, M=[M;T]; end %#ok<AGROW>
end
score=mean(costs);
assert(isfinite(score),'Invalid objective.');
end

function [t,x]=trace(logs,key,n)
s=logs.getElement(char(key)).Values;
t=s.Time(:); x=squeeze(s.Data);
if size(x,1)~=numel(t), x=x.'; end
assert(isequal(size(x),[numel(t),n]) && all(isfinite(x(:))),'Check signal %s.',key);
end
