function R = compare_three_axis
% Experiment 13. Run main first, then R13 = compare_three_axis;
% Matched PID family comparison. No gains or models are saved over.
root = evalin('base','project_root');
assert(evalin('base','use_optimized'),'Run main with optimized gains enabled.');
data = load(fullfile(root,'RESULTS','Optimized_Roll_Gains.mat'),'OptimizedGains');
keys = {'Kp_roll_angle','Ki_roll_angle','Kd_roll_angle','Kaw_roll_angle',...
        'Tf_roll_angle','Kp_roll_rate','Ki_roll_rate','Kaw_roll'};
g = data.OptimizedGains{'Candidate',keys};
assert(all(isfinite(g)) && g(3)>0 && g(5)>0,'Expected the Experiment 11 D-on candidate.');
fprintf('Saved outer roll Kd = %.8g. Experiment 11 used approximately 0.026225.\n',g(3));
orig = load(fullfile(root,'RESULTS','Optimized_Controllers.mat'),'R');
pid = orig.R.PID.selected;
fixed = fieldnames(pid);
c = orig.R.settings;
models = ["Quadcopter_PID","Quadcopter_PIDPI_AW","Quadcopter_PIDPI_AW"];
names = ["PID","D_on","D_off"];
for mdl = unique(models)
    file = fullfile(root,'SIMULINK',char(mdl+".slx"));
    assert(isfile(file),'Missing %s',file);
    load_system(file);
    assert(strcmpi(get_param(char(mdl),'FileName'),file),'Wrong project copy of %s',mdl);
    assert(strcmp(get_param(char(mdl),'Dirty'),'off'),'Save %s before testing.',mdl);
end
axes = ["roll","pitch","yaw"]; rates = ["p","q","r"];
targets = [.50 .30 .20; -.38 .23 -.16];
torques = [-.01 -.01 -.01; .012 -.008 .009];
tests = ["Clean","Torque","Cap","CapTorque"];
limits = [c.F_max c.F_max 6 6];
td = 2; t = (0:8000)'*.001; post = t>=td;
folder = fullfile(root,'RESULTS',['three_axis_' char(datetime('now','Format','yyyyMMdd_HHmmss_SSS'))]);
mkdir(folder);
details = table(); runs = table();
for k=1:3
    job = Simulink.SimulationInput(char(models(k)));
    job = job.setModelParameter('MaxStep','0.001','StopTime','8',...
        'SignalLogging','on','SignalLoggingName','logsout');
    for f=1:numel(fixed)
        job = job.setVariable(fixed{f},pid.(fixed{f}));
    end
    if k>1
        values=g;
        if k==3, values(3)=0; end
        for f=1:numel(keys)
            job = job.setVariable(keys{f},values(f));
        end
    end
    job=job.setVariable('dist_time',td);
    for i=1:2
        ref=targets(i,:);
        for j=1:4
            disturbed=mod(j,2)==0;
            tau=torques(i,:)*double(disturbed);
            job=job.setVariable('F_max',limits(j));
            for a=1:3
                job=job.setVariable(char(axes(a)+"_des"),ref(a));
                job=job.setVariable(char("dist_"+axes(a)),tau(a));
            end
            fprintf('%02d/24 | %s | maneuver %d | %s\n',8*(k-1)+4*(i-1)+j,names(k),i,tests(j));
            out=sim(job); L=out.logsout;
            y=zeros(numel(t),3); w=y;
            for a=1:3
                y(:,a)=sample13(L,axes(a),t);
                w(:,a)=sample13(L,rates(a),t);
                target=sample13(L,axes(a)+"_des",t);
                d=sample13(L,"dist_"+axes(a),t);
                assert(max(abs(target-ref(a)))<1e-6,'Check target for %s.',axes(a));
                assert(max(abs(d(t<td-.002)))<1e-6 && max(abs(d(t>td+.002)-tau(a)))<1e-6,...
                    'Check torque step on %s.',axes(a));
            end
            clipped=zeros(numel(t),4); cmd=clipped;
            for m=1:4
                cmd(:,m)=sample13(L,sprintf('F%d_cmd',m),t);
                clipped(:,m)=sample13(L,sprintf('F%d_sat',m),t);
            end
            assert(max(clipped,[],'all')<=limits(j)+1e-6 && min(clipped,[],'all')>=c.F_min-1e-6,...
                'Check motor cap.');
            count=sum(cmd>limits(j)+1e-8 | cmd<c.F_min-1e-8,2);
            sat=trapz(t,count); satAfter=trapz(t(post),count(post));
            effort=sqrt(mean((cmd-c.F_hover).^2,'all'));
            if ~disturbed, clean=y; end
            err=abs(y-ref);
            gap=rad2deg(max(abs(y(post,:)-clean(post,:)),[],1));
            if ~disturbed, gap(:)=NaN; end
            iae=trapz(t,err);
            avgPct=100*mean(iae./(8*abs(ref)));
            row=table(names(k),i,tests(j),avgPct,sat,satAfter,effort,...
                'VariableNames',{'Controller','Maneuver','Test','MeanError_pct','SatMotor_s','SatAfter_s','CmdRMS_N'});
            runs=[runs;row]; %#ok<AGROW>
            for a=1:3
                settling=NaN; os=NaN; recovery=NaN;
                if disturbed
                    recovery=stay13(t(post)-td,err(post,a),.02*abs(ref(a)));
                else
                    settling=stay13(t,err(:,a),.02*abs(ref(a)));
                    os=100*max(0,max(y(:,a)/ref(a))-1);
                end
                r=table(names(k),i,tests(j),axes(a),ref(a),settling,os,iae(a),...
                    gap(a),recovery,max(abs(w(:,a))),rad2deg(err(end,a)),...
                    'VariableNames',{'Controller','Maneuver','Test','Axis','Target_rad',...
                    'Settling_s','OS_pct','IAE_rad_s','TorqueGap_deg','Recovery_s','PeakRate_rad_s','FinalAbs_deg'});
                details=[details;r]; %#ok<AGROW>
            end
        end
    end
end
summary=table();
for k=1:3
    rows=details.Controller==names(k);
    calm=rows & ismember(details.Test,["Clean","Cap"]);
    pushed=rows & ~calm;
    rr=runs.Controller==names(k);
    misses=sum(isnan(details.Settling_s(calm)))+sum(isnan(details.Recovery_s(pushed)));
    z=table(names(k),mean(runs.MeanError_pct(rr)),max(details.OS_pct(calm)),...
        max(details.TorqueGap_deg(pushed)),mean(runs.SatMotor_s(rr & runs.Test=="CapTorque")),misses,...
        'VariableNames',{'Controller','AvgError_pct','WorstOS_pct','WorstTorqueGap_deg','CapTorqueSat_s','Misses'});
    summary=[summary;z]; %#ok<AGROW>
end
R=struct('summary',summary,'details',details,'runs',runs,'folder',folder,...
    'gains',data.OptimizedGains,'targets',targets,'torques',torques,'baseline',pid);
save(fullfile(folder,'three_axis.mat'),'R');
writetable(details,fullfile(folder,'axes.csv'));
writetable(runs,fullfile(folder,'runs.csv'));
writetable(summary,fullfile(folder,'summary.csv'));
disp(summary)
fprintf('Results saved to %s\n',folder);
end

function v=sample13(L,name,t)

s = L.getElement(char(name)).Values;

[time,idx] = unique(s.Time(:),'last');
x = s.Data(:);

assert(numel(x)==numel(s.Time),...
    'Expected scalar signal for %s.',name);

if endsWith(string(name),"_des") && numel(time)==1

    v = repmat(x(idx(1)),size(t));

elseif startsWith(string(name),"dist_")

    if numel(time)==1
        v = repmat(x(idx(1)),size(t));
    else
        v = interp1(time,x(idx),t,'previous','extrap');
    end

else

    assert(time(1)<=1e-8 && time(end)>=t(end)-1e-8,...
        'Incomplete signal for %s.',name);

    v = interp1(time,x(idx),...
        min(max(t,time(1)),time(end)),'linear');

end

assert(all(isfinite(v)),...
    'Nonfinite samples in %s.',name);

end

function s=stay13(t,e,band)
last=find(e>band,1,'last');
if isempty(last)
    s=0;
elseif last==numel(t)
    s=NaN;
else
    s=t(last+1);
end
end
