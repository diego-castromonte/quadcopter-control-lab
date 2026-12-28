%% Run main first, then compare_controllers from the project root.
% Uses the existing logged signals. No edits to either Simulink model.
assert(exist('A_obs','var') && exist('project_root','var'),'Run main first.');
refs = [roll_des pitch_des yaw_des];
tauStep = [dist_roll dist_pitch dist_yaw];
assert(all(refs~=0) && dist_time>0 && sim_time>dist_time,'Need nonzero references and an interior step time.');
folder = fullfile(project_root,'RESULTS',['compare_' char(datetime('now','Format','yyyyMMdd_HHmmss_SSS'))]);
mkdir(folder);
models = {'Quadcopter_PID','Quadcopter_StateFeedback'};
labels = ["PID","StateFeedback"];
axesNames = ["roll","pitch","yaw"];
runs = cell(2,2);
% Column 1 is a clean tracking run. Column 2 includes the torque step.
for j=1:2
    for scenario=1:2
        job = Simulink.SimulationInput(models{j});
        job = job.setModelParameter('StopTime',num2str(sim_time,16),'MaxStep','0.001');
        for k=1:3
            job = job.setVariable(char("dist_"+axesNames(k)),(scenario-1)*tauStep(k));
            job = job.setVariable(char(axesNames(k)+"_des"),refs(k));
        end
        job = job.setVariable('dist_time',dist_time);
        runs{j,scenario}=sim(job);
        logs=runs{j,scenario}.logsout;
        for k=1:3
            refLog=logs.getElement(char(axesNames(k)+"_des")).Values;
            dLog=logs.getElement(char("dist_"+axesNames(k))).Values;
            assert(all(abs(refLog.Data(:)-refs(k))<1e-8),'Reference mismatch in %s',models{j});
            assert(abs(dLog.Data(1))<1e-8 && abs(dLog.Data(end)-(scenario-1)*tauStep(k))<1e-8,...
                'Unexpected disturbance in %s. Check Step blocks.',models{j});
            onset=find(abs(dLog.Data(:))>1e-8,1);
            if ~isempty(onset)
                assert(abs(dLog.Time(onset)-dist_time)<0.0011,'Check disturbance timing.');
            end
        end
    end
end
save(fullfile(folder,'runs.mat'),'runs','models','refs','tauStep','dist_time','sim_time','K','N','L','A_obs','F_hover');
%% Compare with the same tracking band as the original PID analysis
metrics=nan(6,8);
for k=1:3
    key=char(axesNames(k));
    target=refs(k);
    band=0.02*abs(target);
    for j=1:2
        nominal=runs{j,1}.logsout.getElement(key).Values;
        disturbed=runs{j,2}.logsout.getElement(key).Values;
        t=disturbed.Time(:); angle=disturbed.Data(:);
        before=t<dist_time; after=~before;
        early=stepinfo(angle(before),t(before),target);
        clean=stepinfo(nominal.Data(:),nominal.Time(:),target);
        err=abs(angle(after)-target); elapsed=t(after)-dist_time;
        last=find(err>band,1,'last');
        recovery=NaN;
        if isempty(last)
            recovery=0;
        elseif last<numel(err)
            recovery=elapsed(last+1);
        end
        % Separate the torque-step effect from the remaining tracking transient.
        [tn,ix]=unique(nominal.Time(:),'last');
        baseline=interp1(tn,nominal.Data(ix),t(after),'linear');
        effect=angle(after)-baseline;
        metrics(2*k-2+j,:)=[early.RiseTime early.SettlingTime early.Overshoot ...
            clean.SettlingTime max(err) recovery err(end) max(abs(effect))];
    end
end
comparison=array2table(metrics,'VariableNames',{'Rise_s','SettlePreStep_s','OvershootPreStep_pct',...
    'SettleClean_s','PeakPostError_rad','Recovery_s','FinalAbsError_rad','PeakStepEffect_rad'});
comparison=addvars(comparison,repelem(axesNames(:),2),repmat(labels(:),3,1),...
    'Before',1,'NewVariableNames',{'Axis','Controller'});
disp(comparison)
writetable(comparison,fullfile(folder,'comparison.csv'));
%% Signed observer errors and steady prediction for a constant torque
% Near rest, e_dot = A_obs*e + [0;0;0;J^-1*tau;zeros(4,1)].
prediction=-(A_obs\[zeros(3,1);tauStep(:)./[Jx;Jy;Jz];zeros(4,1)]);
finalSigned=zeros(10,2);
for scenario=1:2
    logs=runs{2,scenario}.logsout;
    estimates=logs.getElement('x_hat').Values;
    measurements=logs.getElement('y_measured').Values;
    ts=estimates.Time(:);
    assert(isequal(ts,measurements.Time(:)),'Check observer time alignment.');
    truth=squeeze(measurements.Data);
    for m=1:4
        thrust=logs.getElement(sprintf('F%d_actual',m)).Values;
        assert(isequal(ts,thrust.Time(:)),'Check motor time alignment.');
        truth(:,6+m)=thrust.Data(:)-F_hover;
    end
    errors=truth-squeeze(estimates.Data);
    finalSigned(:,scenario)=errors(end,:)';
    if scenario==2
        rmsDist=sqrt(trapz(ts,errors.^2,1)/(ts(end)-ts(1)))';
    end
end
state=["roll";"pitch";"yaw";"p";"q";"r";"F1";"F2";"F3";"F4"];
observer=table(state,finalSigned(:,1),finalSigned(:,2),prediction,rmsDist,...
    'VariableNames',{'State','CleanFinal','DisturbedFinal','PredictedSteady','DisturbedRMSE'});
disp(observer)
writetable(observer,fullfile(folder,'observer.csv'));
fprintf('Results saved in %s\n',folder);
%% Overlay tracking and disturbance-induced changes
figCompare=figure('Name','Controller comparison','Color','w','Position',[50 50 1150 780]);
tiledlayout(3,2,'TileSpacing','compact');
for k=1:3
    key=char(axesNames(k));
    ax1=nexttile; hold(ax1,'on'); grid(ax1,'on');
    ax2=nexttile; hold(ax2,'on'); grid(ax2,'on');
    for j=1:2
        a=runs{j,1}.logsout.getElement(key).Values;
        b=runs{j,2}.logsout.getElement(key).Values;
        [tn,ix]=unique(a.Time(:),'last');
        mask=b.Time(:)>=dist_time;
        plot(ax1,b.Time,b.Data,'LineWidth',1.5);
        plot(ax2,b.Time(mask)-dist_time,b.Data(mask)-interp1(tn,a.Data(ix),b.Time(mask)),...
            'LineWidth',1.5);
    end
    yline(ax1,refs(k),'--'); xline(ax1,dist_time,':');
    yline(ax2,0,':'); ylabel(ax1,[key ' (rad)']); ylabel(ax2,[key ' change (rad)']);
    if k==1
        title(ax1,'Tracking with disturbance'); title(ax2,'Disturbed minus clean response');
        legend(ax1,'PID','State feedback','Reference','Torque step','Location','best');
    end
    if k==3
        xlabel(ax1,'Time (s)'); xlabel(ax2,'Time after torque step (s)');
    end
end
drawnow;
print(figCompare,fullfile(folder,'comparison.png'),'-dpng','-r300');
