function report = final_quad_comparison
% Run main with use_optimized = true first. No model changes or retuning.
assert(evalin('base','use_optimized'),'Enable optimized gains and run main.');
root=evalin('base','project_root');
s=load(fullfile(root,'RESULTS','Optimized_Controllers.mat'),'R');
T=s.R.comparison; c=s.R.settings;
for tag=["PID","SF"]
    gains=s.R.(tag).selected;
    for key=string(fieldnames(gains)).'
        assert(isequaln(evalin('base',char(key)),gains.(key)),...
            'Workspace value %s differs from selected gain. Run main.',key);
    end
end
models=["Quadcopter_PID","Quadcopter_EnhancedSF"];
tests=["Clean","Nominal","Stress"];
cap=[c.F_max c.F_max 6];
axesNames=["roll","pitch","yaw"]; rates=["p","q","r"];
folder=fullfile(root,'RESULTS',['final_' char(datetime('now','Format','yyyyMMdd_HHmmss_SSS'))]);
mkdir(folder);
fprintf('Output folder: %s\n',folder);
D=cell(2,3); check=table();
for k=1:2
    mdl=char(models(k)); load_system(mdl);
    for j=1:3
        fprintf('%s / %s\n',mdl,tests(j));
        job=Simulink.SimulationInput(mdl);
        job=job.setModelParameter('MaxStep','0.001','StopTime',num2str(c.sim_time,16));
        job=job.setVariable('F_max',cap(j));
        for a=1:3
            job=job.setVariable(char(axesNames(a)+"_des"),c.ref(a));
            job=job.setVariable(char("dist_"+axesNames(a)),c.tau(a)*(j~=1));
        end
        out=sim(job); L=out.logsout;
        x=struct;
        if k==2
            [tm,U]=readSignal(L,'u_cmd',4);
        end
        satTime=0; sumSq=0;
        for m=1:4
            if k==1
                [tm,cmd]=readSignal(L,sprintf('F%d_cmd',m),1);
            else
                cmd=U(:,m);
            end
            [ts,sat]=readSignal(L,sprintf('F%d_sat',m),1);
            assert(isequal(ts,tm) && max(abs(sat-min(cap(j),max(cmd,c.F_min))))<1e-6,...
                'Motor command or saturation mismatch.');
            x.motor{m}=[tm cmd sat];
            satTime=satTime+trapz(tm,double(abs(cmd-sat)>1e-8));
            sumSq=sumSq+trapz(tm,(cmd-c.F_hover).^2);
        end
        rmsN=sqrt(sumSq/(4*c.sim_time));
        for a=1:3
            [t,y]=readSignal(L,axesNames(a),1);
            [tr,v]=readSignal(L,rates(a),1);
            [~,ref]=readSignal(L,axesNames(a)+"_des",1);
            [td,d]=readSignal(L,"dist_"+axesNames(a),1);
            assert(t(end)>=c.sim_time-1e-6 && max(abs(ref-c.ref(a)))<1e-7,'Check reference or duration.');
            post=td>c.dist_time+1e-7;
            assert(any(post) && all(abs(d(td<c.dist_time-1e-7))<1e-7) && ...
                all(abs(d(post)-c.tau(a)*(j~=1))<1e-7),'Check disturbance.');
            x.att{a}=[t y]; x.rate{a}=[tr v];
            idx=T.Model==models(k) & T.Test==tests(j) & T.Axis==axesNames(a);
            assert(nnz(idx)==1,'Missing or duplicate saved result.');
            e=abs(y-c.ref(a));
            actual=[trapz(t,e),max(abs(v)),e(end),satTime,rmsN];
            expected=T{idx,{'IAE','PeakRate','Final_rad','SatMotor_s','CmdRMS_N'}};
            delta=abs(actual-expected);
            ok=all(delta<=[1e-5 1e-5 1e-6 .003 1e-5]+1e-4*abs(expected));
            row=table(models(k),tests(j),axesNames(a),ok,'VariableNames',{'Model','Test','Axis','Match'});
            row=[row array2table(actual,'VariableNames',{'IAE','PeakRate','Final_rad','SatMotor_s','CmdRMS_N'}) ...
                array2table(delta,'VariableNames',{'DiffIAE','DiffRate','DiffFinal','DiffSat','DiffRMS'})];
            if isempty(check), check=row; else, check=[check;row]; end %#ok<AGROW>
        end
        D{k,j}=x;
    end
end
report.folder=folder; report.check=check; report.passed=all(check.Match);
writetable(check,fullfile(folder,'reproduction.csv'));
save(fullfile(folder,'traces.mat'),'D','c','models','tests','report');
fprintf('Matched %d of %d rows.\n',nnz(check.Match),height(check));
if ~report.passed
    disp(check(~check.Match,:))
    warning('Some values differ from the saved run. Plots show the new simulations.');
end
colors=[.07 .38 .54;.71 .28 .13]; styles={'-','--'};
titles=["Clean attitude tracking","Tracking with a torque step","Tracking at 6 N per motor",...
    "Effect of the torque step relative to the clean run","Body rates with a torque step","Motor commands at the 6 N limit"];
files=["clean","nominal","stress","disturbance_effect","body_rates","motor_commands"];
for i=1:6
    f=figure('Color','w','Name',char(titles(i)),'Position',[70 60 1050 780]);
    n=3+(i==6);
    layout=tiledlayout(f,n,1,'TileSpacing','compact','Padding','compact');
    title(layout,titles(i),'Color','k');
    for a=1:n
        ax=nexttile(layout); hold(ax,'on'); grid(ax,'on');
        set(ax,'Color','w','XColor','k','YColor','k','GridColor',[.5 .5 .5]);
        for k=1:2
            if i<=3
                z=D{k,i}.att{a}; unit=axesNames(a)+" (rad)";
            elseif i==4
                z=D{k,2}.att{a}; clean=D{k,1}.att{a};
                [tc,ix]=unique(clean(:,1),'last');
                z=z(z(:,1)>=c.dist_time,:);
                z(:,2)=1000*(z(:,2)-interp1(tc,clean(ix,2),z(:,1),'linear'));
                z(:,1)=z(:,1)-c.dist_time; unit=axesNames(a)+" (mrad)";
            elseif i==5
                z=D{k,2}.rate{a}; unit=rates(a)+" (rad/s)";
            else
                z=D{k,3}.motor{a}; unit="Motor "+string(a)+" (N)";
            end
            plot(ax,z(:,1),z(:,2),styles{k},'Color',colors(k,:),'LineWidth',1.8);
        end
        if i<=3, yline(ax,c.ref(a),'k:','HandleVisibility','off'); end
        if i==6, yline(ax,6,'k:','HandleVisibility','off'); end
        if ismember(i,[2 3 5 6]), xline(ax,c.dist_time,'k:','HandleVisibility','off'); end
        ylabel(ax,unit); xlim(ax,[0 c.sim_time-(i==4)*c.dist_time]);
        if a==1, legend(ax,{'PID','Enhanced SF'},'Location','best','Color','w','TextColor','k'); end
    end
    if i==4, xlabel(ax,'Time after torque step (s)'); else, xlabel(ax,'Time (s)'); end
    drawnow
    print(f,char(fullfile(folder,files(i)+".png")),'-dpng','-r300');
end
fprintf('Saved six figures, traces and comparison checks in %s\n',folder);
end

function [t,x]=readSignal(L,name,n)
s=L.getElement(char(name)).Values;
t=s.Time(:); x=squeeze(s.Data);
if size(x,1)~=numel(t), x=x.'; end
assert(isequal(size(x),[numel(t) n]) && all(isfinite(x(:))),'Check signal %s.',name);
end
