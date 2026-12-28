function results = compare_nonlinearity
% Run main first with use_optimized=true. Only temporary copies are edited.
assert(evalin('base','use_optimized'),'Run main with use_optimized = true.');
root=evalin('base','project_root');
models=["Quadcopter_PID","Quadcopter_EnhancedSF"];
labels=["PID","Enhanced SF"];
axesList=["roll","pitch","yaw"]; rates=["p","q","r"];
saved=load(fullfile(root,'RESULTS','Optimized_Controllers.mat'),'R');
for tag=["PID","SF"]
    gains=saved.R.(tag).selected;
    for key=string(fieldnames(gains)).'
        assert(isequaln(evalin('base',char(key)),gains.(key)),'Run main to restore %s.',key);
    end
end
% Fixed direction exposes amplitude effects without changing the axis mix.
scale=[.02 .175 .5 1 1.4 1.75]; target=[.5 .3 .2];
tf=8; gridT=(0:.001:tf)'; T=table(); curves=table();
folder=fullfile(root,'RESULTS',['sweep_' char(datetime('now','Format','yyyyMMdd_HHmmss_SSS'))]);
mkdir(folder); load_system('simulink');
for k=1:2
    orig=char(models(k)); load_system(orig);
    assert(strcmp(get_param(orig,'Dirty'),'off'),'Save %s before running.',orig);
    f=get_param(orig,'FileName'); [~,~,ext]=fileparts(f);
    work=tempname; mkdir(work); [~,stub]=fileparts(work);
    tmp=matlab.lang.makeValidName(['hover_' stub]);
    assert(~bdIsLoaded(tmp) && isempty(which(tmp)));
    dest=fullfile(work,[tmp ext]);
    copyfile(f,dest); guard=onCleanup(@()removeCopy(tmp,dest,work));
    load_system(dest);
    % Preserve external lines, port blocks, logging, motors and all controller logic.
    sys=[tmp '/Attitude Kinematics'];
    for pair=["p","q","r";"Roll Angle","Pitch_Angle","Yaw_Angle"]
        src=get_param([sys '/' char(pair(1))],'PortHandles');
        sink=get_param([sys '/' char(pair(2))],'PortHandles');
        delete_line(get_param(sink.Inport(1),'Line'));
        add_line(sys,src.Outport(1),sink.Inport(1),'autorouting','on');
    end
    % Terminate the bypassed Euler map on this disposable copy.
    euler=get_param([sys '/Euler Kinematics'],'PortHandles');
    for q=1:3
        term=add_block('simulink/Sinks/Terminator',[sys '/Unused' num2str(q)]);
        port=get_param(term,'PortHandles');
        add_line(sys,euler.Outport(q),port.Inport(1));
    end
    for h=1:numel(scale)
        ref=target*scale(h);
        fprintf('%s   %.3gx   roll %.2f deg\n',labels(k),scale(h),rad2deg(ref(1)));
        for b=1:2
            if b==1, mdl=tmp; else, mdl=orig; end
            job=Simulink.SimulationInput(mdl);
            job=job.setModelParameter('StopTime',num2str(tf),'MaxStep','0.001');
            for j=1:3
                job=job.setVariable(char(axesList(j)+"_des"),ref(j));
                job=job.setVariable(char("dist_"+axesList(j)),0);
            end
            if b==1
                for key=["coupling_roll","coupling_pitch","coupling_yaw"]
                    job=job.setVariable(char(key),0);
                end
            end
            out=sim(job); L=out.logsout;
            for j=1:3
                name=axesList(j);
                [~,d]=getSig(L,"dist_"+name,1);
                [~,r]=getSig(L,name+"_des",1);
                assert(all(abs(d)<1e-9) && all(abs(r-ref(j))<1e-7),'Wrong test inputs.');
                [t,y]=getSig(L,name,1);
                assert(t(1)<=0 && t(end)>=tf-1e-8 && max(diff(t))<.005,'Incomplete or decimated angle log.');
                [t,ix]=unique(t,'last');
                Y(:,j,b)=interp1(t,y(ix),gridT,'linear','extrap'); %#ok<AGROW>
                [~,v]=getSig(L,rates(j),1);
                peak(j,b)=max(abs(v)); %#ok<AGROW>
            end
            assert(max(abs(Y(:,2,b)))<deg2rad(80),'Pitch exceeded study range. Inspect this trial.');
            sat(b)=0;
            if k==2, [tc,U]=getSig(L,'u_cmd',4); end
            for m=1:4
                if k==1, [tc,u]=getSig(L,sprintf('F%d_cmd',m),1); else, u=U(:,m); end
                [ts,w]=getSig(L,sprintf('F%d_sat',m),1);
                assert(isequal(tc,ts),'Motor log time grids differ.');
                sat(b)=sat(b)+trapz(tc,double(abs(u-w)>1e-8));
            end
        end
        assert(all(isfinite(Y(:))));
        for j=1:3
            y=reshape(Y(:,j,:),[],2);
            gap=y(:,2)-y(:,1);
            iae=trapz(gridT,abs(y-ref(j)),1);
            normalized=100*iae/(tf*ref(j));
            row=table(labels(k),scale(h),axesList(j),rad2deg(ref(j)),...
                100*sqrt(trapz(gridT,gap.^2)/tf)/ref(j),rad2deg(max(abs(gap))),...
                normalized(1),normalized(2),normalized(2)-normalized(1),...
                peak(j,1),peak(j,2),sat(1),sat(2),...
                'VariableNames',{'Controller','Scale','Axis','Target_deg','GapRMS_pct','PeakGap_deg',...
                'HoverMAE_pct','FullMAE_pct','Penalty_pp','HoverRate','FullRate','HoverSat_s','FullSat_s'});
            if isempty(T), T=row; else, T=[T;row]; end %#ok<AGROW>
            ix=1:10:numel(gridT); n=numel(ix);
            part=table(repmat(labels(k),n,1),repmat(scale(h),n,1),repmat(axesList(j),n,1),...
                gridT(ix),rad2deg(y(ix,1)),rad2deg(y(ix,2)),...
                'VariableNames',{'Controller','Scale','Axis','Time_s','Hover_deg','Full_deg'});
            if isempty(curves), curves=part; else, curves=[curves;part]; end %#ok<AGROW>
        end
        writetable(T,fullfile(folder,'sweep.csv'));
    end
    clear guard
end
writetable(curves,fullfile(folder,'traces.csv'));
results.folder=folder; results.metrics=T;
disp(T(T.Scale==1,:))
fprintf('Saved paired results to %s\n',folder);
fig=figure('Name','Plant sensitivity','Color','w','Position',[50 50 1140 650]);
lay=tiledlayout(fig,2,3,'TileSpacing','compact'); styles={'-o','--s'};
for panel=1:6
    j=mod(panel-1,3)+1;
    ax=nexttile(lay); hold(ax,'on'); grid(ax,'on');
    set(ax,'Color','w','XColor','k','YColor','k');
    for k=1:2
        d=T(T.Controller==labels(k) & T.Axis==axesList(j),:);
        if panel<=3, val=d.GapRMS_pct; else, val=d.Penalty_pp; end
        plot(ax,d.Target_deg,val,styles{k},'LineWidth',1.6);
    end
    xlabel(ax,axesList(j)+" target (deg)");
    if panel<=3, ylabel(ax,'RMS response gap (% of target)');
    else, ylabel(ax,'Tracking penalty (percentage points)'); yline(ax,0,'k:'); end
    if panel==1, legend(ax,cellstr(labels),'Location','best','TextColor','k','Color','w'); end
end
print(fig,fullfile(folder,'sensitivity.png'),'-dpng','-r250');
end

function [t,x]=getSig(L,key,w)
s=L.getElement(char(key)).Values; t=s.Time(:); x=squeeze(s.Data);
if size(x,1)~=numel(t), x=x.'; end
assert(isequal(size(x),[numel(t) w]) && all(isfinite(x(:))),'Check %s log.',key);
end
function removeCopy(name,file,folder)
if bdIsLoaded(name), close_system(name,0); end
if isfile(file), delete(file); end
if isfolder(folder) && numel(dir(folder))<=2, rmdir(folder); end
end
