function R = gyro_lab
% Run main first. Roll gyro imperfections only, with zero commanded angles.
root=evalin('base','project_root');
folder=tempname; mkdir(folder); addpath(folder);
guard=onCleanup(@()cleanupLab(folder)); %#ok<NASGU>
models = ["Quadcopter_PID", ...
          "Quadcopter_EnhancedSF", ...
          "Quadcopter_PIPI", ...
          "Quadcopter_PIPI_AW"];

dest = ["Rate Control","Measurement Vector", ...
        "Rate Control","Rate Control"];

port = [1 4 1 1];
names = ["PID","SF","PIPI","PIPI_AW"];
t=(0:0.001:5)'; ts=(0:0.01:5)';
stream=RandStream('mt19937ar','Seed',27);
noise=0.5*randn(stream,size(ts));
errors=[zeros(size(ts)),noise,ones(size(ts))];
cases=["Clean","Noise","Bias"];
T=table(); R=struct;
for k=1:numel(models)
    mdl=sprintf('GyroLab%d',k);
    assert(~bdIsLoaded(mdl),'Close temporary model %s first.',mdl);
    file=fullfile(folder,[mdl '.slx']);
    copyfile(fullfile(root,'SIMULINK',char(models(k)+".slx")),file);
    load_system(file);
    target=char(dest(k)); dst=sprintf('%s/%d',target,port(k));
    ph=get_param([mdl '/' target],'PortHandles');
    line=get_param(ph.Inport(port(k)),'Line');
    src=get_param([mdl '/Rotational Dynamics'],'PortHandles');
    assert(get_param(line,'SrcPortHandle')==src.Outport(1),'Unexpected roll wiring.');
    delete_line(mdl,'Rotational Dynamics/1',dst);
    add_block('simulink/Sources/From Workspace',[mdl '/GyroError'],...
        'VariableName','gyroInput','Interpolate','off','SampleTime','0.01',...
        'OutputAfterFinalValue','Holding final value');
    add_block('simulink/Math Operations/Sum',[mdl '/MeasuredP'],'Inputs','++');
    add_line(mdl,'Rotational Dynamics/1','MeasuredP/1','autorouting','on');
    add_line(mdl,'GyroError/1','MeasuredP/2','autorouting','on');
    add_line(mdl,'MeasuredP/1',dst,'autorouting','on');
    ph=get_param([mdl '/MeasuredP'],'PortHandles');
    set_param(ph.Outport(1),'DataLogging','on','DataLoggingNameMode','Custom','DataLoggingName','gyroMeasured');
    for j=1:3
        job=Simulink.SimulationInput(mdl);
        job=job.setModelParameter('StopTime','5','MaxStep','0.001','SignalLogging','on','SignalLoggingName','logsout');
        job=job.setVariable('gyroInput',[ts deg2rad(errors(:,j))]);
        for a=["roll","pitch","yaw"]
            job=job.setVariable(char(a+"_des"),0);
            job=job.setVariable(char("dist_"+a),0);
        end
        out=sim(job); L=out.logsout;
        p=rad2deg(sample(L,'p',t)); measured=rad2deg(sample(L,'gyroMeasured',t));
        roll=rad2deg(sample(L,'roll',t));
        err=measured-p;
        idx=6:10:4996;
        assert(max(abs(err(idx)-errors(1:end-1,j)))<0.02,'Check gyro injection and logging.');
        R.(names(k)).(cases(j))=table(t,p,measured,err,roll);
        T=[T;table(names(k),cases(j),mean(err(idx)),std(err(idx)),max(abs(roll)),roll(end),...
            'VariableNames',{'Controller','Test','MeanError_deg_s','StdError_deg_s','PeakRoll_deg','FinalRoll_deg'})]; %#ok<AGROW>
    end
    close_system(mdl,0);
end
R.summary=T;disp(T);
figure('Name','Roll gyro experiment','Color','w');
tiledlayout(2,4);
for k=1:2
    nexttile; d=R.(names(k)).Noise;
    plot(t,d.measured,'Color',[.75 .4 .1]);hold on;plot(t,d.p,'b','LineWidth',1.6);
    xlim([0 .5]);grid on;title(names(k)+" | Noise");ylabel('Roll rate (deg/s)');xlabel('Time (s)');legend('Measured','True');
end
for k=1:2
    nexttile;hold on
    for j=1:3
        plot(t,R.(names(k)).(cases(j)).roll,'LineWidth',1.4);
    end
    grid on;title(names(k)+" | Actual roll");ylabel('Roll (deg)');xlabel('Time (s)');legend(cases);
end
end
function v=sample(L,key,t)
s=L.getElement(key).Values;
[time,i]=unique(s.Time(:),'last'); values=s.Data(:);
v=interp1(time,values(i),t,'linear');
assert(all(isfinite(v)),'Incomplete log for %s',key);
end
function cleanupLab(folder)
for m={'GyroLab1','GyroLab2','GyroLab3','GyroLab4'}
    if bdIsLoaded(m{1}) && strcmp(get_param(m{1},'FileName'),fullfile(folder,[m{1} '.slx']))
        close_system(m{1},0);
    end
end
rmpath(folder);rmdir(folder,'s');
end
