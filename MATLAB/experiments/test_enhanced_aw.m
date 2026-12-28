function results = test_enhanced_aw
% Run main first. Uses existing logs only. All overrides last one run.
G = evalin('base','Kaw_sf');
hover = evalin('base','F_hover');
lo = evalin('base','F_min');
td = evalin('base','dist_time');
tf = evalin('base','sim_time');
hi = 6;
assert(isequal(size(G),[3 4]) && norm(G)>0 && lo<hover && hover<hi);
assert(td>0 && td<tf);
names = ["roll","pitch","yaw"];
cases = ["SF off","SF on","PID on"];
models = ["Quadcopter_EnhancedSF","Quadcopter_EnhancedSF","Quadcopter_PID"];
satTime = zeros(4,3);
metrics = zeros(9,4);
traces = cell(3,3);
for k=1:3
    mdl = char(models(k));
    load_system(mdl);
    job = Simulink.SimulationInput(mdl);
    job = job.setVariable('F_max',hi);
    job = job.setModelParameter('MaxStep','0.001','StopTime',num2str(tf,16));
    if k<3
        job = job.setVariable('Kaw_sf',(k-1)*G);
    else
        for a=names
            key = char("Kaw_"+a);
            gain = evalin('base',key);
            assert(isscalar(gain) && gain~=0,'Check PID gain %s',key);
            job = job.setVariable(key,gain);
        end
    end
    fprintf('Running %s at %.1f N per motor\n',cases(k),hi);
    out = sim(job);
    logs = out.logsout;
    if k<3
        [t,u] = readlog(logs,'u_cmd',4);
        [to,obs] = readlog(logs,'delta_u_sat',4);
        assert(isequal(t,to),'Observer and command time grids differ.');
    end
    for m=1:4
        if k==3
            [t,cmd] = readlog(logs,sprintf('F%d_cmd',m),1);
        else
            cmd = u(:,m);
        end
        [ts,sat] = readlog(logs,sprintf('F%d_sat',m),1);
        assert(isequal(t,ts),'Motor %d time grids differ.',m);
        expected = min(hi,max(lo,cmd));
        assert(max(abs(sat-expected))<1e-6,...
            '%s motor %d limit mismatch. Check F_max and F_min.',cases(k),m);
        if k<3
            assert(max(abs(obs(:,m)+hover-sat))<1e-6,...
                'Check Observer Input Saturation limits F_max-F_hover and F_min-F_hover for motor %d.',m);
        end
        satTime(m,k) = trapz(t,double(abs(cmd-sat)>1e-8));
    end
    assert(any(satTime(:,k)>0),'No saturation in %s.',cases(k));
    for j=1:3
        a = names(j);
        [t,y] = readlog(logs,char(a),1);
        [~,ref] = readlog(logs,char(a+"_des"),1);
        [dt,d] = readlog(logs,char("dist_"+a),1);
        r = evalin('base',char(a+"_des"));
        torque = evalin('base',char("dist_"+a));
        assert(abs(r)>1e-8 && max(abs(ref-r))<1e-7,'Check reference for %s',a);
        assert(all(abs(d(dt<td-1e-7))<1e-7) && any(dt>td+1e-7) && ...
            all(abs(d(dt>td+1e-7)-torque)<1e-7),'Check disturbance for %s',a);
        assert(t(end)>=tf-1e-6 && any(t<td),'Incomplete simulation.');
        e = abs(r-y);
        metrics(3*(k-1)+j,:) = [100*max(0,max(y(t<td)/r)-1),...
            trapz(t,e),max(e(t>=td)),e(end)];
        traces{j,k} = [t,y];
    end
end
results.Tracking = [table(repelem(cases(:),3),repmat(names(:),3,1),...
    'VariableNames',{'Case','Axis'}), array2table(metrics,'VariableNames',...
    {'PreOvershoot_pct','IAE_rad_s','PostPeakAbsError_rad','FinalAbsError_rad'})];
results.Saturation_s = array2table(satTime,'VariableNames',{'SF_off','SF_on','PID_on'},...
    'RowNames',{'Motor1','Motor2','Motor3','Motor4'});
results.Traces = traces;
disp(results.Tracking)
disp('Motor saturation duration (s)')
disp(results.Saturation_s)
figure('Name','6 N motor limit')
tiledlayout(3,1)
for j=1:3
    nexttile
    hold on
    for k=1:3
        z = traces{j,k};
        plot(z(:,1),z(:,2),'LineWidth',1.5,'DisplayName',char(cases(k)));
    end
    yline(evalin('base',char(names(j)+"_des")),'--','DisplayName','Target');
    xline(td,':','HandleVisibility','off');
    ylabel(names(j)+" (rad)")
    grid on
    if j==1, legend('Location','best'); end
end
xlabel('Time (s)')
end

function [t,x] = readlog(logs,key,width)
s = logs.getElement(key).Values;
t = s.Time(:);
x = squeeze(s.Data);
if size(x,1)~=numel(t), x=x.'; end
assert(isequal(size(x),[numel(t),width]) && all(isfinite(x(:))),...
    'Check logged signal %s.',key);
end
