%% Anti-Windup Stress Test

model = 'Quadcopter_PID';

% Artificially reduced maximum motor thrust
F_max_test = 6.0;

%% Experiment B - Anti-Windup Disabled

in_B = Simulink.SimulationInput(model);

in_B = in_B.setVariable('F_max',F_max_test);

in_B = in_B.setVariable('Kaw_roll',0);
in_B = in_B.setVariable('Kaw_pitch',0);
in_B = in_B.setVariable('Kaw_yaw',0);

out_B = sim(in_B);

%% Experiment C - Anti-Windup Enabled

in_C = Simulink.SimulationInput(model);

in_C = in_C.setVariable('F_max',F_max_test);

in_C = in_C.setVariable('Kaw_roll',Kaw_roll);
in_C = in_C.setVariable('Kaw_pitch',Kaw_pitch);
in_C = in_C.setVariable('Kaw_yaw',Kaw_yaw);

out_C = sim(in_C);

%% Extract Attitude Responses

names = {'roll','pitch','yaw'};
refs = [roll_des pitch_des yaw_des];

%% Compare Responses

fig_AW = figure('Name','Anti-Windup Comparison');
for i = 1:3

    B = out_B.logsout.getElement(names{i}).Values;
    C = out_C.logsout.getElement(names{i}).Values;

    subplot(3,1,i)

    plot(B.Time,B.Data,'r','LineWidth',1.5)
    hold on
    plot(C.Time,C.Data,'b','LineWidth',1.5)

    yline(refs(i),'k--')
    xline(dist_time,'k:')

    grid on

    ylabel([names{i} ' (rad)'])

    legend('Without AW','With AW','Desired',...
        'Location','best')

end

xlabel('Time (s)')
sgtitle('Anti-Windup Performance Under Motor Saturation')

%% Verify Saturation

for i = 1:4

    cmd = out_C.logsout.getElement(...
        sprintf('F%d_cmd',i)).Values;

    sat = out_C.logsout.getElement(...
        sprintf('F%d_sat',i)).Values;

    saturated = abs(cmd.Data-sat.Data)>1e-8;

    duration = trapz(cmd.Time,double(saturated));

    fprintf('Motor %d saturation: %.4f s\n',...
        i,duration);

end

%% Quantitative Anti-Windup Comparison

OS_without = zeros(3,1);
OS_with = zeros(3,1);

for i = 1:3

    B = out_B.logsout.getElement(names{i}).Values;
    C = out_C.logsout.getElement(names{i}).Values;

    idx_B = B.Time < dist_time;
    idx_C = C.Time < dist_time;

    info_B = stepinfo(B.Data(idx_B),...
        B.Time(idx_B),refs(i));

    info_C = stepinfo(C.Data(idx_C),...
        C.Time(idx_C),refs(i));

    OS_without(i) = info_B.Overshoot;
    OS_with(i) = info_C.Overshoot;

end

%% Overshoot Reduction

reduction = 100*(OS_without-OS_with)./OS_without;
reduction(OS_without == 0) = NaN;

%% Results Table

AW_Comparison = table(...
    OS_without,OS_with,reduction,...
    'VariableNames',...
    {'WithoutAW_pct','WithAW_pct','Reduction_pct'},...
    'RowNames',{'Roll','Pitch','Yaw'});

disp(AW_Comparison)

%% Save Anti-Windup Results

results_dir = fullfile(project_root,'RESULTS');

if ~exist(results_dir,'dir')
    mkdir(results_dir)
end

save(fullfile(results_dir,'PID_AntiWindup.mat'),...
    'out_B','out_C','AW_Comparison','F_max_test');

writetable(AW_Comparison,...
    fullfile(results_dir,'PID_AntiWindup.csv'),...
    'WriteRowNames',true);

%% Export Comparison Figure

drawnow;

filename = fullfile(results_dir,'PID_AntiWindup.png');

print(fig_AW,filename,'-dpng','-r300');

fprintf('Figure saved successfully.\n');
