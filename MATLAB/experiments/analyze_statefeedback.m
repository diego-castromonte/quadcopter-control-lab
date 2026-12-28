%% State Feedback Performance Analysis

%% Run Simulation
out_SF = sim('Quadcopter_StateFeedback');

logs_SF = out_SF.logsout;

%% Attitude
roll  = logs_SF.getElement('roll').Values;
pitch = logs_SF.getElement('pitch').Values;
yaw   = logs_SF.getElement('yaw').Values;

%% Angular Velocities
p_rate = logs_SF.getElement('p').Values;
q_rate = logs_SF.getElement('q').Values;
r_rate = logs_SF.getElement('r').Values;

%% Observer and Controller
x_hat = logs_SF.getElement('x_hat').Values;
y_measured = logs_SF.getElement('y_measured').Values;

u_cmd = logs_SF.getElement('u_cmd').Values;
delta_u = logs_SF.getElement('delta_u').Values;
delta_u_sat = logs_SF.getElement('delta_u_sat').Values;

Kx = logs_SF.getElement('Kx').Values;
Nr = logs_SF.getElement('Nr').Values;

%% Motor Thrusts
for i = 1:4

    F_actual{i} = logs_SF.getElement(...
        sprintf('F%d_actual',i)).Values;

    F_sat{i} = logs_SF.getElement(...
        sprintf('F%d_sat',i)).Values;

end

%% Attitude Tracking

attitude = {roll,pitch,yaw};

references = [roll_des,pitch_des,yaw_des];

axis_names = {'Roll','Pitch','Yaw'};

fig_SF = figure('Name','State Feedback Tracking');

for i = 1:3

    subplot(3,1,i)

    plot(attitude{i}.Time,...
        attitude{i}.Data,'b','LineWidth',1.5)

    hold on

    yline(references(i),'r--','LineWidth',1.5)
    xline(dist_time,'k:','Disturbance')

    grid on

    ylabel([axis_names{i} ' (rad)'])

    legend('Actual','Desired','Location','best')

end

xlabel('Time (s)')

sgtitle('Observer-Based State Feedback Attitude Tracking')

%% Performance Metrics

rise_time = zeros(3,1);
settling_time = zeros(3,1);
overshoot = zeros(3,1);
final_error = zeros(3,1);

for i = 1:3

    t = attitude{i}.Time;
    y = attitude{i}.Data;

    % Initial response before disturbance
    idx = t < dist_time;

    info = stepinfo(y(idx),t(idx),references(i));

    rise_time(i) = info.RiseTime;
    settling_time(i) = info.SettlingTime;
    overshoot(i) = info.Overshoot;

    final_error(i) = abs(references(i)-y(end));

end

%% Performance Summary

SF_Performance = table(...
    rise_time,...
    settling_time,...
    overshoot,...
    final_error,...
    'VariableNames',...
    {'RiseTime_s','SettlingTime_s',...
    'Overshoot_pct','FinalError_rad'},...
    'RowNames',axis_names);

disp('========== STATE FEEDBACK PERFORMANCE ==========')
disp(SF_Performance)

%% State Feedback Motor Saturation Analysis

U = squeeze(u_cmd.Data);

if size(U,1) ~= length(u_cmd.Time)
    U = U';
end

max_cmd = max(U,[],1)';
min_cmd = min(U,[],1)';

sat_duration = zeros(4,1);

for i = 1:4

    saturated = U(:,i) > F_max + 1e-8 | ...
                U(:,i) < F_min - 1e-8;

    sat_duration(i) = trapz(...
        u_cmd.Time,double(saturated));

end

SF_Motors = table(...
    min_cmd,max_cmd,sat_duration,...
    'VariableNames',...
    {'MinCmd_N','MaxCmd_N','SaturationTime_s'},...
    'RowNames',{'Motor1','Motor2','Motor3','Motor4'});

disp('========== STATE FEEDBACK MOTORS ==========')
disp(SF_Motors)

%% Observer Estimation Analysis

t_obs = x_hat.Time;

measured = squeeze(y_measured.Data);
estimated = squeeze(x_hat.Data);

%% Verify Time Alignment

assert(isequal(y_measured.Time,t_obs),...
    'Measurement time vectors differ.');

%% Reconstruct Actual State Deviations

motor_states = zeros(length(t_obs),4);

for i = 1:4

    assert(isequal(F_actual{i}.Time,t_obs),...
        'Motor time vectors differ.');

    motor_states(:,i) = ...
        F_actual{i}.Data(:) - F_hover;

end

actual = [measured motor_states];

%% Estimation Error

est_error = actual - estimated;

%% Error Metrics

max_error = max(abs(est_error),[],1)';

rmse_error = sqrt(...
    trapz(t_obs,est_error.^2,1) ...
    /(t_obs(end)-t_obs(1)))';

final_error_obs = abs(est_error(end,:))';

state_names = {'Roll','Pitch','Yaw',...
    'p','q','r','F1','F2','F3','F4'};

Observer_Performance = table(...
    max_error,rmse_error,final_error_obs,...
    'VariableNames',...
    {'MaxError','RMSE','FinalError'},...
    'RowNames',state_names);

disp('========== OBSERVER PERFORMANCE ==========')
disp(Observer_Performance)

%% Observer Error Plots

fig_obs = figure('Name','Observer Performance');

subplot(3,1,1)

plot(t_obs,est_error(:,1:3),'LineWidth',1.5)
xline(dist_time,'k:')
grid on
ylabel('Error (rad)')
legend('Roll','Pitch','Yaw')
title('Attitude Estimation Error')

subplot(3,1,2)

plot(t_obs,est_error(:,4:6),'LineWidth',1.5)
xline(dist_time,'k:')
grid on
ylabel('Error (rad/s)')
legend('p','q','r')
title('Angular Rate Estimation Error')

subplot(3,1,3)

plot(t_obs,est_error(:,7:10),'LineWidth',1.5)
xline(dist_time,'k:')
grid on
ylabel('Error (N)')
xlabel('Time (s)')
legend('M1','M2','M3','M4')
title('Motor Thrust Estimation Error')

sgtitle('State Observer Performance')
