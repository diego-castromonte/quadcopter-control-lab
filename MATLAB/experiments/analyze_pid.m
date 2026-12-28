%% Quadcopter PID Performance Analysis

%% Run Simulink Model
out = sim('Quadcopter_PID');

%% Extract Logged Signals
logs = out.logsout;

%% Actual Attitude
roll  = logs.getElement('roll').Values;
pitch = logs.getElement('pitch').Values;
yaw   = logs.getElement('yaw').Values;

%% Desired Attitude
roll_ref  = logs.getElement('roll_des').Values;
pitch_ref = logs.getElement('pitch_des').Values;
yaw_ref   = logs.getElement('yaw_des').Values;

%% Angular Velocities
p_rate = logs.getElement('p').Values;
q_rate = logs.getElement('q').Values;
r_rate = logs.getElement('r').Values;

%% Commanded Torques
T_roll_cmd  = logs.getElement('T_roll_cmd').Values;
T_pitch_cmd = logs.getElement('T_pitch_cmd').Values;
T_yaw_cmd   = logs.getElement('T_yaw_cmd').Values;

%% Actual Torques
T_roll  = logs.getElement('T_roll').Values;
T_pitch = logs.getElement('T_pitch').Values;
T_yaw   = logs.getElement('T_yaw').Values;

%% Total Thrust
T_total = logs.getElement('T_total').Values;

%% Anti-Windup Corrections
delta_T_roll  = logs.getElement('delta_T_roll').Values;
delta_T_pitch = logs.getElement('delta_T_pitch').Values;
delta_T_yaw   = logs.getElement('delta_T_yaw').Values;

%% External Disturbances
D_roll  = logs.getElement('dist_roll').Values;
D_pitch = logs.getElement('dist_pitch').Values;
D_yaw   = logs.getElement('dist_yaw').Values;

%% Motor Thrusts
for i = 1:4
    F_cmd{i} = logs.getElement(sprintf('F%d_cmd',i)).Values;
    F_actual{i} = logs.getElement(sprintf('F%d_actual',i)).Values;
    F_sat{i} = logs.getElement(sprintf('F%d_sat',i)).Values;
end

%% Attitude Tracking Analysis

figure('Name','PID Attitude Tracking');

% Roll
subplot(3,1,1)

plot(roll.Time,roll.Data,'b','LineWidth',1.5)
hold on
yline(roll_ref.Data(1),'r--','LineWidth',1.5)
xline(dist_time,'k:','Disturbance')

grid on
ylabel('Roll (rad)')
legend('Actual','Desired','Location','best')

% Pitch
subplot(3,1,2)

plot(pitch.Time,pitch.Data,'b','LineWidth',1.5)
hold on
yline(pitch_ref.Data(1),'r--','LineWidth',1.5)
xline(dist_time,'k:','Disturbance')

grid on
ylabel('Pitch (rad)')
legend('Actual','Desired','Location','best')

% Yaw
subplot(3,1,3)

plot(yaw.Time,yaw.Data,'b','LineWidth',1.5)
hold on
yline(yaw_ref.Data(1),'r--','LineWidth',1.5)
xline(dist_time,'k:','Disturbance')

grid on
ylabel('Yaw (rad)')
xlabel('Time (s)')
legend('Actual','Desired','Location','best')

sgtitle('Cascaded PID Attitude Tracking')

%% PID Performance Metrics

% Evaluate tracking before disturbance
idx_roll  = roll.Time < dist_time;
idx_pitch = pitch.Time < dist_time;
idx_yaw   = yaw.Time < dist_time;

% Roll performance
roll_info = stepinfo(...
    roll.Data(idx_roll),...
    roll.Time(idx_roll),...
    roll_des);

% Pitch performance
pitch_info = stepinfo(...
    pitch.Data(idx_pitch),...
    pitch.Time(idx_pitch),...
    pitch_des);

% Yaw performance
yaw_info = stepinfo(...
    yaw.Data(idx_yaw),...
    yaw.Time(idx_yaw),...
    yaw_des);

%% Final Tracking Error

ess_roll  = abs(roll_des - roll.Data(end));
ess_pitch = abs(pitch_des - pitch.Data(end));
ess_yaw   = abs(yaw_des - yaw.Data(end));

%% Performance Summary Table

PID_Performance = table(...
    [roll_info.RiseTime;
     pitch_info.RiseTime;
     yaw_info.RiseTime],...
    [roll_info.SettlingTime;
     pitch_info.SettlingTime;
     yaw_info.SettlingTime],...
    [roll_info.Overshoot;
     pitch_info.Overshoot;
     yaw_info.Overshoot],...
    [ess_roll;
     ess_pitch;
     ess_yaw],...
    'VariableNames', ...
    {'RiseTime_s','SettlingTime_s',...
     'Overshoot_pct','FinalError_rad'},...
    'RowNames',{'Roll','Pitch','Yaw'});

disp('========== PID PERFORMANCE ==========')
disp(PID_Performance)

%% Disturbance Rejection Analysis

attitude = {roll, pitch, yaw};
references = [roll_des, pitch_des, yaw_des];

max_deviation = zeros(3,1);
deviation_pct = zeros(3,1);
recovery_time = zeros(3,1);

for i = 1:3

    % Extract response after disturbance
    idx = attitude{i}.Time >= dist_time;

    t_dist = attitude{i}.Time(idx);
    y_dist = attitude{i}.Data(idx);

    % Absolute tracking error
    error_dist = abs(references(i) - y_dist);

    % Maximum angular deviation
    max_deviation(i) = max(error_dist);

    % Percentage deviation
    deviation_pct(i) = ...
        100*max_deviation(i)/abs(references(i));

    % 2% recovery tolerance
    tolerance = 0.02*abs(references(i));

    % Last sample outside tolerance
    last_outside = find(error_dist > tolerance,1,'last');

    % Recovery time
    if isempty(last_outside)

        recovery_time(i) = 0;

    elseif last_outside == length(t_dist)

        recovery_time(i) = NaN;

    else

        recovery_time(i) = ...
            t_dist(last_outside+1) - dist_time;

    end

end

%% Disturbance Performance Table

PID_Disturbance = table(...
    max_deviation,...
    rad2deg(max_deviation),...
    deviation_pct,...
    recovery_time,...
    'VariableNames',...
    {'MaxDeviation_rad','MaxDeviation_deg',...
     'Deviation_pct','RecoveryTime_s'},...
    'RowNames',{'Roll','Pitch','Yaw'});

disp('========== DISTURBANCE REJECTION ==========')
disp(PID_Disturbance)

%% Motor Saturation Analysis

max_cmd = zeros(4,1);
min_cmd = zeros(4,1);

max_actual = zeros(4,1);
min_actual = zeros(4,1);

sat_duration = zeros(4,1);
sat_percentage = zeros(4,1);

for i = 1:4

    % Extract motor data
    t_motor = F_cmd{i}.Time;
    cmd = F_cmd{i}.Data;
    actual = F_actual{i}.Data;
    sat = F_sat{i}.Data;

    % Commanded thrust limits
    max_cmd(i) = max(cmd);
    min_cmd(i) = min(cmd);

    % Actual thrust limits
    max_actual(i) = max(actual);
    min_actual(i) = min(actual);

    % Detect saturation
    saturation = abs(cmd - sat) > 1e-8;

    % Approximate saturation duration
    sat_duration(i) = trapz(t_motor,double(saturation));

    % Percentage of simulation spent saturated
    sat_percentage(i) = ...
        100*sat_duration(i)/(t_motor(end)-t_motor(1));

end

%% Motor Performance Table

PID_Motors = table(...
    min_cmd,...
    max_cmd,...
    min_actual,...
    max_actual,...
    sat_duration,...
    sat_percentage,...
    'VariableNames',...
    {'MinCmd_N','MaxCmd_N',...
     'MinActual_N','MaxActual_N',...
     'SaturationTime_s','Saturation_pct'},...
    'RowNames',{'Motor1','Motor2','Motor3','Motor4'});

disp('========== MOTOR PERFORMANCE ==========')
disp(PID_Motors)

%% Anti-Windup Activation Analysis

AW_roll  = max(abs(delta_T_roll.Data));
AW_pitch = max(abs(delta_T_pitch.Data));
AW_yaw   = max(abs(delta_T_yaw.Data));

PID_AntiWindup = table(...
    [AW_roll; AW_pitch; AW_yaw],...
    'VariableNames',{'MaxTorqueCorrection_Nm'},...
    'RowNames',{'Roll','Pitch','Yaw'});

disp('========== ANTI-WINDUP ANALYSIS ==========')
disp(PID_AntiWindup)
