%% Quadcopter Performance Analysis
% Linear state feedback and observer-based control

%% Simulation Parameters
t = (0:0.001:5)';

% Desired roll, pitch and yaw (rad)
r_ref = [0.5; 0.3; 0.2];

% Constant reference commands
linearReference = repmat(r_ref',length(t),1);

%% Initial Conditions
dx0 = zeros(10,1);

%% State Feedback Simulation
[y,t,dx] = lsim(sys_cl,linearReference,t,dx0);

%% Attitude Response
figure('Name','State Feedback Response');

axis_names = {'Roll','Pitch','Yaw'};

for i = 1:3
    subplot(3,1,i)

    plot(t,y(:,i),'b','LineWidth',1.5)
    hold on
    yline(r_ref(i),'r--')

    grid on
    ylabel([axis_names{i} ' (rad)'])
end

xlabel('Time (s)')
sgtitle('State Feedback Attitude Response')

%% Performance Metrics
roll_info  = stepinfo(y(:,1),t,r_ref(1));
pitch_info = stepinfo(y(:,2),t,r_ref(2));
yaw_info   = stepinfo(y(:,3),t,r_ref(3));

%% Steady-State Error (Final Sample)
ess = abs(r_ref - y(end,:)');

%% State Feedback Control Effort
du = -dx*K' + linearReference*N';

% Absolute commanded motor thrusts
U = du + u0';

% Actual motor thrusts
F_actual = dx(:,7:10) + u0';

%% Motor Thrust Analysis
U_max = max(U);
U_min = min(U);

F_actual_max = max(F_actual);
F_actual_min = min(F_actual);

% Total actual thrust
T_actual = sum(F_actual,2);

T_max = max(T_actual);
T_min = min(T_actual);

%% Motor Command Plot
figure('Name','Motor Commands');

plot(t,U,'LineWidth',1.5)
hold on

yline(F_max,'r--','Maximum Thrust')
yline(F_hover,'k--','Hover Thrust')
yline(F_min,'r--','Minimum Thrust')

grid on
xlabel('Time (s)')
ylabel('Commanded Thrust (N)')
title('State Feedback Motor Commands')

legend('Motor 1','Motor 2','Motor 3','Motor 4')

%% Angular Velocity Analysis
omega_max = max(abs(dx(:,4:6)));

%% Observer Initial Conditions
dxhat0 = zeros(10,1);

% Introduce a 1 N estimation error in Motor 1
dxhat0(7) = 1;

x_aug0 = [dx0; dxhat0];

%% Observer-Based Simulation
[y_aug,t_aug] = lsim(sys_aug,linearReference,t,x_aug0);

% Separate actual and estimated states
x_actual = y_aug(:,1:10);
x_estimated = y_aug(:,11:20);

% Estimation error
error_obs = x_actual - x_estimated;

%% Motor Thrust Estimation
figure('Name','Motor Thrust Estimation');

for i = 1:4

    subplot(2,2,i)

    plot(t_aug,x_actual(:,6+i)+F_hover,...
        'b','LineWidth',1.5)

    hold on

    plot(t_aug,x_estimated(:,6+i)+F_hover,...
        'r--','LineWidth',1.5)

    grid on
    xlabel('Time (s)')
    ylabel('Thrust (N)')
    title(['Motor ' num2str(i)])

    legend('Actual','Estimated')
    xlim([0 1])

end

sgtitle('Motor Thrust State Estimation')

%% Motor Estimation Error
figure('Name','Estimation Error');

plot(t_aug,error_obs(:,7:10),'LineWidth',1.5)

grid on
xlabel('Time (s)')
ylabel('Estimation Error (N)')
title('Motor Thrust Estimation Error')

legend('Motor 1','Motor 2','Motor 3','Motor 4')
xlim([0 1])

%% Final Estimation Error
final_error = error_obs(end,:)';

%% Performance Summary
Performance = table(...
    [roll_info.RiseTime; pitch_info.RiseTime; yaw_info.RiseTime],...
    [roll_info.SettlingTime; pitch_info.SettlingTime; yaw_info.SettlingTime],...
    [roll_info.Overshoot; pitch_info.Overshoot; yaw_info.Overshoot],...
    ess,...
    'VariableNames',{'RiseTime','SettlingTime','Overshoot','FinalError'},...
    'RowNames',{'Roll','Pitch','Yaw'});

disp(Performance)
