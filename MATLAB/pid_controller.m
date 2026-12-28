%% Quadcopter Cascaded PID Controller
% Outer loop: Angle control (P)
% Inner loop: Angular rate control (PID)

%% Roll Controller

% Outer loop
Kp_roll_angle = 4;

% Inner loop
Kp_roll_rate = 0.2;
Ki_roll_rate = 0.2;
Kd_roll_rate = 0;

%% Pitch Controller

% Outer loop
Kp_pitch_angle = 4;

% Inner loop
Kp_pitch_rate = 0.2;
Ki_pitch_rate = 0.2;
Kd_pitch_rate = 0;

%% Yaw Controller

% Outer loop
Kp_yaw_angle = 3;

% Inner loop
Kp_yaw_rate = 0.2;
Ki_yaw_rate = 0.2;
Kd_yaw_rate = 0;

%% Angular Rate Command Limits (rad/s)
p_max = 0.5;    % Maximum roll rate
q_max = 0.5;    % Maximum pitch rate
r_max = 0.5;    % Maximum yaw rate

%% Anti-Windup Gains (Back-Calculation)
Kaw_roll  = 1;
Kaw_pitch = 1;
Kaw_yaw   = 1;
