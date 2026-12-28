%% Quadcopter Physical Parameters
% Shared parameters for PID and State Feedback controllers

%% Gravitational Acceleration
g = 9.81;                    % m/s^2

%% Measured Masses
mass_no_props = 2.272;       % kg, battery installed
mass_prop = 0.018;           % kg per propeller
mass_battery1 = 0.382;       % kg
mass_battery2 = 0.385;       % kg
mass_uncertainty = 0.0005;   % kg per reading

%% Total Mass
number_motors = 4;
m = mass_no_props + number_motors*mass_prop;

%% Moments of Inertia (Estimated)
Jx = 0.02;                   % kg*m^2
Jy = 0.02;                   % kg*m^2
Jz = 0.03;                   % kg*m^2

%% Rotational Damping (Estimated)
b_roll  = 0.015;
b_pitch = 0.015;
b_yaw   = 0.015;

%% Rotational Coupling
coupling_roll  = Jy - Jz;
coupling_pitch = Jz - Jx;
coupling_yaw   = Jx - Jy;

%% Quadcopter Geometry
arm_length = 0.25;           % m, estimated
d = arm_length/sqrt(2);      % Effective moment arm

%% Motor Parameters
kappa = 0.02;                % Torque/thrust ratio (m)
tau_m = 0.05;                % Motor time constant (s)

%% Hover Conditions
T_hover = m*g;
F_hover = T_hover/number_motors;

%% Motor Saturation
TWR = 2;                     % Assumed thrust-to-weight ratio
F_min = 0;
F_max = TWR*F_hover;

%% Equilibrium Point
x0 = [zeros(6,1); F_hover*ones(4,1)];
u0 = F_hover*ones(4,1);

%% Desired Attitude Commands
roll_des  = 0.5;     % rad
pitch_des = 0.3;     % rad
yaw_des   = 0.2;     % rad
