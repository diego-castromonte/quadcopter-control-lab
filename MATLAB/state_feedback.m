%% Quadcopter State Feedback Controller
% Control law: du = -K*dx + N*r
% Requires drone_parameters.m and quadcopter_state_space.m

%% Design Specifications
OS_des = 5;                  % Desired overshoot (%)
Ts_des = 1;                  % Desired settling time (s)

%% Damping Ratio
zeta = -log(OS_des/100) / ...
    sqrt(pi^2 + log(OS_des/100)^2);

%% Natural Frequency
wn = 4/(zeta*Ts_des);

%% Damped Natural Frequency
wd = wn*sqrt(1-zeta^2);

%% Desired Dominant Poles
p1 = -zeta*wn + 1i*wd;
p2 = -zeta*wn - 1i*wd;

%% Desired Closed-Loop Poles
P_des = [p1 p2 ...
         p1 p2 ...
         p1 p2 ...
         -20 -20 -20 -20];

%% State Feedback Gain
K = place(A,B,P_des);

%% Closed-Loop Dynamics
Acl = A - B*K;

%% Closed-Loop Eigenvalues
lambda_cl = eig(Acl);

%% Reference Tracking
% Track roll, pitch and yaw angles
Cr = [eye(3) zeros(3,7)];

% Closed-loop DC gain
Gdc = -Cr*(Acl\B);

% Reference feedforward gain
N = pinv(Gdc);

%% Verify Reference Tracking
tracking_check = Gdc*N;

%% Closed-Loop State-Space System
Bcl = B*N;
Ccl = Cr;
Dcl = zeros(3,3);

sys_cl = ss(Acl,Bcl,Ccl,Dcl);
