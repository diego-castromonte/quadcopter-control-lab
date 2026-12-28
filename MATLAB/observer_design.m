%% Quadcopter Observer Design
% Requires quadcopter_state_space.m and state_feedback.m

%% Observable Subspace Basis
V_obs = null(V_unobs');

%% Transformation Matrix
T_obs = [V_obs V_unobs];

%% Verify Orthogonality
orthogonality_check = norm(T_obs'*T_obs - eye(10));

%% Observability Decomposition
A_bar = T_obs'*A*T_obs;
B_bar = T_obs'*B;
C_bar = C*T_obs;

%% Extract Observable Subsystem
Ao = A_bar(1:9,1:9);
Bo = B_bar(1:9,:);
Co_obs = C_bar(:,1:9);

% Unobservable dynamics
A_unobs = A_bar(10,10);

% Verify observability
rank_observable = rank(obsv(Ao,Co_obs));

%% Desired Observer Poles
P_obs = [-12 -13 -14 -15 -16 -17 -18 -19 -20];

%% Observable Subsystem Gain
Lo = place(Ao',Co_obs',P_obs)';

%% Verify Reduced Observer Dynamics
lambda_obs_reduced = eig(Ao-Lo*Co_obs);

%% Recover Full Observer Gain
L_bar = [Lo; zeros(1,6)];
L = T_obs*L_bar;

%% Full Observer Dynamics
A_observer = A - L*C;

lambda_observer = eig(A_observer);

%% Observer-Based State Feedback
A_aug = [A      -B*K;
         L*C    A-B*K-L*C];

B_aug = [B*N;
         B*N];

C_aug = eye(20);
D_aug = zeros(20,3);

sys_aug = ss(A_aug,B_aug,C_aug,D_aug);

%% Separation Principle Verification
lambda_aug = eig(A_aug);

%% Simulink Observer Parameters
A_obs = A - L*C;
B_obs = [B L];
C_obs = eye(10);
D_obs = zeros(10,10);

%% Observer Initial Conditions
xhat0 = zeros(10,1);
