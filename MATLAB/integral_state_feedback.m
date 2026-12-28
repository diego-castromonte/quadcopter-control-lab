%% Integral-Augmented State Feedback
% Requires drone_parameters and quadcopter_state_space

%% System Dimensions

nx = size(A,1);       % Original states
nu = size(B,2);       % Motor inputs
nr = size(Cr,1);      % Tracking references

%% Augmented State Matrix

A_int = [A       zeros(nx,nr);
         -Cr     zeros(nr,nr)];

%% Augmented Input Matrix

B_int = [B;
         zeros(nr,nu)];

%% Reference Input Matrix

Br_int = [zeros(nx,nr);
          eye(nr)];

%% Augmented Output Matrix

C_int = [Cr zeros(nr,nr)];

D_int = zeros(nr,nu);

%% Augmented State-Space System

sys_int = ss(A_int,B_int,C_int,D_int);

%% Controllability Analysis

Co_int = B_int;
controllability_index_int = 1;

while rank(Co_int) < nx + nr && ...
        controllability_index_int < nx + nr

    Co_int = [Co_int ...
        A_int^controllability_index_int*B_int];

    controllability_index_int = ...
        controllability_index_int + 1;

end

rank_Co_int = rank(Co_int);

assert(rank_Co_int == nx + nr,...
    'Augmented system failed controllability check.');

%% PBH Test at the Origin

rank_PBH_zero = rank([-A_int B_int]);

%% Open-Loop Eigenvalues

lambda_int = eig(A_int);

%% Integral State Feedback Design

% Previously optimized pole parameters
zeta_int = 0.978947045335469;
wn_int = 6.31816902299209;
fast_int = 25.5946721373736;

% Initial additional pole magnitude
integral_pole = 2;

%% Desired Dominant Poles

p1_int = -zeta_int*wn_int + ...
    1i*wn_int*sqrt(1-zeta_int^2);

p2_int = conj(p1_int);

%% Complete Desired Pole Vector

P_int = [repmat([p1_int p2_int],1,3),...
         -fast_int*ones(1,4),...
         -integral_pole*ones(1,3)];

%% Augmented Feedback Gain

K_int_aug = place(A_int,B_int,P_int);

%% Separate Feedback Gains

Kx_int = K_int_aug(:,1:10);

Ki_int = K_int_aug(:,11:13);

%% Closed-Loop Dynamics

Acl_int = A_int - B_int*K_int_aug;

lambda_int_cl = eig(Acl_int);

%% Verify Stability

stable_int = all(real(lambda_int_cl)<0);

%% State Feedback Anti-Windup

kaw_sf = 1;

Kaw_sf = -kaw_sf * pinv(Ki_int);

%% Attitude Reference Rate Limiter

ref_rate_limit = 0.5;  % rad/s
