%% Quadcopter State-Space Model
% Linearized rotational dynamics about hover

%% State Vector
% x = [phi theta psi p q r F1 F2 F3 F4]'
%
% phi, theta, psi : Attitude angles (rad)
% p, q, r         : Angular velocities (rad/s)
% F1-F4           : Motor thrusts (N)
%
% States and inputs represent deviations from hover.

%% A Matrix (10x10)
A = zeros(10,10);

% Attitude kinematics
A(1,4) = 1;
A(2,5) = 1;
A(3,6) = 1;

% Rotational damping
A(4,4) = -b_roll/Jx;
A(5,5) = -b_pitch/Jy;
A(6,6) = -b_yaw/Jz;

% Motor thrust contributions
A(4,7:10) = (d/Jx)*[1 -1 -1 1];
A(5,7:10) = (d/Jy)*[1 1 -1 -1];
A(6,7:10) = (kappa/Jz)*[1 -1 1 -1];

% Motor dynamics
A(7:10,7:10) = -(1/tau_m)*eye(4);

%% B Matrix (10x4)
B = zeros(10,4);
B(7:10,:) = (1/tau_m)*eye(4);

%% C Matrix (6x10)
C = [eye(6) zeros(6,4)];

%% D Matrix (6x4)
D = zeros(6,4);

%% State-Space System
sys = ss(A,B,C,D);

%% Open-Loop Eigenvalues
lambda = eig(A);

%% Controllability and Observability
Co = ctrb(sys);
Ob = obsv(sys);

rank_Co = rank(Co);
rank_Ob = rank(Ob);

%% Unobservable Subspace
V_unobs = null(Ob);

%% Detectability Analysis
lambda_unobs = V_unobs'*A*V_unobs;

%% Controllability Index Analysis
rank_B = rank(B);
rank_AB = rank([B A*B]);
rank_A2B = rank([B A*B A^2*B]);
rank_A3B = rank([B A*B A^2*B A^3*B]);

%% Observability Rank Analysis
rank_C = rank(C);
rank_CA = rank([C; C*A]);
rank_CA2 = rank([C; C*A; C*A^2]);
rank_CA3 = rank([C; C*A; C*A^2; C*A^3]);
