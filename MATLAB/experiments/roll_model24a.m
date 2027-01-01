function R = roll_model24a()
% Experiment 24A. Run R24A = roll_model24a; no model edits or setup needed.
% Hover approximation, roll only. Physical states use radians and SI units.
Jx = 0.020; b = 0.015; tau_m = 0.050; arm = 0.25;
% Equal motor lag and no clipping. Each thrust obeys
% dF_i/dt = (F_i_cmd - F_i)/tau_m. The same linear combination
% of the four derivatives gives d(tau_x)/dt = (u - tau_x)/tau_m.
mix = arm/sqrt(2)*[1 -1 -1 1];
hover = 2.344*9.81/4*ones(4,1);
delta = 0.1/(4*arm/sqrt(2))*[1;-1;-1;1];
Fcmd = hover+delta;
u = mix*Fcmd;
assert(abs(mix*hover)<1e-12 && abs(u-.1)<1e-12 && abs(sum(delta))<1e-12);
disp('Motor thrusts in N')
disp(table((1:4)',hover,delta,Fcmd,'VariableNames',{'Motor','Hover_N','Change_N','Command_N'}))
% x = [roll angle; roll rate; actual roll torque; constant gyro bias].
% Input u is commanded roll torque (N m).
A = [0  1       0         0;  % angle derivative = roll rate
     0 -b/Jx    1/Jx      0;  % Jx*rate derivative = torque - b*rate
     0  0      -1/tau_m   0;  % motor lag, input term is in B
     0  0       0         0]; % bias derivative = 0
B = [0;0;1/tau_m;0];
C = [1 0 0 0; 0 1 0 1]; % calibrated angle, gyro rate plus bias
D = zeros(2,1);
disp('A');disp(A);disp('B');disp(B);disp('C');disp(C);disp('D');disp(D)
% Zero initial roll, rate, torque and bias. Hold the command for 150 ms.
% Augmented matrix exponential avoids inverting singular A.
times = [0;.01;.05;.10;.15];
X = zeros(numel(times),4);
for i=1:numel(times)
    z = expm([A B;zeros(1,5)]*times(i))*[zeros(4,1);u];
    X(i,:) = z(1:4)';
end
tauFromMotors = (mix*(hover+delta*(1-exp(-times'/tau_m))))';
assert(max(abs(tauFromMotors-X(:,3)))<1e-12)
response = table(times,u*ones(size(times)),X(:,3),X(:,2),rad2deg(X(:,1)),...
 'VariableNames',{'Time_s','Requested_Nm','Actual_Nm','Rate_rad_s','Angle_deg'});
disp('Constant torque step without feedback');disp(response)
Co = [B A*B A^2*B A^3*B];
Ob = [C;C*A;C*A^2;C*A^3];
disp('Controllability matrix');disp(Co)
disp('First four observability rows [C; C*A]');disp(Ob(1:4,:))
fprintf('Controllability rank = %d of 4\nObservability rank = %d of 4\n',rank(Co),rank(Ob));
assert(rank(Co)==3 && rank(Ob(1:4,:))==4)
% Checkpoint: row 3 of Ob isolates p. Subtract it from row 2 to
% isolate bias. Row 4 then lets you solve for actual torque.
R=struct('A',A,'B',B,'C',C,'D',D,'Co',Co,'Ob',Ob,'response',response,'mix',mix);
end
