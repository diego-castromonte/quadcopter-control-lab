%% Quadcopter Control Lab
% Run this script from the project root. Keep the full tuning result R.
clearvars -except R
clc;
close all;

%% Controller selection
use_optimized = true;  % false restores the original initialization scripts

%% Project directory and paths
project_root = fileparts(mfilename('fullpath'));
%% Add Project Paths
addpath(fullfile(project_root,'MATLAB'));
addpath(fullfile(project_root,'MATLAB','experiments'));
addpath(fullfile(project_root,'MATLAB','optimization'));
addpath(fullfile(project_root,'SIMULINK'));
%% Initialize the original designs first
drone_parameters;
pid_controller;
simulation_parameters;
quadcopter_state_space;
state_feedback;
observer_design;
integral_state_feedback;

%% Apply selected gains after all design scripts
mode_name = 'Original';
if use_optimized
    results_dir = fullfile(project_root,'RESULTS');
    optimized_file = fullfile(results_dir,'Optimized_Controllers.mat');
    if isfile(optimized_file)
        saved = load(optimized_file);
        if isfield(saved,'R')
            chosen = saved.R;
        else
            error('Expected R in %s. Check the saved tuning results.',optimized_file);
        end
        gain_source = optimized_file;
    else
        if exist('R','var') && acceptedPair(R)
            chosen = R;
            gain_source = 'accepted workspace result R';
        else
            [file_name,file_dir] = uigetfile('*.mat',...
                'Select tuning.mat from the successful quad run',fullfile(results_dir,'*.mat'));
            if isequal(file_name,0)
                error('No file selected. Choose a successful tuning.mat or set use_optimized = false.');
            end
            gain_source = fullfile(file_dir,file_name);
            saved = load(gain_source,'R');
            assert(isfield(saved,'R'),'Select tuning.mat containing R for both controllers.');
            chosen = saved.R;
        end
    end
    assert(acceptedPair(chosen),'Both controllers must have passed validation. Check the selected run.');
    PID_opt = chosen.PID.selected;
    SF_opt = chosen.SF.selected;
    for axis_name = ["roll","pitch","yaw"]
        for key = ["Kp_"+axis_name+"_angle","Kp_"+axis_name+"_rate",...
                   "Ki_"+axis_name+"_rate","Kaw_"+axis_name]
            checkGain(PID_opt,key,[1 1]);
        end
    end
    checkGain(SF_opt,'Kx_int',[4 10]);
    checkGain(SF_opt,'Ki_int',[4 3]);
    checkGain(SF_opt,'Kaw_sf',[3 4]);
    checkGain(SF_opt,'N',[4 3]);
    checkGain(SF_opt,'ref_rate_limit',[1 1]);
    assert(SF_opt.ref_rate_limit>0,'Reference slew rate must be positive.');
    % The original 10-state model shares N. The tuner held N fixed.
    assert(norm(N-SF_opt.N,'fro')<=1e-8*max(1,norm(N,'fro')),...
        'Saved N differs from original N. Check the plant and baseline design before sharing N.');
    active_poles = eig(A_int-B_int*[SF_opt.Kx_int SF_opt.Ki_int]);
    assert(all(real(active_poles)<0),'Saved gains fail the linear augmented stability check.');
    old_poles = chosen.SF.selectedPoles(:);
    assert(numel(old_poles)==13 && all(isfinite(old_poles)) && ...
        max(min(abs(active_poles(:)-old_poles.'),[],2))<1e-4 && ...
        max(min(abs(active_poles(:)-old_poles.'),[],1))<1e-4,...
        'Saved and recomputed poles disagree. Check the plant and saved design.');

    PID_parameters = chosen.PID.candidate;
    SF_parameters = chosen.SF.candidate;
    SF_poles = active_poles;
    controller_comparison = chosen.comparison;
    if ~isfile(optimized_file)
        if ~isfolder(results_dir), mkdir(results_dir); end
        savePair(optimized_file,chosen,PID_opt,SF_opt,PID_parameters,...
            SF_parameters,SF_poles,controller_comparison);
        fprintf('Saved validated gains to %s\n',optimized_file);
    end
    Kp_roll_angle = PID_opt.Kp_roll_angle;
    Kp_pitch_angle = PID_opt.Kp_pitch_angle;
    Kp_yaw_angle = PID_opt.Kp_yaw_angle;
    Kp_roll_rate = PID_opt.Kp_roll_rate;
    Kp_pitch_rate = PID_opt.Kp_pitch_rate;
    Kp_yaw_rate = PID_opt.Kp_yaw_rate;
    Ki_roll_rate = PID_opt.Ki_roll_rate;
    Ki_pitch_rate = PID_opt.Ki_pitch_rate;
    Ki_yaw_rate = PID_opt.Ki_yaw_rate;
    Kaw_roll = PID_opt.Kaw_roll;
    Kaw_pitch = PID_opt.Kaw_pitch;
    Kaw_yaw = PID_opt.Kaw_yaw;
    Kx_int = SF_opt.Kx_int;
    Ki_int = SF_opt.Ki_int;
    Kaw_sf = SF_opt.Kaw_sf;
    ref_rate_limit = SF_opt.ref_rate_limit;
    N = SF_opt.N;
    integral_pole = SF_parameters.IntegralPoleMagnitude;
    kaw_sf = SF_parameters.AWgain;
    zeta_int = SF_parameters.Damping;
    wn_int = SF_parameters.NaturalFrequency;
    fast_int = SF_parameters.FastPoleMagnitude;
    p1_int = wn_int*(-zeta_int+1i*sqrt(1-zeta_int^2));
    p2_int = conj(p1_int);
    P_int = [repmat([p1_int p2_int],1,3), -fast_int*ones(1,4), -integral_pole*ones(1,3)];
    mode_name = 'Optimized';
    clear chosen saved
end

%% Recompute active linear design poles
K_int_aug = [Kx_int Ki_int];
Acl_int = A_int-B_int*K_int_aug;
lambda_int_cl = eig(Acl_int);
stable_int = all(real(lambda_int_cl)<0);
lambda_int_active = lambda_int_cl;
lambda_cl = eig(A-B*K);
lambda_observer = eig(A_obs);

%% System summary
fprintf('\n========== QUADCOPTER CONTROL LAB ==========\n');
fprintf('PID and enhanced state feedback: %s\n',mode_name);
if use_optimized
    fprintf('Gain source: %s\n',gain_source);
    disp(SF_parameters)
end
fprintf('Original 10-state controller and observer: baseline design\n');
fprintf('\n--- Physical Parameters ---\n');
fprintf('Total Mass: %.3f kg\n',m);
fprintf('Hover Thrust: %.3f N\n',T_hover);
fprintf('Hover Thrust per Motor: %.3f N\n',F_hover);
fprintf('Maximum Motor Thrust: %.3f N\n',F_max);
fprintf('\n--- System Properties ---\n');
fprintf('Number of States: %d\n',size(A,1));
fprintf('Number of Inputs: %d\n',size(B,2));
fprintf('Number of Outputs: %d\n',size(C,1));
fprintf('Controllability Rank: %d\n',rank_Co);
fprintf('Observability Rank: %d\n',rank_Ob);
fprintf('\n--- Active PID gains ---\n');
disp(table([Kp_roll_angle;Kp_pitch_angle;Kp_yaw_angle],...
    [Kp_roll_rate;Kp_pitch_rate;Kp_yaw_rate],...
    [Ki_roll_rate;Ki_pitch_rate;Ki_yaw_rate],[Kaw_roll;Kaw_pitch;Kaw_yaw],...
    'VariableNames',{'AngleP','RateP','RateI','AW'},'RowNames',{'Roll','Pitch','Yaw'}))
fprintf('\n--- Linear stability checks ---\n');
fprintf('Original 10-state feedback stable: %d\n',all(real(lambda_cl)<0));
fprintf('Observer stable: %d\n',all(real(lambda_observer)<0));
fprintf('Original controller/observer system stable: %d\n',all(real(lambda_aug)<0));
fprintf('Active 13-state integral feedback stable: %d\n',all(real(lambda_int_active)<0));
fprintf('Reference slew limit: %.6f rad/s\n',ref_rate_limit);
disp('Active 13-state feedback poles')
disp(lambda_int_active)
fprintf('Initialization Complete.\n============================================\n');

%% Optional analysis and models
% performance_analysis;
% open_system('Quadcopter_PID');
% open_system('Quadcopter_StateFeedback');
% open_system('Quadcopter_EnhancedSF');

function ok = acceptedPair(x)
ok = isstruct(x) && isscalar(x) && all(isfield(x,{'PID','SF','comparison'})) ...
    && isfield(x.PID,'passed') && isfield(x.SF,'passed') && x.PID.passed && x.SF.passed;
end

function checkGain(g,key,sz)
assert(isfield(g,key),'Missing gain %s.',key);
validateattributes(g.(key),{'numeric'},{'real','finite','size',sz},'main',char(key));
end

function savePair(pathname,R,PID_opt,SF_opt,PID_parameters,SF_parameters,SF_poles,controller_comparison)
assert(~isfile(pathname),'Existing controller file was preserved.');
save(pathname,'R','PID_opt','SF_opt','PID_parameters','SF_parameters','SF_poles','controller_comparison');
end
%% Experimental Outer Loop PI Controller
Ki_roll_angle = 4;
Kaw_roll_angle = 4;

Kd_roll_angle = 0.1;
Tf_roll_angle = 0.02;