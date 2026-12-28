%% Automated State Feedback Signal Logging

mdl = 'Quadcopter_StateFeedback';

load_system(mdl);

%% Enable Signal Logging
set_param(mdl,'SignalLogging','on');
set_param(mdl,'SignalLoggingName','logsout');
set_param(mdl,'ReturnWorkspaceOutputs','on');

%% Define Signals
% Block name, output port, logging name

signals = {
    'Attitude Kinematics',       1, 'roll';
    'Attitude Kinematics',       2, 'pitch';
    'Attitude Kinematics',       3, 'yaw';

    'Rotational Dynamics',       1, 'p';
    'Rotational Dynamics',       2, 'q';
    'Rotational Dynamics',       3, 'r';

    'Desired Roll',              1, 'roll_des';
    'Desired Pitch',             1, 'pitch_des';
    'Desire Yaw',                1, 'yaw_des';

    'State Feedback Controller', 1, 'u_cmd';

    'Propulsion System',         1, 'T_roll';
    'Propulsion System',         2, 'T_pitch';
    'Propulsion System',         3, 'T_yaw';
    'Propulsion System',         4, 'T_total';

    'Measurement Vector',        1, 'y_measured';
    'Reference Vector',          1, 'r_ref';

    'Roll Disturbance',          1, 'dist_roll';
    'Pitch Disturbance',         1, 'dist_pitch';
    'Yaw Disturbance',           1, 'dist_yaw';
};

%% Configure Logging Automatically

for i = 1:size(signals,1)

    block = [mdl '/' signals{i,1}];
    port_number = signals{i,2};
    signal_name = signals{i,3};

    try

        ports = get_param(block,'PortHandles');
        port = ports.Outport(port_number);

        set_param(port,...
            'DataLogging','on',...
            'DataLoggingNameMode','Custom',...
            'DataLoggingName',signal_name);

        fprintf('Enabled: %s\n',signal_name);

    catch ME

        fprintf('Failed: %s\n',signal_name);
        fprintf('%s\n',ME.message);

    end

end

%% Update Model
set_param(mdl,'SimulationCommand','update');

disp('Signal logging setup finished.')

%% Internal Motor Signal Logging

for i = 1:4

    motor = sprintf(...
        '%s/Propulsion System/Motor %d Dynamics',mdl,i);

    % Actual motor thrust
    ports = get_param(motor,'PortHandles');

    set_param(ports.Outport(1),...
        'DataLogging','on',...
        'DataLoggingNameMode','Custom',...
        'DataLoggingName',sprintf('F%d_actual',i));

    % Saturated motor thrust command
    sat_block = [motor '/Saturation'];

    ports = get_param(sat_block,'PortHandles');

    set_param(ports.Outport(1),...
        'DataLogging','on',...
        'DataLoggingNameMode','Custom',...
        'DataLoggingName',sprintf('F%d_sat',i));

    fprintf('Motor %d logging enabled.\n',i);

end

%% Internal Controller Signal Logging

controller = [mdl '/State Feedback Controller'];

internal_signals = {
    'State Observer',             'x_hat';
    'delta U',                    'delta_u';
    'Observer Input Saturation',  'delta_u_sat';
    'State Feedback K',           'Kx';
    'Reference N',                'Nr';
};

for i = 1:size(internal_signals,1)

    block = [controller '/' internal_signals{i,1}];
    signal_name = internal_signals{i,2};

    ports = get_param(block,'PortHandles');

    set_param(ports.Outport(1),...
        'DataLogging','on',...
        'DataLoggingNameMode','Custom',...
        'DataLoggingName',signal_name);

    fprintf('Enabled: %s\n',signal_name);

end

%% Update Model

set_param(mdl,'SimulationCommand','update');

disp('Internal signal logging complete.')
