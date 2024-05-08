if ~exist('GLOBAL_FLAG_SETUP','var')
    fprintf('ERROR: Jet vanes sims not setup correctly, run setup.m first!\n');
    return;
end

%% Load trajectory %%

% Input trajectory
trajectory_file = '../data/altitude_traj.csv';

% comment one out
trajectory = readmatrix(trajectory_file); % use csv file

% TODO add logic that uses the csv trajectory if unit testing run_in_flight_ekf, but the trajectory struct
% gen'ed by trajectory generator if doing integration testing
% idea create global flag struct that signifies if its integration or unit testing

% atd.q = [0.7071;0;0.7071;0];

%%% SETUP %%%

% Initialize EKFs
tekf = make_ekf_struct();
% atdf = make_atdf_struct();

% General algorithm params
%TODO call function that auto gens csv files
tekf.t = 0; % current time
tekf.t_prev = 0; % previous time
tekf.dt = 0; % current variable time step
[tekf.loop_size ~] = size(trajectory);

% Add EKF sensors
tekf.gps = 0; % current gps measurement
tekf.accelerometer = 0; % current accelerometerometer measurement
atdf.gyro = 0;

% Define sensor model (stdev for now)
tekf.gps_config = 5;
tekf.accelerometer_config = 10;
tekf.gyro_config = 0.1;

% Pre allocate memory for data logging
tekf_log.x_n = zeros(tekf.loop_size,tekf.nx);

%% %%%%%%%%%%%% Main loop %%%%%%%%%%%%%

% Run EKF loop
for i = 1:tekf.loop_size

    % Calculate time step
    tekf.t = trajectory(i,1);
    if i > 1
        tekf.dt = tekf.t - tekf_t_prev;
    end
    tekf_t_prev = tekf.t;

    % Read sensor data (simulates calling driver fns)
    tekf.gps = gps_model(trajectory(i,?),gps_config);
    tekf.accelerometer = accelerometer_model(trajectory(i,?),accelerometer_config);
    rekf.gyro = gyro_model(trajectory(i,?),gyro_config);

    % Pre compensation for sensors
    % TODO currently just reading 
    % tekf.accel = reading2accel(tekf)

    %% Translational EKF step

    % Measurement
    tekf.z = [tekf.gps(1); tekf.gps(2); tekf.gps(3)];

    % Update
    tekf.h = observation_fn(tekf);
    tekf.dhdx = observation_jacob(tekf);
    tekf.K_n = kalman_gain(tekf);
    tekf.x_n = update_state(tekf);
    tekf.P_n = update_covariance(tekf);

    % Predict
    tekf.f = state_transition_fn(tekf);
    tekf.dfdx = state_transition_jacob(tekf);
    tekf.x_next = predict_state(tekf);
    tekf.P_next = predict_covariance(tekf);
    
    tekf.x_prev = tekf.x_next;
    tekf.P_prev = tekf.P_next;

    %% Data logging
    tekf_log.t(i) = ekf.t;
    tekf_log.x_n(i,:) = tekf.x_n';
    tekf_log.z(i) = tekf.z;

end

%% Plot generation


%% Local functions %%
function f = state_transition_fn(ekf)
    % Calculates next state for translational EKF
    f1 = ekf.x_n(1) + ekf.x_n(2)*ekf.dt + 0.5*ekf.dt^2*ekf.accel(1); % 3rd term negligible
    f2 = ekf.x_n(2) + ekf.dt*ekf.accel(1);
    f3 = ekf.x_n(3) + ekf.x_n(4) + 0.5*ekf.dt^2*ekf.accel(2);
    f4 = ekf.x_n(4) + ekf.dt*ekf.accel(2);
    f5 = ekf.x_n(5) + ekf.x_n(6)*ekf.dt + 0.5*ekf.dt^2*ekf.accel(3);
    f6 = ekf.x_n(6) + ekf.dt*ekf.accel(3);

    f = [f1;f2;f3;f4;f5;f6];
end

function dfdx = state_transition_jacob(ekf)
    % Calculates state transition jacobian for translational EKF
    dfdx = [1 ekf.dt 0 0 0 0;
            0 1 0 0 0 0;
            0 0 1 ekf.dt 0 0;
            0 0 0 1 0 0;
            0 0 0 0 1 ekf.dt;
            0 0 0 0 0 1];

end

function h = observation_fn(ekf)
    % Calculates state-to-measurement relation for translational EKF

    h1 = ekf.x_n(1);
    h2 = ekf.x_n(3);
    h3 = ekf.x_n(5);
    
end

function dhdx = observation_jacob(ekf)
    % Calculates observation jacobian for translational EKF
    
    dhdx = [1 0 0 0 0 0;
            0 0 1 0 0 0;
            0 0 0 0 0 1];

end