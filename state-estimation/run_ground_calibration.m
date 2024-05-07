%% Load trajectory %%

% Input trajectory (aka ground trajectory is just 0)
trajectory_file = '../data/altitude_traj.csv';
trajectory = readmatrix(trajectory_file);
% TODO add logic that uses the csv trajectory if unit testing run_in_flight_ekf, but the trajectory struct
% gen'ed by trajectory generator if doing integration testing
% idea create global flag struct that signifies if its integration or unit testing

%%% SETUP %%%

% Initialize EKFs
gekf = make_ekf_struct();
% atdf = make_atdf_struct();

% General algorithm params
%TODO call function that auto gens csv files
gekf.t = 0; % current time
gekf.t_prev = 0; % previous time
gekf.dt = 0; % current variable time step
[gekf.loop_size ~] = size(trajectory);

% Add EKF sensors
gekf.gps = 0; % current gps measurement
gekf.accelerometer = 0; % current accelerometerometer measurement
atdf.gyro = 0;

% Define sensor model (stdev for now)
gekf.gps_config = 5;
gekf.accelerometer_config = 10;
gekf.gyro_config = 0.1;

% Pre allocate memory for data logging
gekf_log.x_n = zeros(gekf.loop_size,gekf.nx);

%% %%%%%%%%%%%% Main loop %%%%%%%%%%%%%

% Run EKF loop
for i = 1:gekf.loop_size

    % Calculate time step
    gekf.t = trajectory(i,1);
    if i > 1
        gekf.dt = gekf.t - gekf_t_prev;
    end
    gekf_t_prev = gekf.t;

    % Read sensor data (simulates calling driver fns)
    gekf.gps = gps_model(trajectory(i,?),gps_config);
    gekf.accelerometer = accelerometer_model(trajectory(i,?),accelerometer_config);
    rekf.gyro = gyro_model(trajectory(i,?),gyro_config);

    % Pre compensation for sensors
    % TODO currently just reading 
    % gekf.accel = reading2accel(gekf)

    %% Translational EKF step

    % Measurement
    gekf.z = [gekf.gps(1); gekf.gps(2); gekf.gps(3)];

    % Update
    gekf.h = observation_fn(gekf);
    gekf.dhdx = observation_jacob(gekf);
    gekf.K_n = kalman_gain(gekf);
    gekf.x_n = update_state(gekf);
    gekf.P_n = update_covariance(gekf);

    % Predict
    gekf.f = state_transition_fn(gekf);
    gekf.dfdx = state_transition_jacob(gekf);
    gekf.x_next = predict_state(gekf);
    gekf.P_next = predict_covariance(gekf);
    
    gekf.x_prev = gekf.x_next;
    gekf.P_prev = gekf.P_next;

    %% Data logging
    gekf_log.t(i) = ekf.t;
    gekf_log.x_n(i,:) = gekf.x_n';
    gekf_log.z(i) = gekf.z;

end

%% Plot generation


%% Local functions %%
function f = state_transition_fn(ekf)
    % Calculates next state for gnd EKF
    f1 = ekf.x_n(1) + ekf.x_n(2)*ekf.dt + 0.5*ekf.dt^2*ekf.accel(1); % 3rd term negligible
    f2 = ekf.x_n(2) + ekf.dt*ekf.accel(1);
    f3 = ekf.x_n(3) + ekf.x_n(4) + 0.5*ekf.dt^2*ekf.accel(2);
    f4 = ekf.x_n(4) + ekf.dt*ekf.accel(2);
    f5 = ekf.x_n(5) + ekf.x_n(6)*ekf.dt + 0.5*ekf.dt^2*ekf.accel(3);
    f6 = ekf.x_n(6) + ekf.dt*ekf.accel(3);

    f = [f1;f2;f3;f4;f5;f6];
end

function dfdx = state_transition_jacob(ekf)
    % Calculates state transition jacobian for gnd EKF
    dfdx = [1 ekf.dt 0 0 0 0;
            0 1 0 0 0 0;
            0 0 1 ekf.dt 0 0;
            0 0 0 1 0 0;
            0 0 0 0 1 ekf.dt;
            0 0 0 0 0 1];

end

function h = observation_fn(ekf)
    % Calculates state-to-measurement relation for gnd EKF

    h1 = ekf.x_n(1);
    h2 = ekf.x_n(3);
    h3 = ekf.x_n(5);
    
end

function dhdx = observation_jacob(ekf)
    % Calculates observation jacobian for gnd EKF
    
    dhdx = [1 0 0 0 0 0;
            0 0 1 0 0 0;
            0 0 0 0 0 1];

end