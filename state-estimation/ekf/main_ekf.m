clear
clc

%%%%%%%%%% Define EKF struct (ekf) %%%%%%%%%%%%%%

%% Dimensions
ekf.nx = 2; % number of states
ekf.nz = 1; % number of measurements
ekf.nu = 0; % number of control inputs

%% Core variables
ekf.x_n = zeros([ekf.nx,1]); % current state x_n,n (nx by 1)
ekf.P_n = 1*eye(ekf.nx); % current estimate covariance P_n,n (nx by nx)
ekf.Q = 0.0001*eye(ekf.nx); % process noise covariance Q (nx by nx)
ekf.u = 0; % control input u_n (nu by 1)
ekf.G = 0; % control matrix G (nx by nu)
ekf.z = zeros([ekf.nz,1]); % measurement z_n (nz by 1)
ekf.R = 10*eye(ekf.nz); % measurement covariance R (nz by nz)

ekf.x_prev = zeros([ekf.nx,1]); % previously predicted state x_n,n-1 (nx by 1)
ekf.P_prev = zeros(ekf.nx); % previously predicted estimate covariance P_n,n-1 (nx by nx)

ekf.x_next = zeros([ekf.nx,1]); % predicted future state x_n+1,n (nx by 1)
ekf.P_next = zeros(ekf.nx); % predicted future estimate covariance P_n+1,n (nx by nx)

%% Intermediate variables
ekf.K_n = zeros([ekf.nx,ekf.nz]); % kalman gain Kn (nx by nz)
ekf.f = zeros([ekf.nx,1]);% state transition fn (nx by 1)
ekf.dfdx = zeros([ekf.nx,ekf.nx]); % linearized state transition fn (nx by nx)
ekf.h = zeros([ekf.nz,1]); % observation fn (nz by 1)
ekf.dhdx = zeros([ekf.nz,ekf.nx]); % linearized observation fn (nz by nx)

%% Plotting variables
%TODO call function that auto gens csv files
truth_data = readmatrix('1d_translation.csv'); % t velo alt
ekf.t = 0; % current time dependent on csv data
ekf.time_step = 0; % variable time step dependent on csv data
[ekf.loop_size ~] = size(truth_data); % dependent on csv data

% EKF history struct
ekf_history.x_n = zeros(ekf.loop_size,ekf.nx);

ekf_history.x_true = truth_data(:,2:3);
ekf_history.z = generate_noise(truth_data(:,3),0.01);
ekf_history.t = truth_data(:,1);

%%%%%%%%%%%% Main loop %%%%%%%%%%%%%

% Run EKF loop
for i = 1:ekf.loop_size

    % Read sensor data
    ekf.z = ekf_history.z(i);

    % Time step
    if i > 1
        ekf.time_step = ekf.t - ekf_history.t(i-1);
    end

    % Update
    ekf.h = observation_function(ekf);
    ekf.dhdx = observation_jacobian(ekf);
    ekf.K_n = kalman_gain(ekf);
    ekf.x_n = update_state(ekf);
    ekf.P_n = update_covariance(ekf);

    % Predict
    ekf.f = state_transition_function(ekf);
    ekf.dfdx = state_transition_jacobian(ekf);
    ekf.x_next = predict_state(ekf);
    ekf.P_next = predict_covariance(ekf);
    
    % Move to next time step
    if i < ekf.loop_size
        ekf.t = ekf_history.t(i+1);
    end
    ekf.x_prev = ekf.x_next;
    ekf.P_prev = ekf.P_next;


    % Update ekf history for plotting
    %ekf_history.t(i) = ekf.t; % already pregened
    ekf_history.x_n(i,:) = ekf.x_n';
    %ekf_history.z(i) = ekf.z; % already pregened

end

%% Plotting
figure

plot(ekf_history.t,ekf_history.x_true(:,2),"LineWidth",2)
hold on
plot(ekf_history.t,ekf_history.z(:),"LineWidth",2)
hold on
plot(ekf_history.t,ekf_history.x_n(:,1),"LineWidth",2)


legend('xtrue','x','z')

set(gca,'fontsize',14);
grid on
title('EKF')
xlabel('Time (seconds)')
ylabel('State')
xlim([0,10])
