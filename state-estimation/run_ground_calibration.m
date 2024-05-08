if ~exist('GLOBAL_FLAG_SETUP','var')
    fprintf('ERROR: Jet vanes sims not setup correctly, run setup.m first!\n');
    return;
end

%% Load trajectory %%

% Input trajectory
trajectory_file = '../data/ground_traj.csv';
trajectory = readmatrix(trajectory_file);

%%% SETUP %%%

% Initialize EKFs
gekf.x_n = [0;0;0;0.001;0.001;0.001;0;0;0;0.001;0.001;0.001;0;0;0;0.001;0.001;0.001];
gekf.P_n = 1*eye(ekf.nx);
gekf.Q = 1*eye(ekf.nx);
gekf.R = (sensor.gps.stdev^2)*eye(ekf.nz);
gekf.R = [gekf.accelerometer_config 0 0 0 0 0 0 0 0;
          0 gekf.accelerometer_config 0 0 0 0 0 0 0;
          0 0 gekf.accelerometer_config 0 0 0 0 0 0;
          0 0 0 gekf.gyro_config 0 0 0 0 0;
          0 0 0 0 gekf.gyro_config 0 0 0 0;
          0 0 0 0 0 gekf.gyro_config 0 0 0;
          0 0 0 0 0 0 gekf.magneto_config 0 0;
          0 0 0 0 0 0 0 gekf.magneto_config 0;
          0 0 0 0 0 0 0 0 0 gekf.magneto_config];
[gekf gekf_log] = make_ekf_struct(nx=18, nz=9, nu=0, x_n=gekf.x_n, P_n=gekf.P_n, Q=gekf.Q, R=gekf.R, trajectory=trajectory);

% Add EKF sensors
gekf.gps = 0; % current gps measurement
gekf.accelerometer = 0; % current accelerometerometer measurement
gekf.gyro = 0;
gekf.magneto = 0;

% Define sensor model (stdev for now)
gekf.gps_config = 0.1;
gekf.accelerometer_config = 0.1;
gekf.gyro_config = 0.1;
gekf.magneto_config = 0.1;

%% %%%%%%%%%%%% Main loop %%%%%%%%%%%%%

% Run EKF loop
for i = 1:gekf.loop_size

    % Calculate time step
    gekf.t = trajectory(i,1);
    if i > 1
        gekf.dt = gekf.t - gekf.t_prev;
    end
    gekf.t_prev = gekf.t;

    % Read sensor data (simulates calling driver fns)
    gekf.gps = gps_model(trajectory(i,2:4),gps_config);
    gekf.accelerometer = accelerometer_model(trajectory(i,5:7),accelerometer_config);
    gekf.gyro = gyro_model(trajectory(i,8:10),gyro_config);
    gekf.magneto = magneto_model(trajectory(i,11:13),magneto_config);

    % Pre compensation for sensors
    % TODO currently just reading 
    % gekf.accel = reading2accel(gekf)

    %% Ground EKF step

    % Measurement
    gekf.z = [gekf.accelerometer(1);
              gekf.accelerometer(2);
              gekf.accelerometer(3);
              gekf.gyro(1);
              gekf.gyro(2);
              gekf.gyro(3);
              gekf.magneto(1);
              gekf.magneto(2);
              gekf.magneto(3);];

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
    gekf_log.z(i) = gekf.z';

end

%% Plot generation


%% Local functions %%
function f = state_transition_fn(ekf)
    % Calculates next state for ground EKF

    f = [ekf.x_n(1) + ekf.dt*ekf.x_n(4);
         ekf.x_n(2) + ekf.dt*ekf.x_n(5);
         ekf.x_n(3) + ekf.dt*ekf.x_n(6);
         ekf.x_n(4);
         ekf.x_n(5);
         ekf.x_n(6);
         ekf.x_n(7) + ekf.dt*ekf.x_n(10);
         ekf.x_n(8) + ekf.dt*ekf.x_n(11);
         ekf.x_n(9) + ekf.dt*ekf.x_n(12);
         ekf.x_n(10);
         ekf.x_n(11);
         ekf.x_n(12);
         ekf.x_n(13) + ekf.dt*ekf.x_n(16);
         ekf.x_n(14) + ekf.dt*ekf.x_n(17);
         ekf.x_n(15) + ekf.dt*ekf.x_n(18);
         ekf.x_n(16);
         ekf.x_n(17);
         ekf.x_n(18)];
end

function dfdx = state_transition_jacob(ekf)
    % Calculates state transition jacobian for ground EKF

    dfdx = [[1, 0, 0, ekf.dt,  0,  0, 0, 0, 0,  0,  0,  0, 0, 0, 0,  0,  0,  0];
            [0, 1, 0,  0, ekf.dt,  0, 0, 0, 0,  0,  0,  0, 0, 0, 0,  0,  0,  0];
            [0, 0, 1,  0,  0, ekf.dt, 0, 0, 0,  0,  0,  0, 0, 0, 0,  0,  0,  0];
            [0, 0, 0,  1,  0,  0, 0, 0, 0,  0,  0,  0, 0, 0, 0,  0,  0,  0];
            [0, 0, 0,  0,  1,  0, 0, 0, 0,  0,  0,  0, 0, 0, 0,  0,  0,  0];
            [0, 0, 0,  0,  0,  1, 0, 0, 0,  0,  0,  0, 0, 0, 0,  0,  0,  0];
            [0, 0, 0,  0,  0,  0, 1, 0, 0, ekf.dt,  0,  0, 0, 0, 0,  0,  0,  0];
            [0, 0, 0,  0,  0,  0, 0, 1, 0,  0, ekf.dt,  0, 0, 0, 0,  0,  0,  0];
            [0, 0, 0,  0,  0,  0, 0, 0, 1,  0,  0, ekf.dt, 0, 0, 0,  0,  0,  0];
            [0, 0, 0,  0,  0,  0, 0, 0, 0,  1,  0,  0, 0, 0, 0,  0,  0,  0];
            [0, 0, 0,  0,  0,  0, 0, 0, 0,  0,  1,  0, 0, 0, 0,  0,  0,  0];
            [0, 0, 0,  0,  0,  0, 0, 0, 0,  0,  0,  1, 0, 0, 0,  0,  0,  0];
            [0, 0, 0,  0,  0,  0, 0, 0, 0,  0,  0,  0, 1, 0, 0, ekf.dt,  0,  0];
            [0, 0, 0,  0,  0,  0, 0, 0, 0,  0,  0,  0, 0, 1, 0,  0, ekf.dt,  0];
            [0, 0, 0,  0,  0,  0, 0, 0, 0,  0,  0,  0, 0, 0, 1,  0,  0, ekf.dt];
            [0, 0, 0,  0,  0,  0, 0, 0, 0,  0,  0,  0, 0, 0, 0,  1,  0,  0];
            [0, 0, 0,  0,  0,  0, 0, 0, 0,  0,  0,  0, 0, 0, 0,  0,  1,  0];
            [0, 0, 0,  0,  0,  0, 0, 0, 0,  0,  0,  0, 0, 0, 0,  0,  0,  1]];
    

end

function h = observation_fn(ekf)
    % Calculates state-to-measurement relation for translational EKF

    h = [0 + ekf.x_n(1);
         0 + ekf.x_n(2);
         9.8 + ekf.x_n(3);
         0 + ekf.x_n(7);
         0 + ekf.x_n(8);
         0 + ekf.x_n(9);
         ekf.mx0 + ekf.x_n(13);
         ekf.my0 + ekf.x_n(14);
         ekf.mz0 + ekf.x_n(15)];
    
end

function dhdx = observation_jacob(ekf)
    % Calculates observation jacobian for translational EKF
    
    dhdx = [[1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0]
            [0, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0]
            [0, 0, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0]
            [0, 0, 0, 0, 0, 0, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0]
            [0, 0, 0, 0, 0, 0, 0, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0]
            [0, 0, 0, 0, 0, 0, 0, 0, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0]
            [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1, 0, 0, 0, 0, 0]
            [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1, 0, 0, 0, 0]
            [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1, 0, 0, 0]];

end

% function f = state_transition_fn(ekf)
%     % Calculates next state for ground EKF
% 
%     f = [PN;
%          PE;
%          PD;
%          q0 + dt*q1*(gbx/2 - gx/2) + dt*q2*(gby/2 - gy/2) + dt*q3*(gbz/2 - gz/2);
%          q1 - dt*q0*(gbx/2 - gx/2) + dt*q3*(gby/2 - gy/2) - dt*q2*(gbz/2 - gz/2);
%          q2 - dt*q3*(gbx/2 - gx/2) - dt*q0*(gby/2 - gy/2) + dt*q1*(gbz/2 - gz/2);
%          q3 + dt*q2*(gbx/2 - gx/2) - dt*q1*(gby/2 - gy/2) - dt*q0*(gbz/2 - gz/2);
%          abx + dt*abrx;
%          aby + dt*abry;
%          abz + dt*abrz;
%          abrx;
%          abry;
%          abrz;
%          gbx + dt*gbrx;
%          gby + dt*gbry;
%          gbz + dt*gbrz;
%          gbrx;
%          gbry;
%          gbrz;
%          mbx + dt*mbrx;
%          mby + dt*mbry;
%          mbz + dt*mbrz;
%          mbrx;
%          mbry;
%          mbrz];
% end

% function dfdx = state_transition_jacob(ekf)
%     % Calculates state transition jacobian for ground EKF
% 
%     dfdx = [[1, 0, 0,                  0,                  0,                  0,                  0, 0, 0, 0,  0,  0,  0,          0,          0,          0,  0,  0,  0, 0, 0, 0,  0,  0,  0];
%             [0, 1, 0,                  0,                  0,                  0,                  0, 0, 0, 0,  0,  0,  0,          0,          0,          0,  0,  0,  0, 0, 0, 0,  0,  0,  0];
%             [0, 0, 1,                  0,                  0,                  0,                  0, 0, 0, 0,  0,  0,  0,          0,          0,          0,  0,  0,  0, 0, 0, 0,  0,  0,  0];
%             [0, 0, 0,                  1,  dt*(gbx/2 - gx/2),  dt*(gby/2 - gy/2),  dt*(gbz/2 - gz/2), 0, 0, 0,  0,  0,  0,  (dt*q1)/2,  (dt*q2)/2,  (dt*q3)/2,  0,  0,  0, 0, 0, 0,  0,  0,  0];
%             [0, 0, 0, -dt*(gbx/2 - gx/2),                  1, -dt*(gbz/2 - gz/2),  dt*(gby/2 - gy/2), 0, 0, 0,  0,  0,  0, -(dt*q0)/2,  (dt*q3)/2, -(dt*q2)/2,  0,  0,  0, 0, 0, 0,  0,  0,  0];
%             [0, 0, 0, -dt*(gby/2 - gy/2),  dt*(gbz/2 - gz/2),                  1, -dt*(gbx/2 - gx/2), 0, 0, 0,  0,  0,  0, -(dt*q3)/2, -(dt*q0)/2,  (dt*q1)/2,  0,  0,  0, 0, 0, 0,  0,  0,  0];
%             [0, 0, 0, -dt*(gbz/2 - gz/2), -dt*(gby/2 - gy/2),  dt*(gbx/2 - gx/2),                  1, 0, 0, 0,  0,  0,  0,  (dt*q2)/2, -(dt*q1)/2, -(dt*q0)/2,  0,  0,  0, 0, 0, 0,  0,  0,  0];
%             [0, 0, 0,                  0,                  0,                  0,                  0, 1, 0, 0, dt,  0,  0,          0,          0,          0,  0,  0,  0, 0, 0, 0,  0,  0,  0];
%             [0, 0, 0,                  0,                  0,                  0,                  0, 0, 1, 0,  0, dt,  0,          0,          0,          0,  0,  0,  0, 0, 0, 0,  0,  0,  0];
%             [0, 0, 0,                  0,                  0,                  0,                  0, 0, 0, 1,  0,  0, dt,          0,          0,          0,  0,  0,  0, 0, 0, 0,  0,  0,  0];
%             [0, 0, 0,                  0,                  0,                  0,                  0, 0, 0, 0,  1,  0,  0,          0,          0,          0,  0,  0,  0, 0, 0, 0,  0,  0,  0];
%             [0, 0, 0,                  0,                  0,                  0,                  0, 0, 0, 0,  0,  1,  0,          0,          0,          0,  0,  0,  0, 0, 0, 0,  0,  0,  0];
%             [0, 0, 0,                  0,                  0,                  0,                  0, 0, 0, 0,  0,  0,  1,          0,          0,          0,  0,  0,  0, 0, 0, 0,  0,  0,  0];
%             [0, 0, 0,                  0,                  0,                  0,                  0, 0, 0, 0,  0,  0,  0,          1,          0,          0, dt,  0,  0, 0, 0, 0,  0,  0,  0];
%             [0, 0, 0,                  0,                  0,                  0,                  0, 0, 0, 0,  0,  0,  0,          0,          1,          0,  0, dt,  0, 0, 0, 0,  0,  0,  0];
%             [0, 0, 0,                  0,                  0,                  0,                  0, 0, 0, 0,  0,  0,  0,          0,          0,          1,  0,  0, dt, 0, 0, 0,  0,  0,  0];
%             [0, 0, 0,                  0,                  0,                  0,                  0, 0, 0, 0,  0,  0,  0,          0,          0,          0,  1,  0,  0, 0, 0, 0,  0,  0,  0];
%             [0, 0, 0,                  0,                  0,                  0,                  0, 0, 0, 0,  0,  0,  0,          0,          0,          0,  0,  1,  0, 0, 0, 0,  0,  0,  0];
%             [0, 0, 0,                  0,                  0,                  0,                  0, 0, 0, 0,  0,  0,  0,          0,          0,          0,  0,  0,  1, 0, 0, 0,  0,  0,  0];
%             [0, 0, 0,                  0,                  0,                  0,                  0, 0, 0, 0,  0,  0,  0,          0,          0,          0,  0,  0,  0, 1, 0, 0, dt,  0,  0];
%             [0, 0, 0,                  0,                  0,                  0,                  0, 0, 0, 0,  0,  0,  0,          0,          0,          0,  0,  0,  0, 0, 1, 0,  0, dt,  0];
%             [0, 0, 0,                  0,                  0,                  0,                  0, 0, 0, 0,  0,  0,  0,          0,          0,          0,  0,  0,  0, 0, 0, 1,  0,  0, dt];
%             [0, 0, 0,                  0,                  0,                  0,                  0, 0, 0, 0,  0,  0,  0,          0,          0,          0,  0,  0,  0, 0, 0, 0,  1,  0,  0];
%             [0, 0, 0,                  0,                  0,                  0,                  0, 0, 0, 0,  0,  0,  0,          0,          0,          0,  0,  0,  0, 0, 0, 0,  0,  1,  0];
%             [0, 0, 0,                  0,                  0,                  0,                  0, 0, 0, 0,  0,  0,  0,          0,          0,          0,  0,  0,  0, 0, 0, 0,  0,  0,  1]];
% 
% 
% end