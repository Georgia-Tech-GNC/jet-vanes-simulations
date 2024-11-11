function configOut = EKFstep(config,ekfIndex)
% EKFstep Takes an EKF step

tekf = config.tekf;
atdf = config.atdf;
sensedData = config.sensedData;

% Calculate time step
tekf.t = sensedData.time(ekfIndex); % current time
atdf.t = tekf.t;
if ekfIndex > 1
    tekf.dt = tekf.t - tekf.t_prev;
    atdf.dt = tekf.dt;
end
tekf.t_prev = tekf.t;
atdf.t_prev = atdf.t;

% Update sensor struct to current readings (simulates calling driver fns)
sensor.gps = sensedData.posFlat(ekfIndex,:);
sensor.accelerometer = sensedData.accelerometer(ekfIndex,:);
sensor.gyro = sensedData.gyro(ekfIndex,:);

%% Translational EKF step

% Measurement
tekf.z = sensor.gps';

% Update
tekf.h = observation_fn(tekf);
tekf.dhdx = observation_jacob(tekf);
tekf.K_n = kalman_gain(tekf);
tekf.x_n = update_state(tekf);
% temp = tekf.x_n
tekf.P_n = update_covariance(tekf);

% Predict
tekf.f = state_transition_fn(tekf,atdf,sensor);
tekf.dfdx = state_transition_jacob(tekf);
tekf.x_next = predict_state(tekf);
tekf.P_next = predict_covariance(tekf);

tekf.x_prev = tekf.x_next;
tekf.P_prev = tekf.P_next;

%% Attitude Update

atdf.q_delt = gyroToInstantaneousRotationQuat(sensor.gyro(1), sensor.gyro(2), sensor.gyro(3), atdf.dt);

atdf.q_new = quatMultiply(atdf.q_current, atdf.q_delt);
atdf.q_current = atdf.q_new;

%% Log data
% This is why MATLAB is bad, you can just modify structs with ease and
% cause bugs like this
% want to output a config struct with an updated tekf and atdf
configOut = config; % make sure everything else in the config output remains the same
configOut.tekf = tekf;
% temp = configOut.tekf.x_n
configOut.atdf = atdf;

end

%% Local functions

function f = state_transition_fn(ekf,atdf,sensor)
    % Calculates next state for translational EKF
    a_b = sensor.accelerometer;

%     a_f = quat_rotate(atdf.q_current',a_b);
    a_f = a_b;

    f1 = ekf.x_n(1) + ekf.x_n(2)*ekf.dt + 0.5*ekf.dt^2*a_f(1); % 3rd term negligible
    f2 = ekf.x_n(2) + ekf.dt*a_f(1);
    f3 = ekf.x_n(3) + ekf.x_n(4)*ekf.dt + 0.5*ekf.dt^2*a_f(2);
    f4 = ekf.x_n(4) + ekf.dt*a_f(2);
    f5 = ekf.x_n(5) + ekf.x_n(6)*ekf.dt + 0.5*ekf.dt^2*a_f(3);
    f6 = ekf.x_n(6) + ekf.dt*a_f(3);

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

    h = [h1;h2;h3];
    
end

function dhdx = observation_jacob(ekf)
    % Calculates observation jacobian for translational EKF
    
    dhdx = [1 0 0 0 0 0;
            0 0 1 0 0 0;
            0 0 0 0 1 0];

end