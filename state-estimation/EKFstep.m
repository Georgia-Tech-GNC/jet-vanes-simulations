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
% different from fsw is that in flight sensor measurements need some pre
% precessing
% sensor.gps = [sensedData.posFlat(ekfIndex,:) sensedData.velFlat(ekfIndex,:)]; % pos flat
sensor.gps = sensedData.posFlat(ekfIndex,:);
sensor.accelerometer = sensedData.accelerometer(ekfIndex,:); % true acceleration
sensor.gyro = sensedData.gyro(ekfIndex,:);

%% Translational EKF step

% Measurement
tekf.z = sensor.gps'; % 6x1

% Update
tekf.h = observation_fn(tekf);
tekf.dhdx = observation_jacob(tekf);
tekf.K_n = kalman_gain(tekf);
tekf.x_n = update_state(tekf);
% temp = tekf.x_n
tekf.P_n = update_covariance(tekf);

% Predict
tekf.f = state_transition_fn(tekf,atdf,sensor);
tekf.dfdx = state_transition_jacob(tekf,atdf);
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
    a_b = sensor.accelerometer; % this is true acceleration

    velFlat_n = quat_rotate(quatconj(atdf.q_current'), [ekf.x_n(2) ekf.x_n(4) ekf.x_n(6)]);

    f1 = ekf.x_n(1) + velFlat_n(1)*ekf.dt;
    f2 = ekf.x_n(2) + ekf.dt*a_b(1);
    f3 = ekf.x_n(3) + velFlat_n(2)*ekf.dt;
    f4 = ekf.x_n(4) + ekf.dt*a_b(2);
    f5 = ekf.x_n(5) + velFlat_n(3)*ekf.dt;
    f6 = ekf.x_n(6) + ekf.dt*a_b(3);

    f = [f1;f2;f3;f4;f5;f6];
end

function dfdx = state_transition_jacob(ekf,atdf)
    % Calculates state transition jacobian for translational EKF

    dt = ekf.dt;

    q_fb = quatconj(atdf.q_current');

    q0 = q_fb(1);
    q1 = q_fb(2);
    q2 = q_fb(3);
    q3 = q_fb(4);


    dfdx = [1, dt*(2*q0^2 + 2*q1^2 - 1), 0,   dt*(2*q0*q3 + 2*q1*q2), 0,  -dt*(2*q0*q2 - 2*q1*q3)
            0,                        1, 0,                        0, 0,                        0
            0,  -dt*(2*q0*q3 - 2*q1*q2), 1, dt*(2*q0^2 + 2*q2^2 - 1), 0,   dt*(2*q0*q1 + 2*q2*q3)
            0,                        0, 0,                        1, 0,                        0
            0,   dt*(2*q0*q2 + 2*q1*q3), 0,  -dt*(2*q0*q1 - 2*q2*q3), 1, dt*(2*q0^2 + 2*q3^2 - 1)
            0,                        0, 0,                        0, 0,                        1];


end

function h = observation_fn(ekf)
    % Calculates state-to-measurement relation for translational EKF

    h1 = ekf.x_n(1);
    h2 = ekf.x_n(3);
    h3 = ekf.x_n(5);
%     h4 = ekf.x_n(4);
%     h5 = ekf.x_n(5);
%     h6 = ekf.x_n(6);

    h = [h1;h2;h3];
    
end

function dhdx = observation_jacob(ekf)
    % Calculates observation jacobian for translational EKF
    
    dhdx = [1 0 0 0 0 0;
            0 0 1 0 0 0;
            0 0 0 0 1 0];

end