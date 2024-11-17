function configNext = MEKFstep(config,mekfIndex)
% MEKFstep Takes a MEKF step

%% Extract variables
sensorData = config.sensorData;

delta_angle_priori = config.delta_angle_posteriori;
q_priori = config.q_priori;
P_priori = config.P_priori;
R = config.R; % measurement covariance
Q = config.Q; % process noise covariance


%% Calculate time step
if mekfIndex > 1
    delta_t = config.time(mekfIndex) - config.time(mekfIndex - 1);
else
    delta_t = 0;
end

%% Measurement

% Update sensor struct to current readings (simulates calling driver fns)
sensor.gyro = sensorData.gyro(mekfIndex,:)';
% sensor.magnetometer = sensorData.magnetometer(mekfIndex,:); % quaternion measurements for now
sensor.magnetometer = q_priori;

% Convert raw magnetometer measurement to quaternion measurement
q_magnetometer = sensor.magnetometer; % temporarily set equal to for now
gibbs_measurement = quatmultiply(q_magnetometer', quatconj(q_priori'))';
z_k = 2 .* ( gibbs_measurement(2:4) ./ gibbs_measurement(1) );


%% Update

% Calculate current measurment sensitivity
dh_dx = [delta_angle_priori(1) 0                     0;
         0                     delta_angle_priori(2) 0;
         0                     0                     delta_angle_priori(3)];

% Calculate current Kalman gain
K = P_priori * dh_dx' * (dh_dx * P_priori * dh_dx' + R);

% Calculate observed error angle
gibbs_observation = quatmultiply(q_priori', quatconj(q_priori'))';
observed_delta_angle = 2 .* ( gibbs_observation(2:4) ./ gibbs_observation(1) );

% Update error angle
delta_angle_posteriori = K * ( z_k - observed_delta_angle);

% Update error covariance
P_posteriori = (eye(3) - K * dh_dx) * P_priori;

% Update error quaternion
BigXi = getBigXi(q_priori);
q_posteriori = q_priori + 0.5 * BigXi * delta_angle_posteriori;

% Safety normalization
q_posteriori = quatnormalize(q_posteriori')';

%% Predict

% Predict next error state
F = -1 .* [0 -sensor.gyro(3) sensor.gyro(2);
           sensor.gyro(3) 0 -sensor.gyro(1);
           -sensor.gyro(2) sensor.gyro(1) 0];
BigPhi = eye(3) + F*delta_t;
delta_angle_next = F * delta_angle_posteriori * delta_t + delta_angle_posteriori;


% Predict next quaternion
BigOmega = getBigOmega(sensor.gyro);
q_next = (eye(4) + 0.5 * BigOmega * delta_t) * q_posteriori;

% Safety normalization
q_next = quatnormalize(q_next')';

% Predict next covariance
P_next = (BigPhi * P_posteriori * BigPhi') + Q;


%% Prepare next iteration
configNext = config;
configNext.q_priori = q_next;
configNext.delta_angle_priori = delta_angle_next;
configNext.P_priori = P_next;

end