function log = solveAttitudeMEKF(config)
% solveAttitudeMEKF Run MEKF for only attitude for one run

ref_traj = config.ref_traj;

%% Generate sensor data
refAccelIMUFlat = zeros(length(ref_traj.log.loggedData.time),3);
for i = 1:length(ref_traj.log.loggedData.time)
    wbfb = ref_traj.log.loggedData.angVel(i,:)';
    x1f = ref_traj.log.loggedData.posFlat(i,:)';
    v1f = ref_traj.log.loggedData.velBody(i,:)';
    a1f = ref_traj.log.loggedData.accelFlat(i,:)';
    qbf = ref_traj.log.loggedData.q_bf(i,:)';
    r12b = [ref_traj.log.loggedData.CG(i) - 1;0;0];
    v12b = [0.0069;0;0];
    [~,~,a] = state2imu(wbfb, x1f, v1f, a1f, qbf, r12b, v12b);
    refAccelIMUFlat(i,:) = a';
end
refAccelIMUFlat = ref_traj.log.loggedData.accelFlat;


% Generate sensor data
% TODO move this into the monte carlo
refPosLLA = [33.776, -84.399, 306]; % Lat Long Alt of Georgia Tech
[IMU,GPS] = getSensorModel(refPosLLA);

% Convert from flat earth to NED
refPosNED = [ref_traj.log.loggedData.posFlat(:,3), ref_traj.log.loggedData.posFlat(:,2), -1 .* ref_traj.log.loggedData.posFlat(:,1)];
refVelNED = [ref_traj.log.loggedData.velFlat(:,3), ref_traj.log.loggedData.velFlat(:,2), -1 .* ref_traj.log.loggedData.velFlat(:,1)];
refAccelIMUNED = [refAccelIMUFlat(:,3), refAccelIMUFlat(:,2), -1 .* refAccelIMUFlat(:,1)];

sensedPosLLA = GPS(refPosNED, refVelNED); % input in NED frame
sensedPosNED = lla2ned(sensedPosLLA,refPosLLA,'flat'); % assume flat earth
sensedPosFlat = [-sensedPosNED(:,3), sensedPosNED(:,2), sensedPosNED(:,1)];

% VNED = vehicle carried NED
q_fv = quaternion([0.707 0 -0.707 0]);
q_bv = quaternion(ref_traj.log.loggedData.q_bf) * q_fv;
[sensedAccel, sensedAngVel, mag_reading] = IMU(refAccelIMUNED,ref_traj.log.loggedData.angVel); %q_bv
sensedAccel(:,2) = -1.*sensedAccel(:,2);
sensedAccelTemp = sensedAccel(:,1);
sensedAccel(:,1) = sensedAccel(:,3);
sensedAccel(:,3) = sensedAccelTemp;
sensorData.posFlat = sensedPosFlat;
sensorData.accelerometer = sensedAccel - [9.8 0 0];
sensorData.gyro = sensedAngVel;
% sensorData.magnetometer = mag_reading;
config.time = ref_traj.log.loggedData.time;
config.sensorData = sensorData;

%% Pre-allocate memory for logged data
log.time = config.time;
log.q_bf = zeros([length(config.time),4]);
log.delta_angle = zeros([length(config.time),3]);

%% Run MEKF loop
for index = 1:length(config.time)

    % Run one MEKF step
    configNext = MEKFstep(config,index);

    log.q_bf(index,:) = configNext.q_priori';
    log.delta_angle(index,:) = configNext.delta_angle_priori';

end


end