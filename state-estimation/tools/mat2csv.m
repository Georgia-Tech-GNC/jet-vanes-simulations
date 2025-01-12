function raw_matrix = mat2csv(mat_file)
%mat2csv Converts trajectory mat file to raw csv of sensor data

    refTraj = open(mat_file);

    loopSize = length(refTraj.log.loggedData.time);
    refAccelIMUFlat = zeros(length(loopSize),3);
    for i = 1:loopSize
        wbfb = refTraj.log.loggedData.angVel(i,:)';
        x1f = refTraj.log.loggedData.posFlat(i,:)';
        v1f = refTraj.log.loggedData.velBody(i,:)';
        a1f = refTraj.log.loggedData.accelFlat(i,:)';
        qbf = refTraj.log.loggedData.q_bf(i,:)';
        r12b = [refTraj.log.loggedData.CG(i) - 1;0;0];
        v12b = [0.0069;0;0];
        [~,~,a] = state2imu(wbfb, x1f, v1f, a1f, qbf, r12b, v12b);
        refAccelIMUFlat(i,:) = a';
    end
    refAccelIMUFlat = refTraj.log.loggedData.accelFlat;


    % Generate sensor data
    % TODO move this into the monte carlo
    refPosLLA = [33.776, -84.399, 306]; % Lat Long Alt of Georgia Tech
    [IMU,GPS] = getSensorModel(refPosLLA);

    % Convert from flat earth to NED
    refPosNED = [refTraj.log.loggedData.posFlat(:,3), refTraj.log.loggedData.posFlat(:,2), -1 .* refTraj.log.loggedData.posFlat(:,1)];
    refVelNED = [refTraj.log.loggedData.velFlat(:,3), refTraj.log.loggedData.velFlat(:,2), -1 .* refTraj.log.loggedData.velFlat(:,1)];
    refAccelIMUNED = [refAccelIMUFlat(:,3), refAccelIMUFlat(:,2), -1 .* refAccelIMUFlat(:,1)];

    sensedPosLLA = GPS(refPosNED, refVelNED); % input in NED frame
    sensedPosNED = lla2ned(sensedPosLLA,refPosLLA,'flat'); % assume flat earth
    sensedPosFlat = [-sensedPosNED(:,3), sensedPosNED(:,2), sensedPosNED(:,1)];
    sensedVelFlat = normrnd(refTraj.log.loggedData.velFlat,0);

    % VNED = vehicle carried NED
    q_fv = quaternion([0.707 0 -0.707 0]);
    q_bv = quaternion(refTraj.log.loggedData.q_bf) * q_fv;
    [sensedAccel, sensedAngVel, mag_reading] = IMU(refAccelIMUNED,refTraj.log.loggedData.angVel); %q_bv
    sensedAccel(:,2) = -1.*sensedAccel(:,2);
    sensedAccelTemp = sensedAccel(:,1);
    sensedAccel(:,1) = sensedAccel(:,3);
    sensedAccel(:,3) = sensedAccelTemp;
    sensedData.posFlat = sensedPosFlat;
    sensedData.velFlat = sensedVelFlat; % for GPS velocity readings
    sensedData.accelerometer = sensedAccel - [9.8 0 0];
    sensedData.gyro = sensedAngVel;
    sensedData.time = refTraj.log.loggedData.time;
    
    % Smush data into big matrix
    sensedAltitude = sensedPosFlat(:,1);
    sensedAngVel = rad2deg(sensedAngVel);
    raw_matrix = [sensedData.time sensedPosLLA sensedAccel sensedAngVel sensedAltitude];

    % Convert to csv
    writematrix(raw_matrix,'raw_sensor_data.csv')

end

