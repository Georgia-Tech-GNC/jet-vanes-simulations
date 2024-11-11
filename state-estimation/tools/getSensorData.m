sensorData = getSensorData(refTraj)
% getSensorData Generate sensor data from a reference trajectory

refTraj = refTraj.log.loggedData;

[IMU,GPS] = getSensorModel(refPosLLA);


sensorData.length = length(refTraj.time);

GPS(refPosNED, refVelNED);


end