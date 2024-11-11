function configOut = mekf_step(config,mekfIndex)
% mekf_step Takes a mekf step

sensors = config.sensors;

% Calculate time step
if ekfIndex > 1
    delta_t = sensors.t
else
    delta_t = 0;
end

% Update sensor struct to current readings (simulates calling driver fns)
sensor.gyro = sensors.gyro(mekfIndex,:);
sensor.accelerometer = sensors.accelerometer(mekfIndex,:);
sensor.gps = sensors.gps(mekfIndex,:);



%% Calculate EKF step

% Measurement

% Convert raw measurement to quaternion measurement
q_accelerometer = ;
q_magnetometer = ;
gibbs_measurement = 
z_k = 2 * ( ()./() )


end