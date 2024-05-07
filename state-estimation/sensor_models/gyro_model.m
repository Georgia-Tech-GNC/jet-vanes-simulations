function gyro_reading = accelerometer_model(true_state, gyro_config)

    gyro_reading = normrnd(true_state,gyro_config);

end