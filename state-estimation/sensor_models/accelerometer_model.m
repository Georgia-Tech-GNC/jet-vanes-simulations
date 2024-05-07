function accelo_reading = accelerometer_model(true_state, accelerometer_config)

    accelo_reading = normrnd(true_state,accelerometer_config);

end