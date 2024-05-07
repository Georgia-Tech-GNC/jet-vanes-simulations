function gps_reading = gps_model(true_state, gps_config)

    gps_reading = normrnd(true_state,gps_config);

end