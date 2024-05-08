function sensors = add_sensor(sensorname)

    switch sensorname

        case 'ADIS16500'

            sensor.accelo.name = 'ADIS16500 Accelerometer';
            sensor.accelo.range = 392; % m/s^2
            sensor.accelo.turn_on_bias_x = 58.8e-3; % m/s^2
            sensor.accelo.turn_on_bias_y = 58.8e-3; % m/s^2
            sensor.accelo.turn_on_bias_z = 58.8e-3; % m/s^2
            sensor.accelo.in_run_bias_x = 125.0e-6; % m/s^2
            sensor.accelo.in_run_bias_y = 125.0e-6; % m/s^2
            sensor.accelo.in_run_bias_z = 134.0e-6; % m/s^2
            sensor.accelo.vrw_x = 0.039; % m/s/sqrt(hr)
            sensor.accelo.vrw_y = 0.039; % m/s/sqrt(hr)
            sensor.accelo.vrw_z = 0.033; % m/s/sqrt(hr)
            sensor.accelo.noise_x = 24.8e-3; % m/s^2 rms
            sensor.accelo.noise_y = 24.8e-3; % m/s^2 rms
            sensor.accelo.noise_z = 20.3e-3; % m/s^2 rms

            sensor.gyro.name = 'ADIS16500 Gyroscope';
            sensor.gyro.range = 2000; % deg/s
            sensor.gyro.turn_on_bias_x = 0.14; % deg/s
            sensor.gyro.turn_on_bias_y = 1.4; % deg/s
            sensor.gyro.turn_on_bias_z = 0.14; % deg/s
            sensor.gyro.in_run_bias_x = 7.5; % deg/hr
            sensor.gyro.in_run_bias_y = 8.1; % deg/hr
            sensor.gyro.in_run_bias_z = 4.9; % deg/hr
            sensor.gyro.arw_x = 0.29; % deg/sqrt(hr)
            sensor.gyro.arw_y = 0.29; % deg/sqrt(hr)
            sensor.gyro.arw_z = 0.32; % deg/sqrt(hr)
            sensor.gyro.g_sensitivity_x = 0.572e-3; % (deg/s)/(m/s^2)
            sensor.gyro.g_sensitivity_y = 1.02e-3; % (deg/s)/(m/s^2)
            sensor.gyro.g_sensitivity_z = 0.408e-3; % (deg/s)/(m/s^2)
            sensor.gyro.noise_x = 152e-3; % deg/s rms
            sensor.gyro.noise_y = 152e-3; % deg/s rms
            sensor.gyro.noise_z = 181e-3; % deg/s rms

        case 'LIS3MDL'

        case 'LSM9DS1TR'

        case 'MS5607'

        case 'ZED_F9P_04B'

        otherwise
            fprintf('ERROR: Invalid sensor name!')

    end

end