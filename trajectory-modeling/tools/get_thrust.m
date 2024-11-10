function [T]= get_thrust(thrust_curve, elapsed_time, motor_burn_time)

thrustTable =  [0.0, 0.457288                       %data for AeroTech N1000W Motor on www.thrustcurve.org
                0.152, 0.314574;
                0.162, 40.2069;
                0.164, 148.3954;
                0.168, 598.904;
                0.172, 890.058;
                0.176, 995.096;
                0.178, 1158.031;
                0.182, 1342.306;
                0.19, 1556.716;
                0.222, 1959.8;
                0.234, 2050.53;
                0.254, 2111.01;
                0.308, 2119.9;
                0.356, 2073.29;
                0.47, 2091.07;
                0.528, 1989.543;
                0.582, 1825.825;
                0.648, 1733.526;
                0.782, 1658.07;
                0.892, 1701.725;
                0.914, 1633.231;
                0.966, 1669.558;
                1.7839, 1594.076;
                1.8239, 1551.156;
                3.1999, 1533.43;
                5.4538, 1378.986];

thrustTime = thrustTable(:,1);

if any(thrustTime == elapsed_time)                          %if given elapsed time already matches data point on table

    T = thrustTable(thrustTime == elapsed_time,2);

else

    timeDif = thrustTime - elapsed_time;                        %if given elapsed time doesn't match any given data points on table

    [lowerTime,lowerIndex] = max(thrustTime(timeDif < 0));      %find time just below given time on table
    [upperTime,~] = min(thrustTime(timeDif > 0));               %find time just above given time on table

    upperIndex = lowerIndex + 1;

    lowerThrust = thrustTable(lowerIndex,2);                    %find thrust at time just below given time on table
    upperThrust = thrustTable(upperIndex,2);                    %find thrust at time jsut above given time on table
    
    T = (((upperThrust - lowerThrust)./(upperTime - lowerTime)).*(elapsed_time - lowerTime)) + lowerThrust;
    %linear interpolation function^

end

end