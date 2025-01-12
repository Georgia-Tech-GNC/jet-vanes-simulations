clear;clc;close all

raw_matrix = mat2csv('6dof_traj.mat');

figure(1)


subplot(3,1,1)
plot(raw_matrix(:,1),raw_matrix(:,2))
ylabel('Raw GPS Latitude (deg)')

subplot(3,1,2)
plot(raw_matrix(:,1),raw_matrix(:,3))
ylabel('Raw GPS Longitude (deg)')

subplot(3,1,3)
plot(raw_matrix(:,1),raw_matrix(:,4))
ylabel('Raw GPS Altitude (m)')

title('Raw GPS')

figure(2)
subplot(3,1,1)
plot(raw_matrix(:,1),raw_matrix(:,5:7))
ylabel('Raw accelerometer (m/s^2)')

subplot(3,1,2)
plot(raw_matrix(:,1),raw_matrix(:,8:10))
ylabel('Raw gyro (deg/s)')

subplot(3,1,3)
plot(raw_matrix(:,1),raw_matrix(:,11))
ylabel('Raw barometer (m)')

title('Raw IMU/barometer')