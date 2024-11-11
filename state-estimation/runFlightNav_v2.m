clear;clc;close all

%% CONFIG
fprintf('Running in flight navigation...\n')

% Get reference trajectory data
refTraj = open('data/correct_1d_flight.mat');

mcConfig.loopSize = length(refTraj.log.loggedData.time);

% Generate sensor data
% TODO move this into the monte carlo
refPosLLA = [33.776, -84.399, 306]; % Lat Long Alt of Georgia Tech
[IMU,GPS] = getSensorModel(refPosLLA);

sensorData = getSensorData(refTraj);