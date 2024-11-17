%% runMEKF Driver file for Multiplicative Extended Kalman Filter (v1)
%   Runs only nominal attitude estimation

clear;clc;close all

%% CONFIG

fprintf('Running MEKF...\n')

config.ref_traj = open('data/JV1.mat');

config.delta_angle_posteriori = [0;0;0];
config.q_priori = [1;0;0;0];
config.P_priori = 0.01*eye(3);
config.Q = 1e-6.*eye(3);
config.R = 1.*eye(3);


%% RUN
fprintf('Simulating attitude MEKF: Run %d out of %d...\n')
log = solveAttitudeMEKF(config);

