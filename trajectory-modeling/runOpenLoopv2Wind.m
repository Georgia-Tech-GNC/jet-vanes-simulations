% Better version of run open loop, includes final fitted aero model, monte carlos, etc.
% run_open_loop.m to be deleted soon

clear;clc;close all

%% CONFIG

fprintf("Configuring open loop simulation...\n");

mcConfig.numStates = 13;
mcConfig.numInputs = 3;

mcConfig.tStep = 0.01;
mcConfig.endTime = 20;
mcConfig.simHz = 1/mcConfig.tStep;
mcConfig.tSpan = 0:mcConfig.tStep:mcConfig.endTime;

mcConfig.initState = [0; % px
                      0; % py
                      0; % pz
                      0.05729; % vx
                      0.001; % vy
                      0; % vz
                      1; % q0
                      0; % q1
                      0; % q2
                      0; % q3
                      0; % wx
                      0; % wy
                      0]; % wz
% TODO replace with updated thrust profile (in sharepoint)
mcConfig.wetMass = 38.87; % mass with loaded motor (kg)
mcConfig.dryMass = 30.96; % mass with emptied motor (kg)
mcConfig.CG0 = 2.433; % initial CG from tip of nose (m)
mcConfig.finalCG = 2.34; % final CG from tip of nose (m)
mcConfig.length = 3.4; % length of rocket (m)
mcConfig.diameter = 0.203; % m
mcConfig.radius = mcConfig.diameter/2;
mcConfig.gravity = 9.81; % m/s^2
mcConfig.wetMOI= [0.2109 0 0;
                  0 21.1212 0;
                  0 0 21.1202];
mcConfig.dryMOI = [0.2036 0 0;
                   0 18.99 0;
                   0 0 18.988];
% mcConfig.wetIb = [21.1212 -0.0046 -0.0005;
%                   -0.0046 0.2109 0.015;
%                   -0.0005 0.015 21.1202];
% mcConfig.dryIb = [18.99 -0.0038 -0.0005;
%                   -0.0038 0.2036 0.0118;
%                   -0.0005 0.0118 18.988];
% mcConfig.baseIb = [0.00077421 0 0;
%               0 0.0626 0;
%               0 0 0.0626];
% mcConfig.invBaseIb = [1291.6 0 0;
%                  0 16.0 0;
%                  0 0 16.0];
mcConfig.g = 9.81;
mcConfig.peakThrust = 2262; % N
mcConfig.burnTime = 13.1;
mcConfig.thrustCurve = generate_thrust_curve(mcConfig.peakThrust, mcConfig.burnTime); %2000 N T_max, 13 seconds burn time


mcConfig.uSpan = zeros(length(mcConfig.tSpan),3);

mcConfig.wParam = zeros(0,2); % For Discrete Wind Gust Model

mcConfig.options = odeset('Events', @rocket_events);

mcConfig.xlsxFile = 'dummyAttitudeParamsWind.xlsx';
mcConfig.xlsxFile2 = 'dummyAttitudeParamsGustModel.xlsx';

%% RUN MONTE CARLOS

% Set to 1 if running singular simulation
numRuns = 4;
calcXdots = 1; % speeds up sims if turned off, but loses some plotting ability
log = solveOpenLoopWind(mcConfig,numRuns,calcXdots);

% save('6dof_traj.mat','log')