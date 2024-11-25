% Simulation to test validity of iterative LQR
%% runIterativeLQR MC simulation of iterative LQR model
clear;clc;close all

%% MISSION NAME
testConfig.missionName = 'JV1';

%% DEFINE FLAGS
testConfig.runClosedLoop = 0; % 1 - run closed loop
                              % 0 - run open loop

% Flag that enables relooping thru the ode solver to obtain
% xdot (state derivative) data in addition to the default x (state) 
% data. Disabling speeds up sims by a decent amount.
testConfig.calcXdots = 1; % 1 - reloop thru xdots
                          % 0 - don't reloop
testConfig.runLinearModel = 0;
testConfig.applyWind = 1; % 1 - apply wind effects
                          % 0 - don't apply wind
testConfig.applyPeriodicWindGusts = 0; % 1 - apply periodic wind effects
                                       % 0 - apply constant wind effects
testConfig.useLatinHyperCubeSampling = 0; % 1 - use LHS sampling
                                          % 0 - use normal random sampling
testConfig.useAero = 1; % 1 - include aerodynamic effects
                        % 0 - no aerodynamic effects
testConfig.saveToMAT = 1; % 1 - save logged data to mat file
                          % 0 - don't save logged data to mat file

testConfig.windParam = [0 5]; %enter values to test wind speeds and gust lengths
    % First parameter: wind speed (m/s)
    % Second parameter: gust length (m)

%% DEFINE CONFIG
% Num of Monte Carlo runs
numRuns = 1; %4
testConfig.numRuns = numRuns;

% Get LQR configs
you_know_what_it_is;
testConfig.trimpoint_struct_arr = trimpoint_struct_arr;

% Get nonlinear model config
testConfig.numStates = 13;
testConfig.numInputs = 3;

testConfig.tStep = 0.01; % ode solver t step
% localSimTime is for debugging purposes
testConfig.localSimTime = 6; % linear model propagation time
% note: cannot increase more than 12 sec right now bc the the LQR gain selector is only
% valid for up to 12 sec
testConfig.simTime = 6; % overall simulation end time
testConfig.simHz = 1/testConfig.tStep;
testConfig.tSpan = 0:testConfig.tStep:testConfig.simTime;

testConfig.initState = [1; % px
                      0; % py
                      0; % pz
                      0.001; % vx % 0.001
                      0; % vy
                      0; % vz
                      1; % q0
                      0; % q1
                      0; % q2
                      0; % q3
                      0.001; % wx  0.001
                      0; % wy
                      0]; % wz
testConfig.CG0 = 2.433; % initial CG from tip of nose (m)
testConfig.finalCG = 2.34; % final CG from tip of nose (m)
testConfig.length = 3.4; % length of rocket (m)
testConfig.diameter = 0.203; % m
testConfig.radius = testConfig.diameter/2;
testConfig.gravity = 9.81; % m/s^2
testConfig.g = 9.81;
testConfig.launchRail = 3.83;

% Use impulses
% impulse_x = generateImpulse(0,0.0,1,2,testConfig.tSpan);
% impulse_x(1:102) = 0; % if impulse at t-0.0, huge discontinuity occurs
% impulse_y = generateImpulse(0.0,0.00,10,200,testConfig.tSpan);
% impulse_z = generateImpulse(0,0.00,1,2,testConfig.tSpan);
% impulse_z(100:200:end) = -impulse_z(100:200:end);
% impulse_z(101:200:end) = -impulse_z(101:200:end);
% impulse_z(102:200:end) = -impulse_z(102:200:end);
% impulse_z(1:102) = 0;
% impulse_z(:) = 0;

% impulse = [impulse_x impulse_y impulse_z];
% testConfig.uSpan = impulse;

testConfig.uSpan = zeros(length(testConfig.tSpan),3);

testConfig.options = odeset('Events',@rocket_events);

testConfig.xlsxFile = 'JV1.xlsx';

%% RUN MONTE CARLOS
log = solveIterativeLQR(testConfig);

%% RUN MONTE CARLO TEST SUITE
% diagnostics = runTestSuite(log);

%% GENERATE MAT FILE (temporary bridge to nav)