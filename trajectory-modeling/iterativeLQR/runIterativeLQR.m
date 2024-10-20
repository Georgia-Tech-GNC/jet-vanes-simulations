% Simulation to test validity of iterative LQR
%% runIterativeLQR MC simulation of iterative LQR model

clear;clc;close all

%% DEFINE CONFIG

testConfig.runClosedLoop = 1; % 1 - run closed loop
                              % 0 - run open loop

% Flag that enables relooping thru the ode solver to obtain
% xdot (state derivative) data in addition to the default x (state) 
% data. Disabling speeds up sims by a decent amount.
testConfig.calcXdots = 1; % 1 - reloop thru xdots
                          % 0 - don't reloop
testConfig.runLinearModel = 0;
testConfig.applyWind = 0; % 1 - apply wind effects
                          % 0 - don't apply wind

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
testConfig.localSimTime = 12; % linear model propagation time
% note: cannot increase more than 12 sec right now bc the the LQR gain selector is only
% valid for up to 12 sec
testConfig.simTime = 12; % overall simulation end time
testConfig.simHz = 1/testConfig.tStep;
testConfig.tSpan = 0:testConfig.tStep:testConfig.simTime;

testConfig.initState = [0; % px
                      0; % py
                      0; % pz
                      0.05729; % vx
                      0; % vy
                      0; % vz
                      1; % q0
                      0; % q1
                      0; % q2
                      0; % q3
                      0; % wx
                      0; % wy
                      0]; % wz
% TODO replace with updated thrust profile (in sharepoint)
testConfig.wetMass = 38.87; % mass with loaded motor (kg)
testConfig.dryMass = 30.96; % mass with emptied motor (kg)
testConfig.CG0 = 2.433; % initial CG from tip of nose (m)
testConfig.finalCG = 2.34; % final CG from tip of nose (m)
testConfig.length = 3.4; % length of rocket (m)
testConfig.diameter = 0.203; % m
testConfig.radius = testConfig.diameter/2;
testConfig.gravity = 9.81; % m/s^2
testConfig.wetMOI= [0.2109 0 0;
                  0 21.1212 0;
                  0 0 21.1202];
testConfig.dryMOI = [0.2036 0 0;
                   0 18.99 0;
                   0 0 18.988];
testConfig.g = 9.81;
testConfig.peakThrust = 2262; % N
testConfig.burnTime = 13.1;
testConfig.thrustCurve = generate_thrust_curve(testConfig.peakThrust, testConfig.burnTime); %2000 N T_max, 13 seconds burn time

% Use impulses
impulse_x = generateImpulse(0,0.0,20,2,testConfig.tSpan);
impulse_x(1) = 0; % if impulse at t-0.0, huge discontinuity occurs
impulse_y = generateImpulse(0.0,0.00,10,200,testConfig.tSpan);
impulse_z = generateImpulse(5,0.00,1,2,testConfig.tSpan);
impulse_z(100:200:end) = -impulse_z(100:200:end);
impulse_z(101:200:end) = -impulse_z(101:200:end);
impulse_z(102:200:end) = -impulse_z(102:200:end);
impulse_z(1:102) = 0;
impulse_z(:) = 0;

impulse = [impulse_x impulse_y impulse_z];
testConfig.uSpan = impulse;

% testConfig.uSpan = zeros(length(testConfig.tSpan),3);

testConfig.options = odeset('Events',@rocket_events);

testConfig.xlsxFile = 'JV1.xlsx';

%% RUN MONTE CARLOS
log = solveIterativeLQR(testConfig);