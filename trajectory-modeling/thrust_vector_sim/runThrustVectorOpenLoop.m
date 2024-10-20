% Run open loop simulation of thrust vectored rocket.
% Axes are defined with x pointing forward through the nose cone and y and z
% with respective right handed convention.

% Currently, all mass and MOI is approximated to be 1/33 of jet vanes
% rocket
clear; clc; close all

%% Configuration

fprintf("configuring open loop sim\n");

% x and u dimensions
mcConfig.numStates = 13;
mcConfig.numInputs = 3;

% simulation settings
mcConfig.tStep = 0.01;
mcConfig.endTime = 20;
mcConfig.simHz = 1/mcConfig.tStep;
mcConfig.tSpan = 0:mcConfig.tStep:mcConfig.endTime;

% initial state - position, velocity, rotation, rotational velocity
mcConfig.initState = [
    0; % px
    0; % py
    0; % pz
    0.05729; %vx TODO: Verify initial thrust for gimbal rocket
    0.001; % vy
    0; % vz
    1; % q0
    0; % q1
    0; % q2
    0; % q3
    0; % wx
    0; % wy
    0; % wz
];

% Thrust profile - needs to be verified
mcConfig.wetMass = 1.2020188; % mass with loaded motor(kg)
mcConfig.dryMass = 1.05233344; % mass with emptied motor(kg)
mcConfig.CG0 = 0.3572002; % initial CG from bottom(m)
mcConfig.CGFinal = 0.3550; % random final CG from bottom(m) % TODO get real value
mcConfig.length = 0.635; % rocket length(m)
mcConfig.diameter = 0.07874; %rocket diameter(m)
mcConfig.radius = mcConfig.diameter/2;
mcConfig.g = 9.81; % Earth gravity in m/s^2
mcConfig.wetMOI = [ % verify - approx. 1/33 of jet vanes rocket
    0.0064 0 0;
    0 0.6400 0;
    0 0 0.6400;
]
mcConfig.dryMOI = [ % verify
    0.0062 0 0;
    0 18.5755 0;
    0 0 0.5754;
]
% Gru (F10)
mcConfig.peakThrust = 22.7; %N
mcConfig.burnTime = 7.0; %s
% Vector (G12)
% mcConfig.peakThrust = 30.9;
% mcConfig.burnTime = 12.7;
mcConfig.thrustCurve = generate_thrust_curve(mcConfig.peakThrust, mcConfig.burnTime)

% Generate impulses for input forces
% generateImpulse(mag, stdev, period, pointyFactor, tSpan)
impulse_x = generateImpulse(0.0,0.0,20,2,mcConfig.tSpan);
impulse_y = generateImpulse(0.0,0.0,10,200,mcConfig.tSpan);
impulse_z = generateImpulse(5.0,0.0,10,2,mcConfig.tSpan);
impulse = [impulse_x impulse_y impulse_z];
mcConfig.uSpan = impulse;

% Exports
mcConfig.options = odeset('Events', @rocket_events);
mcConfig.xlsxFile = 'ThrustVectorOpenLoopParams.xlsx';

%% RUN MONTE CARLOS

numIters = 4;
calcXdots = 0; % Speeds up sims if turned off but loses some plotting ability
log = solveThrustVectorOpenLoop(mcConfig,numIters,calcXdots);
































