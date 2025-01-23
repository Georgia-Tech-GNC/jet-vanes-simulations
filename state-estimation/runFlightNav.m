% Simulation for the in flight navigation code
% mcConfig is for general simulation variables that do not change
% throughout the MC simulation, while local configs change based 
% on the current MC run. This could be strucutred a little better
% in the future

clear;clc;close all

%% CONFIG

fprintf('Running in flight navigation...\n')

% Get reference trajectory data
% refTraj = open('data/correct_1d_flight.mat');
refTraj = open('data/JV1.mat');

mcConfig.loopSize = length(refTraj.log.loggedData.time);

refAccelIMUFlat = zeros(length(mcConfig.loopSize),3);
for i = 1:mcConfig.loopSize
    wbfb = refTraj.log.loggedData.angVel(i,:)';
    x1f = refTraj.log.loggedData.posFlat(i,:)';
    v1f = refTraj.log.loggedData.velBody(i,:)';
    a1f = refTraj.log.loggedData.accelFlat(i,:)';
    qbf = refTraj.log.loggedData.q_bf(i,:)';
    r12b = [refTraj.log.loggedData.CG(i) - 1;0;0]; % TODO 1 is not correct...
    v12b = [0.0069;0;0];
    [~,~,a] = state2imu(wbfb, x1f, v1f, a1f, qbf, r12b, v12b);
    refAccelIMUFlat(i,:) = a';
end
refAccelIMUFlat = refTraj.log.loggedData.accelFlat;


% Generate sensor data
% TODO move this into the monte carlo
refPosLLA = [33.776, -84.399, 306]; % Lat Long Alt of Georgia Tech
[IMU,GPS] = getSensorModel(refPosLLA);

% Convert from flat earth to NED
refPosNED = [refTraj.log.loggedData.posFlat(:,3), refTraj.log.loggedData.posFlat(:,2), -1 .* refTraj.log.loggedData.posFlat(:,1)];
refVelNED = [refTraj.log.loggedData.velFlat(:,3), refTraj.log.loggedData.velFlat(:,2), -1 .* refTraj.log.loggedData.velFlat(:,1)];
refAccelIMUNED = [refAccelIMUFlat(:,3), refAccelIMUFlat(:,2), -1 .* refAccelIMUFlat(:,1)];

sensedPosLLA = GPS(refPosNED, refVelNED); % input in NED frame
sensedPosNED = lla2ned(sensedPosLLA,refPosLLA,'flat'); % assume flat earth
sensedPosFlat = [-sensedPosNED(:,3), sensedPosNED(:,2), sensedPosNED(:,1)];
sensedVelFlat = normrnd(refTraj.log.loggedData.velFlat,0);

% VNED = vehicle carried NED
q_fv = quaternion([0.707 0 -0.707 0]); % it should be [0.707 0 0.707 0]...
q_bv = quaternion(refTraj.log.loggedData.q_bf) * q_fv;
[sensedAccel, sensedAngVel, mag_reading] = IMU(refAccelIMUNED,refTraj.log.loggedData.angVel); %q_bv
sensedAccel(:,2) = -1.*sensedAccel(:,2);
sensedAccelTemp = sensedAccel(:,1);
sensedAccel(:,1) = sensedAccel(:,3);
sensedAccel(:,3) = sensedAccelTemp;
sensedData.posFlat = sensedPosFlat;
sensedData.velFlat = sensedVelFlat; % for GPS velocity readings
sensedData.accelerometer = sensedAccel - [9.8 0 0];
sensedData.gyro = sensedAngVel;
sensedData.time = refTraj.log.loggedData.time;
mcConfig.sensedData = sensedData;

mcConfig.tStep = 0.1;

% Tune EKF params
mcConfig.x_n0 = [0;0;0;0;0;0];
p = 0.01;
mcConfig.P_n0 = 0.01 .* eye(6);
sigma_a = 10;
mcConfig.Q = sigma_a^2 .* [(mcConfig.tStep^4)/4, (mcConfig.tStep^3)/2,                    0,                    0,                    0,                    0;
                           (mcConfig.tStep^3)/2,     mcConfig.tStep^2,                    0,                    0,                    0,                    0;
                                              0,                    0, (mcConfig.tStep^4)/4, (mcConfig.tStep^3)/2,                    0,                    0;
                                              0,                    0, (mcConfig.tStep^3)/2,     mcConfig.tStep^2,                    0,                    0;
                                              0,                    0,                    0,                    0, (mcConfig.tStep^4)/4, (mcConfig.tStep^3)/2;
                                              0,                    0,                    0,                    0, (mcConfig.tStep^3)/2,     mcConfig.tStep^2];
% mcConfig.R = [4.2 0 0 0 0 0
%               0 8.4 0 0 0 0;
%               0 0 8.4 0 0 0;
%               0 0 0 4.2 0 0;
%               0 0 0 0 4.2 0;
%               0 0 0 0 0 4.2];
mcConfig.R = [4.2 0 0;
              0 8.4 0;
              0 0 8.4];
% mcConfig.Q = mcConfig.Q .* 1e20;

% Initialize EKF variables
mcConfig.tekf = makeTEKFstruct(6,6,mcConfig.x_n0,mcConfig.P_n0,mcConfig.Q,mcConfig.R);
mcConfig.atdf = makeATDFstruct();

%% RUN MONTE CARLOS

% Set to 1 if running singular simulation
numRuns = 1;
log = solveFlightNav(mcConfig,numRuns);


%% LOCAL FUNCTIONS

% make these hard coded
function ekf = makeTEKFstruct(nx,nz,x_n0,P_n0,Q,R)

    %% General variables
    ekf.g = 9.81; % gravity at surface
    ekf.t = 0; % current time
    ekf.t_prev = 0; % previous time
    ekf.dt = 0; % current variable time step

    %% Dimensions
    ekf.nx = nx; % number of states
    ekf.nz = nz; % number of measurements

    %% Core variables
    ekf.x_n = x_n0; % current state x_n,n (nx by 1)
    ekf.z = zeros([nz,1]); % measurement z_n (nz by 1)

    ekf.x_prev = x_n0; % previously predicted state x_n,n-1 (nx by 1)
    ekf.P_prev = P_n0; % previously predicted estimate covariance P_n,n-1 (nx by nx)

    ekf.x_next = zeros([nx,1]); % predicted future state x_n+1,n (nx by 1)
    ekf.P_next = zeros([nx,nx]); % predicted future estimate covariance P_n+1,n (nx by nx)

    %% Intermediate variables
    ekf.K_n = zeros([nx,nz]); % kalman gain Kn (nx by nz)
    ekf.f = zeros([nx,1]);% state transition fn (nx by 1)
    ekf.dfdx = zeros([nx,nx]); % linearized state transition fn (nx by nx)
    ekf.h = zeros([nz,1]); % observation fn (nz by 1)
    ekf.dhdx = zeros([nz,nx]); % linearized observation fn (nz by nx)

    % Covariance
    ekf.P_n = zeros([nx,nx]); % current estimate covariance P_n,n (nx by nx)
    ekf.Q = Q; % process noise covariance Q (nx by nx)
    ekf.R = R; % measurement covariance R (nz by nz)


end

function atdf = makeATDFstruct()

    atdf.q_current = [1;0;0;0];
    
    
    atdf.q_delt = [0;0;0;0];
    
    atdf.dt = 0;
    
    atdf.phi = 0;
    atdf.theta = 0;
    atdf.psi = 0;
    
end