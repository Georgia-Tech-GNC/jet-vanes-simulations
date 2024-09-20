function log = solveLinearizedOpenLoop(testConfig,trimConfig,calcXdots)
% solveLinearizedOpenLoop Solves linearized open loop and validates using
% nonlinear model
%
% trimConfig - array of structs containing linear models
% calcXdots - Flag that enables relooping thru the ode solver to obtain
% xdot (state derivative) data in addition to the default x (state) 
% data. Disabling speeds up sims by a decent amount.

    % Begin recording elapsed time
    tic

    % Allocate memory for array of structs
    numModels = length(trimConfig);
    log(numModels) = struct();

    % Loop through the specified number of testable models
    for runIndex = 1:numModels

        fprintf('Validating open loop model %d out of %d...\n',runIndex,numModels)
        
        %% Generate a model configuration for the current run
        config = testConfig;
       

        % Solve linear and nonlinear systems for linSimTime seconds
        % TODO - need to configure this to work with nonzero initial times
        % - need to get a corresponding time with each trim point

        config.tSpan = trimConfig(runIndex).startTime:testConfig.tStep:trimConfig(runIndex).startTime+testConfig.linSimTime;
        config.initState = [0; % px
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

        % trimConfig contains num, tp_id, A, B, x0, u0, Q, R, K
        % TODO the following to trimConfig in ykwii script so dont have to
        % manually do it: xDot0, initState

        linConfig = trimConfig(runIndex);
        linConfig.nonlinConfig = config;

%         linConfig.xDot0 = trimConfig(runIndex).xDot0 % reference x do

        %% Solve nonlinear trajectory for the current time interval
        [traj.t, traj.x, traj.te, traj.ye, traj.ie] = ode45(@(t,x) rocketModel(t,x,config), ...
                                                            config.tSpan, ...
                                                            config.initState, ...
                                                            config.options);

        %% Solve linear trajectory for the current time interval
        [linTraj.t, linTraj.x] = ode45(@(t,x) linearRocketModel(t,x,linConfig), ...
                                       config.tSpan, ...
                                       linConfig.initState);

        %% Log from nonlinear trajectory
        tempLog.config = config;
        tempLog.time = traj.t;
        tempLog.posFlat = traj.x(:,1:3);
        tempLog.velBody = traj.x(:,4:6);
        tempLog.q_bf = traj.x(:,7:10);
        tempLog.angVel = traj.x(:,11:13);
        [tempLog.length ~] = size(traj.t); % length of trajectory time array
        
        if calcXdots == 1

            tempLog.angleOfAttack = zeros([length(traj.t),1]); % alpha
            tempLog.sideslipAngle = zeros([length(traj.t),1]); % beta
            tempLog.CG = zeros([length(traj.t)],1);
            tempLog.angAccel = zeros(length(traj.t),3);
            tempLog.MA_b = zeros(length(traj.t),3);
            tempLog.MT_b = zeros(length(traj.t),3);

            for i = 1:length(traj.t)
                [xdot,modelLog] = rocketModel(traj.t(i),traj.x(i,:)',config);
                tempLog.angleOfAttack(i) = modelLog.alpha;
                tempLog.sideslipAngle(i) = modelLog.beta;
                tempLog.CG(i) = modelLog.CG;
                tempLog.angAccel(i,:) = xdot(11:13);
                tempLog.MA_b(i,:) = modelLog.MA_b;
                tempLog.MT_b(i,:) = modelLog.MT_b;
                
            end
        end

        %% Log from linear trajectory
        tempLinLog.config = linConfig;
        tempLinLog.time = linTraj.t;
        tempLinLog.velBody = linTraj.x(:,1:3);
        tempLinLog.q_bf = [ones(length(tempLinLog.time),1) linTraj.x(:,7:9)];
        tempLinLog.angVel = linTraj.x(:,4:6);


        if calcXdots == 1

            tempLinLog.v_f = zeros(length(tempLinLog.time),3);
            tempLinLog.rollMoment = zeros(length(tempLinLog.time));
            tempLinLog.pitchMoment = zeros(length(tempLinLog.time));
            tempLinLog.yawMoment = zeros(length(tempLinLog.time));
            tempLinLog.thrust = zeros(length(tempLinLog.time));

            for i = 1:length(linTraj.t)
                [xdot,modelLog] = linearRocketModel(linTraj.t(i),linTraj.x(i,:)',linConfig);
                tempLinLog.v_f(i,:) = modelLog.v_f;
                tempLinLog.rollMoment(i) = modelLog.rollMoment;
                tempLinLog.pitchMoment(i) = modelLog.pitchMoment;
                tempLinLog.yawMoment(i) = modelLog.yawMoment;
                tempLinLog.thrust(i) = modelLog.thrust;

            end
        end

        %% Log linearization errors
        % errorLog.velBody = tempLog.velBody - tempLinLog.velBody;
        % errorLog.q_bf = tempLog.q_bf - tempLinLog.q_bf; % TODO use dq
        % errorLog.angVel = tempLog.angVel - tempLinLog.angVel;
        
        log(runIndex).loggedData = tempLog;
        log(runIndex).linLoggedData = tempLinLog;
        % log(runINdex).errorLog = tempErrorLog;


    end

    fprintf("Finished open loop runs!\n")
    toc

end