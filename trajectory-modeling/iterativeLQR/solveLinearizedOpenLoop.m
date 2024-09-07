function log = solveLinearizedOpenLoop(testConfig,linModels,calcXdots)
% solveLinearizedOpenLoop Solves linearized open loop and validates using
% nonlinear model
%
% linModels - array of structs containing linear models
% calcXdots - Flag that enables relooping thru the ode solver to obtain
% xdot (state derivative) data in addition to the default x (state) 
% data. Disabling speeds up sims by a decent amount.

    % Begin recording elapsed time
    tic

    % Allocate memory for array of structs
    numModels = length(linModels);
    log(numModels) = struct();

    % Loop through the specified number of testable models
    for runIndex = 1:numModels

        fprintf('Validating open loop model %d out of %d...\n',runIndex,numModels)
        

        %% Generate a model configuration for the current run
        config = testConfig;
        
        % TODO - waiting on patricks array of structs (struct element names
        % tbd)

        % Solve linear and nonlinear systems for linTimeStep seconds
        config.tSpan = (runIndex*testConfig.linTimeStep - 1):testConfig.tStep:(runIndex*testConfig.linTimeStep);
        config.initState = linModels(runIndex).x0;
        linConfig.A = linModels(runIndex).A; % system dynamics matrix
        linConfig.B = linModels(runIndex).B; % input matrix
        linConfig.u = linModels(runIndex).u; % control input
        refState = linModels(runIndex).refState;
        refInput = linModels(runIndex).refInput;
        refStateDot = linModels(runIndex).refStateDot;

        %% Solve nonlinear trajectory for the current time interval
        [traj.t, traj.x, traj.te, traj.ye, traj.ie] = ode45(@(t,x) rocketModel(t,x,config), ...
                                                            config.tSpan, ...
                                                            config.initState);

        %% Solve linear trajectory for the current time interval

        [linTraj.t, linTraj.x, linTraj.te, linTraj.ye, linTraj.ie] = ode45(@(t,x) linRocketModel(t,x,linConfig), ...
                                                                           config.tSpan, ...
                                                                           config.initState);

        %% Log from nonlinear trajectory
        tempLog.config = config;
        tempLog.time = traj.t;
        tempLog.posFlat = traj.x(:,1:3);
        tempLog.velBody = traj.x(:,4:6);
        tempLog.q_bf = traj.x(:,7:10);
        tempLog.angVel = traj.x(:,11:13);
%         [tempLog.length ~] = size(traj.t); % length of trajectory time array
%         tempLog.angleOfAttack = zeros([length(traj.t),1]); % alpha
%         tempLog.sideslipAngle = zeros([length(traj.t),1]); % beta
%         tempLog.CG = zeros([length(traj.t)],1);
%         tempLog.angAccel = zeros(length(traj.t),3);
%         tempLog.MA_b = zeros(length(traj.t),3);
%         tempLog.MT_b = zeros(length(traj.t),3);
        
%         if calcXdots == 0
%             for i = 1:length(traj.t)
%                 [xdot,modelLog] = rocketModel(traj.t(i),traj.x(i,:)',config);
%                 tempLog.angleOfAttack(i) = modelLog.alpha;
%                 tempLog.sideslipAngle(i) = modelLog.beta;
%                 tempLog.CG(i) = modelLog.CG;
%                 tempLog.angAccel(i,:) = xdot(11:13);
%                 tempLog.MA_b(i,:) = modelLog.MA_b;
%                 tempLog.MT_b(i,:) = modelLog.MT_b;
%                 
%             end
%         end

        %% Log from linear trajectory
        tempLinLog.config = linConfig;
        tempLinLog.time = traj.t;
        tempLinLog.velBody = ref.State(1:3) - traj.x(:,1:3);
        tempLinLog.q_bf = ref.State(4:7) - traj.x(:,4:7);
        tempLinLog.angVel = ref.State(8:10) - traj.x(:,8:10);

        %% Log linearization errors
        errorLog.velBody = tempLog.velBody - tempLinLog.velBody;
        errorLog.q_bf = tempLog.q_bf - tempLinLog.q_bf; % TODO use dq
        errorLog.angVel = tempLog.angVel - tempLinLog.angVel;
        
        log(runIndex).loggedData = tempLog;
        log(runIndex).linLoggedData = tempLinLog;
        log(runINdex).errorLog = tempErrorLog;


    end

    fprintf("Finished open loop runs!\n")
    toc

end