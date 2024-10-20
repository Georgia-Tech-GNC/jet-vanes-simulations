function log = solveOpenLoop(mcConfig,numRuns,calcXdots)
% solveOpenLoop Solve open loop rocket model for a number of specified runs
%
% mcConfig - open loop configs
% numRuns - number of runs to perform Monte Carlo
% calcXdots - Flag that enables relooping thru the ode solver to obtain
% xdot (state derivative) data in addition to the default x (state) 
% data. Disabling speeds up sims by a decent amount.

    % Begin recording elapsed time
    tic

    % Allocate memory for array of structs
    log(numRuns) = struct();

    % Loop through the specified number of MC runs
    for runIndex = 1:numRuns

        fprintf('Simulating open loop trajectory: Run %d out of %d...\n',runIndex,numRuns)
        

        %% Generate a model configuration for the current run
        config = mcConfig;
        
        %% Impulse Model
        %{
        % TODO nice to have - remove hardcoded indices to atd config params, autodect
        % param names in the excel file
        xlsxFile = readtable(mcConfig.xlsxFile);

        impulseMag = random(makedist(xlsxFile.Distribution{runIndex},'mu',xlsxFile.Mean(runIndex),'sigma',xlsxFile.ThreeSigma(runIndex)/3)); % xlsx RPY is in DEGREES

        impulse_x = generateImpulse(0,0.0,20,2,config.tSpan);
        impulse_x(1) = 0; % if impulse at t-0.0, huge discontinuity occurs
        impulse_y = generateImpulse(0.0,0.00,10,200,config.tSpan);
        impulse_z = generateImpulse(impulseMag,0.00,10,2,config.tSpan);
        impulse_z(1) = 0;
        impulse = [impulse_x impulse_y impulse_z];
        config.uSpan = impulse;
        %}
        
        %% Discrete Wind Gust Model

        xlsxFile = readcell(config.xlsxFile2);

        gustAmplitude = random(makedist(xlsxFile{2*runIndex,4},'mu',xlsxFile{2*runIndex,5},'sigma',xlsxFile{2*runIndex,6}/3));
        gustLength = random(makedist(xlsxFile{1+2*runIndex,4},'mu',xlsxFile{1+2*runIndex,5},'sigma',xlsxFile{1+2*runIndex,6}/3));

        config.wParam = [gustAmplitude gustLength];

        %% Not running closed loop
        config.runClosedLoop = false;
        config.control_tStep = 1;
        %% Solve for continuous time closed loop linearized trajectory
        [traj.t, traj.x, traj.te, traj.ye, traj.ie] = ode45(@(t,x) rocketModel(t,x,config), ...
                                                            config.tSpan, ...
                                                            config.initState, ...
                                                            config.options);

        %% Log data for the current run
        
        tempLog.config = config;
        tempLog.time = traj.t;
        tempLog.posFlat = traj.x(:,1:3);
        tempLog.velBody = traj.x(:,4:6);
        tempLog.q_bf = traj.x(:,7:10);
        tempLog.angVel = traj.x(:,11:13);
        [tempLog.length ~] = size(traj.t); % length of trajectory time array
        tempLog.angleOfAttack = zeros([length(traj.t),1]); % alpha
        tempLog.sideslipAngle = zeros([length(traj.t),1]); % beta
        tempLog.CG = zeros([length(traj.t)],1);
        % tempLog.F_b = zeros([length(traj.t),3]);
        tempLog.angAccel = zeros(length(traj.t),3);
        tempLog.MA_b = zeros(length(traj.t),3);
        tempLog.MT_b = zeros(length(traj.t),3);
%         tempLog.M_corr = zeros([length(traj.t),1]);
%         tempLog.M_damp = zeros([length(traj.t),1]);
%         tempLog.alphaDot = zeros([length(traj.t),1]);
        tempLog.velFlat = zeros(length(traj.t),3);
        tempLog.accelFlat = zeros(length(traj.t),3);

        if calcXdots == 1
            for i = 1:length(traj.t)
                [xdot,modelLog] = rocketModel(traj.t(i),traj.x(i,:)',config);
                tempLog.angleOfAttack(i) = modelLog.alpha;
                tempLog.sideslipAngle(i) = modelLog.beta;
                tempLog.CG(i) = modelLog.CG;
                tempLog.angAccel(i,:) = xdot(11:13);
                tempLog.MA_b(i,:) = modelLog.MA_b;
                tempLog.MT_b(i,:) = modelLog.MT_b;
%                 tempLog.M_corr(i,:) = modelLog.M_corr;
%                 tempLog.M_damp(i,:) = modelLog.M_damp;
%                 tempLog.alphaDot(i,:) = modelLog.alphaDot;
                tempLog.velFlat(i,:) = modelLog.velFlat;
                tempLog.accelFlat(i,:) = modelLog.accelFlat;
                
            end
        end
        
        % Hacky method used - log has a redundant "loggedData" substruct to
        % get to the actual data (tempLog). Without it, a 'Subscripted 
        % assignment between dissimilar structures' will be thrown on 
        % empty struct. A possible alternative soln is to initialize the
        % exact same format that a log struct would use and standardize it.
        log(runIndex).loggedData = tempLog;


    end

    fprintf("Finished open loop runs!\n")
    toc

end