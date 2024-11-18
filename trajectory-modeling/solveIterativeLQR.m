function log = solveIterativeLQR(testConfig)
% solveIterativeLQR Solves iterative LQR model

    % Begin recording elapsed time
    tic

    % Allocate log memory for array of structs
    log(testConfig.numRuns) = struct();

    numRuns = testConfig.numRuns;

    % Loop through the specified number of MC runs
    for runIndex = 1:numRuns

        fprintf('Iterative LQR Monte Carlo Run %d out of %d...\n',runIndex,numRuns)
    
        % Number of LQR intervals to simulate
        % currently each LQR interval is 1 second
        % NOTE: FSW will be switching LQR gains at a much faster rate (10 Hz)    
        numIntervals = testConfig.simTime / testConfig.localSimTime;

        % Allocate log memory for current MC run
        tempMClog(numIntervals) = struct();
        if testConfig.runLinearModel
            tempMClinLog(numIntervals) = struct();
        end

        %% Define Monte Carlo parameters for the current run
        if testConfig.useLatinHyperCubeSampling
            mcParams = getLatinHyperCubeSample(testConfig.xlsxFile,runIndex);
        else
            mcParams = getRandomSample(testConfig.xlsxFile,runIndex);
        end

        for lqrIndex = 1:numIntervals

            fprintf('   Current LQR config: %d \n',lqrIndex);

            %% Generate nonlinear model configuration for the current run
            config = testConfig;

            %% Add monte carlo params to input config
            % config.windParam = mcParams.windParam;
            config.windParam = [Vm,dm]; %enter values to test wind speeds and gust lengths
            config.wetMass = mcParams.wetMass;
            config.dryMass = mcParams.dryMass;
            config.peakThrust = mcParams.peakThrust;
            config.burnTime = mcParams.burnTime;
            config.thrustCurve = mcParams.thrustCurve;
            config.wetMOI = mcParams.wetMOI;
            config.dryMOI = mcParams.dryMOI;
            

            % Get initial state for current LQR time interval
            if lqrIndex == 1
                % Code that only runs on first LQR interval

                % Set initial state for current LQR interval to initial universal trajectory state
                config.initState = testConfig.initState;
                linConfig.initState = testConfig.initState([4 5 6 11 12 13 8 9 10]);

            else
                
                config.initState = prevFinalState;
                linConfig.initState = prevFinalState([4 5 6 11 12 13 8 9 10]);
            end
        
            % Solve linear and nonlinear systems for localSimTime seconds
            % TODO - need to configure this to work with nonzero initial times
            % - need to get a corresponding time with each trim point

            local_startTime = (lqrIndex-1) * testConfig.localSimTime;
            local_endTime = local_startTime + testConfig.localSimTime;
            local_tSpan = local_startTime:testConfig.tStep:local_endTime;


            linConfig.tSpan = config.tSpan;
            linConfig.uSpan = config.uSpan;
            linConfig.runClosedLoop = config.runClosedLoop;
            linConfig.trimpoint_struct_arr = config.trimpoint_struct_arr;

            %% Solve nonlinear trajectory for the current time interval
            [traj.t, traj.x, traj.te, traj.ye, traj.ie] = ode45(@(t,x) rocketModel(t,x,config), ...
                                                                local_tSpan, ...
                                                                config.initState, ...
                                                                config.options);
            
            prevFinalState = traj.x(end,:)';

            %% Log nonlinear traj data for current LQR interval to the log for the current MC run
            tempMClog(lqrIndex).config = config;
            tempMClog(lqrIndex).time =  traj.t;
            tempMClog(lqrIndex).posFlat = traj.x(:,1:3);
            tempMClog(lqrIndex).velBody = traj.x(:,4:6);
            tempMClog(lqrIndex).q_bf = traj.x(:,7:10);
            tempMClog(lqrIndex).angVel = traj.x(:,11:13);
        
            if config.calcXdots == 1

                tempMClog(lqrIndex).angleOfAttack = zeros([length(traj.t),1]); % alpha
                tempMClog(lqrIndex).sideslipAngle = zeros([length(traj.t),1]); % beta
                tempMClog(lqrIndex).CG = zeros([length(traj.t)],1);
                tempMClog(lqrIndex).angAccel = zeros(length(traj.t),3);
                tempMClog(lqrIndex).MA_b = zeros(length(traj.t),3);
                tempMClog(lqrIndex).MT_b = zeros(length(traj.t),3);
                tempMClog(lqrIndex).ME_b = zeros(length(traj.t),3);
                tempMClog(lqrIndex).l_p = zeros(length(traj.t),1);
                tempMClog(lqrIndex).n_a = zeros(length(traj.t),1);
                tempMClog(lqrIndex).n_r = zeros(length(traj.t),1);
                tempMClog(lqrIndex).accelFlat = zeros(length(traj.t),3);
                tempMClog(lqrIndex).velFlat = zeros(length(traj.t),3);
                tempMClog(lqrIndex).accelBody = zeros(length(traj.t),3);

                

                for i = 1:length(traj.t)
                    [xdot,modelLog] = rocketModel(traj.t(i),traj.x(i,:)',config);
                    tempMClog(lqrIndex).angleOfAttack(i) = modelLog.alpha;
                    tempMClog(lqrIndex).sideslipAngle(i) = modelLog.beta;
                    tempMClog(lqrIndex).CG(i) = modelLog.CG;
                    tempMClog(lqrIndex).angAccel(i,:) = xdot(11:13);
                    tempMClog(lqrIndex).MA_b(i,:) = modelLog.MA_b;
                    tempMClog(lqrIndex).MT_b(i,:) = modelLog.MT_b;
                    tempMClog(lqrIndex).ME_b(i,:) = modelLog.ME_b;
                    tempMClog(lqrIndex).l_p(i,:) = modelLog.l_p;
                    tempMClog(lqrIndex).n_a(i,:) = modelLog.n_a;
                    tempMClog(lqrIndex).n_r(i,:) = modelLog.n_r;
                    tempMClog(lqrIndex).accelFlat(i,:) = modelLog.accelFlat;
                    tempMClog(lqrIndex).velFlat(i,:) = modelLog.velFlat;
                    tempMClog(lqrIndex).accelBody(i,:) = modelLog.accelBody;
                    
                end
            end

            if testConfig.runLinearModel
                %% Solve linear trajectory for the current time interval
                [linTraj.t, linTraj.x] = ode45(@(t,x) linearRocketModel(t,x,linConfig), ...
                                            local_tSpan, ...
                                            linConfig.initState);

                %% Log linear traj data for current LQR interval to the log for the current MC run
                tempMClinLog(lqrIndex).config = linConfig;
                tempMClinLog(lqrIndex).time = linTraj.t;
                tempMClinLog(lqrIndex).velBody = linTraj.x(:,1:3);
                tempMClinLog(lqrIndex).q_bf = [ones(length(tempMClinLog(lqrIndex).time),1) linTraj.x(:,7:9)];
                tempMClinLog(lqrIndex).angVel = linTraj.x(:,4:6);


                if config.calcXdots == 1

                    tempMClinLog(lqrIndex).v_f = zeros(length(tempMClinLog(lqrIndex).time),3);
                    tempMClinLog(lqrIndex).rollMoment = zeros(length(tempMClinLog(lqrIndex).time));
                    tempMClinLog(lqrIndex).pitchMoment = zeros(length(tempMClinLog(lqrIndex).time));
                    tempMClinLog(lqrIndex).yawMoment = zeros(length(tempMClinLog(lqrIndex).time));
                    tempMClinLog(lqrIndex).thrust = zeros(length(tempMClinLog(lqrIndex).time));

                    for i = 1:length(linTraj.t)
                        [xdot,modelLog] = linearRocketModel(linTraj.t(i),linTraj.x(i,:)',linConfig);
                        tempMClinLog(lqrIndex).v_f(i,:) = modelLog.v_f;
                        tempMClinLog(lqrIndex).rollMoment(i) = modelLog.rollMoment;
                        tempMClinLog(lqrIndex).pitchMoment(i) = modelLog.pitchMoment;
                        tempMClinLog(lqrIndex).yawMoment(i) = modelLog.yawMoment;
                        tempMClinLog(lqrIndex).thrust(i) = modelLog.thrust;

                    end
                end

            end

            %% Log linearization errors
            % errorLog.velBody = tempLog.velBody - tempLinLog.velBody;
            % errorLog.q_bf = tempLog.q_bf - tempLinLog.q_bf; % TODO use dq
            % errorLog.angVel = tempLog.angVel - tempLinLog.angVel;
            

        end

        %% Integrate data from current MC log

        tempLoggedData.time = vertcat(tempMClog.time);
        tempLoggedData.posFlat = vertcat(tempMClog.posFlat);
        tempLoggedData.velBody = vertcat(tempMClog.velBody);
        tempLoggedData.q_bf = vertcat(tempMClog.q_bf);
        tempLoggedData.angVel = vertcat(tempMClog.angVel);

        if config.calcXdots == 1
            tempLoggedData.angleOfAttack = vertcat(tempMClog.angleOfAttack);
            tempLoggedData.sideslipAngle = vertcat(tempMClog.sideslipAngle);
            tempLoggedData.CG = vertcat(tempMClog.CG);
            tempLoggedData.angAccel = vertcat(tempMClog.angAccel);
            tempLoggedData.MA_b = vertcat(tempMClog.MA_b);
            tempLoggedData.MT_b = vertcat(tempMClog.MT_b);
            tempLoggedData.ME_b = vertcat(tempMClog.ME_b);
            tempLoggedData.l_p = vertcat(tempMClog.l_p);
            tempLoggedData.n_a = vertcat(tempMClog.n_a);
            tempLoggedData.n_r = vertcat(tempMClog.n_r);
            tempLoggedData.velFlat = vertcat(tempMClog.velFlat);
            tempLoggedData.accelFlat = vertcat(tempMClog.accelFlat);
            tempLoggedData.accelBody = vertcat(tempMClog.accelBody);
            
            
        end

        if testConfig.runLinearModel
            tempLinLoggedData.time = vertcat(tempMClinLog.time);
            tempLinLoggedData.velBody = vertcat(tempMClinLog.velBody);
            tempLinLoggedData.q_bf = vertcat(tempMClinLog.q_bf);
            tempLinLoggedData.angVel = vertcat(tempMClinLog.angVel);

            if config.calcXdots == 1
                tempLinLoggedData.v_f = vertcat(tempMClinLog.v_f);
                tempLinLoggedData.rollMoment = vertcat(tempMClinLog.rollMoment);
                tempLinLoggedData.pitchMoment = vertcat(tempMClinLog.pitchMoment);
                tempLinLoggedData.yawMoment = vertcat(tempMClinLog.yawMoment);
                tempLinLoggedData.thrust = vertcat(tempMClinLog.thrust);
            end
        end


        log(runIndex).loggedData = tempLoggedData;
        if testConfig.runLinearModel
            log(runIndex).linLoggedData = tempLinLoggedData;
        end

        %% End of current MC run (reset curr MC variables for safety)
        clear tempMClog % think this is horrible practice
        fprintf('--------------------------------------\n')


    end

    fprintf("Finished Iterative LQR Monte Carlo runs!\n")
    toc

    if(testConfig.saveToMAT)
        save(strcat('data/',testConfig.missionName), 'log');
    end
    
end