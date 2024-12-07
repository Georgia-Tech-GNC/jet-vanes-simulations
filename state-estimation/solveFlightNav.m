function log = solveFlightNav(mcConfig,numRuns)
% solveFlightNav Obtain flight navigation solution for a number of specified runs
%

% Begin recording elapsed time
tic

log(numRuns) = struct();

% Loop thru the specified number of MC runs

for runIndex = 1:numRuns

    fprintf('Simulating flight navigation: Run %d out of %d...\n', runIndex,numRuns);

    %% Generate a nav configuration for the current run
    config = mcConfig;

    % xlsxFile = readtable(mcConfig.xlsxFile);

    %TODO add xlsx file stuff

    %% Calculate nav steps and log data
    tempLog.time = config.sensedData.time;
    tempLog.posFlat = zeros([length(config.loopSize),3]);
    tempLog.velBody = zeros([length(config.loopSize),3]);
    tempLog.q_bf = zeros([length(config.loopSize),4]);
    tempLog.angVel = zeros([length(config.loopSize),3]);

    for index = 1:config.loopSize

        % Run one EKF step
        % TODO integrate into the parallel toolbox
        configOut = EKFstep(config,index);
        
        % Set output config as next iteration's input config
        config = configOut;

        tempLog.posFlat(index,:) = configOut.tekf.x_n([1 3 5])';
        tempLog.velBody(index,:) = configOut.tekf.x_n([2 4 6])';
        tempLog.q_bf(index,:) = configOut.atdf.q_current';
        tempLog.angVel(index,:) = [0 0 0];


    end

    log(runIndex).loggedData = tempLog;
end

fprintf('Finished flight navigation!\n')
toc

end