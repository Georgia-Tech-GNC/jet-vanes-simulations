function log = solveThrustVectorOpenLoop(mcConfig,numIters,calcXdots)
% Solve open loop thrust vector rocket model for a number of iterations.
%
% mcConfig - open loop configs
% numIters - number of runs to perform monte carlo
% calcXdots - flag that enables relooping through ode solver to obtain xdot
% data in addition to x
% 

    % setup
    tic
    log(numIters) = struct();
    
    % main iter loop
    for iter = 1:numIters
        fprintf('Simulating thrust vector open loop trajectory: Run %d out of %d\n',iter,numIters)
        
        %% Generate model configuration for current run
        config = mcConfig;
        xlsxFile = readtable(mcConfig.xlsxFile);
    
        initRoll = random(makedist(xlsxFile.Distribution{1},'mu',xlsxFile.Mean(1),'sigma',xlsxFile.ThreeSigma(1)/3)); % xlsx RPY is in DEGREES
        initPitch = random(makedist(xlsxFile.Distribution{2},'mu',xlsxFile.Mean(2),'sigma',xlsxFile.ThreeSigma(2)/3));
        initYaw = random(makedist(xlsxFile.Distribution{3},'mu',xlsxFile.Mean(3),'sigma',xlsxFile.ThreeSigma(3)/3));
        initRoll = initRoll * (pi/180);
        initPitch = initPitch * (pi/180);
        initYaw = initYaw * (pi/180);
    
        tempQuat = eul2quat([initYaw, initPitch, initRoll],"ZYX"); %  takes the form [zAngle yAngle xAngle] if ZYX
        config.initState(7:10) = [tempQuat(1);tempQuat(2);tempQuat(3);tempQuat(4)];
    
        initAlpha = random(makedist(xlsxFile.Distribution{1},'mu',xlsxFile.Mean(iter+3),'sigma',xlsxFile.ThreeSigma(iter+3)/3));
        init_vy = 0.01;
        init_vx = init_vy / tan(deg2rad(initAlpha));
        config.initState(4) = init_vx;
        config.initState(5) = init_vy;
        
    
        %% Solve for continuous time closed loop linearized trajectory
        [traj.t, traj.x, traj.te, traj.ye, traj.ie] = ode45(@(t,x) rocketModel(t,x,config), ...
                                                            config.tSpan, ...
                                                            config.initState, ...
                                                            config.options);
    
        %% Log data for current run
        tempLog.config = config;
        tempLog.time = traj.t;
        tempLog.posFlat = traj.x(:,1:3);
        tempLog.velBody = traj.x(:,7:10);
        tempLog.angVel = traj.x(:,11:13);
        [tempLog.length ~] = size(traj.t);
        tempLog.angleOfAttack = zeros([length(traj.t),1]);
        tempLog.sideslipAngle = zeros([length(traj.t),1]);
        tempLog.CG = zeros([length(traj.t)],1);
        tempLog.angAccel = zeros(length(traj.t),3);
        tempLog.MA_b = zeros(length(traj.t),3);
        tempLog.MT_b = zeros(length(traj.t),3);
        tempLog.velFlat = zeros(length(traj.t),3);
        tempLog.accelFlat = zeros(length(traj.t),3);
        tempLog.FG_b = zeros(length(traj.t),3);
        tempLog.FT_b = zeros(length(traj.t),3);
        tempLog.FA_b = zeros(length(traj.t),3);
    
        if calcXdots == 1
            for i = 1:length(traj.t)
                [xdot,modelLog] = rocketModel(traj.t(i),traj.x(i,:)',config);
                tempLog.angleOfAttack(i) = modelLog.alpha;
                tempLog.sideslipAngle(i) = modelLog.beta;
                tempLog.CG(i) = modelLog.CG;
                tempLog.angAccel(i,:) = xdot(11:13);
                tempLog.MA_b(i,:) = modelLog.MA_b;
                tempLog.MT_b(i,:) = modelLog.MT_b;
                tempLog.velFlat(i,:) = modelLog.velFlat;
                tempLog.accelFlat(i,:) = modelLog.accelFlat;
                tempLog.FG_b(i,:) = modelLog.FG_b;
                tempLog.FT_b(i,:) = modelLog.FT_b;
                tempLog.FA_b(i,:) = modelLog.FA_b;
                    
            end
        end
    
        log(runIndex).loggedData = tempLog;
    
    end

    fprintf("Finished open loops runs!\n")
    toc

end