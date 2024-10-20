function diagnostics = monteCarloTestSuite(log)
% monteCarloTestSuite Runs series of unit tests on closed loop sims output.
%   TODO: Architecture for function implemented, actual numbers need to be determined
%   from OpenRocket trajectory

    data = log.loggedData;

    %% Run pass/fail tests

    if % APOGEE BOUNDS
        validApogee = true;
    else
        validApogee = false;
    end

    if % DOWNRANGE THRESHOLD
        validDownRange = true;
    else
        validDownRange = false;
    end

    if % SIDERANGE THRESHOLD
        validSideRange = true;
    else
        validSideRange = false;
    end

    if % AOA BOUNDS
        validAOA = true;
    else
        validAOA = false;
    end

    if % ANGULAR RATE BOUNDS
        validAngVel = true;
    else
        validAngVel = false;
    end

    %% Log errors
    apogeeError = % expected apogee (hardcoded) - actual apogee
    











    diagnostics.validApogee = validApogee;
    diagnostics.validDownRange = validDownRange;
    diagnostics.validSideRange = validSideRange;
    diagnostics.validAOA = validAOA;
    diagnostics.validAngVel = validAngVel;
    % etc

    diagnostics.apogeeError = apogeeError;
    % etc

end