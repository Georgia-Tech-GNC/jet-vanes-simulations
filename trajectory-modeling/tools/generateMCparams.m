function mcParams = generateMCparams(xlsxFile,runIndex)
%% generateMonteCarloParams

    xlsxFile = readcell(xlsxFile);

    gustAmplitude = random(makedist(xlsxFile{2*runIndex,4},'mu',xlsxFile{2*runIndex,5},'sigma',xlsxFile{2*runIndex,6}/3));
    gustLength = random(makedist(xlsxFile{1+2*runIndex,4},'mu',xlsxFile{1+2*runIndex,5},'sigma',xlsxFile{1+2*runIndex,6}/3));

    windParam = [gustAmplitude gustLength];


    %% INSERT NEW MONTE CARLO PARAM (READ FROM EXCEL SHEET) HERE
    wetMass = 38.87;% update to read from excel sheet
    dryMass = 30.96; % update to read from excel sheet
    peakThrust = 2262; % update to read from excel sheet
    burnTime = 13.1; % update to read from excel sheet
    thrustCurve = generate_thrust_curve(peakThrust, burnTime);
    wetRollMOI = 0.2109; % update to read from excel sheet
    wetPitchMOI = 21.1212; % update to read from excel sheet
    wetYawMOI = 21.1202; % update to read from excel sheet
    dryRollMOI = 0.2036; % update to read from excel sheet
    dryPitchMOI = 18.99; % update to read from excel sheet
    dryYawMOI = 18.988; % update to read from excel sheet


    %% UPDATE OUTPUT STRUCT
    mcParams.windParam = windParam;
    mcParams.wetMass = wetMass;
    mcParams.dryMass = dryMass;
    mcParams.peakThrust = peakThrust;
    mcParams.burnTime = burnTime;
    mcParams.thrustCurve = thrustCurve;
    mcParams.wetMOI = [wetRollMOI 0 0;
                       0 wetPitchMOI 0;
                       0 0 wetYawMOI];
    mcParams.dryMOI = [dryRollMOI 0 0;
                       0 dryPitchMOI 0;
                       0 0 dryYawMOI];


end