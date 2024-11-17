function servoAngs = actuatorModel(TM,Tp,t,biasAng)
    % Calculating lever arm
    body_length = 3.4;
    CG_i = 2.433;
    CG_f = 2.34;
    dur = 13.1;
    CG = ((CG_f - CG_i)/dur)*(t) + CG_i;
    r = body_length - CG;

    % Force calculations
    r13 = (0.5678)/39.37; %converting in to m
    Mroll = TM(1);
    F1 = Mroll/r13;
    F3 = -F1;

    Myaw = TM(3);
    Fsideyaw = Myaw/(2*r);
    F2 = Fsideyaw;
    F4 = Fsideyaw;
    sideForces = [F1 F2 F3 F4];

    % Jet Vane deflections
    staticPressure = '4.0'; % 6.895, 4.5, 4.0, 3.5, 3.0, 2.5 (x10^6 Pa)
    vaneDefFile = readtable('VaneDeflectionAngles.xlsx','Sheet',staticPressure);
    vdCol = vaneDefFile.Var1(2:end);
    sfCol = (vaneDefFile.Var4(2:end)/100) .* Tp;
    
    jetAngs = zeros(1,4);
    jetAngs(1) = interp1(sfCol,vdCol,sideForces(1)*2,'linear','extrap'); %times 2, data is for 2 vanes
    jetAngs(3) = interp1(sfCol,vdCol,sideForces(1)*2,'linear','extrap');
    jetAngs(2) = interp1(sfCol,vdCol,sideForces(2)*2,'linear','extrap');
    jetAngs(4) = interp1(sfCol,vdCol,sideForces(2)*2,'linear','extrap');

    % Servo angles - assumed identical for now
    servoAngs = jetAngs + biasAng;
end