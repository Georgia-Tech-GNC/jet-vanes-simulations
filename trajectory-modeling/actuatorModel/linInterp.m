function jetAngs = linInterp(sideForces)
jetAngs = zeros(1,4);
staticPressure = '6.895'; % 6.895, 4.5, 4.0, 3.5, 3.0, 2.5 (x10^6 Pa)
vaneDefFile = readtable('VaneDeflectionAngles.xlsx','Sheet',staticPressure);
sfCol = vaneDefFile.Var2(2:end);
vdCol = vaneDefFile.Var1(2:end);

jetAngs = zeros(1,4);
jetAngs(1) = interp1(sfCol,vdCol,sideForces(1)*2,'linear','extrap'); %times 2, data is for 2 vanes
jetAngs(3) = interp1(sfCol,vdCol,sideForces(1)*2,'linear','extrap');
jetAngs(2) = interp1(sfCol,vdCol,sideForces(2)*2,'linear','extrap');
jetAngs(4) = interp1(sfCol,vdCol,sideForces(2)*2,'linear','extrap');
end