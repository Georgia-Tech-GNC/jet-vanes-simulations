% function MA_b = calcAeroMoments(aero_state)
% %calcAeroMoments() Calculates current aero moments
% 
% % v: magnitude of freestream velocity, ft/s
% % h: altitude, ft
% % t: time since launch, s
% % aoa: angle of attack, deg
% % M_ps: passive stability moment, lb-ft
% 
% a1 = 0.0181;
% e = 0.4805;
% A = 0.1156;
% B = -0.142;
% AR = 1.333;
% S = 1.333;
% CL0 = a1*alpha;
% 
% CL = CL0 / ( (1-M^2)^0.5 + (M^2/(1+(1-M^2)^0.5 ))*(CL0/2) );
% 
% CDi = CL^2/(pi*e*AR);
% 
% CD0 = 
% 
% 
% 
% 
% 
% end