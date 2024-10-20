%% OUTDATED FUNCTION DO NOT USE

% function [FA_b MA_b M_a_out M_ad_out alphaDot] = calcAeroBody2(v_b,wbf_b,FT_b,FG_b,CG,alpha,rho,m)
% %calcAeroBody2 Wrapper for aero model for calculating aero forces and 
% % moments for the nonlinear rocket model. Aero equations are only valid 
% % up to roughly 10 degrees angle of attack.
% %
% % v_b - velocity vector (m/s)
% % wbf_b - ang vel (rad/s)
% % FT_b - thrust force (N)
% % FG_b - gravity force (N)
% % CG - location of CG (m)
% % alpha - angle of attack (rad)
% % rho - air density (kg/m^3)
% % m - mass (kg)
% %
% % FA_b - aero force in body frame (N)
% % MA_b - aero moment in body frame about current CG (Nm)
% % M_a_out - corrective aero moment (Nm)
% % M_ad_out - damping moment (Nm)

%     %% Convert from metric to english for aero fittings
%     v_b_ft = v_b .* 3.281; % m/s to ft/s
%     v_b_norm = norm(v_b_ft); % ft/s

% %     FT_b = FT_b * 0.224; % N to lbm
%     T = FT_b(1) * 0.224;
% %     FG_b = FG_b * 0.224; % N to lbm

%     CG = CG * 3.281; % m to ft

%     alphaRad = alpha;
%     alphaDeg = alphaRad * (180/pi) ; % rad to deg

%     rho = rho * 0.00194; % kg/m^3 to slug/ft^3

%     %% Aero fittings (in British units and degrees)

%     % Aero coefficients
%     CM = @(a, v) a .* ((4.12421 ./ (27.81553 + 16.83430 .* sqrt(1 - (v./1097.40).^2))) + -0.00014 .* a + 0.01273); % pitching moment coefficient
%     CD = @(a) 0.00253 * a.^2 + 0.13932; % drag coefficient
%     CL = @(a, v) 0.64181 .* a .* (0.64181 ./ (3.59306 + sqrt(1 - (v./1097.40).^2))); % lift coefficient
%     CLa = @(v) 0.64181 * (0.64181 ./ (3.59306 + sqrt(1 - (v./1097.40).^2))); % lift derivative (dCL/da)
    
%     % Lift and drag magnitudes
%     Dmag = @(a, v, rho) CD(a) .* 0.5 .* rho .* v.^2 .* 0.9375;
%     Lmag = @(a, v, rho) CL(a,v) .* 0.5 .* rho .* v.^2 .* 0.9375;

%     % Moment magnitudes
%     M_a = @(a, v, rho) CM(a, v) .* 0.5 .* rho .* v.^2 .* 0.9375; % moment due to alpha
%     M_ad = @(a, v, rho, CLa, CG, ad, T) (0.5*rho*0.9375*v*CLa(v)*(9-CG)^2+(T/(187.37*32.2))*(11.1667-CG)^2)*ad; % damping moment due to a-dot
%     M_add = @(I_L, add) I_L*add; % moment due to a-dot-dot - assume zero?
    

%     %% Aero force in body frame
%     L_b = Lmag(alphaDeg,v_b_norm,rho) .* [sin(alphaRad);-cos(alphaRad);0];
%     D_b = Dmag(alphaDeg,v_b_norm,rho) .* [-cos(alphaRad);-sin(alphaRad);0];
%     FA_b = L_b + D_b; % lbf
%     FA_b = FA_b .* (1/0.225); % lbf to N

%     %% Get alpha dot
    
%     % calculate body acceleration
%     F_b = FG_b + FT_b + FA_b; % N
%     a_b = (1/m)*F_b - cross(wbf_b, v_b); % m/s^2
%     alphaDot = (a_b(2)*v_b(1) - v_b(2)*a_b(1)) / (v_b(1)^2 + v_b(2)^2);
% %     alphaDot = (a_b(1)*v_b(2) - v_b(1)*a_b(2)) / (v_b(1)^2 + v_b(2)^2); % WRONG

%     %% Aero moment in body frame about current CG

%     % Need to perform moment transfer
%     % Aero fittings for moment are taken about an OpenRocket CG0
%     % Need to perform a moment transfer to SolidWorks CG0 then to current
%     % CG0

%     % Difference btw OpenRocket CG0 and SolidWorks CG0
%     % TODO assuming 0 for now will need to change later
%     CG0diff = 0; % ft

%     % Moment about OpenRocket CG0
%     M_a_out = M_a(alphaDeg,v_b_norm,rho); % lbf-ft
%     M_ad_out = (0.5*rho*0.9375*v_b_norm*CLa(v_b_norm)*(9-CG)^2+(T/(187.37*32.2))*(11.1667-CG)^2)*rad2deg(alphaDot);
% %     M_ad_out = M_ad(alphaDeg,v_b_norm,rho,CLa(v_b_norm),CG,rad2deg(alphaDot),T); % lbf-ft
%     MA_b_CG0 = [0;
%                 0;
%                 M_a_out + M_ad_out];
    
%     % Moment about SolidWorks CG0
%     % r points from CG0_corr to CG0
% %     MA_b_CG0_corr = MA_b_CG0 + cross(FA_b,-1.*[(CG+CG0diff);0;0]);

%     % Moment about current CG
% %     MA_b = MA_b_CG0_corr + cross(FA_b,-1*[CG;0;0]);

%     %% Convert to metric output
%     MA_b = MA_b_CG0 .* 1.36; % lbf-ft to Nm
%     M_a_out = M_a_out * 1.36;
%     M_ad_out = M_ad_out * 1.36;
    

% end