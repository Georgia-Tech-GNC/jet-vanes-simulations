function [f0, XdotStar, ZStar] = trim_PB_rocket_model_auto(Z)

t = Z(1);        % second
var = Z(2);      % variation
index = Z(9);    % loop index in trim_auto

info = [t Z(3) Z(4) Z(5) Z(6) Z(7) Z(8)];

initialization = 0;

if (initialization == 0)
    Z_guess = zeros(13, 1);  % Now Z_guess has 13 elements (without t)
    
    Z_guess(1) = Z(3);       % u
    Z_guess(2) = 0;          % v
    Z_guess(3) = 0;          % w
    Z_guess(4) = 0;          % p
    Z_guess(5) = 0;          % q
    Z_guess(6) = Z(4);       % r
    Z_guess(7) = Z(5);       % q0
    Z_guess(8) = 0;          % q1
    Z_guess(9) = 0;          % q2
    Z_guess(10) = Z(6);      % q3
    Z_guess(11) = 0;         % M_roll
    Z_guess(12) = Z(7);      % M_yaw
    Z_guess(13) = Z(8);      % thrust in N
     
else
    load trim_values_trimpoint_id
    Z_guess = [XStar;UStar];
end

if (t == 5 || t == 6 || t == 9 || t == 10) && (var >= 15 && var <= 28)
    [ZStar, f0] = fminsearch(@(Zguess) cost_PB_rocket_model_turning_auto(Zguess, info), Z_guess, ...
    optimset('TolX',1e-10,'MaxFunEvals',10000,'MaxIter',10000));
else
    [ZStar, f0] = fminsearch(@(Zguess) cost_PB_rocket_model_auto(Zguess, info), Z_guess, ...
    optimset('TolX',1e-10,'MaxFunEvals',10000,'MaxIter',10000));
end

XStar = ZStar(1:10);
UStar = ZStar(11:13);

%Verify that this satisfies constraints
XdotStar = PB_rocket_model_auto(XStar, UStar, t);
%Other constraints
