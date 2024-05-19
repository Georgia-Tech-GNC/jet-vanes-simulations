% trim_PB_rocket_model

clear
clc
close all

initialization = 1;

if (initialization == 0)
    Z_guess = zeros(15,1);
    %Initial guesses
    Z_guess(1) = 100;

else
    load trim_values_straight_vertical
    Z_guess = [XStar;UStar];
end

[ZStar, f0] = fminsearch('cost_PB_rocket_model',Z_guess,...
    optimset('TolX',1e-10,'MaxFunEvals',10000,'MaxIter',10000))

XStar = ZStar(1:13);
UStar = ZStar(14:15);

%Verify that this satisfies constraints
XdotStar = PB_rocket_model(XStar, UStar)
%Other constraints

save trim_values_straight_vertical XStar UStar