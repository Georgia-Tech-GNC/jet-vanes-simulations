function [f0]= cost_PB_rocket_model(Z)


X = Z(1:13);
U = Z(14:15);

xdot = PB_rocket_model(X,U);

%Other Cost Parameters
Q = [xdot];
H = diag(ones(1,length(Q))); %Should be dimensions of the number of constraints

f0 = Q'*H*Q;


end