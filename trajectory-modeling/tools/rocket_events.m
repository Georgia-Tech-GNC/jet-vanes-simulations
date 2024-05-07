function [value,isterminal,direction] = rocket_events(t,y)
%rocket_events Called by ode45 to determine various rocket events
    % i.e. rocket hitting ground
value = y(13); % define event as PD = 0
isterminal = 1;  % stop integration when event happens
direction = 1;   % only stop if PD is increasing (altitude is decreasing)

end