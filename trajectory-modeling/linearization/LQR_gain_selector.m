function [K, xdot0, x0, u0]=LQR_gain_selector(x, t)

% Function Name: LQR_gain_selector

% Function Inputs: 
%       x = [u, v, w, p, q, r, q1, q2, q3] (state vector without quaternion
%       component q0)
%       t, the time since launch

% Function Outputs: 
%       K --> gain matrix for determining control actions. delta_xdot = r -
%       K*delta_x

%       xdot0 --> state vector time derivative associated with selected
%       trim point

%       x0 --> state vector associated with selected trim point with the
%       nine states included [u, v, w, p, q, r, q1, q2, q3]
%       u0 --> control actions associated with selected trim point, with
%       the four control inputs included [M_roll, M_pitch, M_yaw, T]

u = x(1);
v = x(2);
w = x(3);
q3 = x(9);

airspeed = sqrt(u^2 + v^2 + w^2); 
%TODO: Determine whether to use airspeed or u in the trim point selector

% The below "Gain Selector" is a series of switch statements, and, if
% applicable, if-else statements to select what trim point the rocket is
% currently in based off of its current state. The selector has three
% layers: 

% First selector layer: Time since launch. Trim points are organized around
% time, which corresponds to the amount of thrust they have set in each.
% Each trim point is centered around t = 1 s, t = 2 s, t = 3 s, etc; for
% trim points centered around the first second, they are valid for the
% timeframe from t = 0.5 s to t = 1.5 s.

% Second selector layer: Airspeed. For each second of flight, at least 7
% trimpoints corresponding to different airspeeds were derived. Similar to
% with time since launch, the ranges over which each airspeed is valid is
% halfway from the airspeed of the trimpoint before it, with lower
% airspeed, and halfway to the airspeed of the trimpoint ahead of it, with
% higher airspeed

% Third selector layer: Attitude. Only applicable to trim points associated
% with t = 7 s and onward due to the yawing maneuver happening at t = 7
% seconds. There are only two possible choices for attitude, vertical and
% tilted. Tilted corresponds to a q3 > 0.0862/2, as a 10 degree yaw means
% q3 = 0.0862, and a 10 degree yaw is our desired state after our yawing
% maneuver.

switch t
    case t < 0.5
    
        % Return a zero gain matrix
        % Return nominal xdot0, x0, u0

    case t >= 0.5 && t < 1.5

        switch airspeed
            case airspeed < ___
                K = []
                xdot0 = []
                x0 = []
                u0 = []
            case airspeed >= ___ && airspeed < ___

                ...
                ...
                ...
            case airspeed >= ___
        end

    case t >= 1.5 && t < 2.5

        switch airspeed
        end

    case t >= 2.5 && t < 3.5

        switch airspeed
        end

    case t >= 3.5 && t < 4.5

        switch airspeed
        end

    case t >= 4.5 && t < 5.5

        switch airspeed
        end

    case t >= 5.5 && t < 6.5

        switch airspeed
        end

    case t >= 6.5 && t < 7.5

        switch airspeed
        end

    case t >= 7.5 && t < 8.5 %Starting here and for all future seconds, within the airspeed switch cases, need an attitude selector based on q3

        switch airspeed
        end

    case t >= 8.5 && t < 9.5

        switch airspeed
        end

    case t >= 9.5 && t < 10.5

        switch airspeed
        end

    case t >= 10.5 && t < 11.5

        switch airspeed
        end

    case t >= 11.5 && t <= 13.1

        switch airspeed
        end

    case t > 13.1

        % Return a 0 gain matrix
        % Return nominal xdot0, x0, u0

end